# EDU Device: PASID Support and RISC-V IOMMU Integration

This document explains how to use PASID (Process Address Space ID) with the QEMU
EDU educational PCI device, how the RISC-V IOMMU translates PASID-tagged DMA
transactions, and how to drive the full flow from a guest driver.

---

## Table of Contents

1. [Background](#1-background)
2. [What Was Implemented](#2-what-was-implemented)
3. [EDU Device PCIe Capability Layout](#3-edu-device-pcie-capability-layout)
4. [EDU MMIO Register Map](#4-edu-mmio-register-map)
5. [dma_pasid_ctrl Register (0xA0)](#5-dma_pasid_ctrl-register-0xa0)
6. [Enabling PASID in the Guest](#6-enabling-pasid-in-the-guest)
7. [RISC-V IOMMU: How PASID Flows Through](#7-risc-v-iommu-how-pasid-flows-through)
8. [PDT Walk: PD8, PD17, PD20 Modes](#8-pdt-walk-pd8-pd17-pd20-modes)
9. [Execute Access (exec_req)](#9-execute-access-exec_req)
10. [Privileged Access (priv_req)](#10-privileged-access-priv_req)
11. [PTE Permission Checks at S-Stage Leaf](#11-pte-permission-checks-at-s-stage-leaf)
12. [Fault Records](#12-fault-records)
13. [Full DMA Flow: Step-by-Step](#13-full-dma-flow-step-by-step)
14. [Guest Driver Example](#14-guest-driver-example)
15. [QEMU Command Line](#15-qemu-command-line)
16. [Verification with lspci](#16-verification-with-lspci)
17. [Troubleshooting](#17-troubleshooting)

---

## 1. Background

**PASID** (PCIe Process Address Space ID) is a 20-bit tag carried in a PCIe TLP
prefix that identifies which address space a DMA transaction belongs to.  It maps
directly to the RISC-V IOMMU's *process_id* field.  When an IOMMU Device Context
has `DC.TC.PDTV=1`, the IOMMU walks a *Process Directory Table* (PDT) keyed on the
PASID to find a per-process address translation context before performing the normal
S-stage / G-stage page table walk.

Two optional flags extend the basic PASID semantics:

| Flag | PCIe TLP bit | Meaning |
|------|-------------|---------|
| `exec_req` | Execute Requested | DMA is an instruction-fetch; leaf PTE must have X=1 |
| `priv_req` | Privileged Mode Requested | DMA runs in supervisor mode; leaf PTE must have U=0 |

---

## 2. What Was Implemented

| File | Change |
|------|--------|
| `include/exec/memattrs.h` | `pid` expanded 8→20 bits; `exec_req:1` and `priv_req:1` added; struct stays ≤8 bytes |
| `hw/misc/edu.c` | PCIe endpoint cap, MSI-X (BAR1), PASID cap at config offset 0x100, `dma_pasid_ctrl` MMIO register at BAR0+0xA0 |
| `hw/riscv/riscv-iommu.h` | `exec_req` and `priv_req` bool fields added to `RISCVIOMMUContext` |
| `hw/riscv/riscv-iommu.c` | `pid_bits=22`, `iommu_idx` encoding, `process_id` extraction, X-bit and U-bit leaf PTE checks |

---

## 3. EDU Device PCIe Capability Layout

The EDU device is now a PCIe endpoint.  Its PCI configuration space contains:

```
Offset   Capability
0x40     MSI (1 vector, 64-bit addresses, masked)
0x60     PCIe Endpoint Capability  (auto-placed by pcie_endpoint_cap_init)
0x90     MSI-X (1 vector, table on BAR1)
0x100    PASID Extended Capability
           CAP register:  Max PASID Width = 20 bits
                          Execute Permission Supported = 1
                          Privileged Mode Supported    = 1
           CTRL register: PASID Enable (bit 0) — set by OS/driver
```

The OS must set bit 0 of the PASID Control register before the device will
honour the `dma_pasid_ctrl` register.  If the OS has not enabled PASID, all
DMA falls back to `MEMTXATTRS_UNSPECIFIED` (device-level IOMMU translation).

---

## 4. EDU MMIO Register Map

BAR0 is a 1 MiB memory-mapped I/O region.

```
Offset   Size   Access   Description
0x00     4      RO       Device ID: 0x010000edu
0x04     4      RW       Address scratchpad
0x08     4      RW       Factorial input / result
0x20     4      RW       Status register
0x24     4      RO       IRQ status
0x60     4      WO       Raise IRQ (write bit mask)
0x64     4      WO       Lower IRQ (write bit mask)
0x80     8      RW       DMA source address
0x88     8      RW       DMA destination address
0x90     8      RW       DMA byte count
0x98     8      RW       DMA command register (write EDU_DMA_RUN to start)
0xA0     4      RW       PASID control register  ← new
```

---

## 5. dma_pasid_ctrl Register (0xA0)

```
Bit(s)  Name              RW   Description
[19:0]  PASID_VALUE       RW   20-bit PASID to attach to the DMA transaction
[20]    PASID_ENABLE      RW   1 = use PASID for next DMA; 0 = unspecified attrs
[21]    EXEC_REQ          RW   1 = execute-access semantics (instruction fetch)
[22]    PRIV_REQ          RW   1 = privileged-access semantics (supervisor mode)
[31:23] (reserved)        RO   Always reads 0; writes ignored
```

**Write mask:** only bits [22:0] are writable.  All other bits read as zero.

**Effect:** The register is sampled once per DMA transaction when the timer fires
after writing `EDU_DMA_RUN` to 0x98.  Changing 0xA0 while a DMA is in flight has
no effect on that transaction; it affects the next one.

**Fallback:** If `PASID_ENABLE` (bit 20) is clear, **or** if the OS has not set
the PASID Enable bit in the PCIe PASID Control register, the DMA is issued with
`MEMTXATTRS_UNSPECIFIED`.  The IOMMU will then use device-level translation
(no PDT walk).

---

## 6. Enabling PASID in the Guest

### Step 1 — Verify the capability is present

```c
/* pci_find_ext_capability returns 0 if not found */
int pasid_pos = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_PASID);
```

Or from shell:
```bash
lspci -vvv -s <BDF> | grep -A4 "PASID"
```

### Step 2 — Enable PASID in PCIe config space

```c
#define PCI_PASID_CTRL_ENABLE   0x01

uint16_t ctrl;
pci_read_config_word(pdev, pasid_pos + PCI_PASID_CTRL, &ctrl);
ctrl |= PCI_PASID_CTRL_ENABLE;
pci_write_config_word(pdev, pasid_pos + PCI_PASID_CTRL, ctrl);
```

### Step 3 — Program the EDU PASID register

```c
#define EDU_BAR0_PASID_CTRL     0xA0
#define EDU_PASID_VALUE_MASK    0x000FFFFFU
#define EDU_PASID_ENABLE        0x00100000U
#define EDU_PASID_EXEC_REQ      0x00200000U
#define EDU_PASID_PRIV_REQ      0x00400000U

/* Example: PASID=0x1234, normal read/write DMA */
uint32_t pasid_ctrl = 0x1234 | EDU_PASID_ENABLE;
iowrite32(pasid_ctrl, bar0 + EDU_BAR0_PASID_CTRL);
```

### Step 4 — Trigger DMA as normal

```c
iowrite64(src_phys, bar0 + 0x80);  /* source */
iowrite64(dst_phys, bar0 + 0x88);  /* destination */
iowrite64(length,   bar0 + 0x90);  /* byte count */
iowrite64(EDU_DMA_RUN | EDU_DMA_FROM_PCI, bar0 + 0x98);
```

The DMA transaction will carry PASID=0x1234 through `pci_dma_rw()` into the
RISC-V IOMMU translation path.

---

## 7. RISC-V IOMMU: How PASID Flows Through

```
MemTxAttrs { .pid = 0x1234, .exec_req = 0, .priv_req = 0 }
        │
        ▼  riscv_iommu_memory_region_index()
iommu_idx = 0x001234          (bits [19:0] = PASID)
                               bit 20 = exec_req = 0
                               bit 21 = priv_req = 0
        │
        ▼  riscv_iommu_memory_region_translate()
process_id = iommu_idx & 0xFFFFF = 0x1234
ctx->exec_req = 0
ctx->priv_req = 0
        │
        ▼  riscv_iommu_ctx(s, devid, process_id=0x1234)
DDT walk  →  Device Context (DC)
  DC.TC.PDTV = 1?
    YES → PDT walk with process_id=0x1234
           → Process Context (PC)
           → ctx.satp = PC.fsc   (S-stage page table root)
    NO  → DC.fsc used directly   (device-level translation)
        │
        ▼  riscv_iommu_translate()
  riscv_iommu_spa_fetch()  — S-stage PTW
    R/W perm checks  (existing)
    X-bit check      (new, only if exec_req=1)
    U-bit check      (new, only if process_id != 0)
        │
        ▼
  Translated SPA (supervisor physical address) → DMA proceeds
```

### iommu_idx bit layout (internal to `riscv-iommu.c`)

```
Bit(s)   Field
[19:0]   PASID value (20-bit process_id)
[20]     exec_req flag
[21]     priv_req flag
```

This encoding lets the IOMMU translation cache (IOT cache) key on the full
`{devid, iommu_idx}` tuple, so separate cache entries exist for the same PASID
with different exec/priv flag combinations.

---

## 8. PDT Walk: PD8, PD17, PD20 Modes

The RISC-V IOMMU supports three PDT radix-tree depths.  The depth is set in the
Device Context `DC.fsc` field when `DC.TC.PDTV=1`.

| Mode | DC.fsc[63:60] | PASID bits indexed | PDT levels | process_id range |
|------|--------------|-------------------|------------|-----------------|
| PD8  | 0x1          | [7:0]             | 1          | 0x000 – 0x0FF   |
| PD17 | 0x2          | [16:0]            | 2          | 0x000 – 0x1FFFF |
| PD20 | 0x3          | [19:0]            | 3          | 0x000 – 0xFFFFF |

All three modes are advertised in `CAP.PD8`, `CAP.PD17`, `CAP.PD20`.

### PD20 walk (3-level, supports full 20-bit PASID)

```
DC.fsc[59:10] = PDT root PPN
process_id[19:0]:
  [19:14]  → level-2 PDT index  (64 entries × 8 bytes/leaf = 512B page)
  [13:7]   → level-1 PDT index
  [6:0]    → level-0 PDT index  → Process Context (PC) entry
```

Each intermediate PDT entry holds a PPN + valid bit.  The leaf entry is the
Process Context, which holds:

```
PC.ta[0]   (RISCV_IOMMU_PC_TA_V)   — valid bit
PC.fsc                              — S-stage satp (page table root + mode)
PC.ta[28:8]                         — PSCID (process-scope context ID for IOT cache)
```

If `PC.ta.V=0` the IOMMU raises a `PDT_INVALID` fault.

---

## 9. Execute Access (exec_req)

Set `EDU_PASID_EXEC_REQ` (bit 21 of `dma_pasid_ctrl`) to request
instruction-fetch semantics for the DMA.

**Effect in the IOMMU:**

- `ctx->exec_req = 1` is set on the translation context.
- In `riscv_iommu_spa_fetch()`, after the normal R/W PTE checks, the following
  check fires at the S-stage leaf PTE:

  ```
  if (ctx->exec_req && !(pte & PTE_X))  →  fault
  ```

- The fault record ttype is set to `UADDR_INST_FETCH` (ttype=1) instead of the
  default `UADDR_RD`/`UADDR_WR`.

**When to use:** This is intended for devices that DMA executable code (e.g. a
GPU shader compiler result) and need the IOMMU to enforce that the target pages
are mapped executable in the process page table.

---

## 10. Privileged Access (priv_req)

Set `EDU_PASID_PRIV_REQ` (bit 22 of `dma_pasid_ctrl`) to request
supervisor-mode semantics for the DMA.

**Effect in the IOMMU — U-bit gate at the S-stage leaf PTE:**

| `priv_req` | `PTE.U` | Result |
|-----------|---------|--------|
| 0 (user)  | 1       | OK — user access to user page |
| 0 (user)  | 0       | FAULT — user cannot access supervisor page |
| 1 (super) | 0       | OK — supervisor access to supervisor page |
| 1 (super) | 1       | FAULT — supervisor cannot access user page (no SUM) |

The U-bit check only activates when `process_id != RISCV_IOMMU_NOPROCID` (i.e.
when a real PASID is in use).  Non-PASID DMA (process_id=0) is unaffected.

---

## 11. PTE Permission Checks at S-Stage Leaf

The full sequence of leaf PTE checks in `riscv_iommu_spa_fetch()` is now:

```
1. PTE.V == 0                         → fault (invalid PTE)
2. PTE.R == 0 && PTE.W == 0           → fault (reserved encoding)
3. PTE.W == 1 && PTE.R == 0           → fault (reserved encoding)
4. iotlb->perm & IOMMU_RO && !PTE.R   → fault (read permission denied)
5. iotlb->perm & IOMMU_WO && !PTE.W   → fault (write permission denied)
6. iotlb->perm & IOMMU_WO && !PTE.D   → fault (dirty bit not set)  [if !ade]
7. exec_req && !PTE.X                  → fault (execute denied)      ← new
8. process_id != 0 && !priv_req && !PTE.U  → fault (user needs PTE.U=1)  ← new
9. process_id != 0 && priv_req && PTE.U    → fault (supervisor needs PTE.U=0)  ← new
else → translation succeeds
```

---

## 12. Fault Records

When a translation fails, the IOMMU appends a record to the Fault Queue (FQ).
The relevant fault causes for PASID are:

| Scenario | FQ CAUSE | ttype |
|----------|----------|-------|
| PDT leaf not valid (`PC.ta.V=0`) | 266 `PDT_INVALID` | — |
| PDT intermediate entry bad | 265 `PDT_LOAD_FAULT` | — |
| PTE.X=0 with exec_req=1 | 5 `RD_FAULT` | 1 `UADDR_INST_FETCH` |
| PTE.U=0 with user PASID | 13 `RD_FAULT_S` / 15 `WR_FAULT_S` | 2/3 |
| PTE.U=1 with supervisor PASID | 21 `RD_FAULT_VS` / 23 `WR_FAULT_VS` | 2/3 |

The fault record header also carries:

```
FQ_HDR.PID  = process_id (PASID value)
FQ_HDR.PV   = 1 if process_id is valid (non-zero)
FQ_HDR.DID  = device_id  (requester ID)
FQ_HDR.TTYPE
FQ_HDR.CAUSE
```

---

## 13. Full DMA Flow: Step-by-Step

```
Guest driver:
  1. Enable PASID cap: pci_write_config_word(PASID_CTRL_offset, ENABLE)
  2. Write 0xA0 = (0x1234 | EDU_PASID_ENABLE | EDU_PASID_EXEC_REQ)
  3. Write 0x80/0x88/0x90 = src, dst, cnt
  4. Write 0x98 = EDU_DMA_RUN

QEMU device model (edu_dma_timer):
  5. Reads dma_pasid_ctrl = 0x00301234
  6. Checks pcie_pasid_enabled(&edu->pdev) → true
  7. Builds MemTxAttrs { .pid=0x1234, .exec_req=1, .priv_req=0 }
  8. Calls pci_dma_rw(&edu->pdev, addr, buf, len, dir, attrs)

QEMU IOMMU translation path:
  9. riscv_iommu_memory_region_index(attrs)
       → iommu_idx = 0x001234 | BIT(20) = 0x101234
 10. riscv_iommu_memory_region_translate(iommu_idx=0x101234)
       → process_id = 0x1234, exec_req=1, priv_req=0
 11. riscv_iommu_ctx(s, devid, 0x1234)
       → DDT walk → DC  (DC.TC.PDTV=1, DC.fsc.mode=PD20)
       → PDT walk with pid=0x1234 → PC
       → ctx.satp = PC.fsc  (SV39 page table)
 12. riscv_iommu_translate()
       → riscv_iommu_spa_fetch() (S-stage PTW with ctx)
       → At leaf PTE: checks R, W, D, X (exec_req=1 → X must be set)
       → Translation succeeds → SPA returned
 13. DMA issued to translated physical address
 14. Interrupt raised (DMA_IRQ) if EDU_DMA_IRQ bit was set in cmd
```

---

## 14. Guest Driver Example

Below is a minimal bare-metal / kernel-module skeleton showing the full setup.

```c
#include <linux/pci.h>

#define EDU_VENDOR          0x1234
#define EDU_DEVICE          0x11e8

/* BAR0 MMIO offsets */
#define EDU_DMA_SRC         0x80
#define EDU_DMA_DST         0x88
#define EDU_DMA_CNT         0x90
#define EDU_DMA_CMD         0x98
#define EDU_PASID_CTRL      0xA0

#define EDU_DMA_RUN         0x1
#define EDU_DMA_FROM_PCI    0x0
#define EDU_DMA_TO_PCI      0x2
#define EDU_DMA_IRQ         0x4

#define EDU_PASID_VALUE_MASK 0x000FFFFFU
#define EDU_PASID_ENABLE     0x00100000U
#define EDU_PASID_EXEC_REQ   0x00200000U
#define EDU_PASID_PRIV_REQ   0x00400000U

static void edu_dma_with_pasid(void __iomem *bar0, struct pci_dev *pdev,
                                dma_addr_t src, dma_addr_t dst,
                                size_t len, uint32_t pasid, bool exec)
{
    int pasid_cap;
    uint16_t ctrl;
    uint32_t pasid_reg;

    /* Step 1: find and enable PASID capability */
    pasid_cap = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_PASID);
    if (!pasid_cap) {
        dev_err(&pdev->dev, "PASID cap not found\n");
        return;
    }
    pci_read_config_word(pdev, pasid_cap + 6, &ctrl);  /* PASID Control */
    ctrl |= 0x01;                                       /* Enable bit */
    pci_write_config_word(pdev, pasid_cap + 6, ctrl);

    /* Step 2: program PASID register in EDU BAR0 */
    pasid_reg = (pasid & EDU_PASID_VALUE_MASK) | EDU_PASID_ENABLE;
    if (exec)
        pasid_reg |= EDU_PASID_EXEC_REQ;
    iowrite32(pasid_reg, bar0 + EDU_PASID_CTRL);

    /* Step 3: set up DMA descriptor */
    iowrite64(src, bar0 + EDU_DMA_SRC);
    iowrite64(dst, bar0 + EDU_DMA_DST);
    iowrite64(len, bar0 + EDU_DMA_CNT);

    /* Step 4: kick DMA (host-to-device direction + IRQ on completion) */
    iowrite64(EDU_DMA_RUN | EDU_DMA_FROM_PCI | EDU_DMA_IRQ, bar0 + EDU_DMA_CMD);

    /* Wait for IRQ / poll status ... */
}
```

### Disabling PASID for subsequent DMA

```c
/* Clear ENABLE bit — next DMA uses MEMTXATTRS_UNSPECIFIED */
iowrite32(0, bar0 + EDU_PASID_CTRL);
```

The PASID value in bits [19:0] is preserved; only `PASID_ENABLE` gates whether
it is used.

---

## 15. QEMU Command Line

### Minimal setup (EDU + RISC-V IOMMU PCI)

```bash
qemu-system-riscv64 \
  -M virt,iommu=riscv \
  -device edu \
  -device riscv-iommu-pci \
  ...
```

The `iommu=riscv` machine option attaches the RISC-V IOMMU to the PCI bus.
All PCI DMA (including EDU) then flows through IOMMU translation.

### Enabling PASID tracing

```bash
qemu-system-riscv64 \
  -M virt,iommu=riscv \
  -device edu \
  -device riscv-iommu-pci \
  -d riscv_iommu \
  -D /tmp/iommu.log \
  ...
```

The IOMMU structured log will emit lines like:

```
[XLAT ] #42 devid=0x0010  iova=0xdeadbeef0000
[PDT  ] pid=0x1234  base=0x...  pdtv=1
[PT   ] L2 leaf    vpn=0x...  pte@0x...  pte=0x...  DAG URW (exec denied)
[FAULT] devid=0x0010 pid=0x1234 iova=0x... cause=5 (RD_FAULT)
```

---

## 16. Verification with lspci

After booting a guest with the EDU device:

```bash
lspci -vvv
```

Look for the EDU device (vendor=1234, device=11e8).  The capability list
should include:

```
Capabilities: [60] Express Endpoint, MSI 00
Capabilities: [90] MSI-X: Enable+ Count=1 Masked-
...
Capabilities: [100 v1] Process Address Space ID (PASID)
        PASIDCap: Exec+ Priv+ PASID8BitMax 0x14
        PASIDCtl: Enable- Exec- Priv-
```

After the driver sets Enable:

```
        PASIDCtl: Enable+ Exec- Priv-
```

---

## 17. Troubleshooting

### DMA completes but PASID is not used

- Check that the OS/driver wrote `PASID_ENABLE` (bit 20) to `0xA0`.
- Check that `pcie_pasid_enabled()` returns true — the OS must set bit 0 of
  the PCIe PASID Control register.
- If either is false, DMA falls back to `MEMTXATTRS_UNSPECIFIED`.

### `PDT_INVALID` fault in FQ

- The PASID value in `0xA0` has no valid Process Context in the PDT.
- Ensure the guest IOMMU driver programmed a PDT entry for that PASID before
  triggering DMA.

### `RD_FAULT` with ttype=`UADDR_INST_FETCH`

- `exec_req=1` was set but the target page's PTE has X=0.
- Map the DMA target with execute permission in the S-stage page table.

### Supervisor PASID fault (`RD_FAULT_VS`)

- `priv_req=1` (supervisor mode) but the target PTE has U=1 (user page).
- Use U=0 kernel pages for supervisor-mode PASID DMA.

### User PASID fault (`RD_FAULT_S`)

- `priv_req=0` (user mode) but the target PTE has U=0 (supervisor page).
- Map the DMA target with U=1 in the user page table.

### PASID value exceeds PDT depth

- PD8 supports only PASID 0x00–0xFF.  Use PD17 or PD20 mode in the DC.fsc
  field for larger PASID values.
- The EDU device advertises 20-bit PASID; the IOMMU DC must be configured for
  PD20 to match.
