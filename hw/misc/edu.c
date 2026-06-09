/*
 * QEMU educational PCI device
 *
 * Copyright (c) 2012-2015 Jiri Slaby
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/pci/pci.h"
#include "hw/pci/pcie.h"
#include "hw/pci/msi.h"
#include "hw/pci/msix.h"
#include "hw/riscv/riscv-iommu.h"
#include "system/memory.h"
#include "exec/target_page.h"
#include "qapi/error.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "qemu/main-loop.h" /* iothread mutex */
#include "qemu/module.h"
#include "qapi/visitor.h"

#define TYPE_PCI_EDU_DEVICE "edu"
typedef struct EduState EduState;
DECLARE_INSTANCE_CHECKER(EduState, EDU,
                         TYPE_PCI_EDU_DEVICE)

#define FACT_IRQ        0x00000001
#define DMA_IRQ         0x00000100
#define DMA_ERROR_IRQ   0x00000200

#define DMA_START       0x40000
#define DMA_SIZE        4096

#define EDU_ATC_SIZE 16
typedef struct EduATCEntry {
    bool     valid;
    uint64_t iova;        /* page-aligned tag */
    uint64_t pa;          /* translated physical base (page-aligned) */
    uint64_t page_mask;   /* page size - 1 */
    IOMMUAccessFlags perm;/* granted R/W */
    uint32_t pasid;       /* PASID tag */
    bool     pasid_valid; /* PASID-tagged vs global */
} EduATCEntry;

struct EduState {
    PCIDevice pdev;
    MemoryRegion mmio;

    QemuThread thread;
    QemuMutex thr_mutex;
    QemuCond thr_cond;
    bool stopping;

    uint32_t addr4;
    uint32_t fact;
#define EDU_STATUS_COMPUTING    0x01
#define EDU_STATUS_IRQFACT      0x80
    uint32_t status;

    uint32_t irq_status;

#define EDU_DMA_RUN             0x1
#define EDU_DMA_DIR(cmd)        (((cmd) & 0x2) >> 1)
# define EDU_DMA_FROM_PCI       0
# define EDU_DMA_TO_PCI         1
#define EDU_DMA_IRQ             0x4
    struct dma_state {
        dma_addr_t src;
        dma_addr_t dst;
        dma_addr_t cnt;
        dma_addr_t cmd;
    } dma;
    QEMUTimer dma_timer;
    char dma_buf[DMA_SIZE];
    uint64_t dma_mask;

    uint32_t dma_pasid_ctrl;
#define EDU_PASID_VALUE_MASK    0x000FFFFFU      /* bits [19:0]: 20-bit PASID */
#define EDU_PASID_ENABLE        0x00100000U      /* bit 20: PASID valid for DMA */
#define EDU_PASID_EXEC_REQ      0x00200000U      /* bit 21: execute access */
#define EDU_PASID_PRIV_REQ      0x00400000U      /* bit 22: privileged access */
#define EDU_PASID_WR_MASK       0x007FFFFFU      /* bits [22:0] writable */

    /* ATS / PRI state */
    AddressSpace      *dma_as;            /* device bus-master address space */
    IOMMUMemoryRegion *iommu_mr;          /* IOMMU MR (NULL if no IOMMU) */
    uint32_t dma_status;                  /* last DMA outcome, see below */
#define EDU_DMA_STATUS_OK          0
#define EDU_DMA_STATUS_XLATE_FAULT 1
#define EDU_DMA_STATUS_PRI_FAILURE 2
#define EDU_DMA_STATUS_PRI_PENDING 3

    EduATCEntry atc[EDU_ATC_SIZE];
    unsigned    atc_next;                 /* round-robin eviction cursor */

    /* Two IOMMU notifiers (unmap + map) per distinct PASID, registered lazily. */
    struct EduNotifier {
        IOMMUNotifier n_unmap;   /* DEVIOTLB_UNMAP → ATC flush */
        IOMMUNotifier n_map;     /* MAP → PRG response */
        EduState     *edu;
        bool          used;
        uint32_t      pasid;     /* iommu_idx these notifiers filter on */
    } notifiers[EDU_ATC_SIZE];

    struct {
        bool     pending;
        uint16_t prgi;
        uint64_t iova;
        uint32_t pasid;
        bool     pasid_valid;
        IOMMUAccessFlags perm;
        bool     exec;
        bool     priv;
    } pri;
    uint16_t prg_index_next;
};

static bool edu_msi_enabled(EduState *edu)
{
    return msi_enabled(&edu->pdev);
}

static void edu_raise_irq(EduState *edu, uint32_t val)
{
    edu->irq_status |= val;
    if (edu->irq_status) {
        if (edu_msi_enabled(edu)) {
            msi_notify(&edu->pdev, 0);
        } else {
            pci_set_irq(&edu->pdev, 1);
        }
    }
}

static void edu_lower_irq(EduState *edu, uint32_t val)
{
    edu->irq_status &= ~val;

    if (!edu->irq_status && !edu_msi_enabled(edu)) {
        pci_set_irq(&edu->pdev, 0);
    }
}

static void edu_check_range(uint64_t xfer_start, uint64_t xfer_size,
                uint64_t dma_start, uint64_t dma_size)
{
    uint64_t xfer_end = xfer_start + xfer_size;
    uint64_t dma_end = dma_start + dma_size;

    /*
     * 1. ensure we aren't overflowing
     * 2. ensure that xfer is within dma address range
     */
    if (dma_end >= dma_start && xfer_end >= xfer_start &&
        xfer_start >= dma_start && xfer_end <= dma_end) {
        return;
    }

    qemu_log_mask(LOG_GUEST_ERROR,
                  "EDU: DMA range 0x%016"PRIx64"-0x%016"PRIx64
                  " out of bounds (0x%016"PRIx64"-0x%016"PRIx64")!",
                  xfer_start, xfer_end - 1, dma_start, dma_end - 1);
}

static dma_addr_t edu_clamp_addr(const EduState *edu, dma_addr_t addr)
{
    dma_addr_t res = addr & edu->dma_mask;

    if (addr != res) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EDU: clamping DMA 0x%016"PRIx64" to 0x%016"PRIx64"!",
                      addr, res);
    }

    return res;
}

static EduATCEntry *edu_atc_lookup(EduState *edu, uint64_t iova,
                                   uint32_t pasid, bool pasid_valid)
{
    uint64_t page = iova & (uint64_t)qemu_target_page_mask();
    for (unsigned i = 0; i < EDU_ATC_SIZE; i++) {
        EduATCEntry *e = &edu->atc[i];
        if (e->valid && e->iova == page &&
            e->pasid_valid == pasid_valid &&
            (!pasid_valid || e->pasid == pasid)) {
            return e;
        }
    }
    return NULL;
}

static void edu_atc_insert(EduState *edu, uint64_t iova, uint64_t pa,
                           uint64_t page_mask, IOMMUAccessFlags perm,
                           uint32_t pasid, bool pasid_valid)
{
    EduATCEntry *e = edu_atc_lookup(edu, iova, pasid, pasid_valid);
    if (!e) {
        e = &edu->atc[edu->atc_next];
        edu->atc_next = (edu->atc_next + 1) % EDU_ATC_SIZE;
    }
    e->valid = true;
    e->iova = iova & (uint64_t)qemu_target_page_mask();
    e->pa = pa & ~page_mask;
    e->page_mask = page_mask;
    e->perm = perm;
    e->pasid = pasid;
    e->pasid_valid = pasid_valid;
}

static void edu_atc_invalidate(EduState *edu, uint64_t iova, uint64_t addr_mask,
                               int iommu_idx)
{
    /*
     * The RISC-V IOMMU delivers invalidations over the notifier's registered
     * range; flush every ATC entry whose IOVA falls in [iova, iova+addr_mask]
     * and whose PASID matches the notifier index (iommu_idx 0 == non-PASID).
     */
    uint64_t start = iova & ~addr_mask;
    uint64_t end = start + addr_mask;
    for (unsigned i = 0; i < EDU_ATC_SIZE; i++) {
        EduATCEntry *e = &edu->atc[i];
        if (!e->valid) {
            continue;
        }
        if (e->iova >= start && e->iova <= end) {
            e->valid = false;
        }
    }
}

static void edu_resume_after_prg(EduState *edu, bool success); /* Task 9 */

/* DEVIOTLB_UNMAP: ATC invalidation. */
static void edu_iommu_unmap_notify(IOMMUNotifier *n, IOMMUTLBEntry *entry)
{
    struct EduNotifier *en = container_of(n, struct EduNotifier, n_unmap);
    edu_atc_invalidate(en->edu, entry->iova, entry->addr_mask, n->iommu_idx);
}

/* MAP: PRG response. perm != NONE → success; perm == NONE → failure. */
static void edu_iommu_map_notify(IOMMUNotifier *n, IOMMUTLBEntry *entry)
{
    struct EduNotifier *en = container_of(n, struct EduNotifier, n_map);
    edu_resume_after_prg(en->edu, entry->perm != IOMMU_NONE);
}

static void edu_iommu_register_notifier(EduState *edu, uint32_t pasid,
                                        bool pasid_valid)
{
    uint32_t idx = pasid_valid ? pasid : 0;
    uint64_t last;

    if (!edu->iommu_mr) {
        return;
    }
    for (unsigned i = 0; i < EDU_ATC_SIZE; i++) {
        if (edu->notifiers[i].used && edu->notifiers[i].pasid == idx) {
            return; /* already registered for this PASID */
        }
    }
    for (unsigned i = 0; i < EDU_ATC_SIZE; i++) {
        struct EduNotifier *en = &edu->notifiers[i];
        if (en->used) {
            continue;
        }
        en->used = true;
        en->edu = edu;
        en->pasid = idx;
        last = memory_region_size(MEMORY_REGION(edu->iommu_mr)) - 1;
        iommu_notifier_init(&en->n_unmap, edu_iommu_unmap_notify,
                            IOMMU_NOTIFIER_DEVIOTLB_UNMAP, 0, last, idx);
        iommu_notifier_init(&en->n_map, edu_iommu_map_notify,
                            IOMMU_NOTIFIER_MAP, 0, last, idx);
        memory_region_register_iommu_notifier(MEMORY_REGION(edu->iommu_mr),
                                               &en->n_unmap, &error_abort);
        memory_region_register_iommu_notifier(MEMORY_REGION(edu->iommu_mr),
                                               &en->n_map, &error_abort);
        return;
    }
    /* Pool exhausted: acceptable; coarse invalidation still covers earlier ones. */
}

/*
 * Issue an ATS Translation Request: invoke the IOMMU's translate method with
 * IOMMU_NONE (the RISC-V IOMMU treats that as an ATS query). Returns the
 * IOMMUTLBEntry; entry.perm == IOMMU_NONE means no-access (device must PRI).
 */
static IOMMUTLBEntry edu_ats_request(EduState *edu, uint64_t iova,
                                     MemTxAttrs attrs)
{
    IOMMUMemoryRegionClass *imrc =
        IOMMU_MEMORY_REGION_GET_CLASS(edu->iommu_mr);
    int iommu_idx = memory_region_iommu_attrs_to_index(edu->iommu_mr, attrs);
    return imrc->translate(edu->iommu_mr, iova, IOMMU_NONE, iommu_idx);
}

static void edu_atc_register_and_insert(EduState *edu, uint64_t iova,
                                        IOMMUTLBEntry tlb,
                                        uint32_t pasid, bool pasid_valid)
{
    edu_iommu_register_notifier(edu, pasid, pasid_valid);
    edu_atc_insert(edu, iova, tlb.translated_addr, tlb.addr_mask,
                   tlb.perm, pasid, pasid_valid);
}

static void edu_dma_timer(void *opaque)
{
    EduState *edu = opaque;
    bool raise_irq = false;
    MemTxAttrs attrs;
    uint32_t ctrl = edu->dma_pasid_ctrl;
    bool pasid_valid = (ctrl & EDU_PASID_ENABLE) && pcie_pasid_enabled(&edu->pdev);
    uint32_t pasid = ctrl & EDU_PASID_VALUE_MASK;
    bool dir_to_pci = (EDU_DMA_DIR(edu->dma.cmd) == EDU_DMA_TO_PCI);
    uint64_t iova;
    IOMMUAccessFlags req_perm;

    if (!(edu->dma.cmd & EDU_DMA_RUN)) {
        return;
    }

    /* Build base attributes (PASID, exec, priv) as before. */
    if (pasid_valid) {
        attrs = (MemTxAttrs) {
            .pid      = pasid,
            .exec_req = !!(ctrl & EDU_PASID_EXEC_REQ),
            .priv_req = !!(ctrl & EDU_PASID_PRIV_REQ),
        };
    } else {
        attrs = MEMTXATTRS_UNSPECIFIED;
    }

    /* The IOVA the DMA targets in guest space; req perm by direction. */
    iova = dir_to_pci ? edu->dma.dst : edu->dma.src;
    req_perm = dir_to_pci ? IOMMU_WO : IOMMU_RO;

    if (edu->iommu_mr && pcie_ats_enabled(&edu->pdev)) {
        EduATCEntry *e = edu_atc_lookup(edu, iova, pasid, pasid_valid);
        if (!e) {
            IOMMUTLBEntry tlb = edu_ats_request(edu, iova, attrs);
            if (tlb.perm != IOMMU_NONE) {
                if ((req_perm & IOMMU_WO) && !(tlb.perm & IOMMU_WO)) {
                    edu->dma_status = EDU_DMA_STATUS_XLATE_FAULT;
                    goto finish_error;
                }
                edu_atc_register_and_insert(edu, iova, tlb, pasid, pasid_valid);
                e = edu_atc_lookup(edu, iova, pasid, pasid_valid);
            } else if (pcie_pri_enabled(&edu->pdev) && !edu->pri.pending) {
                /* ATS no-access → device-initiated Page Request; stall DMA. */
                edu_iommu_register_notifier(edu, pasid, pasid_valid);
                edu->pri.pending = true;
                edu->pri.prgi = edu->prg_index_next++;
                edu->pri.iova = iova;
                edu->pri.pasid = pasid;
                edu->pri.pasid_valid = pasid_valid;
                edu->pri.perm = req_perm;
                edu->pri.exec = !!(ctrl & EDU_PASID_EXEC_REQ) && pasid_valid;
                edu->pri.priv = !!(ctrl & EDU_PASID_PRIV_REQ) && pasid_valid;
                edu->dma_status = EDU_DMA_STATUS_PRI_PENDING;
                riscv_iommu_issue_page_request(edu->iommu_mr, pasid, pasid_valid,
                                               iova, req_perm, edu->pri.exec,
                                               edu->pri.priv, edu->pri.prgi,
                                               true /* last */);
                return; /* RUN stays set; resumed by edu_resume_after_prg */
            } else {
                edu->dma_status = EDU_DMA_STATUS_XLATE_FAULT;
                goto finish_error;
            }
        }
        /* Translated (TT) access using the cached PA. */
        uint64_t pa = e->pa | (iova & e->page_mask);
        attrs.address_type = 1; /* PCI_AT_TRANSLATED */
        if (dir_to_pci) {
            uint64_t src = edu->dma.src - DMA_START;
            edu_check_range(edu->dma.src, edu->dma.cnt, DMA_START, DMA_SIZE);
            pci_dma_rw(&edu->pdev, pa, edu->dma_buf + src, edu->dma.cnt,
                       DMA_DIRECTION_FROM_DEVICE, attrs);
        } else {
            uint64_t dst = edu->dma.dst - DMA_START;
            edu_check_range(edu->dma.dst, edu->dma.cnt, DMA_START, DMA_SIZE);
            pci_dma_rw(&edu->pdev, pa, edu->dma_buf + dst, edu->dma.cnt,
                       DMA_DIRECTION_TO_DEVICE, attrs);
        }
        edu->dma_status = EDU_DMA_STATUS_OK;
    } else {
        /* Untranslated (UT) datapath — original behavior. */
        attrs.address_type = 0; /* PCI_AT_UNTRANSLATED */
        if (EDU_DMA_DIR(edu->dma.cmd) == EDU_DMA_FROM_PCI) {
            uint64_t dst = edu->dma.dst;
            edu_check_range(dst, edu->dma.cnt, DMA_START, DMA_SIZE);
            dst -= DMA_START;
            pci_dma_rw(&edu->pdev, edu_clamp_addr(edu, edu->dma.src),
                       edu->dma_buf + dst, edu->dma.cnt,
                       DMA_DIRECTION_TO_DEVICE, attrs);
        } else {
            uint64_t src = edu->dma.src;
            edu_check_range(src, edu->dma.cnt, DMA_START, DMA_SIZE);
            src -= DMA_START;
            pci_dma_rw(&edu->pdev, edu_clamp_addr(edu, edu->dma.dst),
                       edu->dma_buf + src, edu->dma.cnt,
                       DMA_DIRECTION_FROM_DEVICE, attrs);
        }
        edu->dma_status = EDU_DMA_STATUS_OK;
    }

    edu->dma.cmd &= ~EDU_DMA_RUN;
    if (edu->dma.cmd & EDU_DMA_IRQ) {
        raise_irq = true;
    }
    if (raise_irq) {
        edu_raise_irq(edu, DMA_IRQ);
    }
    return;

finish_error:
    edu->dma.cmd &= ~EDU_DMA_RUN;
    edu_raise_irq(edu, DMA_ERROR_IRQ);
}

static void edu_resume_after_prg(EduState *edu, bool success)
{
    if (!edu->pri.pending) {
        return; /* not waiting on a page request */
    }
    edu->pri.pending = false;

    if (success) {
        /* Page is now mapped; retry the DMA — ATS will hit this time. */
        timer_mod(&edu->dma_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 100);
    } else {
        edu->dma_status = EDU_DMA_STATUS_PRI_FAILURE;
        edu->dma.cmd &= ~EDU_DMA_RUN;
        edu_raise_irq(edu, DMA_ERROR_IRQ);
    }
}

static void dma_rw(EduState *edu, bool write, dma_addr_t *val, dma_addr_t *dma,
                bool timer)
{
    if (write && (edu->dma.cmd & EDU_DMA_RUN)) {
        return;
    }

    if (write) {
        *dma = *val;
    } else {
        *val = *dma;
    }

    if (timer) {
        timer_mod(&edu->dma_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 100);
    }
}

static uint64_t edu_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    EduState *edu = opaque;
    uint64_t val = ~0ULL;

    if (addr < 0x80 && size != 4) {
        return val;
    }

    if (addr >= 0x80 && size != 4 && size != 8) {
        return val;
    }

    switch (addr) {
    case 0x00:
        val = 0x010000edu;
        break;
    case 0x04:
        val = edu->addr4;
        break;
    case 0x08:
        qemu_mutex_lock(&edu->thr_mutex);
        val = edu->fact;
        qemu_mutex_unlock(&edu->thr_mutex);
        break;
    case 0x20:
        val = qatomic_read(&edu->status);
        break;
    case 0x24:
        val = edu->irq_status;
        break;
    case 0x80:
        dma_rw(edu, false, &val, &edu->dma.src, false);
        break;
    case 0x88:
        dma_rw(edu, false, &val, &edu->dma.dst, false);
        break;
    case 0x90:
        dma_rw(edu, false, &val, &edu->dma.cnt, false);
        break;
    case 0x98:
        dma_rw(edu, false, &val, &edu->dma.cmd, false);
        break;
    case 0xa0:
        val = edu->dma_pasid_ctrl;
        break;
    case 0xb0:
        val = edu->dma_status;
        break;
    }

    return val;
}

static void edu_mmio_write(void *opaque, hwaddr addr, uint64_t val,
                unsigned size)
{
    EduState *edu = opaque;

    if (addr < 0x80 && size != 4) {
        return;
    }

    if (addr >= 0x80 && size != 4 && size != 8) {
        return;
    }

    switch (addr) {
    case 0x04:
        edu->addr4 = ~val;
        break;
    case 0x08:
        if (qatomic_read(&edu->status) & EDU_STATUS_COMPUTING) {
            break;
        }
        /* EDU_STATUS_COMPUTING cannot go 0->1 concurrently, because it is only
         * set in this function and it is under the iothread mutex.
         */
        qemu_mutex_lock(&edu->thr_mutex);
        edu->fact = val;
        qatomic_or(&edu->status, EDU_STATUS_COMPUTING);
        qemu_cond_signal(&edu->thr_cond);
        qemu_mutex_unlock(&edu->thr_mutex);
        break;
    case 0x20:
        if (val & EDU_STATUS_IRQFACT) {
            qatomic_or(&edu->status, EDU_STATUS_IRQFACT);
            /* Order check of the COMPUTING flag after setting IRQFACT.  */
            smp_mb__after_rmw();
        } else {
            qatomic_and(&edu->status, ~EDU_STATUS_IRQFACT);
        }
        break;
    case 0x60:
        edu_raise_irq(edu, val);
        break;
    case 0x64:
        edu_lower_irq(edu, val);
        break;
    case 0x80:
        dma_rw(edu, true, &val, &edu->dma.src, false);
        break;
    case 0x88:
        dma_rw(edu, true, &val, &edu->dma.dst, false);
        break;
    case 0x90:
        dma_rw(edu, true, &val, &edu->dma.cnt, false);
        break;
    case 0x98:
        if (!(val & EDU_DMA_RUN)) {
            break;
        }
        dma_rw(edu, true, &val, &edu->dma.cmd, true);
        break;
    case 0xa0:
        edu->dma_pasid_ctrl = val & EDU_PASID_WR_MASK;
        break;
    }
}

static const MemoryRegionOps edu_mmio_ops = {
    .read = edu_mmio_read,
    .write = edu_mmio_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 4,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 8,
    },

};

/*
 * We purposely use a thread, so that users are forced to wait for the status
 * register.
 */
static void *edu_fact_thread(void *opaque)
{
    EduState *edu = opaque;

    while (1) {
        uint32_t val, ret = 1;

        qemu_mutex_lock(&edu->thr_mutex);
        while ((qatomic_read(&edu->status) & EDU_STATUS_COMPUTING) == 0 &&
                        !edu->stopping) {
            qemu_cond_wait(&edu->thr_cond, &edu->thr_mutex);
        }

        if (edu->stopping) {
            qemu_mutex_unlock(&edu->thr_mutex);
            break;
        }

        val = edu->fact;
        qemu_mutex_unlock(&edu->thr_mutex);

        while (val > 0) {
            ret *= val--;
        }

        /*
         * We should sleep for a random period here, so that students are
         * forced to check the status properly.
         */

        qemu_mutex_lock(&edu->thr_mutex);
        edu->fact = ret;
        qemu_mutex_unlock(&edu->thr_mutex);
        qatomic_and(&edu->status, ~EDU_STATUS_COMPUTING);

        /* Clear COMPUTING flag before checking IRQFACT.  */
        smp_mb__after_rmw();

        if (qatomic_read(&edu->status) & EDU_STATUS_IRQFACT) {
            bql_lock();
            edu_raise_irq(edu, FACT_IRQ);
            bql_unlock();
        }
    }

    return NULL;
}

static void pci_edu_realize(PCIDevice *pdev, Error **errp)
{
    EduState *edu = EDU(pdev);
    uint8_t *pci_conf = pdev->config;

    pci_config_set_interrupt_pin(pci_conf, 1);

    if (pcie_endpoint_cap_init(pdev, 0) < 0) {
        error_setg(errp, "Failed to initialize PCIe endpoint capability");
        return;
    }

    if (msi_init(pdev, 0, 1, true, false, errp)) {
        return;
    }

    if (msix_init_exclusive_bar(pdev, 1, 1, errp)) {
        msi_uninit(pdev);
        return;
    }

    pcie_pasid_init(pdev, 0x100, 20, true, true);

    pcie_ats_init(pdev, 0x108, true);          /* page-aligned translations */
    pcie_pri_init(pdev, 0x110, 1, false);      /* 1 outstanding PR, no PASID-req */

    edu->dma_as = pci_device_iommu_address_space(pdev);
    if (edu->dma_as && memory_region_is_iommu(edu->dma_as->root)) {
        edu->iommu_mr = IOMMU_MEMORY_REGION(edu->dma_as->root);
    } else {
        edu->iommu_mr = NULL;
    }

    timer_init_ms(&edu->dma_timer, QEMU_CLOCK_VIRTUAL, edu_dma_timer, edu);

    qemu_mutex_init(&edu->thr_mutex);
    qemu_cond_init(&edu->thr_cond);
    qemu_thread_create(&edu->thread, "edu", edu_fact_thread,
                       edu, QEMU_THREAD_JOINABLE);

    memory_region_init_io(&edu->mmio, OBJECT(edu), &edu_mmio_ops, edu,
                    "edu-mmio", 1 * MiB);
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &edu->mmio);
}

static void pci_edu_uninit(PCIDevice *pdev)
{
    EduState *edu = EDU(pdev);

    qemu_mutex_lock(&edu->thr_mutex);
    edu->stopping = true;
    qemu_mutex_unlock(&edu->thr_mutex);
    qemu_cond_signal(&edu->thr_cond);
    qemu_thread_join(&edu->thread);

    qemu_cond_destroy(&edu->thr_cond);
    qemu_mutex_destroy(&edu->thr_mutex);

    for (unsigned i = 0; i < EDU_ATC_SIZE; i++) {
        if (edu->notifiers[i].used) {
            memory_region_unregister_iommu_notifier(
                MEMORY_REGION(edu->iommu_mr), &edu->notifiers[i].n_unmap);
            memory_region_unregister_iommu_notifier(
                MEMORY_REGION(edu->iommu_mr), &edu->notifiers[i].n_map);
            edu->notifiers[i].used = false;
        }
    }

    timer_del(&edu->dma_timer);
    msix_uninit_exclusive_bar(pdev);
    msi_uninit(pdev);
}

static void edu_instance_init(Object *obj)
{
    EduState *edu = EDU(obj);

    edu->dma_mask = (1UL << 28) - 1;
    object_property_add_uint64_ptr(obj, "dma_mask",
                                   &edu->dma_mask, OBJ_PROP_FLAG_READWRITE);
}

static void edu_class_init(ObjectClass *class, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(class);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(class);

    k->realize = pci_edu_realize;
    k->exit = pci_edu_uninit;
    k->vendor_id = PCI_VENDOR_ID_QEMU;
    k->device_id = 0x11e8;
    k->revision = 0x10;
    k->class_id = PCI_CLASS_OTHERS;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo edu_types[] = {
    {
        .name          = TYPE_PCI_EDU_DEVICE,
        .parent        = TYPE_PCI_DEVICE,
        .instance_size = sizeof(EduState),
        .instance_init = edu_instance_init,
        .class_init    = edu_class_init,
        .interfaces    = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { },
        },
    }
};

DEFINE_TYPES(edu_types)
