/*
 * ESP32-S3 USB OTG (Synopsys DWC2 v4.00a) in device mode with Buffer DMA, the mode
 * TinyUSB's dcd_dwc2.c uses on the ESP32-S3 by default.
 *
 * The USB host is a program outside QEMU, on the chardev "chardev". It sends USB
 * transactions and gets one reply for each, as a real host gets a handshake:
 *
 *   frame = type (1 byte), endpoint number (1), length (2, little endian), data
 *   host -> device  'R' bus reset          reply 'A', or 'N' while DCTL.SDIS is set
 *                   'S' SETUP, 8 bytes     reply 'A' (a SETUP is never refused)
 *                   'O' OUT data           reply 'A', 'N' (not armed) or 'T' (stall)
 *                   'I' IN, length = most bytes wanted
 *                                          reply 'A' with the packet, 'N' or 'T'
 *
 * Modeled: core reset, the configuration registers TinyUSB reads (values of the real
 * chip, from TinyUSB's dwc2_info.py), bus reset and full-speed enumeration,
 * SETUP packets written to DOEPDMA0, OUT and IN transfers by DMA packet by packet,
 * SNAK/CNAK/EPDIS/STALL, global OUT NAK, and the endpoint and global interrupts.
 * Not modeled: Slave mode FIFOs (GRXSTSP, the TX FIFO windows), Scatter/Gather DMA,
 * isochronous transfers, SOF, suspend and resume, host mode, OTG negotiation.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "exec/address-spaces.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/usb/esp32s3_usb_otg.h"

extern GMainContext *g_main_context_default_l;

/* The values of the ESP32-S2/S3 (TinyUSB src/portable/synopsys/dwc2/dwc2_info.py) */
#define GSNPSID_VALUE   0x4F54400A
#define GHWCFG1_VALUE   0x00000000
#define GHWCFG2_VALUE   0x224DD930
#define GHWCFG3_VALUE   0x00C804B5
#define GHWCFG4_VALUE   0xD3F0A030

enum {
    GOTGCTL = 0x000, GOTGINT = 0x004, GAHBCFG = 0x008, GUSBCFG = 0x00C, GRSTCTL = 0x010,
    GINTSTS = 0x014, GINTMSK = 0x018, GRXSTSR = 0x01C, GRXSTSP = 0x020, GRXFSIZ = 0x024,
    GNPTXFSIZ = 0x028, GNPTXSTS = 0x02C, GSNPSID = 0x040, GHWCFG1 = 0x044, GHWCFG2 = 0x048,
    GHWCFG3 = 0x04C, GHWCFG4 = 0x050, GDFIFOCFG = 0x05C, DIEPTXF1 = 0x104,
    DCFG = 0x800, DCTL = 0x804, DSTS = 0x808, DIEPMSK = 0x810, DOEPMSK = 0x814,
    DAINT = 0x818, DAINTMSK = 0x81C, DTHRCTL = 0x830, DIEPEMPMSK = 0x834,
    DIEP0 = 0x900, DOEP0 = 0xB00, EP_STRIDE = 0x20, PCGCCTL = 0xE00,
};
enum { EPCTL = 0x00, EPINT = 0x08, EPTSIZ = 0x10, EPDMA = 0x14, DTXFSTS = 0x18 };

#define GAHBCFG_GINT     (1u << 0)
#define GRSTCTL_CSRST    (1u << 0)
#define GRSTCTL_AHBIDL   (1u << 31)
#define GINTSTS_OTGINT   (1u << 2)
#define GINTSTS_BOUTNAKEFF (1u << 7)
#define GINTSTS_USBRST   (1u << 12)
#define GINTSTS_ENUMDNE  (1u << 13)
#define GINTSTS_IEPINT   (1u << 18)
#define GINTSTS_OEPINT   (1u << 19)
#define GINTSTS_DERIVED  (GINTSTS_OTGINT | GINTSTS_BOUTNAKEFF | GINTSTS_IEPINT | GINTSTS_OEPINT)
#define DCTL_SDIS        (1u << 1)
#define DCTL_SGONAK      (1u << 9)
#define DCTL_CGONAK      (1u << 10)
#define DSTS_ENUMSPD_FS48 (3u << 1)
#define EPCTL_MPS        0x7FFu
#define EPCTL_NAKSTS     (1u << 17)
#define EPCTL_STALL      (1u << 21)
#define EPCTL_CNAK       (1u << 26)
#define EPCTL_SNAK       (1u << 27)
#define EPCTL_SD0PID     (1u << 28)
#define EPCTL_SD1PID     (1u << 29)
#define EPCTL_EPDIS      (1u << 30)
#define EPCTL_EPENA      (1u << 31)
#define EPCTL_ACTIONS    (EPCTL_NAKSTS | EPCTL_CNAK | EPCTL_SNAK | EPCTL_SD0PID | \
                          EPCTL_SD1PID | EPCTL_EPDIS)
#define EPINT_XFRC       (1u << 0)
#define EPINT_EPDISD     (1u << 1)
#define DOEPINT_STUP     (1u << 3)
#define DIEPINT_INEPNE   (1u << 6)
/* DxEPTSIZ as TinyUSB writes it for every endpoint, EP0 included */
#define TSIZ_SIZE_MASK   0x7FFFFu
#define TSIZ_PKT_SHIFT   19
#define TSIZ_PKT_MASK    0x3FFu
#define DOEPTSIZ_STUPCNT_SHIFT 29

static uint32_t tsiz_size(uint32_t t) { return t & TSIZ_SIZE_MASK; }
static uint32_t tsiz_pkts(uint32_t t) { return (t >> TSIZ_PKT_SHIFT) & TSIZ_PKT_MASK; }
static uint32_t tsiz_make(uint32_t size, uint32_t pkts, uint32_t rest)
{
    return rest | (pkts << TSIZ_PKT_SHIFT) | size;
}

static uint32_t daint(ESP32S3UsbOtgState *s)
{
    uint32_t v = 0;
    for (int n = 0; n < ESP32S3_USB_OTG_EPS; n++) {
        if (s->in[n].intr & s->diepmsk) {
            v |= 1u << n;
        }
        if (s->out[n].intr & s->doepmsk) {
            v |= 1u << (16 + n);
        }
    }
    return v;
}

static uint32_t gintsts(ESP32S3UsbOtgState *s)
{
    uint32_t v = s->gintsts & ~GINTSTS_DERIVED;
    uint32_t d = daint(s) & s->daintmsk;
    if (d & 0xFFFF) {
        v |= GINTSTS_IEPINT;
    }
    if (d >> 16) {
        v |= GINTSTS_OEPINT;
    }
    if (s->goutnak) {
        v |= GINTSTS_BOUTNAKEFF;
    }
    if (s->gotgint) {
        v |= GINTSTS_OTGINT;
    }
    return v;
}

static void update_irq(ESP32S3UsbOtgState *s)
{
    qemu_set_irq(s->irq, (s->gahbcfg & GAHBCFG_GINT) && (gintsts(s) & s->gintmsk));
}

static void dma_write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    if (len) {
        address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, buf, len);
    }
}

static void dma_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (len) {
        address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, buf, len);
    }
}

static uint32_t ep_mps(ESP32S3UsbOtgState *s, ESP32S3UsbOtgEp *ep, int n)
{
    static const uint32_t ep0_mps[] = {64, 32, 16, 8};
    return n == 0 ? ep0_mps[s->in[0].ctl & 3] : (ep->ctl & EPCTL_MPS);
}

/* The core's side of a completed SETUP stage: data at DOEPDMA0, STUP raised. */
static void deliver_setup(ESP32S3UsbOtgState *s, const uint8_t *setup)
{
    ESP32S3UsbOtgEp *ep = &s->out[0];
    uint32_t stupcnt = (ep->tsiz >> DOEPTSIZ_STUPCNT_SHIFT) & 3;

    dma_write(ep->dma, setup, 8);
    ep->dma += 8;
    ep->tsiz = (ep->tsiz & ~(3u << DOEPTSIZ_STUPCNT_SHIFT)) |
               ((stupcnt ? stupcnt - 1 : 0) << DOEPTSIZ_STUPCNT_SHIFT);
    ep->ctl &= ~(EPCTL_EPENA | EPCTL_STALL);
    ep->nak = true;
    ep->intr |= DOEPINT_STUP;
    s->in[0].ctl &= ~EPCTL_STALL;
    s->setup_pending = false;
}

static void reset_core(ESP32S3UsbOtgState *s)
{
    s->gintsts = 0;
    s->gotgint = 0;
    s->goutnak = false;
    s->setup_pending = false;
    for (int n = 0; n < ESP32S3_USB_OTG_EPS; n++) {
        s->in[n] = (ESP32S3UsbOtgEp){ .nak = true };
        s->out[n] = (ESP32S3UsbOtgEp){ .nak = true };
    }
}

/* ---------------------------------------------------------------- host link */

static void reply(ESP32S3UsbOtgState *s, uint8_t type, uint8_t epnum,
                  const uint8_t *data, uint16_t len)
{
    uint8_t hdr[4] = { type, epnum, len & 0xFF, len >> 8 };
    qemu_chr_fe_write_all(&s->chr, hdr, sizeof(hdr));
    if (len) {
        qemu_chr_fe_write_all(&s->chr, data, len);
    }
}

static void host_out(ESP32S3UsbOtgState *s, int n, const uint8_t *data, uint32_t len)
{
    ESP32S3UsbOtgEp *ep = &s->out[n];
    if (ep->ctl & EPCTL_STALL) {
        reply(s, 'T', n, NULL, 0);
        return;
    }
    if (!(ep->ctl & EPCTL_EPENA) || ep->nak || s->goutnak) {
        reply(s, 'N', n, NULL, 0);
        return;
    }
    uint32_t size = tsiz_size(ep->tsiz), pkts = tsiz_pkts(ep->tsiz);
    uint32_t take = MIN(len, size);
    if (take < len) {
        qemu_log_mask(LOG_GUEST_ERROR, "esp32s3_usb_otg: EP%d OUT: %u bytes for %u left\n",
                      n, len, size);
    }
    dma_write(ep->dma, data, take);
    ep->dma += take;
    size -= take;
    pkts = pkts ? pkts - 1 : 0;
    ep->tsiz = tsiz_make(size, pkts, ep->tsiz & ~((TSIZ_PKT_MASK << TSIZ_PKT_SHIFT) | TSIZ_SIZE_MASK));
    if (pkts == 0 || len < ep_mps(s, ep, n)) {
        ep->ctl &= ~EPCTL_EPENA;
        ep->nak = true;
        ep->intr |= EPINT_XFRC;
    }
    reply(s, 'A', n, NULL, 0);
    update_irq(s);
}

static void host_in(ESP32S3UsbOtgState *s, int n, uint32_t want)
{
    ESP32S3UsbOtgEp *ep = &s->in[n];
    if (ep->ctl & EPCTL_STALL) {
        reply(s, 'T', n, NULL, 0);
        return;
    }
    if (!(ep->ctl & EPCTL_EPENA) || ep->nak) {
        reply(s, 'N', n, NULL, 0);
        return;
    }
    uint8_t buf[1024];
    uint32_t size = tsiz_size(ep->tsiz), pkts = tsiz_pkts(ep->tsiz);
    uint32_t len = MIN(MIN(size, ep_mps(s, ep, n)), MIN(want, sizeof(buf)));
    dma_read(ep->dma, buf, len);
    ep->dma += len;
    size -= len;
    pkts = pkts ? pkts - 1 : 0;
    ep->tsiz = tsiz_make(size, pkts, ep->tsiz & ~((TSIZ_PKT_MASK << TSIZ_PKT_SHIFT) | TSIZ_SIZE_MASK));
    if (pkts == 0) {
        ep->ctl &= ~EPCTL_EPENA;
        ep->nak = true;
        ep->intr |= EPINT_XFRC;
    }
    reply(s, 'A', n, buf, len);
    update_irq(s);
}

static void host_frame(ESP32S3UsbOtgState *s, uint8_t type, int n, const uint8_t *data,
                       uint16_t len)
{
    if (n >= ESP32S3_USB_OTG_EPS) {
        reply(s, 'T', n, NULL, 0);
        return;
    }
    switch (type) {
    case 'R':
        if (s->dctl & DCTL_SDIS) {
            reply(s, 'N', 0, NULL, 0);
            return;
        }
        s->setup_pending = false;
        s->gintsts |= GINTSTS_USBRST | GINTSTS_ENUMDNE;
        reply(s, 'A', 0, NULL, 0);
        break;
    case 'S':
        if (len != 8 || n != 0) {
            reply(s, 'T', n, NULL, 0);
            return;
        }
        if (s->out[0].ctl & EPCTL_EPENA) {
            deliver_setup(s, data);
        } else {
            memcpy(s->pending_setup, data, 8);
            s->setup_pending = true;
        }
        reply(s, 'A', 0, NULL, 0);
        break;
    case 'O':
        host_out(s, n, data, len);
        return;
    case 'I':
        host_in(s, n, len);
        return;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "esp32s3_usb_otg: link frame type 0x%02x\n", type);
        reply(s, 'T', n, NULL, 0);
        return;
    }
    update_irq(s);
}

static int chr_can_receive(void *opaque)
{
    ESP32S3UsbOtgState *s = opaque;
    return sizeof(s->rx) - s->rx_len;
}

static void chr_receive(void *opaque, const uint8_t *buf, int size)
{
    ESP32S3UsbOtgState *s = opaque;
    memcpy(s->rx + s->rx_len, buf, size);
    s->rx_len += size;
    for (;;) {
        if (s->rx_len < 4) {
            return;
        }
        uint16_t len = s->rx[2] | (s->rx[3] << 8);
        uint32_t data_len = s->rx[0] == 'I' ? 0 : len;
        if (4 + data_len > sizeof(s->rx)) {
            qemu_log_mask(LOG_GUEST_ERROR, "esp32s3_usb_otg: link frame of %u bytes\n", len);
            s->rx_len = 0;
            return;
        }
        if (s->rx_len < 4 + data_len) {
            return;
        }
        host_frame(s, s->rx[0], s->rx[1], s->rx + 4, len);
        memmove(s->rx, s->rx + 4 + data_len, s->rx_len - 4 - data_len);
        s->rx_len -= 4 + data_len;
    }
}

/* ---------------------------------------------------------------- registers */

static uint64_t ep_read(ESP32S3UsbOtgEp *ep, hwaddr reg, bool is_in)
{
    switch (reg) {
    case EPCTL:
        return ep->ctl | (ep->nak ? EPCTL_NAKSTS : 0);
    case EPINT:
        return ep->intr;
    case EPTSIZ:
        return ep->tsiz;
    case EPDMA:
        return ep->dma;
    case DTXFSTS:
        return is_in ? 0x100 : 0;     /* plenty of TX FIFO space */
    default:
        return 0;
    }
}

static void ep_write(ESP32S3UsbOtgState *s, ESP32S3UsbOtgEp *ep, int n, bool is_in,
                     hwaddr reg, uint32_t v)
{
    switch (reg) {
    case EPCTL: {
        bool was_enabled = ep->ctl & EPCTL_EPENA;
        ep->ctl = v & ~EPCTL_ACTIONS;
        if (v & EPCTL_SNAK) {
            ep->nak = true;
            if (is_in) {
                ep->intr |= DIEPINT_INEPNE;
            }
        }
        if (v & EPCTL_CNAK) {
            ep->nak = false;
        }
        if ((v & EPCTL_EPDIS) && (was_enabled || (v & EPCTL_EPENA))) {
            ep->ctl &= ~EPCTL_EPENA;
            ep->intr |= EPINT_EPDISD;
        }
        if (!is_in && n == 0 && (ep->ctl & EPCTL_EPENA) && s->setup_pending) {
            deliver_setup(s, s->pending_setup);
        }
        break;
    }
    case EPINT:
        ep->intr &= ~v;
        break;
    case EPTSIZ:
        ep->tsiz = v;
        break;
    case EPDMA:
        ep->dma = v;
        break;
    }
    update_irq(s);
}

static uint64_t otg_read(void *opaque, hwaddr addr, unsigned size)
{
    ESP32S3UsbOtgState *s = opaque;

    if (addr >= DIEP0 && addr < DIEP0 + ESP32S3_USB_OTG_EPS * EP_STRIDE) {
        return ep_read(&s->in[(addr - DIEP0) / EP_STRIDE], (addr - DIEP0) % EP_STRIDE, true);
    }
    if (addr >= DOEP0 && addr < DOEP0 + ESP32S3_USB_OTG_EPS * EP_STRIDE) {
        return ep_read(&s->out[(addr - DOEP0) / EP_STRIDE], (addr - DOEP0) % EP_STRIDE, false);
    }
    if (addr >= DIEPTXF1 && addr < DIEPTXF1 + 4 * (ESP32S3_USB_OTG_EPS - 1)) {
        return s->dieptxf[(addr - DIEPTXF1) / 4];
    }
    switch (addr) {
    case GOTGCTL:   return s->gotgctl;
    case GOTGINT:   return s->gotgint;
    case GAHBCFG:   return s->gahbcfg;
    case GUSBCFG:   return s->gusbcfg;
    case GRSTCTL:   return GRSTCTL_AHBIDL;     /* resets and flushes finish at once */
    case GINTSTS:   return gintsts(s);
    case GINTMSK:   return s->gintmsk;
    case GRXFSIZ:   return s->grxfsiz;
    case GNPTXFSIZ: return s->gnptxfsiz;
    case GSNPSID:   return GSNPSID_VALUE;
    case GHWCFG1:   return GHWCFG1_VALUE;
    case GHWCFG2:   return GHWCFG2_VALUE;
    case GHWCFG3:   return GHWCFG3_VALUE;
    case GHWCFG4:   return GHWCFG4_VALUE;
    case GDFIFOCFG: return s->gdfifocfg;
    case DCFG:      return s->dcfg;
    case DCTL:      return s->dctl;
    case DSTS:
        return DSTS_ENUMSPD_FS48 |
               (((qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL)) & 0x3FFF) << 8);
    case DIEPMSK:   return s->diepmsk;
    case DOEPMSK:   return s->doepmsk;
    case DAINT:     return daint(s);
    case DAINTMSK:  return s->daintmsk;
    case DTHRCTL:   return s->dthrctl;
    case DIEPEMPMSK: return s->diepempmsk;
    case PCGCCTL:   return s->pcgcctl;
    default:
        return 0;
    }
}

static void otg_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    ESP32S3UsbOtgState *s = opaque;
    uint32_t v = value;

    if (addr >= DIEP0 && addr < DIEP0 + ESP32S3_USB_OTG_EPS * EP_STRIDE) {
        int n = (addr - DIEP0) / EP_STRIDE;
        ep_write(s, &s->in[n], n, true, (addr - DIEP0) % EP_STRIDE, v);
        return;
    }
    if (addr >= DOEP0 && addr < DOEP0 + ESP32S3_USB_OTG_EPS * EP_STRIDE) {
        int n = (addr - DOEP0) / EP_STRIDE;
        ep_write(s, &s->out[n], n, false, (addr - DOEP0) % EP_STRIDE, v);
        return;
    }
    if (addr >= DIEPTXF1 && addr < DIEPTXF1 + 4 * (ESP32S3_USB_OTG_EPS - 1)) {
        s->dieptxf[(addr - DIEPTXF1) / 4] = v;
        return;
    }
    switch (addr) {
    case GOTGCTL:   s->gotgctl = v; break;
    case GOTGINT:   s->gotgint &= ~v; break;
    case GAHBCFG:   s->gahbcfg = v; break;
    case GUSBCFG:   s->gusbcfg = v; break;
    case GRSTCTL:
        if (v & GRSTCTL_CSRST) {
            reset_core(s);
        }
        break;
    case GINTSTS:   s->gintsts &= ~(v & ~GINTSTS_DERIVED); break;
    case GINTMSK:   s->gintmsk = v; break;
    case GRXFSIZ:   s->grxfsiz = v; break;
    case GNPTXFSIZ: s->gnptxfsiz = v; break;
    case GDFIFOCFG: s->gdfifocfg = v; break;
    case DCFG:      s->dcfg = v; break;
    case DCTL:
        if (v & DCTL_SGONAK) {
            s->goutnak = true;
        }
        if (v & DCTL_CGONAK) {
            s->goutnak = false;
        }
        s->dctl = v & ~(DCTL_SGONAK | DCTL_CGONAK);
        break;
    case DIEPMSK:   s->diepmsk = v; break;
    case DOEPMSK:   s->doepmsk = v; break;
    case DAINTMSK:  s->daintmsk = v; break;
    case DTHRCTL:   s->dthrctl = v; break;
    case DIEPEMPMSK: s->diepempmsk = v; break;
    case PCGCCTL:   s->pcgcctl = v; break;
    default:
        qemu_log_mask(LOG_UNIMP, "esp32s3_usb_otg: write 0x%08x to 0x%03" HWADDR_PRIx "\n",
                      v, addr);
        break;
    }
    update_irq(s);
}

static const MemoryRegionOps otg_ops = {
    .read = otg_read,
    .write = otg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void otg_reset_hold(Object *obj, ResetType type)
{
    ESP32S3UsbOtgState *s = ESP32S3_USB_OTG(obj);

    reset_core(s);
    s->gahbcfg = s->gusbcfg = s->gintmsk = s->gotgctl = 0;
    s->dcfg = 0;
    s->dctl = DCTL_SDIS;
    s->diepmsk = s->doepmsk = s->daintmsk = s->diepempmsk = s->dthrctl = 0;
    s->rx_len = 0;
    update_irq(s);
}

static void otg_realize(DeviceState *dev, Error **errp)
{
    ESP32S3UsbOtgState *s = ESP32S3_USB_OTG(dev);

    /* The fork's main loop runs g_main_context_default_l, not glib's default context */
    qemu_chr_fe_set_handlers(&s->chr, chr_can_receive, chr_receive, NULL, NULL, s,
                             g_main_context_default_l, true);
}

static void otg_init(Object *obj)
{
    ESP32S3UsbOtgState *s = ESP32S3_USB_OTG(obj);

    memory_region_init_io(&s->iomem, obj, &otg_ops, s, TYPE_ESP32S3_USB_OTG, 0x40000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static Property otg_properties[] = {
    DEFINE_PROP_CHR("chardev", ESP32S3UsbOtgState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void otg_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->realize = otg_realize;
    rc->phases.hold = otg_reset_hold;
    device_class_set_props(dc, otg_properties);
}

static const TypeInfo otg_info = {
    .name = TYPE_ESP32S3_USB_OTG,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32S3UsbOtgState),
    .instance_init = otg_init,
    .class_init = otg_class_init,
};

static void otg_register_types(void)
{
    type_register_static(&otg_info);
}

type_init(otg_register_types)
