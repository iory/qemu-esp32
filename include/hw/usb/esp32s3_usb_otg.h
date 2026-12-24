/*
 * ESP32-S3 USB OTG (Synopsys DWC2) in device mode, Buffer DMA, with the USB host
 * outside QEMU on a chardev. See hw/usb/esp32s3_usb_otg.c for the link protocol.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_USB_ESP32S3_USB_OTG_H
#define HW_USB_ESP32S3_USB_OTG_H

#include "hw/sysbus.h"
#include "chardev/char-fe.h"

#define TYPE_ESP32S3_USB_OTG "esp32s3.usb_otg"
OBJECT_DECLARE_SIMPLE_TYPE(ESP32S3UsbOtgState, ESP32S3_USB_OTG)

#define ESP32S3_USB_OTG_EPS 7
#define ESP32S3_USB_OTG_LINK_MAX (4 + 1024)

typedef struct {
    uint32_t ctl;
    uint32_t intr;
    uint32_t tsiz;
    uint32_t dma;
    bool nak;               /* NAK status, set by SNAK and cleared by CNAK */
} ESP32S3UsbOtgEp;

struct ESP32S3UsbOtgState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq irq;
    CharBackend chr;

    uint32_t gotgctl, gotgint, gahbcfg, gusbcfg, gintsts, gintmsk;
    uint32_t grxfsiz, gnptxfsiz, gdfifocfg, dieptxf[ESP32S3_USB_OTG_EPS];
    uint32_t dcfg, dctl, diepmsk, doepmsk, daintmsk, dthrctl, diepempmsk, pcgcctl;
    ESP32S3UsbOtgEp in[ESP32S3_USB_OTG_EPS];
    ESP32S3UsbOtgEp out[ESP32S3_USB_OTG_EPS];
    bool goutnak;

    /* A SETUP that came while EP0 OUT was not armed for it */
    uint8_t pending_setup[8];
    bool setup_pending;

    /* Link input being assembled */
    uint8_t rx[ESP32S3_USB_OTG_LINK_MAX];
    uint32_t rx_len;
};

#endif
