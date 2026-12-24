# ESP32-S3: UART1, USB OTG device mode and GPIO trace

Additions to the `esp32s3-picsimlab` machine, written to run the ESP32-S3 of an
Arduino UNO R4 WiFi (Wi-Fi, a UART link to the board's RA4M1, and the board's
USB-C port, which the ESP32-S3 drives through its USB OTG) without PICSimLab.

| Option | What it connects |
| --- | --- |
| `-serial X` (first) | UART0 |
| `-serial Y` (second) | UART1 |
| `-chardev socket,id=usbhost,...` | the USB OTG controller's host (below) |
| `ESP32S3_GPIO_TRACE=1` (environment) | prints every GPIO output change on stderr |

## USB OTG

`hw/usb/esp32s3_usb_otg.c` models the DWC2 core in device mode with Buffer DMA,
the mode TinyUSB (`dcd_dwc2.c`) uses on the ESP32-S3, enough for ESP-IDF's
`esp_tinyusb` to enumerate and run CDC-ACM and HID. The USB host is a program on
the chardev named `usbhost`; the frames are described at the top of the model.
Without that chardev the controller is still there, with nothing attached.

`usb_host.py` is such a host. It resets the bus, enumerates, prints the
descriptors, and then plays a PC: CDC-ACM line coding and DTR, HID feature and IN
reports.

```sh
qemu-system-xtensa -M esp32s3-picsimlab -L pc-bios \
  -drive file=flash.bin,if=mtd,format=raw \
  -chardev socket,id=usbhost,host=127.0.0.1,port=5800,server=on,wait=off \
  -display none -monitor none -serial stdio &
python3 contrib/esp32s3/usb_host.py 5800 --seconds 30
```

Not modelled: the Slave-mode FIFOs, Scatter/Gather DMA, isochronous transfers,
SOF, suspend and resume, host mode, OTG negotiation, and the USB-Serial-JTAG.
