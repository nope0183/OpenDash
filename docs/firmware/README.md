# Firmware assets for the OpenDash web flasher

The manifests write one complete factory image at offset `0x0`:

| File | Flash layout |
| --- | --- |
| `OpenDash-v2.2.8-cyd_2usb-factory.bin` | bootloader `0x1000`, partitions `0x8000`, boot_app0 `0xE000`, app `0x10000` |
| `OpenDash-v2.2.8-cyd_ili9341-factory.bin` | same, with the ILI9341 app |

Individual components are kept for transparency and manual flashing:

| File | Offset | Origin |
| --- | ---: | --- |
| `bootloader.bin` | `0x1000` | PlatformIO build for `cyd_2usb`, v2.2.8 |
| `partitions.bin` | `0x8000` | `partitions_ota.csv`, v2.2.8 |
| `boot_app0.bin` | `0xE000` | Arduino-ESP32 framework (initial OTA selection) |
| `OpenDash-v2.2.8-cyd_2usb.bin` | `0x10000` | `pio run -e cyd_2usb`, v2.2.8 |
| `OpenDash-v2.2.8-cyd_ili9341.bin` | `0x10000` | `pio run -e cyd_ili9341`, v2.2.8 |

The `v2.2.8` images add SHFW passcode status, set/change, unlock, and reset
controls. They include both ST7789 and ILI9341 display variants.
The images also contain the Material You UI
(`src/ui_theme.h`), the ARGB renderer (`src/led_effects.h`), NeoPixelBus
hardware output for the LED strip, and persistent Ninebot pairing-key reuse.
SHA-256 hashes for the release images:

```text
798e01dbe24b26cfd3d225e5ad139e4f0c6eea7f05859c992cc25424cbbb6244  OpenDash-v2.2.8-cyd_2usb.bin
61fc08e5b8aa381373225634e4572daecb7361c549d525991484fb7717db5969  OpenDash-v2.2.8-cyd_2usb-factory.bin
c8bd3e8eea23314db1c92aab699ab3afe7a01bfda910bb34a8f2a98f1fad7862  OpenDash-v2.2.8-cyd_ili9341.bin
a3eb1bfd8a22f2d559ef5770c1c9f43981afc7c83a5331fdba9759154ae1442e  OpenDash-v2.2.8-cyd_ili9341-factory.bin
```

The factory images were assembled with:

```text
esptool.py --chip esp32 merge_bin \
  -o OpenDash-v2.2.8-cyd_2usb-factory.bin \
  --flash_mode dio --flash_freq 40m --flash_size 4MB \
  0x1000 bootloader.bin 0x8000 partitions.bin \
  0xe000 boot_app0.bin 0x10000 OpenDash-v2.2.8-cyd_2usb.bin
```

The second display variant shares the bootloader and partition table; only the
application image differs. SHA-256 sums for all files are in
[`SHA256SUMS.txt`](SHA256SUMS.txt).

The binaries are distributed under the same terms as the upstream project.
