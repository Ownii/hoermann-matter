# hoermann-matter

Minimal Matter firmware (esp-matter, Matter over Wi-Fi) for the TyNet RS485 bridge (ESP32-S3) in a Hörmann garage door drive.

## Setup

Toolchain: ESP-IDF v6.0.2 in `/Library/Repos/esp` (target esp32s3). `espressif/esp_matter` 1.6.1~1 is fetched from the component registry on the first build. Activate in every new shell:

```sh
export IDF_TOOLS_PATH=/Library/Repos/esp/.espressif TMPDIR=/Library/Repos/temp IDF_CCACHE_ENABLE=1 CCACHE_DIR=/Library/Repos/esp/.ccache
. /Library/Repos/esp/esp-idf/export.sh
```

Once per checkout, create the secrets (gitignored) or restore them from the backup:

```sh
tools/gen_secrets.sh
```

`secrets/ota_signing_key.pem` signs the OTA images, `secrets/chip_project_config.h` holds the Matter setup code. **Back up `secrets/`:** a board only accepts OTA images signed with the key of its running firmware; without the key only flashing over USB is left.

## Build

```sh
make fw              # firmware, build/hoermann-matter.bin (signed)
make fw-sim          # test firmware, build-sim/: bus traffic over USB instead of RS485
make test e2e        # host tests, no ESP toolchain needed
make fuzz            # random door commands against a model of the drive
```

Run `make fuzz` after tuning the assumptions about the drive in `components/core/src/hoermann.cpp`. It fails if an impulse would start a standing door.

## First flash over USB

Hold BOOT while plugging in USB-C, then:

```sh
esptool flash-id     # must report at least 4 MB
idf.py -B build -p /dev/cu.usbmodem* erase-flash flash
```

Unplug and replug without BOOT, then `idf.py -B build -p /dev/cu.usbmodem* monitor`. The boot log shows the QR code payload (`SetupQRCode`) and the manual pairing code. `erase-flash` removes leftovers of the previous firmware; it also deletes pairing and Wi-Fi data, so leave it out when reflashing.

The same port is a console. To join Wi-Fi without BLE commissioning:

```
matter esp wifi connect <ssid> <psk>
```

## Test without a drive

Flash the `make fw-sim` build (as above, with `-B build-sim`), close the monitor and let the simulator play the drive over USB:

```sh
uv run --with pyserial tools/hoermann_sim.py --serial /dev/cu.usbmodem…
```

It takes `remote open|close|stop`, `light`, `quiet <seconds>` and `q`. This firmware does not use RS485, so it does not work in the drive.
