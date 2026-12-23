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

A controller that pairs over IP only (such as the Go controller) needs the board on Wi-Fi first: use this command, or pair with Google or Apple Home and open a pairing window for the controller there.

## Update over Wi-Fi

```sh
make fw
tools/ota_push.sh <board ip>            # or: tools/ota_push.sh <board ip> build-sim/hoermann-matter.bin
```

This takes roughly a minute. There is no password; the board checks the signature. Older signed images are accepted too. A refused or broken upload changes nothing, just try again:

| Answer | Meaning |
|---|---|
| `200` | Installed. The board restarts as soon as the door stands (if it reports a movement for 5 minutes without a break, it no longer waits). |
| `409` | Not now: the door moves or has just got a command, the running firmware is still on trial, or an installed update waits for its restart. The text says which. |
| `408` | The upload took longer than 10 minutes. |
| `413` | `Content-Length` is missing, or the file is larger than the slot (1.9 MB). |
| `400` | Upload incomplete, not a firmware image, damaged, or not signed with the key of this board. |

After the restart, the new firmware is on trial. It stays once Wi-Fi, Matter, the bus to the drive and the update server have all run for a minute without a break. If that minute has not begun within 5 minutes or is interrupted after that, or if the firmware crashes, hangs or loses power during the trial, the board goes back to the previous firmware. Pairing and Wi-Fi data are kept either way.

- **Without a drive, the normal firmware goes back after 5 minutes**, because the bus is down. On the desk, install the `make fw-sim` image and run the simulator, or flash over USB: such an image is not on trial.
- The `fw-sim` image does not work in the drive. If you install it there by mistake, it goes back by itself.
- Log (`ota:`): `new firmware on trial: wifi 1, matter 1, bus 0, server 1` shows what is missing (0), then `new firmware works, keeping it` or `new firmware does not work, going back to the previous one`.

## Factory reset

Hold BOOT for 10 seconds while the board runs. This deletes pairing and Wi-Fi data and restarts the board; the firmware stays. If the door moves, the reset waits until it stands.

A new firmware on trial does not survive this: the board also goes back to the previous firmware. If an installed update still waits for its restart, the reset starts it. Then pair the board within 5 minutes, or it goes back too, because Wi-Fi is missing.

## Test without a drive

Flash the `make fw-sim` build (as above, with `-B build-sim`), close the monitor and let the simulator play the drive over USB:

```sh
uv run --with pyserial tools/hoermann_sim.py --serial /dev/cu.usbmodem…
```

It takes `remote open|close|stop`, `light`, `quiet <seconds>` and `q`. This firmware does not use RS485, so it does not work in the drive.
