# hoermann-matter

<img src="docs/images/board-on.png" alt="Illustration of the RS485 bridge" width="240">

Minimal Matter firmware (esp-matter, Matter over Wi-Fi) for the [TyNet RS485 bridge](https://shop.tynet.eu/rs485-bridge-diy-hoermann-home-assistant-adapter-esp32-s3-dev-board) (ESP32-S3) in a Hörmann garage door drive (series 4).

Private hobby project, not affiliated with Hörmann or TyNet, not certified, no warranty. It moves a real door: use it at your own risk and leave the safety devices of the drive active. Anyone who can control your smart home, including voice assistants and scenes such as "open all blinds", can open the garage.

## What it does

- The door is a Matter window covering: open, close, stop and go to a position in %. Movements by wall button or remote are reported too.
- The lamp of the drive is an on/off light.
- Not supported: venting position, half-open position, drives older than series 4.

Tested in a SupraMatic 4 with Google Home and a custom Matter controller. Apple Home is untested.

## Setup

Toolchain: [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/v6.0.2/esp32s3/get-started/index.html) v6.0.2 for the esp32s3. `espressif/esp_matter` 1.6.1~1 is fetched from the component registry on the first build. Activate in every new shell:

```sh
. <path to esp-idf>/export.sh
```

Once per checkout, create the secrets (gitignored) or restore them from the backup:

```sh
tools/gen_secrets.sh
```

`secrets/ota_signing_key.pem` signs the OTA images, `secrets/chip_project_config.h` holds the Matter setup code. **Back up `secrets/`:** a board only accepts OTA images signed with the key of its running firmware; without the key only flashing over USB is left.

Everybody builds their own firmware. Do not share built images: the setup code can be read from the file, and a board with your image only accepts updates signed with your key.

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
esptool read-flash 0 ALL stock.bin     # backup, restore with: esptool write-flash 0 stock.bin
idf.py -B build -p /dev/cu.usbmodem* erase-flash flash
```

If a command cannot connect, the previous one has left download mode: repeat the step with BOOT. With more than one `/dev/cu.usbmodem*`, write out the port.

Unplug and replug without BOOT, then `idf.py -B build -p /dev/cu.usbmodem* monitor`. The boot log shows the QR code payload (`SetupQRCode`) and the manual pairing code. `erase-flash` removes leftovers of the previous firmware; it also deletes pairing and Wi-Fi data, so leave it out when reflashing.

### Pairing

An unpaired board accepts pairing only for 15 minutes after power-on.

- **Google Home:** Google only pairs uncertified devices that are registered in your own account. Everybody who uses this firmware has to do this once, before pairing:
  1. Open the [Google Home Developer Console](https://console.home.google.com) with the account of your Google Home app and create a project.
  2. *Add Matter integration*: product name `RS485 Hörmann Garagentor`, device type *Window Covering* (*Blinds*, in German *Jalousien*), vendor ID `0xFFF1` (a test ID, not an Alliance-issued one), product ID `0x8000`. *Save & continue*. Optional product images: `docs/images/board-off.png` (before setup) and `board-on.png` (set up).
  3. If you already have an integration with these IDs, use that one: each combination may only exist once.

  You also need a Google hub (for example a Nest Hub) in the same home.
- **Apple Home:** accept the warning about an uncertified accessory.

When the last pairing is removed, the board accepts a new one for 15 minutes, but only over the Wi-Fi it is on. Pairing over Bluetooth, as for another Wi-Fi, needs a power cycle.

The USB port is a console. To join Wi-Fi without BLE commissioning:

```
matter esp wifi connect <ssid> <psk>
```

A controller that pairs over IP only needs the board on Wi-Fi first: use this command, or pair with Google or Apple Home and open a pairing window for the controller there.

## Install in the drive

**Never connect USB-C while the board is plugged into the drive.** TyNet warns against it.

1. Switch off the drive, plug the board directly into its bus socket, switch on the drive. An adapter such as HAP1 has to go: it translates to the bus of older drives, which this firmware does not speak.
2. Start the bus scan (registration of the device) as described in the manual of the drive.
3. Check that Matter shows the real position of the door.
4. Keep the door in sight for the first movements.

The firmware contains assumptions about the drive. Measure them, correct the constants, put the measured times into the drive model at the top of `test/host/fuzz_door.cpp`, then run `make fuzz`:

| Measure | Constant |
|---|---|
| Interval of the status reports while the door moves | `kRecentMs` (must be longer) |
| Stop until the door is reported as standing | `kRunDownMs` (just above it) |
| Open/close until the movement is reported | `kDoorStartMs` (must be longer) |
| Fastest travel, as a share of the whole way per ms | `kFastestDoorPerMs` |
| Lamp key until the light is reported | `kLampReportMs` (must be longer) |
| Longest silence on the bus in standby | `kBusSilenceMs` (must be longer) |

They are in `components/core/src/hoermann.cpp`. In the log, `hcp:` shows when the bus comes up or goes down, with counters of good and rejected frames and UART errors.

## Update over Wi-Fi

**Not yet tested in a real drive:** the pause described below has only passed tests without a drive. Without it, the drive dropped the board during an update until its next power cycle. Stay near the drive for the first update.

```sh
make fw
tools/ota_push.sh <board ip>            # or: tools/ota_push.sh <board ip> build-sim/hoermann-matter.bin
```

Before the update, the board asks the drive for a pause: the drive would otherwise drop a device that does not answer, until its next power cycle. During the pause, commands from the apps are ignored; wall button and remote work. If the drive does not agree, nothing is installed. `tools/ota_push.sh --force ...` installs anyway. The drive then probably drops the board, so the new firmware may pass its trial without the bus. Wait until the log says that it is kept, and only then switch the drive off and on: a power cycle during the trial brings back the previous firmware.

This takes less than a minute. There is no password; the board checks the signature. Older signed images are accepted too. The board answers with what happened: `200` means installed, any other answer means that nothing changed, so just try again. It restarts as soon as the door stands (if it reports a movement for 5 minutes without a break, it no longer waits).

After the restart, the new firmware is on trial. It stays once Matter has started and Wi-Fi, the bus to the drive and the update server have been up for a minute without a break. If that minute has not begun within 5 minutes or is interrupted after that, or if the firmware crashes, hangs or loses power during the trial, the board goes back to the previous firmware. Pairing and Wi-Fi data are kept either way.

- **Without a drive, the normal firmware goes back after 5 minutes**, because the bus is down. On the desk, install the `make fw-sim` image and run the simulator, or flash over USB: such an image is not on trial.
- To go from the test firmware to the normal one on the desk, use `idf.py -B build -p <port> flash` without `erase-flash`. Pairing is kept.
- During the trial, the log (`ota:`) shows what is up (1) and what is missing (0), and then the result. Read it with `idf.py -B build -p <port> monitor --no-reset`: without `--no-reset`, the monitor restarts the board, and that ends the trial.
- **Did the update stay?** About 7 minutes after the upload, read the software version over Matter (`SoftwareVersionString`), for example with the device details of a Matter controller. It is the git version of the build, with `-sim` for the test firmware. Commit before `make fw`, otherwise the version stays the same.

## Log

`http://<board ip>/log` shows the last 6 kB of warnings, errors and messages of the door, the bus and updates. Everybody in the network can read it; the setup code and the Wi-Fi password are not in it. The log survives a crash or an update, but not a power cut.

The last crash stays until the next one, also without power. This turns its backtrace into lines of code, with the `.elf` of exactly that build (keep `build/hoermann-matter.elf` of what is installed in the drive):

```sh
xtensa-esp32s3-elf-addr2line -pfiCe build/hoermann-matter.elf <addresses>
```

## Factory reset

First remove the board in every app and controller, while it is still online: afterwards, Google Home only removes it if you open the device through the settings of the home. Then hold BOOT for 10 seconds while the board runs. This deletes pairing and Wi-Fi data and restarts the board; the firmware stays. If the door moves, the reset waits until it stands.

A new firmware on trial does not survive this: the board also goes back to the previous firmware. If an installed update still waits for its restart, the reset starts it. Then pair the board within 5 minutes, or it goes back too, because Wi-Fi is missing.

## Test without a drive

Flash the `make fw-sim` build (as above, with `-B build-sim`), close the monitor and let the simulator play the drive over USB:

```sh
uv run --with pyserial tools/hoermann_sim.py --serial /dev/cu.usbmodem…
```

The test firmware has a console command `crash` to try the log. The simulator takes `remote open|close|stop`, `light`, `quiet <seconds>`, `power` and `q`. Like the drive, it drops a board that stops answering without a pause, for example after a reset by hand; `power` is the power cycle that brings it back. This firmware does not use RS485, so it does not work in the drive. The simulator also shows the log of the firmware (`--log <file>` keeps all of it, including Matter), and reconnects when the board restarts.

## License and credits

[MIT](LICENSE). The protocol code in `components/core` is ported from [esphome-hcpbridge](https://github.com/14yannick/esphome-hcpbridge) (MIT, by Jochen Scheib and contributors), which builds on [HCPBridgeMqtt](https://github.com/Gifford47/HCPBridgeMqtt) by Gifford47 and [HCPBridge](https://github.com/hkiam/HCPBridge) by hkiam. The pause handshake follows the work of RaHehl. Details are in [`components/core/NOTICE`](components/core/NOTICE).

The libraries fetched by the build have their own licenses, mostly Apache 2.0.
