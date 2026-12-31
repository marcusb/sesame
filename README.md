# Sesame

Sesame is an after-market firmware for the Genie 1155 garage door opener.
It also likely works with other models that utilize the same iDCM circuit
board.

This garage opener is supposed to be controllable over the network with the
Aladdin Connect app. However it appears to no longer work, probably because
of some breaking API change and the opener having reached end-of-life.
Hence the need for Sesame.

The Sesame firmware restores network control functionality, and can be
conveniently integrated into your home automation system. It does not
communicate outside of your local network, just the way you like it for
a security-sensitive application like a garage door.

## Features

* Matter, MQTT and HTTP protocol support
* Built-in WiFi access point for initial configuration
* Over-the-air updates

## Installation

![iDCM board](docs/idcm_board.jpg)

### Pre-requisites

Software:

* OpenOCD 0.12 or later
* protoc, the Protobuf compiler

Hardware:

* [TC2050-IDC-050] 10-pin cable to connect to the Cortex debug interface
* JTAG board with a 10-pin Cortex debug header, such as the [Tigard]

Optional but useful:

* [TC2030-PKT] 6-pin cable for serial console
* USB-to-TTL serial port adapter (you can also use the Tigard for this)

### First-time install

To install Sesame, you will use the Cortex debugger and OpenOCD
to write the firmware image to the flash memory of the MW300 module.

1. Clone this repository with the submodules (`git clone --recursive` or `git submodule update --init`)
1. Disconnect the header cable and remove the iDCM board from the unit.
1. Connect the push-pin connector of the 10-pin cable to header J7 on the iDCM board,
   and the other end to the Cortex debug interface on the Tigard.
1. (optional) Connect the 6-pin UART cable to header J3 on the iDCM board, and the other end
   to a USB-to-TTL serial converter (3.3V only). NOTE: The serial converter must supply 3.3V only.
1. Configure the Tigard for JTAG mode and 3.3V.
1. Connect Tigard to your computer.
1. (optional) If you connected the UART interface, you can now look at logs from the device
   in your terminal of choice, eg `minicom -D /dev/ttyUSB0 -b 115200`.
   At this point you should see the console output from the factory firmware.

Build the firmware according to the [build instructions](./docs/development.md).
Use this command to write all the components to flash: the partition table, boot loader, WiFi firmware,
and Sesame.
```sh
./tools/OpenOCD/flashprog.py -l boards/arm/marvell_mw302/flash-layout.txt \
  --boot2 mw320_sdk/mw320_matter_flash/Matter/boot2.bin \
  --wififw mw320_sdk/mw320_matter_flash/Matter/mw32x_uapsta_W14.88.36.p172.bin \
  --mcuboot build/mcuboot/zephyr/mcuboot.bin \
  --image-0 build/sesame/sesame.bin -r
```

After successful flash, the device should reboot and sound the buzzer. Logs from Sesame
should appear on the serial console.

Future firmware upgrades can be done over the air, so this procedure is only required the first time.

### Setup

Upon first-time install, the device will start a WiFi access point named `sesame`
and listen for HTTP connections at `192.168.4.1`. After connecting to the AP,
you can configure various settings as below. The REST API uses protobuf-encoded requests
(not JSON). Settings are stored in a flash partition in the same protobuf format, which
keeps things simple.

First, set up WiFi parameters:
```sh
echo 'hostname: "sesame", ssid: "MY_WIFI", security: 2, password: "seekrit"' \
  | protoc --encode=NetworkConfig proto/app_config.proto \
  | curl --data-binary @- -H content-type:application/protobuf -v \
  'http://192.168.4.1/cfg/network'
```
The device will reboot, connect to the configured network, and obtain an IP address via DHCP.
You will use its assigned IP address in the next steps (it is also logged on the serial console).

If using MQTT (replace `http://sesame` with your device's IP or hostname):
```sh
echo 'enabled: true, broker_host: "mqtt.example.org", broker_port: 1883, client_id: "sesame", username: "sesame", password: "seekrit", prefix: "sesame"' \
  | protoc --encode=MqttConfig proto/app_config.proto \
  | curl --data-binary @- -H content-type:application/protobuf -v \
  'http://sesame/cfg/mqtt'
```

Sesame can be configured to log to a syslog server.
```sh
echo 'syslog_config: { enabled: true, syslog_host: "log.example.org", syslog_port: 514 }' \
  | protoc --encode=LoggingConfig proto/app_config.proto \
  | curl --data-binary @- -H content-type:application/protobuf -v \
  'http://sesame/cfg/logging'
```

### PIC Door Controller Firmware Update

Sesame requires an updated firmware for the PIC MCU found on the board. Older firmwares use an incompatible protocol. To upgrade the on-board PIC16 microcontroller from factory firmware over HTTP:

1. Download the Aladdin Connect vendor firmware package `idcm01.uif` from Dropbox:
   ```sh
   curl -X POST https://content.dropboxapi.com/2/files/download \
     --header "Authorization: Bearer ALIWZEPFYJAAAAAAAADk0klpAXQ5iO2TQkZnIkkiSIMhhvlwl_b7lGnRuipmFJPW" \
     --header "Dropbox-API-Arg: {\"path\":\"/pkg_00060/idcm01.uif\"}" \
     -o idcm01.uif
   ```

2. Unpack `idcm01.uif` using `tools/unpack-ota-img.py`:
   ```sh
   python3 tools/unpack-ota-img.py idcm01.uif
   ```
   This generates `idcm01.uif.dsfw.bin`, which is the Intel HEX firmware image PIC16 door controller.

3. Upload the firmware to Sesame's `/picupdate` endpoint:
   ```sh
   curl -X POST --data-binary @idcm01.uif.dsfw.bin \
     -H "Content-Type: text/plain" \
     http://sesame/picupdate
   ```
   Sesame will put the PIC into its serial bootloader, flash the updated firmware, and reset the PIC.

### Matter pairing

Sesame supports Matter over Wi-Fi, allowing integration with Apple Home, Google Home, Home Assistant, and other Matter ecosystems.

When the device connects to Wi-Fi and is not yet commissioned, it automatically opens a commissioning window. To pair Sesame with your Matter controller, open `http://sesame/matter` in any web browser on your phone or desktop:
- The page renders the scannable QR code directly on screen alongside the manual pairing code.
- It also displays the list of currently commissioned Matter fabrics (e.g. Apple Home, Google Home, Home Assistant).

Alternatively, you can query the `/matter/info` HTTP endpoint:
```sh
curl http://sesame/matter/info
```
When not commissioned to a Matter fabric, this returns:
```json
{
    "fabrics": [],
    "setup": {
    "commissioning_open": true,
    "manual_pairing_code": "34970112332",
    "qr_code": "MT:-24J042C00KA0648G00"
    }
}
```
Pairing codes are also printed to the serial console.
(Once the device is paired to a Matter fabric, pairing codes for commissioning other fabrics are obtained from the first fabric's controller instead, or by clicking "Open Commissioning" on `http://sesame/matter`.)


### Firmware update (OTA)

To update the firmware, Sesame employs an active-passive partition scheme (Direct-XIP with revert), so that the upgrade image is written to the secondary partition. The new image can then be tested before confirming (promoting) it.

The recommended way to perform an OTA update is using the provided `tools/ota.py` script:

```sh
# Perform an upgrade and automatically promote after successful boot:
uv run tools/ota.py upgrade sesame --promote

# Upgrade without promoting (runs in test mode until next reboot or promotion):
uv run tools/ota.py upgrade sesame

# Manually promote a running test image:
uv run tools/ota.py promote sesame

# Specify custom signed image or port:
uv run tools/ota.py upgrade sesame --image build/sesame/zephyr/zephyr.signed.bin --port 8000
```

The script:
1. Queries the `/version` HTTP endpoint on the target device to inspect current running version, active slot (`0`, `1`, or `"none"` for RAM load), and confirmation status.
2. Reads the MCUboot header of the target firmware image to extract the target version.
3. Starts a temporary HTTP server hosting the signed image.
4. Sends the upgrade request protobuf to `/fwupgrade`.
5. Waits for the device to download the binary and reboot.
6. Verifies the new firmware version, slot, and confirmation state.
7. Promotes the image if `--promote` is specified (or when using `tools/ota.py promote`).

#### Manual update via curl

Alternatively, you can perform the update manually. First serve the signed image (e.g. `zephyr.signed.bin`) on a local HTTP server, then send the fetch request:
```sh
echo 'url: "http://sesame/zephyr.signed.bin"' \
  | protoc --encode=FirmwareUpgradeFetchRequest proto/api.proto \
  | curl --data-binary @- -H content-type:application/protobuf -v \
  'http://sesame/fwupgrade'
```

Following a successful update, the device will reboot into the new image. Verify status via `/version`:
```sh
curl http://sesame/version
```

Once verified, finalize the upgrade by promoting the image:
```sh
curl -X POST 'http://sesame/promote'
```

### Matter commissioning recovery

If the commissioning window expires before pairing completes (controller
gives up, network glitch, etc.), re-open it without rebooting:

```sh
curl -X POST 'http://sesame/matter/commission'
```

The serial log will print a fresh `Manual pairing code:` line.

To factory-reset just Matter state (wipe all fabrics and start over),
without losing WiFi/MQTT configuration:

```sh
curl -X POST 'http://sesame/matter/reset'
```

The device reboots and comes back uncommissioned, with the commissioning
window automatically open for 15 minutes.

### LEDs and buttons

The opener has two physical buttons and corresponding LEDs:
* WiFi button (blue). Pressing this launches access point mode.
* OTA button (gray). Short press reboots the device; long press (3 s) saves a diagnostic dump and reboots.

Diagnostic LED patterns:

| Pattern    | WiFi LED     | OTA LED  |
| --------- | -----------  | -------- |
| Blinking green | Connecting | Main firmware image running |
| Solid green    | Connected  | - |
| Blinking blue  | AP enabled | Test firmware image running |

Pressing the WiFi button starts the built-in access point (SSID `Sesame`, no password).
This is useful if you accidentally applied a bad network configuration.

## Development

See [docs/development.md](docs/development.md) for build instructions.

## References

For hardware details see [this doc](docs/teardown.md).

[TC2030-PKT]: https://www.tag-connect.com/product/tc2030-pkt-6-pin-cable-with-legs-for-use-with-microchip-pickit-3
[TC2050-IDC-050]: https://www.tag-connect.com/product/tc2050-idc-050
[Tigard]: https://github.com/tigard-tools/tigard
