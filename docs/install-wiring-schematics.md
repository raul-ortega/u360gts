# Wiring Schematics

## Flip32

![](img/flip32_wiring.png)

![](img/flip32_wiring_full_schema.png)

## Naze32

![](img/Naze32_wiring.png)

### Rev6 boards

Naze32 Rev6 boards might fail to receive telemetry due to the USB-Serial chip blocking communications; you may need to cut two traces on the board as reported by [jelle737 on RCGroups](https://www.rcgroups.com/forums/showpost.php?p=38456993&postcount=9). You will then have to use an external USB-Serial/FTDI adapter to connect to the board's UART1 instead of the usual Micro-USB connector.

![](img/Naze32_rev6_cut_traces.jpg)

## Bluepill

![](img/bluepill_wiring.png)

### External magnetometer (Bluepill)

The BLUEPILL build reads the magnetometer over **I2C2: PB10 (SCL) and PB11 (SDA)**.
When wiring an external compass module:

- Connect **SCL to PB10** and **SDA to PB11**, plus **3.3 V** and **GND**.
- A common mistake is wiring the compass to **PB6/PB7 (I2C1)**: this build does not
  use that bus for the magnetometer, so the sensor will never be detected.
- Only **QMC5883L** and **HMC5883L** chips are supported on BLUEPILL (see
  [compass configuration](configuration-compass.md)). Many cheap "compass modules"
  contain unsupported chips (e.g. AK8963 inside MPU-9250 boards, LSM303 or QMC5883P).
- Bluepill clones usually do not populate I2C pull-up resistors. Most compass modules
  include them onboard; if yours does not, add ~4.7 kΩ pull-up resistors from SDA to
  3.3 V and from SCL to 3.3 V.
- To check which devices respond on the bus, run the `i2c_scan` command in the CLI
  (Configurator → CLI tab), and `status` to see whether a magnetometer was detected.

## Ariel'S PDB for Bluepill

![](img/PDB_bluepill_top.png)
![](img/PDB_bluepill_bottom.png)

## SP Racing F3

![](img/u360gts_spracingf3_wiring_schematics.png)

## CC3D

The CC3D is a supported build target, but there is no official wiring diagram.
The following pin map was compiled from community testing in
[issue #73](https://github.com/raul-ortega/u360gts/issues/73), together with
the [CC3D schematic PDF](https://github.com/raul-ortega/u360gts/files/4240762/CC3D.Schematic.pdf)
shared there. Credits to @atomiclama, @arf-it and @WizzX-FPV, who tested the
connections below. Double-check against your board revision before powering up.

### Programming and configuration

The CC3D's USB port cannot be used to flash or configure u360gts. Flash the
firmware with an external ST-LINK programmer (an Arduino Nano flashed as
ST-LINK/V2 works) using the ST Flash Loader, as described in
[this community guide](http://sgeorgiev.com/blog/tag/openpilot-cc3d/).
Afterwards, configure the tracker over UART1 (main port) or the soft-serial port.

### Wiring map

| Function | Connector / pins | Notes |
|---|---|---|
| Magnetometer + OLED display (I2C) | Flex port: pin 3 (SCL), pin 4 (SDA) | Tested by the community. The flex port works as I2C unless USART3 is used — USART3 and I2C cannot be used at the same time. For supported magnetometer chips see [compass configuration](configuration-compass.md) |
| Bluetooth telemetry | Main port: pin 3 (TX), pin 4 (RX) | UART1, through the board's on-board inverter |
| GPS (soft serial) | RX port (8-pin RC_Input): pin 4 (SoftSerial1 TX), pin 5 (SoftSerial1 RX) | Available when the port works in RX_PPM/RX_SERIAL mode; soft serial is limited to 19200 baud |
| RSSI | RX port: pin 8 | RSSI_ADC feature, 0–3.3 V input |
| MENU / HOME buttons | GPIOB pin 8 (MENU), GPIOB pin 9 (HOME) | The firmware reads these GPIOs on every target (active low); check the schematic for where PB8/PB9 are exposed on your board. See [buttons](buttons.md) |
| Pan / tilt servos | 6-pin RC_Output connector | Output assignment via `pan_pin` / `tilt_pin` (configurator / CLI; defaults pan=0, tilt=1). Issue #73 reports channels 3 (tilt) and 4 (pan) — not confirmed by testing |
