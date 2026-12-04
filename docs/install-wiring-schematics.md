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
