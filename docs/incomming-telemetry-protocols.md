## INCOMING TELEMETRY: PROTOCOLS

The u360gts firmware is an antenna tracker control system capable of decoding the most popular radio control telemetry protocols.

When you're out in the field, all you need to do is change the protocol and transmission speed (baud rate) through the configuration menu on the OLED display.

### Supported Protocols

- MFD
- GPS_TELEMETRY (direct NMEA from a GPS device)
- MAVLINK (v1 & v2)
- RVOSD
- FRSKY_D
- FRSKY_X (SMARTPORT)
- LTM (Light Telemetry)
- CROSSFIRE
- PITLAB


The default protocol when the system is first started is GPS TELEMETRY, with a baud rate of 115200. Our antenna tracker will be ready to receive direct telemetry in NMEA format, which can be provided by any compatible GPS module. In your aircraft, you can have a GPS module that sends data frames to the tracker through a telemetry serial link, such as those provided by OpenLRS systems.

You can select the desired protocol from the configuration menu mode on the display or from CLI mode.

### Behavior notes (firmware 12.0.0)

- **AUTODETECT shows the protocol name**: with the `AUTODETECT` feature, the OLED title shows the detected protocol (e.g. `CROSSFIRE`) as soon as autodetection latches it, before a valid fix arrives (issue #175).
- **Crossfire/ExpressLRS (issue #171)**: a position is only accepted as a GPS fix with 5 or more satellites, so a tracker booted while the aircraft has no fix no longer latches a 0.0000 "fix". Tracking pauses until a real fix arrives, but parsing and display stay active.
- **FrSky X / iNav SmartPort (issue #170)**: iNav 8 moved the GNSS state to sensor ID `0x0480` (iNav 10 uses it exclusively); the parser accepts both the new ID and the legacy `0x0410`, with the same decoding, so satellite count and home-from-telemetry keep working on iNav 8/9 defaults and iNav 10+.
- **RVOSD (issue #176)**: the RVOSD parser only accepts frames whose first field starts with `1`, so NMEA-like sentences (e.g. `$GPGGA`) can no longer latch RVOSD during protocol autodetection.

[<< Go back](README.md)
