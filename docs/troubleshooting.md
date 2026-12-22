# Troubleshooting

This guide collects the most common problems and their usual causes. It is
oriented to the 12.0.0 series; older versions may behave differently. For a
full parameter reference see the [CLI mode reference](cli-mode.md).

## Before reporting an issue

When something does not work, please collect:

- Firmware version and target board (the first lines of the `dump` output,
  e.g. `# u360gts / BLUEPILL 12.0.0 ... (f3a8cf6)`).
- The full configuration dump (CLI `dump`, or the configurator).
- Telemetry protocol and baud rate in use (real link or simulator).
- If using a simulator: which simulator and its version, protocol selected,
  and the simulation settings (home, speed, radius, frequency).
- The exact steps that reproduce the problem, and a video if the symptom is
  about movement (antenna) or the display.

With that information most reports can be diagnosed directly. Issues at
https://github.com/raul-ortega/u360gts/issues.

Tip: when testing, change one variable at a time, starting from a minimal
known-good configuration. Mixing protocols or changing settings mid-test
produces observations that cannot be attributed to a single cause.

## HOME is not set

- **Automatic home from telemetry does not work.** By design, when the GPS
  feature is enabled it takes priority over telemetry when setting the home:
  the aircraft may be powered on at some distance from the tracker, in which
  case the position reported by telemetry is the aircraft's, not the
  tracker's, and the two homes would differ. For home from telemetry:
  `feature -GPS`, `set telemetry_home = AUTO`, `set telemetry_min_sats = 6`
  (or your preferred value), and place the aircraft at the tracker position
  (right next to it) before powering on, so that the home taken from the
  aircraft telemetry coincides with the tracker's actual position. The tracker
  itself warns at boot when both are configured (warning page
  `HOME FROM LOCAL GPS`, or a double beep on boards without a display). Full
  procedure: [Set HOME position](set-home.md).
- **Home from local GPS does not work.** It requires `feature GPS` and a fix
  with at least `gps_min_sats` satellites. Indoors there is usually no fix:
  use home from telemetry or the HOME button instead. See [Local
  GPS](local-gps.md) and [set-home](set-home.md).
- **Home is lost after a power reset.** Enable `set restore_last_home = ON`:
  the tracker stores the last established home (in `home_lat`/`home_lon`/
  `home_alt`) and restores it after a power reset. See [set-home](set-home.md).
- **Continuous home update does not work.** `update_home_by_local_gps` needs
  a working local GPS fix; it keeps resetting the home to the tracker's
  current GPS position (useful when the tracker is moved while operating).

## Tracking does not start (distance/azimuth stay at 0)

- **No valid fix or too few satellites.** Check that telemetry is being
  received (the satellite count is shown on the display), that the baud rate
  matches the source and that the protocol is correct (see the telemetry
  sections below). Since 12.0.0-RC1 the tracker does not latch a protocol nor
  set home without a valid fix and the minimum satellites (#171).
- **Calibration not completed.** If the pan or magnetometer calibration has
  not been done, a warning (PAN/MAG NOT CALIBRATED) and a beep are shown at
  power-on. Calibrate the pan servo and the magnetometer first (configurator
  or CLI); see [Magnetometer](configuration-compass.md) and [Pan
  servo](configuration-pan-servo.md). Note: writing `set pan0 = N` from the
  CLI clears the pan calibration flag (recalibration is required).
- **Target inside the start window.** Tracking begins only when the target
  exceeds `start_tracking_distance` / `start_tracking_altitude`.
- **Speed filter deadlock.** If `max_speed_filter` is set below the target's
  real speed, every fix can be rejected and distance/azimuth stay at 0.
  Quick check: `set max_speed_filter = 0` + `save`; if tracking starts, the
  threshold was too low — see the next section for sizing. (Two residual
  cases that caused this deadlock were fixed in 12.0.0-RC4, #173; if it
  still happens on RC4 or later, please report with a dump.)

## The antenna freezes or jumps while tracking

This is almost always a `max_speed_filter` threshold set too low. The filter
compares each fix against the **last accepted** one: the apparent speed is
the straight-line distance divided by the elapsed time, in m/s (it is not a
speed reported by the telemetry). If it is equal to or greater than the
threshold, the fix is discarded and the baseline does not advance:

- Straight flight: every fix is rejected forever and the antenna freezes on
  the last accepted position.
- Turning flight: updates happen only when the geometry momentarily brings
  the apparent speed back below the threshold, so the pan jumps.

Sizing rule: set the threshold **above** the maximum ground speed the target
can actually reach, with margin (e.g. ~1.5x its cruise speed). The apparent
speed between two fixes is always bounded by the real speed, so a properly
sized threshold never rejects legitimate movement — only GPS glitches
(position jumps implying impossible speeds), which is what the filter exists
for. Details: [Speed filter](configuration-speed-filter.md).

Isolated rejections at high telemetry rates are normal and harmless: with,
e.g., 10 Hz telemetry the GPS position noise alone can produce a one-off
apparent-speed spike; that fix is discarded, but the next normal fix passes
against the same baseline and tracking recovers immediately.

With the filter disabled (`max_speed_filter = 0`, the default) glitches move
the antenna abruptly; that is the trade-off of disabling it.

## Pointing is wrong or wobbly

- Magnetic interference is the most common cause: recalibrate the
  magnetometer away from metal objects, current-carrying wires and screens,
  and recalibrate after moving the tracker or changing its mounting. See
  [Magnetometer](configuration-compass.md).
- Check board alignment and servo setup: `offset`, `pan_inverted`,
  `align_board_roll`/`align_board_pitch`/`align_board_yaw`, and the
  `pan0`/`tilt0`/`tilt90` pulse ranges. See [OFFSET
  setting](configuration-offset.md), [Pan servo](configuration-pan-servo.md)
  and [Tilt servo](configuration-tilt-servo.md).
- If the base is tilted and `FEATURE_TILT_COMPENSATION` is enabled,
  recalibrate after changing the tilt. See [Tilt
  compensation](configuration-tilt-compensation.md).
- Servo oscillation with a stationary target: tune the PID (`p`, `i`, `d`,
  `max_pid_error`, ...) or use the NOPID system. See [PID
  Control](configuration-pid-controller.md) and [NOPID
  control system](configuration-nopid-system.md).

## Telemetry is not detected, or the wrong protocol is shown

- **Baud rate.** `telemetry_baud` must match the rate of the telemetry
  source (aircraft, simulator, backpack). See [Configuring serial
  0](configuration-serial0.md) and [Protocol selection](incommint-telemetry-protocol-selection.md).
- **Protocol.** With `feature AUTODETECT` the tracker cycles through the
  candidate protocols and latches the one that decodes two fixes; the
  detected protocol name is shown as soon as a valid frame is decoded (since
  12.0.0, #175). You can also force a protocol with `telemetry_protocol`
  (e.g. `set telemetry_protocol = 1024` + `save` for CROSSFIRE; 8 = GPS
  TELEMETRY/NMEA, 16 = MAVLINK, 128 = FRSKY X, 256 = LTM).
- Since 12.0.0 the RVOSD parser is stricter and no longer accepts NMEA-style
  frames, which avoids false RVOSD latches (#176).
- **Configurator simulator.** Select the same protocol in the simulator and
  in the tracker, and match the baud rate. The simulator emits NMEA, MAVLink,
  PITLAB, MFD, FrSky X and CRSF (Crossfire; since configurator 5.0.0-RC2).
- **Inverted signal.** Some hardware inverts the serial signal; check
  `telemetry_inversion`.

## The OLED display does not work

- Set `oled_type` to the correct panel (SSD1306 or SH-1106, configurator
  dropdown or `set oled_type = ...` + `save`), enable `feature DISPLAY` and
  check the I2C wiring. See [Supported hardware](display-supported-hardware.md)
  and [Description and operation](display-description-and-operation.md).

## Settings lost, or the board does not boot correctly

- **Flashing with a full erase wipes the EEPROM settings.** After flashing,
  restore the configuration (replay the CLI `dump` or use the configurator)
  and `save`. Always `save` after changing parameters, otherwise the changes
  are lost at power-off.
- Use the hex built for your target board (BLUEPILL, CC3D, NAZE,
  SPRACINGF3, ...); flashing a wrong image can brick the board. See [Loading
  the firmware](configuration-loading-firmware.md).
- If the board does not boot after a corrupted setting or an interrupted
  flash, reflash and restore a known-good dump.

## Servos jitter, stall or do not move

- Check the power supply (enough current for the servos), the signal wiring
  and the pulse ranges (`pan0`, `tilt0`, `tilt90`, `pan_inverted`,
  `min_pan_speed`). See [Pan servo](configuration-pan-servo.md) and [Tilt
  servo](configuration-tilt-servo.md).
- Stalling at the ends of travel usually means the pulse range does not match
  the servo's mechanical limits: adjust `tilt0`/`tilt90` (and `pan0`)
  following the calibration procedure in the servo docs.
