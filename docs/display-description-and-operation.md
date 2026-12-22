## DISPLAY

The u360gts firmware allows you to use OLED display devices on your antenna tracker to view information that helps you monitor the status of your model tracking, decide the best time to start your flight, check battery status, and more.

Additionally, you can interact with the antenna tracker for basic configuration and adjustment tasks by using the MENU and HOME buttons.

### Installation

Please refer to the connection diagram in the [wiring schematics](install-wiring-schematics.md) section to connect the OLED Display to the controller.

### Configuration

To activate the display, enter CLI mode and execute the command:

```
feature display
```

To deactivate it:

```
feature -display
```

Since firmware 12.0.0 the `DISPLAY` feature is **auto-enabled at boot when an
OLED is detected** (SSD1306 / SH-1106), so the display works on the very first
boot after flashing; the manual commands above still override it. Select the
panel controller with `oled_type` (see [Supported hardware](display-supported-hardware.md)).

### Operation

The display presents information on different pages, which can remain fixed or cycle through them:

- Home Page
- CLI Mode (configuration)
- Calibration Page
- Telemetry Page (input)
- Local GPS Status
- Battery Monitoring

Since firmware 12.0.0 (issue #174) the display also shows calibration/tracking
status:

- A **calibration warning page** is shown for ~8 s after the boot logo when the
  pan or magnetometer calibration flags are missing (`PAN NOT CALIBRATED` /
  `MAG NOT CALIBRATED`), once per power-on, and the same condition triggers a
  **startup beep** (works without a display).
- Since firmware 12.0.0 (issue #173) the same warning page also covers the
  home-source conflict: when `telemetry_home = AUTO` while the GPS feature is
  enabled — a dead configuration, home will always come from the local GPS —
  an extra line `HOME FROM LOCAL GPS` is shown once per power-on, and a
  **double beep** (distinct from the calibration triple beep) sounds at boot
  (works without a display).
- The telemetry page carries a **status glyph** at the end of the HOME SET line
  (see [Telemetry screen](display-telemetry.md)).
- With `AUTODETECT`, the **detected protocol name** appears in the title as
  soon as the protocol latches, before a valid fix (issue #175).
  
[<< Go back](README.md)
