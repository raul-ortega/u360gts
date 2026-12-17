# Display: Telemetry screen

The Telemetry screen will show information about telemtry packets recieved from the aircraft/drone:

![Image 2](assets/images/display-telemetry.jpg)

- **Hz:** is the frequency at witch telemetry packets with data position are received. 0 means that frequency is under 1 Hz.
- **Sat:** number of satellites
- **FCS:** is the count of packets rejected because a bad CRC has been detected.
- **Lat:** Latitude
- **Lon:** Longitude
- **Alt:** Altitude from home possition
- **Dis:** Distance from home possition
- **H:** Tracker heading (Angle relative to north that the tracker is pointing to).
- **A:** Target heading (Angle relative to north that the tracker should be pointing to).
- **Of:** Offset trim value (min value -20º, max value 20º). If the user press the buttons during tracking the heading will be changed the heading will be modified as many degrees as this value indicates to try to get a better video signal.
- **[HOME SET](https://github.com/raul-ortega/u360gts/blob/master/docs/set-home.md):** <GPS> indicates that the home position (tracker home position) is set by the local GPS. <AC> indicates that the home position has been set from the telemetry received from the aircraft/drone. <LAST> indicates the home position was restored from the last known saved home.
- **Status glyph** (last column of the HOME SET line, issue #174): a single character showing the current state — `M` magnetometer not calibrated, `P` pan servo not calibrated, `T` tilt compensation enabled and waiting for its gravity reference (transient, only when the feature and an accelerometer are present), `A` tracking started, `R` ready. Boards without a sensor never show its glyph.
- **Title / protocol name** (issue #175): with `AUTODETECT`, the title shows the detected protocol name (e.g. `CROSSFIRE`) as soon as autodetection latches it, even before a valid fix; distance/azimuth/tracking still wait for a real fix (parsing and display stay active).

[<< Go back](README.md)
