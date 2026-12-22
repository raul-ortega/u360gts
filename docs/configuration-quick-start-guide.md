## INITIAL CONFIGURATION

Once you have assembled your antenna tracker and [loaded the firmware](configuration-loading-firmware.md) you have to do an initial setup in order to get it working. Try to apply these steps in the same order to do it with success:

1.- **OLED display**: since firmware 12.0.0 the display feature is enabled automatically at boot when an OLED is detected. If yours is not enabled, enable it manually (Features --> Display).

2.- **Configure pan0** value (the stop pulse for pan servo).

You may use up/down arrows until pan servo stops. If it stops within a range, you must calculate the midpoint: pan0 = ( A + B ) / 2 where A and B are the stop pulses at both extremes.

The above two steps may be performed in a single one by clicking on "Calibrate pan" button. This is also useful in order to set min_pan_speed parameter, which is the increment necessary to reach the limits of the stop pulse range, so the pan servo may start moving.

[Read more...](configuration-pan-servo.md)

3.- **Calibrate compass** by clicking "Calibrate mag".

The antenna tracker will spin in one direction to perform the calibration: the pan servo rotates while the firmware collects samples until roughly 340-380° of heading change has been accumulated. The exact spin duration depends on the `pan_calibration_pulse` value — the same pulse used for the servo pan calibration. On success the display shows the confirmation page (held for 12 s), the calibration flags are set automatically, `pan_inverted` is adjusted to the measured spin direction, and the tilt compensation gravity reference is reset (issue #169). On failure the display shows a failure page (4 s): repeat the calibration and make sure nothing obstructs the pan.

After configuring pan0 and calibrating the magnetometer, we have to be sure that the corresponding "Calibrated" checkboxes are activated, otherwise the tracker will not move. These checkboxes are useful if we want to test the telemetry but we still do not want to move the servos. Since firmware 12.0.0 a successful magnetometer calibration sets `mag_calibrated` itself (issue #173), and at power-on a missing flag triggers a warning page (PAN/MAG NOT CALIBRATED) and a beep (issue #174) — expected until you calibrate.

[Read more...](configuration-compass.md)

Note: if the board is mounted rotated, vertically or at any other non-standard angle, declare the mounting with the board alignment parameters (`align_board_roll` / `align_board_pitch` / `align_board_yaw`) and calibrate afterwards — see [Board Alignment](configuration-compass.md#board-alignment-vertical--non-standard-mounting). Do not use the OFFSET parameter for this.

4.- **Configure OFFSET** parameter (fine-tuning only — usually not needed).

The controller can be mounted in any orientation: declare it with the board alignment parameters (`align_board_roll` / `align_board_pitch` / `align_board_yaw`) and the magnetometer alignment (`align_mag`) — see the note in step 3 and [Board Alignment](configuration-compass.md#board-alignment-vertical--non-standard-mounting) — then save, reboot, and calibrate the magnetometer afterwards. Do not use OFFSET for the mounting orientation.

OFFSET only corrects a residual heading error: if, after calibrating, the tracker remains a few degrees off when pointing north, set `offset` to that value (within -360 to 360 degrees). You may adjust it with the up and down arrows as well. During tracking, the buttons act as an offset trim (`offset_trim`, -20 to 20 degrees) for small corrections on the fly (see step 9).

[Read more...](configuration-offset.md)

5.- **Configure tilt parameters**, so that the servo tilt remains horizontal (tilt0) and vertical (tilt90).

[Read more...](configuration-tilt-servo.md)

6.- **Tilt compensation (optional)**.

If your tracker base is not level (sloped ground, vehicle mount), enable the TILT_COMPENSATION feature to keep the pointing accurate on a tilted base. It requires an accelerometer and a magnetometer, and the board alignment must be configured correctly beforehand.

[Read more...](configuration-tilt-compensation.md)

7.- **Select protocol and baud rate** to which you want the tracker to work.

AUTODETECT feature may be activated in order to detect the protocol automatically. It is very useful if you have several aircraft with different telemetry systems. Since firmware 12.0.0 the display shows the detected protocol name as soon as a valid frame is decoded (issue #175).

The baud rate selected must be the same as the one you have configured for your bluetooth modules. Also remember that once you modify the baud rate, next time you want to connect from the configurator you have to select the same baud rate value from the drop-down list before clicking on "Connect" button.

8.- **Configure automatic home**.

In case of not using Local GPS, and avoiding to use buttons to set home position, configure the following parameters in the Telemetry section:

Min Sats: 6 minimum, the higher, if your GPS takes many satellites, the better.
Home: AUTO (From telemetry).

Important: make sure the GPS feature is disabled (`feature -GPS`). When the GPS feature is active it takes priority over telemetry when setting the home — by design, because the aircraft may be powered on at some distance from the tracker, and the position reported by telemetry is the aircraft's, not the tracker's. With the GPS feature off, place the aircraft at the tracker position before power-on so that the home taken from the telemetry matches the tracker's actual position. If this conflicting configuration is left active, the tracker warns at boot (warning page `HOME FROM LOCAL GPS`, or a double beep on boards without a display).

[Read more...](set-home.md)

9.- **Configure start tracking** parameters.

The defaults (10 for distance, 4 for altitude) might be a bit high to start with. Try 5 for distance and 2 for altitude. Remember that tracking will start when the aircraft has overcome that fence. Once it lands and returns within those limits, the tracking ends.

While the aircraft is within those limits, the menu and home buttons function as menu and home, so you may access the menu and change options, set and reset home, or change and set the data screen shown on the display. But when the aircraft is out of those limits, the tracking starts, and buttons now perform the function of offset trim, which acts on the parameter offset_trim (between -20 and 20 degrees). This value is displayed on the OLED (telemetry screen).

10.- **Configure PID**

The tracker runs the PID controller for the pan servo out of the box (the NOPID feature is disabled by default). You can enable NOPID instead (`feature NOPID`) if you prefer a simpler control: it needs no parameter tuning in most cases, with a slight lag with respect to the aircraft, especially when position packets arrive at a low frequency. NOPID is a good option for simulations and first real flights; for more precision, keep the PID and tune it only if needed.

Read more:
- [Configure PID controller](configuration-pid-controller.md)
- [Configure NoPID system](configuration-nopid.md)

## Troubleshooting

If something does not work as expected, see the [Troubleshooting guide](troubleshooting.md): it covers the most common symptoms (home not set, tracking not starting, antenna freezing or jumping, wrong pointing, telemetry not detected), the speed filter sizing (`max_speed_filter`) and what information to include when reporting an issue.

[<< Go back](README.md)
