## INITIAL CONFIGURATION

Once you have assembled your antenna tracker and [loaded the firmware](configuration-loading-firmware.md) you have to do a initial setup in order to get it working. Try to apply these steps in same order to do it with success:

1.- **OLED display**: since firmware 12.0.0 the display feature is enabled automatically at boot when an OLED is detected. If yours is not enabled, enable it manually (Features --> Display).

2.- **Configure pan0** value (the stop pulse for pan servo).

You may use up/down arrows until pan servo stops. If it stops within a range, you must caluclate the midpoint: pan0 = ( A + B ) / 2 where A and B are the stop pulses between both extrems.

The above two steps may be performed in a single one by clicking on "Calibrate pan" button. This is also useful in order to set min_pan_speed parameter, which is the increment necesary to reach the limits of the stop pulse range, so the pan servo may start moving.

[Read more...](configuration-pan-servo.md)

3.- **Calibrate Compasss** by clicking "Calibrate mag".

The antenna tracker will spin for 10 seconds in the same direction in order to perform the calibration. The direction of rotation depends on the value of calibration pulse parameter. This pulse is the same one used for servo pan calibration.

After configuring pan0 and calibrating the magnetometer, we have to be sure that the corresponding "Calibrated" checkboxes are activated, otherwise the tracker will not move. These checkboxes are useful if we want to test the telemetry but we still do not want to move the servos.

[Read more...](configuration-compass.md)

Note: if the board is mounted rotated, vertically or at any other non-standard angle, declare the mounting with the board alignment parameters (`align_board_roll` / `align_board_pitch` / `align_board_yaw`) and calibrate afterwards — see [Board Alignment](configuration-compass.md#board-alignment-vertical--non-standard-mounting). Do not use the OFFSET parameter for this.

4.- **Configure OFFSET** parameter (fine-tuning only).

If when giving the command to point north the tracker remains some degrees out of phase, yo must set offset parameter with that value (whithin -360 to 360 degrees). You may adjust it with the up and down arrows as well.

Note: OFFSET only fine-tunes a residual heading error after the calibration. If the board is physically rotated, declare the mounting with `align_board_yaw` instead (see the [Board Alignment](configuration-compass.md#board-alignment-vertical--non-standard-mounting) note above).

[Read more...](configuration-offset.md)

5.- **Configure tilt parameters**, so that the servo tilt remains horizontal (tilt0) and vertical (tilt90).

[Read more...](configuration-tilt-servo.md)

6.- **Tilt compensation (optional)**.

If your tracker base is not level (sloped ground, vehicle mount), enable the TILT_COMPENSATION feature to keep the pointing accurate on a tilted base. It requires an accelerometer and a magnetometer, and the board alignment must be configured correctly beforehand.

[Read more...](configuration-tilt-compensation.md)

7.- **Select protocol and baud rate** to which you want the tracker to work.

AUTODETECT feature may be activated in order to detect the protocol automatically. It is very useful if you have several aircrafts with different telemetry system.

The baud rate selected must be the same as the one you have configured for your bluetooth modules. Also remember that once you modify the baud rate, next time you want to connect from the configurator you have to to select same baud rate value from the drop-down list before clicking on "Connect" button.

8.- **Configure automatic home**.

In case of not using Local GPS, and avoiding to use buttons to set home position, configure the following parameters in the Telemetry section:

Min Sats: 6 minimum, the higher, if your GPS takes many satellites, the better.
Home: AUTO (From telemetry).

[Read more...](set-home.md)

9.- **Configure start traking** parameters.

The default values for distance and altitude might be a bit high. Try 5 for distance and 2 for altitude. Remember that tracking will start when the aircraft has overcome that fence. Once it lands and returns within those limits, the tracking ends.

While the aircraft is within those limits, the menu and home buttons function as menu and home, so you may access the menu and change options, set and reset home, or change and set the data screen shown on the display. But when the aircraft is out of those limits, the tracking starts, and buttons now perform the function of offset trim, which acts on the parameter offset_trim (between -20 and 20 degrees). This value is displayed on the OLED (telemetry screen).

10.- **Configure PID**

By default, the antenna tracker has feature NOPID enabled. It works out of the box, and it is more than probability that it is not necessary to configure any of its parameters. With NOPID control enabled the tracking will experience a slight lag with respect the aircraft, especially if it receives position packets at a low frequency.

Yo can use NOPID control for simulations and first real flights. But if you want more precision you will have to properly configure the PID for pan servo. The will get into action once feature NOPID is disabled.

Read more:
- [Configure PID controller](configuration-pid-controller.md)
- [Configure NoPID system](configuration-nopid.md)

[<< Go back](README.md)
