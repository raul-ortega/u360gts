## Adjust the OFFSET

While this step could be done after adjusting the PIDs, it is advisable to do it now to avoid accumulating errors during the configuration process.

The function of the OFFSET parameter is to shift the north by the necessary degrees to ensure that our antenna points correctly to the north. It is a **fine-tuning** parameter: use it when, after configuring pan0 and calibrating the magnetometer, the tracker remains some degrees out of phase when pointing to 0 degrees (North).

**Do not use OFFSET to compensate for a physically rotated board.** If the
controller is mounted rotated (for example to have the micro USB connector on
the side of the tracker box) or at any other non-standard angle, declare the
mounting with the **board alignment** parameters instead — in particular
`align_board_yaw` for rotation around the vertical axis:

1. Set the board alignment, e.g. for a 90 degrees rotation: `set align_board_yaw = 90`
   (see [Magnetometer → Board Alignment](configuration-compass.md#board-alignment-vertical--non-standard-mounting) for the full procedure, including the empirical verification with the `heading` command).
2. Save and reboot (`save`).
3. Calibrate the magnetometer **after** setting the alignment (the calibration
   assumes the board orientation is already declared).
4. Only then, if a small residual error remains, adjust `offset` with that
   value (within -360 to 360 degrees). You may adjust it with the up and down
   arrows in the Configurator as well.

If you mounted the controller with the magnetometer aligned with the North,
you may not need to touch this parameter unless you want to fine-tune it
further.

We still need to adjust the PIDs.

[<< Go back](README.md)