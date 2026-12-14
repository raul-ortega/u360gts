## Tilt Compensation

When the tracker base is not level — sloped ground, a vehicle mount, a
deliberately tilted pedestal — the antenna would otherwise lose its pointing
accuracy: the heading estimate is distorted by the tilt, and the tilt servo
command (interpreted in the base frame) no longer matches the commanded
elevation relative to the horizon.

**Tilt compensation** corrects both effects. It is an **opt-in feature**
(`TILT_COMPENSATION`): when the feature is off nothing changes, and the
tracker behaves exactly as before.

### What it does

- **Heading**: the roll/pitch estimated from the accelerometer (relative to a
  gravity reference captured at boot) is used to correct the magnetometer
  heading estimate, so the reported/controlled azimuth stays correct on a
  tilted base.
- **Tilt servo**: the elevation command is corrected so the arm keeps the
  commanded elevation in the world frame. Tilting the base toward the target
  raises the arm, tilting it away lowers it, and a sideways tilt leaves it
  unchanged — at every pan azimuth. This assumes the controller board rotates
  with the pan (its forward axis is the antenna pointing direction), which is
  how the tracker is normally built.

### Requirements

- An **accelerometer** and a **magnetometer** on the board, with the board
  alignment configured correctly (see
  [Magnetometer → Board Alignment](configuration-compass.md#board-alignment-vertical--non-standard-mounting)).
  Set the alignment **before** enabling the feature and calibrating.
- The feature is silently inert on boards without an accelerometer (e.g.
  BLUEPILL), and a no-op stub is compiled on CC3D (flash constraint): the
  parameters are accepted there but have no effect.

### Parameters

| Parameter | Range | Default | Description |
|---|---|---|---|
| `TILT_COMPENSATION` (feature) | OFF / ON | OFF | Enable the compensation (heading + tilt servo) |
| `tilt_min_angle` | -90 - 0 | -20 | Lowest commanded elevation in degrees. Negative values let the tilt servo point below the horizon: the `tilt0`-`tilt90` pulse law extrapolates below `tilt0` with the same slope. Set to `0` to restore the historical behavior (never below 0°). Make sure the servo travel and the antenna clearance allow it. |
| `tilt_comp_limit` | 0 - 90 | 30 | Maximum base tilt angle compensated live. Above the limit the last in-limit correction is **held** (no snapping back to no compensation); live tracking resumes when the base returns within the limit. `0` disables the limit (compensate at any tilt). |

Both parameters live next to `tilt_max_angle` in the config dump, grouped with
the other tilt parameters.

### How to enable it

- **Configurator** (5.0.0 or newer): *Advanced* tab → *Tilt compensation*
  section: enable the feature and adjust `tilt_min_angle` /
  `tilt_comp_limit`. Save and reboot.
- **CLI**: `feature TILT_COMPENSATION ON`, `set tilt_min_angle = -20`,
  `set tilt_comp_limit = 30`, then `save`.

### Caveats

- The gravity reference is **re-captured after a successful `CALIBRATE_MAG`**:
  the constant tilt already absorbed by the mag calibration is not compensated
  twice.
- The compensation is **relative to the calibration reference**. If you
  physically move or rotate the tracker after calibrating, **recalibrate the
  magnetometer**.
- Values of `tilt_comp_limit` near 90 approach the degeneracy of the
  compensation formula; keep it within a sensible range (the default 30 covers
  normal base tilts).
- A serial log gated by `FEATURE_DEBUG` prints `TC <x> <y> <z> <passthrough>`
  lines (accelerometer counts and the limit-guard flag) for bench tuning of
  the compensation.

[<< Go back](README.md)