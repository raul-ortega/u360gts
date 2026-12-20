# Speed filter (`max_speed_filter`)

## Overview

`max_speed_filter` is a threshold in metres per second (range 0-255, default
0 = disabled) that rejects telemetry fixes whose apparent speed is too high.
Its purpose is to prevent GPS glitches — position jumps that imply
impossible speeds — from making the antenna swing wildly: when a fix is
rejected the tracker keeps the last good position, which is preferable to
pointing at a false position and losing the link.

**Not part of EPS.** Although the parameter is grouped next to the EPS
parameters in the configuration (and was historically documented inside the
EPS doc), the speed filter runs **independently of the EPS feature**: the
gate is applied whenever `max_speed_filter` is non-zero, whether `feature
EPS` is enabled or not. EPS is a separate, deprecated dead-reckoning system
(see [eps-system.md](eps-system.md)); you do not need it for the speed
filter.

## How it works

For each incoming fix the firmware computes the apparent speed between the
last accepted fix and the current one — straight-line distance divided by
the elapsed time, in m/s. Note that this is not a speed reported by the
telemetry: it is derived from consecutive positions.

If the apparent speed is equal to or greater than the threshold, the fix is
discarded and the last-accepted position does not advance; the next fix is
compared against the same reference. The first fix after a (re)set of the
HOME position is always accepted and becomes the new reference.

Consequences of a threshold set too low (below the target's real speed):

- Straight flight: every fix is rejected forever and the antenna freezes on
  the last accepted position.
- Turning flight: updates happen only when the geometry momentarily brings
  the apparent speed back below the threshold, so the pan jumps.

## Choosing the value

Set the threshold above the maximum ground speed the target can actually
reach, with margin (e.g. ~1.5x its cruise speed). The apparent speed between
two fixes is always bounded by the real speed — the straight-line distance
between two fixes is never longer than the path flown, and longer intervals
only average the speed down — so a threshold above the target's maximum
speed never rejects legitimate movement, only genuine GPS jumps.

Isolated rejections at high telemetry rates are normal and harmless: with,
e.g., 10 Hz telemetry the GPS position noise alone can produce a one-off
apparent-speed spike; that fix is discarded, but the next normal fix passes
against the same baseline and tracking recovers immediately.

With the filter disabled (`max_speed_filter = 0`, the default) glitches move
the antenna abruptly; that is the trade-off of disabling it.

## Configuration

The unit is m/s. If the aircraft's speed is known in km/h, convert it first
(km/h ÷ 3.6).

Worked example: a typical sport RC aircraft cruises at ~60 km/h (~17 m/s).
If that is also its maximum ground speed, the threshold must be above it
with margin — e.g. ~1.5x the cruise speed: 1.5 × 17 ≈ 25.

```
set max_speed_filter = 25
save
```

The value must cover the maximum speed the target can actually reach
(tailwind, dives, gusts), not just its cruise speed. If you are not sure,
start with a generous value (e.g. 50) and lower it gradually: a threshold
that is too high only weakens the glitch protection, while one that is too
low freezes the antenna or makes it jump (see "How it works" above).

## Related symptoms

If the antenna freezes, jumps or tracking never starts, see
[Troubleshooting](troubleshooting.md).
