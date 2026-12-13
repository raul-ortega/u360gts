/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

// Estimate roll/pitch (radians) from an accelerometer vector already expressed
// in the magnetometer frame (after alignSensors). expectedNorm is the 1g
// reading of the accelerometer in counts (acc_1G). Returns false when the
// vector norm is far from expectedNorm (linear acceleration, vibration): the
// caller must freeze the last good estimate in that case.
bool tiltEstimateFromAccel(const int16_t *accAligned, uint16_t expectedNorm, float *rollRad, float *pitchRad);

// Quasi-static tilt compensation for the tracker base (issue #169).
// enabled comes from feature(FEATURE_TILT_COMPENSATION) gated by
// update_home_by_local_gps, and tiltLimitDeg from masterConfig.tilt_comp_limit
// (degrees; 0 = limit disabled) -- both passed in to keep this module free of
// config dependencies, so the feature only runs in relocation mode (issue #169).
// Reads the accelerometer, aligns it to
// the magnetometer frame, low-pass filters the estimated roll/pitch and writes
// the tilt relative to the captured gravity reference into anglerad[]
// (flight/imu.c), consumed by imuCalculateHeading().
// Call at ~10 Hz from tracker_loop(), before updateHeading().
void tiltCompensationUpdate(bool enabled, uint8_t tiltLimitDeg);

// Discard the captured gravity reference and filter state; the reference is
// re-captured on the next coherent sample. Called after a successful
// CALIBRATE_MAG so the constant tilt already absorbed by the mag calibration
// (magZero + soft-iron) is not compensated twice.
void tiltReferenceReset(void);

// Tilt servo elevation command (issue #169): the tilt servo is open loop and
// its command is interpreted in the base frame, so a tilted base shifts the
// antenna elevation relative to the horizon. Returns the elevation command
// (radians) that makes the actual elevation match targetElevationRad despite
// the base tilt. headingRad is the current pointing azimuth (the tilt axis
// rotates with the pan). Uses the same relative tilt as imuCalculateHeading()
// (anglerad[]), so the feature guards apply identically: returns
// targetElevationRad when the feature is off, there is no accelerometer, or
// the estimate is in passthrough (anglerad zero). First-order model:
// sin(E) ~ sin(cmd) + cos(cmd) * K, with the coupling negated per the bench
// sign fix (issue #169):
// K = -(pitch * sin(headingRad) + roll * cos(headingRad)), solved for cmd.
float tiltServoElevationCommand(float targetElevationRad, float headingRad);
