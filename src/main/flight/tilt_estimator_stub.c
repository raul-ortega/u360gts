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

// No-op stub of the tilt compensation estimator for CC3D (issue #169).
//
// CC3D has ~360 bytes of flash headroom after 11.5.0 and the estimator does
// not fit, so this target compiles the stub instead of flight/tilt_estimator.c
// (see the Makefile). The FEATURE_TILT_COMPENSATION feature flag and the
// tilt_comp_limit parameter are still accepted and persisted, but have no
// effect: anglerad[] is never written, so imuCalculateHeading() keeps the
// exact historical behaviour. This mirrors the silent degradation of the
// SENSOR_ACC guard on boards without an accelerometer (e.g. BLUEPILL).

#include "flight/tilt_estimator.h"

void tiltCompensationUpdate(bool enabled, uint8_t tiltLimitDeg)
{
    (void)enabled;         // feature unavailable on this target
    (void)tiltLimitDeg;
}

void tiltReferenceReset(void)
{
}

// Stub target: the tilt feature is inert, so the OLED status indicator
// (issue #174) never reports a pending reference.
bool tiltReferencePending(void)
{
    return false;
}

float tiltServoElevationCommand(float targetElevationRad)
{
    return targetElevationRad;
}
