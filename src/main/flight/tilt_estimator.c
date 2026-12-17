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

// Quasi-static tilt compensation for the antenna tracker (issue #169).
//
// The tracker base is nearly static: the pan servo changes azimuth only while
// the base inclination changes slowly (support, wind, vehicle). A low-pass
// filtered accelerometer reading, expressed in the same frame as the
// magnetometer (alignSensors), gives the base roll/pitch relative to a
// captured gravity reference. imuCalculateHeading() consumes anglerad[] to
// project the magnetic vector onto the horizontal plane, cancelling the tilt
// that changed after the mag calibration: the constant tilt is already
// absorbed by magZero + soft-iron, compensating it again would double the
// correction (see issue #169 thread).
//
// The filter and the sample-coherence guard run in integer arithmetic on the
// accel counts (the Cortex-M3 has no FPU: every float operation is a library
// call, and CC3D has only ~360 bytes of flash headroom); only the final
// roll/pitch estimation and the tilt servo correction use float (atan2f/
// sqrtf/sinf/cosf/asinf, linked via libm).

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#include "common/axis.h"
#include "common/maths.h"
#include "common/printf.h"

#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "drivers/system.h"

#include "sensors/sensors.h"
#include "sensors/boardalignment.h"
#include "sensors/acceleration.h"

#include "config/runtime_config.h"
#include "config/config.h"

#include "flight/tilt_estimator.h"

#define TILT_UPDATE_INTERVAL_MS 100                  // ~10 Hz, the compass update rate
#define TILT_EMA_NUM 5                               // EMA alpha = 5/16 (~0.3) on the accel counts
#define TILT_EMA_SHIFT 4                             // 2^TILT_EMA_SHIFT = 16
// The base-tilt limit is a runtime parameter (masterConfig.tilt_comp_limit,
// passed in as tiltLimitDeg; 0 = limit disabled). The limit is squared in the
// integer domain (degrees^2) and scaled by the squared deg-to-rad constant,
// compared against roll^2 + pitch^2 (avoids sqrtf and extra float multiplies
// per tick -- NAZE flash headroom is critical).
#define TILT_DEG2RAD_SQ ((M_PIf / 180.0f) * (M_PIf / 180.0f))

// anglerad[] is defined in flight/imu.c and consumed by imuCalculateHeading()
extern float anglerad[ANGLE_INDEX_COUNT];

static bool referenceValid = false;
static float referenceRoll = 0.0f;
static float referencePitch = 0.0f;
static int32_t filteredX = 0;
static int32_t filteredY = 0;
static int32_t filteredZ = 0;
static bool filterValid = false;
static uint32_t lastUpdateMs = 0;

bool tiltEstimateFromAccel(const int16_t *accAligned, uint16_t expectedNorm, float *rollRad, float *pitchRad)
{
    // Guard 4: a coherent gravity sample must be close to 1g; otherwise the
    // sample is linear acceleration or vibration and must not be used. The
    // check is integer: |norm - e| > 20% of e  <=>  norm < 4e/5 or norm > 6e/5.
    // Squared counts fit int32 for realistic acc_1G (up to 4096); absurd
    // spikes wrap normSq negative and are caught by the lower bound.
    int32_t ax = accAligned[X];
    int32_t ay = accAligned[Y];
    int32_t az = accAligned[Z];
    int32_t normSq = ax * ax + ay * ay + az * az;
    int32_t lo = ((int32_t)expectedNorm * 4) / 5;
    int32_t hi = ((int32_t)expectedNorm * 6) / 5;
    if (normSq < lo * lo || normSq > hi * hi)
        return false;

    // Roll/pitch in radians from the aligned gravity vector (libm atan2f and
    // sqrtf are already linked by imu.c/compass.c)
    *rollRad = atan2f((float)ay, (float)az);
    *pitchRad = atan2f((float)-ax, sqrtf((float)(ay * ay + az * az)));
    return true;
}

void tiltReferenceReset(void)
{
    referenceValid = false;
    filterValid = false;
}

// Issue #174 (OLED status indicator): pending until the first coherent
// sample is captured, and again after tiltReferenceReset() (called after a
// successful CALIBRATE_MAG) until re-capture.
bool tiltReferencePending(void)
{
    return !referenceValid;
}

// Live bench debug log (issue #169): one compact state line per estimator
// tick, printed only while FEATURE_DEBUG is enabled. Fields:
//   TC <x> <y> <z> <hold>
// x/y/z = the aligned, filtered accel counts that produced the estimate (the
// reader derives roll/pitch from them: atan2(y, z) and atan2(-x, sqrt(y^2+z^2));
// hold = 1 when Guard 3 held the estimate (no update) because |tilt|
// exceeded the configured limit (tiltLimitDeg degrees; 0 = disabled).
// Deliberately integer-only: NAZE has very little
// flash headroom, so no float->int conversions are linked for the log.
static void tiltDebugLog(const int16_t *sample, bool overLimit)
{
    printf("TC %d %d %d %d\r\n", sample[X], sample[Y], sample[Z], overLimit ? 1 : 0);
}

// noinline: with the runtime limit the inlined copy made the LTO
// re-partition tracker_loop (inlined into main) and overflowed the NAZE
// flash region; as a standalone function main keeps its baseline shape
// (measured: 129148 B inlined vs 128568 B standalone, build comparison).
// The call is 10 Hz -- call overhead is irrelevant.
__attribute__((noinline))
void tiltCompensationUpdate(bool enabled, uint8_t tiltLimitDeg)
{
    // Guard 1: feature disabled -> keep the exact historical behaviour
    // (anglerad stays zero, imuCalculateHeading() reduces to the raw heading)
    if (!enabled) {
        anglerad[AI_ROLL] = 0.0f;
        anglerad[AI_PITCH] = 0.0f;
        return;
    }

    // Guard 2: no accelerometer detected (e.g. BLUEPILL) -> no-op
    if (!sensors(SENSOR_ACC))
        return;

    // Guard 5: mag calibration running -> don't touch anglerad
    if (PROTOCOL(TP_CALIBRATING_MAG))
        return;

    // Rate gate: ~10 Hz, the same rate the compass is updated at
    uint32_t now = millis();
    if (now - lastUpdateMs < TILT_UPDATE_INTERVAL_MS)
        return;
    lastUpdateMs = now;

    int16_t accRaw[XYZ_AXIS_COUNT];
    int16_t accAligned[XYZ_AXIS_COUNT];

    if (!acc.read(accRaw))
        return;

    // Express gravity in the same frame as the magnetometer: sensor alignment
    // swap + board alignment matrix (alignSensors)
    alignSensors(accRaw, accAligned, accAlign);

    // Quasi-static low-pass on the accel counts (integer EMA, alpha = 5/16):
    // the base changes inclination slowly, so the filtered gravity vector is
    // a stable tilt estimate, and vibration is attenuated before the angles.
    // The EMA is a convex combination: the filtered counts stay within the
    // int16 range of their inputs, so the int16 cast below is exact.
    if (!filterValid) {
        filteredX = accAligned[X];
        filteredY = accAligned[Y];
        filteredZ = accAligned[Z];
        filterValid = true;
    } else {
        filteredX += ((accAligned[X] - filteredX) * TILT_EMA_NUM) >> TILT_EMA_SHIFT;
        filteredY += ((accAligned[Y] - filteredY) * TILT_EMA_NUM) >> TILT_EMA_SHIFT;
        filteredZ += ((accAligned[Z] - filteredZ) * TILT_EMA_NUM) >> TILT_EMA_SHIFT;
    }

    // Guard 4 + tilt estimate from the filtered sample
    int16_t sample[XYZ_AXIS_COUNT];
    sample[X] = (int16_t)filteredX;
    sample[Y] = (int16_t)filteredY;
    sample[Z] = (int16_t)filteredZ;

    float roll, pitch;
    if (!tiltEstimateFromAccel(sample, acc_1G, &roll, &pitch))
        return;                                 // freeze: keep the last good estimate

    // Guard 3: tilt beyond the compensation limit -> HOLD the last applied
    // correction (anglerad untouched) instead of snapping to identity:
    // crossing the boundary no longer jumps the servos, and recovery is
    // smooth (issue #169 follow-up, 2026-12-13). The limit protects extreme
    // mountings and the formula degeneracy near pitch +/-90 degrees; it comes
    // from masterConfig.tilt_comp_limit (passed in; 0 = disabled, short
    // circuits the check) and one check serves both the reference capture
    // and the steady state: the reference is only ever captured below the
    // same limit.
    bool overLimit = tiltLimitDeg &&
        (roll * roll + pitch * pitch >
         (float)(tiltLimitDeg * tiltLimitDeg) * TILT_DEG2RAD_SQ);

    // Live bench debug (issue #169): dump the estimator input while
    // FEATURE_DEBUG is on
    if (feature(FEATURE_DEBUG))
        tiltDebugLog(sample, overLimit);

    if (overLimit) {
        return;  // hold: anglerad keeps the last in-limit correction
    }

    // Capture the gravity reference on the first coherent sample (boot) or
    // after tiltReferenceReset() (successful mag calibration): the constant
    // tilt is absorbed by the mag calibration, so only the tilt changed since
    // the reference is compensated.
    if (!referenceValid) {
        referenceRoll = roll;
        referencePitch = pitch;
        referenceValid = true;
        anglerad[AI_ROLL] = 0.0f;
        anglerad[AI_PITCH] = 0.0f;
        return;
    }

    // Compensate the tilt relative to the reference
    anglerad[AI_ROLL] = roll - referenceRoll;
    anglerad[AI_PITCH] = pitch - referencePitch;
}

float tiltServoElevationCommand(float targetElevationRad)
{
    // First-order elevation error introduced by the base tilt at the
    // commanded elevation:
    //   sin(E_actual) ~ sin(cmd) + cos(cmd) * K
    //   K = -dPitch
    // The controller board is mounted on the pan and rotates with the
    // azimuth; its forward axis is the antenna pointing direction, so the
    // accelerometer frame is already aligned with the pointing frame at every
    // azimuth. A base tilt toward/away from the target ("forward"/"backward")
    // shows up as pitch and shifts the antenna elevation; a sideways tilt
    // (roll) only rolls the antenna about its boresight and leaves the
    // elevation unchanged to first order. The sin/cos(heading) projection of
    // the first draft only applies when the board is fixed to the base (bench
    // sweep, issue #169).
    // Solve sin(cmd) + K * cos(cmd) = sin(target) for cmd (exact within the
    // first-order model; identity when K = 0, i.e. feature off or no accel
    // data, where anglerad[] stays zero):
    //   cmd = asin(sin(target) / sqrt(1 + K^2)) - atan2(K, 1)
    //
    // Sign: tilting the base forward raises dPitch and the arm must go up, so
    // K = -dPitch (bench sign fix, issue #169). Identity (K = 0) is unaffected.
    float K = -anglerad[AI_PITCH];
    float sinTarget = sinf(targetElevationRad);
    return asinf(sinTarget / sqrtf(1.0f + K * K)) - atan2f(K, 1.0f);
}
