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

// Unit tests for the quasi-static tilt estimator (issue #169):
// pure gravity-vector math, the guards (feature off, no accel, mag calibration
// running, accel norm, tilt limit) and the reference reset after calibration.

#include <math.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "platform.h"
#include "common/axis.h"
#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "drivers/system.h"
#include "sensors/sensors.h"
#include "sensors/acceleration.h"
#include "config/runtime_config.h"
#include "flight/tilt_estimator.h"
}

#include "gtest/gtest.h"

#define DEG2RAD 0.01745329251f
#define ACC_1G_TEST 1000

// --- stubs for the firmware globals/entry points the estimator uses --------

float anglerad[ANGLE_INDEX_COUNT];              // defined in flight/imu.c
uint16_t trackerProtocolFlags;                  // defined in config/runtime_config.c

static uint32_t testEnabledSensors = 0;
static uint32_t testMillis = 0;
static int16_t testAccRaw[XYZ_AXIS_COUNT];
static bool testAccReadOk = true;

acc_t acc;                                      // defined in sensors/acceleration.c
sensor_align_e accAlign;                        // defined in sensors/acceleration.c
uint16_t acc_1G;                                // defined in sensors/acceleration.c

extern "C" bool sensors(uint32_t mask)          // defined in config/runtime_config.c
{
    return testEnabledSensors & mask;
}

extern "C" uint32_t millis(void)                // defined in drivers/system.c
{
    return testMillis;
}

extern "C" bool feature(uint32_t mask)          // defined in config/config.c
{
    (void)mask;
    return false;                               // FEATURE_DEBUG off: the debug log stays inert in unit tests
}

extern "C" int tfp_printf(const char *fmt, ...) // defined in common/printf.c
{
    (void)fmt;
    return 0;                                   // debug log sink (feature off -> never called)
}

extern "C" bool fakeAccRead(int16_t *dst)
{
    dst[X] = testAccRaw[X];
    dst[Y] = testAccRaw[Y];
    dst[Z] = testAccRaw[Z];
    return testAccReadOk;
}

// --- fixture ---------------------------------------------------------------

class TiltEstimatorTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(anglerad, 0, sizeof(anglerad));
        trackerProtocolFlags = 0;
        testEnabledSensors = SENSOR_ACC;
        testMillis = 100000;
        testAccReadOk = true;
        accAlign = CW0_DEG;
        acc_1G = ACC_1G_TEST;
        acc.read = fakeAccRead;
        tiltReferenceReset();
    }

    // Feed the accelerometer with a raw gravity vector and run one update.
    // The clock always advances so the 100 ms rate gate passes.
    void setGravityAndTick(int16_t x, int16_t y, int16_t z)
    {
        testAccRaw[X] = x;
        testAccRaw[Y] = y;
        testAccRaw[Z] = z;
        testMillis += 1000;
        tiltCompensationUpdate(true);
    }

    // Feed the same sample n times so the low-pass converges
    void feedStable(int16_t x, int16_t y, int16_t z, int n)
    {
        for (int i = 0; i < n; i++)
            setGravityAndTick(x, y, z);
    }

    // Gravity vector (accel counts) producing the given roll/pitch estimates:
    // roll rotates about X, pitch about Y; level Z-up reads (0, 0, +1g)
    static void tiltedGravity(float rollDeg, float pitchDeg, int16_t *x, int16_t *y, int16_t *z)
    {
        float roll = rollDeg * DEG2RAD;
        float pitch = pitchDeg * DEG2RAD;
        *x = (int16_t)lrintf(-ACC_1G_TEST * sinf(pitch));
        *y = (int16_t)lrintf(ACC_1G_TEST * cosf(pitch) * sinf(roll));
        *z = (int16_t)lrintf(ACC_1G_TEST * cosf(pitch) * cosf(roll));
    }
};

// --- pure estimation math --------------------------------------------------

TEST_F(TiltEstimatorTest, PureEstimationLevelIsZero)
{
    int16_t vec[XYZ_AXIS_COUNT] = { 0, 0, ACC_1G_TEST };
    float roll, pitch;

    EXPECT_TRUE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));
    EXPECT_NEAR(roll, 0.0f, 0.01f);
    EXPECT_NEAR(pitch, 0.0f, 0.01f);
}

TEST_F(TiltEstimatorTest, PureEstimationKnownRollAndPitch)
{
    float roll, pitch;
    int16_t vec[XYZ_AXIS_COUNT];

    // roll only
    tiltedGravity(10.0f, 0.0f, &vec[X], &vec[Y], &vec[Z]);
    EXPECT_TRUE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));
    EXPECT_NEAR(roll, 10.0f * DEG2RAD, 0.01f);
    EXPECT_NEAR(pitch, 0.0f, 0.01f);

    // pitch only
    tiltedGravity(0.0f, 15.0f, &vec[X], &vec[Y], &vec[Z]);
    EXPECT_TRUE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));
    EXPECT_NEAR(roll, 0.0f, 0.01f);
    EXPECT_NEAR(pitch, 15.0f * DEG2RAD, 0.01f);

    // combined
    tiltedGravity(10.0f, 15.0f, &vec[X], &vec[Y], &vec[Z]);
    EXPECT_TRUE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));
    EXPECT_NEAR(roll, 10.0f * DEG2RAD, 0.01f);
    EXPECT_NEAR(pitch, 15.0f * DEG2RAD, 0.01f);
}

TEST_F(TiltEstimatorTest, NormGuardRejectsSamplesFarFromOneG)
{
    float roll, pitch;
    int16_t vec[XYZ_AXIS_COUNT];

    vec[X] = 0; vec[Y] = 0; vec[Z] = 1500;      // 1.5g
    EXPECT_FALSE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));

    vec[Z] = 750;                               // 0.75g
    EXPECT_FALSE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));

    vec[Z] = 1250;                              // 1.25g: beyond the 20% tolerance
    EXPECT_FALSE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));

    vec[Z] = 900;                               // 0.9g: within tolerance
    EXPECT_TRUE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));

    vec[Z] = 1150;                              // 1.15g: within tolerance
    EXPECT_TRUE(tiltEstimateFromAccel(vec, ACC_1G_TEST, &roll, &pitch));
}

// --- guards -----------------------------------------------------------------

TEST_F(TiltEstimatorTest, GuardDisabledZeroesAnglerad)
{
    int16_t x, y, z;
    tiltedGravity(45.0f, 0.0f, &x, &y, &z);
    testAccRaw[X] = x; testAccRaw[Y] = y; testAccRaw[Z] = z;

    anglerad[AI_ROLL] = 1.0f;
    anglerad[AI_PITCH] = -1.0f;
    testMillis += 1000;
    tiltCompensationUpdate(false);              // feature off

    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.0f);
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], 0.0f);
}

TEST_F(TiltEstimatorTest, GuardNoAccelSensorIsNoOp)
{
    int16_t x, y, z;
    tiltedGravity(45.0f, 0.0f, &x, &y, &z);

    testEnabledSensors = 0;                     // no accelerometer detected
    anglerad[AI_ROLL] = 0.5f;
    anglerad[AI_PITCH] = 0.5f;
    testMillis += 1000;
    tiltCompensationUpdate(true);

    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.5f);   // untouched
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], 0.5f);
}

TEST_F(TiltEstimatorTest, GuardCalibratingMagLeavesAngleradUntouched)
{
    int16_t x, y, z;
    tiltedGravity(45.0f, 0.0f, &x, &y, &z);

    trackerProtocolFlags |= TP_CALIBRATING_MAG; // mag calibration running
    anglerad[AI_ROLL] = 0.5f;
    anglerad[AI_PITCH] = 0.5f;
    testMillis += 1000;
    tiltCompensationUpdate(true);

    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.5f);   // untouched
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], 0.5f);
}

TEST_F(TiltEstimatorTest, GuardLargeTiltNeverCapturesReference)
{
    int16_t x, y, z;
    tiltedGravity(45.0f, 0.0f, &x, &y, &z);     // beyond the 30 deg limit

    // The reference is never captured while the base stays tilted
    feedStable(x, y, z, 10);
    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.0f);
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], 0.0f);
}

TEST_F(TiltEstimatorTest, GuardLargeTiltAfterCapturePassesThrough)
{
    int16_t levelX = 0, levelY = 0, levelZ = ACC_1G_TEST;
    int16_t tiltX, tiltY, tiltZ;
    tiltedGravity(40.0f, 0.0f, &tiltX, &tiltY, &tiltZ);

    feedStable(levelX, levelY, levelZ, 5);      // reference captured at level
    feedStable(tiltX, tiltY, tiltZ, 30);        // base tilted beyond 30 deg

    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.0f);   // passthrough
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], 0.0f);
}

TEST_F(TiltEstimatorTest, NormGuardFreezesLastGoodEstimate)
{
    int16_t rollX, rollY, rollZ;
    tiltedGravity(10.0f, 0.0f, &rollX, &rollY, &rollZ);

    feedStable(0, 0, ACC_1G_TEST, 5);           // reference captured at level
    feedStable(rollX, rollY, rollZ, 30);        // converge to 10 deg roll

    float expected = 10.0f * DEG2RAD;
    EXPECT_NEAR(anglerad[AI_ROLL], expected, 0.5f * DEG2RAD);

    // Incoherent samples (linear acceleration / vibration): frozen
    feedStable(0, 0, 2000, 5);
    EXPECT_NEAR(anglerad[AI_ROLL], expected, 0.5f * DEG2RAD);
    EXPECT_NEAR(anglerad[AI_PITCH], 0.0f, 0.5f * DEG2RAD);
}

// --- relative compensation and reference reset ------------------------------

TEST_F(TiltEstimatorTest, CompensatesTiltRelativeReference)
{
    int16_t rollX, rollY, rollZ;
    tiltedGravity(10.0f, 0.0f, &rollX, &rollY, &rollZ);

    feedStable(0, 0, ACC_1G_TEST, 5);           // reference captured at level
    feedStable(rollX, rollY, rollZ, 30);        // base rolled 10 deg since then

    EXPECT_NEAR(anglerad[AI_ROLL], 10.0f * DEG2RAD, 0.5f * DEG2RAD);
    EXPECT_NEAR(anglerad[AI_PITCH], 0.0f, 0.5f * DEG2RAD);
}

TEST_F(TiltEstimatorTest, ReferenceResetRecapturesCurrentTilt)
{
    int16_t rollX, rollY, rollZ;
    tiltedGravity(10.0f, 0.0f, &rollX, &rollY, &rollZ);

    feedStable(0, 0, ACC_1G_TEST, 5);           // reference captured at level
    feedStable(rollX, rollY, rollZ, 30);        // base rolled 10 deg
    EXPECT_NEAR(anglerad[AI_ROLL], 10.0f * DEG2RAD, 0.5f * DEG2RAD);

    // Successful mag calibration: reference is reset and re-captured at the
    // current (tilted) orientation, so the constant part is not compensated
    tiltReferenceReset();
    setGravityAndTick(rollX, rollY, rollZ);
    EXPECT_NEAR(anglerad[AI_ROLL], 0.0f, 0.01f);
    EXPECT_NEAR(anglerad[AI_PITCH], 0.0f, 0.01f);

    // Back to level: the 10 deg relative tilt is compensated again
    feedStable(0, 0, ACC_1G_TEST, 30);
    EXPECT_NEAR(anglerad[AI_ROLL], -10.0f * DEG2RAD, 0.5f * DEG2RAD);
}

// --- integration with the sensor alignment frame ----------------------------

TEST_F(TiltEstimatorTest, UsesMagnetometerAlignmentFrame)
{
    // CW90 swap: dest[X]=src[Y], dest[Y]=-src[X], dest[Z]=src[Z].
    // A raw vector of (-G sin10, 0, G cos10) aligns to (0, G sin10, G cos10),
    // i.e. a 10 deg roll in the magnetometer frame.
    accAlign = CW90_DEG;

    feedStable(0, 0, ACC_1G_TEST, 5);           // reference: level in aligned frame

    int16_t rawX = (int16_t)lrintf(-ACC_1G_TEST * sinf(10.0f * DEG2RAD));
    int16_t rawZ = (int16_t)lrintf(ACC_1G_TEST * cosf(10.0f * DEG2RAD));
    feedStable(rawX, 0, rawZ, 30);

    EXPECT_NEAR(anglerad[AI_ROLL], 10.0f * DEG2RAD, 0.5f * DEG2RAD);
    EXPECT_NEAR(anglerad[AI_PITCH], 0.0f, 0.5f * DEG2RAD);
}

// --- rate gate ---------------------------------------------------------------

TEST_F(TiltEstimatorTest, RateGateSkipsUpdatesFasterThanInterval)
{
    int16_t rollX, rollY, rollZ;
    tiltedGravity(10.0f, 0.0f, &rollX, &rollY, &rollZ);

    // First update at the current clock: captures the level reference
    testAccRaw[X] = 0; testAccRaw[Y] = 0; testAccRaw[Z] = ACC_1G_TEST;
    tiltCompensationUpdate(true);
    ASSERT_EQ(anglerad[AI_ROLL], 0.0f);

    // 50 ms later with a new gravity vector: below the 100 ms gate, skipped
    testMillis += 50;
    testAccRaw[X] = rollX; testAccRaw[Y] = rollY; testAccRaw[Z] = rollZ;
    tiltCompensationUpdate(true);
    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.0f);   // not updated

    // After the gate opens the update runs (EMA first step toward the tilted sample)
    testMillis += 100;
    tiltCompensationUpdate(true);
    EXPECT_GT(anglerad[AI_ROLL], 0.0f);
}

// --- tilt servo elevation compensation (issue #169 extension) ----------------

// The implementation negates the coupling (bench sign fix, issue #169):
// the command solves sin(cmd) - cos(cmd) * K = sin(target) with the
// un-negated K = pitch * sin(H) + roll * cos(H); check the residual of
// that equation.
static float servoModelResidual(float cmdRad, float rollRad, float pitchRad,
                                float headingRad, float targetRad)
{
    float K = pitchRad * sinf(headingRad) + rollRad * cosf(headingRad);
    return sinf(cmdRad) - cosf(cmdRad) * K - sinf(targetRad);
}

TEST_F(TiltEstimatorTest, ServoCommandIsIdentityWithoutTilt)
{
    // anglerad zero (feature off / passthrough / no accel): the command is
    // the target unchanged, for any elevation and azimuth
    float headings[] = { 0.0f, 45.0f * DEG2RAD, 90.0f * DEG2RAD, 3.0f };
    float targets[]  = { 0.0f, 10.0f * DEG2RAD, 45.0f * DEG2RAD, 90.0f * DEG2RAD };

    for (unsigned i = 0; i < sizeof(headings) / sizeof(headings[0]); i++) {
        for (unsigned j = 0; j < sizeof(targets) / sizeof(targets[0]); j++) {
            EXPECT_NEAR(tiltServoElevationCommand(targets[j], headings[i]),
                        targets[j], 0.001f);
        }
    }
}

TEST_F(TiltEstimatorTest, ServoCommandSolvesFirstOrderModel)
{
    // Pure roll and pure pitch: the command must solve the model equation
    // across the whole azimuth range
    float target = 30.0f * DEG2RAD;

    anglerad[AI_ROLL] = 10.0f * DEG2RAD;
    anglerad[AI_PITCH] = 0.0f;
    for (float h = 0.0f; h < 6.2f; h += 0.3f) {
        float cmd = tiltServoElevationCommand(target, h);
        EXPECT_NEAR(servoModelResidual(cmd, anglerad[AI_ROLL], 0.0f, h, target),
                    0.0f, 0.001f);
    }

    anglerad[AI_ROLL] = 0.0f;
    anglerad[AI_PITCH] = -8.0f * DEG2RAD;
    target = 60.0f * DEG2RAD;
    for (float h = 0.0f; h < 6.2f; h += 0.3f) {
        float cmd = tiltServoElevationCommand(target, h);
        EXPECT_NEAR(servoModelResidual(cmd, 0.0f, anglerad[AI_PITCH], h, target),
                    0.0f, 0.001f);
    }
}

TEST_F(TiltEstimatorTest, ServoCommandDirectionAndBounds)
{
    // With the negated coupling (bench sign fix, issue #169), a positive
    // roll at H = 0 puts the command above the target; at H = 180 (negative
    // coupling) below. First-order magnitude bound with slack for the
    // second-order term of the exact solve (CONTRACT.md sections 11.1/13).
    float roll10 = 10.0f * DEG2RAD;
    float target = 45.0f * DEG2RAD;

    anglerad[AI_ROLL] = roll10;
    anglerad[AI_PITCH] = 0.0f;

    // H = 0: coupling +roll10 enters negated -> cmd above the target
    float cmd = tiltServoElevationCommand(target, 0.0f);
    EXPECT_GT(cmd, target);
    EXPECT_LT(cmd, target + roll10 + 0.02f);

    // H = 180 deg: coupling -roll10 -> cmd below the target
    cmd = tiltServoElevationCommand(target, 180.0f * DEG2RAD);
    EXPECT_LT(cmd, target);
    EXPECT_GT(cmd, target - roll10 - 0.02f);

    // H = 90 deg: zero coupling for a pure roll -> identity
    EXPECT_NEAR(tiltServoElevationCommand(target, 90.0f * DEG2RAD),
                target, 0.001f);
}

TEST_F(TiltEstimatorTest, ServoCommandFollowsEstimatorOutput)
{
    // Integration: roll the base 10 deg since a level reference, then the
    // servo command must reflect the anglerad written by the estimator
    int16_t rollX, rollY, rollZ;
    tiltedGravity(10.0f, 0.0f, &rollX, &rollY, &rollZ);

    feedStable(0, 0, ACC_1G_TEST, 5);           // reference captured at level
    feedStable(rollX, rollY, rollZ, 30);        // base rolled 10 deg

    ASSERT_GT(anglerad[AI_ROLL], 0.0f);
    float target = 30.0f * DEG2RAD;
    float cmd = tiltServoElevationCommand(target, 0.0f);
    EXPECT_GT(cmd, target);                     // positive roll at H = 0
    EXPECT_NEAR(servoModelResidual(cmd, anglerad[AI_ROLL], anglerad[AI_PITCH],
                                   0.0f, target), 0.0f, 0.001f);
}

TEST_F(TiltEstimatorTest, ServoCommandPassthroughWhenTiltLimitExceeded)
{
    // Guard 3 (passthrough beyond 30 deg) zeroes anglerad: identity command
    feedStable(0, 0, ACC_1G_TEST, 5);           // reference captured at level

    int16_t bigX, bigY, bigZ;
    tiltedGravity(40.0f, 0.0f, &bigX, &bigY, &bigZ);    // beyond the limit
    feedStable(bigX, bigY, bigZ, 30);

    ASSERT_FLOAT_EQ(anglerad[AI_ROLL], 0.0f);
    EXPECT_NEAR(tiltServoElevationCommand(30.0f * DEG2RAD, 1.0f),
                30.0f * DEG2RAD, 0.001f);
}

TEST_F(TiltEstimatorTest, ServoCommandPipelineIdentityIsBitExact)
{
    // The calcTilt() hook rounds the corrected command to whole degrees
    // (map() takes longs). Replicate that arithmetic here: with anglerad
    // zero (feature off / passthrough / no accel), the whole pipeline
    // deg -> rad -> command -> deg -> round must return each whole degree
    // unchanged, for any azimuth. Guards the identity property the hook
    // relies on against the libm round-trip error (~1e-5 deg, far below the
    // 0.5 deg rounding boundary).
    const float pi = 3.14159265358979f;
    for (int deg = 0; deg <= 90; deg++) {
        float rad = (float)deg * pi / 180.0f;                 // toRad
        float cmd = tiltServoElevationCommand(rad, 1.0f);
        float corrected = cmd * 180.0f / pi;                  // toDeg
        corrected = (float)((int)(corrected + 0.5f));         // round (hook)
        EXPECT_EQ(corrected, (float)deg);
    }
}
