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
static uint8_t testTiltLimitDeg = 30;             // mirrors masterConfig.tilt_comp_limit default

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
        testTiltLimitDeg = 30;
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
        tiltCompensationUpdate(true, testTiltLimitDeg);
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
    tiltCompensationUpdate(false, testTiltLimitDeg);  // feature off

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
    tiltCompensationUpdate(true, testTiltLimitDeg);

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
    tiltCompensationUpdate(true, testTiltLimitDeg);

    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.5f);   // untouched
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], 0.5f);
}

TEST_F(TiltEstimatorTest, GuardLargeTiltNeverCapturesReference)
{
    int16_t x, y, z;
    tiltedGravity(45.0f, 0.0f, &x, &y, &z);     // beyond the default 30 deg limit

    // The reference is never captured while the base stays tilted
    feedStable(x, y, z, 10);
    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.0f);
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], 0.0f);
}

TEST_F(TiltEstimatorTest, GuardLargeTiltHoldsLastCorrection)
{
    // Guard 3 (hold, issue #169 follow-up): beyond the limit the correction
    // freezes at the last in-limit value instead of snapping to identity.
    // The EMA tracks the tilt live until the boundary is crossed, so the
    // held value sits between the mid tilt and the limit -- not exactly the
    // converged mid value.
    int16_t levelX = 0, levelY = 0, levelZ = ACC_1G_TEST;
    int16_t midX, midY, midZ;
    int16_t tiltX, tiltY, tiltZ;
    tiltedGravity(20.0f, 0.0f, &midX, &midY, &midZ);    // within the 30 deg limit
    tiltedGravity(40.0f, 0.0f, &tiltX, &tiltY, &tiltZ); // beyond the limit

    feedStable(levelX, levelY, levelZ, 5);      // reference captured at level
    feedStable(midX, midY, midZ, 20);           // converge to 20 deg (in limit)
    const float midRoll = anglerad[AI_ROLL];
    ASSERT_NEAR(midRoll, 20.0f * DEG2RAD, 0.5f * DEG2RAD);

    feedStable(tiltX, tiltY, tiltZ, 30);        // cross the boundary, then hold
    const float heldRoll = anglerad[AI_ROLL];
    const float heldPitch = anglerad[AI_PITCH];
    EXPECT_GT(heldRoll, midRoll);                       // tracked live...
    EXPECT_LT(heldRoll, 30.5f * DEG2RAD);               // ...up to the limit

    // Frozen: further beyond-limit ticks do not move the correction
    feedStable(tiltX, tiltY, tiltZ, 20);
    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], heldRoll);
    EXPECT_FLOAT_EQ(anglerad[AI_PITCH], heldPitch);
}

TEST_F(TiltEstimatorTest, GuardCustomLimitTriggersEarlier)
{
    // tilt_comp_limit is a parameter: 10 deg compensates 8 deg but holds 15 deg
    testTiltLimitDeg = 10;
    int16_t midX, midY, midZ, overX, overY, overZ;
    tiltedGravity(8.0f, 0.0f, &midX, &midY, &midZ);     // within 10 deg
    tiltedGravity(15.0f, 0.0f, &overX, &overY, &overZ); // beyond 10 deg

    feedStable(0, 0, ACC_1G_TEST, 5);            // reference at level
    feedStable(midX, midY, midZ, 20);            // 8 deg compensated
    const float heldRoll = anglerad[AI_ROLL];
    ASSERT_GT(heldRoll, 5.0f * DEG2RAD);

    feedStable(overX, overY, overZ, 30);         // 15 deg > limit 10 -> hold
    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], heldRoll);

    // With the default limit (30 deg) the same 15 deg IS compensated
    testTiltLimitDeg = 30;
    tiltReferenceReset();
    feedStable(0, 0, ACC_1G_TEST, 5);            // re-capture at level
    feedStable(overX, overY, overZ, 20);         // 15 deg < limit 30
    EXPECT_NEAR(anglerad[AI_ROLL], 15.0f * DEG2RAD, 0.5f * DEG2RAD);
}

TEST_F(TiltEstimatorTest, GuardZeroLimitNeverHolds)
{
    // tilt_comp_limit = 0: the limit is disabled, 45 deg is compensated
    testTiltLimitDeg = 0;
    int16_t tiltX, tiltY, tiltZ;
    tiltedGravity(45.0f, 0.0f, &tiltX, &tiltY, &tiltZ);

    feedStable(0, 0, ACC_1G_TEST, 5);            // reference at level
    feedStable(tiltX, tiltY, tiltZ, 30);         // 45 deg: no hold
    EXPECT_NEAR(anglerad[AI_ROLL], 45.0f * DEG2RAD, 1.0f * DEG2RAD);
}

TEST_F(TiltEstimatorTest, GuardRecoveryAfterHoldResumesLiveEstimate)
{
    // Beyond the limit the correction holds (a real value, not the identity
    // zero); back in range it resumes the LIVE estimate -- the recovery
    // transient is bounded by the tilt change, unlike the old identity snap
    // (which would have jumped held -> 0 -> live)
    int16_t midX, midY, midZ, bigX, bigY, bigZ, backX, backY, backZ;
    tiltedGravity(20.0f, 0.0f, &midX, &midY, &midZ);
    tiltedGravity(40.0f, 0.0f, &bigX, &bigY, &bigZ);
    tiltedGravity(25.0f, 0.0f, &backX, &backY, &backZ);

    feedStable(0, 0, ACC_1G_TEST, 5);            // reference at level
    feedStable(midX, midY, midZ, 20);            // 20 deg compensated
    feedStable(bigX, bigY, bigZ, 30);            // beyond limit -> hold
    const float heldRoll = anglerad[AI_ROLL];
    ASSERT_GT(heldRoll, 0.0f);                   // held a real correction

    feedStable(backX, backY, backZ, 30);         // back in range -> live 25 deg
    EXPECT_NEAR(anglerad[AI_ROLL], 25.0f * DEG2RAD, 0.5f * DEG2RAD);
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
    tiltCompensationUpdate(true, testTiltLimitDeg);
    ASSERT_EQ(anglerad[AI_ROLL], 0.0f);

    // 50 ms later with a new gravity vector: below the 100 ms gate, skipped
    testMillis += 50;
    testAccRaw[X] = rollX; testAccRaw[Y] = rollY; testAccRaw[Z] = rollZ;
    tiltCompensationUpdate(true, testTiltLimitDeg);
    EXPECT_FLOAT_EQ(anglerad[AI_ROLL], 0.0f);   // not updated

    // After the gate opens the update runs (EMA first step toward the tilted sample)
    testMillis += 100;
    tiltCompensationUpdate(true, testTiltLimitDeg);
    EXPECT_GT(anglerad[AI_ROLL], 0.0f);
}

// --- tilt servo elevation compensation (issue #169 extension) ----------------

// The board rotates with the pan, so its forward axis is the pointing
// direction: a base tilt toward/away from the target is pitch, and only pitch
// changes the elevation. The command solves sin(cmd) + cos(cmd) * K = sin(target)
// with K = -pitch (bench sign fix, issue #169); check the residual.
static float servoModelResidual(float cmdRad, float pitchRad, float targetRad)
{
    float K = -pitchRad;
    return sinf(cmdRad) + cosf(cmdRad) * K - sinf(targetRad);
}

TEST_F(TiltEstimatorTest, ServoCommandIsIdentityWithoutTilt)
{
    // anglerad zero (feature off / no accel data): the command is
    // the target unchanged, for any elevation
    float targets[]  = { 0.0f, 10.0f * DEG2RAD, 45.0f * DEG2RAD, 90.0f * DEG2RAD };

    for (unsigned j = 0; j < sizeof(targets) / sizeof(targets[0]); j++) {
        EXPECT_NEAR(tiltServoElevationCommand(targets[j]), targets[j], 0.001f);
    }
}

TEST_F(TiltEstimatorTest, ServoCommandSolvesFirstOrderModel)
{
    // Pure pitch: the command must solve the model equation for forward and
    // backward tilts of any magnitude, across the elevation range
    float targets[] = { 0.0f, 30.0f * DEG2RAD, 60.0f * DEG2RAD };
    float pitches[] = { -15.0f * DEG2RAD, -5.0f * DEG2RAD,
                        5.0f * DEG2RAD, 15.0f * DEG2RAD };

    for (unsigned i = 0; i < sizeof(pitches) / sizeof(pitches[0]); i++) {
        anglerad[AI_ROLL] = 0.0f;
        anglerad[AI_PITCH] = pitches[i];
        for (unsigned j = 0; j < sizeof(targets) / sizeof(targets[0]); j++) {
            float cmd = tiltServoElevationCommand(targets[j]);
            EXPECT_NEAR(servoModelResidual(cmd, pitches[i], targets[j]),
                        0.0f, 0.001f);
        }
    }
}

TEST_F(TiltEstimatorTest, ServoCommandIgnoresRoll)
{
    // A sideways base tilt only rolls the antenna about its boresight and does
    // not change the elevation: a pure roll must leave the command at target
    // (the old heading-projected model wrongly moved the arm here).
    anglerad[AI_PITCH] = 0.0f;
    float rolls[] = { -25.0f * DEG2RAD, -10.0f * DEG2RAD,
                       10.0f * DEG2RAD,  25.0f * DEG2RAD };
    float target = 35.0f * DEG2RAD;

    for (unsigned i = 0; i < sizeof(rolls) / sizeof(rolls[0]); i++) {
        anglerad[AI_ROLL] = rolls[i];
        EXPECT_NEAR(tiltServoElevationCommand(target), target, 1e-6f);
    }
}

TEST_F(TiltEstimatorTest, ServoCommandDirectionAndBounds)
{
    // Bench expectation (issue #169): tilting the base toward the target
    // (nose-down, positive pitch) raises the arm (cmd above target); tilting
    // away (negative pitch) lowers it (cmd below target). First-order
    // magnitude with slack for the second-order term of the exact solve
    // (CONTRACT.md sections 11.1/13).
    float pitch10 = 10.0f * DEG2RAD;
    float target = 45.0f * DEG2RAD;

    anglerad[AI_ROLL] = 0.0f;

    // Forward (nose-down): arm up
    anglerad[AI_PITCH] = pitch10;
    float cmd = tiltServoElevationCommand(target);
    EXPECT_GT(cmd, target);
    EXPECT_LT(cmd, target + pitch10 + 0.02f);

    // Backward (nose-up): arm down
    anglerad[AI_PITCH] = -pitch10;
    cmd = tiltServoElevationCommand(target);
    EXPECT_LT(cmd, target);
    EXPECT_GT(cmd, target - pitch10 - 0.02f);

    // No pitch: identity
    anglerad[AI_PITCH] = 0.0f;
    EXPECT_NEAR(tiltServoElevationCommand(target), target, 0.001f);
}

TEST_F(TiltEstimatorTest, ServoCommandFollowsEstimatorOutput)
{
    // Integration: tilt the base 10 deg toward the target since a level
    // reference (nose-down = positive pitch), then the servo command must
    // reflect the anglerad written by the estimator and raise the arm
    int16_t pitchX, pitchY, pitchZ;
    tiltedGravity(0.0f, 10.0f, &pitchX, &pitchY, &pitchZ);

    feedStable(0, 0, ACC_1G_TEST, 5);           // reference captured at level
    feedStable(pitchX, pitchY, pitchZ, 30);     // base pitched 10 deg forward

    ASSERT_GT(anglerad[AI_PITCH], 0.0f);
    float target = 30.0f * DEG2RAD;
    float cmd = tiltServoElevationCommand(target);
    EXPECT_GT(cmd, target);                     // forward tilt raises the arm
    EXPECT_NEAR(servoModelResidual(cmd, anglerad[AI_PITCH], target),
                0.0f, 0.001f);
}

TEST_F(TiltEstimatorTest, ServoCommandHeldCorrectionWhenTiltLimitExceeded)
{
    // Guard 3 (hold beyond the limit): the servo command keeps compensating
    // with the held (last in-limit) correction instead of snapping to identity
    feedStable(0, 0, ACC_1G_TEST, 5);           // reference captured at level

    int16_t midX, midY, midZ, bigX, bigY, bigZ;
    tiltedGravity(0.0f, 20.0f, &midX, &midY, &midZ);    // within the limit
    tiltedGravity(0.0f, 40.0f, &bigX, &bigY, &bigZ);    // beyond the limit
    feedStable(midX, midY, midZ, 20);
    feedStable(bigX, bigY, bigZ, 30);
    const float heldPitch = anglerad[AI_PITCH];
    ASSERT_GT(heldPitch, 0.0f);                         // not the identity zero
    EXPECT_LT(heldPitch, 30.5f * DEG2RAD);              // frozen below the limit

    // The command must satisfy the servo model with the HELD pitch (a forward
    // tilt puts it above the target -- not the identity target)
    const float target = 30.0f * DEG2RAD;
    const float cmd = tiltServoElevationCommand(target);
    EXPECT_GT(cmd, target);
    EXPECT_NEAR(servoModelResidual(cmd, heldPitch, target), 0.0f, 0.001f);
}

TEST_F(TiltEstimatorTest, ServoCommandPipelineIdentityIsBitExact)
{
    // The calcTilt() hook rounds the corrected command to whole degrees
    // (map() takes longs). Replicate that arithmetic here: with anglerad
    // zero (feature off / no accel data), the whole pipeline
    // deg -> rad -> command -> deg -> round must return each whole degree
    // unchanged. Guards the identity property the hook relies on against the
    // libm round-trip error (~1e-5 deg, far below the 0.5 deg rounding
    // boundary).
    const float pi = 3.14159265358979f;
    for (int deg = 0; deg <= 90; deg++) {
        float rad = (float)deg * pi / 180.0f;                 // toRad
        float cmd = tiltServoElevationCommand(rad);
        float corrected = cmd * 180.0f / pi;                  // toDeg
        corrected = (float)((int)(corrected + 0.5f));         // round (hook)
        EXPECT_EQ(corrected, (float)deg);
    }
}
