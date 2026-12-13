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

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include <limits.h>

#define BARO

extern "C" {
    #include "debug.h"

    #include "common/axis.h"
    #include "common/maths.h"

    #include "sensors/sensors.h"
    #include "drivers/sensor.h"
    #include "drivers/accgyro.h"
    #include "drivers/compass.h"
    #include "sensors/gyro.h"
    #include "sensors/compass.h"
    #include "sensors/acceleration.h"
    #include "sensors/barometer.h"

    #include "config/runtime_config.h"

    #include "rx/rx.h"

    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/imu.h"
    #include "flight/tilt_estimator.h"
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define DOWNWARDS_THRUST true
#define UPWARDS_THRUST false


TEST(FlightImuTest, TestCalculateHeading)
{
    //TODO: Add test cases using the Z dimension.
    // imuCalculateHeading() returns the heading in 0.1 degree units (0-3599),
    // with magnetic declination and OFFSET added (both zero in the tests).
    t_fp_vector north = {.A={1.0f, 0.0f, 0.0f}};
    EXPECT_EQ(imuCalculateHeading(&north), 0);

    t_fp_vector east = {.A={0.0f, 1.0f, 0.0f}};
    EXPECT_EQ(imuCalculateHeading(&east), 900);

    t_fp_vector south = {.A={-1.0f, 0.0f, 0.0f}};
    EXPECT_EQ(imuCalculateHeading(&south), 1800);

    t_fp_vector west = {.A={0.0f, -1.0f, 0.0f}};
    EXPECT_EQ(imuCalculateHeading(&west), 2700);

    t_fp_vector north_east = {.A={1.0f, 1.0f, 0.0f}};
    EXPECT_EQ(imuCalculateHeading(&north_east), 450);
}

// STUBS

extern "C" {
// anglerad[] is defined in flight/imu.c (linked here) and written by the tilt
// estimator (issue #169 chain tests below); imu.h does not declare it.
extern float anglerad[ANGLE_INDEX_COUNT];

uint32_t rcModeActivationMask;
int16_t rcCommand[4];
int16_t rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];

uint16_t acc_1G;
int16_t heading;
gyro_t gyro;
int16_t magADC[XYZ_AXIS_COUNT];
int32_t BaroAlt;
int16_t debug[DEBUG16_VALUE_COUNT];

uint8_t stateFlags;
uint16_t flightModeFlags;
uint8_t armingFlags;

int32_t sonarAlt;
int16_t accADC[XYZ_AXIS_COUNT];
int16_t gyroADC[XYZ_AXIS_COUNT];

// --- issue #169 chain-test stubs (tilt estimator + board alignment) --------
acc_t acc;                                   // defined in sensors/acceleration.c
sensor_align_e accAlign;                     // defined in sensors/acceleration.c
uint16_t trackerProtocolFlags;               // defined in config/runtime_config.c

uint32_t testSensorsMask = 0;                // sensors() stub: 0 = nothing detected
uint32_t testMillis = 100000;
int16_t testAccRaw[XYZ_AXIS_COUNT];

uint16_t enableFlightMode(flightModeFlags_e mask)
{
    return flightModeFlags |= (mask);
}

uint16_t disableFlightMode(flightModeFlags_e mask)
{
    return flightModeFlags &= ~(mask);
}

void gyroUpdate(void) {};
bool sensors(uint32_t mask)
{
    return testSensorsMask & mask;
};
void updateAccelerationReadings(rollAndPitchTrims_t *rollAndPitchTrims)
{
    UNUSED(rollAndPitchTrims);
}

uint32_t micros(void) { return 0; }
uint32_t millis(void) { return testMillis; }   // defined in drivers/system.c
bool isBaroCalibrationComplete(void) { return true; }
void performBaroCalibrationCycle(void) {}
int32_t baroCalculateAltitude(void) { return 0; }

// Tilt estimator dependencies (defined in config/config.c, drivers/system.c
// and common/printf.c): the feature stays off in unit tests, so the debug
// log sink is never reached.
bool feature(uint32_t mask)
{
    UNUSED(mask);
    return false;
}
int tfp_printf(const char *fmt, ...)
{
    UNUSED(fmt);
    return 0;
}
}

// --- heading tilt-compensation chain (issue #169) ---------------------------
//
// End-to-end check of the fix in sensors/compass.c: the magnetometer dip
// (vertical field component) must stay in Z, because imuCalculateHeading()'s
// tilt compensation cancels the tilt-induced heading leak through its
// -Z*sin(roll) term -- centring Z (the old magZero behaviour) removes the
// lever arm and makes the compensation an exact no-op (pan drift on the
// bench). The physical model mirrors
// u360gts-issue-team/work/firmware-169/pan_heading_sim.py:
//
//   world: X=north, Y=east, Z=up;  field B_w = (H, 0, -D), dip D > 0
//   board: R = Rz(psi) Ry(theta) Rx(phi) maps board -> world; world -> board
//          applies Rz(-psi), then Ry(-theta), then Rx(-phi)
//   accel: specific force = board up expressed in the board frame
//   estimator: roll = atan2(ay, az), pitch = atan2(-ax, sqrt(ay^2 + az^2)),
//              relative to the captured level reference
//
// The compensated heading must be invariant under tilt: heading(tilted) ==
// heading(level) for the same azimuth, whatever the board alignment sign
// conventions are (verified exactly by the simulation: worst diff 0.0000 deg
// across azimuths 0-315 and tilts up to 20 deg).

#define CHAIN_DEG2RAD (M_PIf / 180.0f)
#define CHAIN_ACC_1G  4096        // accelerometer 1g scale (counts)
#define CHAIN_H       126.0f      // horizontal field component (counts)
#define CHAIN_D       232.0f      // dip / vertical component (counts)

static void chainRotZ(float a, float v[3])
{
    float c = cosf(a), s = sinf(a);
    float x = v[0];
    v[0] = c * x - s * v[1];
    v[1] = s * x + c * v[1];
}

static void chainRotY(float a, float v[3])
{
    float c = cosf(a), s = sinf(a);
    float x = v[0];
    v[0] = c * x + s * v[2];
    v[2] = -s * x + c * v[2];
}

static void chainRotX(float a, float v[3])
{
    float c = cosf(a), s = sinf(a);
    float y = v[1], z = v[2];
    v[1] = c * y - s * z;
    v[2] = s * y + c * z;
}

struct ChainVectors {
    float mag[3];        // field in the board frame (counts)
    int16_t acc[3];      // gravity, specific force (counts)
};

// Field and gravity vectors in the board frame for a given orientation
static ChainVectors chainBoardVectors(float psiDeg, float rollDeg, float pitchDeg)
{
    ChainVectors out;
    float field[3] = { CHAIN_H, 0.0f, -CHAIN_D };    // north + dip down
    float up[3]    = { 0.0f, 0.0f, 1.0f };           // board up in world frame

    float pz = -psiDeg * CHAIN_DEG2RAD;
    float ty = -pitchDeg * CHAIN_DEG2RAD;
    float rx = -rollDeg * CHAIN_DEG2RAD;
    chainRotZ(pz, field); chainRotY(ty, field); chainRotX(rx, field);
    chainRotZ(pz, up);    chainRotY(ty, up);    chainRotX(rx, up);

    out.mag[X] = field[X];
    out.mag[Y] = field[Y];
    out.mag[Z] = field[Z];
    out.acc[X] = (int16_t)lrintf(up[X] * CHAIN_ACC_1G);
    out.acc[Y] = (int16_t)lrintf(up[Y] * CHAIN_ACC_1G);
    out.acc[Z] = (int16_t)lrintf(up[Z] * CHAIN_ACC_1G);
    return out;
}

// Signed circular error between a heading readout (0.1 deg units) and a
// reference azimuth, in 0.1 deg units
static int headingErrorTenthDeg(int16_t heading, float trueDeg)
{
    float err = heading / 10.0f - trueDeg;
    while (err > 180.0f) err -= 360.0f;
    while (err < -180.0f) err += 360.0f;
    return (int)lrintf(err * 10.0f);
}

// Signed circular difference between two heading readouts (0.1 deg units)
static int headingDiffTenthDeg(int16_t a, int16_t b)
{
    int err = a - b;
    while (err > 3600) err -= 3600;
    while (err < -3600) err += 3600;
    if (err > 1800) err -= 3600;
    if (err < -1800) err += 3600;
    return err;
}

extern "C" bool chainAccRead(int16_t *dst)
{
    dst[X] = testAccRaw[X];
    dst[Y] = testAccRaw[Y];
    dst[Z] = testAccRaw[Z];
    return true;
}

class HeadingTiltChainTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        anglerad[AI_ROLL] = 0.0f;
        anglerad[AI_PITCH] = 0.0f;
        trackerProtocolFlags = 0;
        testSensorsMask = SENSOR_ACC;
        testMillis = 100000;
        accAlign = CW0_DEG;
        acc_1G = CHAIN_ACC_1G;
        acc.read = chainAccRead;
        tiltReferenceReset();
    }

    // Feed the accelerometer with a gravity vector and run n estimator ticks
    // (the clock always advances, so the 100 ms rate gate passes)
    void feedGravity(const int16_t vec[3], int n)
    {
        testAccRaw[X] = vec[0];
        testAccRaw[Y] = vec[1];
        testAccRaw[Z] = vec[2];
        for (int i = 0; i < n; i++) {
            testMillis += 1000;
            tiltCompensationUpdate(true, 30);
        }
    }
};

TEST_F(HeadingTiltChainTest, HeadingStableUnderRollWithDipKept)
{
    // Level reference capture, then roll the base 10 degrees: the estimator
    // must report it and imuCalculateHeading() must hold the heading at the
    // level value (0 deg at psi = 0, field along board X). This is the
    // property the compass.c fix restores: with the dip kept in Z the
    // -Z*sin(roll) term cancels the tilt-induced leak; with the old magZero
    // centring Z was ~0, the term vanished and the heading drifted ~tan(dip)
    // per degree of roll (~1.84 deg/deg at dip 61.5 deg), which the pan
    // servo then chased.
    const int16_t level[3] = { 0, 0, CHAIN_ACC_1G };
    feedGravity(level, 5);

    ChainVectors bv = chainBoardVectors(0.0f, 10.0f, 0.0f);
    feedGravity(bv.acc, 60);

    EXPECT_NEAR(anglerad[AI_ROLL], 10.0f * CHAIN_DEG2RAD, 0.5f * CHAIN_DEG2RAD);
    EXPECT_NEAR(anglerad[AI_PITCH], 0.0f, 0.5f * CHAIN_DEG2RAD);

    t_fp_vector mag = { .A = { bv.mag[X], bv.mag[Y], bv.mag[Z] } };
    EXPECT_NEAR(headingErrorTenthDeg(imuCalculateHeading(&mag), 0.0f), 0, 10);
}

TEST_F(HeadingTiltChainTest, HeadingInvariantUnderTiltAcrossAzimuths)
{
    // The compensation property, convention-independent: for every azimuth
    // and tilt, the compensated heading must equal the level-board heading
    // of the same azimuth (pan_heading_sim.py: worst diff 0.0000 deg).
    const float azimuts[] = { 0.0f, 45.0f, 90.0f, 135.0f, 180.0f, 225.0f, 270.0f, 315.0f };
    const float tilts[][2] = {
        { 10.0f, 0.0f }, { -10.0f, 0.0f },
        { 0.0f, 10.0f }, { 0.0f, -10.0f },
        { 10.0f, 10.0f }, { -10.0f, -10.0f },
        { 20.0f, 5.0f }, { 5.0f, -20.0f },
    };
    const int16_t level[3] = { 0, 0, CHAIN_ACC_1G };

    for (unsigned a = 0; a < sizeof(azimuts) / sizeof(azimuts[0]); a++) {
        // Level board at this azimuth: reference capture + level heading
        tiltReferenceReset();
        ChainVectors lvl = chainBoardVectors(azimuts[a], 0.0f, 0.0f);
        feedGravity(level, 5);                      // up vector is azimuth-invariant
        t_fp_vector magLevel = { .A = { lvl.mag[X], lvl.mag[Y], lvl.mag[Z] } };
        int16_t headingLevel = imuCalculateHeading(&magLevel);

        for (unsigned t = 0; t < sizeof(tilts) / sizeof(tilts[0]); t++) {
            tiltReferenceReset();
            feedGravity(level, 5);                  // fresh level reference
            ChainVectors bv = chainBoardVectors(azimuts[a], tilts[t][0], tilts[t][1]);
            feedGravity(bv.acc, 60);                // EMA converges to the tilt

            t_fp_vector mag = { .A = { bv.mag[X], bv.mag[Y], bv.mag[Z] } };
            int16_t heading = imuCalculateHeading(&mag);
            EXPECT_NEAR(headingDiffTenthDeg(heading, headingLevel), 0, 5)
                << "psi=" << azimuts[a] << " roll=" << tilts[t][0] << " pitch=" << tilts[t][1];
        }
    }
}

TEST_F(HeadingTiltChainTest, HeadingIgnoresZWhenCompensationOff)
{
    // Safety property of the compass.c fix: with anglerad zero (feature off,
    // passthrough, no accelerometer) the heading reduces to atan2(Y, X) and
    // Z is inert -- keeping the dip in Z changes nothing for existing users.
    anglerad[AI_ROLL] = 0.0f;
    anglerad[AI_PITCH] = 0.0f;

    t_fp_vector withDip    = { .A = { CHAIN_H, 40.0f, -CHAIN_D } };
    t_fp_vector dipCentred = { .A = { CHAIN_H, 40.0f, 0.0f } };
    EXPECT_EQ(imuCalculateHeading(&withDip), imuCalculateHeading(&dipCentred));
}

TEST_F(HeadingTiltChainTest, CentredZLeavesTiltDriftUncancelled)
{
    // Root cause of the pan drift (issue #169), pinned as documentation: the
    // old pipeline centred Z with magZero, removing the dip lever arm, so
    // the populated anglerad could not cancel the tilt-induced heading leak
    // -- the compensation was an exact no-op and the heading kept the raw
    // tilt error (~tan(dip) per degree of roll).
    const float phi = 10.0f * CHAIN_DEG2RAD;
    anglerad[AI_ROLL] = phi;
    anglerad[AI_PITCH] = 0.0f;

    // Field rolled 10 deg, then the old magZero centring subtracts
    // magZero->raw[Z] = -D from Z: Z becomes -D cos(phi) + D = D(1 - cos phi),
    // the dip lever arm is gone but the roll-induced Y leak remains.
    ChainVectors bv = chainBoardVectors(0.0f, 10.0f, 0.0f);
    t_fp_vector dipCentred = { .A = { bv.mag[X], bv.mag[Y], bv.mag[Z] + CHAIN_D } };
    int16_t heading = imuCalculateHeading(&dipCentred);

    // The -Z*sin(roll) term can no longer cancel the leak, so the heading
    // keeps the raw tilt error: Yh = -D sin(phi), Xh = H -> ~ -17.7 deg at
    // dip 61.5 deg (pan_heading_sim.py: 17.731 deg at roll 10 deg).
    float expectedDeg = atan2f(-CHAIN_D * sinf(phi), CHAIN_H) * 180.0f / M_PIf;
    EXPECT_NEAR(headingErrorTenthDeg(heading, expectedDeg), 0, 5);
    EXPECT_GE(abs(headingErrorTenthDeg(heading, 0.0f)), 100);   // it drifts: not north
}
