/*
 * This file is part of u360gts, aka amv-open360tracker 32bits:
 * https://github.com/raul-ortega/u360gts
 *
 * u360gts is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * u360gts is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with u360gts.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * EPS speed tests — issue #173: the max_speed_filter gate consumes
 * epsVectorSpeed(). The time delta was truncated to uint16_t, so any
 * delta > 65535 ms wrapped and produced a bogus (huge) speed that the
 * gate rejected — exactly what happened with the boot-time baseline
 * (targetLast.time = 0) and with telemetry gaps longer than a minute.
 * These tests pin the speed computation for deltas beyond 16 bits.
 */

#include <stdint.h>
#include <stdbool.h>

#include "gtest/gtest.h"

extern "C" {
#include "tracker/gps_estimation.h"
#include "tracker/interpolation.h"

    // --- stubs for the firmware entry points gps_estimation.c references ---
    uint32_t fakeMillis = 0;
    uint32_t millis(void) { return fakeMillis; }

    bool iFull(void) { return false; }
    bool iPutPoint(uint32_t time, float heading, float speed) {
        (void)time; (void)heading; (void)speed;
        return false;
    }
    iPoint_t iEval(float a) {
        (void)a;
        iPoint_t p = {0, 0, 0};
        return p;
    }
    void iInit(uint8_t n) { (void)n; }
}

TEST(EpsSpeed, BasicSpeed) {
    // 100 m in 2 s -> 50 m/s
    EXPECT_FLOAT_EQ(50.0f, epsVectorSpeed(0, 2000, 100.0f));
}

TEST(EpsSpeed, ZeroDistanceIsZero) {
    EXPECT_FLOAT_EQ(0.0f, epsVectorSpeed(0, 2000, 0.0f));
}

TEST(EpsSpeed, SameTimeIsZero) {
    EXPECT_FLOAT_EQ(0.0f, epsVectorSpeed(5000, 5000, 100.0f));
}

TEST(EpsSpeed, DeltaBeyond16BitsDoesNotWrap) {
    // #173: 70 s since the baseline (e.g. the boot-time targetLast.time=0).
    // uint16 truncation wrapped 70000 ms to 4464 ms and inflated the speed
    // ~15x (10/4.464 = 2.24 m/s), making the max_speed_filter gate reject
    // legitimate fixes.
    const float speed = epsVectorSpeed(0, 70000, 10.0f);
    EXPECT_NEAR(10.0f / 70.0f, speed, 0.0001f);
    EXPECT_LT(speed, 1.0f);
}

TEST(EpsSpeed, MidRangeDeltaBeyond16Bits) {
    // delta = 131071 - 60000 = 71071 ms (> 65535, wraps as uint16 to 5535)
    const float speed = epsVectorSpeed(60000, 131071, 710.71f);
    EXPECT_NEAR(10.0f, speed, 0.01f);  // wrapped value would be ~128 m/s
}

TEST(EpsSpeed, LoadBootBaselineSpeed) {
    // epsVectorLoad with the home baseline (last_time=0) must compute the
    // speed over the real delta, not a wrapped one.
    epsVector_t v;
    epsVectorLoad(&v, 47403583, 8535850, 66.0f, 0, 66000);
    EXPECT_EQ(66000u, v.time);
    EXPECT_NEAR(1.0f, v.speed, 0.0001f);  // 66 m / 66 s; wrapped: ~142 m/s
}
