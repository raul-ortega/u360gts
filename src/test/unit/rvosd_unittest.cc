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

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
    #include "tracker/telemetry.h"

    void rvosd_encodeTargetData(uint8_t data);

    // Parser state (defined in rvosd.c) reset between tests.
    extern uint8_t frame_started;
    extern uint8_t checksum_index;

    // Definitions of the telemetry state written by rvosd.c
    bool gotAlt = false;
    bool gotFix = false;
    int32_t telemetry_lat = 0;
    int32_t telemetry_lon = 0;
    int16_t telemetry_alt = 0;
    int16_t telemetry_sats = 0;
    uint8_t telemetry_failed_cs = 0;
}

static void resetRvosdState(void)
{
    gotFix = false;
    gotAlt = false;
    telemetry_lat = 0;
    telemetry_lon = 0;
    telemetry_alt = 0;
    telemetry_sats = 0;
    telemetry_failed_cs = 0;
    frame_started = 0;
    checksum_index = 0;
}

// Feed one complete `$<body>*<checksum>` sentence to the RVOSD parser. The
// checksum is the XOR of every byte between '$' and '*', computed here so the
// caller only supplies the body. A trailing '\r' is fed afterwards because the
// parser only evaluates the checksum when the byte following the two hex
// digits arrives.
static void feedSentence(const char *body)
{
    uint8_t cs = 0;
    for (const char *p = body; *p; p++) {
        cs ^= (uint8_t)*p;
    }
    rvosd_encodeTargetData('$');
    for (const char *p = body; *p; p++) {
        rvosd_encodeTargetData((uint8_t)*p);
    }
    rvosd_encodeTargetData('*');
    char hex[3];
    snprintf(hex, sizeof(hex), "%02X", cs);
    rvosd_encodeTargetData((uint8_t)hex[0]);
    rvosd_encodeTargetData((uint8_t)hex[1]);
    rvosd_encodeTargetData('\r');
}

// Issue #176: NMEA sentences use the same `$...*XX` framing and XOR checksum
// as RVOSD. Before the fix the RVOSD parser accepted them (its first-field
// check only rejected '0'), so the protocol autodetector latched onto RVOSD
// when the configurator fed it GPS (NMEA) or MAVLink telemetry.
TEST(RvosdTest, NmeaSentencesDoNotLatch)
{
    resetRvosdState();

    feedSentence("GPGGA,192524,3936.4528,N,10503.7798,W,1,08,0.9,1612.1,M,32.6,M,0,0000");
    feedSentence("GPGSA,A,3,007,002,005,006,008,026,,,,,,,2.86,1.43,2.47");

    EXPECT_FALSE(gotFix);
    EXPECT_FALSE(gotAlt);
}

// A genuine RVOSD frame (`$1,...`) must still be accepted.
TEST(RvosdTest, ValidRvosdFrameSetsGotFix)
{
    resetRvosdState();

    feedSentence("1,1,00194723,41.572332,N,001.973692,E,+00312,+00312,254,0021,0000,005,+000,220,000,000,000,000,1156,0002,00050,0161,06,000,0033,0");

    EXPECT_TRUE(gotFix);
    EXPECT_TRUE(gotAlt);
}

// The `$0` "invalid" RVOSD frame carries no usable data and must not produce a
// fix (behavior unchanged from before the fix).
TEST(RvosdTest, InvalidRvosdFrameIsRejected)
{
    resetRvosdState();

    feedSentence("0,1,00194723,41.572332,N,001.973692,E,+00312,+00312,254,0021,0000,005,+000,220,000,000,000,000,1156,0002,00050,0161,06,000,0033,0");

    EXPECT_FALSE(gotFix);
}