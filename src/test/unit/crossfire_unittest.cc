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
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
    #include "tracker/telemetry.h"

    void crossfire_encodeTargetData(uint8_t data);
    uint8_t crc8(const uint8_t *ptr, uint32_t len);

    extern uint8_t telemetryRxBufferCount;
    extern uint8_t posCount;

    // Definitions of the telemetry state written by crossfire.c
    bool gotAlt = false;
    bool gotFix = false;
    int32_t telemetry_lat = 0;
    int32_t telemetry_lon = 0;
    int16_t telemetry_alt = 0;
    int16_t telemetry_sats = 0;
    float telemetry_course = 0;
    float telemetry_speed = 0;
    uint8_t telemetry_failed_cs = 0;
    uint8_t telemetry_fixtype = 0;
    uint8_t telemetry_frame_ok = 0;
}

static void resetCrossfireState(void)
{
    gotFix = false;
    gotAlt = false;
    posCount = 0;
    telemetryRxBufferCount = 0;
    telemetry_lat = 0;
    telemetry_lon = 0;
    telemetry_alt = 0;
    telemetry_sats = 0;
    telemetry_course = 0;
    telemetry_speed = 0;
    telemetry_failed_cs = 0;
    telemetry_frame_ok = 0;
    telemetry_fixtype = 0;
}

// Build a 19-byte CRSF GPS frame: RADIO_ADDRESS, length, GPS_ID, lat, lon,
// speed, course, altitude (+1000 offset as sent by the radio), sats, CRC8.
static int buildGpsFrame(uint8_t *frame, int32_t lat, int32_t lon,
                         uint16_t speed, uint16_t course, int16_t altRaw,
                         uint8_t sats, bool corruptCrc)
{
    frame[0] = 0xEA;  // RADIO_ADDRESS
    frame[1] = 0x11;  // payload length: GPS_ID + 16 data bytes
    frame[2] = 0x02;  // GPS_ID
    frame[3] = (lat >> 24) & 0xFF;
    frame[4] = (lat >> 16) & 0xFF;
    frame[5] = (lat >> 8) & 0xFF;
    frame[6] = lat & 0xFF;
    frame[7] = (lon >> 24) & 0xFF;
    frame[8] = (lon >> 16) & 0xFF;
    frame[9] = (lon >> 8) & 0xFF;
    frame[10] = lon & 0xFF;
    frame[11] = (speed >> 8) & 0xFF;
    frame[12] = speed & 0xFF;
    frame[13] = (course >> 8) & 0xFF;
    frame[14] = course & 0xFF;
    frame[15] = ((uint16_t) altRaw >> 8) & 0xFF;
    frame[16] = (uint16_t) altRaw & 0xFF;
    frame[17] = sats;
    frame[18] = crc8(&frame[2], 16);
    if (corruptCrc) {
        frame[18] ^= 0x55;
    }
    return 19;
}

static void feedFrame(const uint8_t *frame, int len)
{
    for (int i = 0; i < len; i++) {
        crossfire_encodeTargetData(frame[i]);
    }
}

// Issue #171: ELRS broadcasts GPS frames with zero lat/lon while the aircraft
// has no fix. Zero used to pass the 0xFF validity check and latch protocol
// autodetection onto CROSSFIRE with a bogus 0.0000 position.
TEST(CrossfireTest, ZeroFixDoesNotLatch)
{
    resetCrossfireState();

    uint8_t frame[19];
    int len = buildGpsFrame(frame, 0, 0, 0, 0, 1000, 0, false);
    feedFrame(frame, len);
    feedFrame(frame, len);

    EXPECT_FALSE(gotFix);
    EXPECT_EQ(posCount, 2);  // position fields seen, but no satellites yet
}

TEST(CrossfireTest, ValidFixSetsGotFix)
{
    resetCrossfireState();

    uint8_t frame[19];
    int len = buildGpsFrame(frame, 474000000, 8530000, 0, 18000, 1500, 7, false);
    feedFrame(frame, len);

    EXPECT_TRUE(gotFix);
    EXPECT_EQ(telemetry_lat, 47400000);  // parser divides by 10
    EXPECT_EQ(telemetry_lon, 853000);
    EXPECT_EQ(telemetry_sats, 7);
    EXPECT_EQ(telemetry_alt, 500);       // 1500 - 1000 offset
    EXPECT_TRUE(gotAlt);
    EXPECT_EQ(posCount, 0);
}

// The satellite threshold matches LTM and PitLab: below 5 sats a position is
// not trusted, at 5 it is.
TEST(CrossfireTest, FixRequiresFiveSats)
{
    resetCrossfireState();

    uint8_t frame[19];
    int len = buildGpsFrame(frame, 474000000, 8530000, 0, 0, 1000, 4, false);
    feedFrame(frame, len);
    EXPECT_FALSE(gotFix);

    len = buildGpsFrame(frame, 474000000, 8530000, 0, 0, 1000, 5, false);
    feedFrame(frame, len);
    EXPECT_TRUE(gotFix);
}

// Boot scenario from issue #171: an unfixed stream first, a real fix later on
// the same wire. The tracker must ignore the zero positions and pick the fix
// up as soon as it arrives.
TEST(CrossfireTest, NoFixThenFix)
{
    resetCrossfireState();

    uint8_t frame[19];
    int len = buildGpsFrame(frame, 0, 0, 0, 0, 1000, 0, false);
    feedFrame(frame, len);
    feedFrame(frame, len);
    EXPECT_FALSE(gotFix);
    EXPECT_EQ(telemetry_lat, 0);

    len = buildGpsFrame(frame, 474000000, 8530000, 0, 0, 1500, 9, false);
    feedFrame(frame, len);
    EXPECT_TRUE(gotFix);
    EXPECT_EQ(telemetry_lat, 47400000);
    EXPECT_EQ(telemetry_sats, 9);
}

// A field whose most significant byte is 0xFF marks "no data" (CRSF
// convention) and must not be parsed.
TEST(CrossfireTest, MissingFieldsAreRejected)
{
    resetCrossfireState();

    uint8_t frame[19];
    int len = buildGpsFrame(frame, -1, -1, 0xFFFF, 0xFFFF, -1, 0xFF, false);
    feedFrame(frame, len);

    EXPECT_FALSE(gotFix);
    EXPECT_FALSE(gotAlt);
    EXPECT_EQ(telemetry_lat, 0);
    EXPECT_EQ(telemetry_sats, 0);
}

TEST(CrossfireTest, CorruptCrcIsRejected)
{
    resetCrossfireState();

    uint8_t frame[19];
    int len = buildGpsFrame(frame, 474000000, 8530000, 0, 0, 1500, 7, true);
    feedFrame(frame, len);

    EXPECT_FALSE(gotFix);
    EXPECT_EQ(telemetry_failed_cs, 1);
    EXPECT_EQ(telemetry_lat, 0);
}

// issue #175: a CRC-valid frame signals frame-ok (the protocol name can be
// shown before a fix), even with zero satellites; a CRC-corrupt frame must
// not signal.
TEST(CrossfireTest, ValidCrcSignalsFrameOk)
{
    resetCrossfireState();

    uint8_t frame[19];
    int len = buildGpsFrame(frame, 0, 0, 0, 0, 1000, 0, false);
    feedFrame(frame, len);
    EXPECT_EQ(telemetry_frame_ok, 1);
    EXPECT_FALSE(gotFix);

    resetCrossfireState();
    len = buildGpsFrame(frame, 474000000, 8530000, 0, 0, 1500, 7, true);
    feedFrame(frame, len);
    EXPECT_EQ(telemetry_frame_ok, 0);
}
