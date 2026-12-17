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
 * FrSky X (SmartPort RX) parser tests — issue #170: iNav 8.0 moved the GNSS
 * state out of the legacy Tmp2 ID 0x0410 to FSSP_DATAID_GNSS 0x0480 (PR
 * iNavFlight/inav#9868) and iNav 10 removed the legacy IDs (PR
 * iNavFlight/inav#10362). The ABCD value encoding is unchanged, so both IDs
 * must decode to the same satellite count per provider.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
#include "tracker/telemetry.h"

    void processSportPacket(uint8_t *packet);

    extern uint8_t sats;  // frskyx.c

    // Definitions of the telemetry state written by frskyx.c
    bool gotAlt = false;
    bool gotFix = false;
    int32_t telemetry_lat = 0;
    int32_t telemetry_lon = 0;
    int16_t telemetry_alt = 0;
    int16_t telemetry_sats = 0;
    uint8_t telemetry_failed_cs = 0;
    uint8_t telemetry_provider = 0;
}

#define DATA_FRAME_ID   0x10
#define T2_GNSS_ID      0x0410  // legacy Tmp2 (iNav < 8, or flag ON)
#define NEW_GNSS_ID     0x0480  // FSSP_DATAID_GNSS (iNav 8+ defaults / 10+)
#define MODES_ID        0x0470  // FSSP_DATAID_MODES: must NOT decode as sats

static void resetParserState(void)
{
    sats = 0;
    gotFix = false;
    gotAlt = false;
    telemetry_lat = 0;
    telemetry_lon = 0;
    telemetry_alt = 0;
    telemetry_sats = 0;
    telemetry_failed_cs = 0;
    telemetry_provider = 0;
}

/* Builds a SmartPort V1 frame: 0x7E id appId(2 LE) value(4 LE) crc(1).
 * The firmware V1 CRC is the folded byte-sum over [1..8] ending at 0xFF. */
static void makeSportPacket(uint8_t *packet, uint8_t id, uint16_t appId, uint32_t value)
{
    packet[0] = 0x7E;
    packet[1] = id;
    packet[2] = (uint8_t)(appId & 0xFF);
    packet[3] = (uint8_t)(appId >> 8);
    packet[4] = (uint8_t)(value & 0xFF);
    packet[5] = (uint8_t)((value >> 8) & 0xFF);
    packet[6] = (uint8_t)((value >> 16) & 0xFF);
    packet[7] = (uint8_t)((value >> 24) & 0xFF);

    uint16_t crc = 0;
    for (int i = 1; i < 8; i++) {
        crc += packet[i];
        crc += crc >> 8;
        crc &= 0x00FF;
        crc += crc >> 8;
        crc &= 0x00FF;
    }
    for (int c = 0; c < 256; c++) {
        uint16_t t = (crc + c) & 0x00FF;
        t += t >> 8;
        t &= 0x00FF;
        t += t >> 8;
        t &= 0x00FF;
        if (t == 0x00FF) {
            packet[8] = (uint8_t)c;
            return;
        }
    }
    packet[8] = 0;  // unreachable for this accumulator
}

TEST(FrskyxGpsStateId, InavLegacyAndNewIdsDecodeTheSame)
{
    uint8_t packet[9];
    const uint32_t value = 3906;  // ABCD: B=3 (HDOP), CD=06 sats

    resetParserState();
    telemetry_provider = TELEMETRY_PROVIDER_INAV;
    makeSportPacket(packet, DATA_FRAME_ID, T2_GNSS_ID, value);
    processSportPacket(packet);
    EXPECT_EQ(6, sats);

    resetParserState();
    telemetry_provider = TELEMETRY_PROVIDER_INAV;
    makeSportPacket(packet, DATA_FRAME_ID, NEW_GNSS_ID, value);
    processSportPacket(packet);
    EXPECT_EQ(6, sats);
}

TEST(FrskyxGpsStateId, DiyGpsDecodesBothIdsTheSame)
{
    uint8_t packet[9];

    // value / 10 must fit in uint8_t sats (pre-existing firmware semantics)
    resetParserState();
    telemetry_provider = TELEMETRY_PROVIDER_DIY_GPS;
    makeSportPacket(packet, DATA_FRAME_ID, T2_GNSS_ID, 390);
    processSportPacket(packet);
    const uint8_t legacy = sats;
    EXPECT_EQ(39, legacy);  // value / 10

    resetParserState();
    telemetry_provider = TELEMETRY_PROVIDER_DIY_GPS;
    makeSportPacket(packet, DATA_FRAME_ID, NEW_GNSS_ID, 390);
    processSportPacket(packet);
    EXPECT_EQ(legacy, sats);
}

TEST(FrskyxGpsStateId, ModesIdIsNotDecodedAsSats)
{
    uint8_t packet[9];

    resetParserState();
    telemetry_provider = TELEMETRY_PROVIDER_INAV;
    sats = 77;  // sentinel: must survive an ignored frame
    makeSportPacket(packet, DATA_FRAME_ID, MODES_ID, 3906);
    processSportPacket(packet);
    EXPECT_EQ(77, sats);
}

TEST(FrskyxGpsStateId, CorruptedChecksumIsRejected)
{
    uint8_t packet[9];

    resetParserState();
    telemetry_provider = TELEMETRY_PROVIDER_INAV;
    makeSportPacket(packet, DATA_FRAME_ID, NEW_GNSS_ID, 3906);
    packet[8] ^= 0x55;  // break the CRC
    processSportPacket(packet);
    EXPECT_EQ(0, sats);
    EXPECT_EQ(1, telemetry_failed_cs);
}
