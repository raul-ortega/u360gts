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

#include <stdbool.h>
#include <stdint.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

#include "platform.h"
#include "version.h"

#include "build_config.h"

#include "drivers/serial.h"
#include "drivers/serial.h"
#include "drivers/system.h"
#include "drivers/display_ug2864hsweg01.h"
#include "drivers/sensor.h"
#include "drivers/accgyro.h"
#include "drivers/compass.h"
#include "drivers/gpio.h"
#include "drivers/timer.h"
#include "drivers/pwm_rx.h"

#include "common/printf.h"
#include "common/maths.h"
#include "common/axis.h"
#include "common/typeconversion.h"

#ifdef DISPLAY

#include "sensors/battery.h"
#include "sensors/sensors.h"
#include "sensors/compass.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/boardalignment.h"
#include "sensors/barometer.h"

#include "rx/rx.h"

#include "io/rc_controls.h"
#include "io/escservo.h"
#include "io/serial.h"
#include "io/gimbal.h"

#include "flight/pid.h"
#include "flight/imu.h"
#include "flight/failsafe.h"
#include "flight/mixer.h"
#include "flight/tilt_estimator.h"

#include "telemetry/telemetry.h"

#ifdef GPS
#include "io/gps.h"
#include "flight/navigation.h"
#endif

#include "config/runtime_config.h"

#include "config/config.h"
#include "config/config_profile.h"
#include "config/config_master.h"

#include "display.h"

#include "tracker/defines.h"
#include "tracker/protocol_detection.h"

extern int32_t telemetry_lat;
extern int32_t telemetry_lon;
extern int16_t telemetry_alt;
extern int16_t telemetry_sats;
extern uint8_t telemetry_failed_cs;
extern uint8_t telemetry_fixtype;
extern uint8_t telemetry_frequency;
extern int16_t telemetry_voltage;
extern positionVector_t targetPosition;
extern positionVector_t trackerPosition;
extern bool gotFix;
extern bool gotTelemetry;
extern bool lostTelemetry;
extern bool homeSet_BY_GPS;
extern bool homeSet_BY_LAST;
extern bool homeSet;
extern bool homeReset;
extern bool trackingStarted;   // tracker/main.c: tracking has started (issue #174)

extern uint16_t pwmPan;
extern uint16_t pwmTilt;
extern uint8_t SERVOTEST_TILT;

extern int8_t OFFSET_TRIM;

extern uint8_t OFFSET_TRIM_STATE;

extern uint8_t EPS_MODE;
extern uint16_t EPS_DISTANCE_GAIN;
extern uint16_t EPS_FREQUENCY;

extern uint16_t calib_rotation;
extern float radius;     // radius of circle
extern float phase;      // +- rotation 
extern float eValScale;  // aspect ratio
extern float sd1;
extern float sd2;
extern float softIron[2][2];
#define N_DECIMAL_POINTS_PRECISION (1000000)   // n = 3. Three decimal points.

int16_t master_telemetry_protocol;

controlRateConfig_t *getControlRateConfig(uint8_t profileIndex);

#define MICROSECONDS_IN_A_SECOND (1000 * 1000)

#define DISPLAY_UPDATE_FREQUENCY (MICROSECONDS_IN_A_SECOND / 5)   // 5Htz
#define PAGE_CYCLE_FREQUENCY (MICROSECONDS_IN_A_SECOND * 5)
#define PAGE_TOGGLE_FREQUENCY (MICROSECONDS_IN_A_SECOND / 2)
#define CALIBRATION_WARNING_DURATION (MICROSECONDS_IN_A_SECOND * 8)   // issue #174: 8 s warning screen

static uint32_t nextDisplayUpdateAt = 0;
static bool displayPresent = false;

static rxConfig_t *rxConfig;

#define PAGE_TITLE_LINE_COUNT 1

static char lineBuffer[SCREEN_CHARACTER_COLUMN_COUNT + 1];

#define HALF_SCREEN_CHARACTER_COLUMN_COUNT (SCREEN_CHARACTER_COLUMN_COUNT / 2)
#define IS_SCREEN_CHARACTER_COLUMN_COUNT_ODD (SCREEN_CHARACTER_COLUMN_COUNT & 1)

static uint8_t u360gts_logo[] = { 128, 32,
    '\x00','\x00','\x07','\x80','\xc0','\xe0','\xf0','\xf8', // 0x0008
    '\xf8','\x02','\xe0','\xe0','\x04','\xc0','\xc0','\x02', // 0x0010
    '\x80','\x80','\x02','\x00','\x00','\x6b','\xe0','\xe0', // 0x0018
    '\x03','\x02','\x07','\x07','\x02','\x1e','\x3c','\x38', // 0x0020
    '\xe1','\xe1','\x03','\xf1','\xf3','\xb8','\xb8','\x02', // 0x0028
    '\xf8','\xf0','\xe1','\x01','\x03','\x07','\x0f','\x3c', // 0x0030
    '\xf8','\xf0','\x80','\x00','\x00','\x04','\xf0','\xf0', // 0x0038
    '\x04','\x00','\x00','\x04','\xf0','\xf0','\x03','\x00', // 0x0040
    '\x1c','\x1e','\x1e','\x04','\x9e','\x9e','\x05','\xfe', // 0x0048
    '\xfe','\x04','\x00','\xfc','\xfe','\xfe','\x04','\x9e', // 0x0050
    '\x9e','\x08','\x1e','\x18','\xfe','\xfe','\x04','\x1e', // 0x0058
    '\x1e','\x06','\xfe','\xfe','\x04','\x00','\xf0','\xf0', // 0x0060
    '\x04','\x70','\x70','\x09','\x60','\x60','\x02','\x70', // 0x0068
    '\x70','\x04','\xf0','\xf0','\x04','\x70','\x70','\x05', // 0x0070
    '\x00','\xf0','\xf0','\x03','\x70','\x70','\x08','\xff', // 0x0078
    '\xff','\x02','\xe0','\x00','\x00','\x04','\x3e','\x7f', // 0x0080
    '\x77','\xf7','\xf7','\x02','\xf8','\xfd','\xfe','\xff', // 0x0088
    '\xbf','\x1f','\x0f','\x00','\x00','\x04','\x80','\xff', // 0x0090
    '\xff','\x02','\x3f','\x00','\x00','\x04','\xff','\xff', // 0x0098
    '\x04','\xc0','\xc0','\x04','\xff','\xff','\x03','\x00', // 0x00a0
    '\xc0','\xc0','\x05','\xcf','\xcf','\x05','\xff','\xff', // 0x00a8
    '\x04','\x00','\xff','\xff','\x05','\xc7','\xcf','\xcf', // 0x00b0
    '\x04','\xff','\xff','\x04','\xfe','\xff','\xff','\x04', // 0x00b8
    '\xc0','\xc0','\x06','\xff','\xff','\x04','\x00','\xff', // 0x00c0
    '\xff','\x04','\xc0','\xc2','\xc6','\xc6','\x02','\xce', // 0x00c8
    '\xce','\x03','\xfe','\xfe','\x03','\x00','\x00','\x05', // 0x00d0
    '\xff','\xff','\x04','\x00','\x00','\x06','\xcf','\xcf', // 0x00d8
    '\x03','\xce','\xce','\x04','\xfe','\xfe','\x04','\x00', // 0x00e0
    '\x01','\x07','\x0f','\x1e','\x3c','\x38','\x70','\x70', // 0x00e8
    '\x02','\xe7','\xe7','\x03','\xc7','\xc7','\x03','\xe7', // 0x00f0
    '\xe7','\x03','\x70','\x70','\x02','\x38','\x1c','\x1e', // 0x00f8
    '\x0f','\x07','\x01','\x00','\x00','\x05','\x01','\x01', // 0x0100
    '\x02','\x03','\x03','\x08','\x01','\x00','\x00','\x02', // 0x0108
    '\x01','\x03','\x03','\x0b','\x01','\x00','\x01','\x03', // 0x0110
    '\x03','\x0c','\x01','\x00','\x01','\x03','\x03','\x0c', // 0x0118
    '\x01','\x00','\x01','\x01','\x02','\x03','\x03','\x0a', // 0x0120
    '\x01','\x01','\x02','\x00','\x00','\x05','\x03','\x03', // 0x0128
    '\x04','\x00','\x00','\x06','\x01','\x03','\x03','\x09', // 0x0130
    '\x01',
};

static const char* const pageTitles[PAGE_COUNT] = {
    "U360GTS"
    ,"ARMED"
    ,"BATTERY"
    ,"TELEMETRY"
	,"PLEASE WAIT"
#ifdef GPS
    ,"GPS"
#endif
#ifdef ENABLE_DEBUG_OLED_PAGE
    ,"DEBUG"
#endif
	,"CLI MODE"
	,"MAIN MENU"
	,"BOOT MODE"
	,"CALIB ERROR"
	,"CALIB SUCCESS"
	,"CALIBRATION WARNING"
};

//#define PAGE_COUNT (PAGE_RX + 1)

const pageId_e cyclePageIds[] = {
    PAGE_TELEMETRY,
#ifdef GPS
    PAGE_GPS,
#endif
    PAGE_BATTERY
#ifdef ENABLE_DEBUG_OLED_PAGE
    ,PAGE_DEBUG
#endif
};

#define CYCLE_PAGE_ID_COUNT (sizeof(cyclePageIds) / sizeof(cyclePageIds[0]))

static const char* tickerCharacters = "|/-\\"; // use 2/4/8 characters so that the divide is optimal.
#define TICKER_CHARACTER_COUNT (sizeof(tickerCharacters) / sizeof(char))

typedef enum {
    PAGE_STATE_FLAG_NONE = 0,
    PAGE_STATE_FLAG_CYCLE_ENABLED = (1 << 0),
    PAGE_STATE_FLAG_FORCE_PAGE_CHANGE = (1 << 1)
} pageFlags_e;

typedef struct pageState_s {
    bool pageChanging;
    pageId_e pageId;
    pageId_e pageIdBeforeArming;
    uint8_t pageFlags;
    uint8_t cycleIndex;
    uint32_t nextPageAt;
    uint32_t nextToggleAt;
    uint8_t toggleCounter;
} pageState_t;

static pageState_t pageState;

// Issue #174: dedicated boot-time calibration warning screen. Shown once per
// power-on for a fixed duration right after the welcome logo; the static flag
// is never cleared until reboot, so the screen does not come back.
static bool calibrationWarningShown = false;
static uint32_t calibrationWarningEndsAt = 0;

static bool calibrationWarningsRequired(void)
{
    return !masterConfig.pan0_calibrated ||
           (sensors(SENSOR_MAG) && !masterConfig.mag_calibrated);
}

static bool homeSourceWarningRequired(void)
{
    // Issue #173 (AlexC176): telemetry_home=AUTO with the GPS feature
    // enabled is a dead configuration - couldTelemetrySetHome() requires
    // !feature(FEATURE_GPS), so home will always come from the local GPS.
    return masterConfig.telemetry_home == 1 && feature(FEATURE_GPS);
}

static const char* const telemetry_protocols_Titles[]={
	"SERVOTEST     ",
	"CALIBRATING_MAG",
	"MFD           ",
	"GPS_TELEMETRY ",
	"MAVLINK       ",
	"RVOSD         ",
	"FRSKY_D       ",
	"FRSKY_X       ",
	"LTM           ",
	"PITLAB        ",
	"CROSSFIRE     "
};

// Menu


const char* const rootMenu[] = {
	"CALIBRATE    ",
  	"BATTERY      ",
	"GPS          ",
    "TELEMETRY    ",
	"EPS          ",
	"EASING       ",
	/*"SERVOS       ",
	"SET PARAMS   ",
	"SOFTSERIAL   ",*/
	"PAN          ",	// testing
    "SAVE         "
};

static const char * const telemetryMenu[] = {
	"PROTOCOL     ",
    "BAUDRATE     ",
	"SAVE         ",
	"EXIT         "
};

static const char * const enableDisableMenu[] = {
	"ENABLE       ",
    "DISABLE      ",
	"EXIT         "
};

static const char* const telemetryProtocolMenu[] = {
	"MFD          ",
	"GPS TELEMETRY",
	"MAVLINK      ",
	"RVOSD        ",
	"FRSKY D      ",
	"FRSKY X      ",
	"LTM          ",
	"PITLAB       ",
	"CROSSFIRE    ",
	"AUTODETECT   ",
	"EXIT         "
};

static const char* const telemetryBaudrateMenu[] = {
	"AUTO         ",
	"1200         ",
	"2400         ",
	"4800         ",
	"9600         ",
	"19200        ",
	"38400        ",
	"57600        ",
	"115200       ",
	"230400       ",
	"250000       ",
	"EXIT         "
};

static const char* const epsModeMenu[]={
	"DISABLED     ",
	"MODE 1       ",
	"MODE 2       ",
	"MODE 1+2     ",
	"SAVE         ",
	"EXIT         "
};

static const char* const epsMenu[]={
	"MODE         ",
	"DISTANCE GAIN",
	"FREQUENCY    ",
	"SAVE         ",
	"EXIT         "
};

static const char* const epsParamIncreaseDecrease[] = {
	"+10          ",
	"-10          ",
	"EXIT         "
};

static const char* const telemetryFixType[] = {
	"none ",
	"nofix",
	"2d   ",
	"3d   ",
	"dgps ",
	"float",
	"fixed",
	"stati",
	"ppp  "
};

// pan testing menu
static const char* const panDegreeMenu[] = {
	"0 DEG        ",
	"90 DEG       ",
	"180 DEG      ",
	"270 DEG      ",
	"EXIT         "
};


uint8_t indexMenuOption = 0;
uint8_t maxMenuOptions = 5;
uint8_t menuState = 0;

extern uint16_t rssi;

void resetDisplay(void) {
    displayPresent = ug2864hsweg01InitI2C();
}

void LCDprint(uint8_t i) {
   i2c_OLED_send_char(i);
}

void padLineBuffer(void)
{
    uint8_t length = strlen(lineBuffer);
    while (length < sizeof(lineBuffer) - 1) {
        lineBuffer[length++] = ' ';
    }
    lineBuffer[length] = 0;
}

void padHalfLineBuffer(void)
{
    uint8_t halfLineIndex = sizeof(lineBuffer) / 2;
    uint8_t length = strlen(lineBuffer);
    while (length < halfLineIndex - 1) {
        lineBuffer[length++] = ' ';
    }
    lineBuffer[length] = 0;
}

// LCDbar(n,v) : draw a bar graph - n number of chars for width, v value in % to display
void drawHorizonalPercentageBar(uint8_t width,uint8_t percent) {
    uint8_t i, j;

    if (percent > 100)
        percent = 100;

    j = (width * percent) / 100;

    for (i = 0; i < j; i++)
        LCDprint(159); // full

    if (j < width)
        LCDprint(154 + (percent * width * 5 / 100 - 5 * j)); // partial fill

    for (i = j + 1; i < width; i++)
        LCDprint(154); // empty
}

#if 0
void fillScreenWithCharacters()
{
    for (uint8_t row = 0; row < SCREEN_CHARACTER_ROW_COUNT; row++) {
        for (uint8_t column = 0; column < SCREEN_CHARACTER_COLUMN_COUNT; column++) {
            i2c_OLED_set_xy(column, row);
            i2c_OLED_send_char('A' + column);
        }
    }
}
#endif


void updateTicker(void)
{
    static uint8_t tickerIndex = 0;
    i2c_OLED_set_xy(SCREEN_CHARACTER_COLUMN_COUNT - 1, 0);
    i2c_OLED_send_char(tickerCharacters[tickerIndex]);
    if(!lostTelemetry || PROTOCOL(TP_CALIBRATING_MAG)){
		tickerIndex++;
		tickerIndex = tickerIndex % TICKER_CHARACTER_COUNT;
    }
}

void updateRxStatus(void)
{
    i2c_OLED_set_xy(SCREEN_CHARACTER_COLUMN_COUNT - 2, 0);
    char rxStatus = '!';
    if (rxIsReceivingSignal()) {
        rxStatus = 'r';
    } if (rxAreFlightChannelsValid()) {
        rxStatus = 'R';
    }
    i2c_OLED_send_char(rxStatus);
}

/*void updateFailsafeStatus(void)
{
    char failsafeIndicator = '?';
    switch (failsafePhase()) {
        case FAILSAFE_IDLE:
            failsafeIndicator = '-';
            break;
        case FAILSAFE_RX_LOSS_DETECTED:
            failsafeIndicator = 'R';
            break;
        case FAILSAFE_LANDING:
            failsafeIndicator = 'l';
            break;
        case FAILSAFE_LANDED:
            failsafeIndicator = 'L';
            break;
        case FAILSAFE_RX_LOSS_MONITORING:
            failsafeIndicator = 'M';
            break;
        case FAILSAFE_RX_LOSS_RECOVERED:
            failsafeIndicator = 'r';
            break;
    }
    i2c_OLED_set_xy(SCREEN_CHARACTER_COLUMN_COUNT - 3, 0);
    i2c_OLED_send_char(failsafeIndicator);
}*/

void showTitle()
{
	if ( !(pageState.pageId < PAGE_COUNT) )
	{
		printf("invalid pageState.pageId:%i\n",pageState.pageId );
		return;
	}
    i2c_OLED_set_line(0);
    //i2c_OLED_send_string(pageTitles[pageState.pageId]);
	if(pageState.pageId==PAGE_TELEMETRY) {
		if(!PROTOCOL(TP_SERVOTEST))
		{
        int16_t i;
    	for(i=0;i < OP_CROSSFIRE + 3;i++) {
    		if(master_telemetry_protocol & (1<<i)) {
    			i2c_OLED_send_string(telemetry_protocols_Titles[i]);
    			if(feature(FEATURE_EPS) && !PROTOCOL(TP_MFD)){
    				tfp_sprintf(lineBuffer, " EPS%d",EPS_MODE);
    				i2c_OLED_send_string(lineBuffer);
    			}
    			else
    				i2c_OLED_send_string("      ");
    			break;
    		}
    	}
    	if(master_telemetry_protocol == 0 && feature(FEATURE_AUTODETECT)){
    		// issue #175: if the autodetector already decoded valid frames from a
    		// protocol, show its name instead of the generic title. Latching still
    		// requires two fixes, so this is only a preview.
    		uint16_t tentative = getTentativeProtocol();
    		bool tentativeShown = false;
    		for(i=0;i < OP_CROSSFIRE + 3;i++) {
    			if(tentative & (1<<i)) {
    				i2c_OLED_send_string(telemetry_protocols_Titles[i]);
    				tentativeShown = true;
    				break;
    			}
    		}
    		if(!tentativeShown) {
    			tfp_sprintf(lineBuffer, "Auto detecting");
    			i2c_OLED_send_string(lineBuffer);
    		}
    	}
		}
		else {
			tfp_sprintf(lineBuffer, "Pan Servo Test");
			i2c_OLED_send_string(lineBuffer);
		}
    } else if(pageState.pageId==PAGE_MENU){
    	return;
    } else if(pageState.pageId==PAGE_BATTERY) {
    	if(feature(FEATURE_VBAT))
    		i2c_OLED_send_string(pageTitles[pageState.pageId]);
    } else {
    	i2c_OLED_send_string(pageTitles[pageState.pageId]);
    }
}

void handlePageChange(void)
{
    i2c_OLED_clear_display_quick();
    if (pageState.pageId != PAGE_WELCOME) {
        showTitle();
    }
}

void drawRxChannel(uint8_t channelIndex, uint8_t width)
{
    uint32_t percentage;

    LCDprint(rcChannelLetters[channelIndex]);

    percentage = (constrain(rcData[channelIndex], PWM_RANGE_MIN, PWM_RANGE_MAX) - PWM_RANGE_MIN) * 100 / (PWM_RANGE_MAX - PWM_RANGE_MIN);
    drawHorizonalPercentageBar(width - 1, percentage);
}

#define RX_CHANNELS_PER_PAGE_COUNT 14
void showRxPage(void)
{

    for (uint8_t channelIndex = 0; channelIndex < rxRuntimeConfig.channelCount && channelIndex < RX_CHANNELS_PER_PAGE_COUNT; channelIndex += 2) {
        i2c_OLED_set_line((channelIndex / 2) + PAGE_TITLE_LINE_COUNT);

        drawRxChannel(channelIndex, HALF_SCREEN_CHARACTER_COLUMN_COUNT);

        if (channelIndex >= rxRuntimeConfig.channelCount) {
            continue;
        }

        if (IS_SCREEN_CHARACTER_COLUMN_COUNT_ODD) {
            LCDprint(' ');
        }

        drawRxChannel(channelIndex + PAGE_TITLE_LINE_COUNT, HALF_SCREEN_CHARACTER_COLUMN_COUNT);
    }
}

// Bitmap format: RLE, 128 width, vertical orientation, MSB first, 8 pixel/byte, size included, compressed.
static void renderRLEBitmap(uint8_t *bitmap, uint8_t startLine)
{
    uint8_t data = 0, count = 0;
    uint16_t i;
    uint8_t width = *bitmap;
    bitmap++;
    uint8_t height = *bitmap;
    bitmap++;
    uint16_t bitmapSize = (width * height) / 8;
    uint8_t currentLine = 0;
    uint8_t currentColumn = 0;

    i2c_OLED_set_line(startLine);

    for (i = 0; i < bitmapSize; i++) {
        if (count == 0) {
            data = *bitmap;
            bitmap++;
            if (data == *bitmap) {
                bitmap++;
                count = *bitmap;
                bitmap++;
            }
            else {
                count = 1;
            }
        }
        count--;

        // Move to the next display line explicitly instead of relying on the
        // controller's horizontal auto-increment wrapping, which is not
        // reliable across SSD1306/SH-1106 modules.
        if (currentColumn >= width) {
            currentColumn = 0;
            currentLine++;
            i2c_OLED_set_line(startLine + currentLine);
        }

        i2c_OLED_send_byte(data);
        currentColumn++;
    }
}

void showWelcomePage(void)
{
    // Draw the logo
    renderRLEBitmap(u360gts_logo, 2);

    // Draw the rest of the text around it
    uint8_t rowIndex = 0;

    tfp_sprintf(lineBuffer, "v%s (%s)", FC_VERSION_STRING, shortGitRevision);
    i2c_OLED_set_line(rowIndex);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "TARGET: %s", targetName);
    i2c_OLED_set_line(++rowIndex);
    i2c_OLED_send_string(lineBuffer);

    rowIndex += 6;
    i2c_OLED_set_line(rowIndex);
    tfp_sprintf(lineBuffer, "   WWW.U360GTS.COM");
    i2c_OLED_send_string(lineBuffer);
}

// Issue #174 (AlexC176): dedicated warning screen shown for 8 s right after
// the welcome logo when a persistent calibration flag is missing (set once at
// calibration, rarely cleared). The title is drawn by showTitle() on page
// change; only the warning lines are drawn here. Tilt is transient (the
// gravity reference is captured seconds after boot) and stays on the status
// glyph only.
static void showCalibrationWarningPage(void)
{
    uint8_t rowIndex = 2;
    if (!masterConfig.pan0_calibrated) {
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string("PAN NOT CALIBRATED");
    }
    if (sensors(SENSOR_MAG) && !masterConfig.mag_calibrated) {
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string("MAG NOT CALIBRATED");
    }
    if (homeSourceWarningRequired()) {
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string("HOME FROM LOCAL GPS");
    }
}

void showCalibratingMagPage(void)
{
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;
    i2c_OLED_set_line(rowIndex++);
    tfp_sprintf(lineBuffer, "Calibrating mag ...");
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

}

void showCalibratingMagFailedPage(void)
{
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;
    tfp_sprintf(lineBuffer, "Mag Calib Failed");
    i2c_OLED_set_line(rowIndex++);	
    i2c_OLED_send_string(lineBuffer);
	// print how far the tracker rotated
    tfp_sprintf(lineBuffer, "Rotated: %03d", calib_rotation);
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
	tfp_sprintf(lineBuffer, "Expected: 360-400");
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
}

void showCalibratingMagSuccessPage(void)
{
	// requires radius,sd1,sd2,softIron[][]
	int integerPart; 
    int decimalPart;
	
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;
    tfp_sprintf(lineBuffer, "Mag Calibration Success");
    i2c_OLED_set_line(rowIndex++);	
    i2c_OLED_send_string(lineBuffer);
	i2c_OLED_set_line(rowIndex++);
	
	if ( signbit(phase) )
	{		
        // radius (integer), aspect ratio (2 decimal places), rotation degrees (2 decimal places) 
		tfp_sprintf(lineBuffer, "R=%d,A=%d.%d,R=-%d",(int)roundf(radius*1000),
										  (int)fabsf(eValScale),(int)fabsf(eValScale*1000)%1000,
										  (int)fabsf(phase)
										  );
	}
	else
	{
		tfp_sprintf(lineBuffer, "R=%d,A=%d.%d,R=%d",(int)roundf(radius*1000),
										  (int)fabsf(eValScale),(int)fabsf(eValScale*1000)%1000,
										  (int)fabsf(phase)
										  );
	}
	i2c_OLED_send_string(lineBuffer);
	i2c_OLED_set_line(rowIndex++);
	// standard deviation, raw data, after correction
	tfp_sprintf(lineBuffer, "SD=%d,%d",(int)roundf(sd1*1000),(int)roundf(sd2*1000));
	i2c_OLED_send_string(lineBuffer);
	// 2x2 transformation matrix elements
    integerPart = (int)fabsf(softIron[0][0]);
    decimalPart = ((int)fabsf(softIron[0][0]*N_DECIMAL_POINTS_PRECISION)%N_DECIMAL_POINTS_PRECISION);
    i2c_OLED_set_line(rowIndex++);	
	signbit(softIron[0][0]) ? tfp_sprintf(lineBuffer, "-%d.%d",integerPart,decimalPart) : tfp_sprintf(lineBuffer,"%d.%d",integerPart,decimalPart); 
    i2c_OLED_send_string(lineBuffer);
	
	integerPart = (int)fabsf(softIron[0][1]);
    decimalPart = ((int)fabsf(softIron[0][1]*N_DECIMAL_POINTS_PRECISION)%N_DECIMAL_POINTS_PRECISION);
    i2c_OLED_set_line(rowIndex++);	
	signbit(softIron[0][1]) ? tfp_sprintf(lineBuffer, "-%d.%d",integerPart,decimalPart) : tfp_sprintf(lineBuffer,"%d.%d",integerPart,decimalPart); 
    i2c_OLED_send_string(lineBuffer);

	integerPart = (int)fabsf(softIron[1][0]);
    decimalPart = ((int)fabsf(softIron[1][0]*N_DECIMAL_POINTS_PRECISION)%N_DECIMAL_POINTS_PRECISION);
    i2c_OLED_set_line(rowIndex++);	
	signbit(softIron[1][0]) ? tfp_sprintf(lineBuffer, "-%d.%d",integerPart,decimalPart) : tfp_sprintf(lineBuffer,"%d.%d",integerPart,decimalPart); 
    i2c_OLED_send_string(lineBuffer);
	
	integerPart = (int)fabsf(softIron[1][1]);
    decimalPart = ((int)fabsf(softIron[1][1]*N_DECIMAL_POINTS_PRECISION)%N_DECIMAL_POINTS_PRECISION);
    i2c_OLED_set_line(rowIndex++);	
	signbit(softIron[1][1]) ? tfp_sprintf(lineBuffer, "-%d.%d",integerPart,decimalPart) : tfp_sprintf(lineBuffer,"%d.%d",integerPart,decimalPart); 
    i2c_OLED_send_string(lineBuffer);
}

void showBootModePage(void)
{
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;
    i2c_OLED_set_line(rowIndex++);
    tfp_sprintf(lineBuffer, "Boot mode ...");
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
}

void showArmedPage(void)
{
}

void showMainMenuPage(){

	const char* const (*currentMenu);
	uint8_t menuItems;
	uint8_t maxItems = maxMenuOptions;
	uint8_t menuTitleIndex;

	switch(menuState) {
		case MENU_ROOT:
			currentMenu = rootMenu;
			menuItems = OP_EXIT+1;
			break;
		case MENU_TELEMETRY:
			currentMenu = telemetryMenu;
			menuItems = OP_TELMETRY_EXIT+1;
			menuTitleIndex = MENU_TELEMETRY-1;
			break;
		case MENU_TELEMETRY_PROTOCOL:
			currentMenu = telemetryProtocolMenu;
			menuItems = OP_TELEMETRY_PROTOCOL_EXIT+1;
			menuTitleIndex = MENU_TELEMETRY-1;
			break;
		case MENU_TELEMETRY_BAUDRATE:
			currentMenu = telemetryBaudrateMenu;
			menuItems = OP_TELEMETRY_BAUDRATE_EXIT+1;
			menuTitleIndex = MENU_TELEMETRY-1;
			break;
		case MENU_BATTERY:
			currentMenu = enableDisableMenu;
			menuItems = OP_ENABLEDISABLE_EXIT+1;
			menuTitleIndex = MENU_BATTERY-1;
			break;
		case MENU_GPS:
			currentMenu = enableDisableMenu;
			menuItems = OP_ENABLEDISABLE_EXIT+1;
			menuTitleIndex = MENU_GPS-1;
			break;
		case MENU_EPS:
			currentMenu = epsMenu;
			menuItems = OP_EPS_EXIT+1;
			menuTitleIndex = MENU_EPS-1;
			break;
		case MENU_EPS_MODE:
			currentMenu = epsModeMenu;
			menuItems = OP_EPS_MODE_EXIT+1;
			menuTitleIndex = MENU_EPS-1;
			break;
		case MENU_EPS_DISTANCEGAIN:
			currentMenu = epsParamIncreaseDecrease;
			menuItems = OP_INCREASEDECREASE_EXIT+1;
			menuTitleIndex = MENU_EPS-1;
			break;
		case MENU_EPS_FREQUENCY:
			currentMenu = epsParamIncreaseDecrease;
			menuItems = OP_INCREASEDECREASE_EXIT+1;
			menuTitleIndex = MENU_EPS-1;
			break;
		case MENU_EASING:
			currentMenu = enableDisableMenu;
			menuItems = OP_ENABLEDISABLE_EXIT+1;
			menuTitleIndex = MENU_EASING-1;
			break;
		// pan testing menu
		case MENU_PAN:
			currentMenu = panDegreeMenu;
			menuItems = OP_PAN_EXIT+1;
			menuTitleIndex = MENU_PAN-1;
			break;
		default:
			return;
	}

	//Show Title
	i2c_OLED_set_line(0);
	if(menuState > 1)
		tfp_sprintf(lineBuffer, "SETUP > %s",rootMenu[menuTitleIndex-1]);
	else
		tfp_sprintf(lineBuffer, "SETUP MAIN      ");
	i2c_OLED_send_string(lineBuffer);

	uint8_t rowIndex =PAGE_TITLE_LINE_COUNT;

	i2c_OLED_set_line(rowIndex++);
    tfp_sprintf(lineBuffer, "-------------------");
    i2c_OLED_send_string(lineBuffer);

    i2c_OLED_set_line(rowIndex++);

    if(menuItems < maxMenuOptions) maxItems = menuItems;

	for(uint8_t i=0;i<maxItems;i++){
		i2c_OLED_set_line(rowIndex++);
		if(i==0) {
			tfp_sprintf(lineBuffer, "> %s <",currentMenu[(i+indexMenuOption)%(menuItems)]);
			//i2c_OLED_send_stringH(lineBuffer,true);
		} else {
			tfp_sprintf(lineBuffer, "  %s  ",currentMenu[(i+indexMenuOption)%(menuItems)]);
			//i2c_OLED_send_string(lineBuffer);
		}
		i2c_OLED_send_string(lineBuffer);
	}

	if(currentMenu == epsParamIncreaseDecrease){
		i2c_OLED_set_line(rowIndex++);
		if(menuState == MENU_EPS_DISTANCEGAIN)
			tfp_sprintf(lineBuffer, "Dist. gain: %d", EPS_DISTANCE_GAIN);
		else
			tfp_sprintf(lineBuffer, "Frequency: %d", EPS_FREQUENCY);
		i2c_OLED_send_string(lineBuffer);

	}
}

void showCliModePage(void)
{
	//static const char *format = "%s %03d %03d %03d";
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;

    i2c_OLED_set_line(rowIndex++);
    tfp_sprintf(lineBuffer, "H: %03d A:%03d  ", trackerPosition.heading/10,targetPosition.heading/10);
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "T: %03d  ", SERVOTEST_TILT);
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    i2c_OLED_set_line(rowIndex++);

    tfp_sprintf(lineBuffer, "PWM PAN:  %04d uS", pwmPan);
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "PWM TILT: %04d uS", pwmTilt);
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
	
	// added roll-pitch
	//tfp_sprintf(lineBuffer, format, "I&H: ", inclination.values.rollDeciDegrees, inclination.values.pitchDeciDegrees, heading);
    //padLineBuffer();
    //i2c_OLED_set_line(rowIndex++);
    //i2c_OLED_send_string(lineBuffer);
}

// Issue #174: status glyph pinned to the right end of the HOME SET line on
// the telemetry page. Priority: missing calibration first (M mag, P pan,
// T tilt), then tracking (A), then ready (R). Boards without the sensor
// never show its glyph; targets whose tilt estimator is a no-op stub
// (TILT_ESTIMATOR_STUB, see Makefile/CC3D) compile the T branch out.
static char statusIndicatorGlyph(void)
{
    if (sensors(SENSOR_MAG) && !masterConfig.mag_calibrated)
        return 'M';
    if (!masterConfig.pan0_calibrated)
        return 'P';
#ifndef TILT_ESTIMATOR_STUB
    if (feature(FEATURE_TILT_COMPENSATION) && sensors(SENSOR_ACC) && tiltReferencePending())
        return 'T';
#endif
    if (trackingStarted)
        return 'A';
    return 'R';
}

void showTelemetryPage(void){
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;
	//i2c_OLED_set_line(rowIndex++);
    if(!PROTOCOL(TP_MFD)) {
    	if(telemetry_sats>99)
    		telemetry_sats = 99;

    	tfp_sprintf(lineBuffer, "Hz : %d  V:%d.%d",telemetry_frequency, telemetry_voltage/100, telemetry_voltage%100);
		// tfp_sprintf(lineBuffer, "Hz : %d",telemetry_frequency);
    	padLineBuffer();
    	i2c_OLED_set_line(rowIndex++);
    	i2c_OLED_send_string(lineBuffer);

    	tfp_sprintf(lineBuffer, "Sat: %02d %s FCS:%d", telemetry_sats, telemetryFixType[telemetry_fixtype], telemetry_failed_cs);
		padLineBuffer();
		i2c_OLED_set_line(rowIndex++);
		i2c_OLED_send_string(lineBuffer);

		uint16_t lat_a = abs(targetPosition.lat / 1000000);
		uint32_t lat_b = abs(targetPosition.lat % 1000000);

		tfp_sprintf(lineBuffer, "Lat: ");
		if (targetPosition.lat < 0)
			tfp_sprintf(lineBuffer, "Lat: -%d.%06d  ",lat_a,lat_b);
		else
			tfp_sprintf(lineBuffer, "Lat: %d.%06d  ",lat_a,lat_b);
		padLineBuffer();
		i2c_OLED_set_line(rowIndex++);
		i2c_OLED_send_string(lineBuffer);

		uint16_t lon_a = abs(targetPosition.lon / 1000000);
		uint32_t lon_b = abs(targetPosition.lon % 1000000);

		tfp_sprintf(lineBuffer, "Lon: ");
		if(targetPosition.lon < 0)
			tfp_sprintf(lineBuffer, "Lon: -%d.%06d  ",lon_a,lon_b);
		else
			tfp_sprintf(lineBuffer, "Lon: %d.%06d  ",lon_a,lon_b);
		padLineBuffer();
		i2c_OLED_set_line(rowIndex++);
		i2c_OLED_send_string(lineBuffer);
    } else {
    	//
    }
	// Correctly render targetPosition.alt
	// note in main.c void calcTilt(void) we constrain targetPosition.alt >= trackerPosition.alt
    if (targetPosition.alt < 0)
	{
		tfp_sprintf(lineBuffer, "Alt:-%d Dis: %d  ",-1 * targetPosition.alt,targetPosition.distance);
	}
	else
	{
		tfp_sprintf(lineBuffer, "Alt:%d Dis: %d  ",targetPosition.alt,targetPosition.distance);
	}
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
    if(OFFSET_TRIM_STATE)
    	tfp_sprintf(lineBuffer, "H: %03d A:%03d Of: %d  ", trackerPosition.heading/10,targetPosition.heading/10,OFFSET_TRIM);
    else
    	tfp_sprintf(lineBuffer, "H: %03d A:%03d Of:<%d> ", trackerPosition.heading/10,targetPosition.heading/10,OFFSET_TRIM);

    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    if(!PROTOCOL(TP_MFD)) {
    	if(homeSet_BY_GPS && homeSet)
    		tfp_sprintf(lineBuffer, "HOME SET <GPS>");
    	else if(homeSet_BY_LAST && homeSet)
    	            tfp_sprintf(lineBuffer, "HOME SET <LAST>");
    	else if(homeSet)
    		// issue #174: shortened from <AIRCRAFT> so the status glyph
    		// fits in every variant (13 of 21 columns)
    		tfp_sprintf(lineBuffer, "HOME SET <AC>");
    	else if(!homeSet || homeReset)
    		tfp_sprintf(lineBuffer, "HOME NOT SET");
		padLineBuffer();
		// issue #174: status glyph in the last column (padLineBuffer()
		// guarantees the line is SCREEN_CHARACTER_COLUMN_COUNT wide)
		lineBuffer[SCREEN_CHARACTER_COLUMN_COUNT - 1] = statusIndicatorGlyph();
		i2c_OLED_set_line(rowIndex++);
		i2c_OLED_send_string(lineBuffer);
    }

    if(!feature(FEATURE_GPS) && !feature(FEATURE_VBAT) && !feature(FEATURE_RSSI_ADC) && !(rxConfig->rssi_channel > 0))
    	displayDisablePageCycling();
}

void showProfilePage(void)
{
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;

    tfp_sprintf(lineBuffer, "Profile: %d", getCurrentProfile());
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    uint8_t currentRateProfileIndex = getCurrentControlRateProfile();
    tfp_sprintf(lineBuffer, "Rate profile: %d", currentRateProfileIndex);
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    controlRateConfig_t *controlRateConfig = getControlRateConfig(currentRateProfileIndex);

    tfp_sprintf(lineBuffer, "RCE: %d, RCR: %d",
        controlRateConfig->rcExpo8,
        controlRateConfig->rcRate8
    );
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "RR:%d PR:%d YR:%d",
        controlRateConfig->rates[FD_ROLL],
        controlRateConfig->rates[FD_PITCH],
        controlRateConfig->rates[FD_YAW]
    );
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
}
#define SATELLITE_COUNT (sizeof(GPS_svinfo_cno) / sizeof(GPS_svinfo_cno[0]))
#define SATELLITE_GRAPH_LEFT_OFFSET ((SCREEN_CHARACTER_COLUMN_COUNT - SATELLITE_COUNT) / 2)

#ifdef GPS
void showGpsPage() {
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;

    static uint8_t gpsTicker = 0;
    static uint32_t lastGPSSvInfoReceivedCount = 0;
    if (GPS_svInfoReceivedCount != lastGPSSvInfoReceivedCount) {
        lastGPSSvInfoReceivedCount = GPS_svInfoReceivedCount;
        gpsTicker++;
        gpsTicker = gpsTicker % TICKER_CHARACTER_COUNT;
    }

    i2c_OLED_set_xy(0, rowIndex);
    i2c_OLED_send_char(tickerCharacters[gpsTicker]);

    i2c_OLED_set_xy(MAX(0, SATELLITE_GRAPH_LEFT_OFFSET), rowIndex++);

    uint32_t index;
    for (index = 0; index < SATELLITE_COUNT && index < SCREEN_CHARACTER_COLUMN_COUNT; index++) {
        uint8_t bargraphOffset = ((uint16_t) GPS_svinfo_cno[index] * VERTICAL_BARGRAPH_CHARACTER_COUNT) / (GPS_DBHZ_MAX - 1);
        bargraphOffset = MIN(bargraphOffset, VERTICAL_BARGRAPH_CHARACTER_COUNT - 1);
        i2c_OLED_send_char(VERTICAL_BARGRAPH_ZERO_CHARACTER + bargraphOffset);
    }


    char fixChar = STATE(GPS_FIX) ? 'Y' : 'N';
    tfp_sprintf(lineBuffer, "Sat: %d Fix: %c", GPS_numSat, fixChar);
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "Pos: %d/%d Hdop:%d", GPS_coord[LAT] / GPS_DEGREES_DIVIDER, GPS_coord[LON] / GPS_DEGREES_DIVIDER, GPS_hdop);
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "Spd: %d", GPS_speed);
    padHalfLineBuffer();
    i2c_OLED_set_line(rowIndex);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "GC: %d", GPS_ground_course);
    padHalfLineBuffer();
    i2c_OLED_set_xy(HALF_SCREEN_CHARACTER_COLUMN_COUNT, rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "RX: %d", GPS_packetCount);
    padHalfLineBuffer();
    i2c_OLED_set_line(rowIndex);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "ERRs: %d", gpsData.errors, gpsData.timeouts);
    padHalfLineBuffer();
    i2c_OLED_set_xy(HALF_SCREEN_CHARACTER_COLUMN_COUNT, rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "Dt: %d", gpsData.lastMessage - gpsData.lastLastMessage);
    padHalfLineBuffer();
    i2c_OLED_set_line(rowIndex);
    i2c_OLED_send_string(lineBuffer);

    tfp_sprintf(lineBuffer, "TOs: %d", gpsData.timeouts);
    padHalfLineBuffer();
    i2c_OLED_set_xy(HALF_SCREEN_CHARACTER_COLUMN_COUNT, rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    strncpy(lineBuffer, gpsPacketLog, GPS_PACKET_LOG_ENTRY_COUNT);
    padHalfLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

#ifdef GPS_PH_DEBUG
    tfp_sprintf(lineBuffer, "Angles: P:%d R:%d", GPS_angle[PITCH], GPS_angle[ROLL]);
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
#endif

#if 0
    tfp_sprintf(lineBuffer, "%d %d %d %d", debug[0], debug[1], debug[2], debug[3]);
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);
#endif
}
#endif

void showBatteryPage(void)
{
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;

    if (feature(FEATURE_VBAT)) {
        tfp_sprintf(lineBuffer, "Volts: %d.%1d Cells: %d", vbat / 10, vbat % 10, batteryCellCount);
        padLineBuffer();
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string(lineBuffer);

        uint8_t batteryPercentage = calculateBatteryPercentage();
        i2c_OLED_set_line(rowIndex++);
        drawHorizonalPercentageBar(SCREEN_CHARACTER_COLUMN_COUNT, batteryPercentage);
    }

    if (feature(FEATURE_CURRENT_METER)) {
        tfp_sprintf(lineBuffer, "Amps: %d.%2d mAh: %d", amperage / 100, amperage % 100, mAhDrawn);
        padLineBuffer();
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string(lineBuffer);

        uint8_t capacityPercentage = calculateBatteryCapacityRemainingPercentage();
        i2c_OLED_set_line(rowIndex++);
        drawHorizonalPercentageBar(SCREEN_CHARACTER_COLUMN_COUNT, capacityPercentage);
    }

    if ( (feature(FEATURE_RSSI_ADC) || (rxConfig->rssi_channel > 0)) && !feature(FEATURE_CURRENT_METER) ) {
    	/*  extra lines caused screen wrap around with VBAT
		    if(feature(FEATURE_VBAT))
    		i2c_OLED_set_line(rowIndex++);  */

		tfp_sprintf(lineBuffer, "RSSI");
		i2c_OLED_set_line(rowIndex++);
		i2c_OLED_send_string(lineBuffer);

		uint8_t rssiPercentage1 = calculateRssiPercentage();
		uint8_t rssiPercentage2 = ((uint32_t)rssiPercentage1 * 100) / rxConfig->rssi_zoom;
		/*uint8_t rssiA = calculateRssiVoltage() / 10;
		uint8_t rssiB = calculateRssiVoltage() % 10;

        tfp_sprintf(lineBuffer, "Value: %drssi_zoom.%d v %d %%", rssiA, rssiB, rssiPercentage1);*/
        tfp_sprintf(lineBuffer, "Value: %d %%", rssiPercentage1);

        padLineBuffer();
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string(lineBuffer);

        i2c_OLED_set_line(rowIndex++);
        drawHorizonalPercentageBar(SCREEN_CHARACTER_COLUMN_COUNT, rssiPercentage1);

        if(rssiPercentage1 > rxConfig->rssi_zoom)
        	rssiPercentage2 = 100;

		i2c_OLED_set_line(rowIndex++);
		drawHorizonalPercentageBar(SCREEN_CHARACTER_COLUMN_COUNT, rssiPercentage2);
    }
}

void showSensorsPage(void)
{
    uint8_t rowIndex = PAGE_TITLE_LINE_COUNT;
    static const char *format = "%s %5d %5d %5d";

    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string("        X     Y     Z");

    if (sensors(SENSOR_ACC)) {
        tfp_sprintf(lineBuffer, format, "ACC", accSmooth[X], accSmooth[Y], accSmooth[Z]);
        padLineBuffer();
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string(lineBuffer);
    }

    if (sensors(SENSOR_GYRO)) {
        tfp_sprintf(lineBuffer, format, "GYR", gyroADC[X], gyroADC[Y], gyroADC[Z]);
        padLineBuffer();
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string(lineBuffer);
    }

#ifdef MAG
    if (sensors(SENSOR_MAG)) {
        tfp_sprintf(lineBuffer, format, "MAG", magADC[X], magADC[Y], magADC[Z]);
        padLineBuffer();
        i2c_OLED_set_line(rowIndex++);
        i2c_OLED_send_string(lineBuffer);
    }
#endif

    tfp_sprintf(lineBuffer, format, "I&H", inclination.values.rollDeciDegrees, inclination.values.pitchDeciDegrees, heading);
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    uint8_t length;

    ftoa(EstG.A[X], lineBuffer);
    length = strlen(lineBuffer);
    while (length < HALF_SCREEN_CHARACTER_COLUMN_COUNT) {
        lineBuffer[length++] = ' ';
        lineBuffer[length+1] = 0;
    }
    ftoa(EstG.A[Y], lineBuffer + length);
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

    ftoa(EstG.A[Z], lineBuffer);
    length = strlen(lineBuffer);
    while (length < HALF_SCREEN_CHARACTER_COLUMN_COUNT) {
        lineBuffer[length++] = ' ';
        lineBuffer[length+1] = 0;
    }
    ftoa(smallAngle, lineBuffer + length);
    padLineBuffer();
    i2c_OLED_set_line(rowIndex++);
    i2c_OLED_send_string(lineBuffer);

}

#ifdef ENABLE_DEBUG_OLED_PAGE

void showDebugPage(void)
{
    uint8_t rowIndex;

    for (rowIndex = 0; rowIndex < 4; rowIndex++) {
        tfp_sprintf(lineBuffer, "%d = %5d", rowIndex, debug[rowIndex]);
        padLineBuffer();
        i2c_OLED_set_line(rowIndex + PAGE_TITLE_LINE_COUNT);
        i2c_OLED_send_string(lineBuffer);
    }
}
#endif

void showAutodetectingTitle(uint16_t protocol){
	master_telemetry_protocol = protocol;
	showTitle();
}

void updateDisplayProtocolTitle(uint16_t protocol){
	master_telemetry_protocol = protocol;
	telemetry_failed_cs = 0;
	handlePageChange();
}

void updateDisplay(void)
{
    uint32_t now = micros();
    static uint8_t previousArmedState = 0;

    bool updateNow = (int32_t)(now - nextDisplayUpdateAt) >= 0L;
    if (!updateNow) {
        return;
    }
    nextDisplayUpdateAt = now + DISPLAY_UPDATE_FREQUENCY;

    // Issue #174: when the welcome logo period expires with a persistent
    // calibration flag still unset (or the issue #173 telemetry-home vs
    // local-GPS conflict), take over the upcoming page change and show the
    // dedicated warning screen for 8 s before the normal page cycle starts.
    // Shown once per power-on; after the timeout the cycle logic below
    // resumes normally (nextPageAt was moved to the end of the screen).
    if (!calibrationWarningShown && pageState.pageId == PAGE_WELCOME &&
            (int32_t)(now - pageState.nextPageAt) >= 0L) {
        calibrationWarningShown = true;
        if (calibrationWarningsRequired() || homeSourceWarningRequired()) {
            pageState.pageId = PAGE_CALIBRATION_WARNING;
            calibrationWarningEndsAt = now + CALIBRATION_WARNING_DURATION;
            pageState.nextPageAt = calibrationWarningEndsAt;
            resetDisplay();
            handlePageChange();
        }
    } else if (pageState.pageId == PAGE_CALIBRATION_WARNING &&
            (int32_t)(now - calibrationWarningEndsAt) >= 0L &&
            !(pageState.pageFlags & PAGE_STATE_FLAG_CYCLE_ENABLED)) {
        // Safety net: timeout elapsed but page cycling was never enabled
        // (cannot happen at boot, init() enables it); go back to the logo
        // instead of sticking on the warning screen.
        pageState.pageId = PAGE_WELCOME;
        pageState.nextPageAt = now;
        resetDisplay();
        handlePageChange();
    }

    /*//////
	pageState.pageId=PAGE_TELEMETRY;
	showTitle();
	showTelemetryPage();
	updateTicker();
	return;
    //////*/

    bool armedState = ARMING_FLAG(ARMED) ? true : false;
    bool armedStateChanged = armedState != previousArmedState;
    previousArmedState = armedState;
/**/
    if (armedState) {
        if (!armedStateChanged) {
            return;
        }
        pageState.pageIdBeforeArming = pageState.pageId;
        pageState.pageId = PAGE_ARMED;
        pageState.pageChanging = true;
    } else {
        if (armedStateChanged) {
            pageState.pageFlags |= PAGE_STATE_FLAG_FORCE_PAGE_CHANGE;
            pageState.pageId = pageState.pageIdBeforeArming;
        }
/**/
        pageState.pageChanging = (pageState.pageFlags & PAGE_STATE_FLAG_FORCE_PAGE_CHANGE) ||
                (((int32_t)(now - pageState.nextPageAt) >= 0L && (pageState.pageFlags & PAGE_STATE_FLAG_CYCLE_ENABLED)));
        if (pageState.pageChanging && (pageState.pageFlags & PAGE_STATE_FLAG_CYCLE_ENABLED)) {
            pageState.cycleIndex++;
            pageState.cycleIndex = pageState.cycleIndex % CYCLE_PAGE_ID_COUNT;
            pageState.pageId = cyclePageIds[pageState.cycleIndex];
        }
/**/ }

    if (pageState.pageChanging) {
        pageState.pageFlags &= ~PAGE_STATE_FLAG_FORCE_PAGE_CHANGE;
        pageState.nextPageAt = now + PAGE_CYCLE_FREQUENCY;
        pageState.nextToggleAt = now + PAGE_TOGGLE_FREQUENCY;
        pageState.toggleCounter = 0;

        // Some OLED displays do not respond on the first initialisation so refresh the display
        // when the page changes in the hopes the hardware responds.  This also allows the
        // user to power off/on the display or connect it while powered.
        resetDisplay();

        if (!displayPresent) {
            return;
        }
        handlePageChange();
	}

	if (!displayPresent) {
		return;
	}

	if ((int32_t)(now - pageState.nextToggleAt) >= 0L) {
		pageState.toggleCounter++;
		pageState.nextToggleAt += PAGE_TOGGLE_FREQUENCY;
	}

    switch(pageState.pageId) {
        case PAGE_WELCOME:
            showWelcomePage();
            break;
        case PAGE_CALIBRATION_WARNING:
            showCalibrationWarningPage();
            break;
        case PAGE_BATTERY:
            if(feature(FEATURE_VBAT) || feature(FEATURE_RSSI_ADC) || (rxConfig->rssi_channel > 0)) {
            	showBatteryPage();
		   } else {
			   pageState.pageFlags |= PAGE_STATE_FLAG_FORCE_PAGE_CHANGE;
		   }
		   break;
        case PAGE_TELEMETRY:
            //showProfilePage();
            showTelemetryPage();
            break;
#ifdef GPS
        case PAGE_GPS:
            if (feature(FEATURE_GPS) && !PROTOCOL(TP_MFD)) {
                showGpsPage();
            } else {
                pageState.pageFlags |= PAGE_STATE_FLAG_FORCE_PAGE_CHANGE;
            }
            break;
#endif
#ifdef ENABLE_DEBUG_OLED_PAGE
        case PAGE_DEBUG:
            showDebugPage();
            break;
#endif
        case PAGE_CALIBRATING_MAG:
        	if(PROTOCOL(TP_CALIBRATING_MAG)){
        		showCalibratingMagPage();
        	} else {
                pageState.pageFlags |= PAGE_STATE_FLAG_FORCE_PAGE_CHANGE;
            }
        	break;
		
		// advanced calibration failed
		case PAGE_CALIBRATING_MAG_FAILED:
			showCalibratingMagFailedPage();
        	break;	
			
		// advanced calibration succeeded	
		case PAGE_CALIBRATING_MAG_SUCCESS:
			showCalibratingMagSuccessPage();
			break;
			
		case PAGE_CLI_MODE:
        	showCliModePage();
        	break;
        case PAGE_MENU:
        	showMainMenuPage();
        	break;
        case PAGE_BOOT_MODE:
        	showBootModePage();
        	break;
        default:
        	break;
    }
    /*if (!armedState) {
        updateFailsafeStatus();
        updateRxStatus();
        updateTicker();
    }*/
    if (pageState.pageId != PAGE_WELCOME) {
        updateTicker();
    }



}

void displaySetPage(pageId_e pageId)
{
    pageState.pageId = pageId;
    pageState.pageFlags |= PAGE_STATE_FLAG_FORCE_PAGE_CHANGE;
}

void displayInit(rxConfig_t *rxConfigToUse,uint16_t telemetry_protocol, uint8_t oled_type)
{
    delay(200);
    ug2864hsweg01SetOledType(oled_type);
    resetDisplay();
    delay(200);

    rxConfig = rxConfigToUse;

    master_telemetry_protocol = telemetry_protocol;

    memset(&pageState, 0, sizeof(pageState));
    
	displaySetPage(PAGE_WELCOME);
    // The welcome deadline must be set BEFORE the first updateDisplay(): with
    // the memset state nextPageAt is 0 (already "expired") and the issue #174
    // warning takeover would fire on the first frame, skipping the logo page.
    displaySetNextPageChangeAt(micros() + (1000 * 1000 * 5));
    updateDisplay();
}

void displayShowFixedPage(pageId_e pageId)
{
    displaySetPage(pageId);
    displayDisablePageCycling();
    if(pageId==PAGE_BOOT_MODE){
    	updateDisplay();
    }
}

void displaySetNextPageChangeAt(uint32_t futureMicros)
{
    pageState.nextPageAt = futureMicros;
}

void displayEnablePageCycling(void)
{
    pageState.pageFlags |= PAGE_STATE_FLAG_CYCLE_ENABLED;
}

void displayResetPageCycling(void)
{
    pageState.cycleIndex = CYCLE_PAGE_ID_COUNT - 1; // start at first page

}

void displayDisablePageCycling(void)
{
    pageState.pageFlags &= ~PAGE_STATE_FLAG_CYCLE_ENABLED;
}

#endif
