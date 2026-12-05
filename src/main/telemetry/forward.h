#include "rx/rx.h"

#ifndef TELEMETRY_FORWARD_
#define TELEMETRY_FORWARD_

struct telemetryConfig_s;  // defined in telemetry/telemetry.h

void handleForwardTelemetry(rxConfig_t *rxConfig, uint16_t deadband3d_throttle);
void checkForwardTelemetryState(void);

void initForwardTelemetry(struct telemetryConfig_s *telemetryConfig);
void configureForwardTelemetryPort(void);
void freeForwardTelemetryPort(void);
void forwardTelemetry(uint8_t c);
bool forwardEnabled(void);

#endif /* TELEMETRY_FORWARD_ */
