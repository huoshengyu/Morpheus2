/*
 * vibro_serial.ino - Drives the 3x4 (3 link groups x 4 motors at 90 deg) haptic band
 *
 * Serial protocol from host (collision_serial.cpp):
 *   Stop:   <M:0>
 *   Active: <M:<group_1_to_3>, P:<period_ms>, D:<d0>,<d1>,<d2>,<d3>>
 *
 * Proximity is encoded as shared pulse frequency (1000 / period_ms), and
 * direction across the 4 orthogonal motors of the active link group is encoded
 * as per-motor pulse duty cycle (%) at fixed ON drive strength.
 */

#include <stdlib.h>
#include <string.h>

const uint8_t NUM_GROUPS = 3;
const uint8_t MOTORS_PER_GROUP = 4;

// TODO: Verify pin-to-group and 0/90/180/270-degree motor wiring order on hardware.
const uint8_t MOTOR_GROUPS[NUM_GROUPS][MOTORS_PER_GROUP] = {
  {2, 3, 4, 5},     // Group 1 (distal link / wrist & end-effector)
  {6, 7, 8, 9},     // Group 2 (middle link / forearm & elbow)
  {10, 11, 12, 13}  // Group 3 (proximal link / upper arm & shoulder)
};

const unsigned long MIN_PERIOD_MS = 40;
const unsigned long MAX_PERIOD_MS = 2000;
const unsigned long TIMEOUT_MS = 300;
const int BUFFER_SIZE = 64;

bool motorsOn = false;
uint8_t activeGroup = 0;  // 1..3 when active, 0 when stopped
unsigned long periodMs = 200;
uint8_t dutyPct[MOTORS_PER_GROUP] = {0, 0, 0, 0};
unsigned long onMs[MOTORS_PER_GROUP] = {0, 0, 0, 0};
unsigned long phaseStartMs = 0;
unsigned long lastCommandMs = 0;

void set_all_motors_low()
{
  for (uint8_t g = 0; g < NUM_GROUPS; g++) {
    for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
      digitalWrite(MOTOR_GROUPS[g][k], LOW);
    }
  }
}

void stop_motors()
{
  set_all_motors_low();
  motorsOn = false;
  activeGroup = 0;
  for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
    dutyPct[k] = 0;
    onMs[k] = 0;
  }
}

void setup()
{
  Serial.begin(115200);
  for (uint8_t g = 0; g < NUM_GROUPS; g++) {
    for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
      pinMode(MOTOR_GROUPS[g][k], OUTPUT);
      digitalWrite(MOTOR_GROUPS[g][k], LOW);
    }
  }
  stop_motors();
}

const char* skip_ws(const char* p)
{
  while (*p == ' ' || *p == '\t') {
    p++;
  }
  return p;
}

/* Parse <M:0> or <M:g, P:period_ms, D:d0,d1,d2,d3>. */
bool parse_command(const char* text, uint8_t& group, unsigned long& period, uint8_t duties[MOTORS_PER_GROUP])
{
  const char* modeText = strstr(text, "M:");
  if (modeText == NULL) {
    return false;
  }

  const char* mStart = skip_ws(modeText + 2);
  char* endPtr = NULL;
  long parsedGroup = strtol(mStart, &endPtr, 10);
  if (endPtr == mStart || parsedGroup < 0 || parsedGroup > NUM_GROUPS) {
    return false;
  }

  group = (uint8_t)parsedGroup;
  if (group == 0) {
    period = periodMs;
    for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
      duties[k] = 0;
    }
    return true;
  }

  const char* periodText = strstr(text, "P:");
  const char* dutyText = strstr(text, "D:");
  if (periodText == NULL || dutyText == NULL) {
    return false;
  }

  const char* pStart = skip_ws(periodText + 2);
  long parsedPeriod = strtol(pStart, &endPtr, 10);
  if (endPtr == pStart || parsedPeriod <= 0) {
    return false;
  }
  if ((unsigned long)parsedPeriod < MIN_PERIOD_MS) {
    parsedPeriod = (long)MIN_PERIOD_MS;
  } else if ((unsigned long)parsedPeriod > MAX_PERIOD_MS) {
    parsedPeriod = (long)MAX_PERIOD_MS;
  }
  period = (unsigned long)parsedPeriod;

  const char* cur = dutyText + 2;
  for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
    cur = skip_ws(cur);
    long d = strtol(cur, &endPtr, 10);
    if (endPtr == cur) {
      return false;
    }
    if (d < 0) {
      d = 0;
    } else if (d > 100) {
      d = 100;
    }
    duties[k] = (uint8_t)d;

    cur = skip_ws(endPtr);
    if (k < MOTORS_PER_GROUP - 1) {
      if (*cur != ',') {
        return false;
      }
      cur++;
    }
  }

  return true;
}

void update_pulses()
{
  if (!motorsOn || activeGroup < 1 || activeGroup > NUM_GROUPS || periodMs == 0) {
    return;
  }

  unsigned long nowMs = millis();
  unsigned long elapsedMs = (nowMs - phaseStartMs) % periodMs;
  uint8_t activeIdx = activeGroup - 1;

  for (uint8_t g = 0; g < NUM_GROUPS; g++) {
    for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
      uint8_t state = LOW;
      if (g == activeIdx && dutyPct[k] > 0 && elapsedMs < onMs[k]) {
        state = HIGH;
      }
      digitalWrite(MOTOR_GROUPS[g][k], state);
    }
  }
}

void apply_command(uint8_t group, unsigned long period, const uint8_t duties[MOTORS_PER_GROUP])
{
  if (group == 0) {
    stop_motors();
    return;
  }

  bool anyDuty = false;
  for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
    if (duties[k] > 0) {
      anyDuty = true;
      break;
    }
  }
  if (!anyDuty) {
    stop_motors();
    return;
  }

  unsigned long nowMs = millis();
  if (!motorsOn || activeGroup != group) {
    phaseStartMs = nowMs;
  } else if (periodMs > 0 && period != periodMs) {
    unsigned long prevElapsed = (nowMs - phaseStartMs) % periodMs;
    unsigned long newElapsed = (prevElapsed * period) / periodMs;
    phaseStartMs = nowMs - newElapsed;
  }

  motorsOn = true;
  activeGroup = group;
  periodMs = period;
  for (uint8_t k = 0; k < MOTORS_PER_GROUP; k++) {
    dutyPct[k] = duties[k];
    onMs[k] = (periodMs * (unsigned long)dutyPct[k]) / 100UL;
  }

  update_pulses();
}

/* Collect characters between '<' and '>' without blocking loop(). */
void read_serial()
{
  static char buffer[BUFFER_SIZE];
  static int length = 0;
  static bool inCommand = false;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '<') {
      inCommand = true;
      length = 0;
    } else if (!inCommand) {
      continue;
    } else if (c == '>') {
      inCommand = false;
      buffer[length] = '\0';

      uint8_t group = 0;
      unsigned long period = 0;
      uint8_t duties[MOTORS_PER_GROUP] = {0, 0, 0, 0};
      if (parse_command(buffer, group, period, duties)) {
        lastCommandMs = millis();
        apply_command(group, period, duties);
      }
    } else if (length < BUFFER_SIZE - 1) {
      buffer[length++] = c;
    } else {
      inCommand = false;
      length = 0;
    }
  }
}

void loop()
{
  read_serial();

  if (motorsOn && (millis() - lastCommandMs) > TIMEOUT_MS) {
    stop_motors();
  } else {
    update_pulses();
  }
}
