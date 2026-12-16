// ---------------------------------------------------------------------------
// Morpheus2: ROS2 control and feedback for manual teleoperation research
// Copyright (C) 2026 Brian Huo
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
// ---------------------------------------------------------------------------

#include <Wire.h>
#include <SparkFun_I2C_Mux_Arduino_Library.h>
#include <Sparkfun_DRV2605L.h>

SFE_HMD_DRV2605L HMD[8];
QWIICMUX muxX;  // for MUX_X (0x70) - wrist and lower forearm
QWIICMUX muxZ;  // for MUX_Z (0x71) - upper forearm and upper arm
#define MUX_X 0x70
#define MUX_Z 0x71

unsigned long lastActivationTime = 0;

int wristZ[] = {2, 3, 4, 6};  // wrist vibration motors
int lfz[]    = {0, 1, 5, 7};  // lower forearm vibration motors
int ufz[]    = {0, 3, 6, 7};  // upper forearm vibration motors
int uaz[]    = {1, 2, 4, 5};  // upper arm vibration motors

int stepIndexZ = 0;
int revstepIndexZ = 3;
char lastMode = '0';  // '0' means no mode active yet
char activeAxis = 'N';
float lastZFeedbackX = 0.0f;

unsigned long activationTimesZ[2][8] = {{0}};
bool deactivatedZ[2][8] = {
  {true, true, true, true, true, true, true, true},
  {true, true, true, true, true, true, true, true}
};
bool muxXReady = false;
bool muxZReady = false;
unsigned long channelInterval = 30;
unsigned long channelDuration = 100;
uint8_t muxAddress = MUX_X;
bool discardingOverflow = false;

int muxIndexForAddr(uint8_t addr) {
  return (addr == MUX_X) ? 0 : 1;
}

const unsigned long TIMEOUT_MS = 300;
unsigned long lastCommandMs = 0;
bool motorsActive = false;

const int BUFFER_SIZE = 64;
char serialBuffer[BUFFER_SIZE];
int bufferLength = 0;

void selectChannels(uint8_t i, uint8_t muxAddress);
void setupMotor(uint8_t i, uint8_t muxAddress);
void singleActuator(uint8_t i, uint8_t muxAddress);
void disableotherchannel(uint8_t muxAddress);
void deactivateOtherMotors(uint8_t activeCh, uint8_t muxAddr);
void stopAllMotors();
void handleFeedback(char mode, float x, float y, float z);
void handleZfeedback(char mode, float x);
void processSerialLine(const char* line);
int selectMotor(char mode, char axis, bool positive);

void setup() {
  // Standardized high-speed serial baud rate for low-latency ROS 2 haptic cues
  Serial.begin(115200);

  // Address line setup for multiplexers
  pinMode(42, OUTPUT);
  pinMode(43, OUTPUT);
  pinMode(44, OUTPUT);
  pinMode(45, OUTPUT);
  digitalWrite(42, HIGH);
  digitalWrite(43, HIGH);
  digitalWrite(44, HIGH);
  digitalWrite(45, HIGH);

  Wire.begin();

  muxXReady = muxX.begin(MUX_X);
  if (!muxXReady) {
    Serial.println("Failed to init MUX_X (0x70)");
  } else {
    for (int i = 0; i < 8; i++) {
      setupMotor(i, MUX_X);
    }
  }
  muxZReady = muxZ.begin(MUX_Z);
  if (!muxZReady) {
    Serial.println("Failed to init MUX_Z (0x71)");
  } else {
    for (int i = 0; i < 8; i++) {
      setupMotor(i, MUX_Z);
    }
  }
  stopAllMotors();  // Clean initial shutdown
}

void selectChannels(uint8_t i, uint8_t muxAddress) {
  Wire.beginTransmission(muxAddress);
  Wire.write(1 << i);
  Wire.endTransmission();
}

void setupMotor(uint8_t i, uint8_t muxAddress) {
  selectChannels(i, muxAddress);
  HMD[i].begin();
  HMD[i].writeDRV2605L(OVERDRIVECLAMP_REG, 0xFF);
  HMD[i].Mode(0x05);
  HMD[i].MotorSelect(0x86);
  HMD[i].Library(6);
}

void singleActuator(uint8_t i, uint8_t muxAddress) {
  if (i > 7) return;
  Wire.beginTransmission(muxAddress);
  Wire.write(1 << i);
  Wire.endTransmission();
}

void disableotherchannel(uint8_t muxAddress) {
  Wire.beginTransmission(muxAddress);
  Wire.write(0);
  Wire.endTransmission();
}

void deactivateOtherMotors(uint8_t activeCh, uint8_t muxAddr) {
  const int mIdx = muxIndexForAddr(muxAddr);
  for (int i = 0; i < 8; i++) {
    if (i == activeCh) continue;
    singleActuator(i, muxAddr);
    HMD[i].RTP(0);
    HMD[i].stop();
    HMD[i].Mode(0x00);
    deactivatedZ[mIdx][i] = true;
  }
}

void stopAllMotors() {
  if (muxXReady) {
    for (int i = 0; i < 8; i++) {
      singleActuator(i, MUX_X);
      HMD[i].RTP(0);
      HMD[i].stop();
      HMD[i].Mode(0x00);  // Standby mode
      deactivatedZ[0][i] = true;
    }
    disableotherchannel(MUX_X);
  }
  if (muxZReady) {
    for (int i = 0; i < 8; i++) {
      singleActuator(i, MUX_Z);
      HMD[i].RTP(0);
      HMD[i].stop();
      HMD[i].Mode(0x00);
      deactivatedZ[1][i] = true;
    }
    disableotherchannel(MUX_Z);
  }
  stepIndexZ = 0;
  revstepIndexZ = 3;
}

void processSerialLine(const char* line) {
  if (line[0] == '0') {
    stopAllMotors();
    lastMode = '0';
    activeAxis = 'N';
    motorsActive = false;
    return;
  }

  if (line[0] >= '1' && line[0] <= '4') {
    char incoming = line[0];
    const char* comma1 = strchr(line + 1, ',');
    if (!comma1) return;
    const char* comma2 = strchr(comma1 + 1, ',');
    if (!comma2) return;

    float x = atof(comma1 + 1);
    float y = atof(comma2 + 1);
    const char* comma3 = strchr(comma2 + 1, ',');
    float z = comma3 ? atof(comma3 + 1) : 0.0;

    if (incoming != lastMode) {
      stopAllMotors();
      lastMode = incoming;
    }
    lastCommandMs = millis();
    motorsActive = true;
    handleFeedback(incoming, x, y, z);
  }
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (discardingOverflow) {
        discardingOverflow = false;
        bufferLength = 0;
      } else if (bufferLength > 0) {
        serialBuffer[bufferLength] = '\0';
        processSerialLine(serialBuffer);
        bufferLength = 0;
      }
    } else if (!discardingOverflow && bufferLength < BUFFER_SIZE - 1) {
      serialBuffer[bufferLength++] = c;
    } else {
      discardingOverflow = true;
      bufferLength = 0; // discard rest of oversized line until newline
    }
  }

  // Continue Z-wave stepping between serial packets
  if (motorsActive && activeAxis == 'Z' && lastMode >= '1' && lastMode <= '4') {
    handleZfeedback(lastMode, lastZFeedbackX);
  }

  // Safety watchdog: stop motors if no packet received within TIMEOUT_MS
  if (motorsActive && (millis() - lastCommandMs > TIMEOUT_MS)) {
    stopAllMotors();
    lastMode = '0';
    activeAxis = 'N';
    motorsActive = false;
  }
}

void handleFeedback(char mode, float x, float y, float z) {
  if (mode == '1' || mode == '2') {
    if (muxZReady) disableotherchannel(MUX_Z);
    muxAddress = MUX_X;
  }
  if (mode == '3' || mode == '4') {
    if (muxXReady) disableotherchannel(MUX_X);
    muxAddress = MUX_Z;
  }

  float absX = fabs(x), absY = fabs(y), absZ = fabs(z);
  bool x_in_range = (absX <= 0.0705f && absX >= 0.005f);
  bool y_in_range = (absY <= 0.0705f && absY >= 0.005f);
  bool z_in_range = (absZ <= 0.0705f && absZ >= 0.005f);

  if (x_in_range || y_in_range || z_in_range) {
    if ((muxAddress == MUX_X && !muxXReady) || (muxAddress == MUX_Z && !muxZReady)) {
      stopAllMotors();
      motorsActive = false;
      activeAxis = 'N';
      return;
    }
    float maxDist = -1.0;
    char axis = 'N';
    if (x_in_range && absX > maxDist) { maxDist = absX; axis = 'Z'; }
    if (y_in_range && absY > maxDist) { maxDist = absY; axis = 'X'; }
    if (z_in_range && absZ > maxDist) { maxDist = absZ; axis = 'Y'; }

    int ch;
    activeAxis = axis;
    if (axis == 'X') {
      ch = selectMotor(mode, 'X', y > 0);
      singleActuator(ch, muxAddress);
      HMD[ch].Mode(0x05);
      HMD[ch].RTP(127);
      deactivateOtherMotors(ch, muxAddress);
    } else if (axis == 'Y') {
      ch = selectMotor(mode, 'Y', z > 0);
      singleActuator(ch, muxAddress);      
      HMD[ch].Mode(0x05);
      HMD[ch].RTP(127);
      deactivateOtherMotors(ch, muxAddress);
    } else if (axis == 'Z') {
      lastZFeedbackX = x;
      handleZfeedback(mode, x);
    }
  } else {
    activeAxis = 'N';
    motorsActive = false;
    stopAllMotors();
  }
}

void handleZfeedback(char mode, float x) {
  if (mode == '1' || mode == '2') {
    if (muxZReady) disableotherchannel(MUX_Z);
    muxAddress = MUX_X;
  }
  if (mode == '3' || mode == '4') {
    if (muxXReady) disableotherchannel(MUX_X);
    muxAddress = MUX_Z;
  }
  if ((muxAddress == MUX_X && !muxXReady) || (muxAddress == MUX_Z && !muxZReady)) {
    return;
  }
  const int mIdx = muxIndexForAddr(muxAddress);

  int* seqZ; 
  if (mode == '1') seqZ = wristZ;
  else if (mode == '2') seqZ = lfz;
  else if (mode == '3') seqZ = ufz;
  else if (mode == '4') seqZ = uaz;
  else return;

  if (x > 0) {
    if (stepIndexZ < 4 && millis() - lastActivationTime >= channelInterval) {
      int ch = seqZ[stepIndexZ];
      singleActuator(ch, muxAddress);
      HMD[ch].Mode(0x05);
      HMD[ch].RTP(127);
      activationTimesZ[mIdx][ch] = millis();
      deactivatedZ[mIdx][ch] = false;
      stepIndexZ++;
      if (stepIndexZ >= 4) stepIndexZ = 0;
      lastActivationTime = millis();
    }

    for (int i = 0; i < 4; i++) {
      int ch = seqZ[i];
      if (!deactivatedZ[mIdx][ch] && millis() - activationTimesZ[mIdx][ch] >= channelDuration) {
        singleActuator(ch, muxAddress);
        HMD[ch].RTP(0);
        HMD[ch].stop();
        HMD[ch].Mode(0x00);
        deactivatedZ[mIdx][ch] = true;
      }
    }
  } else {
    if (revstepIndexZ > -1 && millis() - lastActivationTime >= channelInterval) {
      int ch = seqZ[revstepIndexZ];
      singleActuator(ch, muxAddress);
      HMD[ch].Mode(0x05);
      HMD[ch].RTP(127);
      activationTimesZ[mIdx][ch] = millis();
      deactivatedZ[mIdx][ch] = false;
      revstepIndexZ--;
      if (revstepIndexZ < 0) revstepIndexZ = 3;
      lastActivationTime = millis();
    }

    for (int i = 3; i >= 0; i--) {
      int ch = seqZ[i];
      if (!deactivatedZ[mIdx][ch] && millis() - activationTimesZ[mIdx][ch] >= channelDuration) {
        singleActuator(ch, muxAddress);
        HMD[ch].RTP(0);
        HMD[ch].stop();
        HMD[ch].Mode(0x00);
        deactivatedZ[mIdx][ch] = true;
      }
    }
  }
}

int selectMotor(char mode, char axis, bool positive) {
  if (mode == '1') {
    if (axis == 'X') return positive ? 2 : 4;
    if (axis == 'Y') return positive ? 3 : 6;
  } else if (mode == '2') {
    if (axis == 'X') return positive ? 0 : 5;
    if (axis == 'Y') return positive ? 1 : 7;
  } else if (mode == '3') {
    if (axis == 'X') return positive ? 0 : 6;
    if (axis == 'Y') return positive ? 3 : 7;
  } else if (mode == '4') {
    if (axis == 'X') return positive ? 1 : 4;
    if (axis == 'Y') return positive ? 2 : 5;
  }
  return 0;
}
