#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO080_Arduino_Library.h>
#include <cmath>
#include <cstdio>
#include <cstring>

// Teensy 4.1 bench test. Remove the propellers for the initial checkout.
constexpr int motorPins[] = {3, 4, 5, 6};
constexpr int stopPulseUs = 1000;
constexpr int maxBenchPulseUs = 1100;
constexpr int pwmPeriodUs = 20000;
constexpr int pwmBits = 16;
constexpr int armThrottleMax = 5;
constexpr int linkTimeoutMs = 500;
constexpr int ackIntervalMs = 100;
constexpr size_t maxLineBytes = 180;
constexpr int imuAddresses[] = {0x4B, 0x4A};
constexpr int imuSdaPin = 18;
constexpr int imuSclPin = 19;
constexpr int imuIntPin = 255;  // Set to the Teensy pin wired to INT, if connected.
constexpr int imuClockHz = 100000;
constexpr int imuReportMs = 10;
constexpr int imuStaleMs = 50;
constexpr int maxArmedImuReadMs = 20;

// Field order here is for indexing only. The dashboard may send fields in any order.
enum Field { LX, LY, RX, RY, CROSS, CIRCLE, SQUARE, TRIANGLE, L1, R1, FIELD_COUNT };
constexpr const char* fieldNames[] = {
    "lx", "ly", "rx", "ry", "cross", "circle", "square", "triangle", "l1", "r1"};
static_assert(sizeof(fieldNames) / sizeof(fieldNames[0]) == FIELD_COUNT,
              "Controller field names must match the field indices");

bool armed = false;
bool readyForArmPress = false;
bool throttleNotLow = false;
bool linkActive = false;
bool killActive = false;
int axes[4] = {};
int motorPulseUs = stopPulseUs;
decltype(millis()) lastCommandMs = 0;
decltype(millis()) lastAckMs = 0;
char inputLine[maxLineBytes];
size_t inputLength = 0;
bool discardLine = false;
BNO080 imu;
bool imuConfigured = false;
bool imuHasSample = false;
bool imuRestartPending = false;
decltype(millis()) lastImuPollMs = 0;
decltype(millis()) lastImuSampleMs = 0;
float rollDeg = 0.0f;
float pitchDeg = 0.0f;
float yawDeg = 0.0f;

void setMotorPulse(int pulseUs) {
  const int duty = (pulseUs * (1 << pwmBits) + pwmPeriodUs / 2) / pwmPeriodUs;
  motorPulseUs = pulseUs;
  for (const auto pin : motorPins) {
    analogWrite(pin, duty);
  }
}

void disarm() {
  armed = false;
  readyForArmPress = false;
  throttleNotLow = false;
  setMotorPulse(stopPulseUs);
}

void loseLink() {
  linkActive = false;
  for (auto& axis : axes) {
    axis = 0;
  }
  disarm();
}

void skipSpaces(const char*& cursor) {
  while (*cursor == ' ' || *cursor == '\t') {
    ++cursor;
  }
}

bool parseCommand(const char* cursor, int (&fields)[FIELD_COUNT]) {
  skipSpaces(cursor);
  if (*cursor++ != '{') return false;

  int seen = 0;
  for (int entry = 0; entry < FIELD_COUNT; ++entry) {
    skipSpaces(cursor);
    if (*cursor++ != '"') return false;
    const char* key = cursor;
    while (*cursor && *cursor != '"') ++cursor;
    if (*cursor != '"') return false;
    const size_t keyLength = cursor++ - key;

    int field = 0;
    while (field < FIELD_COUNT &&
           (strlen(fieldNames[field]) != keyLength ||
            strncmp(key, fieldNames[field], keyLength) != 0)) {
      ++field;
    }
    if (field == FIELD_COUNT || (seen & (1 << field))) return false;
    seen |= 1 << field;
    skipSpaces(cursor);
    if (*cursor++ != ':') return false;
    skipSpaces(cursor);

    const bool negative = *cursor == '-';
    if (negative) ++cursor;
    if (*cursor < '0' || *cursor > '9') return false;
    int value = *cursor++ - '0';
    if (value != 0) {
      while (*cursor >= '0' && *cursor <= '9') {
        value = value * 10 + (*cursor++ - '0');
        if (value > 100) return false;
      }
    }
    if (field >= CROSS && (negative || value > 1)) return false;
    fields[field] = negative ? -value : value;

    skipSpaces(cursor);
    if (*cursor++ != (entry == FIELD_COUNT - 1 ? '}' : ',')) return false;
  }
  skipSpaces(cursor);
  return *cursor == '\0';
}

void applyCommand(const int (&fields)[FIELD_COUNT]) {
  lastCommandMs = millis();
  linkActive = true;
  for (size_t i = 0; i < sizeof(axes) / sizeof(axes[0]); ++i) {
    axes[i] = fields[i];
  }
  killActive = fields[CROSS] != 0;
  if (killActive) {
    disarm();
    return;
  }
  if (!fields[R1]) {
    disarm();
    readyForArmPress = true;
    return;
  }

  const int throttle = fields[LY];
  if (!armed) {
    throttleNotLow = throttle > armThrottleMax;
    armed = readyForArmPress && !throttleNotLow;
    readyForArmPress = false;
    return;
  }

  const int pulse = throttle <= armThrottleMax
                        ? stopPulseUs
                        : stopPulseUs + (throttle - armThrottleMax) *
                              (maxBenchPulseUs - stopPulseUs) / (100 - armThrottleMax);
  setMotorPulse(pulse);
}

void readUsb() {
  // Bound work per pass so a busy serial sender cannot monopolize the loop.
  for (size_t i = 0; i < maxLineBytes; ++i) {
    const int byte = Serial.read();
    if (byte < 0) return;
    if (byte == '\n') {
      if (!discardLine) {
        if (inputLength && inputLine[inputLength - 1] == '\r') --inputLength;
        inputLine[inputLength] = '\0';
        int fields[FIELD_COUNT];
        if (parseCommand(inputLine, fields)) {
          applyCommand(fields);
        } else {
          loseLink();
        }
      }
      inputLength = 0;
      discardLine = false;
    } else if (!discardLine) {
      if (byte == 0 || inputLength == sizeof(inputLine) - 1) {
        loseLink();
        discardLine = true;
      } else {
        inputLine[inputLength++] = static_cast<char>(byte);
      }
    }
  }
}

bool initializeImu() {
  Wire.setSDA(imuSdaPin);
  Wire.setSCL(imuSclPin);
  Wire.begin();
  Wire.setClock(imuClockHz);
  for (const int address : imuAddresses) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0 && imu.begin(address, Wire, imuIntPin)) {
      imu.hasReset();  // Clear the reset notification from startup.
      imu.enableRotationVector(imuReportMs);
      return true;
    }
  }
  return false;
}

void pollImu() {
  const auto now = millis();
  if (!imuConfigured || now - lastImuPollMs < imuReportMs) return;
  lastImuPollMs = now;

  if (imuRestartPending) {
    if (!armed) {
      imu.enableRotationVector(imuReportMs);
      imuRestartPending = false;
    }
    return;
  }

  const int report = imu.getReadings();
  const auto finished = millis();
  if (armed && finished - now >= maxArmedImuReadMs) disarm();
  if (imu.hasReset()) {
    imuHasSample = false;
    imuRestartPending = true;
    return;
  }
  if (report != SENSOR_REPORTID_ROTATION_VECTOR) return;

  const float roll = imu.getRoll() * RAD_TO_DEG;
  const float pitch = imu.getPitch() * RAD_TO_DEG;
  const float yaw = imu.getYaw() * RAD_TO_DEG;
  if (std::isfinite(roll) && std::isfinite(pitch) && std::isfinite(yaw)) {
    rollDeg = roll;
    pitchDeg = pitch;
    yawDeg = yaw;
    lastImuSampleMs = finished;
    imuHasSample = true;
  }
}

void formatAngle(char (&number)[12], float degrees) {
  const int hundredths = static_cast<int>(std::lround(degrees * 100.0f));
  const int magnitude = hundredths < 0 ? -hundredths : hundredths;
  snprintf(number, sizeof(number), "%s%d.%02d", hundredths < 0 ? "-" : "",
           magnitude / 100, magnitude % 100);
}

void sendAck() {
  char imuFields[100] = " IMU_ERROR";
  if (imuHasSample && millis() - lastImuSampleMs < imuStaleMs) {
    char roll[12], pitch[12], yaw[12];
    formatAngle(roll, rollDeg);
    formatAngle(pitch, pitchDeg);
    formatAngle(yaw, yawDeg);
    // The dashboard expects a UTF-8 degree sign in each angle label.
    snprintf(imuFields, sizeof(imuFields),
             " Roll [\xC2\xB0]: %s Pitch [\xC2\xB0]: %s Yaw [\xC2\xB0]: %s",
             roll, pitch, yaw);
  }

  char ack[240];
  const int length = snprintf(
      ack, sizeof(ack), "ACK motor_pwm=%d %d %d %d lx=%d ly=%d rx=%d ry=%d%s%s%s%s%s\n",
      motorPulseUs, motorPulseUs, motorPulseUs, motorPulseUs,
      axes[LX], axes[LY], axes[RX], axes[RY], armed ? "" : " MOTOR_LOCKED",
      killActive ? " KILL" : "", linkActive ? "" : " FAILSAFE",
      throttleNotLow ? " THROTTLE_NOT_LOW" : "", imuFields);
  if (length > 0 && static_cast<size_t>(length) < sizeof(ack) &&
      Serial.availableForWrite() >= length) {
    Serial.print(ack);
  }
}

void setup() {
  // Set the PWM period before connecting each pin to its timer output.
  analogWriteResolution(pwmBits);
  for (const auto pin : motorPins) {
    analogWriteFrequency(pin, 1000000.0f / pwmPeriodUs);
  }
  disarm();
  Serial.begin(115200);
  imuConfigured = initializeImu();
}

void loop() {
  const auto now = millis();
  if (!Serial) {
    if (linkActive) loseLink();
    inputLength = 0;
    discardLine = false;
    return;
  }
  if (linkActive && now - lastCommandMs >= linkTimeoutMs) {
    loseLink();
    discardLine = inputLength != 0;
    inputLength = 0;
  }

  readUsb();
  pollImu();
  const auto afterImu = millis();
  if (afterImu - lastAckMs >= ackIntervalMs) {
    lastAckMs = afterImu;
    sendAck();
  }
}
