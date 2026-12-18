#include <Servo.h>
#include <stdlib.h>
#include <string.h>

struct Joint {
  uint8_t pin;
  uint8_t minimum;
  uint8_t home;
  uint8_t maximum;
};

// Adjust these angles to match your arm. Keep minimum <= home <= maximum.
// Order: elbow, wrist bend, wrist rotation.
const Joint JOINTS[] = {
  {3, 80, 90, 100},
  {5, 80, 90, 100},
  {6, 75, 90, 105},
};
const uint8_t JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);

const uint8_t LED_PIN = 8;
const unsigned long MOVE_TIMEOUT_MS = 500;
const unsigned long STEP_INTERVAL_MS = 25;  // At most 40 commanded degrees/sec.

Servo servos[JOINT_COUNT];
uint8_t currentAngle[JOINT_COUNT];
uint8_t targetAngle[JOINT_COUNT];
bool attached = false;
bool armed = false;
unsigned long lastCommand = 0;
unsigned long lastStep = 0;
char line[32];
uint8_t lineLength = 0;
bool discardLine = false;

void holdPosition() {
  armed = false;
  digitalWrite(LED_PIN, LOW);
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    targetAngle[i] = currentAngle[i];
  }
}

void enableMotion() {
  holdPosition();
  if (!attached) {
    for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
      // Arduino Servo's standard pulse mapping is the same before/after attach.
      servos[i].write(currentAngle[i]);
      servos[i].attach(JOINTS[i].pin);
    }
    attached = true;
  }
  lastCommand = millis();
  armed = true;
  Serial.print(F("ARMED"));
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    Serial.print(' ');
    Serial.print(currentAngle[i]);
    Serial.print(' ');
    Serial.print(JOINTS[i].minimum);
    Serial.print(' ');
    Serial.print(JOINTS[i].maximum);
  }
  Serial.println();
}

// Parse exactly three angles and one LED bit, each preceded by a space.
bool parseMove(const char *cursor, uint8_t *values) {
  for (uint8_t i = 0; i <= JOINT_COUNT; ++i) {
    if (*cursor != ' ' || cursor[1] < '0' || cursor[1] > '9') {
      return false;
    }
    char *end;
    long value = strtol(cursor + 1, &end, 10);
    if (value > (i == JOINT_COUNT ? 1 : 180)) {
      return false;
    }
    values[i] = value;
    cursor = end;
  }
  return *cursor == '\0';
}

void handleLine(const char *command) {
  if (strcmp(command, "STOP") == 0) {
    holdPosition();
    return;
  }
  if (strcmp(command, "ARM") == 0) {
    enableMotion();
    return;
  }

  uint8_t values[JOINT_COUNT + 1];
  if (command[0] != 'M' || !parseMove(command + 1, values)) {
    return;
  }
  if (!armed) {
    Serial.println(F("PAUSED"));
    return;
  }

  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    targetAngle[i] = constrain(values[i], JOINTS[i].minimum, JOINTS[i].maximum);
  }
  digitalWrite(LED_PIN, values[JOINT_COUNT] ? HIGH : LOW);
  lastCommand = millis();
  Serial.println(F("OK"));
}

void readSerial() {
  // Bound serial work per loop so input cannot starve motion timing.
  for (uint8_t i = 0; i < sizeof(line) && Serial.available(); ++i) {
    const int incoming = Serial.read();
    if (incoming == '\n') {
      if (!discardLine && lineLength > 0) {
        line[lineLength] = '\0';
        handleLine(line);
      }
      lineLength = 0;
      discardLine = false;
    } else if (incoming != '\r' && !discardLine) {
      if (lineLength < sizeof(line) - 1 && incoming >= 32 && incoming <= 126) {
        line[lineLength++] = char(incoming);
      } else {
        discardLine = true;
      }
    }
  }
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(115200);
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    currentAngle[i] = JOINTS[i].home;
    targetAngle[i] = currentAngle[i];
  }
}

void loop() {
  if (armed && millis() - lastCommand >= MOVE_TIMEOUT_MS) {
    holdPosition();
  }
  readSerial();

  const unsigned long now = millis();
  if (!armed || now - lastStep < STEP_INTERVAL_MS) {
    return;
  }
  lastStep = now;
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    if (currentAngle[i] != targetAngle[i]) {
      currentAngle[i] += currentAngle[i] < targetAngle[i] ? 1 : -1;
      servos[i].write(currentAngle[i]);
    }
  }
}
