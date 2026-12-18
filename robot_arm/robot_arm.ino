#include <EEPROM.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

struct Joint {
  uint8_t pin;
  // Keep the configured values wide enough to validate them before use.
  int minimum;
  int home;
  int maximum;

  constexpr bool validCommands() const {
    return 0 <= minimum && minimum <= home && home <= maximum && maximum <= 180;
  }
};

// Pin, minimum, home, maximum. Use the arm's measured clearances within 0–180.
// The row order also defines the order of M angles and ARMED replies.
constexpr Joint JOINTS[] = {
  {3, 80, 90, 100},  // Elbow bend
  {5, 80, 90, 100},  // Wrist bend
  {6, 75, 90, 105},  // Wrist roll
  {9, 80, 90, 100},  // Base yaw
};
const uint8_t JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);
static_assert(JOINT_COUNT == 4, "The serial protocol requires four servo angles");
static_assert(JOINTS[0].validCommands() && JOINTS[1].validCommands() &&
              JOINTS[2].validCommands() && JOINTS[3].validCommands(),
              "JOINTS requires 0 <= minimum <= home <= maximum <= 180");

const uint8_t LED_PIN = 8;
const unsigned long MOVE_TIMEOUT_MS = 500;
const unsigned long STEP_INTERVAL_MS = 25;  // At most 40 commanded degrees/sec.
const int TEST_MIN_PULSE_US = 500;
const int TEST_MAX_PULSE_US = 2500;
const int TEST_STEP_US = 10;
const int TEST_TRAVEL_US = 100;
const unsigned long TEST_TIMEOUT_MS = 10000;

struct JointLimits {
  uint8_t minimum;
  uint8_t home;
  uint8_t maximum;

  bool valid() const {
    return minimum <= home && home <= maximum && maximum <= 180;
  }
};

struct SavedLimits {
  uint16_t signature;
  JointLimits joints[JOINT_COUNT];
};

bool saveLimits(uint8_t joint, const JointLimits &updated);

// Write a complete copy to the inactive bank before selecting it.
const int LIMIT_BANK_SELECTOR = 0;
const uint16_t LIMITS_SIGNATURE = 0x4A31;
uint8_t activeLimitBank = 0xFF;
JointLimits limits[JOINT_COUNT];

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
uint8_t pulseJoint = JOINT_COUNT;
int testPulse;
int testMinimum;
int testMaximum;
unsigned long lastPulseTest = 0;

int limitBankAddress(uint8_t bank) {
  return LIMIT_BANK_SELECTOR + 1 + bank * sizeof(SavedLimits);
}

bool loadLimitBank(uint8_t bank) {
  SavedLimits saved;
  EEPROM.get(limitBankAddress(bank), saved);
  if (saved.signature != LIMITS_SIGNATURE) {
    return false;
  }
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    if (!saved.joints[i].valid()) {
      return false;
    }
  }
  memcpy(limits, saved.joints, sizeof(limits));
  activeLimitBank = bank;
  return true;
}

bool saveLimits(uint8_t joint, const JointLimits &updated) {
  if (memcmp(&limits[joint], &updated, sizeof(updated)) == 0) {
    return true;
  }
  const uint8_t bank = activeLimitBank == 0 ? 1 : 0;
  SavedLimits saved = {LIMITS_SIGNATURE, {}};
  memcpy(saved.joints, limits, sizeof(limits));
  saved.joints[joint] = updated;
  const int address = limitBankAddress(bank);
  EEPROM.put(address, saved);
  SavedLimits check;
  EEPROM.get(address, check);
  if (check.signature != LIMITS_SIGNATURE || memcmp(check.joints, saved.joints, sizeof(limits)) != 0) {
    return false;
  }
  EEPROM.update(LIMIT_BANK_SELECTOR, bank);
  if (EEPROM.read(LIMIT_BANK_SELECTOR) != bank) {
    return false;
  }
  limits[joint] = updated;
  activeLimitBank = bank;
  return true;
}

void holdPosition() {
  // Cancel pending motion and keep sending servo pulses at the last commanded angles.
  armed = false;
  digitalWrite(LED_PIN, LOW);
  memcpy(targetAngle, currentAngle, sizeof(targetAngle));
}

void reportJoints(bool status) {
  Serial.print(status ? F("STATUS") : F("ARMED"));
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    Serial.print(' ');
    Serial.print(currentAngle[i]);
    Serial.print(' ');
    Serial.print(limits[i].minimum);
    Serial.print(' ');
    Serial.print(limits[i].maximum);
    if (status) {
      Serial.print(' ');
      Serial.print(limits[i].home);
    }
  }
  Serial.println();
}

void attachServos() {
  if (!attached) {
    for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
      // Arduino Servo's standard pulse mapping is the same before/after attach.
      servos[i].write(currentAngle[i]);
      servos[i].attach(JOINTS[i].pin);
    }
    attached = true;
  }
}

void enableMotion() {
  holdPosition();
  attachServos();
  lastCommand = millis();
  armed = true;
  reportJoints(false);
}

bool parseValues(const char *cursor, uint8_t *values, uint8_t count) {
  for (uint8_t i = 0; i < count; ++i) {
    if (*cursor != ' ' || cursor[1] < '0' || cursor[1] > '9') {
      return false;
    }
    char *end;
    long value = strtol(cursor + 1, &end, 10);
    if (value > 180) {
      return false;
    }
    values[i] = value;
    cursor = end;
  }
  return *cursor == '\0';
}

int anglePulse(uint8_t angle) {
  return map(angle, 0, 180, MIN_PULSE_WIDTH, MAX_PULSE_WIDTH);
}

void reportPulseTest() {
  Serial.print(F("PULSE "));
  Serial.print(testPulse);
  Serial.print(' ');
  Serial.print(testMinimum);
  Serial.print(' ');
  Serial.println(testMaximum);
}

void startPulseTest(const char *cursor) {
  uint8_t number;
  if (!parseValues(cursor, &number, 1) || number < 1 || number > JOINT_COUNT) {
    Serial.println(F("ERR Select one joint for the pulse test."));
    return;
  }
  if (armed || pulseJoint != JOINT_COUNT) {
    Serial.println(F("ERR Stop the current move before starting a pulse test."));
    return;
  }
  attachServos();
  pulseJoint = number - 1;
  const JointLimits &joint = limits[pulseJoint];
  testPulse = anglePulse(currentAngle[pulseJoint]);
  // Honor configured travel limits unless that side is open to the full angle range.
  const int lower = joint.minimum == 0 ? TEST_MIN_PULSE_US : anglePulse(joint.minimum);
  const int upper = joint.maximum == 180 ? TEST_MAX_PULSE_US : anglePulse(joint.maximum);
  testMinimum = max(lower, testPulse - TEST_TRAVEL_US);
  testMaximum = min(upper, testPulse + TEST_TRAVEL_US);
  servos[pulseJoint].attach(JOINTS[pulseJoint].pin, TEST_MIN_PULSE_US, TEST_MAX_PULSE_US);
  lastPulseTest = millis();
  reportPulseTest();
}

void stepPulseTest(int step) {
  if (pulseJoint == JOINT_COUNT) {
    Serial.println(F("PULSE OFF"));
    return;
  }
  const int nextPulse = testPulse + step;
  testPulse = constrain(nextPulse, testMinimum, testMaximum);
  servos[pulseJoint].writeMicroseconds(testPulse);
  lastPulseTest = millis();
  reportPulseTest();
}

void endPulseTest() {
  if (pulseJoint != JOINT_COUNT) {
    servos[pulseJoint].attach(JOINTS[pulseJoint].pin);
    servos[pulseJoint].write(currentAngle[pulseJoint]);
    pulseJoint = JOINT_COUNT;
  }
}

// LIMITS <joint 1–4> <minimum> <home> <maximum>
void changeLimits(const char *cursor) {
  uint8_t values[4];
  if (!parseValues(cursor, values, 4) || values[0] < 1 || values[0] > JOINT_COUNT) {
    Serial.println(F("ERR Invalid joint or limit commands."));
    return;
  }
  const uint8_t joint = values[0] - 1;
  const JointLimits updated = {values[1], values[2], values[3]};
  if (!updated.valid()) {
    Serial.println(F("ERR Use minimum <= home <= maximum within 0 to 180."));
    return;
  }
  if (armed || pulseJoint != JOINT_COUNT) {
    Serial.println(F("ERR Pause the arm before changing its limits."));
    return;
  }
  if (attached && (currentAngle[joint] < updated.minimum || currentAngle[joint] > updated.maximum)) {
    Serial.println(F("ERR Jog inside the new limits before saving them."));
    return;
  }
  if (!saveLimits(joint, updated)) {
    Serial.println(F("ERR Could not save limits to EEPROM."));
    return;
  }
  if (!attached) {
    currentAngle[joint] = updated.home;
  }
  reportJoints(true);
}

void handleLine(const char *command) {
  if (strcmp(command, "STOP") == 0) {
    holdPosition();
    endPulseTest();
    return;
  }
  if (strcmp(command, "ARM") == 0) {
    if (pulseJoint != JOINT_COUNT) {
      Serial.println(F("ERR End the pulse test before jogging."));
      return;
    }
    enableMotion();
    return;
  }
  if (strcmp(command, "STATUS") == 0) {
    reportJoints(true);
    return;
  }
  if (strncmp(command, "LIMITS ", 7) == 0) {
    changeLimits(command + 6);
    return;
  }
  if (strncmp(command, "PULSE ", 6) == 0) {
    startPulseTest(command + 5);
    return;
  }
  if (strcmp(command, "P+") == 0) {
    stepPulseTest(TEST_STEP_US);
    return;
  }
  if (strcmp(command, "P-") == 0) {
    stepPulseTest(-TEST_STEP_US);
    return;
  }
  if (strcmp(command, "PEND") == 0) {
    endPulseTest();
    Serial.println(F("PULSE OFF"));
    return;
  }

  // M <elbow> <wrist bend> <wrist roll> <base yaw> <LED bit>
  uint8_t values[JOINT_COUNT + 1];
  if (command[0] != 'M' || !parseValues(command + 1, values, JOINT_COUNT + 1) || values[JOINT_COUNT] > 1) {
    return;
  }
  if (!armed) {
    Serial.println(F("PAUSED"));
    return;
  }

  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    targetAngle[i] = constrain(values[i], limits[i].minimum, limits[i].maximum);
  }
  // Acknowledge the new target immediately. The loop advances the servos on its own timer.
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
        // Drop the rest of a malformed line so its suffix cannot become a command.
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
    limits[i] = {uint8_t(JOINTS[i].minimum), uint8_t(JOINTS[i].home), uint8_t(JOINTS[i].maximum)};
  }
  const uint8_t bank = EEPROM.read(LIMIT_BANK_SELECTOR);
  if (bank < 2 && !loadLimitBank(bank)) {
    loadLimitBank(1 - bank);
  }
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    currentAngle[i] = limits[i].home;
  }
}

void loop() {
  // Stop stepping if the host stops sending valid moves, even if USB stays connected.
  if (armed && millis() - lastCommand >= MOVE_TIMEOUT_MS) {
    holdPosition();
  }
  if (pulseJoint != JOINT_COUNT && millis() - lastPulseTest >= TEST_TIMEOUT_MS) {
    endPulseTest();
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
