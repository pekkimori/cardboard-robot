// Arduino Uno firmware for the four-servo cardboard arm.
// Python sends newline-terminated commands over USB serial. The Arduino
// receives targets, applies the saved limits, and moves toward each target
// at one command degree per timer update.

#include <EEPROM.h>
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

struct JointLimits {
  uint8_t minimum;
  uint8_t home;
  uint8_t maximum;

  constexpr bool valid() const {
    return minimum <= home && home <= maximum && maximum <= 180;
  }
};

struct JointConfig {
  uint8_t pin;
  JointLimits defaults;
};

// Pin and {minimum, home, maximum}, in serial command order.
constexpr JointConfig JOINTS[] = {
  {3, {80, 90, 100}},  // Elbow bend
  {5, {80, 90, 100}},  // Wrist bend
  {6, {75, 90, 105}},  // Wrist rotation
  {9, {80, 90, 100}},  // Base yaw
};
const uint8_t JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);
static_assert(JOINT_COUNT == 4, "The serial protocol requires four servo angles");
static_assert(JOINTS[0].defaults.valid() && JOINTS[1].defaults.valid() &&
              JOINTS[2].defaults.valid() && JOINTS[3].defaults.valid(),
              "JOINTS requires 0 <= minimum <= home <= maximum <= 180");

const uint8_t LED_PIN = 8;
const unsigned long MOVE_TIMEOUT_MS = 500;
const unsigned long STEP_INTERVAL_MS = 25;  // At most 40 commanded degrees/sec.

struct SavedLimits {
  uint16_t signature;
  JointLimits joints[JOINT_COUNT];
};

bool saveLimits(uint8_t joint, const JointLimits &updated);

// EEPROM keeps limits after power is lost. Two banks hold complete snapshots.
// Save and verify a new snapshot before changing the byte that selects it.
const int LIMIT_BANK_SELECTOR = 0;
const uint16_t LIMITS_SIGNATURE = 0x4A31;
uint8_t activeLimitBank = 0xFF;
JointLimits limits[JOINT_COUNT];

Servo servos[JOINT_COUNT];
// These arrays hold servo commands in degrees. There are no angle sensors.
uint8_t commandedAngle[JOINT_COUNT];
uint8_t targetAngle[JOINT_COUNT];
// Servos attach on the first ARM and stay attached to hold the last command.
// The armed flag controls whether the loop can accept and step toward targets.
bool servosAttached = false;
bool armed = false;
unsigned long lastMoveTime = 0;
unsigned long lastStepTime = 0;
char line[32];
uint8_t lineLength = 0;
bool discardLine = false;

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
  // Keep the previous bank intact while writing the new one.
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
  // Select the verified copy for use at the next startup.
  EEPROM.update(LIMIT_BANK_SELECTOR, bank);
  if (EEPROM.read(LIMIT_BANK_SELECTOR) != bank) {
    return false;
  }
  limits[joint] = updated;
  activeLimitBank = bank;
  return true;
}

void holdPosition() {
  // Cancel pending motion and leave each servo at its last command.
  armed = false;
  digitalWrite(LED_PIN, LOW);
  memcpy(targetAngle, commandedAngle, sizeof(targetAngle));
}

void reportJoints(bool includeHome) {
  // Match the field order expected by Python's JointState.
  Serial.print(includeHome ? F("STATUS") : F("ARMED"));
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    Serial.print(' ');
    Serial.print(commandedAngle[i]);
    Serial.print(' ');
    Serial.print(limits[i].minimum);
    Serial.print(' ');
    Serial.print(limits[i].maximum);
    if (includeHome) {
      Serial.print(' ');
      Serial.print(limits[i].home);
    }
  }
  Serial.println();
}

void enableMotion() {
  holdPosition();
  if (!servosAttached) {
    for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
      // Set each startup angle before enabling its servo.
      servos[i].write(commandedAngle[i]);
      servos[i].attach(JOINTS[i].pin);
    }
    servosAttached = true;
  }
  lastMoveTime = millis();
  armed = true;
  reportJoints(false);
}

bool parseValues(const char *cursor, uint8_t *values, uint8_t count) {
  // The cursor starts at the space after the command. strtol reads one
  // number and leaves the end pointer at the next space or end of line.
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
  return *cursor == '\0';  // Require exactly the expected number of values.
}

// LIMITS <joint 1–4> <minimum> <home> <maximum>
void changeLimits(const char *cursor) {
  uint8_t values[4];
  if (!parseValues(cursor, values, 4) || values[0] < 1 || values[0] > JOINT_COUNT) {
    Serial.println(F("ERR Invalid joint or limit commands."));
    return;
  }
  const uint8_t joint = values[0] - 1;  // Joint numbers start at 1, array indices at 0.
  const JointLimits updated = {values[1], values[2], values[3]};
  if (!updated.valid()) {
    Serial.println(F("ERR Use minimum <= home <= maximum within 0 to 180."));
    return;
  }
  if (armed) {
    Serial.println(F("ERR Pause the arm before changing its limits."));
    return;
  }
  // While holding a position, keep that command inside the proposed range.
  if (servosAttached && (commandedAngle[joint] < updated.minimum || commandedAngle[joint] > updated.maximum)) {
    Serial.println(F("ERR Jog inside the new limits before saving them."));
    return;
  }
  if (!saveLimits(joint, updated)) {
    Serial.println(F("ERR Could not save limits to EEPROM."));
    return;
  }
  if (!servosAttached) {
    // Before first enable, update the command the servo will start from.
    commandedAngle[joint] = updated.home;
  }
  reportJoints(true);
}

// M <elbow> <wrist bend> <wrist rotation> <base yaw> <LED bit>
void receiveMove(const char *arguments) {
  uint8_t values[JOINT_COUNT + 1];
  if (!parseValues(arguments, values, JOINT_COUNT + 1) || values[JOINT_COUNT] > 1) {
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
  lastMoveTime = millis();
  Serial.println(F("OK"));
}

void handleLine(const char *command) {
  if (strcmp(command, "STOP") == 0) {
    holdPosition();
  } else if (strcmp(command, "ARM") == 0) {
    enableMotion();
  } else if (strcmp(command, "STATUS") == 0) {
    reportJoints(true);
  } else if (strncmp(command, "LIMITS ", 7) == 0) {
    changeLimits(command + 6);
  } else if (command[0] == 'M') {
    receiveMove(command + 1);
  }
}

void readSerial() {
  // Read a few bytes per loop so motion can keep running while a line arrives.
  // Keep partial lines in the buffer until a newline arrives.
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
  // Start with the sketch defaults and prefer the saved calibration if valid.
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    limits[i] = JOINTS[i].defaults;
  }
  const uint8_t bank = EEPROM.read(LIMIT_BANK_SELECTOR);
  if (bank < 2 && !loadLimitBank(bank)) {
    loadLimitBank(1 - bank);
  }
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    commandedAngle[i] = limits[i].home;
  }
  // setup only records home commands. ARM will attach and drive the servos.
}

void loop() {
  // Stop stepping if the host stops sending valid moves, even if USB stays connected.
  if (armed && millis() - lastMoveTime >= MOVE_TIMEOUT_MS) {
    holdPosition();
  }
  readSerial();

  const unsigned long now = millis();
  // Check elapsed time without delay() so STOP can be handled between steps.
  if (!armed || now - lastStepTime < STEP_INTERVAL_MS) {
    return;
  }
  lastStepTime = now;
  // Each joint gets one step on this tick. Shorter moves finish first.
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    if (commandedAngle[i] != targetAngle[i]) {
      if (commandedAngle[i] < targetAngle[i]) {
        ++commandedAngle[i];
      } else {
        --commandedAngle[i];
      }
      servos[i].write(commandedAngle[i]);
    }
  }
}
