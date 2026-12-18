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
  // Cancel pending motion and keep sending servo pulses at the last commanded angles.
  armed = false;
  digitalWrite(LED_PIN, LOW);
  memcpy(targetAngle, currentAngle, sizeof(targetAngle));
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
  // ARMED followed by one current/minimum/maximum triplet per servo.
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

// M <elbow> <wrist bend> <wrist roll> <base yaw> <LED bit>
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
    currentAngle[i] = JOINTS[i].home;
  }
}

void loop() {
  // Stop stepping if the host stops sending valid moves, even if USB stays connected.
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
