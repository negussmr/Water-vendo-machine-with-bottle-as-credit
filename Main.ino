/*
  Water Vending Machine - Arduino Nano
  Bottle accepted / Can rejected -> press button -> relay (pump/valve)

  Libraries: Servo (built-in), LiquidCrystal_I2C (Frank de Brabander)

  Wiring:
    Inductive prox   -> D2  (NPN NO: LOW when metal detected)
    Capacitive prox  -> D3  (NPN NO: LOW when object detected)
    Confirm button   -> D4  (other leg to GND)
    Relay IN         -> D5  (active LOW module)
    Servo signal     -> D6
    Water level sens -> D7  (capacitive tank sensor, HIGH = water present)
    HC-SR04 Trig     -> D9
    HC-SR04 Echo     -> D10
    I2C LCD          -> A4 (SDA), A5 (SCL), address 0x27 (try 0x3F if blank)

  Sensors run on 12 V, Nano on its own supply, all GNDs common.
  NPN outputs are safe to connect directly to the Nano.

  Gate (half pipe on the servo):
    SERVO_ACCEPT -> bottle drops in (gone from the sensor)
    SERVO_REJECT -> can / unknown item is moved aside
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>

// ---------- Pins ----------
const uint8_t PIN_INDUCTIVE  = 2;
const uint8_t PIN_CAPACITIVE = 3;
const uint8_t PIN_BUTTON     = 4;
const uint8_t PIN_RELAY      = 5;
const uint8_t PIN_SERVO      = 6;
const uint8_t PIN_LEVEL      = 7;
const uint8_t PIN_TRIG       = 9;
const uint8_t PIN_ECHO       = 10;

// ---------- Settings (tune these) ----------
const bool SENSOR_ACTIVE_LOW = true;   // NPN proximity sensors: LOW = detected
const bool RELAY_ACTIVE_LOW  = true;   // most relay modules
const bool LEVEL_WET_IS_HIGH = false;  // level sensor output when water is sensed

const uint16_t OBJECT_DIST_CM     = 8;      // closer than this = item present
const uint16_t SETTLE_MS          = 800;    // item must stay put while sensors sample
const uint32_t DISPENSE_MS        = 8000;   // relay on time
const uint32_t CONFIRM_TIMEOUT_MS = 30000;  // give up waiting for button
const uint16_t CLEAR_MS           = 1500;   // item must be gone this long before next cycle
const uint32_t RETRY_MS           = 4000;   // rejected item still there -> push again
const uint16_t MESSAGE_MS         = 2000;   // how long end-of-cycle messages stay up

const uint8_t  SERVO_CLOSED = 90;      // resting position
const uint8_t  SERVO_ACCEPT = 180;     // bottle drops in (max servo range)
const uint8_t  SERVO_REJECT = 0;       // item moved aside
const uint16_t SERVO_MOVE_MS = 1200;   // time allowed for the servo to reach position

LiquidCrystal_I2C lcd(0x27, 16, 2);
Servo gate;

enum State { IDLE, SETTLING, CONFIRM, DISPENSING, WAIT_REMOVE };
State state = IDLE;
uint32_t stateStart = 0;
uint32_t clearSince = 0;
bool sawMetal = false;
bool sawCap = false;
bool tankEmptyShown = false;

// ---------- Helpers ----------
// Takes uint8_t (not State) so the Arduino auto-prototype compiles
void setState(uint8_t s) {
  state = (State)s;
  stateStart = millis();
}

void show(const char* l1, const char* l2 = "") {
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print(l1);
  lcd.setCursor(0, 1); lcd.print(l2);
}

void showIdle() {
  show("Water Vending", "Insert bottle");
}

bool inductiveHit() {
  return digitalRead(PIN_INDUCTIVE) == (SENSOR_ACTIVE_LOW ? LOW : HIGH);
}

bool capacitiveHit() {
  return digitalRead(PIN_CAPACITIVE) == (SENSOR_ACTIVE_LOW ? LOW : HIGH);
}

// Majority vote of 5 reads to ignore splashes/noise
bool tankHasWater() {
  uint8_t wet = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (digitalRead(PIN_LEVEL) == (LEVEL_WET_IS_HIGH ? HIGH : LOW)) wet++;
    delay(5);
  }
  return wet >= 3;
}

long readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  long dur = pulseIn(PIN_ECHO, HIGH, 25000UL);  // 25 ms timeout
  if (dur == 0) return 999;                      // nothing detected
  return dur / 58;
}

// 2 out of 3 readings must agree, so one noisy echo can't trigger anything
bool objectPresent() {
  uint8_t hits = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (readDistanceCm() < OBJECT_DIST_CM) hits++;
    delay(10);
  }
  return hits >= 2;
}

void relay(bool on) {
  digitalWrite(PIN_RELAY, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

// Servo is powered only during the move, then released (gate rests by gravity)
void moveGate(uint8_t pos) {
  gate.attach(PIN_SERVO);
  gate.write(pos);
  delay(SERVO_MOVE_MS);
  gate.detach();
}

// Move the item aside, then return to the resting position
void rejectItem() {
  moveGate(SERVO_REJECT);
  delay(1000);
  moveGate(SERVO_CLOSED);
}

// Rejected item: wait until the sensor sees nothing, push again if it's stuck
void waitForRemoval(const char* l1, const char* l2) {
  show(l1, l2);
  clearSince = millis();
  setState(WAIT_REMOVE);
}

// Bottle already dropped in: close the gate, show a message, go back to idle
void finishCycle(const char* l1, const char* l2) {
  moveGate(SERVO_CLOSED);
  show(l1, l2);
  delay(MESSAGE_MS);
  showIdle();
  setState(IDLE);
}

// ---------- Setup ----------
void setup() {
  Serial.begin(9600);

  pinMode(PIN_INDUCTIVE, INPUT_PULLUP);
  pinMode(PIN_CAPACITIVE, INPUT_PULLUP);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LEVEL, INPUT);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  // Set the relay to OFF *before* making the pin an output (no startup click)
  digitalWrite(PIN_RELAY, RELAY_ACTIVE_LOW ? HIGH : LOW);
  pinMode(PIN_RELAY, OUTPUT);
  relay(false);

  // Servo is not attached at startup, so it stays unpowered until moveGate()

  lcd.init();
  lcd.backlight();
  showIdle();
}

// ---------- Main loop ----------
void loop() {
  switch (state) {

    case IDLE:
      if (!tankHasWater()) {
        if (!tankEmptyShown) {
          show("Out of water", "Refill tank");
          tankEmptyShown = true;
        }
        break;                              // don't accept bottles while empty
      }
      if (tankEmptyShown) {
        showIdle();
        tankEmptyShown = false;
      }
      if (objectPresent()) {
        show("Checking item...", "Please wait");
        sawMetal = false;
        sawCap = false;
        setState(SETTLING);
      }
      break;

    case SETTLING:
      // Sample the proximity sensors the whole time (they can flicker)
      if (inductiveHit())  sawMetal = true;
      if (capacitiveHit()) sawCap = true;

      if (!objectPresent()) {               // item pulled away early
        showIdle();
        setState(IDLE);
      } else if (millis() - stateStart >= SETTLE_MS) {
        Serial.print("metal="); Serial.print(sawMetal);
        Serial.print(" cap=");  Serial.println(sawCap);

        if (sawMetal) {                     // CAN: move aside
          show("Can detected", "Not accepted");
          rejectItem();
          waitForRemoval("Can rejected", "");
        }
        else if (sawCap) {                  // BOTTLE: drops in
          show("Bottle accepted", "");
          moveGate(SERVO_ACCEPT);
          show("Bottle received!", "Press button");
          setState(CONFIRM);
        }
        else {                              // UNKNOWN: same as can
          show("Unknown item", "Not accepted");
          rejectItem();
          waitForRemoval("Item rejected", "");
        }
      }
      break;

    case CONFIRM:
      if (digitalRead(PIN_BUTTON) == LOW) {
        delay(30);                          // debounce
        if (digitalRead(PIN_BUTTON) == LOW) {
          if (!tankHasWater()) {
            finishCycle("Tank empty", "Sorry!");
          } else {
            show("Dispensing...", "Please wait");
            relay(true);
            setState(DISPENSING);
          }
        }
      } else if (millis() - stateStart > CONFIRM_TIMEOUT_MS) {
        finishCycle("Timed out", "");
      }
      break;

    case DISPENSING:
      if (!tankHasWater()) {                // tank ran dry: protect the pump
        relay(false);
        finishCycle("Tank ran empty", "Sorry!");
      } else if (millis() - stateStart >= DISPENSE_MS) {
        relay(false);
        finishCycle("Done!", "Thank you");
      }
      break;

    case WAIT_REMOVE:
      // Only used after a reject. Wait for the sensor to see nothing.
      if (objectPresent()) {
        clearSince = millis();
        if (millis() - stateStart >= RETRY_MS) {   // still there: push again
          rejectItem();
          stateStart = millis();
        }
      } else if (millis() - clearSince >= CLEAR_MS) {
        showIdle();
        setState(IDLE);
      }
      break;
  }

  delay(30);   // keeps ultrasonic pings from interfering with each other
}
