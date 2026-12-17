/*
 * ToF doctor for the Artemis rover (ESP32 dev board + VL53L0X / TOF200C).
 *
 * Checks, in order:
 *   1. Are the SDA (IO21) and SCL (IO22) wires shorted to ground?
 *   2. Does anything pull the lines up (a powered sensor at the other end usually does)?
 *   3. Does a device answer on the I2C bus at 0x29 (the VL53L0X address)?
 *   4. If not: are SDA and SCL swapped? Are the wires on other columns?
 *   5. If it answers: is it really a VL53L0X (model ID 0xEE), and can it measure?
 * Then prints a verdict. Runs again every 15 s, or when you press Enter.
 * The motor pins are held LOW the whole time, so the wheels cannot move.
 */
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

const int SDA_PIN = 21, SCL_PIN = 22;
const uint8_t TOF_ADDR = 0x29;
const int MOTOR_PINS[] = {13, 14, 32, 33};
// pins to try if the sensor is not on 21/22 (motor pins and the camera's RX 16 are left alone)
const int TRY_PINS[] = {4, 5, 18, 19, 21, 22, 23, 25, 26, 27};

bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool startBus(int sda, int scl) {
  Wire.end();
  bool ok = Wire.begin(sda, scl, 100000);
  Wire.setTimeOut(20);
  return ok;
}

int scan(int sda, int scl, bool print) {
  startBus(sda, scl);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (probe(a)) {
      found++;
      if (print) Serial.printf("      device answers at 0x%02X%s\n", a, a == TOF_ADDR ? "  <- VL53L0X address" : "");
    }
  }
  return found;
}

// what a line does with no ESP32 pull-up: HIGH means something on the wire pulls it up
const char* lineState(int pin, bool &shorted, bool &pulledUp) {
  Wire.end();
  pinMode(pin, INPUT_PULLUP);
  delay(5);
  shorted = digitalRead(pin) == LOW;          // even with our pull-up it stays LOW
  pinMode(pin, INPUT_PULLDOWN);
  delay(5);
  pulledUp = digitalRead(pin) == HIGH;        // something outside pulls it HIGH
  pinMode(pin, INPUT);
  if (shorted) return "stuck LOW (shorted to GND, or plugged into a G pin)";
  if (pulledUp) return "pulled HIGH from outside (OK: normally the sensor's own resistors)";
  return "nothing pulls it up";
}

uint8_t readReg(uint8_t reg) {
  Wire.beginTransmission(TOF_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom((int)TOF_ADDR, 1) != 1) return 0;
  return Wire.read();
}

void runDoctor() {
  Serial.println("\n================ ToF doctor ================");

  // 1 + 2: the two wires
  Serial.println("[1] Checking the SDA (IO21) and SCL (IO22) wires");
  bool sdaShort, sdaUp, sclShort, sclUp;
  Serial.printf("      SDA IO21: %s\n", lineState(SDA_PIN, sdaShort, sdaUp));
  Serial.printf("      SCL IO22: %s\n", lineState(SCL_PIN, sclShort, sclUp));

  // 3: scan the bus on the documented pins
  Serial.println("[2] Looking for the sensor on SDA=IO21, SCL=IO22");
  int n = scan(SDA_PIN, SCL_PIN, true);
  bool atAddr = (startBus(SDA_PIN, SCL_PIN), probe(TOF_ADDR));
  if (n == 0) Serial.println("      nothing answers");

  bool swapped = false;
  int foundSda = -1, foundScl = -1;
  if (!atAddr) {
    // 4a: swapped?
    Serial.println("[3] Trying SDA and SCL the other way round");
    startBus(SCL_PIN, SDA_PIN);
    swapped = probe(TOF_ADDR);
    Serial.println(swapped ? "      the sensor answers when the pins are swapped" : "      no answer");
    // 4b: other columns?
    if (!swapped) {
      Serial.println("[4] Looking for the sensor on other columns");
      for (int a : TRY_PINS) for (int b : TRY_PINS) {
        if (a == b || (a == SDA_PIN && b == SCL_PIN)) continue;
        startBus(a, b);
        if (probe(TOF_ADDR)) { foundSda = a; foundScl = b; break; }
      }
      if (foundSda >= 0) Serial.printf("      the sensor answers with SDA on IO%d and SCL on IO%d\n", foundSda, foundScl);
      else Serial.println("      not found on any of IO4 5 18 19 21 22 23 25 26 27");
    }
  }

  // 5: identify and measure
  bool isVL = false, measures = false;
  if (atAddr) {
    startBus(SDA_PIN, SCL_PIN);
    uint8_t id = readReg(0xC0);
    isVL = (id == 0xEE);
    Serial.printf("[3] Model ID register: 0x%02X (a VL53L0X says 0xEE)\n", id);
    if (isVL) {
      VL53L0X tof;
      tof.setTimeout(300);
      if (!tof.init()) {
        Serial.println("[4] The sensor answers but refuses to start (init failed)");
      } else {
        Serial.println("[4] Five distance readings (hold your hand 10-30 cm in front):");
        int good = 0;
        for (int i = 0; i < 5; i++) {
          uint16_t mm = tof.readRangeSingleMillimeters();
          bool to = tof.timeoutOccurred();
          if (to) Serial.println("      timeout");
          else if (mm >= 8190) Serial.println("      out of range (nothing within ~1.2 m, or the lens is covered)");
          else { Serial.printf("      %u mm\n", mm); good++; }
          delay(200);
        }
        measures = good > 0;
      }
    }
  }

  // verdict
  Serial.println("---------------- Verdict ----------------");
  if (atAddr && isVL && measures) {
    Serial.println("The sensor and its wiring both WORK. If the rover still says 'ToF sensor NOT detected',");
    Serial.println("the problem is in the rover program, not the hardware: check it calls Wire.begin(21, 22).");
  } else if (atAddr && isVL) {
    Serial.println("Wiring is OK (the sensor answers), but it cannot measure.");
    Serial.println("Peel off any protective film on the sensor window and make sure nothing touches the lens.");
    Serial.println("If it still fails, the SENSOR itself is faulty: swap in another one.");
  } else if (atAddr) {
    Serial.println("Something answers at 0x29 but it is not a VL53L0X. Check which sensor is fitted.");
  } else if (swapped) {
    Serial.println("WIRING: SDA and SCL are swapped. Swap the two wires at the expansion board.");
  } else if (foundSda >= 0) {
    Serial.printf("WIRING: the wires are on the wrong columns. Move SDA from IO%d to IO21 and SCL from IO%d to IO22.\n", foundSda, foundScl);
  } else if (sdaShort || sclShort) {
    Serial.println("WIRING: a data wire is stuck at ground. It is probably on a G pin instead of an S pin, or touching metal.");
  } else if (n > 0) {
    Serial.println("Other devices answer, but not the sensor. Check the sensor's VIN and GND wires.");
  } else if (sdaUp != sclUp) {
    const char* bad = sdaUp ? "SCL" : "SDA";
    const char* good = sdaUp ? "SDA" : "SCL";
    int badPin = sdaUp ? SCL_PIN : SDA_PIN;
    Serial.printf("The sensor has POWER and its %s wire works, but its %s wire does not reach it.\n", good, bad);
    Serial.printf("WIRING: check the %s wire, from the sensor's %s pin to the blue (S) pin of column %d:\n", bad, bad, badPin);
    Serial.println("  1. Is it on the sensor's SDA/SCL pin, not INT or SHUT? Read the labels on the sensor board.");
    Serial.printf("  2. Is it on the blue S pin of column %d, not the red or black pin?\n", badPin);
    Serial.println("  3. Unplug the battery, multimeter on continuity (beep): probe both ends and wiggle the plugs.");
    Serial.println("     No beep, or a beep that cuts out: replace that jumper wire.");
  } else if (sdaUp && sclUp) {
    Serial.println("Both lines are pulled up, so the sensor seems powered and connected, but it does not answer.");
    Serial.println("Likely the SENSOR itself (or its XSHUT pin is being held low). Try another sensor.");
  } else {
    Serial.println("Nothing answers and nothing pulls the lines up. Most likely NO POWER or BROKEN WIRES:");
    Serial.println("  1. Multimeter on DC volts: red probe on the sensor's VIN pin, black on its GND pin.");
    Serial.println("     You should read about 3.3 V. 0 V means the VIN or GND wire is not connected.");
    Serial.println("  2. Multimeter on continuity (beep): check each wire end to end, sensor pin to board pin.");
    Serial.println("  3. If power is fine and every wire beeps, the SENSOR itself is faulty.");
  }
  Serial.println("Press Enter to run again.");
}

void setup() {
  for (int p : MOTOR_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);
  delay(1500);
  runDoctor();
}

unsigned long last = 0;
void loop() {
  if (Serial.available()) { while (Serial.available()) Serial.read(); runDoctor(); last = millis(); }
  if (millis() - last > 15000) { runDoctor(); last = millis(); }
  delay(20);
}
