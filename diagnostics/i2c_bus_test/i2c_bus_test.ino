// ESP32-S2: scan the robot's I2C bus without sending any payload bytes.
#include <Arduino.h>
#include <Wire.h>

constexpr int SDA_PIN = 1;
constexpr int SCL_PIN = 2;
constexpr int TOF_XSHUT_PIN = 15;
constexpr uint32_t BUS_HZ = 40000;

void scanBus() {
  if (!Wire.begin(SDA_PIN, SCL_PIN, BUS_HZ)) {
    Serial.println("I2C initialization failed.");
    return;
  }
  Wire.setTimeOut(10);
  const int sda = digitalRead(SDA_PIN);
  const int scl = digitalRead(SCL_PIN);
  Serial.printf("\nSDA GPIO%d=%d, SCL GPIO%d=%d. Scanning at %lu Hz.\n",
                SDA_PIN, sda, SCL_PIN, scl, (unsigned long)BUS_HZ);
  if (!sda || !scl) {
    Serial.println("Bus is not idle. Check wiring, common ground and pull-ups to 3.3 V.");
    return;
  }

  unsigned found = 0;
  for (uint8_t address = 0x08; address <= 0x77; ++address) {
    Wire.beginTransmission(address);
    const uint8_t error = Wire.endTransmission(true);
    if (error == 2) continue;  // No address acknowledgement.
    if (error != 0) {
      Serial.printf("Scan incomplete at 0x%02X: Wire error %u.\n", unsigned(address), unsigned(error));
      return;
    }
    ++found;
    Serial.printf("ACK 0x%02X", unsigned(address));
    if (address == 0x28) Serial.print(" (expected TopHat address)");
    if (address == 0x29) Serial.print(" (default VL53L0X address)");
    Serial.println();
  }
  Serial.printf("Scan complete: %u responding address(es).\n", found);
}

void testTofXshut() {
  digitalWrite(TOF_XSHUT_PIN, LOW);
  delay(10);
  Serial.println("1/2: XSHUT low (ToF off).");
  scanBus();

  // Open-drain HIGH releases XSHUT to the carrier's own pull-up.
  digitalWrite(TOF_XSHUT_PIN, HIGH);
  delay(10);
  Serial.println("2/2: XSHUT released (ToF awake).");
  scanBus();
}

void setup() {
  Serial.begin(115200);
  pinMode(TOF_XSHUT_PIN, OUTPUT_OPEN_DRAIN);
  delay(500);
  Serial.println("GPIO15 XSHUT test. Send x to repeat both scans, or s to scan once.");
  testTofXshut();
}

void loop() {
  if (Serial.available()) {
    const int command = Serial.read();
    if (command == 's' || command == 'S') scanBus();
    if (command == 'x' || command == 'X') testTofXshut();
  }
  delay(1);
}
