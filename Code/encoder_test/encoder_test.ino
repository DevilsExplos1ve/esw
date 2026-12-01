#include <Arduino.h>
#include <SPI.h>

// ---------------- MT6835 magnetic encoder ----------------
// Minimal SPI read test: prints angle + status flags to Serial. No motor driver.
constexpr uint8_t ENC_CS_PIN = 22;
constexpr uint8_t SCK_PIN = 18;
constexpr uint8_t MISO_PIN = 19;
constexpr uint8_t MOSI_PIN = 23;

constexpr uint32_t ENC_SPI_HZ = 1000000;            // SPI mode 3, 1 MHz
constexpr uint32_t ENC_COUNTS_PER_REV = 1UL << 21;  // 21-bit absolute, 2097152 counts
constexpr uint8_t MT6835_OP_ANGLE = 0x0A;
constexpr uint8_t MT6835_REG_ANGLE1 = 0x03;

SPISettings encSpiSettings(ENC_SPI_HZ, MSBFIRST, SPI_MODE3);

struct EncRead {
  uint32_t raw;
  uint8_t status;  // bit0 overspeed, bit1 weak field, bit2 undervoltage
  bool crcOk;
  bool noSignal;
  uint8_t bytes[6];    // raw transaction bytes for debugging
  uint8_t crcCalc;     // CRC we computed over the angle/status bytes
};

// CRC-8 (poly 0x07), adapted from the SimpleFOC MT6835 driver (MIT license).
uint8_t crc8Update(uint8_t crc, uint8_t value) {
  crc ^= value;
  for (uint8_t bit = 0; bit < 8; ++bit) {
    crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                       : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

uint8_t calculateAngleCrc(uint32_t rawAngle, uint8_t status) {
  uint8_t crc = 0;
  crc = crc8Update(crc, static_cast<uint8_t>(rawAngle >> 13));
  crc = crc8Update(crc, static_cast<uint8_t>(rawAngle >> 5));
  crc = crc8Update(crc, static_cast<uint8_t>((rawAngle << 3) | (status & 0x07)));
  return crc;
}

EncRead readEncoder() {
  // Angle op is a 48-bit transaction: command, address, dummy, then
  // 21 angle bits + 3 status bits + CRC.
  uint8_t frame[6] = {
      static_cast<uint8_t>(MT6835_OP_ANGLE << 4), MT6835_REG_ANGLE1,
      0, 0, 0, 0};

  SPI.beginTransaction(encSpiSettings);
  digitalWrite(ENC_CS_PIN, LOW);
  SPI.transfer(frame, sizeof(frame));
  digitalWrite(ENC_CS_PIN, HIGH);
  SPI.endTransaction();

  EncRead r;
  r.raw = (static_cast<uint32_t>(frame[2]) << 13) |
          (static_cast<uint32_t>(frame[3]) << 5) |
          (static_cast<uint32_t>(frame[4]) >> 3);
  r.status = frame[4] & 0x07;
  r.crcCalc = calculateAngleCrc(r.raw, r.status);
  r.crcOk = frame[5] == r.crcCalc;
  memcpy(r.bytes, frame, sizeof(frame));

  // All bytes 0x00 or all 0xFF => encoder never drove the bus (wiring/power).
  const uint8_t orAll = frame[2] | frame[3] | frame[4] | frame[5];
  const uint8_t andAll = frame[2] & frame[3] & frame[4] & frame[5];
  r.noSignal = (orAll == 0x00) || (andAll == 0xFF);
  return r;
}

void setup() {
  Serial.begin(115200);
  delay(200);

  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, ENC_CS_PIN);
  pinMode(ENC_CS_PIN, OUTPUT);
  digitalWrite(ENC_CS_PIN, HIGH);  // deselect
  delay(10);

  Serial.println("MT6835 encoder test ready.");
}

void loop() {
  const EncRead r = readEncoder();

  if (r.noSignal) {
    Serial.println("NO DATA - check CSN/GPIO22, MISO/GPIO19, 3V3 and GND");
  } else if (!r.crcOk) {
    Serial.print("CRC BAD - check SCK/MOSI wiring and SPI mode 3  bytes=");
    for (uint8_t i = 0; i < 6; ++i) {
      if (r.bytes[i] < 0x10) Serial.print('0');
      Serial.print(r.bytes[i], HEX);
      Serial.print(' ');
    }
    Serial.print(" rxCrc=0x");
    Serial.print(r.bytes[5], HEX);
    Serial.print(" calcCrc=0x");
    Serial.println(r.crcCalc, HEX);
  } else {
    Serial.print("angle=");
    Serial.print(360.0 * r.raw / ENC_COUNTS_PER_REV, 3);
    Serial.print(" deg  raw=");
    Serial.print(r.raw);
    if (r.status & 0x01) Serial.print("  OVERSPEED");
    if (r.status & 0x02) Serial.print("  WEAK FIELD");
    if (r.status & 0x04) Serial.print("  UNDERVOLTAGE");
    Serial.println();
  }

  delay(200);
}
