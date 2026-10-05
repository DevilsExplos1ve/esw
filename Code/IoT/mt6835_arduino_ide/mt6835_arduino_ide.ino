/*
 * Standalone MT6835 angle/CRC test for Arduino IDE + ESP32.
 * SPI transaction and CRC routines adapted from SimpleFOC Arduino-FOC-drivers
 * (MIT license); attribution and license are in NOTICE.md.
 */

#include <Arduino.h>
#include <SPI.h>

// VSPI defaults for a classic ESP32 DevKit. Change these for other ESP32 boards.
constexpr int PIN_SCK = 18;
constexpr int PIN_MISO = 19;
constexpr int PIN_MOSI = 23;
constexpr int PIN_CS = 32;

constexpr uint32_t MT6835_COUNTS_PER_REV = 1UL << 21;
constexpr uint8_t MT6835_OP_ANGLE = 0x0A;
constexpr uint8_t MT6835_REG_ANGLE1 = 0x03;
constexpr uint8_t STATUS_OVERSPEED = 0x01;
constexpr uint8_t STATUS_WEAK_FIELD = 0x02;
constexpr uint8_t STATUS_UNDERVOLTAGE = 0x04;

SPISettings mt6835SpiSettings(1000000, MSBFIRST, SPI_MODE3);

struct EncoderSample {
  uint32_t rawAngle;
  uint8_t status;
  uint8_t receivedCrc;
  uint8_t calculatedCrc;
};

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

EncoderSample readEncoder() {
  // MT6835 angle operation is a 48-bit transaction: command, address,
  // dummy byte, then 21 angle bits + 3 status bits + CRC.
  uint8_t frame[6] = {
      static_cast<uint8_t>(MT6835_OP_ANGLE << 4), MT6835_REG_ANGLE1,
      0, 0, 0, 0};

  SPI.beginTransaction(mt6835SpiSettings);
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(frame, sizeof(frame));
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();

  EncoderSample sample;
  sample.rawAngle = (static_cast<uint32_t>(frame[2]) << 13) |
                    (static_cast<uint32_t>(frame[3]) << 5) |
                    (static_cast<uint32_t>(frame[4]) >> 3);
  sample.status = frame[4] & 0x07;
  sample.receivedCrc = frame[5];
  sample.calculatedCrc = calculateAngleCrc(sample.rawAngle, sample.status);
  return sample;
}

void printStatus(uint8_t status) {
  if (status == 0) {
    Serial.print(F("OK"));
    return;
  }

  bool needsSeparator = false;
  if (status & STATUS_OVERSPEED) {
    Serial.print(F("OVERSPEED"));
    needsSeparator = true;
  }
  if (status & STATUS_WEAK_FIELD) {
    if (needsSeparator) Serial.print('|');
    Serial.print(F("WEAK_FIELD"));
    needsSeparator = true;
  }
  if (status & STATUS_UNDERVOLTAGE) {
    if (needsSeparator) Serial.print('|');
    Serial.print(F("UNDERVOLTAGE"));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  Serial.println();
  Serial.println(F("MT6835 ESP32 SPI test — SPI mode 3, 1 MHz"));
  Serial.println(F("Rotate the magnet slowly; values should change smoothly."));
}

void loop() {
  const EncoderSample sample = readEncoder();
  const float degrees = 360.0f * sample.rawAngle / MT6835_COUNTS_PER_REV;
  const bool crcOk = sample.receivedCrc == sample.calculatedCrc;

  Serial.print(F("raw="));
  Serial.print(sample.rawAngle);
  Serial.print(F("  angle="));
  Serial.print(degrees, 3);
  Serial.print(F(" deg  CRC="));
  Serial.print(crcOk ? F("OK") : F("BAD"));
  Serial.print(F(" (rx=0x"));
  Serial.print(sample.receivedCrc, HEX);
  Serial.print(F(", calc=0x"));
  Serial.print(sample.calculatedCrc, HEX);
  Serial.print(F(")  status="));
  printStatus(sample.status);
  Serial.println();

  delay(100);
}
