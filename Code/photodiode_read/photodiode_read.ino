// Read 5 photodiodes on an ESP32 and plot all readings (Serial Plotter).
//
// Wiring: each photodiode -> one ADC pin below.
//   PD1 = GPIO32   PD2 = GPIO33   PD3 = GPIO34   PD4 = GPIO35   PD5 = GPIO36
//
// Open: Tools -> Serial Plotter, set baud to 115200.
// You'll see 5 traces labeled PD1..PD5.
//
// Notes:
//  - These are all ADC1 pins (safe to use even with WiFi on).
//  - GPIO34, 35, 36 are input-only, no internal pull-up/down (fine for analog).
//  - ESP32 ADC is 12-bit: raw range 0..4095, ~0..3.3V.

const int NUM_PD = 5;
const int pdPins[NUM_PD] = {32, 33, 34, 35, 36};

const int SAMPLES = 16;   // readings averaged per point (more = smoother/slower)

void setup() {
  Serial.begin(115200);
  delay(200);

  analogReadResolution(12);              // 0..4095
  for (int i = 0; i < NUM_PD; i++) {
    analogSetPinAttenuation(pdPins[i], ADC_11db);  // full ~0..3.3V range
  }
}

void loop() {
  // Print labels so the Serial Plotter names each trace PD1..PD5.
  for (int i = 0; i < NUM_PD; i++) {
    long sum = 0;
    for (int s = 0; s < SAMPLES; s++) {
      sum += analogRead(pdPins[i]);
    }
    int avg = sum / SAMPLES;

    Serial.printf("PD%d:%d", i + 1, avg);
    if (i < NUM_PD - 1) Serial.print('\t');
  }
  Serial.println();

  delay(50);  // ~20 points/sec
}
