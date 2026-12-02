// Read ONE photodiode on an ESP32 and report a light status.
//
// Wiring (reverse-bias / photoconductive mode), resistor = potentiometer:
//   3.3V -> (-)cathode -> diode -> (+)anode -> [this pin] + POT -> GND
//
// Turning the pot changes sensitivity:
//   - too much resistance (or too bright) -> reading pins near 4095 -> OVERSATURATED
//   - too little resistance (or too dark)  -> reading sits near 0    -> UNDERSATURATED
// Tune the pot until a dark reading is low and a lit reading is clearly higher.
//
// Open Tools -> Serial Monitor, baud 115200.

const int PD_PIN = 32;    // GPIO32, ADC1; use 33/34/35/36/39 for others
const int SAMPLES = 16;   // reads averaged per point (more = smoother/slower)

// Thresholds on the 12-bit raw value (0..4095). Adjust to taste.
const int SAT_HIGH   = 4000;  // at/above this = OVERSATURATED (ADC pinned high)
const int SAT_LOW    = 40;    // at/below this = UNDERSATURATED (ADC pinned low)
const int LIGHT_TRIP = 800;   // above this (but not saturated) = light detected

void setup() {
  Serial.begin(115200);
  delay(200);

  analogReadResolution(12);                  // 0..4095
  analogSetPinAttenuation(PD_PIN, ADC_11db); // full ~0..3.3V range
}

void loop() {
  long sum = 0;
  for (int s = 0; s < SAMPLES; s++) {
    sum += analogRead(PD_PIN);
  }
  int avg = sum / SAMPLES;

  const char* status;
  if (avg >= SAT_HIGH)      status = "OVERSATURATED";
  else if (avg <= SAT_LOW)  status = "UNDERSATURATED";
  else if (avg >= LIGHT_TRIP) status = "HIGH (light detected)";
  else                      status = "LOW (no light)";

  Serial.printf("raw=%4d  ->  %s\n", avg, status);

  delay(100);  // ~10 readings/sec
}
