#include <SPI.h>
#include <TMCStepper.h>
// This code just runs the motor with TMC5160. Nothing else. 
// The purpose of this code is to work as a simple test for both  the stepper motor and the driver TMC5160. 
// Define TMC5160 Pins for ESP32
#define EN_PIN      4   
#define CS_PIN      5   
#define STEP_PIN    2   
#define DIR_PIN     15 
#define MOSI_PIN    23
#define MISO_PIN    19
#define SCK_PIN     18

// Sense resistor value (check your specific TMC5160 board, usually 0.075)
#define R_SENSE 0.075f  

// Motor Parameters
int step_count = 20000;       // Number of steps per move
int step_delay_us = 30;       // Step pulse delay (lower = faster)
bool move_forward = true;     // Initial movement direction

// Initialize TMC5160
TMC5160Stepper driver(CS_PIN, R_SENSE, MOSI_PIN, MISO_PIN, SCK_PIN);

void setup() {
    Serial.begin(115200);
    while(!Serial);
    delay(500);

    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, CS_PIN);

    // Configure Pins
    pinMode(EN_PIN, OUTPUT);
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    pinMode(CS_PIN, OUTPUT);
    
    digitalWrite(CS_PIN, HIGH);  // Deselect SPI device
    digitalWrite(EN_PIN, LOW);   // Enable the driver (LOW = enabled)
    digitalWrite(DIR_PIN, move_forward ? HIGH : LOW); 

    // Initialize TMC5160 Driver configuration over SPI
    driver.begin();
    driver.toff(4);
    driver.blank_time(24);
    driver.en_pwm_mode(0);
    driver.pwm_autoscale(1);
    driver.rms_current(800);  // Set motor current to 800mA
    driver.microsteps(16);    // Set microsteps to 16
    driver.intpol(true);      // Enable 256 microstep interpolation

    Serial.println("TMC5160 Initialized. Starting motor test...");
}

void loop() {
    Serial.println(move_forward ? "Moving FORWARD" : "Moving BACKWARD");

    // Send step pulses to move the motor
    for (int i = 0; i < step_count; i++) {
        digitalWrite(STEP_PIN, HIGH);
        delayMicroseconds(step_delay_us);
        digitalWrite(STEP_PIN, LOW);
        delayMicroseconds(step_delay_us);
    }

    // Pause, then switch direction
    delay(1000);
    move_forward = !move_forward;
    digitalWrite(DIR_PIN, move_forward ? HIGH : LOW);
}