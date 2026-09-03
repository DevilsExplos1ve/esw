# ESP32 and TB6600 Setup

These Arduino sketches port the TB6600 examples from the referenced Arduino
tutorial to an ESP32 development board.

## Hardware

- ESP32 development board
- TB6600 stepper motor driver
- Two-phase bipolar stepper motor
- Motor power supply suitable for the motor and driver (typically 12-36 V)
- Jumper wires
- A 3.3 V-to-5 V logic interface if the particular TB6600 module does not
  reliably recognize the ESP32's 3.3 V outputs

## Wiring

The examples use common-cathode control wiring and leave the driver permanently
enabled.

| ESP32 | TB6600 |
| --- | --- |
| GPIO 26 | PUL+ |
| GPIO 25 | DIR+ |
| GND | PUL- and DIR- |
| Not connected | ENA+ and ENA- |

Connect the stepper motor's first coil to `A+` and `A-`, and its second coil to
`B+` and `B-`. Connect the external motor supply to the TB6600 `DC+` and `DC-`
terminals. Do not power the motor from the ESP32.

Some TB6600 modules require a 5 V control signal. If the driver does not respond
to the direct connections above, place a suitable logic-level converter or
transistor driver between the ESP32 and the TB6600 inputs.

## Driver Configuration

1. Disconnect motor power before changing wiring or DIP switches.
2. Set the TB6600 current limit no higher than the motor's rated phase current.
3. Set the microstep DIP switches. The sketches default to 1/8 microstepping.
4. Use the switch table printed on the driver because TB6600 clone settings can
   differ.
5. Update `MICROSTEPS` in each applicable sketch if the DIP setting changes.

For a standard 1.8-degree, 200-full-step motor, the expected pulse counts are:

| Microstep setting | Pulses per revolution |
| --- | ---: |
| Full step | 200 |
| 1/2 | 400 |
| 1/4 | 800 |
| 1/8 | 1600 |
| 1/16 | 3200 |
| 1/32 | 6400 |

## Arduino IDE Setup

1. Install Arduino IDE 2.x.
2. Open Boards Manager and install `esp32 by Espressif Systems`.
3. Select the installed ESP32 board and its serial port.
4. Open one of the `.ino` files in its same-named sketch directory.
5. For `accelerated_motion`, install `AccelStepper by Mike McCauley` from
   Library Manager. The other examples require no additional libraries.
6. Compile and upload the sketch.
7. Apply motor power only after checking every connection.

## Examples

- `continuous_rotation`: rotates continuously at a fixed pulse rate.
- `revolution_control`: demonstrates direction, speed, and revolution count.
- `accelerated_motion`: moves five revolutions in each direction with controlled
  acceleration and deceleration.

## Adjustments

- Reverse the motor by swapping the direction levels in code or swapping one
  motor coil's two wires.
- Increase a sketch's pulse delay to reduce speed.
- Start at a low speed and acceleration. A stepper motor can stall when it is
  commanded to start immediately at an excessive speed.

## Troubleshooting

- Vibration without rotation usually means the two motor coil pairs are wired
  incorrectly.
- Missed steps indicate excessive speed or acceleration, insufficient current,
  excessive load, or unsuitable supply voltage.
- Excessive motor heat indicates that the driver's current limit is too high.
- No motion can indicate missing common ground or incompatible 3.3 V control
  levels.
- Never connect or disconnect motor wires while the TB6600 is powered.

## References

- [TB6600 Stepper Motor Driver with Arduino Tutorial](https://www.makerguides.com/tb6600-stepper-motor-driver-arduino-tutorial/)
- [ESP32 and TB6600 Stepper Motor Driver](https://www.makerguides.com/esp32-and-tb6600-stepper-motor-driver/)
