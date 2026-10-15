# Hardware Code

This directory contains firmware and other code that directly controls project
hardware.

The current ESP32 and TB6600 implementation is in
[`esp32_tb6600`](esp32_tb6600/). Follow its [`setup.md`](esp32_tb6600/setup.md)
guide before connecting or powering the motor driver.

For new code make a new folder with the code. the folder should have an .ino file and then a data folder with the html file in the correct format. 

Don't mess with old verified code. 
