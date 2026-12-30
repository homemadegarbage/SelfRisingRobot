# robo03

An Arduino sketch that controls a 2-DOF robot with an M5Atom and performs getup motions using a trained policy.

## Files

- `robo03/robo03.ino` - Control sketch for M5Atom
- `robo03/policy_network.h` - Trained policy converted to a C header file

Because `policy_network.h` is included by `robo03.ino`, be sure to keep it in the same `robo03` folder.

## Required Libraries

Install the following via the Arduino IDE Library Manager or similar:

- M5Atom
- Kalman
- ESP32Servo

The ESP32 board support package is also required.

## Upload

Open `robo03/robo03.ino` in the Arduino IDE, build for M5Atom, and upload it.

## Wi-Fi Control

On startup, the M5Atom creates a Wi-Fi access point.

- SSID: `robo1`
- Password: `password`
- URL: `http://192.168.42.1`

By accessing it from a browser, you can manually adjust the servos, start/stop the getup motion, and toggle auto-getup ON/OFF.

## Button

You can also start the getup motion using the button on the M5Atom itself.

Pressing the button while getting up stops the getup motion and returns to manual mode.

## Notes

- Servo 1 is expected to be connected to GPIO 26, and servo 2 to GPIO 32.
- Servo offsets and pulse widths can be adjusted from the web UI and are saved to Preferences.
- `policy_network.h` is a generated policy network. Replace this file if you want to use a different training result.
