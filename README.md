# Ball and Beam Balancing Robot

A ball-and-beam system controlled by an Arduino Nano. An HC-SR04 measures the ball position, and an MG996R servo moves the beam through a four-bar linkage.

## Project Files

- `Frimware/` — Sensor, LCD and servo tests; PID/PD controller sketches.
- `Hardware Connections/` — Wiring and Tinkercad/Wokwi references.
- `Mechanical design and manufacturing files/` — SolidWorks parts and assemblies, STEP, DXF and STL files.
- `matlab/` — MATLAB/Simulink models and response plots.
- `mechanism checking/` — Mechanism check files and screenshots.
- `OverVeiw and BOM/` — Project overview and bill of materials.

## Development Steps

1. Test the sensor and filter its readings.
2. Test the LCD and servo.
3. Design and check the four-bar mechanism.
4. Model the system in MATLAB/Simulink.
5. Implement and test PID/PD ball-position control.

Open the relevant `.ino` sketch with Arduino IDE and the `.slx` model with MATLAB/Simulink.
