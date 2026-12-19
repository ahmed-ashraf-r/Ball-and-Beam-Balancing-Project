# Ball and Beam Balancing Robot

An electromechanical ball-and-beam system designed to balance a ball at a desired position along a beam using distance feedback, a servo-driven linkage, and feedback control.

> **Repository:** `Ball-and-Beam-Balancing-Project`  
> **Visibility:** Private

## 1. Project Overview

The goal of this project is to design, model, build, and control a ball-and-beam balancing robot. The ball position is measured using an ultrasonic distance sensor. A microcontroller processes the measurement and commands a servo motor, which changes the beam inclination through a mechanical linkage. A feedback controller uses the position error to move the ball toward the setpoint and keep it balanced.

The project combines:

- Mechanical design and manufacturing.
- Electronics and sensor/actuator integration.
- Embedded firmware development.
- System modeling and control-system design.
- Simulation, testing, and experimental results.

## 2. System Architecture

The main feedback loop is:

1. **Setpoint:** Define the desired ball position.
2. **Measurement:** The HC-SR04 ultrasonic sensor measures the ball's position.
3. **Signal processing:** The firmware filters the sensor readings to reduce noise and unwanted fluctuations.
4. **Control:** The controller calculates the position error and determines the required control action.
5. **Actuation:** The MG996R servo moves the mechanism.
6. **Mechanical response:** The four-bar linkage changes the beam angle, causing the ball to move.
7. **Feedback:** The sensor measures the new position and the loop repeats.

```text
Desired Position
       |
       v
   Position Error <-------------------------------+
       |                                           |
       v                                           |
 Feedback Controller                               |
       |                                           |
       v                                           |
  Servo Command                                    |
       |                                           |
       v                                           |
 MG996R Servo                                      |
       |                                           |
       v                                           |
 Four-Bar Linkage                                  |
       |                                           |
       v                                           |
   Beam + Ball                                     |
       |                                           |
       v                                           |
 HC-SR04 Distance Sensor                           |
       |                                           |
       v                                           |
 Measurement Filtering ----------------------------+
```

## 3. Main Hardware

| Component | Role |
|---|---|
| Arduino Nano | Reads the sensor and executes the control firmware |
| HC-SR04 ultrasonic sensor | Measures the ball position |
| MG996R servo motor | Drives the mechanical mechanism |
| Four-bar linkage | Transfers servo motion to the beam |
| Ball and beam assembly | The physical system being controlled |
| Power and wiring components | Supply and connect the system |

Refer to **`OverVeiw and BOM/`** for the project bill of materials and overview material, and **`Hardware Connections/`** for wiring and simulation references.

## 4. Repository Structure

The repository is organized by project workstream:

```text
Ball-and-Beam-Balancing-Project/
|
|-- Frimware/
|   |-- 01_Ultrasonic_Filter_and_results/
|   |-- 02_Potentiometer_Filter_results/
|   |-- 03_LCD_Test/
|   |-- 04_Servo_Test/
|   |-- 05_Ball_and_Beam_PID/
|   `-- 06_PCB_Complete_test/
|
|-- Hardware Connections/
|
|-- Mechanical design and manufacturing files/
|   |-- Assembly and Parts/
|   |-- DXF_FILES/
|   |-- Images/
|   `-- STL_FILES/
|
|-- OverVeiw and BOM/
|
|-- matlab/
|   |-- classic control/
|   `-- more_detial_model/
|
`-- mechanism checking/
```

Folder names are shown as they currently appear in the repository.

## 5. Project Development Workflow

The work is divided into the following stages. The folders contain the corresponding firmware, design files, simulations, and test evidence.

### Stage 1 — Sensor measurement and filtering
- Test the ultrasonic sensor and inspect its readings.
- Evaluate filtering approaches and measurement stability.
- Record results and response behavior.

### Stage 2 — Input and display tests
- Test the potentiometer and its filtering where applicable.
- Verify the LCD wiring and display operation.

### Stage 3 — Servo characterization
- Test servo movement and its usable angular range.
- Check the servo response before integrating it with the mechanism.

### Stage 4 — Mechanical design
- Design the beam, ball, crank, and linkage components.
- Prepare the assembly and manufacturing files.
- Check the mechanism's motion and geometry.

### Stage 5 — Modeling and simulation
- Develop mathematical and control-system models in MATLAB/Simulink.
- Examine system response and controller behavior.
- Use simulation results to support controller refinement.

### Stage 6 — Controller implementation and integration
- Integrate the sensor, controller, servo, and mechanical assembly.
- Test the closed-loop ball-position response.
- Refine the controller and measurement processing based on experiments.

### Stage 7 — Complete system testing
- Test the assembled hardware and PCB where applicable.
- Record experimental results, screenshots, and videos.
- Compare observed behavior with the model and simulation.

## 6. Firmware

The Arduino sketches are stored in **`Frimware/`**.

To test or run a sketch:

1. Open the required `.ino` file in the Arduino IDE.
2. Select the correct board and processor/port settings for the connected Arduino.
3. Check the pin assignments and wiring against the hardware setup.
4. Upload the sketch.
5. Open Serial Monitor when the sketch uses serial output, and select the baud rate configured in that sketch.

The repository includes separate sketches for sensor filtering, potentiometer filtering, LCD testing, servo testing, PID/PD control, and PCB testing. Use the sketch corresponding to the experiment or system version you want to run.

## 7. MATLAB and Simulink

MATLAB and Simulink files are stored in **`matlab/`**.

- **`classic control/`** contains the classic-control model and related response results.
- **`more_detial_model/`** contains the more detailed model and related response results.

Open the relevant `.slx` file in MATLAB/Simulink to inspect or run the corresponding model. Review the plots and supporting files in the same folder when comparing simulation results.

## 8. Mechanical Design and Manufacturing

The **`Mechanical design and manufacturing files/`** folder contains the CAD and manufacturing assets, including:

- SolidWorks part and assembly files.
- STEP files.
- DXF/DWG drawing files.
- STL files for 3D printing.
- Images documenting the design.

Use the appropriate SolidWorks version and check part references before opening or moving an assembly. Keep related part files together so assembly references remain available.

## 9. Hardware Connections and Project Documentation

- **`Hardware Connections/`** contains connection references and simulation-related material.
- **`OverVeiw and BOM/`** contains the bill of materials, project overview material, and system-derivation graphics.
- **`mechanism checking/`** contains files and screenshots used to inspect the mechanism.

## 10. Results and Future Improvements

The repository includes experimental reports, response plots, screenshots, and design evidence alongside the relevant work folders.

Possible next steps as development continues:

- Consolidate the final wiring diagram and pin map.
- Document the final sensor calibration and filtering parameters.
- Record the final controller gains and control direction.
- Add a single repeatable test procedure with measured performance metrics.
- Add final demonstration videos and a summary of limitations.

## 11. Notes

- This repository is a working project archive; individual sketches and models may represent different experiments or development stages.
- Check the relevant folder and file before selecting a sketch or simulation for the final hardware.
- Update this README when the final integrated configuration, pin assignments, controller parameters, and test results are confirmed.

---

**Project:** Ball and Beam Balancing Robot  
**Repository:** `Ball-and-Beam-Balancing-Project`
