# Ball and Beam Balancing Robot

[![GitHub](https://img.shields.io/badge/GitHub-Repository-181717?style=for-the-badge&logo=github&logoColor=white)](https://github.com/ahmed-ashraf-r/Ball-and-Beam-Balancing-Project)
[![SolidWorks](https://img.shields.io/badge/SOLIDWORKS-2022%20%7C%202024-red?style=for-the-badge&logo=dassaultsystemes&logoColor=white)](https://www.solidworks.com/)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2022-orange?style=for-the-badge&logo=mathworks&logoColor=white)](https://www.mathworks.com/products/matlab.html)
[![Arduino IDE](https://img.shields.io/badge/Arduino-IDE-00979D?style=for-the-badge&logo=arduino&logoColor=white)](https://www.arduino.cc/en/software)

<p align="center">
  <img src="OverVeiw%20and%20BOM/Project_overveiw.jpeg" width="850" alt="Ball and Beam project overview">
</p>

<p align="center">
  An Arduino-based ball and beam system using ultrasonic position feedback, a servo-driven four-bar linkage, and PID/PD control.
</p>

---

## Table of Contents

- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Hardware](#hardware)
- [Repository Structure](#repository-structure)
- [Software](#software)
- [Build and Run](#build-and-run)

---

## Overview

The system balances a ball at a target position along a beam. An **HC-SR04** measures the ball position, an **Arduino Nano** processes the feedback, and an **MG996R servo** moves the beam through a four-bar linkage.

A potentiometer sets the target position, while a 16×2 I2C LCD displays the target and measured position.

## System Architecture

```mermaid
flowchart TD
    P[Potentiometer<br/>Target Position] --> C[Arduino Nano<br/>PID / PD Control]
    U[HC-SR04<br/>Ball Position] --> C
    C --> S[MG996R Servo]
    S --> L[Four-Bar Linkage]
    L --> B[Beam and Ball]
    B --> U
    C --> D[16x2 I2C LCD<br/>Target and Current Position]
```

## Hardware

| Component        | Function                              |
| ---------------- | ------------------------------------- |
| Arduino Nano     | Main controller                       |
| HC-SR04          | Ball position measurement             |
| MG996R Servo     | Beam actuation                        |
| Four-bar linkage | Transfers servo motion to the beam    |
| Potentiometer    | Target position adjustment            |
| 16×2 I2C LCD     | Displays target and measured position |

## Repository Structure

```text
Ball-and-Beam-Balancing-Project/
├── Frimware/                             # Arduino sketches and tests
├── Hardware Connections/                # Wiring and simulation references
├── Mechanical design and manufacturing files/
│   ├── Assembly and Parts/
│   │   ├── Solidworks 2022 verison/
│   │   └── Solidworks 2024 version/
│   ├── DXF_FILES/
│   ├── Images/
│   └── STL_FILES/
├── matlab/
│   ├── classic control/
│   └── more_detial_model/
├── mechanism checking/                   # Mechanism checks
└── OverVeiw and BOM/                     # Overview and bill of materials
```

## Software

| Software          | Version / Use                   | Link                                                     |
| ----------------- | ------------------------------- | -------------------------------------------------------- |
| SOLIDWORKS        | 2022 and 2024 CAD files         | [Official website](https://www.solidworks.com/)          |
| MATLAB / Simulink | R2022 models and simulations    | [MATLAB](https://www.mathworks.com/products/matlab.html) |
| Arduino IDE       | Open and upload `.ino` firmware | [Download](https://www.arduino.cc/en/software)           |

## Build and Run

1. **Mechanical design:** Open the CAD files in the matching SolidWorks version. Keep the assembly and its referenced parts in their original folders.
2. **Manufacturing:** Use the files in `STL_FILES/` for 3D printing and `DXF_FILES/` for drawing/manufacturing work.
3. **Wiring:** Follow the diagrams and simulation references in `Hardware Connections/`. Power the servo separately and connect the servo supply ground to Arduino ground.
4. **Firmware:** Open the required `.ino` sketch from `Frimware/` in Arduino IDE. Select **Arduino Nano**, choose the connected port, check the pin definitions in the sketch, and upload.
5. **Simulation:** Open the `.slx` files in `matlab/` with MATLAB/Simulink R2022.
6. **Testing:** Adjust the target using the potentiometer, check the sensor and LCD readings, then test the ball-position controller.

---

<p align="center">
  <b>Developed by Ahmed Ashraf</b><br>
  <a href="https://github.com/ahmed-ashraf-r">GitHub</a> ·
  <a href="https://www.linkedin.com/in/ahmed-ashraf-778a192b1/">LinkedIn</a>
</p>
