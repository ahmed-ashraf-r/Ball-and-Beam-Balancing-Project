# Ball and Beam Balancing Robot

[![GitHub](https://img.shields.io/badge/GitHub-Repository-181717?style=for-the-badge&logo=github&logoColor=white)](https://github.com/ahmed-ashraf-r/Ball-and-Beam-Balancing-Project)
[![SolidWorks](https://img.shields.io/badge/SOLIDWORKS-2022%20%7C%202024-red?style=for-the-badge&logo=dassaultsystemes&logoColor=white)](https://www.solidworks.com/)
[![MATLAB](https://img.shields.io/badge/MATLAB-R2022-orange?style=for-the-badge&logo=mathworks&logoColor=white)](https://www.mathworks.com/products/matlab.html)
[![Arduino IDE](https://img.shields.io/badge/Arduino-IDE-00979D?style=for-the-badge&logo=arduino&logoColor=white)](https://www.arduino.cc/en/software)
[![Project Demo](https://img.shields.io/badge/YouTube-Project_Demo-red?style=for-the-badge&logo=youtube&logoColor=white)](https://youtu.be/5oOUp6fp9O8)

<p align="center">
  <img src="Images/Over_veiw.png" width="900" alt="Ball and Beam Robot CAD overview">
</p>

<p align="center">
  An Arduino-based ball and beam system using ultrasonic position feedback, a servo-driven four-bar linkage, and PID/PD control.
</p>

---

## Project Demo

<p align="center">
  <a href="https://youtu.be/5oOUp6fp9O8">
    <img src="https://img.youtube.com/vi/5oOUp6fp9O8/hqdefault.jpg" width="720" alt="Watch the Ball and Beam project demo on YouTube">
  </a>
  <br>
  <a href="https://youtu.be/5oOUp6fp9O8">Watch the project video on YouTube</a>
</p>

---

## Overview

The goal is to keep the ball at a selected position on the beam. The **HC-SR04** measures the ball position, the **Arduino Nano** runs the controller, and the **MG996R servo** moves the beam through a four-bar linkage. A potentiometer sets the target, and the 16×2 I2C LCD displays the target and measured position.

## PID Control Block Diagram

```mermaid
flowchart LR
    SP[Potentiometer<br/>Setpoint] --> SUM((Σ))
    SUM --> ERR[Position Error]
    PID[PID Controller<br/>Arduino Nano]
    ERR --> PID
    PID --> SERVO[MG996R Servo]
    SERVO --> LINK[Four-Bar Linkage]
    LINK --> PLANT[Beam and Ball]
    PLANT --> SENSOR[HC-SR04]
    SENSOR --> POS[Measured Position]
    POS -->|Negative Feedback| SUM
    SP --> LCD[16×2 I2C LCD]
    POS --> LCD
```

## Hardware

| Component        | Purpose                                  |
| ---------------- | ---------------------------------------- |
| Arduino Nano     | Reads the sensor and runs the controller |
| HC-SR04          | Measures ball position                   |
| MG996R servo     | Moves the beam mechanism                 |
| Four-bar linkage | Transfers servo motion to the beam       |
| Potentiometer    | Sets the target position                 |
| 16×2 I2C LCD     | Displays target and current position     |

## Repository Structure

```text
Ball-and-Beam-Balancing-Project/
├── 0-OverVeiw and BOM/
├── 1-mechanism checking/
├── 2-Mechanical design and manufacturing files/
├── 3-Hardware Connections/
├── 4-matlab/
├── 5-Frimware/
├── Images/
│   └── Over_veiw.png
├── Ball and beam report.pdf
└── README.md
```

## Software

| Software          | Version / Use                       | Official Link                                              |
| ----------------- | ----------------------------------- | ---------------------------------------------------------- |
| SOLIDWORKS        | 2022 and 2024 CAD files             | [SOLIDWORKS](https://www.solidworks.com/)                  |
| MATLAB / Simulink | R2022 models and simulation results | [MATLAB](https://www.mathworks.com/products/matlab.html)   |
| Arduino IDE       | Open and upload `.ino` firmware     | [Download Arduino IDE](https://www.arduino.cc/en/software) |

## How to Use

1. **Mechanical design:** Open the assembly from `2-Mechanical design and manufacturing files/` using the matching SolidWorks version. Keep part files in their original folders so assembly references remain valid.
2. **Manufacturing:** Use the STL files for 3D printing and DXF files for drawings.
3. **Connections:** Follow the wiring references in `3-Hardware Connections/`. Power the servo separately and connect the servo supply ground to Arduino GND.
4. **Firmware:** Open the required `.ino` file from `5-Frimware/` in Arduino IDE. Select **Arduino Nano**, choose the correct port, and upload.
5. **MATLAB:** Open the models and scripts in `4-matlab/` using MATLAB/Simulink R2022. The folder contains the project files and their results.
6. **Testing:** Set the target with the potentiometer, check the sensor and LCD readings, then test the PID/PD control response.

---

<p align="center">
  <b>Developed by Ahmed Ashraf</b><br>
  <a href="https://github.com/ahmed-ashraf-r">GitHub</a> ·
  <a href="https://www.linkedin.com/in/ahmed-ashraf-778a192b1/">LinkedIn</a>
</p>
