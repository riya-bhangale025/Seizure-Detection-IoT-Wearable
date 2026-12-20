# Seizure Detection IoT Wearable

### Design and Development of an IoT Wearable Prototype for Motion-Based Seizure-Like Event Detection and Emergency Alerts

An ESP32-based IoT wearable prototype designed to monitor abnormal motion patterns and initiate emergency alerts using GPS and GSM communication.

## Project Overview

This project focuses on developing an IoT-based wearable prototype that detects sustained vigorous movements and provides an emergency alert mechanism.

The prototype uses an ESP32 microcontroller interfaced with motion sensors and communication modules. When the motion-based alert condition is triggered, the system activates local alerts through a buzzer and LED. A cancellation mechanism allows the user to stop the alert sequence. If the alert is not cancelled, the system can transmit an emergency SMS containing location information through GSM.

A separate manual SOS implementation allows the user to trigger an emergency alert using a push button.

## Objectives

- Develop a motion-monitoring system using an ESP32 microcontroller.
- Detect sustained vigorous movement using an accelerometer and gyroscope.
- Implement local emergency indicators using a buzzer and LED.
- Provide a manual SOS mechanism using a push button.
- Integrate GPS and GSM modules for location-based emergency messaging.
- Explore the potential integration of physiological monitoring and TinyML for future improvements.

## Hardware Components

| Component | Purpose |
|---|---|
| ESP32 DevKit V1 | Main microcontroller |
| MPU6050 | Accelerometer and gyroscope |
| MAX30102 | Heart rate and SpO2 monitoring exploration |
| SIM800L | GSM communication and SMS |
| NEO-6M GPS | Location acquisition |
| Buzzer | Audio alert |
| LED | Visual indication |
| Push Button | Alert cancellation and manual SOS |
| Li-Po Battery | Power supply |

## System Architecture

```text
       MPU6050 Sensor
             |
             v
       ESP32 Controller
             |
      Motion Monitoring
             |
      Alert Condition
             |
       Buzzer + LED
             |
     Cancellation Window
             |
       Not Cancelled
             |
        GPS Module
             |
        GSM Module
             |
      Emergency SMS
```

The manual SOS implementation provides an additional independent emergency-triggering mechanism.

## Implementations

### 1. Motion-Based Alert System

Source file: `Arduino_Code/Motion_Based_Alert_System.ino`

- Reads motion data from the MPU6050.
- Monitors vigorous movement conditions.
- Activates the buzzer and LED when the programmed alert condition is satisfied.
- Provides a cancellation window.
- Initiates the emergency messaging sequence if the alert is not cancelled.

### 2. Manual SOS Alert System

Source file: `Arduino_Code/Manual_SOS_Demo.ino`

- Allows manual emergency activation through a push button.
- Activates the emergency alert sequence.
- Demonstrates an alternative emergency-triggering mechanism.

## Software and Tools

- Arduino IDE
- Embedded C/C++
- ESP32 Development Environment
- Serial Monitor
- Sensor Interfacing
- UART and I2C Communication

## Testing and Results

The following prototype-level tests were performed:

- MPU6050 sensor interfacing and motion-data monitoring.
- Motion-based alert activation using vigorous movement.
- Buzzer and LED alert indication.
- Manual SOS button testing.
- GPS coordinate acquisition.
- GSM SMS transmission with a location link.

**Note:** The MAX30102 wrist-based measurement was not reliable during testing and is not considered a validated input to the implemented alert logic.

## Current Implementation Status

The repository contains the Arduino source code for the motion-based alert and manual SOS implementations.

TinyML-based seizure classification and verified on-device model inference are not claimed as completed implementations. They remain part of the proposed future development.

## Limitations

- Motion-based triggering is not equivalent to medically validated seizure detection.
- Vigorous movement may generate false alerts.
- Wrist-based physiological measurements require further improvement.
- GSM communication depends on network availability and compatible network infrastructure.
- The prototype requires further validation before any real-world emergency or medical application.

## Future Scope

- Implement and validate a TinyML-based motion classification model.
- Improve sensor placement and physiological signal acquisition.
- Reduce false-positive alerts through improved signal processing.
- Develop a compact and optimized PCB design.
- Improve battery management and power efficiency.
- Explore additional wireless communication technologies.

## Repository Structure

```text
Seizure-Detection-IoT-Wearable/
│
├── Arduino_Code/
│   ├── Motion_Based_Alert_System.ino
│   ├── Manual_SOS_Demo.ino
│   └── README.md
│
└── README.md
```

## Author

**Riya Bhangale**

B.Tech – Electronics and Telecommunication Engineering

Interests: Embedded Systems | Electronics | Hardware Testing | IoT

---

*This project is an academic engineering prototype developed for educational and research purposes. It is not a certified medical device.*
