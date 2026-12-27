# TECHNICAL PROJECT DOCUMENTATION

# THREE-PHASE MOTOR MONITORING AND PROTECTION SYSTEM USING ESP32

## 1. INTRODUCTION

Three-phase induction motors are widely used in industrial applications because of their reliability, efficiency and ability to operate under different loading conditions. However, their operation can be affected by electrical and thermal abnormalities, which may result in reduced performance, insulation deterioration and motor failure.

Conventional motor protection systems often rely on individual protective devices that may not provide comprehensive real-time monitoring of electrical and thermal operating parameters.

This project focuses on the design and implementation of an ESP32-based three-phase motor monitoring and protection system. The system monitors voltage, current and temperature parameters while providing local and wireless access to operating information.

The project combines Proteus simulation and physical hardware implementation. The ESP32 WROOM32 microcontroller processes the sensor signals, estimates rotor temperature using a Lumped Parameter Thermal Network (LPTN) model and implements protective control functions.

An offline web dashboard hosted by the ESP32 provides monitoring capabilities through its built-in Wi-Fi access point without requiring an internet connection.

## 2. PROBLEM STATEMENT

Three-phase induction motors are susceptible to electrical and thermal operating abnormalities. Prolonged operation under abnormal conditions can result in overheating, insulation damage and premature equipment failure.

The absence of accessible real-time monitoring information can make it difficult to identify developing faults before they cause significant damage.

There is therefore a need for an integrated monitoring system capable of acquiring electrical and thermal information, processing the measurements and providing timely fault notifications and protective control.

This project addresses this need through the development of an ESP32-based monitoring and protection system.

## 3. AIM OF THE PROJECT

To design and implement a three-phase motor monitoring and protection system capable of monitoring electrical and thermal operating parameters, displaying real-time information and initiating protective action under abnormal operating conditions.

## 4. SPECIFIC OBJECTIVES

1. To design a system for monitoring the voltage and current parameters of a three-phase electrical supply.
2. To implement stator temperature monitoring using temperature sensors.
3. To estimate rotor temperature using a Lumped Parameter Thermal Network (LPTN) model.
4. To develop a standalone ESP32 Wi-Fi access point with an offline web monitoring dashboard.
5. To implement protective mechanisms for abnormal operating conditions using a relay and alarm system.
6. To simulate and evaluate the proposed system using Proteus and physical hardware implementation.

## 5. SYSTEM DESCRIPTION

The proposed system consists of sensing, processing, display, communication and protection sections.

The sensing section acquires electrical and thermal information from the monitored motor system.

The ESP32 WROOM32 processes the acquired signals and performs the necessary calculations. The processed information is displayed locally through a 16×2 LCD and remotely through an offline web dashboard hosted on the ESP32.

The protection section evaluates operating conditions against predefined thresholds and controls the relay and alarm system when abnormal conditions are detected.

## 6. HARDWARE COMPONENTS

The main hardware components used in the project include:

| Component | Function |
|---|---|
| ESP32 WROOM32 | Main microcontroller |
| ZMPT101B | AC voltage measurement |
| ACS712 | Current measurement |
| LM35 | Temperature measurement |
| 16×2 LCD | Local parameter display |
| Relay module | Protective switching |
| Buzzer | Audible fault notification |
| Power supply | Supplies electronic components |

## 7. SOFTWARE AND DEVELOPMENT TOOLS

The project uses the following development tools:

### 7.1 Arduino IDE

Arduino IDE is used to develop, compile and upload the embedded firmware to the ESP32 WROOM32.

The firmware handles sensor acquisition, measurement calculations, thermal estimation, display updates, wireless communication and protection logic.

### 7.2 Proteus Design Suite

Proteus is used for circuit design and simulation. It provides an environment for evaluating the circuit arrangement and observing the behaviour of the designed system under simulated operating conditions.

### 7.3 Embedded C++

Embedded C++ is used to implement the microcontroller firmware and coordinate the different system functions.

### 7.4 HTML, CSS and JavaScript

These technologies are used in developing the web-based monitoring interface hosted by the ESP32.

## 8. ELECTRICAL PARAMETER MONITORING

### 8.1 Voltage Monitoring

The ZMPT101B voltage sensing modules are used to acquire voltage signals from the three phases.

The ESP32 processes the sensor outputs to determine the corresponding voltage readings.

Individual calibration factors are applied to improve the accuracy of the measurements.

### 8.2 Current Monitoring

The ACS712 current sensor provides an electrical signal corresponding to the monitored current.

The ESP32 processes the sensor output to calculate the current measurement.

The current monitoring function provides information about the electrical loading condition of the motor.

## 9. THERMAL MONITORING AND MODELLING

Temperature monitoring is an important aspect of the proposed system because excessive motor temperature can accelerate insulation deterioration.

### 9.1 Stator Temperature Monitoring

An LM35 temperature sensor is used to monitor stator temperature.

The sensor provides an analogue voltage proportional to the measured temperature. The ESP32 reads and processes this signal to obtain the temperature value.

### 9.2 Rotor Temperature Estimation

Direct rotor temperature measurement can be difficult because the rotor is enclosed within the motor assembly.

To address this challenge, the project incorporates a Lumped Parameter Thermal Network (LPTN) model to estimate rotor temperature using available thermal measurements.

The model provides an approach for representing heat transfer and thermal behaviour within the motor.

### 9.3 Ambient Temperature

Ambient temperature is also monitored to provide information about the surrounding thermal conditions.

The ambient temperature measurement contributes to the rotor temperature estimation process.

## 10. MONITORING AND DISPLAY SYSTEM

The project incorporates two monitoring interfaces.

### 10.1 LCD Display

A 16×2 LCD is used to display important operating parameters locally.

The display provides access to measured electrical and thermal information.

### 10.2 Offline Web Dashboard

The ESP32 WROOM32 is configured to operate as a Wi-Fi access point.

A user can connect to the ESP32 wireless network and access the locally hosted web dashboard.

The dashboard presents the monitored information without requiring an external internet connection.

This provides a convenient means of monitoring the system using a wireless device.

## 11. PROTECTION AND CONTROL MECHANISM

The protection mechanism evaluates the operating parameters and determines whether the monitored system is operating within the defined limits.

The temperature protection settings used in the project are:

| Temperature | System condition |
|---|---|
| Below 35°C | Normal |
| 35°C | Warning |
| 38°C | Trip |

When the trip condition is reached, the control system initiates the programmed protective response through the relay.

The buzzer provides an audible indication of abnormal operating conditions.

Automatic recovery functionality is also incorporated to allow the system to restore operation when the programmed recovery conditions are satisfied.

## 12. SYSTEM SIMULATION

Proteus Design Suite is used to simulate the electrical circuit and evaluate the proposed system design.

The simulation supports the examination of circuit behaviour under different operating conditions.

The simulation stage is important in identifying design issues and evaluating the interaction of different circuit components before and alongside physical implementation.

The Proteus project files are provided in the repository under the Proteus_Simulation directory.

## 13. PHYSICAL IMPLEMENTATION

The physical implementation uses the ESP32 WROOM32 as the main controller.

The sensing modules, LCD, relay and alarm components are integrated with the microcontroller.

The firmware is developed using Arduino IDE and uploaded to the ESP32.

The implementation combines electrical measurements, temperature monitoring, rotor temperature estimation, local display and wireless dashboard functionality.

Photographs and implementation evidence are provided in the Images directory.

## 14. TESTING AND PERFORMANCE EVALUATION

The system is evaluated through simulation and physical prototype testing.

The main areas of evaluation include:

1. Voltage measurement and calibration.
2. Current measurement and calibration.
3. Stator temperature measurement.
4. Rotor temperature estimation.
5. LCD display operation.
6. Offline web dashboard functionality.
7. Temperature warning and trip response.
8. Relay switching and automatic recovery.

The corresponding measurement tables, graphs and test observations are maintained in the Results directory.

Actual test results should be included to demonstrate the performance of the implemented system.

## 15. SAFETY CONSIDERATIONS

The system involves monitoring three-phase electrical parameters. Appropriate electrical safety precautions must therefore be observed during testing and implementation.

These include:

- Proper electrical isolation.
- Correct sensor interfacing.
- Appropriate power supply arrangements.
- Secure wiring and connections.
- Safe relay interfacing.
- Avoiding direct exposure to live electrical conductors.

Testing involving three-phase supplies should only be conducted using appropriate laboratory safety procedures and supervision.

## 16. PROJECT LIMITATIONS

The performance of the monitoring system depends on sensor calibration, measurement accuracy, electrical interfacing and the accuracy of the thermal estimation model.

The estimated rotor temperature is model-based rather than a direct rotor temperature measurement.

The accuracy of the complete system should therefore be evaluated against appropriate reference measurements and experimental observations.

## 17. CONCLUSION

The project presents the design and implementation of an ESP32-based three-phase motor monitoring and protection system.

By integrating electrical sensing, thermal monitoring, rotor temperature estimation, wireless communication and protective switching, the system provides a unified approach to monitoring motor operating conditions.

The use of Proteus simulation and Arduino IDE supports the development and implementation process, while the ESP32-hosted offline dashboard provides an additional monitoring interface.

The project demonstrates the application of embedded systems, electrical measurement, thermal modelling and microcontroller-based protection in motor monitoring.

## 18. PROJECT REPOSITORY

The source code, simulation files, hardware design information, project documentation and testing results are organized within this GitHub repository.

Repository: Three-Phase Motor Monitoring and Protection System

Microcontroller: ESP32 WROOM32

Programming Environment: Arduino IDE

Simulation Software: Proteus Design Suite

Academic Programme:Electrical and Electronics Engineering

Institution: Dedan Kimathi University of Technology
