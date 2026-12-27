# RESULTS AND PERFORMANCE EVALUATION

## 1. Introduction

This section presents the testing and performance evaluation of the Three-Phase Motor Monitoring and Protection System.

The evaluation considers both the Proteus simulation and physical hardware implementation using the ESP32 WROOM32 microcontroller.

The objective is to assess the performance of the system in monitoring electrical and thermal parameters, displaying operating information and responding to abnormal operating conditions.

## 2. Voltage Measurement Results

The voltage monitoring subsystem uses ZMPT101B voltage sensors to acquire voltage information from the monitored phases.

The sensor outputs are processed by the ESP32 to obtain voltage readings.

The evaluation considers:
- Accuracy of voltage measurements.
- Sensor calibration.
- Consistency of phase readings.
- Response to variations in supply voltage.

Actual reference and measured voltage readings will be presented in this section.

## 3. Current Measurement Results

The current monitoring subsystem uses an ACS712 current sensor.

The sensor output is processed by the ESP32 to determine the monitored current.

The evaluation considers measurement consistency, sensor calibration and response to changes in electrical loading.

## 4. Temperature Monitoring Results

The thermal monitoring subsystem uses LM35 temperature sensors to monitor stator and ambient temperatures.

The measured temperatures are processed by the ESP32.

Rotor temperature is estimated using the implemented Lumped Parameter Thermal Network (LPTN) model.

The evaluation considers:
- Stator temperature response.
- Ambient temperature variation.
- Rotor temperature estimation.
- Thermal response during changing operating conditions.

## 5. Protection System Evaluation

The protection mechanism is evaluated using the programmed temperature thresholds.

| Temperature condition | Expected response |
|---|---|
| Below 35°C | Normal operation |
| 35°C | Warning |
| 38°C | Protective trip |

The relay and buzzer responses are examined to establish whether the protection mechanism operates according to the programmed conditions.

## 6. LCD Display Evaluation

The 16×2 LCD is evaluated to establish whether the monitored electrical and thermal parameters are displayed correctly.

The assessment considers readability, updating of measurements and consistency of displayed values.

## 7. Offline Web Dashboard Evaluation

The ESP32-hosted web dashboard is evaluated to establish whether monitoring information can be accessed through the standalone Wi-Fi access point.

The evaluation considers:
- Wi-Fi access point operation.
- Dashboard accessibility.
- Display of monitored parameters.
- Updating of readings.
- Operation without external internet connectivity.

## 8. Overall System Evaluation

The overall system is evaluated by considering the interaction between the sensing, processing, display, communication and protection sections.

The results obtained from simulation and physical testing will be used to assess the functionality and performance of the proposed monitoring system.

## 9. Experimental Data and Supporting Evidence

The following materials will be included as testing progresses:

- Voltage calibration tables.
- Current measurement tables.
- Stator and ambient temperature readings.
- Rotor temperature estimation results.
- Graphs showing variations in measured parameters.
- Proteus simulation screenshots.
- Physical prototype testing photographs.
- Protection and recovery test observations.

## 10. Conclusion

The performance evaluation provides a basis for determining the effectiveness of the developed three-phase motor monitoring and protection system.

The recorded experimental observations and simulation results will be used to assess measurement accuracy, thermal monitoring, dashboard operation and protective response.
