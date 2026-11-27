# Solar Car Telemetry System

## REAL-TIME EMBEDDED TELEMETRY SYSTEM FOR SOLAR CAR PERFORMANCE MONITORING USING STM32, LONG-RANGE RADIO, WI-FI AND A WEB-BASED DASHBOARD

## Overview

The Solar Car Telemetry System is an embedded monitoring and wireless data communication solution developed to collect, transmit, and display real-time performance data from a solar-powered vehicle.

Built around the STM32F446RE microcontroller, the system gathers information from integrated sensors, processes the readings, and transmits telemetry data to a pit-side receiver through two independent wireless communication channels.

The primary communication channel uses an SX1278 LoRa transceiver operating at 433 MHz. Testing achieved a measured indoor communication range of 150 metres, while the design targets an estimated range of 3–10 km under open-area conditions. A secondary ESP8266 Wi-Fi channel provides an alternative communication path for pit-lane fallback when required.

The received telemetry data is presented through a web-based dashboard, enabling monitoring of important vehicle parameters, including battery voltage and current, solar panel measurements, motor RPM, and GPS positioning.

The project combines embedded firmware development, sensor integration, long-range wireless communication, Wi-Fi networking, and web-based visualisation to support real-time solar vehicle performance monitoring.


## Hardware Implementation

### Hardware Setup
![Solar Car Telemetry Hardware Setup](images/Hardware_setup.jpeg)

### Electronic Wiring
![Solar Car Telemetry Electronic Wiring](images/electronic_wiring.jpeg)

## Key Features

- **Battery Monitoring:** Measures battery voltage and current using the INA219 sensor.
- **Solar Monitoring:** Monitors solar panel electrical measurements.
- **RPM Monitoring:** Uses a Hall-effect sensor to measure motor rotational speed.
- **GPS Tracking:** Collects GPS positioning information.
- **Wireless Communication:** Supports LoRa-based communication and ESP8266 Wi-Fi connectivity.
- **Telemetry Dashboard:** Displays received telemetry data and system information.
- **Data Validation:** Uses packet validation mechanisms to improve communication reliability.

## System Architecture

The system follows a sensor-to-dashboard architecture:

1. Sensors collect electrical, rotational, and GPS data.
2. The STM32F446RE microcontroller processes the sensor readings.
3. Telemetry data is prepared for transmission.
4. Wireless communication modules transmit the collected information.
5. A receiver and dashboard process and display the incoming telemetry data.

## Hardware Components

| Component | Purpose |
|---|---|
| STM32 NUCLEO-F446RE | Main microcontroller |
| INA219 | Voltage and current monitoring |
| Hall-effect sensor (KY-003) | Motor RPM measurement |
| NEO-6M GPS module | GPS positioning |
| ESP8266 | Wi-Fi communication |
| SX1278 LoRa module | Long-range wireless communication |
| Solar panel | Solar energy source |
| LiPo battery | Power storage |

## Software and Technologies

- **Programming Language:** C
- **Embedded Development:** STM32CubeIDE
- **Microcontroller Platform:** STM32F446RE
- **Communication:** UART, I2C, SPI, LoRa and Wi-Fi
- **Messaging:** MQTT
- **Dashboard:** HTML, CSS and JavaScript
- **Version Control:** Git and GitHub

## Project Structure

```text
Solar_Car_Telemetry/
├── Core/
│   ├── Inc/
│   └── Src/
├── Drivers/
├── SolarCar_Receiver_Dashboard_v5_1_Clean/
├── STM32F446RETX_FLASH.ld
├── STM32F446RETX_RAM.ld
├── .gitignore
└── README.md
```

## Setup and Installation

### Requirements

- STM32CubeIDE
- STM32 NUCLEO-F446RE development board
- Required sensors and communication modules
- USB connection for programming and serial communication

### Getting Started

1. Clone the repository:

   ```bash
   git clone https://github.com/Rialivhuwa22/Solar_Car_Telemetry.git
   ```

2. Open STM32CubeIDE.
3. Select **File → Import → Existing Projects into Workspace**.
4. Browse to the cloned project directory.
5. Select the detected STM32 project and finish importing.
6. Connect the NUCLEO-F446RE board.
7. Build and flash the firmware.

## Configuration

Hardware connections and communication settings must match the firmware configuration.

Before using the ESP8266 Wi-Fi functionality, configure your network credentials locally in the firmware.


*Final-year Computer Engineering project focused on embedded systems, wireless telemetry, and real-time monitoring.*
