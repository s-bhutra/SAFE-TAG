# ⚡ SAFE-TAG 
### Context-Aware Electrical Safety Wearable

An ESP32-based wearable safety system designed to improve workplace safety for electrical and welding workers through real-time hazard monitoring, motion analysis, and emergency alert mechanisms.

---

## 📌 Overview

Electrical and welding workers are frequently exposed to hazardous working conditions, including electrical hazards, excessive temperatures, gas leakage, smoke, and accidental falls.

**SAFE-TAG** aims to address these challenges through an intelligent wearable device that continuously monitors environmental and motion-related parameters, identifies potentially unsafe conditions, and generates immediate local alerts.

The system is designed to operate independently of internet connectivity, ensuring that essential safety alerts remain available even in areas with limited network access.

## 🎯 Problem Statement

Workers in electrical and industrial environments face several safety risks:

- Exposure to electrical hazards and voltage abnormalities.
- Gas leakage and smoke accumulation.
- Excessive temperature and uncomfortable environmental conditions.
- Accidental falls and prolonged inactivity.
- Delayed emergency response during workplace incidents.

Conventional safety equipment often lacks integrated, context-aware monitoring.

## 💡 Proposed Solution

SAFE-TAG combines multiple sensors with an ESP32 microcontroller to monitor workplace conditions and worker movement.

Through sensor integration and rule-based hazard detection, the system aims to identify potentially dangerous situations and notify the worker through audible, visual, and vibration alerts.

## ✨ Key Features

- **Fall Pattern Detection:** MPU6050-based motion analysis to identify potential fall events.
- **Environmental Monitoring:** DHT22-based temperature and humidity monitoring.
- **Gas and Smoke Detection:** MQ-2 sensor for detecting potentially hazardous gas and smoke levels.
- **Electrical Proximity Indication:** Non-contact electric-field sensing to indicate potential nearby AC electrical hazards.
- **Voltage Monitoring:** ZMPT101B-based AC voltage measurement for identifying abnormal voltage conditions.
- **Emergency SOS:** Dedicated push button for manual emergency alerts.
- **Work and Break Modes:** Separate operating modes to distinguish normal breaks from potential inactivity-related incidents.
- **Multi-Level Alerts:** Buzzer, LED indicators, and vibration motor.
- **Offline Operation:** Local hazard detection and alert generation without requiring internet connectivity.

## 🔧 Hardware Components

| Component | Purpose |
|---|---|
| ESP32 DevKit V1 | Main microcontroller |
| MPU6050 | Accelerometer and gyroscope for motion monitoring |
| DHT22 | Temperature and humidity sensing |
| MQ-2 | Gas and smoke detection |
| ZMPT101B | Isolated low-voltage AC measurement module |
| Non-contact AC field sensor | Electrical proximity indication |
| Buzzer | Audible warning |
| LEDs | Visual warning indicators |
| Vibration motor | Haptic feedback |
| Push button | Emergency SOS input |

*Component integration and final hardware specifications are subject to verification.*

## 💻 Software & Technologies

- **Programming Language:** Embedded C/C++
- **Microcontroller Platform:** ESP32
- **Development Environment:** Visual Studio Code
- **Build System:** PlatformIO IDE
- **Framework:** Arduino Framework
- **Version Control:** Git and GitHub

## 🏗️ System Architecture

The proposed system follows a sensor-to-controller-to-alert architecture.

1. **Input Layer:** Sensors collect environmental, motion, and electrical measurements.
2. **Processing Layer:** ESP32 processes sensor readings and evaluates hazard conditions.
3. **Decision Layer:** Detection logic identifies potential hazards and emergency conditions.
4. **Alert Layer:** Buzzer, LEDs, and vibration motor provide immediate local notifications.

## ⚙️ Working Principle

1. The ESP32 initializes the connected sensors and alert modules.
2. Sensors continuously collect relevant environmental and motion data.
3. The controller evaluates the incoming readings against configured thresholds and detection rules.
4. Potential hazards trigger the corresponding warning mechanisms.
5. Fall-pattern detection uses motion characteristics rather than inactivity alone.
6. The SOS button allows the worker to manually trigger an emergency alert.
7. Work Mode and Break Mode help distinguish normal rest periods from potentially abnormal inactivity.

## 📁 Project Structure

```text
SAFE-TAG/
│
├── include/          # Header files
├── lib/              # Custom libraries
├── src/              # Main firmware source code
├── test/             # Test files
│
├── platformio.ini    # PlatformIO configuration
├── README.md         # Project documentation
└── .gitignore        # Files excluded from Git
```

## 🚀 Installation & Setup

### Prerequisites

- Visual Studio Code
- PlatformIO IDE Extension
- Git
- ESP32 development board

### Setup Instructions

1. Clone the repository:

   ```bash
   git clone https://github.com/s-bhutra/SAFE-TAG.git
   ```

2. Open the project folder in Visual Studio Code.

3. Install the PlatformIO IDE extension.

4. Connect the ESP32 development board.

5. Configure the board and required libraries in `platformio.ini`.

6. Build and upload the firmware using PlatformIO.

## 🔬 Testing & Validation

The project will be validated through individual sensor testing and integrated system testing.

Planned validation includes:

- Motion sensor calibration and fall-pattern testing.
- Temperature and humidity measurement.
- Gas and smoke sensor response testing.
- Electrical field indication testing.
- Safe low-voltage AC measurement testing.
- SOS button and alert mechanism verification.
- Work Mode and Break Mode validation.

## 🔮 Future Enhancements

- GPS-based emergency location tracking.
- Wireless emergency notifications.
- Incident logging and monitoring dashboard.
- Improved sensor fusion and hazard classification.
- Enhanced battery management and wearable enclosure design.

## 📊 Project Status

**Academic Mini Project | Version 2.0**

The project is under development, with hardware integration, firmware development, sensor calibration, and validation planned as part of the implementation process.

## 👥 Project Information

- **Project Name:** SAFE-TAG 
- **Category:** IoT | Embedded Systems | Wearable Technology
- **Platform:** ESP32
- **Project Type:** Academic Mini Project

## ⚠️ Safety Disclaimer

SAFE-TAG is an academic prototype intended for experimentation and demonstration. It is not a certified industrial safety device and must not replace approved personal protective equipment, electrical safety procedures, or professional hazard detection systems.

Electrical measurements and sensor testing must be conducted using appropriate isolation and safe low-voltage test setups.

---

**Building safer workplaces through intelligent wearable technology.**
