# Haptic Floor Proxy Firmware
Under Tools > Board > Board Manager: search "esp32" and install esp32 3.3.7
Tools > Board > esp32: select "OLIMEX ESP32-S3 DevKit Lipo"

Select the following upload setting:
USB CDC On Boot: "Disabled"
CPU Frequency: "240MHz (WiFi)"
Core Debug Level: "None"
USB DFU On Boot: "Disabled"
Erase All Flash Before Sketch Upload: "Disabled"
Events Run On: "Core 1"
Flash Mode: "QIO 80MHz"
Flash Size: "4MB (32Mb)"
JAG Adapter: "Disabled"
Arduino Runs On: "Core 1"
USB Firmware MSC On Boot: "Disabled"
Partition Scheme: "Default 4MB with spiffs (1.2MB APP/1.5MB SPIFFS)"
PSRAM: "Disabled"
Upload Mode: "UARTO / Hardware CDC"
Upload Speed: "921600"
USB Mode: "USB-OTG (TinyUSB)"

Under Tools > Manage libraries: search and install the following libraries:
- [SerialDebugger](https://github.com/xiaoming-sun6/SerialDebugger) by Simplefoc v1.0.0
- [Simple FOC](https://github.com/simplefoc/Arduino-FOC) by Simplefoc v2.4.0
- [SimpleDCMotor](https://github.com/simplefoc/Arduino-FOC-dcmotor) by Simplefoc v1.0.3
- [SimpleFOCDrivers](https://github.com/simplefoc/Arduino-FOC-drivers) by Simplefoc v1.0.9

# Roles of Primary and Secondary ESP
Primary ESP
- Communicates with the laptop in haptic mode over serial
- Sends the timestamp and haptic mode to the secondary ESP for synchronized effects via ESP‑NOW
Secondary ESP
- Computes and controls the three BLDC motors using the received timestamp and haptic mode

# Setup of the Proxy
- Connect all components listed in the Bill of Materials according to the Assembly Instructions, excluding the rack linear gear, ball joint, and tiles.
- Connect the 12V power supply to the power distribution board.
- Connect the USB cable to the primary ESP32 and start the serial connection.
- Confirm that SimpleFOC initializes correctly via the serial monitor.
- Insert and assemble the rack linear gear, ball joint, and tiles onto the actuators.

# Core Functionality
## 1. Motor Control (FOC)

Both firmware files rely on **Field-Oriented Control (FOC)** using the SimpleFOC library.

Each motor is configured with:
- `BLDCMotor` (11 pole pairs)
- `BLDCDriver3PWM`
- `MagneticSensorI2C` (AS5600)

Initialization is handled by `setupMotor()`, which:
- Links sensor and driver
- Configures PID velocity loop
- Initializes FOC
- Captures the motor’s center (reference) position


## 2. Multiplexed Sensor System

- A shared I2C bus is expanded using a **TCA9548A multiplexer**
- Function `selectMuxChannel(channel)` switches between sensors
- Enables three identical sensors with the same I2C address


## 3. Haptic Modes

### SPRING Mode
- Simulates a physical spring centered at initial position with function `computeTorque()`
- Torque proportional to angular displacement

### OSCILLATION Mode
- Produces synchronized sinusoidal motion:
  - All actuators move together
  - Driven by amplitude and frequency parameters

### WAVE Mode
- Generates a traveling wave pattern:
  - Motors operate with phase offsets (e.g., 60°, 120°)
  - Creates spatial ripple effects

### TORQUE_OFF Mode
- Disables actuation (zero torque output)


## 4. Communication (ESP-NOW)

- Lightweight, low-latency wireless communication
- Primary sends a structured packet:
