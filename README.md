# Robot MQTT Control
C++/Arduino-framework robot firmware for handling MQTT communication and event control.

📄 **[View Project Impact, Problem Statement & Architecture Infographic →](PROJECT_OVERVIEW.md)**

## Used Libraries

| Library  | Version  | Usage  |
|:---------|:---------:|:-----:|
|[knolleary/PubSubClient](https://github.com/knolleary/pubsubclient.git)   | v2.1 | MQTT client  |
|[jobitjoseph/SimpleOLED](https://github.com/jobitjoseph/SimpleOLED)   | v1.0.0 | SSD1306 driver  |
|[pololu/vl53l0x-arduino](https://github.com/pololu/vl53l0x-arduino)   | v1.3.1  | VL53L0X driver |
|[RobTillaart/SGP30](https://github.com/RobTillaart/SGP30)  | v0.3.3  | SGP30 driver  |
|[TartanLlama/expected](https://github.com/TartanLlama/expected.git)   | v1.3.1  | Stack exceptions  |

**Note:** See `platformio.ini` for specific project configuration and compiler settings.

## Command Parser

| Command   | Description                          | Parameters (range)              |
|-----------|--------------------------------------|---------------------------------|
| `A <x> <y>`    | Arcade (joystick) control       | x, y ∈ [-100, 100]              |
| `M <l> <r>`    | Direct motor move               | l, r ∈ [-100, 100]              |
| `R <power> <fw_long_ms> <fw_short_ms> <wait_ms> <turn_ms>` | Autonomous rectangle scan routine | power ∈ [1, 100], ms > 0      |
| `S <power> <fw_ms> <tn_ms>` | Autonomous square routine | power ∈ [1, 100], ms > 0 |
| `B <bkmd>`     | Brake mode                      | 0 or 1                         |
| `X`              | Stop                            | —                            |

## Command Errors

| Command Error | Description | Error Code |
|---------------|-------------|:----------:|
| Autonomous running | Attempted to execute a command other than stop<br>while an autonomous routine was running | 0 |
| Collision detected | Attempted to execute a movement, but an obstacle was<br>detected in the intended direction of movement | 1 |
| Invalid argument   | Command arguments (such as power or duration in ms)<br>could not be parsed into integer values | 2 |
| Unknown            | Command type was not recognized | 3 |

## MQTT Topics

### Subscriber Topics
- `robot/command`

### Publisher Topics
- `robot/response`
- `robot/status`
- `robot/telemetry`

**Note:** See `src/main.cpp` for JSON payload structures.

## Sensor Demo
![Robot Sensor Demo GIF](images/MineKartSensorDemo.gif)

## Camera Demo
![Robot Camera Demo GIF](images/MineKartCamDemo.gif)

## Control Demo
![Robot Control Demo GIF](images/MinekartCtrlDemo.gif)

## GUI Demo
![Robot GUI Demo GIF](images/MinekartGuiDemo.gif)

**Note:** See the [Robot MQTT Control user app](https://github.com/Raumx7/RobotMqttControlApp) for further details.