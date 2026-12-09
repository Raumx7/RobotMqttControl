# Robot Mqtt Control
Robot C++/Arduino-Framework codes to handle mqtt communication and events control

📄 **[View Project Impact, Problem Statement & Architecture Infographic →](PROJECT_OVERVIEW.md)**

## Used Libraries

| Library  | Version  | Usage  |
|:---------|:---------:|:-----:|
|[knolleary/PubSubClient](https://github.com/knolleary/pubsubclient.git)   | v2.1 | MQTT Client  |
|[jobitjoseph/SimpleOLED](https://github.com/jobitjoseph/SimpleOLED)   | v1.0.0 | SSD1306 driver  |
|[pololu/vl53l0x-arduino](https://github.com/pololu/vl53l0x-arduino)   | v1.3.1  | VL53L0X driver |
|[RobTillaart/SGP30](https://github.com/RobTillaart/SGP30)  | v0.3.3  | SGP30 driver  |
|[TartanLlama/expected](https://github.com/TartanLlama/expected.git)   | v1.3.1  | Stack exceptions  |

**Note:** see platformio.ini for specific project configuration and compile settings

## Command parser

| Command   | Description                          | Parameters (range)              |
|-----------|--------------------------------------|---------------------------------|
| `A <x> <y>`    | Arcade (joystick)               | x, y ∈ [-100, 100]              |
| `M <l> <r>`    | Direct move                     | l, r ∈ [-100, 100]              |
| `R <power> <fw_long_ms> <fw_short_ms> <wait_ms> <turn_ms>` | Autonomous rectangle scan routine| power ∈ [1, 100], ms > 0      |
| `S <power> <fw_ms> <tn_ms>` | Autonomous square routine | power ∈ [1, 100], ms > 0 |
| `B <bkmd>`     | Brake mode                       | 0 or 1                         |
| `X`              | Stop                             | —                            |

## Command Errors
| Command Error | Description | Error Code |
|---------------|-------------|:----------:|
| Autonomous runnung | Attempted to execute a different command<br>to stop while autonomous was running | 0 |
| Collision detected | Attempted to execute a movement but an obstacle was<br>detected in the direction in which it would imply movement | 1 |
| Invalid argument   | Command args such as powers or time duration ms<br>could not be parsed into integer values | 2 |
| Unknown            | Command type was not recognized | 3 |

## MQTT Topics

### Subscriber Topics
* robot/command

### Publisher Topics
* robot/response
* robot/status
* robot/telemetry

**<br>Note:** see src/main.cpp for JSON structures

## Sensor Demo
![Robot Sensor Demo Gif](images/MineKartSensorDemo.gif)
## Camera Demo
![Robot Cam Demo Gif](images/MineKartCamDemo.gif)
## Control Demo
![Robot Ctrl Demo Gif](images/MinekartCtrlDemo.gif)
## GUI Demo
![Robot GUI Demo Gif](images/MinekartGuiDemo.gif)

**Note:** [see robot GUI control user app for further details](https://github.com/Raumx7/RobotMqttControlApp)
