#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>

#include <PubSubClient.h>
#include <SimpleOLED.h>
#include <VL53L0X.h>
#include <SGP30.h>

#include "RobotController.h"
#include "AHT10_Light.h"
#include "PassiveBuzzer.h"
#include "LedRGB.h"
#include "format.h"
#include "env_limits.h"

// --- WiFi ---
constexpr auto SSID = "TecLab";
constexpr auto PASS = "Teclab2026";
constexpr unsigned long CONNECTION_TIME_OUT = 10'000;

// --- MQTT ---
constexpr auto BROKER = "10.179.93.14";
constexpr uint16_t PORT = 1883;
constexpr auto SUB_TOPIC = "robot/command";
constexpr auto PUB_TOPIC_RESP = "robot/response";
constexpr auto PUB_TOPIC_SENS = "robot/telemetry";
constexpr auto PUB_TOPIC_STAT = "robot/status";

// --- SGP30 Calibration (12h) ---
constexpr uint16_t SGP30_BASELINE_ECO2 = 0x8730;
constexpr uint16_t SGP30_BASELINE_TVOC = 0x8BA3;

// --- LED RGB ---
constexpr uint8_t R_PIN = 32;
constexpr uint8_t G_PIN = 33;
constexpr uint8_t B_PIN = 23;

// --- Buzzer Pin ---
constexpr uint8_t BUZZER_PIN = 4;

// --- Clients ---
WiFiClient espClient;
PubSubClient client(espClient);

// --- Motors ---
constexpr uint8_t IN1 = 12;
constexpr uint8_t IN2 = 13;
constexpr uint8_t IN3 = 25;
constexpr uint8_t IN4 = 26;

constexpr uint8_t ENA1 = 14;
constexpr uint8_t ENA2 = 27;

L298N motors_l(IN1, IN2, ENA1);
L298N motors_r(IN3, IN4, ENA2);

// --- Distance Sensors ---
VL53L0X sensor_ft;
VL53L0X sensor_bk;

// --- Distance Handler ---
DistanceScanner distance_scanner(sensor_ft, sensor_bk);

// --- Robot cmd handler ---
RobotController robot(motors_l, motors_r, distance_scanner);

// --- OLED ---
SimpleOLED oled;

// --- Environmental Sensors ---
AHT10_Light aht10;
SGP30 SGP(&Wire1);

// --- Alarm Indicators ---
LedRGB led(R_PIN, G_PIN, B_PIN, LedType::CommonAnode);
PassiveBuzzer buzzer(BUZZER_PIN, 2200);

// --- Buzzer beep durations ---
constexpr uint32_t BUZZER_BEEP_DURATION = 180;
constexpr uint32_t BUZZER_BEEP_INTERVAL = 360;
uint32_t next_beep_ms = 0;

// --- Sensor Data ---
SensorData sensor_data{};

void send_json_status() {
    static RobotParams last_params{};
    static unsigned long last_send = 0;

    const RobotParams current = robot.get_params();

    const bool changed = !robot.has_same_params(last_params);

    if (!changed) {
        return;
    }

    if (millis() - last_send < 500) {
        return;
    }

    char buffer[128];

    snprintf(buffer, sizeof(buffer),
        R"({"left":%d,"right":%d,"front":%.1f,"back":%.1f,"mode":"%s","brake_mode":"%s"})",
        current.l_power,
        current.r_power,
        current.ft_distance,
        current.bk_distance,
        fmt::to_str(current.auto_state),
        fmt::to_str(current.brake_mode)
    );

    client.publish(PUB_TOPIC_STAT, buffer);

    last_params = current;
    last_send = millis();
}

void send_json_telemetry() {
    static unsigned long last_send = 0;

    if (millis() - last_send < 5000) {
        return;
    }

    char buffer[128];

    snprintf(buffer, sizeof(buffer),
        R"({"sensor_id":"aht10-01","temp":%.1f,"temp_unit":"C","hum":%.1f,"hum_unit":"%%"})",
        sensor_data.temperature,
        sensor_data.humidity
    );
    
    client.publish(PUB_TOPIC_SENS, buffer);

    snprintf(buffer, sizeof(buffer),
        R"({"sensor_id":"sgp30-01","tvoc":%u,"tvoc_unit":"ppb","eco2":%u,"eco2_unit":"ppm"})",
        sensor_data.tvoc,
        sensor_data.eco2
    );

    client.publish(PUB_TOPIC_SENS, buffer);
    last_send = millis();
}

void send_json_response(const ControllerResponse& response) {
    char buffer[64];

    if (response) {
        snprintf(buffer, sizeof(buffer),
            R"({"success":true,"command":"%s"})",
            fmt::to_str(response.value())
            );
    }

    else {
        snprintf(buffer, sizeof(buffer),
            R"({"success":false,"error":"%s"})",
            fmt::to_str(response.error())
            );
    }

    client.publish(PUB_TOPIC_RESP, buffer);
}

void callback(char* /*topic*/, byte* payload, unsigned int length) {
    std::string_view cmd(reinterpret_cast<const char*>(payload), length);

    ControllerResponse response = robot.execute_command(cmd);   // returns command type or an error

    send_json_response(response);
}

void display_wifi_info() {
    oled.clear();
    oled.setCursor(COL[0], ROW[0]);

    oled.println(text::line);
    oled.println(text::wifi);

    char buffer[32];

    oled.setCursor(COL[0], ROW[4]);
    snprintf(buffer, sizeof(buffer), "WIFI: %s", fmt::to_str(WiFi.status()));
    oled.println(buffer);

    snprintf(buffer, sizeof(buffer), "MQTT: %s", fmt::to_str(client.state()));
    oled.print(buffer);

    oled.display();
}

void display_sensor_data() {
    static unsigned long last_oled_draw = 0;
    const unsigned long now = millis();

    // Refresh OLED screen every 250 ms
    if (now - last_oled_draw >= 250) {
        last_oled_draw = now;

        oled.clear();
        oled.setCursor(COL[0], ROW[0]);

        oled.println(text::line);
        oled.println(text::data);

        char buffer[32];

        oled.setCursor(COL[0], ROW[3]);
        snprintf(buffer, sizeof(buffer), "Temperature: %.1f C", sensor_data.temperature);
        oled.println(buffer);

        snprintf(buffer, sizeof(buffer), "Humidity: %.1f %%", sensor_data.humidity);
        oled.println(buffer);

        snprintf(buffer, sizeof(buffer), "TVOC: %u ppb", sensor_data.tvoc);
        oled.println(buffer);

        snprintf(buffer, sizeof(buffer), "ECO2: %u ppm", sensor_data.eco2);
        oled.println(buffer);

        snprintf(buffer, sizeof(buffer), "Status: %s", fmt::to_str(sensor_data.env_state));
        oled.print(buffer);

        oled.display();
    }
}

void apply_led_and_alarm_for_state(EnvState state) {
    switch (state) {
        case EnvState::Critical:
            led.set_color(Color::Red);
            next_beep_ms = millis();
            break;

        case EnvState::Fair:
            led.set_color(Color::Yellow);
            buzzer.off();
            break;

        case EnvState::Good:
            led.set_color(Color::Green);
            buzzer.off();
            break;
    }
}

void update_environment_state() {
    EnvState new_state = EnvState::Good;

    if (env_limits::temp_is_critical(sensor_data.temperature) ||
        env_limits::hum_is_critical(sensor_data.humidity) ||
        env_limits::tvoc_is_critical(sensor_data.tvoc) ||
        env_limits::eco2_is_critical(sensor_data.eco2))
    {
        new_state = EnvState::Critical;
    }
    else if (env_limits::temp_is_fair(sensor_data.temperature) ||
             env_limits::hum_is_fair(sensor_data.humidity) ||
             env_limits::tvoc_is_fair(sensor_data.tvoc) ||
             env_limits::eco2_is_fair(sensor_data.eco2))
    {
        new_state = EnvState::Fair;
    }

    if (new_state == sensor_data.env_state) {
        return;
    }

    sensor_data.env_state = new_state;
    apply_led_and_alarm_for_state(new_state);
}

void update_alarm() {
    if (sensor_data.env_state != EnvState::Critical) {
        return;
    }

    const uint32_t now = millis();

    if (static_cast<int32_t>(now - next_beep_ms) >= 0) {
        buzzer.pulse(BUZZER_BEEP_DURATION);
        next_beep_ms = now + BUZZER_BEEP_INTERVAL;
    }
}

void read_environmental_sensors() {
    static unsigned long last_sensor_read = millis();
    static unsigned long sgp_request_time = 0;
    static bool sgp_waiting = false;
    const unsigned long now = millis();

    // Ciclo estricto de 1000 ms (1 Hz) evitando deriva acumulada
    if (now - last_sensor_read >= 1000) {
        // Avanza exactamente 1000 ms (o resincroniza si hubo un bloqueo largo como MQTT reconnect)
        if (now - last_sensor_read >= 2000) {
            last_sensor_read = now;
        } else {
            last_sensor_read += 1000;
        }

        aht10.read_data(sensor_data.temperature, sensor_data.humidity);
        update_environment_state();

        SGP.request();
        sgp_request_time = millis();
        sgp_waiting = true;
    }

    // Completar lectura del SGP30 tras la ventana interna de 25 ms
    if (sgp_waiting && (millis() - sgp_request_time >= 25)) {
        if (SGP.read()) {
            sensor_data.tvoc = SGP.getTVOC();
            sensor_data.eco2 = SGP.getCO2();
            update_environment_state();
        }
        sgp_waiting = false;
    }
}

void update_data() {
    static unsigned long last_mode_switch = 0;
    static bool showing_sensor = false;

    read_environmental_sensors();

    const unsigned long now = millis();

    if (!showing_sensor) {
        if (now - last_mode_switch >= 2000) {
            last_mode_switch = now;
            showing_sensor = true;
        }
    } else {
        display_sensor_data();  // Show sensor data on the OLED (5s)

        if (now - last_mode_switch >= 5000) {
            last_mode_switch = now;
            showing_sensor = false;
            display_wifi_info(); // Draw the Wi-Fi screen only once (2s)
        }
    }
}

void setup_wifi() {
    WiFi.begin(SSID, PASS);
    const unsigned start = millis();

    oled.clear();
    oled.println("WIFI: connecting...");
    oled.display();

    while (WiFi.status() != WL_CONNECTED && (millis() - start) <= CONNECTION_TIME_OUT) {
        delay(500);
    }

    if (WiFi.status() != WL_CONNECTED) {
        oled.println("WIFI: disconnected!");
        oled.print("Rebooting soon...");
        oled.display();
        delay(2000);
        ESP.restart();
    }

    oled.println("WIFI: connected!");
    oled.print("IP: ");
    oled.print(WiFi.localIP().toString().c_str());
    oled.display();
    delay(2000);
}

void reconnect() {
    robot.stop();

    oled.clear();
    oled.setCursor(COL[0], ROW[0]);

    bool displayed = false;

    while (!client.connected()) {
        String clientID = "ESP32-" + WiFi.macAddress();

        if (client.connect(clientID.c_str())) {
            oled.print("MQTT: connected");
            oled.display();
            delay(1000);
            client.subscribe(SUB_TOPIC);
        } else {
            if (!displayed) {
                oled.print("MQTT: disconnected...");
                oled.display();
                displayed = true;
            }
            delay(5000);
        }
    }
    led.set_color(Color::Green);
}

void setup() {
    // I2C buses
    TwoWire& I2C_0 = Wire;
    TwoWire& I2C_1 = Wire1;

    I2C_0.begin(21, 22);    // AHT10, OLED and VL530X (front)
    I2C_1.begin(18, 19);    // VL530X (back) and SGP30

    oled.begin();
    aht10.begin();

    // Initialize SGP30 and apply calibration
    SGP.begin();
    SGP.request();
    delay(25);
    SGP.read();
    SGP.setBaseline(SGP30_BASELINE_ECO2, SGP30_BASELINE_TVOC);

    sensor_ft.setBus(&I2C_0);
    sensor_bk.setBus(&I2C_1);

    // Initialize both VL53L0X and set reading period
    sensor_ft.init();
    sensor_bk.init();

    sensor_ft.setTimeout(10);
    sensor_bk.setTimeout(10);

    sensor_ft.startContinuous();
    sensor_bk.startContinuous();

    // Set distance offsets and collision limit
    distance_scanner.set_offset_ft(8.0f);
    distance_scanner.set_offset_bk(5.5f);

    distance_scanner.set_collision_limit(10.0f);

    // Initialize motor groups, right-motors direction must be toggled
    motors_l.begin();
    motors_r.begin();
    motors_r.reversed();

    // Initialize alarm indicators
    led.begin();
    buzzer.begin();

    // Default robot drivetrain brake-mode
    robot.set_brake_mode(BrakeMode::Coast);

    // WIFI connection
    setup_wifi();
    espClient.setTimeout(100);

    // MQTT client setup
    client.setServer(BROKER, PORT);
    client.setCallback(callback);
}

void loop() {
    // update oled info and sensor data
    update_data();

    // play alarm depending on sensor data
    update_alarm();

    // update buzzer pulse timer
    buzzer.update();

    // send robot status
    send_json_status();

    // send sensor data
    send_json_telemetry();

    if (!client.connected()) {
        reconnect();
    }

    // check broker connection
    client.loop();

    // check for collision and update autonomous
    robot.loop();
}
