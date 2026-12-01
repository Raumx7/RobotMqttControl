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
constexpr auto SSID = "INFINITUMBDA2_5";
constexpr auto PASS = "h9vc53HSWS";
constexpr unsigned long CONNECTION_TIME_OUT = 10'000;

// --- MQTT ---
constexpr auto BROKER = "10.120.2.51";
constexpr uint16_t PORT = 1883;
constexpr auto SUB_TOPIC = "robot/command";
constexpr auto PUB_TOPIC_RESP = "robot/response";
constexpr auto PUB_TOPIC_SENS = "robot/telemetry";
constexpr auto PUB_TOPIC_STAT = "robot/status";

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

// --- Environmental Sensors (SGP30 en Wire1 / pines 18 y 19) ---
AHT10_Light aht10;
SGP30 SGP(&Wire1);

// --- Alarm Indicators ---
LedRGB led(R_PIN, G_PIN, B_PIN, LedType::CommonAnode);
PassiveBuzzer buzzer(BUZZER_PIN, 2200);

// --- Buzzer beep durations ---
constexpr uint32_t BUZZER_BEEP_DURATION = 180;
constexpr uint32_t BUZZER_BEEP_INTERVAL = 360;
uint32_t next_beep_ms = 0;

// --- Sensor Data & Thread Synchronization ---
SensorData sensor_data{};
portMUX_TYPE sgp_mux = portMUX_INITIALIZER_UNLOCKED;

volatile uint16_t shared_tvoc = 0;
volatile uint16_t shared_eco2 = 400;
volatile uint32_t sgp_sample_interval_ms = 0;
volatile uint32_t sgp_ok_count = 0;
volatile uint32_t sgp_err_count = 0;
volatile bool sgp_sensor_online = false;

unsigned long sgp_boot_ms = 0;
bool sgp_ready = false;
constexpr unsigned long SGP30_WARMUP_MS = 15000;

// ------------------------------------------------------------------
// Tarea FreeRTOS dedicada exclusivamente al SGP30 a 1 Hz exacto
// ------------------------------------------------------------------
void sgp30_task(void* /*pvParameters*/) {
    // Limpieza inicial de bus I2C (9 pulsos SCL + STOP) en pines 18 y 19
    pinMode(18, OUTPUT);
    pinMode(19, OUTPUT);
    digitalWrite(18, HIGH);
    for (int i = 0; i < 9; i++) {
        digitalWrite(19, HIGH);
        delayMicroseconds(20);
        digitalWrite(19, LOW);
        delayMicroseconds(20);
    }
    digitalWrite(18, LOW);
    delayMicroseconds(20);
    digitalWrite(19, HIGH);
    delayMicroseconds(20);
    digitalWrite(18, HIGH);
    delayMicroseconds(20);

    pinMode(18, INPUT_PULLUP);
    pinMode(19, INPUT_PULLUP);

    vTaskDelay(pdMS_TO_TICKS(1000));

    Wire1.begin(18, 19);
    Wire1.setClock(50000); // 50 kHz para alta inmunidad al ruido

    // Reintentar detección hasta conectar
    while (!SGP.begin()) {
        sgp_sensor_online = false;
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    sgp_sensor_online = true;
    sgp_boot_ms = millis();

    // Primera lectura de arranque
    SGP.request();
    vTaskDelay(pdMS_TO_TICKS(25));
    SGP.read();

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000); // 1000 ms exactos (1 Hz)
    uint32_t last_measure_ms = millis();

    for (;;) {
        // Espera determinista hasta cumplir exactamente 1000 ms desde el ciclo anterior
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        const uint32_t cycle_start = millis();
        Wire1.setClock(50000);
        SGP.request();

        // Ventana de medición interna del SGP30 (25 ms)
        vTaskDelay(pdMS_TO_TICKS(25));

        if (SGP.read()) {
            const uint16_t tvoc = SGP.getTVOC();
            const uint16_t eco2 = SGP.getCO2();
            const uint32_t dt = cycle_start - last_measure_ms;
            last_measure_ms = cycle_start;

            portENTER_CRITICAL(&sgp_mux);
            shared_tvoc = tvoc;
            shared_eco2 = eco2;
            sgp_sample_interval_ms = dt;
            sgp_ok_count++;
            portEXIT_CRITICAL(&sgp_mux);
        } else {
            portENTER_CRITICAL(&sgp_mux);
            sgp_err_count++;
            portEXIT_CRITICAL(&sgp_mux);
        }
    }
}

void send_json_status() {
    static RobotParams last_params{};
    static unsigned long last_send = 0;

    const RobotParams current = robot.get_params();
    const bool changed = !robot.has_same_params(last_params);

    if (!changed || (millis() - last_send < 500)) {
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
    } else {
        snprintf(buffer, sizeof(buffer),
            R"({"success":false,"error":"%s"})",
            fmt::to_str(response.error())
        );
    }

    client.publish(PUB_TOPIC_RESP, buffer);
}

void callback(char* /*topic*/, byte* payload, unsigned int length) {
    std::string_view cmd(reinterpret_cast<const char*>(payload), length);
    ControllerResponse response = robot.execute_command(cmd);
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

    if (now - last_oled_draw >= 250) {
        last_oled_draw = now;

        uint32_t dt_copy, ok_copy, err_copy;
        portENTER_CRITICAL(&sgp_mux);
        dt_copy = sgp_sample_interval_ms;
        ok_copy = sgp_ok_count;
        err_copy = sgp_err_count;
        portEXIT_CRITICAL(&sgp_mux);

        oled.clear();
        oled.setCursor(COL[0], ROW[0]);

        char buffer[32];
        snprintf(buffer, sizeof(buffer), "dt:%lums OK:%lu E:%lu", dt_copy, ok_copy, err_copy);
        oled.println(buffer);

        snprintf(buffer, sizeof(buffer), "T:%.1fC  H:%.1f%%",
                 sensor_data.temperature, sensor_data.humidity);
        oled.println(buffer);

        if (!sgp_sensor_online) {
            oled.println("SGP30: Buscando...");
            oled.println("Revisa pines 18/19");
        } else {
            const unsigned long elapsed = now - sgp_boot_ms;
            if (!sgp_ready && elapsed < SGP30_WARMUP_MS) {
                const unsigned long remaining = (SGP30_WARMUP_MS - elapsed + 999) / 1000;
                snprintf(buffer, sizeof(buffer), "SGP30: Cargando (%lus)", remaining);
                oled.println(buffer);
                oled.println("Calentando sensor...");
            } else {
                sgp_ready = true;
                snprintf(buffer, sizeof(buffer), "TVOC: %u ppb", sensor_data.tvoc);
                oled.println(buffer);

                snprintf(buffer, sizeof(buffer), "ECO2: %u ppm", sensor_data.eco2);
                oled.println(buffer);
            }
        }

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
    static unsigned long last_aht_read = 0;
    const unsigned long now = millis();

    // Leer AHT10 en I2C_0 cada 1000 ms
    if (now - last_aht_read >= 1000) {
        last_aht_read = now;
        aht10.read_data(sensor_data.temperature, sensor_data.humidity);
    }

    // Copiar valores más recientes del thread del SGP30 de forma segura
    portENTER_CRITICAL(&sgp_mux);
    sensor_data.tvoc = shared_tvoc;
    sensor_data.eco2 = shared_eco2;
    portEXIT_CRITICAL(&sgp_mux);

    update_environment_state();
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
        display_sensor_data();

        if (now - last_mode_switch >= 5000) {
            last_mode_switch = now;
            showing_sensor = false;
            display_wifi_info();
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

    apply_led_and_alarm_for_state(sensor_data.env_state);
}

void setup() {
    delay(500);

    // Lanzar el thread dedicado del SGP30 en el Núcleo 0 a 1 Hz exacto
    xTaskCreatePinnedToCore(
        sgp30_task,      // Función de la tarea
        "SGP30_1Hz",     // Nombre
        4096,            // Stack en bytes
        nullptr,         // Parámetros
        2,               // Prioridad (mayor que loopTask que es 1)
        nullptr,         // Handle
        0                // Núcleo 0 (loop() corre en Núcleo 1)
    );

    // Bus I2C_0 para OLED, AHT10 y VL53L0X delantero
    TwoWire& I2C_0 = Wire;
    I2C_0.begin(21, 22);

    oled.begin();
    aht10.begin();

    // Solo sensor delantero activo
    sensor_ft.setBus(&I2C_0);
    sensor_ft.init();
    sensor_ft.setTimeout(10);
    sensor_ft.startContinuous();

    distance_scanner.set_offset_ft(8.0f);
    distance_scanner.set_offset_bk(5.5f);
    distance_scanner.set_collision_limit(10.0f);

    // Motores
    motors_l.begin();
    motors_r.begin();
    motors_r.reversed();

    // Indicadores de alarma
    led.begin();
    buzzer.begin();
    led.set_color(Color::Green);

    robot.set_brake_mode(BrakeMode::Coast);

    // WiFi y MQTT
    setup_wifi();
    espClient.setTimeout(100);

    client.setServer(BROKER, PORT);
    client.setCallback(callback);
}

void loop() {
    update_data();
    update_alarm();
    buzzer.update();
    send_json_status();
    send_json_telemetry();

    if (!client.connected()) {
        reconnect();
    }

    client.loop();
    robot.loop();
}