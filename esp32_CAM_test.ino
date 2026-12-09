#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

// =====================================
// CONFIGURACION WIFI (RED 2.4 GHz)
// =====================================
const char* ssid = "INFINITUMBDA2_5";
const char* password = "h9vc53HSWS";

// =====================================
// PINES ESP32-CAM AI THINKER
// =====================================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// =====================================
// CONFIGURACION DE IMAGEN
// =====================================
#define IMAGE_WIDTH 160
#define IMAGE_HEIGHT 120
#define FRAME_SIZE_BYTES (IMAGE_WIDTH * IMAGE_HEIGHT * 2)

// =====================================
// SERVIDOR HTTP
// =====================================
WebServer server(80);

// =====================================
// VARIABLES DE DIAGNOSTICO
// =====================================
uint32_t contadorFrames = 0;
uint64_t sumaCaptura = 0;
uint64_t sumaTransmision = 0;
uint64_t sumaCiclo = 0;

// =====================================
// INICIALIZAR CAMARA
// =====================================
bool iniciarCamara() {
  camera_config_t config;

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 16000000;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QQVGA;

  config.fb_count = 1;
  config.fb_location = CAMERA_FB_IN_DRAM;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t resultado = esp_camera_init(&config);

  if (resultado != ESP_OK) {
    Serial.printf("Error al inicializar camara: 0x%x\n", resultado);
    return false;
  }

  sensor_t* sensor = esp_camera_sensor_get();
  Serial.println("Camara inicializada correctamente.");
  Serial.printf("PID: 0x%04X\n", sensor->id.PID);

  return true;
}

// =====================================
// ENVIO COMPLETO DE DATOS
// =====================================
bool enviarDatos(WiFiClient& cliente, const uint8_t* datos, size_t longitud) {
  size_t enviados = 0;

  while (enviados < longitud && cliente.connected()) {
    size_t n = cliente.write(datos + enviados, longitud - enviados);
    if (n == 0) {
      return false;
    }
    enviados += n;
  }

  return enviados == longitud;
}

// =====================================
// PAGINA PRINCIPAL
// =====================================
void paginaPrincipal() {
  String mensaje = "";
  mensaje += "<html><body>";
  mensaje += "<h2>ESP32-CAM Funcionando</h2>";
  mensaje += "<p>Resolucion: 160 x 120 | Formato: RGB565</p>";
  mensaje += "<p><a href='/capture'>Captura individual</a></p>";
  mensaje += "<p><a href='/stream'>Transmision continua</a></p>";
  mensaje += "</body></html>";

  server.send(200, "text/html", mensaje);
}

// =====================================
// CAPTURA INDIVIDUAL
// =====================================
void enviarImagen() {
  camera_fb_t* fb = esp_camera_fb_get();

  if (!fb) {
    server.send(500, "text/plain", "Error al capturar imagen");
    return;
  }

  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(fb->len);
  server.send(200, "application/octet-stream", "");

  WiFiClient cliente = server.client();
  enviarDatos(cliente, fb->buf, fb->len);

  esp_camera_fb_return(fb);
}

// =====================================
// MOSTRAR ESTADISTICAS
// =====================================
void mostrarEstadisticas() {
  if (contadorFrames == 0) {
    return;
  }

  Serial.println();
  Serial.println("========== RENDIMIENTO ESP32 ==========");
  Serial.printf("Captura promedio:      %.2f ms\n", (float)sumaCaptura / contadorFrames / 1000.0);
  Serial.printf("Transmision promedio:  %.2f ms\n", (float)sumaTransmision / contadorFrames / 1000.0);
  Serial.printf("Ciclo promedio:        %.2f ms\n", (float)sumaCiclo / contadorFrames / 1000.0);
  Serial.printf("Frames transmitidos:   %lu\n", (unsigned long)contadorFrames);
  Serial.println("=======================================");
  Serial.println();

  contadorFrames = 0;
  sumaCaptura = 0;
  sumaTransmision = 0;
  sumaCiclo = 0;
}

// =====================================
// TRANSMISION CONTINUA RGB565
// =====================================
void transmitirStream() {
  WiFiClient cliente = server.client();
  cliente.setNoDelay(true);

  Serial.println("Cliente conectado al stream.");

  cliente.print(
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
    "Cache-Control: no-cache, no-store\r\n"
    "Access-Control-Allow-Origin: *\r\n"
    "Connection: close\r\n"
    "\r\n"
  );

  while (cliente.connected()) {
    uint32_t tiempoInicio = micros();
    uint32_t inicioCaptura = micros();

    camera_fb_t* fb = esp_camera_fb_get();
    uint32_t finCaptura = micros();

    if (!fb) {
      Serial.println("Error de captura.");
      delay(10);
      continue;
    }

    uint32_t tiempoCaptura = finCaptura - inicioCaptura;

    if (fb->len != FRAME_SIZE_BYTES) {
      Serial.printf("Tamaño incorrecto: %u bytes\n", (unsigned int)fb->len);
      esp_camera_fb_return(fb);
      continue;
    }

    uint32_t inicioTransmision = micros();
    char cabecera[150];

    int longitud = snprintf(
      cabecera,
      sizeof(cabecera),
      "--frame\r\n"
      "Content-Type: application/octet-stream\r\n"
      "Content-Length: %u\r\n"
      "\r\n",
      (unsigned int)fb->len
    );

    bool correcto = enviarDatos(cliente, (const uint8_t*)cabecera, longitud);

    if (correcto) {
      correcto = enviarDatos(cliente, fb->buf, fb->len);
    }

    if (correcto) {
      const uint8_t fin[] = "\r\n";
      correcto = enviarDatos(cliente, fin, sizeof(fin) - 1);
    }

    uint32_t finTransmision = micros();
    uint32_t tiempoTransmision = finTransmision - inicioTransmision;

    esp_camera_fb_return(fb);

    uint32_t finCiclo = micros();
    uint32_t tiempoCiclo = finCiclo - tiempoInicio;

    if (!correcto) {
      break;
    }

    sumaCaptura += tiempoCaptura;
    sumaTransmision += tiempoTransmision;
    sumaCiclo += tiempoCiclo;
    contadorFrames++;

    if (contadorFrames >= 10) {
      mostrarEstadisticas();
    }

    // PERMITE ATENDER /mensaje MIENTRAS SE TRANSMITE EL VIDEO
    server.handleClient();
  }

  cliente.stop();
  Serial.println("Cliente desconectado del stream.");
}

// =====================================
// RECIBIR MENSAJE DESDE PYTHON
// =====================================
void recibirMensaje() {
  if (server.hasArg("texto")) {
    String mensaje = server.arg("texto");
    Serial.println();
    Serial.println(">>> MENSAJE RECIBIDO DE PYTHON: " + mensaje + " <<<");
    Serial.println();

    // Aquí puedes agregar acciones físicas (prender LED, mover servo, etc.)
    server.send(200, "text/plain", "OK: " + mensaje);
  } else {
    server.send(400, "text/plain", "Falta el parametro texto");
  }
}

// =====================================
// SETUP
// =====================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("Iniciando ESP32-CAM...");

  if (!iniciarCamara()) {
    Serial.println("No se pudo iniciar la camara.");
    return;
  }

  WiFi.begin(ssid, password);
  Serial.print("Conectando a WiFi");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi conectado.");
  WiFi.setSleep(false);

  Serial.print("Direccion IP: ");
  Serial.println(WiFi.localIP());

  server.on("/", HTTP_GET, paginaPrincipal);
  server.on("/capture", HTTP_GET, enviarImagen);
  server.on("/stream", HTTP_GET, transmitirStream);
  server.on("/mensaje", HTTP_GET, recibirMensaje);

  server.begin();

  Serial.println();
  Serial.println("Servidor HTTP iniciado.");
  Serial.println("Stream: /stream | Mensajes: /mensaje");
}

// =====================================
// LOOP
// =====================================
void loop() {
  server.handleClient();
}
