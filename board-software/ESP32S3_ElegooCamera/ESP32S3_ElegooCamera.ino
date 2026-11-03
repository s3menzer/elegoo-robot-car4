#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "board_config.h"
#include "CameraWebServer_AP.h"

WiFiServer server(100);
// UART wiring used by the ELEGOO ESP32-S3 Camera V1.0 board.
#define RXD2 3
#define TXD2 40
// Change this if the status LED on your camera carrier uses another GPIO.
// GPIO2 is intentionally configurable and can also drive an external LED
// through a resistor if the carrier has no user LED.
#define STATUS_LED_GPIO 2

void startCameraServer();

static void blink_code(uint8_t code) {
  for (uint8_t i = 0; i < code; ++i) {
    digitalWrite(STATUS_LED_GPIO, HIGH);
    delay(120);
    digitalWrite(STATUS_LED_GPIO, LOW);
    delay(120);
  }
  delay(500);
}

static void connect_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ROBOT_WIFI_SSID, ROBOT_WIFI_PASSWORD);
  Serial.printf("Connecting to WiFi SSID '%s'", ROBOT_WIFI_SSID);
  for (int i = 0; WiFi.status() != WL_CONNECTED && i < 60; ++i) {
    delay(500); Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected, IP: "); Serial.println(WiFi.localIP());
    blink_code(3);  // three flashes: Wi-Fi connected
    if (MDNS.begin("elegoo-car")) {
      MDNS.addService("http", "tcp", 80);
      MDNS.addService("elegoo-control", "tcp", 100);
      Serial.println("Hostname: elegoo-car.local");
    } else {
      Serial.println("mDNS startup failed");
    }
  } else {
    Serial.printf("WiFi connection failed, status=%d\n", WiFi.status());
  }
}

static bool read_frame(WiFiClient &client, String &buf) {
  while (client.available()) {
    char c = client.read();
    if (c == '{' || buf.length()) buf += c;
    if (c == '}') return true;
  }
  return false;
}

static void socket_server_task() {
  WiFiClient client = server.available();
  if (!client) return;
  client.setNoDelay(true);
  client.setTimeout(10);
  Serial.println("[Client connected]");
  // Discard bytes left over from boot/factory traffic.  Only complete
  // brace-delimited UNO protocol frames are forwarded to the PC.
  while (Serial2.available()) Serial2.read();
  String incoming, outgoing;
  uint32_t heartbeat = millis();
  while (client.connected()) {
    if (read_frame(client, incoming)) {
      if (incoming != "{Heartbeat}") Serial2.print(incoming);
      incoming = "";
    }
    while (Serial2.available()) {
      char c = Serial2.read();
      if (c == '{') {
        outgoing = "{";
      } else if (outgoing.length()) {
        outgoing += c;
        if (c == '}') {
          client.print(outgoing);
          outgoing = "";
        }
      }
    }
    if (millis() - heartbeat >= 1000) {
      client.print("{Heartbeat}"); heartbeat = millis();
    }
    delay(1);
  }
  Serial2.print("{\"N\":100}");
  client.stop();
  Serial.println("[Client disconnected]");
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  delay(100);
  pinMode(STATUS_LED_GPIO, OUTPUT);
  digitalWrite(STATUS_LED_GPIO, LOW);
  blink_code(1);  // one flash: firmware started
  Serial.println("\nELEGOO ESP32S3 camera port");
  Serial.printf("PSRAM found: %s, size: %u bytes\n",
                psramFound() ? "yes" : "no", ESP.getPsramSize());
  Serial2.begin(9600, SERIAL_8N1, RXD2, TXD2);
  camera_config_t config{};
  config.ledc_channel = LEDC_CHANNEL_0; config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM; config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM; config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA; config.jpeg_quality = 12;
  config.fb_count = psramFound() ? 2 : 1;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  Serial.printf("camera pins: XCLK=%d SDA=%d SCL=%d D0=%d D1=%d D2=%d D3=%d "
                "D4=%d D5=%d D6=%d D7=%d VSYNC=%d HREF=%d PCLK=%d\n",
                XCLK_GPIO_NUM, SIOD_GPIO_NUM, SIOC_GPIO_NUM,
                Y2_GPIO_NUM, Y3_GPIO_NUM, Y4_GPIO_NUM, Y5_GPIO_NUM,
                Y6_GPIO_NUM, Y7_GPIO_NUM, Y8_GPIO_NUM, Y9_GPIO_NUM,
                VSYNC_GPIO_NUM, HREF_GPIO_NUM, PCLK_GPIO_NUM);
  Serial.flush();
  if (esp_camera_init(&config) != ESP_OK) {
    Serial.println("Camera init failed");
    while (true) blink_code(2);  // two flashes: camera failed
  }
  // The camera board is mounted upside down to keep the USB-C connector
  // accessible. Apply a 180-degree rotation in the camera sensor.
  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    sensor->set_vflip(sensor, 1);
    sensor->set_hmirror(sensor, 1);
  }
  connect_wifi();
  startCameraServer();
  server.begin();
  Serial.println("Camera/control server ready");
  blink_code(4);  // four flashes: camera, Wi-Fi and server ready
  Serial2.print("{Factory}");
}

void loop() { socket_server_task(); delay(1); }
