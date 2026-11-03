/*
 * Minimal ESP32-S3 serial test.
 *
 * Upload this before testing the camera firmware. It does not initialize
 * Wi-Fi, PSRAM, UART2, or the camera.
 */

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println();
  Serial.println("ESP32-S3 serial test started");
  Serial.printf("Chip model: %s\n", ESP.getChipModel());
  Serial.printf("Chip revision: %d\n", ESP.getChipRevision());
  Serial.printf("CPU frequency: %u MHz\n", ESP.getCpuFreqMHz());
  Serial.printf("Flash size: %u bytes\n", ESP.getFlashChipSize());
  Serial.printf("PSRAM detected: %s\n", psramFound() ? "yes" : "no");
  Serial.printf("PSRAM size: %u bytes\n", ESP.getPsramSize());
}

void loop() {
  static uint32_t counter = 0;
  while (Serial.available()) {
    Serial.write(Serial.read());  // echo characters received from the PC
  }
  Serial.printf("ESP32-S3 alive: %lu\n", (unsigned long)counter++);
  delay(1000);
}
