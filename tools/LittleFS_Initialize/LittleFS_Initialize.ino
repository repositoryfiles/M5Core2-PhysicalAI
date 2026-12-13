#include <Arduino.h>
#include <LittleFS.h>

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("Type INIT only if no existing data needs preservation.");
  while (true) {
    if (Serial.available()) {
      String cmd = Serial.readStringUntil('\n');
      cmd.trim();
      if (cmd == "INIT") break;
    }
    delay(10);
  }
  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS initialization failed.");
    return;
  }
  Serial.println("LittleFS ready.");
  size_t total = LittleFS.totalBytes();
  size_t used = LittleFS.usedBytes();
  Serial.printf("Total : %u bytes\n", (unsigned)total);
  Serial.printf("Used  : %u bytes\n", (unsigned)used);
  Serial.printf("Free  : %u bytes\n", (unsigned)(total-used));
  LittleFS.end();
  Serial.println("Completed.");
}
void loop() { delay(1000); }
