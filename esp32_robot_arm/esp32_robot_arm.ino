// Firmware ESP32 v2 - Robot Arm 4 DOF
// Library: ESP32Servo
// Protokol serial 115200: "base,main,fore,grip\n"  contoh: 90,90,90,90
// Balasan: "ACK,b,m,f,g"  | saat boot: "READY,<penyebab reset>"
//
// Perbaikan v2:
//  - Servo di-attach bertahap (mengurangi lonjakan arus saat boot)
//  - Gerak dihaluskan di firmware (maks 3 derajat / 10 ms per servo)
//  - Melaporkan penyebab reset (BROWNOUT = catu daya kurang)

#include <ESP32Servo.h>
#include <esp_system.h>

const int PIN_BASE = 13;
const int PIN_MAIN = 25;   
const int PIN_FORE = 14;
const int PIN_GRIP = 27;

const unsigned long STEP_MS = 10;  // jeda antar langkah
const int STEP_DEG = 3;            // derajat per langkah (~300 derajat/detik)

Servo servos[4];
const int pins[4] = {PIN_BASE, PIN_MAIN, PIN_FORE, PIN_GRIP};
int target[4] = {90, 90, 90, 90};
int current[4] = {90, 90, 90, 90};
unsigned long lastStep = 0;
String buf;

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SW: return "SOFTWARE";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_WDT:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT: return "WATCHDOG";
    default: return "LAIN";
  }
}

void setup() {
  Serial.begin(115200); 
  Serial.setTimeout(20);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (int i = 0; i < 4; i++) {
    servos[i].setPeriodHertz(50);
    int ch = servos[i].attach(pins[i], 500, 2400);
    Serial.printf("ATTACH GPIO%d -> %d\n", pins[i], ch);   // 0/negatif = gagal
    servos[i].write(90);
    delay(300);                       // start bertahap
  }
  Serial.printf("READY,%s\n", resetReason());
}

void handleLine(const String &line) {
  int v[4];
  if (sscanf(line.c_str(), "%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3]) == 4) {
    for (int i = 0; i < 4; i++) target[i] = constrain(v[i], 0, 180);
    Serial.printf("ACK,%d,%d,%d,%d\n", target[0], target[1], target[2], target[3]);
  }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      handleLine(buf);
      buf = "";
    } else if (c != '\r' && buf.length() < 32) {
      buf += c;
    }
  }

  if (millis() - lastStep >= STEP_MS) {
    lastStep = millis();
    for (int i = 0; i < 4; i++) {
      int d = target[i] - current[i];
      if (d == 0) continue;
      current[i] += constrain(d, -STEP_DEG, STEP_DEG);
      servos[i].write(current[i]);
    }
  }
}
