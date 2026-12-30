// Flash this to a second ESP32 (esp32 board package 3.x) and open the serial monitor at 115200.
// It searches the WiFi channels until it hears the adapter. No WiFi password needed.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

volatile uint32_t lastHeard = 0, uptime = 0;
volatile bool heard = false;

void onPacket(const esp_now_recv_info_t*, const uint8_t* d, int len) {
  if (len < 5 || memcmp(d, "RLOG", 4) != 0) return;
  lastHeard = millis();
  heard = true;
  if (d[4] == 'H' && len >= 9) {
    uint32_t s;
    memcpy(&s, d + 5, 4);
    if (s < uptime) Serial.println("*** the adapter rebooted ***");
    uptime = s;
  } else if (d[4] == 'L') {
    Serial.printf("[%lus] %.*s\n", (unsigned long)uptime, len - 5, (const char*)d + 5);
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  esp_now_init();
  esp_now_register_recv_cb(onPacket);
}

void loop() {
  static uint8_t channel = 1;
  static bool locked = false;
  if (heard && millis() - lastHeard < 4000) {
    if (!locked) Serial.printf("*** adapter found on channel %u ***\n", channel);
    locked = true;
    delay(100);
    return;
  }
  if (locked) Serial.printf("*** no signal since adapter uptime %lus, searching ***\n", (unsigned long)uptime);
  locked = false;
  heard = false;
  channel = channel % 13 + 1;
  esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  delay(1200);
}
