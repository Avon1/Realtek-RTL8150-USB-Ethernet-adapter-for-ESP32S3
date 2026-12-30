// Adapter that sends its log over ESP-NOW. Read it with the LogReceiver example on a second ESP32.
// Board: ESP32S3 Dev Module, USB Mode: USB-OTG (TinyUSB), USB CDC On Boot: Disabled
#include <RTL8150WiFiNAT.h>
#include <esp_now.h>

const char* WIFI_SSID = "your-wifi-name";
const char* WIFI_PASS = "your-wifi-password";

const uint8_t EVERYONE[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Packet: "RLOG", type ('L' = log line, 'H' = heartbeat), payload
bool wifiStarted = false;  // ESP-NOW crashes the chip if it is set up before WiFi

void sendNow(char type, const void* data, size_t len) {
  if (!wifiStarted) return;
  static bool ready = false;
  if (!ready) {
    if (esp_now_init() != ESP_OK) return;
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, EVERYONE, 6);
    peer.ifidx = WIFI_IF_STA;
    esp_now_add_peer(&peer);
    ready = true;
  }
  uint8_t pkt[250] = {'R', 'L', 'O', 'G', (uint8_t)type};
  if (len > sizeof(pkt) - 5) len = sizeof(pkt) - 5;
  memcpy(pkt + 5, data, len);
  esp_now_send(EVERYONE, pkt, len + 5);
}

// Collects characters into lines, prints them on serial and broadcasts them
class NowLog : public Print {
  char line[245];
  size_t n = 0;
 public:
  using Print::write;
  size_t write(uint8_t c) override {
    Serial0.write(c);
    if (c != '\r' && c != '\n') line[n++] = c;
    if (n && (c == '\n' || n == sizeof(line))) {
      sendNow('L', line, n);
      n = 0;
    }
    return 1;
  }
} nowLog;

void setup() {
  Serial0.begin(115200);
  delay(300);
  RTL8150NAT.begin(WIFI_SSID, WIFI_PASS, &nowLog, RTL8150_BRIDGE);
  wifiStarted = true;
}

void loop() {
  RTL8150NAT.update();
  static uint32_t last = 0;
  if (millis() - last >= 500) {
    last = millis();
    uint32_t seconds = last / 1000;
    sendNow('H', &seconds, sizeof(seconds));
  }
}
