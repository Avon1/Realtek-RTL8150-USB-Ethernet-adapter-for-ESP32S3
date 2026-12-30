// Board: ESP32S3 Dev Module, USB Mode: USB-OTG (TinyUSB), USB CDC On Boot: Disabled
#include <RTL8150WiFiNAT.h>

const char* WIFI_SSID = "your-wifi-name";  // 2.4 GHz only
const char* WIFI_PASS = "your-wifi-password";

void setup() {
  Serial0.begin(115200);
  delay(300);
  RTL8150NAT.begin(WIFI_SSID, WIFI_PASS, &Serial0, RTL8150_BRIDGE);
}

void loop() {
  RTL8150NAT.update();
}
