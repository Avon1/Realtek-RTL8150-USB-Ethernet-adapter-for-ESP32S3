#pragma once
#include <Arduino.h>

// NAT: the PC sits behind the ESP32 on 192.168.7.x.
// Bridge: the PC appears on your router's network itself and gets its address from the router.
enum RTL8150Mode { RTL8150_NAT, RTL8150_BRIDGE };

// Makes an ESP32-S3 look like an RTL8150 USB network card connected through WiFi.
class RTL8150WiFiNAT {
 public:
  // Starts WiFi and USB. Pass a Print (for example &Serial0) to see status messages.
  void begin(const char* ssid, const char* password, Print* log = nullptr, RTL8150Mode mode = RTL8150_NAT);
  // Call this from loop().
  void update();
  // Logs every register access, for debugging a PC driver.
  void setRegisterLog(bool on);
};

extern RTL8150WiFiNAT RTL8150NAT;
