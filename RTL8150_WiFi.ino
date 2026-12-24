// ESP32-S3 as a Realtek RTL8150 USB Ethernet adapter that shares a WiFi connection through NAT.
//
//   Win98 PC  --USB-->  ESP32-S3 (192.168.7.1, DHCP + NAT)  --2.4 GHz WiFi-->  your router
//
// Arduino IDE settings (needs the esp32 board package 3.x):
//   Board: ESP32S3 Dev Module     USB Mode: USB-OTG (TinyUSB)     USB CDC On Boot: Disabled
//   Upload through the UART port, then plug the OTG port into the PC.
//   Serial monitor (115200) on the UART port shows what is going on.

#include <Arduino.h>
#include "USB.h"
#include "esp_mac.h"
#include "esp32-hal-tinyusb.h"
#include "tusb.h"
#include "device/usbd_pvt.h"
#include <WiFi.h>
#include "esp_netif.h"
#include "freertos/ringbuf.h"

// ---------------------------------------------------------------- YOUR SETTINGS
static const char* WIFI_SSID = "your-wifi-name";  // 2.4 GHz only
static const char* WIFI_PASS = "your-wifi-password";
#define LOG_REGS 0  // set to 1 to log every register access (for debugging the Win98 driver)

// ---------------------------------------------------------------- constants
// The Linux (and probably the Win98) driver use these fixed endpoints.
static const uint8_t EP_IN  = 0x81;  // bulk IN   (adapter -> PC)
static const uint8_t EP_OUT = 0x02;  // bulk OUT  (PC -> adapter)
static const uint8_t EP_INT = 0x83;  // interrupt IN (link status)
static const uint16_t DESC_LEN = 9 + 3 * 7;

// RTL8150 registers (layout of the Linux rtl8150.c driver)
enum : uint16_t {
  REG_IDR = 0x0120, REG_CR = 0x012E, REG_MSR = 0x0137, REG_PHYADD = 0x0138, REG_PHYDAT = 0x0139,
  REG_PHYCNT = 0x013B, REG_BMCR = 0x0140, REG_BMSR = 0x0142, REG_ANAR = 0x0144, REG_ANLP = 0x0146,
  REG_AER = 0x0148, REG_CSCR = 0x014C, REG_IDR_EEPROM = 0x1202
};
enum : uint8_t { MSR_LINK = 0x04, MSR_SPEED = 0x08, MSR_DUPLEX = 0x10, PHY_WRITE = 0x20, PHY_GO = 0x40 };

// ---------------------------------------------------------------- state
static uint8_t hostMac[6];
static uint8_t regs[0x1300];
static volatile bool configured = false;
static bool txBusy = false, intBusy = false;
static uint32_t txStart = 0;               // when the running transfer to the PC began
static volatile uint32_t cntRecover = 0;   // hung transfers that had to be cancelled
alignas(4) static uint8_t rxBuf[1536];
alignas(4) static uint8_t txBuf[1600];
alignas(4) static uint8_t intBuf[8];
alignas(4) static uint8_t ctrlBuf[64];

// frames waiting to be sent to the PC (filled by the network stack, consumed by the USB task)
static RingbufHandle_t toPc;
static esp_netif_t* usbNetif = nullptr;

// events from the USB task to loop(), so Serial is never used inside the USB task
enum : uint8_t { EV_REG_READ = 1, EV_REG_WRITE, EV_CONFIGURED, EV_RESET, EV_UNKNOWN_REQ };
struct Evt {
  uint8_t kind;
  uint16_t a, b;
  uint8_t d[14];
};
static QueueHandle_t evq;
static volatile uint32_t cntOut = 0, cntIn = 0, cntDrop = 0;

static void post(uint8_t kind, uint16_t a = 0, uint16_t b = 0, const uint8_t* d = nullptr, uint8_t dl = 0) {
  Evt e = {};
  e.kind = kind;
  e.a = a;
  e.b = b;
  if (d) memcpy(e.d, d, dl > sizeof(e.d) ? sizeof(e.d) : dl);
  xQueueSend(evq, &e, 0);
}

// ---------------------------------------------------------------- registers
static void put16(uint16_t addr, uint16_t v) {
  regs[addr] = v & 0xFF;
  regs[addr + 1] = v >> 8;
}

static void initRegs() {
  memset(regs, 0, sizeof(regs));
  memcpy(&regs[REG_IDR], hostMac, 6);
  memcpy(&regs[REG_IDR_EEPROM], hostMac, 6);
  regs[REG_MSR] = MSR_LINK | MSR_SPEED | MSR_DUPLEX;
  put16(REG_BMCR, 0x3100);
  put16(REG_BMSR, 0x782D);  // link up, autonegotiation complete
  put16(REG_ANAR, 0x01E1);
  put16(REG_ANLP, 0x41E1);
  put16(REG_CSCR, 0x0008);  // bit 3 = link status
}

static int miiToReg(uint8_t idx) {
  switch (idx) {
    case 0: return REG_BMCR;
    case 1: return REG_BMSR;
    case 4: return REG_ANAR;
    case 5: return REG_ANLP;
    case 6: return REG_AER;
    case 16: return REG_CSCR;
    default: return -1;
  }
}

static void writeRegs(uint16_t addr, const uint8_t* d, uint16_t len) {
  if ((uint32_t)addr + len > sizeof(regs)) return;
  memcpy(&regs[addr], d, len);
  if ((int)addr <= REG_CR && REG_CR < (int)addr + len) regs[REG_CR] &= ~0x11;  // soft reset (bit 4) and EEPROM autoload (bit 0) clear themselves
  if ((int)addr <= REG_PHYCNT && REG_PHYCNT < (int)addr + len) {                // PHY access handshake
    uint8_t v = regs[REG_PHYCNT];
    if (v & PHY_GO) {
      int r = miiToReg(v & 0x1F);
      if (v & PHY_WRITE) {
        if (r >= 0) {
          memcpy(&regs[r], &regs[REG_PHYDAT], 2);
          if (r == REG_BMCR) regs[REG_BMCR + 1] &= 0x7F;  // PHY reset bit clears itself
        }
      } else {
        if (r >= 0) memcpy(&regs[REG_PHYDAT], &regs[r], 2);
        else regs[REG_PHYDAT] = regs[REG_PHYDAT + 1] = 0;
      }
      regs[REG_PHYCNT] &= ~PHY_GO;  // done
    }
  }
}

// ---------------------------------------------------------------- USB helpers
// usbd_edpt_xfer() has a different signature in different TinyUSB versions: use whichever exists
static bool xferSel(bool (*f)(uint8_t, uint8_t, uint8_t*, uint16_t, bool), uint8_t ep, uint8_t* b, uint16_t n) { return f(0, ep, b, n, false); }
static bool xferSel(bool (*f)(uint8_t, uint8_t, uint8_t*, uint16_t), uint8_t ep, uint8_t* b, uint16_t n) { return f(0, ep, b, n); }
static bool xferSel(bool (*f)(uint8_t, uint8_t, uint8_t*, uint32_t, bool), uint8_t ep, uint8_t* b, uint16_t n) { return f(0, ep, b, n, false); }
static bool xferSel(bool (*f)(uint8_t, uint8_t, uint8_t*, uint32_t), uint8_t ep, uint8_t* b, uint16_t n) { return f(0, ep, b, n); }
static bool xfer(uint8_t ep, uint8_t* b, uint16_t n) { return xferSel(&usbd_edpt_xfer, ep, b, n); }

static uint16_t descriptorCb(uint8_t* dst, uint8_t* itf) {
  uint8_t itfnum = *itf;
  *itf += 1;
  uint8_t desc[] = {
      9, 4, itfnum, 0, 3, 0xFF, 0xFF, 0xFF, 0,  // vendor interface, 3 endpoints
      7, 5, EP_IN,  0x02, 0x40, 0x00, 0,        // bulk IN, 64 bytes
      7, 5, EP_OUT, 0x02, 0x40, 0x00, 0,        // bulk OUT, 64 bytes
      7, 5, EP_INT, 0x03, 0x08, 0x00, 8};       // interrupt IN, 8 bytes, 8 ms
  memcpy(dst, desc, sizeof(desc));
  return sizeof(desc);
}

// ---- frames to the PC (USB task) ----
static bool drainQueued = false;  // at most one wake-up from the network stack in the USB event queue

static void drainCb(void*) {
  __atomic_store_n(&drainQueued, false, __ATOMIC_SEQ_CST);
  if (!configured || txBusy || usbd_edpt_busy(0, EP_IN)) return;  // will be called again
  size_t len = 0;
  uint8_t* item = (uint8_t*)xRingbufferReceive(toPc, &len, 0);
  if (!item) return;
  memcpy(txBuf, item, len);
  vRingbufferReturnItem(toPc, item);
  uint16_t n = len;
  if (n < 60) {  // Ethernet minimum frame size
    memset(txBuf + n, 0, 60 - n);
    n = 60;
  }
  if ((n + 4) % 64 == 0) txBuf[n++] = 0;  // avoid a transfer that would need a zero-length packet
  // 4 status bytes follow every received frame. The Windows driver drops the frame unless
  // bit 12 (valid) is set and bits 0-11 hold the transfer length, status bytes included.
  uint16_t status = 0x1000 | (n + 4);
  txBuf[n++] = status & 0xFF;
  txBuf[n++] = status >> 8;
  txBuf[n++] = 0;
  txBuf[n++] = 0;
  if (xfer(EP_IN, txBuf, n)) {
    txBusy = true;
    txStart = millis();
  }
}

// A transfer to the PC that has not finished after 2 s is hung: cancel it and carry on.
static void watchdogCb(void*) {
  if (configured && txBusy && !tud_suspended() && millis() - txStart > 2000) {
    usbd_edpt_stall(0, EP_IN);        // stops the endpoint and flushes its FIFO
    usbd_edpt_clear_stall(0, EP_IN);  // makes it usable again
    txBusy = false;
    cntRecover++;
  }
  drainCb(NULL);
}

static void kickIntCb(void*) {
  if (!configured || intBusy) return;
  memset(intBuf, 0, sizeof(intBuf));
  intBuf[2] = regs[REG_MSR];  // TSR, RSR, MSR, WAKSR, counters
  if (xfer(EP_INT, intBuf, sizeof(intBuf))) intBusy = true;
}

// ---- class driver (USB task) ----
static void drvInit(void) {}
static void drvReset(uint8_t) {
  configured = txBusy = intBusy = false;
  post(EV_RESET);
}
static uint16_t drvOpen(uint8_t rhport, tusb_desc_interface_t const* itf, uint16_t maxLen) {
  TU_VERIFY(itf->bInterfaceClass == TUSB_CLASS_VENDOR_SPECIFIC && itf->bNumEndpoints == 3, 0);
  TU_VERIFY(maxLen >= DESC_LEN, 0);
  uint8_t const* p = tu_desc_next(itf);
  for (int i = 0; i < 3; i++) {
    TU_ASSERT(usbd_edpt_open(rhport, (tusb_desc_endpoint_t const*)p), 0);
    p = tu_desc_next(p);
  }
  txBusy = intBusy = false;
  configured = true;
  xfer(EP_OUT, rxBuf, sizeof(rxBuf));
  post(EV_CONFIGURED);
  return DESC_LEN;
}
static bool drvControl(uint8_t rhport, uint8_t stage, tusb_control_request_t const* req) {
  if (stage != CONTROL_STAGE_SETUP) return true;
  if (req->bmRequestType_bit.direction == TUSB_DIR_IN && req->wLength) {  // e.g. GET_INTERFACE
    static uint8_t zero = 0;
    return tud_control_xfer(rhport, req, &zero, 1);
  }
  return tud_control_status(rhport, req);  // e.g. SET_INTERFACE
}
static bool drvXfer(uint8_t, uint8_t ep, xfer_result_t result, uint32_t len) {
  if (ep == EP_OUT) {  // frame from the PC
    if (result == XFER_RESULT_SUCCESS && len >= 14) {
      cntOut++;
      uint8_t* copy = (uint8_t*)malloc(len);  // the stack frees it through netFree()
      if (copy) {
        memcpy(copy, rxBuf, len);
        esp_netif_receive(usbNetif, copy, len, NULL);
      } else {
        cntDrop++;
      }
    }
    xfer(EP_OUT, rxBuf, sizeof(rxBuf));
  } else if (ep == EP_IN) {
    txBusy = false;
    if (result == XFER_RESULT_SUCCESS) cntIn++;
    drainCb(NULL);  // send the next queued frame
  } else if (ep == EP_INT) {
    intBusy = false;
  }
  return true;
}

extern "C" const usbd_class_driver_t* usbd_app_driver_get_cb(uint8_t* count) {
  static usbd_class_driver_t d;
  static bool built = false;
  if (!built) {
    memset(&d, 0, sizeof(d));
    d.init = &drvInit;
    d.reset = &drvReset;
    d.open = &drvOpen;
    d.control_xfer_cb = &drvControl;
    d.xfer_cb = &drvXfer;
    built = true;
  }
  *count = 1;
  return &d;
}

// Vendor requests from the PC's driver: bRequest 5, wValue = register address.
// (The Arduino core owns tud_vendor_control_xfer_cb and forwards unknown requests to this hook.)
extern "C" bool tinyusb_vendor_control_request_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const* req) {
  if (req->bRequest != 5 || req->wLength > sizeof(ctrlBuf)) {
    if (stage == CONTROL_STAGE_SETUP) post(EV_UNKNOWN_REQ, req->bRequest, req->wValue);
    return false;
  }
  if (req->bmRequestType_bit.direction == TUSB_DIR_IN) {  // read registers
    if (stage != CONTROL_STAGE_SETUP) return true;
    memset(ctrlBuf, 0, sizeof(ctrlBuf));
    if ((uint32_t)req->wValue + req->wLength <= sizeof(regs)) memcpy(ctrlBuf, &regs[req->wValue], req->wLength);
    if (LOG_REGS) post(EV_REG_READ, req->wValue, req->wLength, ctrlBuf, 8);
    return tud_control_xfer(rhport, req, ctrlBuf, req->wLength);
  }
  // write registers
  if (stage == CONTROL_STAGE_SETUP) {
    if (req->wLength == 0) return tud_control_status(rhport, req);
    return tud_control_xfer(rhport, req, ctrlBuf, req->wLength);  // receive the data
  }
  if (stage == CONTROL_STAGE_DATA && req->wLength > 0) {  // data stage finished: apply the write
    writeRegs(req->wValue, ctrlBuf, req->wLength);
    if (LOG_REGS) post(EV_REG_WRITE, req->wValue, req->wLength, ctrlBuf, 8);
  }
  return true;
}

// ---------------------------------------------------------------- network side
// Called by the TCP/IP stack with a frame for the PC.
static esp_err_t netTransmit(void*, void* buf, size_t len) {
  if (!configured || len > 1514) return ESP_OK;
  if (xRingbufferSend(toPc, buf, len, 0) != pdTRUE) cntDrop++;  // queue full: drop, TCP resends
  if (!__atomic_exchange_n(&drainQueued, true, __ATOMIC_SEQ_CST)) usbd_defer_func(drainCb, NULL, false);
  return ESP_OK;
}

static void netFree(void*, void* buf) { free(buf); }

// DNS server that our DHCP server hands to the PC
static void setDns(uint32_t addr) {
  esp_netif_dns_info_t dns = {};
  dns.ip.type = ESP_IPADDR_TYPE_V4;
  dns.ip.u_addr.ip4.addr = addr;
  uint8_t offer = 2;  // OFFER_DNS
  esp_netif_dhcps_option(usbNetif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer, sizeof(offer));
  esp_netif_set_dns_info(usbNetif, ESP_NETIF_DNS_MAIN, &dns);
}

static void startUsbNetwork() {
  static esp_netif_ip_info_t ip;
  ip.ip.addr = ip.gw.addr = ESP_IP4TOADDR(192, 168, 7, 1);
  ip.netmask.addr = ESP_IP4TOADDR(255, 255, 255, 0);

  esp_netif_inherent_config_t base = {};
  base.flags = (esp_netif_flags_t)(ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_AUTOUP);
  base.ip_info = &ip;
  base.if_key = "USB_LAN";
  base.if_desc = "usb";
  base.route_prio = 10;  // lower than WiFi, so WiFi stays the default route
  memcpy(base.mac, hostMac, 6);
  base.mac[5] ^= 0x01;   // our end of the cable needs a different MAC than the PC's end

  esp_netif_driver_ifconfig_t drv = {};
  drv.handle = (void*)1;  // unused, but must not be NULL
  drv.transmit = netTransmit;
  drv.driver_free_rx_buffer = netFree;

  esp_netif_config_t cfg = {};
  cfg.base = &base;
  cfg.driver = &drv;
  cfg.stack = ESP_NETIF_NETSTACK_DEFAULT_ETH;

  usbNetif = esp_netif_new(&cfg);
  configASSERT(usbNetif);
  setDns(ESP_IP4TOADDR(8, 8, 8, 8));  // replaced by the router's DNS once WiFi is up
  esp_netif_action_start(usbNetif, NULL, 0, NULL);
  esp_netif_action_connected(usbNetif, NULL, 0, NULL);
}

static void printMac(const uint8_t* m) { Serial0.printf("%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]); }

static void printEvent(const Evt& e) {
  switch (e.kind) {
    case EV_REG_READ:
      Serial0.printf("reg READ  %04x len %u  -> %02x %02x %02x %02x\n", e.a, e.b, e.d[0], e.d[1], e.d[2], e.d[3]);
      break;
    case EV_REG_WRITE:
      Serial0.printf("reg WRITE %04x len %u  <- %02x %02x %02x %02x\n", e.a, e.b, e.d[0], e.d[1], e.d[2], e.d[3]);
      break;
    case EV_CONFIGURED: Serial0.println("host configured the device"); break;
    case EV_RESET: Serial0.println("USB bus reset"); break;
    case EV_UNKNOWN_REQ: Serial0.printf("UNKNOWN vendor request %u value %04x\n", e.a, e.b); break;
  }
}

void setup() {
  Serial0.begin(115200);
  delay(300);
  evq = xQueueCreate(64, sizeof(Evt));

  esp_efuse_mac_get_default(hostMac);
  hostMac[0] = (hostMac[0] | 0x02) & 0xFE;  // locally administered, unicast
  initRegs();
  Serial0.print("RTL8150 WiFi NAT, adapter MAC ");
  printMac(hostMac);
  Serial0.println();

  // WiFi first (this also starts the TCP/IP stack), then our side of the USB network
  toPc = xRingbufferCreate(32 * 1024, RINGBUF_TYPE_NOSPLIT);
  configASSERT(toPc);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // much lower latency
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  startUsbNetwork();

  USB.VID(0x0BDA);
  USB.PID(0x8150);
  USB.manufacturerName("Realtek");
  USB.productName("USB 10/100 LAN");
  USB.usbClass(0);
  USB.usbSubClass(0);
  USB.usbProtocol(0);
  esp_err_t err = tinyusb_enable_interface(USB_INTERFACE_CUSTOM, DESC_LEN, descriptorCb);
  Serial0.printf("tinyusb_enable_interface: %s\n", esp_err_to_name(err));
  USB.begin();
  Serial0.println("USB started, plug the OTG port into the PC");
}

void loop() {
  Evt e;
  while (xQueueReceive(evq, &e, 0) == pdTRUE) printEvent(e);

  uint32_t now = millis();
  static uint32_t tInt = 0, tStat = 0;
  if (configured && now - tInt >= 1000) {  // link status report on the interrupt endpoint
    tInt = now;
    usbd_defer_func(kickIntCb, NULL, false);
    usbd_defer_func(watchdogCb, NULL, false);
  }

  static bool online = false, natOn = false;
  if (!natOn) natOn = esp_netif_napt_enable(usbNetif) == ESP_OK;

  bool up = WiFi.status() == WL_CONNECTED;
  if (up != online) {
    online = up;
    if (up) {
      uint32_t dns = (uint32_t)WiFi.dnsIP();
      if (dns) {  // restart DHCP so that it offers the new DNS server
        esp_netif_dhcps_stop(usbNetif);
        setDns(dns);
        esp_netif_dhcps_start(usbNetif);
      }
      Serial0.print("WiFi connected, IP ");
      Serial0.println(WiFi.localIP());
    } else {
      Serial0.println("WiFi lost");
    }
  }

  if (now - tStat >= 5000) {
    tStat = now;
    Serial0.printf("wifi %s  nat %s  usb %s  from PC %lu  to PC %lu  dropped %lu  txBusy %d  recovered %lu  heap %u  rssi %d\n",
                   up ? "up" : "down", natOn ? "on" : "OFF", configured ? "up" : "down",
                   (unsigned long)cntOut, (unsigned long)cntIn, (unsigned long)cntDrop,
                   (int)txBusy, (unsigned long)cntRecover, (unsigned)ESP.getFreeHeap(), up ? (int)WiFi.RSSI() : 0);
  }
  delay(5);
}
