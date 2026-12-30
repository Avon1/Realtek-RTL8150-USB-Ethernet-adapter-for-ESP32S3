# ESP32-RTL8150-WiFi

Turns an ESP32-S3 into a USB "Realtek RTL8150" network card that shares a WiFi connection, so old PCs can get online.

    Old PC --USB--> ESP32-S3 (192.168.7.1, DHCP + NAT) --2.4 GHz WiFi--> router

## Modes
- **NAT** (BasicNAT example): the PC is on a private 192.168.7.x network. Your router sees only the ESP32.
- **Bridge** (BasicBridge example): the PC gets its address from your router and is a normal member of your network. Useful for file sharing and LAN games. It has no NAT protection. Experimental.

## You need
- An ESP32-S3 board with both a UART port and a native USB (OTG) port
- Arduino IDE with the esp32 board package 3.x (compiled with 3.3.0)
- The RTL8150 driver for your operating system (not included)

## Setup
1. Install this library (Sketch > Include Library > Add .ZIP Library) and open the BasicNAT or BasicBridge example.
2. Enter your WiFi name and password.
3. Select ESP32S3 Dev Module, USB Mode "USB-OTG (TinyUSB)", USB CDC On Boot "Disabled".
4. Upload through the UART port, then connect the OTG port to the PC.
5. Install the driver and set TCP/IP to obtain an address automatically.

## Remote logging
If the PC is out of reach of a serial cable, flash the RemoteLog example to the adapter (bridge mode) and LogReceiver to a second ESP32. The log is broadcast over ESP-NOW, unencrypted.

## Status
- Works on Windows 98 and on a newer Windows PC.
- Linux recognised an earlier version; re-test reports are welcome.

## Limitations
- USB full speed, so expect less than 1 MB/s.
- Frames go to the PC one 64-byte USB packet at a time, because larger transfers could hang. A hung transfer is still cancelled after 2 s as a fallback.
- Unplugging while in use can hang the PC; disable the adapter first.
- NAT mode uses the fixed subnet 192.168.7.0/24.
- Bridge mode supports one PC and uses private ESP-IDF WiFi functions, which a future core update could change.

## Note
A hobby project, not affiliated with Realtek. It reports Realtek's USB IDs (0BDA:8150) so that existing drivers load, so do not sell devices using it.
