// =============================================================================
// REVISED — ESP8266 Wi-Fi/UDP-to-serial bridge
//
// Changes from firmware/as_built_2024:
//  * Forwards ONLY the packet payload to the Arduino. The 2024 version also
//    printed "UDP packet contents: ..." on the same serial line, so the Arduino
//    received every command twice, once wrapped in debug text.
//  * Buffer overflow fixed: a 255-byte packet wrote its terminator to
//    incomingPacket[255], one past the end of the array.
//  * Strips trailing CR/LF from the payload so each command is exactly one line.
//  * Wi-Fi credentials live in wifi_config.h (git-ignored); copy
//    wifi_config.example.h to wifi_config.h and fill it in.
//
// STATUS: not run on hardware (robot handed over in 2024).
// =============================================================================
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>

#include "wifi_config.h"  // defines WIFI_SSID, WIFI_PASSWORD

const unsigned int LOCAL_UDP_PORT = 4210;
const size_t PACKET_BUF_LEN = 64;  // longest command is "Green Light"

WiFiUDP udp;
char packet[PACKET_BUF_LEN];

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
  }
  udp.begin(LOCAL_UDP_PORT);
  // Boot banner: the Arduino discards it as an unknown line.
  Serial.printf("ESP %s:%u\n", WiFi.localIP().toString().c_str(), LOCAL_UDP_PORT);
}

void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize <= 0) return;

  int len = udp.read(packet, PACKET_BUF_LEN - 1);
  if (len <= 0) return;
  packet[len] = '\0';
  while (len > 0 && (packet[len - 1] == '\n' || packet[len - 1] == '\r')) {
    packet[--len] = '\0';
  }
  if (len > 0) {
    Serial.println(packet);
  }
}
