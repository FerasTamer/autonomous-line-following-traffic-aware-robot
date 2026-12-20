// =============================================================================
// AS-BUILT 2024 — ESP8266 Wi-Fi/UDP-to-serial bridge (historical record)
//
// Transcribed from Appendix 8.2 of the graduation report. Restored from the
// machine-translated text: Udp.pressPacket() -> Udp.parsePacket(),
// "int only" -> "int len". The team's hotspot credentials were replaced with
// placeholders. The corrected bridge lives in firmware/revised/.
// =============================================================================
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>

const char* ssid = "YOUR_HOTSPOT_SSID";
const char* password = "YOUR_HOTSPOT_PASSWORD";

WiFiUDP Udp;
unsigned int localUdpPort = 4210;  // local port to listen on
char incomingPacket[255];          // buffer for incoming packets

void setup() {
  Serial.begin(115200);

  // Connect to Wi-Fi
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("WiFi connected");

  // Start UDP
  Udp.begin(localUdpPort);
  Serial.printf("Now listening at IP %s, UDP port %d\n",
                WiFi.localIP().toString().c_str(), localUdpPort);
}

void loop() {
  int packetSize = Udp.parsePacket();
  if (packetSize) {
    // Receive incoming UDP packet
    int len = Udp.read(incomingPacket, 255);
    if (len > 0) {
      incomingPacket[len] = 0;  // Null-terminate the string
    }
    Serial.printf("UDP packet contents: %s\n", incomingPacket);

    // Forward the received string to Arduino Uno via Serial
    Serial.println(incomingPacket);
  }
}
