#include <WiFi.h>
#include <WiFiUdp.h>

// Wi-Fi Access Point credentials
const char* ssid = "ESP32-Drone";
const char* password = "qwertyuiop"; // at least 8 chars

// UDP settings
WiFiUDP udp;
const int udpPort = 4210;

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Start Wi-Fi in Access Point mode
  Serial.println("Starting WiFi Access Point...");
  WiFi.softAP(ssid, password);

  IPAddress IP = WiFi.softAPIP();
  Serial.print("AP IP address: ");
  Serial.println(IP);  // should be 192.168.4.1

  // Start UDP
  udp.begin(udpPort);
  Serial.printf("Listening on UDP port %d\n", udpPort);
}

void loop() {
  int packetSize = udp.parsePacket();
  if (packetSize) {
    char incoming[255];
    int len = udp.read(incoming, 255);
    if (len > 0) {
      incoming[len] = '\0';  // null terminate string
    }
    Serial.print("Received UDP: ");
    Serial.println(incoming);

    // (Optional) send response back to Flutter app
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.print("ESP32 received: ");
    udp.print(incoming);
    udp.endPacket();
  }
}
