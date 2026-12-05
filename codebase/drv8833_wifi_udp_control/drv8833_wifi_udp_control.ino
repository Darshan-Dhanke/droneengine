#include <WiFi.h>
#include <WiFiUdp.h>

// --- Motor pins ---
// DRV #1
#define M1_IN1 25
#define M1_IN2 26

#define M2_IN1 13
#define M2_IN2 27

// DRV #2
#define M3_IN1 32
#define M3_IN2 33

#define M4_IN1 19
#define M4_IN2 18

// --- Wi-Fi AP ---
const char* ssid     = "ESP32-Drone";
const char* password = "qwertyuiop";

// --- UDP ---
WiFiUDP udp;
const int udpPort = 4210;

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(M1_IN1, OUTPUT); pinMode(M1_IN2, OUTPUT);
  pinMode(M2_IN1, OUTPUT); pinMode(M2_IN2, OUTPUT);
  pinMode(M3_IN1, OUTPUT); pinMode(M3_IN2, OUTPUT);
  pinMode(M4_IN1, OUTPUT); pinMode(M4_IN2, OUTPUT);

  WiFi.softAP(ssid, password);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  udp.begin(udpPort);
  Serial.printf("Listening on UDP port %d\n", udpPort);
}

// --- motor helper ---
void motorControl(int in1, int in2, int dir) {
  if (dir == 1) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }   // forward
  else if (dir == -1) { digitalWrite(in1, LOW); digitalWrite(in2, HIGH); } // reverse
  else { digitalWrite(in1, LOW); digitalWrite(in2, LOW); } // stop
}

// Failsafe: stop all motors if no packet arrives for this long
const unsigned long FAILSAFE_MS = 500;
unsigned long lastPacketMs = 0;
bool motorsActive = false;

void stopAllMotors() {
  motorControl(M1_IN1, M1_IN2, 0);
  motorControl(M2_IN1, M2_IN2, 0);
  motorControl(M3_IN1, M3_IN2, 0);
  motorControl(M4_IN1, M4_IN2, 0);
}

void loop() {
  if (motorsActive && millis() - lastPacketMs > FAILSAFE_MS) {
    stopAllMotors();
    motorsActive = false;
    Serial.println("FAILSAFE: link lost, motors stopped");
  }

  int packetSize = udp.parsePacket();
  if (packetSize) {
    char incoming[128];
    int len = udp.read(incoming, 127);
    if (len <= 0) return;
    incoming[len] = '\0';
    lastPacketMs = millis();
    motorsActive = true;

    Serial.println(incoming);

    float x=0, y=0, z=0, w=0;
    sscanf(incoming, "x=%f,y=%f,z=%f,w=%f", &x, &y, &z, &w);

    // Simple mapping (demo only):
    // y → forward/back
    // x → turn left/right
    // z,w reserved for future (altitude/yaw)
    int dirF = 0, dirB = 0, dirL = 0, dirR = 0;

    if (y < -0.5) {  // forward
      dirF = 1; dirB = 1; dirL = 1; dirR = 1;
    } 
    else if (y > 0.5) { // backward
      dirF = -1; dirB = -1; dirL = -1; dirR = -1;
    } 
    else if (x < -0.5) { // left
      dirF = -1; dirB = 1; dirL = -1; dirR = 1;
    } 
    else if (x > 0.5) { // right
      dirF = 1; dirB = -1; dirL = 1; dirR = -1;
    } 
    else { // stop
      dirF = dirB = dirL = dirR = 0;
    }

    // Apply to motors
    motorControl(M1_IN1, M1_IN2, dirF); // Motor 1
    motorControl(M2_IN1, M2_IN2, dirB); // Motor 2
    motorControl(M3_IN1, M3_IN2, dirL); // Motor 3
    motorControl(M4_IN1, M4_IN2, dirR); // Motor 4
  }
}
