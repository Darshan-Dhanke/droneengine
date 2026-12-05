#include <WiFi.h>
#include <WiFiUdp.h>

// --- Motor pins (verified by driving each GPIO and watching which prop spins) ---
// DRV #1
#define M1_IN1 25   // bottom-right
#define M1_IN2 26

#define M2_IN1 27   // bottom-left (wired to GPIO27 + GPIO13; GPIO14 is not connected)
#define M2_IN2 13

// DRV #2
#define M3_IN1 32   // top-left
#define M3_IN2 33

#define M4_IN1 18   // top-right
#define M4_IN2 19

// --- Wi-Fi AP ---
const char* ssid     = "ESP32-Drone";
const char* password = "qwertyuiop";

// --- UDP ---
WiFiUDP udp;
const int udpPort = 4210;

// --- PWM / soft start ---
// Switching all four motors from 0 to 100% at the same instant pulls a large
// current spike from the battery, which stalls motors and resets the ESP32.
// Each motor instead ramps up to full duty over ~RAMP_MS.
const int PWM_FREQ = 20000;   // 20 kHz, above hearing
const int PWM_BITS = 8;       // duty 0..255
const int MAX_DUTY = 255;
const unsigned long RAMP_MS = 250;
const unsigned long RAMP_TICK_MS = 5;
const int RAMP_STEP = (MAX_DUTY * RAMP_TICK_MS) / RAMP_MS + 1;

struct Motor { int in1, in2, dir, duty; };
Motor motors[4] = {
  {M1_IN1, M1_IN2, 0, 0},
  {M2_IN1, M2_IN2, 0, 0},
  {M3_IN1, M3_IN2, 0, 0},
  {M4_IN1, M4_IN2, 0, 0},
};

void applyMotor(Motor& m) {
  if (m.dir == 1)       { ledcWrite(m.in1, m.duty); ledcWrite(m.in2, 0); }   // forward
  else if (m.dir == -1) { ledcWrite(m.in1, 0); ledcWrite(m.in2, m.duty); }   // reverse
  else                  { ledcWrite(m.in1, 0); ledcWrite(m.in2, 0); }        // stop
}

// Set a motor's direction; a change of direction restarts its ramp from 0.
void setMotor(int i, int dir) {
  Motor& m = motors[i];
  if (dir != m.dir) {
    m.dir = dir;
    m.duty = 0;
    applyMotor(m);
  }
}

void stopAllMotors() {
  for (int i = 0; i < 4; i++) setMotor(i, 0);
}

unsigned long lastRampMs = 0;
void rampMotors() {
  if (millis() - lastRampMs < RAMP_TICK_MS) return;
  lastRampMs = millis();
  for (int i = 0; i < 4; i++) {
    Motor& m = motors[i];
    if (m.dir != 0 && m.duty < MAX_DUTY) {
      m.duty = min(MAX_DUTY, m.duty + RAMP_STEP);
      applyMotor(m);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  for (int i = 0; i < 4; i++) {
    ledcAttach(motors[i].in1, PWM_FREQ, PWM_BITS);
    ledcAttach(motors[i].in2, PWM_FREQ, PWM_BITS);
    applyMotor(motors[i]);
  }

  WiFi.softAP(ssid, password);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  udp.begin(udpPort);
  Serial.printf("Listening on UDP port %d\n", udpPort);
}

// Failsafe: stop all motors if no packet arrives for this long
const unsigned long FAILSAFE_MS = 500;
unsigned long lastPacketMs = 0;
bool motorsActive = false;

void loop() {
  if (motorsActive && millis() - lastPacketMs > FAILSAFE_MS) {
    stopAllMotors();
    motorsActive = false;
    Serial.println("FAILSAFE: link lost, motors stopped");
  }

  rampMotors();

  int packetSize = udp.parsePacket();
  if (packetSize) {
    char incoming[128];
    int len = udp.read(incoming, 127);
    if (len <= 0) return;
    incoming[len] = '\0';
    lastPacketMs = millis();
    motorsActive = true;

    Serial.println(incoming);

    // Diagnostic: "m=N,d=D" runs only motor N (1-4) in direction D (1/-1/0)
    int mN = 0, mD = 0;
    if (sscanf(incoming, "m=%d,d=%d", &mN, &mD) == 2) {
      for (int i = 0; i < 4; i++) setMotor(i, (i == mN - 1) ? mD : 0);
      return;
    }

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

    setMotor(0, dirF); // Motor 1
    setMotor(1, dirB); // Motor 2
    setMotor(2, dirL); // Motor 3
    setMotor(3, dirR); // Motor 4
  }
}
