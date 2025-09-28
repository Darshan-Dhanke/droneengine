// DRV8833 Motor Driver Test with Debug Prints
#define IN1  27
#define IN2  14

void setup() {
  Serial.begin(115200);
  delay(1000); // give serial time to start
  Serial.println("Starting DRV8833 Test...");

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  Serial.println("Pins initialized as OUTPUT.");
}

void loop() {
  // Forward
  Serial.println("Motor: FORWARD");
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  delay(5000);

  // Reverse
  Serial.println("Motor: REVERSE");
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  delay(5000);

  // Stop
  Serial.println("Motor: STOP");
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  delay(5000);
}
