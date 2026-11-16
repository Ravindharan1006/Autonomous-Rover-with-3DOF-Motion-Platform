/*
  Arduino Uno R4 -> ZS-X11H V2
  Speed: A0 DAC -> verified 0-5V input
  Direction: D7 -> DIR
  Stop/enable: D8 -> STOP (active LOW)
  Brake: D6 -> BRAKE (active HIGH)

  Verify input logic and wiring before powering the motor.
*/

const int SPEED_DAC_PIN = A0;
const int DIR_PIN       = 7;
const int STOP_PIN      = 8;
const int BRAKE_PIN     = 6;

bool driveEnabled = false;
int speedPercent = 0;

void setSpeed(int percent) {
  speedPercent = constrain(percent, 0, 100);

  // 12-bit DAC command: 0 to 4095
  int dacValue = map(speedPercent, 0, 100, 0, 4095);
  analogWrite(SPEED_DAC_PIN, dacValue);

  Serial.print("Speed command: ");
  Serial.print(speedPercent);
  Serial.println("%");
}

void stopDrive() {
  setSpeed(0);
  digitalWrite(STOP_PIN, LOW);  // STOP active LOW
  digitalWrite(BRAKE_PIN, LOW); // Brake inactive
  driveEnabled = false;
  Serial.println("Drive stopped");
}

void setup() {
  Serial.begin(115200);

  analogWriteResolution(12);

  pinMode(DIR_PIN, OUTPUT);
  pinMode(STOP_PIN, OUTPUT);
  pinMode(BRAKE_PIN, OUTPUT);

  digitalWrite(DIR_PIN, HIGH);
  digitalWrite(BRAKE_PIN, LOW);
  digitalWrite(STOP_PIN, LOW);

  analogWrite(SPEED_DAC_PIN, 0);

  Serial.println("ZS-X11H motor test");
  Serial.println("e = enable drive");
  Serial.println("s = stop drive");
  Serial.println("+ = increase speed by 5%");
  Serial.println("- = decrease speed by 5%");
  Serial.println("f = default direction");
  Serial.println("r = reverse direction");

  Serial.println("Drive is stopped. Send e to enable.");
}

void loop() {
  if (!Serial.available()) {
    return;
  }

  char cmd = Serial.read();

  switch (cmd) {
    case 'e':
      setSpeed(0);
      digitalWrite(BRAKE_PIN, LOW);
      digitalWrite(STOP_PIN, HIGH);
      driveEnabled = true;
      Serial.println("Drive enabled at zero speed");
      break;

    case 's':
      stopDrive();
      break;

    case '+':
      if (driveEnabled) {
        setSpeed(min(speedPercent + 5, 20));
      } else {
        Serial.println("Enable drive first");
      }
      break;

    case '-':
      if (driveEnabled) {
        setSpeed(max(speedPercent - 5, 0));
      }
      break;

    case 'f':
      if (speedPercent == 0) {
        digitalWrite(DIR_PIN, HIGH);
        Serial.println("Default direction selected");
      } else {
        Serial.println("Stop the motor before changing direction");
      }
      break;

    case 'r':
      if (speedPercent == 0) {
        digitalWrite(DIR_PIN, LOW);
        Serial.println("Reverse direction selected");
      } else {
        Serial.println("Stop the motor before changing direction");
      }
      break;
  }
}
