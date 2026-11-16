
#include <Servo.h>

Servo testServo;

const int PWM_OUT = 9;
const int PWM_IN = 2;
const int ANALOG_OUT = A0;

const int NEUTRAL_US = 1500;
const int MIN_PULSE_US = 1500;
const int MAX_PULSE_US = 2000;
const int DAC_MAX = 4095;
const int STEP_US = 50;

bool enabled = false;
int commandedPulse = NEUTRAL_US;

void setSafeOutput() {
  commandedPulse = NEUTRAL_US;
  analogWrite(ANALOG_OUT, 0);
}

void setup() {
  Serial.begin(115200);

  pinMode(PWM_IN, INPUT);
  analogWriteResolution(12);

  // Start with PWM generation disabled and analog output at zero.
  analogWrite(ANALOG_OUT, 0);

  Serial.println("PWM-to-analog controller test");
  Serial.println("Commands:");
  Serial.println("E = Enable test");
  Serial.println("S = Stop test");
  Serial.println("+ = Increase command");
  Serial.println("- = Decrease command");
  Serial.println("0 = Set zero speed command");
}

void loop() {
  // Read commands from Serial Monitor.
  if (Serial.available() > 0) {
    char c = Serial.read();

    if (c == 'e' || c == 'E') {
      if (!enabled) {
        commandedPulse = NEUTRAL_US;
        testServo.attach(PWM_OUT);
        testServo.writeMicroseconds(commandedPulse);
        enabled = true;
        Serial.println("Test enabled at zero command.");
      }
    }
    else if (c == 's' || c == 'S') {
      enabled = false;

      if (testServo.attached()) {
        testServo.detach();
      }

      setSafeOutput();
      Serial.println("STOP: PWM disabled; A0 commanded to zero.");
    }
    else if (c == '+') {
      if (enabled) {
        commandedPulse += STEP_US;
        commandedPulse = constrain(
          commandedPulse, MIN_PULSE_US, MAX_PULSE_US
        );
        Serial.println("Command increased.");
      } else {
        Serial.println("Press E first.");
      }
    }
    else if (c == '-') {
      if (enabled) {
        commandedPulse -= STEP_US;
        commandedPulse = constrain(
          commandedPulse, MIN_PULSE_US, MAX_PULSE_US
        );
        Serial.println("Command decreased.");
      } else {
        Serial.println("Press E first.");
      }
    }
    else if (c == '0') {
      commandedPulse = NEUTRAL_US;
      analogWrite(ANALOG_OUT, 0);

      if (enabled) {
        testServo.writeMicroseconds(commandedPulse);
      }

      Serial.println("Zero speed command selected.");
    }
  }

  if (!enabled) {
    analogWrite(ANALOG_OUT, 0);
    delay(20);
    return;
  }

  // Generate the selected PWM pulse.
  testServo.writeMicroseconds(commandedPulse);

  // Measure the looped-back signal.
  unsigned long measuredPulse =
      pulseIn(PWM_IN, HIGH, 40000UL);

  if (measuredPulse < 1400 || measuredPulse > 2100) {
    analogWrite(ANALOG_OUT, 0);
    Serial.println("Invalid PWM: A0 set to zero.");
    delay(100);
    return;
  }

  // Forward-side-only test:
  // 1500 us -> 0 V; 2000 us -> maximum DAC command.
  int forwardUs = constrain(
    (int)measuredPulse - NEUTRAL_US, 0, 500
  );

  int dacValue = (long)forwardUs * DAC_MAX / 500;

  analogWrite(ANALOG_OUT, dacValue);

  Serial.print("PWM: ");
  Serial.print(measuredPulse);
  Serial.print(" us | DAC: ");
  Serial.print(dacValue);
  Serial.print("/4095 | Command: ");
  Serial.println(commandedPulse);

  delay(50);
}
