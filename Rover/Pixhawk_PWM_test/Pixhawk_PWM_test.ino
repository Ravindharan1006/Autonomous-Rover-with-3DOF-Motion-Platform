#include <Servo.h>

Servo testServo;

const byte PWM_OUT = 9;
const byte PWM_IN  = 2;

volatile unsigned long riseTime = 0;
volatile unsigned long pulseWidth = 0;
volatile bool pulseReady = false;

void onChange() {
  if (digitalRead(PWM_IN) == HIGH) {
    riseTime = micros();
  } else {
    unsigned long width = micros() - riseTime;

    if (width >= 750 && width <= 2250) {
      pulseWidth = width;
      pulseReady = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PWM_IN, INPUT);

  testServo.attach(PWM_OUT);
  testServo.writeMicroseconds(1500);

  attachInterrupt(
    digitalPinToInterrupt(PWM_IN),
    onChange,
    CHANGE
  );

  Serial.println("PWM loopback diagnostic");
}

void loop() {
  static unsigned long lastPrint = 0;

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();

    noInterrupts();
    unsigned long width = pulseWidth;
    bool ready = pulseReady;
    pulseReady = false;
    interrupts();

    if (ready) {
      Serial.print("Pulse: ");
      Serial.print(width);
      Serial.println(" us");
    } else {
      Serial.println("No valid pulse received");
    }
  }
}