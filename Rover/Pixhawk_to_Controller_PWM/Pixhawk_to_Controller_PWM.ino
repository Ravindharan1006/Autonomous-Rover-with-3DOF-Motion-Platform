// Pixhawk -> Arduino Uno R4 -> ZS-X11H V2
// Input:  Pixhawk MAIN OUT 1 signal -> D2
// Output: Arduino A0 DAC -> controller 0-5V
// Ground: Arduino GND -> controller GND

const int PWM_IN = 2;
const int ANALOG_OUT = A0;

const int NEUTRAL_US = 1500;
const int MIN_VALID_US = 1000;
const int MAX_VALID_US = 2000;

// Limit initial testing to approximately 1 V,
// assuming a 5 V full-scale DAC.
const int DAC_MAX = 4095;
const int DAC_TEST_LIMIT = 819;

const unsigned long PWM_TIMEOUT_US = 30000UL;

bool enabled = false;
unsigned long lastPrintMs = 0;

void safeOutput() {
  analogWrite(ANALOG_OUT, 0);
}

void setup() {
  Serial.begin(115200);

  pinMode(PWM_IN, INPUT);
  analogWriteResolution(12);
  safeOutput();

  Serial.println("Pixhawk to ZS-X11H analog test");
  Serial.println("D2 = PWM input, A0 = DAC output");
  Serial.println("E = enable analog output");
  Serial.println("S = stop and set A0 to zero");
  Serial.println("Output limit: approximately 1 V");
  Serial.println("Controller motor power must remain OFF during wiring.");
}

void loop() {
  // Serial safety commands
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == 'e' || c == 'E') {
      enabled = true;
      safeOutput();
      Serial.println("Enabled. Output starts at zero.");
    }

    if (c == 's' || c == 'S') {
      enabled = false;
      safeOutput();
      Serial.println("STOP: output disabled; A0 = 0.");
    }
  }

  // Read actual Pixhawk PWM
  unsigned long pulseUs =
      pulseIn(PWM_IN, HIGH, PWM_TIMEOUT_US);

  if (pulseUs < MIN_VALID_US || pulseUs > MAX_VALID_US) {
    safeOutput();

    if (millis() - lastPrintMs >= 500) {
      lastPrintMs = millis();
      Serial.println("Missing/invalid PWM: A0 = 0 V command");
    }
    return;
  }

  // Forward-only mapping:
  // <= 1500 us -> zero command
  // 2000 us -> limited test output
  int forwardUs = constrain(
      (int)pulseUs - NEUTRAL_US, 0, 500
  );

  int dacValue =
      (long)forwardUs * DAC_TEST_LIMIT / 500;

  if (!enabled) {
    safeOutput();
  } else {
    analogWrite(ANALOG_OUT, dacValue);
  }

  if (millis() - lastPrintMs >= 200) {
    lastPrintMs = millis();

    Serial.print("PWM: ");
    Serial.print(pulseUs);
    Serial.print(" us | DAC command: ");
    Serial.print(enabled ? dacValue : 0);
    Serial.print(" / ");
    Serial.print(DAC_MAX);
    Serial.print(" | Enabled: ");
    Serial.println(enabled ? "YES" : "NO");
  }
}