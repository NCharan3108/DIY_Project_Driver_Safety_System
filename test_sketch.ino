/*
 * ============================================================================
 *  ADVANCED CAR / TRUCK DRIVER SAFETY SYSTEM — MASTER FIRMWARE
 *  Department of Mechanical Engineering, NIT Silchar
 * ============================================================================
 *
 *  SYSTEM OVERVIEW:
 *  This firmware runs on an ESP32 NodeMCU-32S microcontroller and integrates
 *  drowsiness monitoring, crash/rollover sensing, driver override control,
 *  audible warning, and automated cellular SOS alerting:
 *
 *    1. TCRT5000 IR Eye-Blink Sensor (GPIO 4, Digital D0):
 *       Detects diffuse infrared reflection from a closed eyelid.
 *       - Closure < 3.0s  -> Logged as normal blink (no false alarm).
 *       - Closure >= 3.0s -> Triggers pulsing drowsiness wake-up alarm.
 *
 *    2. GY-521 MPU-6050 6-Axis Accelerometer/Gyro (I2C: SDA=21, SCL=22):
 *       Auto-calibrates level zero-offsets on boot (50 samples).
 *       Continuously computes Roll, Pitch, Total Tilt angle, and G-Force.
 *       - Total Tilt >= 45.0 deg -> Vehicle Rollover detected.
 *       - Total G-Force >= 2.2g  -> High-deceleration collision detected.
 *
 *    3. SW-420 Mechanical Vibration / Shock Sensor (GPIO 5, Hardware ISR):
 *       Uses a hardware RISING-edge interrupt (IRAM_ATTR) so even brief
 *       1–5 ms impact spikes are captured reliably without polling delay.
 *
 *    4. Tactile Push Button (GPIO 19, Internal Pull-Up, Active LOW):
 *       Allows a conscious driver to silence drowsiness alarms or cancel
 *       the 10-second crash countdown before an emergency SMS is dispatched.
 *
 *    5. Piezo Buzzer (GPIO 18) & Status LED (GPIO 2):
 *       Non-blocking tone patterns for boot chime, drowsiness alert,
 *       10-second crash countdown, SMS confirmation, and post-SOS siren.
 *
 *    6. SIM800L GSM Cellular Module (UART2: RX2=16, TX2=17):
 *       Executes AT commands (AT+CMGF=1, AT+CMGS) to send an emergency SMS
 *       with the crash trigger cause and campus Google Maps coordinates.
 * ============================================================================
 */

#include <Wire.h>

// ----------------------------------------------------------------------------
// 1. EMERGENCY CONTACT & HARDWARE PIN CONFIGURATION
// ----------------------------------------------------------------------------
const char* EMERGENCY_PHONE = "+918590577811"; // SOS SMS recipient number

const int PIN_TCRT_EYE = 4;   // TCRT5000 IR Eye Sensor D0 (LOW = eye closed)
const int PIN_SW420    = 5;   // SW-420 Shock Sensor D0 (RISING edge = impact)
const int PIN_SIM_RX   = 16;  // ESP32 UART2 RX2 <- connects to SIM800L TXD
const int PIN_SIM_TX   = 17;  // ESP32 UART2 TX2 -> connects to SIM800L RXD
const int PIN_BUZZER   = 18;  // Piezo Buzzer PWM / tone() output
const int PIN_BUTTON   = 19;  // Emergency Cancel / Silence Push Button (Active LOW)
const int PIN_I2C_SDA  = 21;  // MPU-6050 I2C Data line
const int PIN_I2C_SCL  = 22;  // MPU-6050 I2C Clock line
const int PIN_LED      = 2;   // ESP32 onboard blue status LED

const int MPU_ADDR = 0x68;    // Default I2C address of GY-521 MPU-6050

// ----------------------------------------------------------------------------
// 2. SAFETY THRESHOLDS & TIMING PARAMETERS
// ----------------------------------------------------------------------------
const unsigned long DROWSINESS_LIMIT_MS = 3000;  // 3.0s continuous closure -> alarm
const float ROLLOVER_TILT_THRESHOLD     = 45.0;  // Rollover angle limit (degrees)
const float CRASH_G_FORCE_THRESHOLD     = 2.2;   // Impact deceleration limit (g)
const unsigned long CRASH_COUNTDOWN_MS  = 10000; // 10.0s driver cancel window

// ----------------------------------------------------------------------------
// 3. HARDWARE INTERRUPT (ISR) FOR SW-420 SHOCK SENSOR
// ----------------------------------------------------------------------------
volatile bool shockLatched = false;          // Set immediately on impact pulse
volatile unsigned long shockEdgeCount = 0;   // Cumulative shock pulse counter

void IRAM_ATTR onShockISR() {
  shockLatched = true;
  shockEdgeCount++;
}

// ----------------------------------------------------------------------------
// 4. RUNTIME STATE & CALIBRATION VARIABLES
// ----------------------------------------------------------------------------
float baseAccX = 0.0, baseAccY = 0.0, baseAccZ = 1.0; // MPU-6050 boot zero-offsets
bool mpuDetected     = false;
bool simDetected     = false;
bool simNetworkReady = false;
long simBaud         = 9600;

// Drowsiness state tracking
unsigned long eyeClosedStartTime = 0;
bool isEyeClosed     = false;
bool drowsinessAlarm = false;

// Crash & SOS countdown state tracking
bool crashDetected          = false;
unsigned long crashStartTime = 0;
bool sosDispatched          = false;
String lastCrashReason      = "IMPACT/ROLLOVER";
unsigned long lastShockFlashMs = 0;
unsigned long lastCancelMs     = 0;

// Non-blocking buzzer state tracker
bool buzzerToneActive = false;
int lastBuzzerFreq    = 0;

// ----------------------------------------------------------------------------
// 5. BUZZER HELPER FUNCTIONS (NON-BLOCKING + STATUS CHIMES)
// ----------------------------------------------------------------------------
void setBuzzer(int freqHz) {
  if (freqHz <= 0) {
    if (buzzerToneActive) {
      noTone(PIN_BUZZER);
      buzzerToneActive = false;
      lastBuzzerFreq = 0;
    }
  } else if (!buzzerToneActive || lastBuzzerFreq != freqHz) {
    tone(PIN_BUZZER, freqHz);
    buzzerToneActive = true;
    lastBuzzerFreq = freqHz;
  }
}

void playWelcome() {
  tone(PIN_BUZZER, 2000, 100); delay(120);
  tone(PIN_BUZZER, 2800, 150); delay(180);
  noTone(PIN_BUZZER);
}

void playCancelTone() {
  setBuzzer(0);
  tone(PIN_BUZZER, 1800, 80);  delay(100);
  tone(PIN_BUZZER, 1400, 120); delay(150);
  noTone(PIN_BUZZER);
}

void playSmsSuccessTone() {
  tone(PIN_BUZZER, 2600, 80);  delay(100);
  tone(PIN_BUZZER, 3000, 80);  delay(100);
  tone(PIN_BUZZER, 3400, 140); delay(160);
  noTone(PIN_BUZZER);
}

void playSmsFailTone() {
  tone(PIN_BUZZER, 500, 350);  delay(380);
  noTone(PIN_BUZZER);
}

// ----------------------------------------------------------------------------
// 6. SIM800L GSM CELLULAR COMMUNICATION (UART2)
// ----------------------------------------------------------------------------

// Sends an AT command terminated with '\r' and collects the modem response
String sendAT(const char* cmd, unsigned long timeoutMs = 1500) {
  while (Serial2.available()) Serial2.read(); // Flush stale buffer bytes
  Serial2.print(cmd);
  Serial2.print('\r');

  String resp = "";
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (Serial2.available()) {
      resp += (char)Serial2.read();
    }
    if (resp.indexOf("OK") != -1 || resp.indexOf("ERROR") != -1 || resp.indexOf(">") != -1) {
      delay(50);
      while (Serial2.available()) resp += (char)Serial2.read();
      break;
    }
    delay(10);
  }
  resp.trim();
  return resp;
}

// Auto-detects SIM800L baud rate (9600/115200) and reports SIM & tower status
bool ensureSIMReady(bool verbose = true) {
  if (!simDetected) {
    const long bauds[] = {9600, 115200};
    for (int b = 0; b < 2 && !simDetected; b++) {
      Serial2.begin(bauds[b], SERIAL_8N1, PIN_SIM_RX, PIN_SIM_TX);
      delay(120);
      for (int attempt = 0; attempt < 2; attempt++) {
        String r = sendAT("AT", 500);
        if (r.indexOf("OK") != -1) {
          simDetected = true;
          simBaud = bauds[b];
          break;
        }
        delay(100);
      }
    }
  }

  if (!simDetected) {
    if (verbose) {
      Serial.println("NOT RESPONDING (needs 3.7-4.2V battery power + common GND + TXD->16, RXD->17).");
    }
    return false;
  }

  sendAT("AT+CMEE=2", 600); // Enable verbose human-readable SIM error messages
  String creg = sendAT("AT+CREG?", 1000);
  simNetworkReady = (creg.indexOf(",1") != -1 || creg.indexOf(",5") != -1);

  if (verbose) {
    Serial.print("DETECTED! [OK] @ ");
    Serial.print(simBaud);
    Serial.println(" baud");
    String cpin = sendAT("AT+CPIN?", 1000);
    Serial.print("    SIM Card (CPIN): ");
    Serial.println(cpin.indexOf("READY") != -1 ? "ACCEPTED & READY! [OK]" : cpin);
    sendAT("AT+CMGF=1", 800); // Set SMS text mode
    String csq  = sendAT("AT+CSQ", 800);
    String cops = sendAT("AT+COPS?", 1000);
    Serial.print("    Signal (CSQ)   : "); Serial.println(csq);
    Serial.print("    Network (CREG) : "); Serial.println(creg);
    Serial.print("    Operator (COPS): "); Serial.println(cops);
    Serial.print("    SOS Recipient  : "); Serial.println(EMERGENCY_PHONE);
  }
  return true;
}

// Non-blocking background SIM registration check (catches SIM800L after slow boot on battery)
void pollSIMBackground(unsigned long now) {
  if (simNetworkReady || crashDetected || drowsinessAlarm) return;

  static unsigned long lastPollMs = 0;
  static bool awaitingReply = false;
  static int baudIdx = 0;

  if (!awaitingReply && (now - lastPollMs >= 4000)) {
    lastPollMs = now;
    if (!simDetected) {
      long targetBaud = (baudIdx == 0) ? 9600 : 115200;
      baudIdx = 1 - baudIdx;
      Serial2.begin(targetBaud, SERIAL_8N1, PIN_SIM_RX, PIN_SIM_TX);
      simBaud = targetBaud;
      while (Serial2.available()) Serial2.read();
      Serial2.print("AT\r");
    } else {
      while (Serial2.available()) Serial2.read();
      Serial2.print("AT+CREG?\r");
    }
    awaitingReply = true;
  } else if (awaitingReply && (now - lastPollMs >= 250)) {
    awaitingReply = false;
    String r = "";
    while (Serial2.available()) r += (char)Serial2.read();
    if (!simDetected && r.indexOf("OK") != -1) {
      simDetected = true;
      Serial.print("\n[OK] SIM800L powered on & detected @ ");
      Serial.print(simBaud);
      Serial.println(" baud!");
      sendAT("AT+CMEE=2", 500);
      sendAT("AT+CMGF=1", 600);
    } else if (simDetected && (r.indexOf(",1") != -1 || r.indexOf(",5") != -1)) {
      simNetworkReady = true;
      Serial.println("\n[OK] SIM800L registered on cellular tower! SMS READY.");
      tone(PIN_BUZZER, 3200, 70);
      delay(90);
      noTone(PIN_BUZZER);
    }
  }
}

// Dispatches real emergency SMS over GSM when 10-second countdown expires
void sendEmergencySMS(const String& reason) {
  setBuzzer(0);
  ensureSIMReady(false);

  String msg = "EMERGENCY ALERT! Driver Safety System detected " + reason +
               ". Driver unresponsive for 10s. Location (NIT Silchar): "
               "https://maps.google.com/?q=24.7577,92.7923";

  Serial.println("\n[!!! EMERGENCY SOS DISPATCHED !!!]");
  Serial.print(">> Target Number: "); Serial.println(EMERGENCY_PHONE);
  Serial.print(">> SMS Body     : "); Serial.println(msg);

  String atResp = sendAT("AT", 800);
  Serial.print(">> AT Check      : "); Serial.println(atResp.length() > 0 ? atResp : "NO RESPONSE");
  sendAT("AT+CMGF=1", 1000); // Ensure SMS text mode

  String cmgsCmd = String("AT+CMGS=\"") + EMERGENCY_PHONE + "\"";
  String prompt = sendAT(cmgsCmd.c_str(), 2500);
  Serial.print(">> SIM800L Prompt: "); Serial.println(prompt.length() > 0 ? prompt : "(no '>' prompt)");

  Serial2.print(msg);
  delay(200);
  Serial2.write(26); // ASCII 26 (Ctrl+Z) transmits the SMS

  String reply = "";
  unsigned long start = millis();
  while (millis() - start < 7000) {
    while (Serial2.available()) reply += (char)Serial2.read();
    if (reply.indexOf("+CMGS:") != -1 || reply.indexOf("ERROR") != -1) {
      delay(150);
      while (Serial2.available()) reply += (char)Serial2.read();
      break;
    }
    delay(20);
  }
  reply.trim();
  Serial.print(">> SIM800L Reply : ");
  Serial.println(reply.length() > 0 ? reply : "(No reply - verify 2G SIM, TX/RX wires & battery 2A power)");
  Serial.println();

  if (reply.indexOf("+CMGS:") != -1) {
    playSmsSuccessTone(); // 3 rising beeps -> SMS delivered to network!
  } else {
    playSmsFailTone();    // 1 low beep -> Modem/SIM error
  }
}

// ----------------------------------------------------------------------------
// 7. MPU-6050 6-AXIS ACCELEROMETER CALIBRATION & READING (I2C)
// ----------------------------------------------------------------------------

// Averages 50 resting accelerometer readings to establish horizontal level (0 deg)
void calibrateMPU() {
  if (!mpuDetected) return;
  Serial.print("[*] Calibrating MPU-6050 on flat surface (keep still)... ");
  long sumX = 0, sumY = 0, sumZ = 0;
  const int SAMPLES = 50;

  for (int i = 0; i < SAMPLES; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B); // ACCEL_XOUT_H register
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6, (uint8_t)true);

    if (Wire.available() >= 6) {
      sumX += (int16_t)((Wire.read() << 8) | Wire.read());
      sumY += (int16_t)((Wire.read() << 8) | Wire.read());
      sumZ += (int16_t)((Wire.read() << 8) | Wire.read());
    }
    delay(20);
  }

  // Raw sensitivity at +/-2g default scale is 16384 LSB/g
  baseAccX = (sumX / (float)SAMPLES) / 16384.0;
  baseAccY = (sumY / (float)SAMPLES) / 16384.0;
  baseAccZ = (sumZ / (float)SAMPLES) / 16384.0;

  Serial.println("DONE! [OK]");
  Serial.print("    Zero-Offsets -> X: "); Serial.print(baseAccX, 2);
  Serial.print("g | Y: ");                 Serial.print(baseAccY, 2);
  Serial.print("g | Z: ");                 Serial.print(baseAccZ, 2);
  Serial.println("g");
}

// Reads X/Y/Z acceleration in g's and computes Roll, Pitch, and Total Tilt (deg)
void readMPU(float &accX, float &accY, float &accZ, float &roll, float &pitch, float &totalTilt) {
  if (!mpuDetected) {
    accX = accY = accZ = roll = pitch = totalTilt = 0.0;
    return;
  }

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6, (uint8_t)true);

  if (Wire.available() >= 6) {
    int16_t rawX = (Wire.read() << 8) | Wire.read();
    int16_t rawY = (Wire.read() << 8) | Wire.read();
    int16_t rawZ = (Wire.read() << 8) | Wire.read();

    accX = (rawX / 16384.0) - baseAccX;
    accY = (rawY / 16384.0) - baseAccY;
    accZ = (rawZ / 16384.0);

    // Convert gravity vector components to Euler tilt angles (rad -> deg: 57.2958)
    roll      = atan2(accY, sqrt(accX * accX + accZ * accZ)) * 57.2958;
    pitch     = atan2(-accX, sqrt(accY * accY + accZ * accZ)) * 57.2958;
    totalTilt = sqrt(roll * roll + pitch * pitch);
  }
}

// ----------------------------------------------------------------------------
// 8. SYSTEM INITIALIZATION (RUNS ONCE ON POWER-UP)
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(400);

  // Configure GPIO directions
  pinMode(PIN_TCRT_EYE, INPUT);
  pinMode(PIN_SW420, INPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP); // Internal pull-up: reads LOW when pressed
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  noTone(PIN_BUZZER);
  digitalWrite(PIN_LED, LOW);

  Serial.println("\n======================================================================");
  Serial.println("  ADVANCED CAR/TRUCK DRIVER SAFETY SYSTEM - MASTER FIRMWARE           ");
  Serial.println("  NIT Silchar - Department of Mechanical Engineering                  ");
  Serial.println("======================================================================");

  // Step 1: Wake up and calibrate MPU-6050 over I2C
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() == 0) {
    mpuDetected = true;
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1 register -> write 0 to wake from sleep
    Wire.write(0);
    Wire.endTransmission(true);
    Serial.println("[OK] MPU-6050 6-Axis Motion Sensor: DETECTED at 0x68!");
    calibrateMPU();
  } else {
    Serial.println("[!] MPU-6050 I2C not responding. Running with SW-420 & Eye Sensor.");
  }

  // Step 2: Probe SIM800L cellular module on UART2
  Serial.print("[*] Checking SIM800L GSM Module (RX2=16, TX2=17)... ");
  ensureSIMReady(true);

  // Step 3: Attach hardware interrupt for SW-420 after startup settles
  delay(200);
  shockLatched = false;
  shockEdgeCount = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_SW420), onShockISR, RISING);

  Serial.println("[OK] System Armed! USB Telemetry & Standalone Battery Mode Ready.");
  Serial.println("     [Button]=Silence/Cancel | [S]=Test SMS | [C]=Check SIM | [R]=Reset");
  Serial.println("----------------------------------------------------------------------\n");

  playWelcome();
}

// ----------------------------------------------------------------------------
// 9. MAIN REAL-TIME MONITORING LOOP (NON-BLOCKING)
// ----------------------------------------------------------------------------
void loop() {
  unsigned long now = millis();

  // Quietly detect SIM800L network lock in background (useful when booted on battery)
  pollSIMBackground(now);

  // Handle interactive Serial Monitor commands for live lab demonstration
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'S' || c == 's') {
      Serial.println("\n[*] Manual Test SMS triggered from Serial Monitor...");
      sendEmergencySMS("MANUAL DEMO TEST");
    } else if (c == 'C' || c == 'c') {
      Serial.print("\n[*] Checking SIM800L GSM Module... ");
      simDetected = false;
      ensureSIMReady(true);
    } else if (c == 'B' || c == 'b') {
      Serial.println("[DEMO] Buzzer Test Beep!");
      tone(PIN_BUZZER, 2500, 180);
      delay(200);
      noTone(PIN_BUZZER);
    } else if (c == 'R' || c == 'r') {
      shockEdgeCount = 0;
      shockLatched = false;
      calibrateMPU();
    }
  }

  // --- Read All Sensors ---
  int eyeState    = digitalRead(PIN_TCRT_EYE); // LOW = eyelid closed
  int shockPinNow = digitalRead(PIN_SW420);
  bool shockPulse = shockLatched;              // Read & reset ISR impact latch
  shockLatched    = false;
  if (shockPulse || shockPinNow == HIGH) lastShockFlashMs = now;
  int buttonState = digitalRead(PIN_BUTTON);   // LOW = button pressed

  float ax = 0, ay = 0, az = 0, roll = 0, pitch = 0, tilt = 0;
  readMPU(ax, ay, az, roll, pitch, tilt);
  float totalG = sqrt(ax * ax + ay * ay + az * az);

  // --- 1. Driver Override / Emergency Cancel Push Button ---
  if (buttonState == LOW && (now - lastCancelMs > 500)) {
    if (crashDetected || drowsinessAlarm || sosDispatched) {
      lastCancelMs    = now;
      crashDetected   = false;
      drowsinessAlarm = false;
      sosDispatched   = false;
      isEyeClosed     = false;
      shockLatched    = false;
      digitalWrite(PIN_LED, LOW);

      Serial.println("\n[OK] BUTTON PRESSED -> ALL ALARMS SILENCED & CANCELLED!");
      playCancelTone();
      delay(250);
      shockLatched = false; // Ignore mechanical tap from pressing the button
    }
  }

  // --- 2. Crash & Rollover Detection (SW-420 Shock + MPU-6050 Tilt/G-Force) ---
  bool ignoreShockBriefly = (now - lastCancelMs < 600);
  bool severeShock   = !ignoreShockBriefly && (shockPulse || shockPinNow == HIGH);
  bool rolloverEvent = !ignoreShockBriefly && (mpuDetected && tilt >= ROLLOVER_TILT_THRESHOLD);
  bool highImpact    = !ignoreShockBriefly && (mpuDetected && totalG >= CRASH_G_FORCE_THRESHOLD);

  if ((severeShock || rolloverEvent || highImpact) && !crashDetected) {
    crashDetected  = true;
    crashStartTime = now;
    if (severeShock) {
      lastCrashReason = "SEVERE IMPACT (SW-420 SHOCK)";
    } else if (rolloverEvent) {
      lastCrashReason = "VEHICLE ROLLOVER (" + String(tilt, 1) + " deg)";
    } else {
      lastCrashReason = "HIGH-G COLLISION (" + String(totalG, 2) + "g)";
    }
    Serial.print("\n[!!! IMPACT / ROLLOVER DETECTED: ");
    Serial.print(lastCrashReason);
    Serial.println(" -> 10s Countdown Started! !!!]");
  }

  // --- 3. Drowsiness Detection (TCRT5000 Eye Closure >= 3.0s) ---
  float eyeClosedSec = 0.0;
  if (eyeState == LOW) {
    if (!isEyeClosed) {
      isEyeClosed = true;
      eyeClosedStartTime = now;
    } else {
      unsigned long duration = now - eyeClosedStartTime;
      eyeClosedSec = duration / 1000.0;
      if (duration >= DROWSINESS_LIMIT_MS && !drowsinessAlarm) {
        drowsinessAlarm = true;
        Serial.println("\n[ALARM] DROWSINESS DETECTED! (> 3.0s) WAKE UP!");
      }
    }
  } else {
    if (isEyeClosed) {
      unsigned long totalBlink = now - eyeClosedStartTime;
      if (totalBlink < DROWSINESS_LIMIT_MS) {
        Serial.print("[Blink] Normal: ");
        Serial.print(totalBlink);
        Serial.println("ms (Driver awake)");
      } else {
        Serial.println("[OK] Driver Opened Eyes! Drowsiness Alarm Cleared.");
      }
      isEyeClosed     = false;
      drowsinessAlarm = false;
    }
  }

  // --- 4. Non-Blocking Alarm Priority State Machine ---
  // Priority: Crash Countdown / SOS Siren > Drowsiness Alarm > Armed Idle
  String sysState = "ARMED";

  if (crashDetected && !sosDispatched) {
    unsigned long elapsed = now - crashStartTime;
    if (elapsed < CRASH_COUNTDOWN_MS) {
      int remaining = (CRASH_COUNTDOWN_MS - elapsed) / 1000 + 1;
      sysState = "COUNTDOWN(" + String(remaining) + "s)";
      bool pulseOn = (now % 240) < 120;
      setBuzzer(pulseOn ? 3000 : 0);
      digitalWrite(PIN_LED, pulseOn ? HIGH : LOW);
    } else {
      sosDispatched = true;
      sysState = "SOS_SENT";
      sendEmergencySMS(lastCrashReason);
    }
  } else if (sosDispatched) {
    sysState = "SOS_SIREN";
    bool highPhase = (now % 400) < 200;
    setBuzzer(highPhase ? 3200 : 2400);
    digitalWrite(PIN_LED, highPhase ? HIGH : LOW);
  } else if (drowsinessAlarm) {
    sysState = "DROWSY_ALARM!";
    bool pulseOn = (now % 200) < 120;
    setBuzzer(pulseOn ? 2500 : 0);
    digitalWrite(PIN_LED, pulseOn ? HIGH : LOW);
  } else {
    setBuzzer(0);
    digitalWrite(PIN_LED, isEyeClosed ? HIGH : LOW);
  }

  // --- 5. Live Sensor Telemetry Output (every 300 ms) ---
  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 300) {
    lastPrint = now;
    bool recentShock = (lastShockFlashMs > 0 && (now - lastShockFlashMs) < 1000);
    Serial.print("STATE:");      Serial.print(sysState);
    Serial.print(" | EYE:");     Serial.print(isEyeClosed ? "CLOSED(" : "OPEN(");
    Serial.print(eyeClosedSec, 1); Serial.print("s)");
    Serial.print(" | SHOCK:");   Serial.print(recentShock ? "IMPACT!" : "OK");
    Serial.print("[#");          Serial.print(shockEdgeCount); Serial.print("]");
    Serial.print(" | BTN:");     Serial.print(buttonState == LOW ? "DOWN" : "UP");
    if (mpuDetected) {
      Serial.print(" | R:");     Serial.print(roll, 1);
      Serial.print(" P:");       Serial.print(pitch, 1);
      Serial.print(" TILT:");    Serial.print(tilt, 1); Serial.print("deg");
      Serial.print(" G:");       Serial.print(totalG, 2); Serial.print("g");
    }
    Serial.print(" | SIM:");
    Serial.println(simNetworkReady ? "NET_OK" : (simDetected ? "AT_OK" : "OFF"));
  }

  delay(15);
}
