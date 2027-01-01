// Go with the Flow - rotational viscometer
// Arduino Uno/Nano + N20 gear motor with encoder + MX1508 + 16x2 I2C LCD (0x27)
//
// Viscosity:  mu = K * (1/rpm - 1/rpmAir)
//
// WIRING
//   MX1508 IN1 -> D10,  IN2 -> D11
//   Encoder A  -> D2,   B   -> D4
//   LCD SDA    -> A4,   SCL -> A5
//   DS18B20 DATA -> D7,  VCC -> 5V,  GND -> GND,  4.7k between DATA and 5V
//   Motor supply from the adapter (2-10 V), GND shared with the Arduino
//
// SERIAL MONITOR (9600 baud)
//   a       measure the speed in air (do this first, takes 2 min)
//   g       calibrate in pure glycerin (temperature read from the sensor)
//   c 950   calibrate in a fluid of known viscosity (mPa.s)
//   v 950   check the error with a known fluid
//   m       new sample (restart the average)
//   k       show the constants
//   p 200   set motor PWM (60-255), erases calibration
//   s       stop / start
//   r       erase calibration

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>
#include <OneWire.h>
#include <DallasTemperature.h>

const uint8_t ENC_A = 2, ENC_B = 4;
const uint8_t IN1 = 10, IN2 = 11;
const uint8_t TEMP_PIN = 6;

const float ENC_PPR        = 7.0;
const float GEAR_RATIO     = 100.0;
const float COUNTS_PER_REV = ENC_PPR * 4.0 * GEAR_RATIO;

const uint8_t DEFAULT_PWM = 200;
const float   MIN_RPM     = 1.0;
const unsigned long SPLASH_MS = 3000;
const unsigned long KICK_MS   = 300;
const unsigned long SETTLE_MS = 5000;
const unsigned long WINDOW_US = 20000000UL;  // 20 s
const uint8_t CAL_WINDOWS = 6;               // 2 min per calibration step
const uint8_t AVG_WINDOWS = 15;              // sample average, last 5 min

LiquidCrystal_I2C lcd(0x27, 16, 2);
OneWire oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);

struct Calib {
  uint16_t magic;
  uint8_t  pwm;
  uint8_t  points;
  float    rpmAir;
  float    sdAir;
  float    sxy, sxx;
};
const uint16_t MAGIC = 0x5644;   // changed: old calibration is discarded
Calib cal;

float getK() { return cal.points ? cal.sxy / cal.sxx : 0; }
float getB() { return cal.rpmAir > 0 ? getK() / cal.rpmAir : 0; }

// 3-sigma limit for an average of n windows. Assumes random noise, not drift.
float getLimit(uint8_t n) {
  float noise = cal.sdAir * sqrt(1.0 / CAL_WINDOWS + 1.0 / n);
  return 3.0 * getK() * noise / (cal.rpmAir * cal.rpmAir);
}

void clearCalib(uint8_t pwm) {
  memset(&cal, 0, sizeof(cal));
  cal.magic = MAGIC;
  cal.pwm = pwm;
  EEPROM.put(0, cal);
}

// ---- encoder ----
volatile long encoderCount = 0;
volatile uint8_t lastState = 0;
const int8_t QEM[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void encoderUpdate() {
  uint8_t s = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  encoderCount += QEM[(lastState << 2) | s];
  lastState = s;
}
ISR(PCINT2_vect) { encoderUpdate(); }

long readCount() {
  noInterrupts(); long c = encoderCount; interrupts();
  return c;
}

// ---- motor ----
void drive(uint8_t pwm) {
  if (pwm == 0) { digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); return; }
  digitalWrite(IN1, HIGH);
  analogWrite(IN2, 255 - pwm);
}

// ---- program state ----
bool running = true, kicking = false, settling = true;
char job = 0;
float jobVisc = 0;
float jobSum = 0, jobSum2 = 0, jobFirst = 0;
uint8_t jobN = 0, stallCount = 0;
unsigned long phaseStart = 0;
unsigned long winStartUs = 0;
long winStartCount = 0;
float hist[AVG_WINDOWS];          // running average of the sample speed
uint8_t histN = 0, histPos = 0;

void lcdLine(uint8_t row, const char *text) {
  lcd.setCursor(0, row);
  uint8_t i = 0;
  for (; text[i] && i < 16; i++) lcd.print(text[i]);
  for (; i < 16; i++) lcd.print(' ');
}

void showSplash() {
  lcdLine(0, "Go with the Flow");
  lcdLine(1, "   Viscometer");
  delay(SPLASH_MS);
}

void startWindow() {
  winStartCount = readCount();
  winStartUs = micros();
}

void beginSettling() {
  settling = true;
  histN = histPos = 0;
  phaseStart = millis();
  lcdLine(0, job ? "Calibrating..." : "Measuring RPM...");
  lcdLine(1, "Please wait");
}

void startMotor() {
  running = true;
  stallCount = 0;
  kicking = true;
  drive(255);
  beginSettling();
}

void stopMotor(const char *why) {
  running = false;
  job = 0;
  drive(0);
  lcdLine(0, why);
  lcdLine(1, "send s to start");
  Serial.println(why);
}

void printCalib() {
  Serial.print(F("PWM = "));     Serial.println(cal.pwm);
  Serial.print(F("RPM air = ")); Serial.println(cal.rpmAir, 3);
  if (!cal.points || cal.rpmAir <= 0) {
    Serial.println(F("NOT CALIBRATED: send a in air, then g or c <mPa.s>"));
    return;
  }
  Serial.print(F("K = ")); Serial.println(getK(), 1);
  Serial.print(F("B = ")); Serial.println(getB(), 2);
  Serial.print(F("Fluids used = ")); Serial.println(cal.points);
  Serial.print(F("Smallest measurable (mPa.s) ~ ")); Serial.println(getLimit(AVG_WINDOWS), 2);
}

// Pure glycerin viscosity in mPa.s (Cheng 2008)
float glycerinVisc(float T) {
  return 12100.0 * exp((T - 1233.0) * T / (9900.0 + 70.0 * T));
}

float readTemperature() {
  tempSensor.requestTemperatures();
  return tempSensor.getTempCByIndex(0);
}

void startJob(char type, float visc) {
  if (type != 'a' && cal.rpmAir <= 0) {
    Serial.println(F("Measure air first: send a"));
    return;
  }
  if (type != 'a' && visc <= 0) {
    Serial.println(F("Give the viscosity, for example: c 950"));
    return;
  }
  if (type == 'v' && !cal.points) {
    Serial.println(F("Not calibrated yet"));
    return;
  }
  job = type; jobVisc = visc;
  jobSum = jobSum2 = 0; jobN = 0;
  Serial.println(F("Collecting readings, do not touch the device..."));
  if (running) beginSettling(); else startMotor();
}

void finishJob() {
  char type = job;
  job = 0;
  float mean = jobFirst + jobSum / jobN;
  float var = (jobSum2 - jobSum * jobSum / jobN) / (jobN - 1);
  float sd = var > 0 ? sqrt(var) : 0;
  float oneCount = 60.0 / (COUNTS_PER_REV * (WINDOW_US / 1e6));
  if (sd < oneCount) sd = oneCount;

  Serial.print(F("Mean RPM = ")); Serial.println(mean, 3);

  if (type == 'a') {
    cal.rpmAir = mean;
    cal.sdAir = sd;
    EEPROM.put(0, cal);
    Serial.println(F("Air RPM saved."));
    printCalib();
    return;
  }

  float x = 1.0 / mean - 1.0 / cal.rpmAir;
  if (type == 'c') {
    float noise = sd > cal.sdAir ? sd : cal.sdAir;
    if (cal.rpmAir - mean < 3.0 * noise) {
      Serial.println(F("REJECTED: speed drop too small. Use a thicker fluid."));
      return;
    }
    cal.sxy += x * jobVisc;
    cal.sxx += x * x;
    cal.points++;
    EEPROM.put(0, cal);
    Serial.println(F("Calibration saved."));
    printCalib();
  } else {
    float visc = getK() * x;
    Serial.print(F("Measured = ")); Serial.print(visc, 2);
    Serial.print(F("  error % = ")); Serial.println(100.0 * (visc - jobVisc) / jobVisc, 1);
  }
}

void showResult(float latest) {
  char num[14], line[24];

  hist[histPos] = latest;
  histPos = (histPos + 1) % AVG_WINDOWS;
  if (histN < AVG_WINDOWS) histN++;
  float sum = 0;
  for (uint8_t i = 0; i < histN; i++) sum += hist[i];
  float rpm = sum / histN;

  float T = readTemperature();        // -127 if the sensor is missing
  bool tempOk = T > -50 && T < 85;
  Serial.print(F("Temp: "));
  if (tempOk) { Serial.print(T, 1); Serial.print(F(" C  ")); }
  else Serial.print(F("sensor error  "));
  Serial.print(F("n = ")); Serial.print(histN);
  Serial.print(F("  RPM: ")); Serial.print(rpm, 3);
  Serial.print(F("  Viscosity: "));

  char temp[8] = "--.-";
  if (tempOk) dtostrf(T, 1, 1, temp);
  dtostrf(rpm, 1, 2, num);
  snprintf(line, sizeof(line), "%sC RPM:%s", temp, num);
  lcdLine(0, line);

  if (!cal.points || cal.rpmAir <= 0) {
    Serial.println(F("not calibrated"));
    lcdLine(1, "Not calibrated");
    return;
  }
  float visc = getK() * (1.0 / rpm - 1.0 / cal.rpmAir);
  float limit = getLimit(histN);
  if (visc < limit) {
    Serial.print(F("below ")); Serial.println(limit, 2);
    dtostrf(limit, 1, 1, num);
    snprintf(line, sizeof(line), "Visc:<%s mPas", num);
  } else {
    Serial.println(visc, 2);
    dtostrf(visc, 1, visc < 100 ? 2 : 1, num);
    snprintf(line, sizeof(line), "Visc:%s mPas", num);
  }
  lcdLine(1, line);
}

void onReading(float rpm) {
  if (rpm < MIN_RPM) {
    Serial.println(F("Spindle not turning (or no encoder signal)"));
    lcdLine(0, "Stalled/no enc.");
    if (++stallCount >= 2) stopMotor("Motor stopped");
    return;
  }
  stallCount = 0;
  if (!job) { showResult(rpm); return; }

  if (jobN == 0) jobFirst = rpm;
  float d = rpm - jobFirst;
  jobSum += d; jobSum2 += d * d; jobN++;
  char line[17];
  snprintf(line, sizeof(line), "Reading %d/%d", jobN, CAL_WINDOWS);
  lcdLine(1, line);
  Serial.print(line); Serial.print(F("  RPM = ")); Serial.println(rpm, 3);
  if (jobN >= CAL_WINDOWS) finishJob();
}

void handleCommand(char *cmd) {
  float val = atof(cmd + 1);
  switch (cmd[0]) {
    case 'a': startJob('a', 0); break;
    case 'c': startJob('c', val); break;
    case 'v': startJob('v', val); break;
    case 'g': {
      float T = readTemperature();
      if (T < 5 || T > 60) {
        Serial.println(F("Temperature sensor error or out of range (5-60 C)"));
        break;
      }
      Serial.print(F("Glycerin temperature = ")); Serial.print(T, 1); Serial.println(F(" C"));
      startJob('c', glycerinVisc(T));
      break;
    }
    case 'm':
      job = 0;
      if (running) beginSettling(); else startMotor();
      break;
    case 'k': printCalib(); break;
    case 'p':
      if (val < 60 || val > 255) { Serial.println(F("PWM must be 60-255")); break; }
      job = 0;
      clearCalib((uint8_t)val);
      startMotor();
      break;
    case 's': if (running) stopMotor("Motor stopped"); else startMotor(); break;
    case 'r': job = 0; clearCalib(cal.pwm); Serial.println(F("Calibration erased.")); break;
    default: Serial.println(F("Commands: a | c <mPa.s> | g | v <mPa.s> | m | k | p <pwm> | s | r"));
  }
}

void readSerial() {
  static char buf[16];
  static uint8_t n = 0;
  static unsigned long lastChar = 0;
  bool done = false;
  while (Serial.available() && !done) {
    char ch = Serial.read();
    lastChar = millis();
    if (ch == '\n' || ch == '\r') done = true;
    else if (n < sizeof(buf) - 1) buf[n++] = ch;
  }
  if (n && (done || millis() - lastChar > 300)) {
    buf[n] = 0;
    n = 0;
    handleCommand(buf);
  }
}

void setup() {
  Serial.begin(9600);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  drive(0);
  tempSensor.begin();

  lcd.init();
  lcd.backlight();
  showSplash();

  lastState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderUpdate, CHANGE);
  PCICR  |= (1 << PCIE2);
  PCMSK2 |= (1 << PCINT20);

  EEPROM.get(0, cal);
  if (cal.magic != MAGIC) clearCalib(DEFAULT_PWM);

  printCalib();
  startMotor();
}

void loop() {
  readSerial();
  if (!running) return;

  if (kicking && millis() - phaseStart >= KICK_MS) {
    kicking = false;
    drive(cal.pwm);
  }
  if (settling) {
    if (millis() - phaseStart >= SETTLE_MS) {
      settling = false;
      startWindow();
    }
    return;
  }
  if (micros() - winStartUs >= WINDOW_US) {
    long count = readCount();
    unsigned long t = micros();
    float rpm = fabs((float)(count - winStartCount)) / COUNTS_PER_REV
                * 60.0e6 / (float)(t - winStartUs);
    winStartCount = count;
    winStartUs = t;
    onReading(rpm);
  }
}