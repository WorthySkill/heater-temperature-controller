/*
 * Topic 21 - Automatic Temperature (Heater) Control - CSE352c Digital Control Systems
 * Board   : Arduino Uno (ATmega328P @ 16 MHz)
 * Sensor  : LM35DZ on A0, 1.1 V internal reference, 8-sample average (~0.11 C per count)
 * Actuator: 12 V heater switched low-side by an N-MOSFET on Pin 9 (hardware PWM, ~490 Hz)
 * Control : 100 ms discrete PID with HEATING action:  e = Tset - Tmeas
 *           derivative on measurement, conditional-integration anti-windup,
 *           over-temperature and sensor-fault cut-offs, 16x2 LCD, Serial telemetry.
 * NOTE    : the gains below were chosen from an open-loop step test on one heater plate.
 *           Repeat the step test before using them on different hardware (see README.md).
 */
#include <LiquidCrystal.h>

// LCD Pins: RS=12, EN=11, D4=5, D5=4, D6=3, D7=2
LiquidCrystal lcd(12, 11, 5, 4, 3, 2);

// Hardware pins
const int PIN_LM35   = A0;
const int PIN_PWM    = 9;
const int PIN_POT    = A1;   // 10k pot: ends to 5 V and GND, wiper to A1

// Setpoint (deg C), set by the pot
float setpoint = 40.0;
const float SP_MIN = 0.0;
const float SP_MAX = 60.0;

// Safety limits (the LM35DZ is rated 0-100 C)
const float T_CUTOFF = 75.0;     // heater forced OFF at or above this temperature
const float T_RESUME = 70.0;     // heater allowed again below this temperature
const float T_FAULT  = 100.0;    // reading above this (or below 5 C) = sensor fault -> heater OFF
bool tripped = false;

// Heater-fault warning: output >= 95 % for 120 s but the temperature rose less than 1 C
const unsigned long HF_TIME_MS = 120000UL;
unsigned long hfStart = 0;
float hfTemp = 0.0;
bool hfActive = false;
bool heaterFault = false;

// PID gains: % duty per deg C, per (deg C * s), per (deg C / s)
float Kp = 1.0, Ki = 0.005, Kd = 0.0;   // conservative PI from the step test: K=2.39, tau=247 s, theta=55 s
float iTerm = 0.0;               // integral contribution to the output, % duty (0...100)
float prev_temp = 0.0;           // used for derivative-on-measurement
const float Ts = 0.1;            // 100 ms sampling period (s)
const unsigned long SAMPLE_MS = 100;

unsigned long lastSampleTime = 0;
unsigned long lastPotTime = 0;
bool firstSample = true;
int glitchCount = 0;

// Read the pot with the 5 V reference, then switch back to the 1.1 V reference for the LM35.
// The first readings after a reference change are discarded.
float readSetpointFromPot() {
  analogReference(DEFAULT);
  analogRead(PIN_POT); analogRead(PIN_POT);
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_POT);
  analogReference(INTERNAL);
  delay(20);                                   // let the AREF pin settle back to 1.1 V
  for (int i = 0; i < 6; i++) analogRead(PIN_LM35);   // discard readings taken while it settles
  float frac = (sum / 8.0) / 1023.0;
  float sp = SP_MIN + frac * (SP_MAX - SP_MIN);
  return floor(sp * 2.0 + 0.5) / 2.0;          // 0.5 C steps
}

// Read and average 8 ADC samples using the 1.1 V internal reference
float readTempC() {
  long adcSum = 0;
  for (int i = 0; i < 8; i++) {
    adcSum += analogRead(PIN_LM35);
  }
  float adcAvg = adcSum / 8.0;
  return adcAvg * 1.1 / 1023.0 * 100.0;      // LM35: 10 mV/degC
}

void setup() {
  pinMode(PIN_PWM, OUTPUT);
  analogWrite(PIN_PWM, 0);                    // heater OFF at start-up

  analogReference(INTERNAL);                  // 1.1 V reference
  for (int i = 0; i < 5; i++) {               // discard readings after switching the reference
    analogRead(PIN_LM35);
    delay(2);
  }
  prev_temp = readTempC();
  setpoint = readSetpointFromPot();

  Serial.begin(9600);
  lcd.begin(16, 2);
  lcd.print("Heater Control");
  lcd.setCursor(0, 1);
  lcd.print("Arduino PID Sys");
  delay(1200);
  lcd.clear();
}

void loop() {
  unsigned long now = millis();

  // 1. Setpoint from the pot, twice a second; ignore changes smaller than 1 C to stop flicker
  if (now - lastPotTime >= 500) {
    lastPotTime = now;
    float sp = readSetpointFromPot();
    if (fabs(sp - setpoint) >= 1.0) setpoint = sp;
  }

  // 2. 100 ms control loop
  if (now - lastSampleTime >= SAMPLE_MS) {
    lastSampleTime = now;

    float temp = readTempC();
    // Reject a single-sample glitch (e.g. right after a reference switch): reuse the last value
    if (!firstSample && fabs(temp - prev_temp) > 5.0 && glitchCount < 3) { temp = prev_temp; glitchCount++; }
    else glitchCount = 0;
    firstSample = false;
    bool fault = (temp > T_FAULT || temp < 5.0);
    if (temp >= T_CUTOFF) {
      tripped = true;
    } else if (tripped && temp <= T_RESUME) {
      tripped = false;
      iTerm = 0.0;
    }

    float err = setpoint - temp;                       // heating action: positive when too cold
    float dTerm = -Kd * (temp - prev_temp) / Ts;       // derivative on measurement
    prev_temp = temp;

    // Conditional integration (anti-windup): no integration while the output is saturated
    // in the direction of the error, so the integral cannot wind up during warm-up.
    // Extra rule for this slow thermal plant: integrate only close to the setpoint (|err| < 5 C),
    // and when far ABOVE the setpoint bleed the integral off quickly (the heater can only heat,
    // so the plate must cool by itself and a stored integral would just prolong the overshoot).
    float unsat = Kp * err + iTerm + dTerm;
    if (err < -5.0) {
      iTerm -= 0.2 * Ts;                               // bleed 0.2 % per second
      if (iTerm < 0.0) iTerm = 0.0;
    } else if (err <= 5.0 &&
               !((unsat >= 100.0 && err > 0.0) || (unsat <= 0.0 && err < 0.0))) {
      iTerm += Ki * err * Ts;
      iTerm = constrain(iTerm, 0.0, 100.0);
    }

    float output = Kp * err + iTerm + dTerm;
    output = constrain(output, 0.0, 100.0);            // a heater can only heat: 0-100 %
    if (fault || tripped) {
      output = 0.0;                                    // safety: heater OFF
      iTerm = 0.0;
    }
    int dutyPercent = (int)(output + 0.5);

    // Heater-fault detection (open circuit, loose wire, wrong MOSFET pin, ...)
    if (dutyPercent >= 95 && !fault && !tripped) {
      if (!hfActive) { hfActive = true; hfStart = now; hfTemp = temp; }
      else if (now - hfStart >= HF_TIME_MS) heaterFault = (temp - hfTemp) < 1.0;
    } else {
      hfActive = false;
      heaterFault = false;
    }

    // Convert 0-100 % to the 8-bit Arduino PWM value (0-255)
    int pwmVal = (int)(output * 2.55 + 0.5);            // full 8-bit resolution (not whole percents)
    analogWrite(PIN_PWM, pwmVal);

    // LCD
    lcd.setCursor(0, 0);
    lcd.print("T:"); lcd.print(temp, 1); lcd.print("C Set:");
    lcd.print((int)(setpoint + 0.5)); lcd.print("C   ");
    lcd.setCursor(0, 1);
    if (tripped)          lcd.print("!OVERHEAT! OFF  ");
    else if (fault)       lcd.print("!SENSOR ERROR!  ");
    else if (heaterFault) lcd.print("!HEATER FAULT!  ");
    else {
      lcd.print("Heat:"); lcd.print(dutyPercent); lcd.print("%");
      if (fabs(err) <= 1.0) lcd.print(" OK");
      lcd.print("          ");
    }

    // Serial telemetry (Serial Monitor / Plotter), 10 lines per second
    Serial.print("Temp:"); Serial.print(temp, 1);
    Serial.print(",Setpoint:"); Serial.print(setpoint, 1);
    Serial.print(",PWM:"); Serial.println(output, 1);
  }
}
