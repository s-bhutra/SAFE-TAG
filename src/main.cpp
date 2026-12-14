/*
 * SAFE TAG - wearable safety tag prototype (ESP32)
 * ------------------------------------------------
 * Detects:  hazardous environment (temperature, humidity, gas/air quality, strong EMF),
 *           AC voltage surge / sag, fall + inactivity (man-down), manual SOS.
 * Alerts:   0.91" OLED, RGB LED, active buzzer, vibration motor.
 *
 * Board:    "ESP32 Dev Module" (Arduino IDE, ESP32 core 2.x or 3.x)
 * Libraries (Library Manager):
 *   - Adafruit SSD1306        (+ Adafruit GFX Library, installs automatically)
 *   - DHT sensor library      (by Adafruit, + Adafruit Unified Sensor)
 *   (MPU-6050 is read directly over I2C - no library needed)
 *
 * Buttons:
 *   SOS  (GPIO18) : hold 1.5 s  -> SOS alarm
 *   ACK  (GPIO19) : press       -> acknowledge / silence alarm for 60 s, resets inactivity timer
 *   MODE (GPIO23) : press       -> next display page
 *                   hold 3 s on the "VOLTAGE" page -> calibrate voltage sensor to V_NOMINAL
 */

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <Preferences.h>

// ======================= PIN MAP =======================
#define PIN_SDA       21    // OLED + MPU-6050
#define PIN_SCL       22
#define PIN_DHT        4    // DHT22 data (10k pull-up to 3.3V)
#define PIN_MQ135     34    // MQ-135 AO via 10k/10k divider (input-only pin, ADC1)
#define PIN_VOLT      35    // Voltage sensor OUT            (input-only pin, ADC1)
#define PIN_EMF       32    // CD4017 pin 12 (Carry-Out) - pulse input
#define PIN_LED_R     25    // RGB common anode: LOW = ON
#define PIN_LED_G     26
#define PIN_LED_B     27
#define PIN_BUZZER    16    // -> I/O pin of the 3-pin active buzzer module
#define PIN_MOTOR     17    // only used if MOTOR_SHARES_BUZZER = 0 (separate NPN driver)

// ---- Alert hardware options ----
// 1 = bare coin motor soldered in parallel with the buzzer on the 3-pin buzzer module
//     (no extra parts; buzzer and vibration always switch together)
// 0 = motor on its own NPN + diode driver from GPIO17 (silent vibration possible)
#define MOTOR_SHARES_BUZZER 1
// Most 3-pin active buzzer modules beep when I/O is LOW ("low level trigger").
// If yours beeps when I/O is HIGH, set this to 0.
#define BUZZER_ACTIVE_LOW   1
#define PIN_BTN_SOS   18    // button to GND (internal pull-up)
#define PIN_BTN_ACK   19
#define PIN_BTN_MODE  23

// ======================= THRESHOLDS (tune for your demo) =======================
const float    TEMP_HIGH_C      = 45.0;   // heat hazard
const float    TEMP_LOW_C       = 0.0;    // cold hazard
const float    HUM_HIGH_PCT     = 90.0;
const uint32_t MQ_WARMUP_MS     = 60000;  // MQ-135 heater warm-up before gas alarms are armed
const float    MQ_ALARM_RATIO   = 1.6;    // alarm when reading > 1.6 x clean-air baseline
const float    V_NOMINAL        = 230.0;  // value used by MODE-hold calibration (use 12.0 for a 12V AC adapter)
const float    V_SURGE_RMS      = V_NOMINAL * 1.10;  // > +10 %  = surge
const float    V_SAG_RMS        = V_NOMINAL * 0.85;  // < -15 %  = sag (warning)
const float    V_SPIKE_PEAK     = V_NOMINAL * 1.414 * 1.25; // instantaneous spike
const float    EMF_ALARM_HZ     = 2.0;    // CD4017 Carry-Out pulses/s (1 pulse = 10 antenna clocks). 50 Hz field ~ 5/s
const float    EMF_WARN_HZ      = 0.5;    // shown as "hi" on the status page
const float    MOTION_G         = 0.10;   // |a - 1g| above this counts as movement
const uint32_t INACT_WARN_MS    = 30000;  // no movement -> warning (vibrate)   (demo: 30 s)
const uint32_t INACT_ALARM_MS   = 45000;  // no movement -> alarm               (demo: 45 s)
const uint32_t SOS_HOLD_MS      = 1500;
const uint32_t MUTE_MS          = 60000;

// ======================= OBJECTS =======================
Adafruit_SSD1306 oled(128, 32, &Wire, -1);
DHT dht(PIN_DHT, DHT22);
Preferences prefs;
const uint8_t MPU_ADDR = 0x68;
bool oledOk = false, mpuOk = false;

// ======================= STATE =======================
enum : uint16_t {
  A_TEMP = 1, A_HUM = 2, A_GAS = 4, A_EMF = 8, A_SURGE = 16,
  A_INACT = 32, A_FALL = 64, A_SOS = 128
};
uint16_t liveAlarms = 0;     // conditions present right now
uint16_t latched    = 0;     // events that stay until ACK
uint16_t warnings   = 0;     // W_* below
enum : uint16_t { W_INACT = 1, W_SAG = 2, W_WARMUP = 4, W_SENSOR = 8 };

float tempC = NAN, humPct = NAN;
float mqMv = 0, mqBaseline = 0;      bool mqArmed = false;
float vRmsCounts = 0, vPeakCounts = 0, vCal = 0, vRms = 0, vPeak = 0;  bool acPresent = false;
float emfHz = 0;                     // CD4017 Carry-Out pulses per second (smoothed)
volatile uint32_t emfEdges = 0;
void IRAM_ATTR emfIsr() { emfEdges++; }
float accelG = 1.0;
uint32_t lastMotion = 0, freeFallAt = 0, impactAt = 0;
uint32_t mutedUntil = 0;
uint8_t  page = 0;  const uint8_t PAGES = 4;

// ======================= HELPERS =======================
void rgb(bool r, bool g, bool b) {            // common anode -> LOW = on
  digitalWrite(PIN_LED_R, r ? LOW : HIGH);
  digitalWrite(PIN_LED_G, g ? LOW : HIGH);
  digitalWrite(PIN_LED_B, b ? LOW : HIGH);
}

// buzzer (and, with MOTOR_SHARES_BUZZER, the motor wired to it)
void buzz(bool on) { digitalWrite(PIN_BUZZER, (on != (bool)BUZZER_ACTIVE_LOW) ? HIGH : LOW); }
// vibration: shares the buzzer channel, or uses its own driver
void vib(bool on)  { if (!MOTOR_SHARES_BUZZER) digitalWrite(PIN_MOTOR, on ? HIGH : LOW); }

float readMv(int pin, int n = 16) {
  uint32_t s = 0;
  for (int i = 0; i < n; i++) s += analogReadMilliVolts(pin);
  return s / (float)n;
}

// ---------- MPU-6050 (raw I2C) ----------
bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00);          // wake up
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission(); // +-4g
  return true;
}
bool mpuReadG(float &g) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  const float LSB = 8192.0;  // +-4g
  float x = ax / LSB, y = ay / LSB, z = az / LSB;
  g = sqrtf(x * x + y * y + z * z);
  return true;
}

// ---------- Voltage sensor: RMS over 2 mains cycles ----------
void sampleVoltage() {
  const int N = 800;                 // 800 samples x 50 us = 40 ms = 2 cycles @50Hz (2.4 @60Hz)
  static uint16_t buf[N];
  uint32_t t0 = micros(); uint32_t sum = 0;
  for (int i = 0; i < N; i++) {
    while (micros() - t0 < (uint32_t)i * 50) {}
    buf[i] = analogRead(PIN_VOLT); sum += buf[i];
  }
  float mean = sum / (float)N; double sq = 0; float pk = 0;
  for (int i = 0; i < N; i++) { float d = buf[i] - mean; sq += d * d; if (fabsf(d) > pk) pk = fabsf(d); }
  vRmsCounts = sqrt(sq / N); vPeakCounts = pk;
  acPresent = vRmsCounts > 10;       // below this = noise only / unplugged
  if (vCal > 0) { vRms = vRmsCounts * vCal; vPeak = vPeakCounts * vCal; }
}

// ---------- EMF: CD4017 detector. Antenna on CLK (pin 14) counts mains-frequency pickup;
// Carry-Out (pin 12) gives 1 pulse per 10 clocks. Pulses/s = field present (50 Hz -> ~5/s). ----------
float takeEmfRate(uint32_t intervalMs) {
  noInterrupts(); uint32_t n = emfEdges; emfEdges = 0; interrupts();
  return n * 1000.0f / intervalMs;
}

// ---------- Buttons ----------
struct Btn { uint8_t pin; bool down = false; uint32_t since = 0; bool longFired = false; };
Btn bSos{PIN_BTN_SOS}, bAck{PIN_BTN_ACK}, bMode{PIN_BTN_MODE};
// returns 1 = short press (on release), 2 = long press (fired once while held)
int pollBtn(Btn &b, uint32_t longMs) {
  bool pressed = digitalRead(b.pin) == LOW; uint32_t now = millis(); int ev = 0;
  if (pressed && !b.down) { b.down = true; b.since = now; b.longFired = false; }
  else if (pressed && b.down && !b.longFired && now - b.since >= longMs) { b.longFired = true; ev = 2; }
  else if (!pressed && b.down) { if (!b.longFired && now - b.since > 40) ev = 1; b.down = false; }
  return ev;
}

// ======================= SETUP =======================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_R, OUTPUT); pinMode(PIN_LED_G, OUTPUT); pinMode(PIN_LED_B, OUTPUT); rgb(0, 0, 1);
  pinMode(PIN_BUZZER, OUTPUT); buzz(false);
  if (!MOTOR_SHARES_BUZZER) { pinMode(PIN_MOTOR, OUTPUT); vib(false); }
  pinMode(PIN_BTN_SOS, INPUT_PULLUP); pinMode(PIN_BTN_ACK, INPUT_PULLUP); pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);     // 0..~3.1 V input range

  Wire.begin(PIN_SDA, PIN_SCL);
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) { oled.clearDisplay(); oled.setTextColor(SSD1306_WHITE); oled.setTextSize(1);
                oled.setCursor(0, 0); oled.println("SAFE TAG starting"); oled.println("Calibrating..."); oled.display(); }
  mpuOk = mpuInit();
  dht.begin();

  prefs.begin("safetag", false);
  vCal = prefs.getFloat("vcal", 0);

  // EMF: count rising edges from the CD4017 Carry-Out
  pinMode(PIN_EMF, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(PIN_EMF), emfIsr, RISING);

  lastMotion = millis();
  Serial.printf("OLED:%d MPU:%d vCal:%.4f\n", oledOk, mpuOk, vCal);
  // tell the user we're alive
  buzz(true); delay(150); buzz(false);
  vib(true);  delay(150); vib(false);
}

// ======================= LOOP =======================
void loop() {
  uint32_t now = millis();
  static uint32_t tMpu = 0, tDht = 0, tMq = 0, tVolt = 0, tEmf = 0, tDisp = 0, tLog = 0;
  static bool lastSOS = HIGH;
  bool currentSOS = digitalRead(PIN_BTN_SOS);

  if (currentSOS != lastSOS) {
    Serial.println(currentSOS == LOW ? "SOS BUTTON PRESSED" : "SOS BUTTON RELEASED");
    lastSOS = currentSOS;
  }
  
  // ---------- motion / fall / inactivity (50 Hz) ----------
  if (now - tMpu >= 20) {
    tMpu = now;
    if (mpuOk && mpuReadG(accelG)) {
      if (fabsf(accelG - 1.0f) > MOTION_G) lastMotion = now;
      if (accelG < 0.35f) freeFallAt = now;                                   // free fall
      if (freeFallAt && now - freeFallAt < 1000 && accelG > 2.5f) { impactAt = now; freeFallAt = 0; } // impact
      if (impactAt && now - impactAt > 10000) {                               // 10 s after impact
        if (now - lastMotion > 8000) latched |= A_FALL;                       // ...and lying still
        impactAt = 0;
      }
    }
  }
  uint32_t still = now - lastMotion;
  if (mpuOk && still > INACT_ALARM_MS) latched |= A_INACT;

  // ---------- DHT22 (every 2.5 s) ----------
  if (now - tDht >= 2500) {
    tDht = now;

    float t = dht.readTemperature();
    float h = dht.readHumidity();

    if (isnan(t) || isnan(h)) {
        Serial.println("DHT22 ERROR: Failed to read sensor!");
    } else {
        tempC = t;
        humPct = h;

        Serial.printf("DHT22 OK: Temperature = %.1f C, Humidity = %.1f %%\n",
                      tempC, humPct);
    }
}

  // ---------- MQ-135 (every 500 ms) ----------
  if (now - tMq >= 500) {
    tMq = now;
    mqMv = readMv(PIN_MQ135) * 2.0;            // x2 = undo the 10k/10k divider (sensor-side mV)
    if (!mqArmed && now > MQ_WARMUP_MS) {       // learn clean-air baseline right after warm-up
      static float acc = 0; static int n = 0; acc += mqMv; n++;
      if (n >= 20) { mqBaseline = acc / n; mqArmed = true; Serial.printf("MQ baseline %.0f mV\n", mqBaseline); }
    }
  }

  // ---------- Voltage (every 500 ms) ----------
  if (now - tVolt >= 500) { tVolt = now; sampleVoltage(); }

  // ---------- EMF (pulse rate every 1 s, smoothed) ----------
  if (now - tEmf >= 1000) { uint32_t dt = now - tEmf; tEmf = now; emfHz = 0.5f * emfHz + 0.5f * takeEmfRate(dt); }

  // ---------- evaluate hazards ----------
  liveAlarms = 0; warnings = 0;
  if (!isnan(tempC) && (tempC > TEMP_HIGH_C || tempC < TEMP_LOW_C)) liveAlarms |= A_TEMP;
  if (!isnan(humPct) && humPct > HUM_HIGH_PCT) liveAlarms |= A_HUM;
  if (mqArmed && mqMv > mqBaseline * MQ_ALARM_RATIO) liveAlarms |= A_GAS;
  if (emfHz >= EMF_ALARM_HZ) liveAlarms |= A_EMF;
  if (vCal > 0 && acPresent) {
    if (vRms > V_SURGE_RMS || vPeak > V_SPIKE_PEAK) latched |= A_SURGE;   // surges are short -> latch them
    else if (vRms < V_SAG_RMS) warnings |= W_SAG;
  }
  if (mpuOk && still > INACT_WARN_MS && !(latched & A_INACT)) warnings |= W_INACT;
  if (!mqArmed) warnings |= W_WARMUP;
  if (!mpuOk || isnan(tempC)) warnings |= W_SENSOR;

  // ---------- buttons ----------
if (pollBtn(bSos, SOS_HOLD_MS) == 2) {
  latched |= A_SOS;
  Serial.println("SOS BUTTON ACTIVATED");
}

// TEMPORARY SOS TEST
if (latched & A_SOS) {
  Serial.println("SOS ALARM ACTIVE");
}

// ACK button
if (pollBtn(bAck, 3000) == 1) {
  latched = 0;
  lastMotion = now;
  mutedUntil = now + MUTE_MS;
  Serial.println("ACK");
}

  int m = pollBtn(bMode, 3000);
  if (m == 1) page = (page + 1) % PAGES;
  if (m == 2 && page == 2) {                          // calibrate voltage on VOLTAGE page
    if (vRmsCounts > 10) { vCal = V_NOMINAL / vRmsCounts; prefs.putFloat("vcal", vCal); Serial.printf("vCal=%.5f\n", vCal); }
  }

  // ---------- outputs ----------
  uint16_t alarms = liveAlarms | latched;
  bool muted = now < mutedUntil && !(latched & (A_SOS | A_FALL));
  bool blink = (now / 250) % 2;
  if (alarms) {
    rgb(blink, 0, 0);
    buzz(!muted && blink);
    vib(!muted && (now / 500) % 2);
  } else if (warnings & (W_INACT | W_SAG)) {
    rgb(1, 1, 0);                                        // yellow
    bool chirp = (now % 3000) < 120;
    bool inactPulse = (warnings & W_INACT) && (now % 2000) < 300;   // "are you OK?" buzz
    if (MOTOR_SHARES_BUZZER) buzz(((warnings & W_SAG) && chirp) || inactPulse);
    else { buzz((warnings & W_SAG) && chirp); vib(inactPulse); }
  } else {
    if (warnings & W_WARMUP) rgb(0, 0, (now / 1000) % 2);   // blue blink while MQ warms up
    else rgb(0, 1, 0);                                       // green = safe
    buzz(false); vib(false);
  }

  // ---------- display (5 Hz) ----------
  if (oledOk && now - tDisp >= 200) {
    tDisp = now;
    oled.clearDisplay(); oled.setCursor(0, 0);
    if (alarms) {
      oled.println(muted ? "ALARM (muted)" : "!!! ALARM !!!");
      String r = "";
      if (alarms & A_SOS)   r += "SOS ";
      if (alarms & A_FALL)  r += "FALL ";
      if (alarms & A_INACT) r += "NO-MOVE ";
      if (alarms & A_SURGE) r += "V-SURGE ";
      if (alarms & A_GAS)   r += "GAS ";
      if (alarms & A_TEMP)  r += "TEMP ";
      if (alarms & A_HUM)   r += "HUMID ";
      if (alarms & A_EMF)   r += "EMF ";
      oled.println(r);
      oled.printf("T%.0fC V%.0f G%.0f%%\n", isnan(tempC) ? 0 : tempC, vRms, mqArmed ? 100 * mqMv / mqBaseline : 0);
      oled.println("Press ACK to reset");
    } else switch (page) {
      case 0:
        oled.println((warnings & W_INACT) ? "MOVE! Are you OK?" : (warnings & W_SAG) ? "SAFE TAG: V-SAG" : "SAFE TAG: SAFE");
        oled.printf("T:%.1fC  H:%.0f%%\n", tempC, humPct);
        oled.printf("Air:%s EMF:%s\n", !mqArmed ? "warm" : (mqMv > mqBaseline * 1.3 ? "poor" : "ok"),
                    emfHz >= EMF_WARN_HZ ? "hi" : "low");
        oled.printf("Still:%lus  AC:%s\n", still / 1000, !acPresent ? "--" : vCal > 0 ? String((int)vRms).c_str() : "cal?");
        break;
      case 1:
        oled.println("ENVIRONMENT");
        oled.printf("T %.1fC  H %.1f%%\n", tempC, humPct);
        oled.printf("MQ %.0fmV base %.0f\n", mqMv, mqBaseline);
        oled.printf("EMF %.1f/s (alm %.0f)\n", emfHz, EMF_ALARM_HZ);
        break;
      case 2:
        oled.println("VOLTAGE (hold MODE=cal)");
        if (vCal > 0) oled.printf("Vrms %.1f V\nVpk  %.1f V\n", vRms, vPeak);
        else          oled.printf("NOT CALIBRATED\nraw rms %.1f\n", vRmsCounts);
        oled.printf("surge>%.0f sag<%.0f\n", V_SURGE_RMS, V_SAG_RMS);
        break;
      case 3:
        oled.println("MOTION");
        oled.printf("a = %.2f g\n", accelG);
        oled.printf("still %lus/%lus\n", still / 1000, INACT_ALARM_MS / 1000);
        oled.printf("MPU:%s\n", mpuOk ? "ok" : "NOT FOUND");
        break;
    }
    oled.display();
  }

  // ---------- serial log (1 Hz) ----------
  if (now - tLog >= 1000) {
    tLog = now;
    Serial.printf("T=%.1f H=%.0f MQ=%.0f/%.0f EMF=%.1f/s Vrms=%.1f(raw %.1f) a=%.2fg still=%lus alarms=0x%02X warn=0x%X\n",
      tempC, humPct, mqMv, mqBaseline, emfHz, vRms, vRmsCounts, accelG, still / 1000, alarms, warnings);
  }
}
