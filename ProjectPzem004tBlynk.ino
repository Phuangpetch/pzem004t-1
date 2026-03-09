/************************************************************
 * ESP8266 (NodeMCU) + PZEM-004T V3 + I2C LCD 16x2 -> Blynk
 * Auto-send policy (by current I):
 *  - If I < 0.1 A  : send V1..V6 every 60s
 *  - If I >= 0.1 A : send V2,V3,V4 every 3s
 * Also:
 *  - One-shot push after first valid read
 *  - Event: if current changes >=20% (up/down), push V10/V11 + V1..V6 immediately
 *  - LCD: uppercase labels centered; value line centered; rotates pages every 1s
 *  - Serial: print all metrics every 1s (millis-based)
 * Comments in English only.
 ************************************************************/

// ---- Blynk must be defined BEFORE including Blynk headers ----
#define BLYNK_TEMPLATE_ID   "TMPL6pPHNptRa"
#define BLYNK_TEMPLATE_NAME "Project"
#define BLYNK_AUTH_TOKEN    "FbWoNC5_evqoG_CRmO5qbGxz5Tk249yI"
#define BLYNK_FIRMWARE_VERSION "1.1.0"

#include <ESP8266WiFi.h>
#include <BlynkSimpleEsp8266.h>
#include <PZEM004Tv30.h>

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---- Wi-Fi credentials ----
static const char* WIFI_SSID = "internet";
static const char* WIFI_PASS = "123456789";

// ---- PZEM wiring (NodeMCU) ----
// PZEM TX -> ESP RX(D5)
// PZEM RX -> ESP TX(D6)
// GND must be shared
static const uint8_t PZEM_RX = D5;
static const uint8_t PZEM_TX = D6;
PZEM004Tv30 pzem(PZEM_RX, PZEM_TX);

// ---- Blynk & timers ----
BlynkTimer timer;
bool firstSent = false;

// Dynamic periodic timer (we will recreate it by mode)
int tPeriodic = -1;

// ---- Current threshold policy ----
static const float CURRENT_MODE_THRESHOLD = 0.1f; // 0.1 A
enum SendMode : uint8_t { MODE_LOW = 0, MODE_HIGH = 1 };
SendMode currentMode = MODE_LOW;

// ---- Last readings ----
static float gV = NAN, gI = NAN, gP = NAN, gE = NAN, gF = NAN, gPF = NAN;

// ---- Change detection for current (event >=20%) ----
static float lastI = NAN;
static unsigned long lastEventMs = 0;
static const unsigned long EVENT_COOLDOWN = 10000UL; // 10s
static const float CURRENT_THRESHOLD_PCT = 20.0f;    // 20%

// ---- Non-blocking tickers ----
static unsigned long last1s = 0;   // serial + LCD update each ~1s
static uint8_t lcdPage = 0;        // 0..5 rotate pages

/* Datastream mapping
 * V1: voltage (V)
 * V2: current (A)
 * V3: power   (W)
 * V4: energy  (kWh)
 * V5: frequency (Hz)
 * V6: power factor (0..1)
 * V10: current change percent (event)
 * V11: event pulse flag (1 for ~2s)
 */

// ---------------- LCD helpers (centered uppercase style) ----------------
static void lcdPrintCentered(uint8_t row, const char* s) {
  size_t len = strlen(s);
  if (len > 16) len = 16;
  int col = (len < 16) ? (int)((16 - len) / 2) : 0;
  lcd.setCursor(col, row);
  for (size_t i = 0; i < len; ++i) lcd.print(s[i]);
}

static void lcdPrintValueCentered(uint8_t row, float v, uint8_t prec, const char* unit) {
  char num[12];
  char line[17];

  if (isnan(v)) {
    strncpy(line, "N/A", sizeof(line));
    line[sizeof(line)-1] = '\0';
  } else {
    dtostrf(v, 0, prec, num);
    if (unit && unit[0] != '\0') snprintf(line, sizeof(line), "%s %s", num, unit);
    else                         snprintf(line, sizeof(line), "%s", num);
  }
  while (strlen(line) > 16 && prec > 0 && !isnan(v)) {
    prec--;
    dtostrf(v, 0, prec, num);
    if (unit && unit[0] != '\0') snprintf(line, sizeof(line), "%s %s", num, unit);
    else                         snprintf(line, sizeof(line), "%s", num);
  }
  lcdPrintCentered(row, line);
}

// ---------------- PZEM read & push helpers ----------------
static bool readPZEMAll() {
  gV  = pzem.voltage();
  gI  = pzem.current();
  gP  = pzem.power();
  gE  = pzem.energy();    // kWh
  gF  = pzem.frequency();
  gPF = pzem.pf();
  return !isnan(gV); // treat voltage as a proxy for "valid"
}

static void serialPrintAll() {
  Serial.println(F("----- PZEM (V3) -----"));
  if (isnan(gV))  Serial.println(F("V = N/A")); else { Serial.print(F("V = "));  Serial.print(gV, 2);  Serial.println(F(" V")); }
  if (isnan(gI))  Serial.println(F("I = N/A")); else { Serial.print(F("I = "));  Serial.print(gI, 3);  Serial.println(F(" A")); }
  if (isnan(gP))  Serial.println(F("P = N/A")); else { Serial.print(F("P = "));  Serial.print(gP, 1);  Serial.println(F(" W")); }
  if (isnan(gE))  Serial.println(F("E = N/A")); else { Serial.print(F("E = "));  Serial.print(gE, 3);  Serial.println(F(" kWh")); }
  if (isnan(gF))  Serial.println(F("F = N/A")); else { Serial.print(F("F = "));  Serial.print(gF, 2);  Serial.println(F(" Hz")); }
  if (isnan(gPF)) Serial.println(F("PF= N/A")); else { Serial.print(F("PF= "));  Serial.println(gPF, 3); }
}

static void blynkPushAll() {
  if (!isnan(gV))  Blynk.virtualWrite(V1, gV);
  if (!isnan(gI))  Blynk.virtualWrite(V2, gI);
  if (!isnan(gP))  Blynk.virtualWrite(V3, gP);
  if (!isnan(gE))  Blynk.virtualWrite(V4, gE);
  if (!isnan(gF))  Blynk.virtualWrite(V5, gF);
  if (!isnan(gPF)) Blynk.virtualWrite(V6, gPF);
}

static void blynkPushIPE() {
  if (!isnan(gI)) Blynk.virtualWrite(V2, gI);
  if (!isnan(gP)) Blynk.virtualWrite(V3, gP);
  if (!isnan(gE)) Blynk.virtualWrite(V4, gE);
}

// ---------------- Current-change event (>=20%) ----------------
static void detectAndPushCurrentChange() {
  if (isnan(gI)) return;

  if (isnan(lastI)) {  // init baseline
    lastI = gI;
    return;
  }

  float denom = lastI;
  if (denom < 0.1f) denom = 0.1f; // avoid explosion near zero

  float changePct = fabs(gI - lastI) * 100.0f / denom;

  unsigned long now = millis();
  if (changePct >= CURRENT_THRESHOLD_PCT && (now - lastEventMs >= EVENT_COOLDOWN)) {
    lastEventMs = now;

    Blynk.virtualWrite(V10, changePct);  // % change
    Blynk.virtualWrite(V11, 1);          // pulse flag
    timer.setTimeout(2000, [](){ Blynk.virtualWrite(V11, 0); });

    blynkPushAll(); // immediate full set on event

    Serial.print(F("[EVENT] Current change = "));
    Serial.print(changePct, 1);
    Serial.print(F("% (prev="));
    Serial.print(lastI, 3);
    Serial.print(F(" A, now="));
    Serial.print(gI, 3);
    Serial.println(F(" A) -> pushed V10/V11 and V1..V6"));
  }

  lastI = gI; // update baseline
}

// ---------------- LCD page rotate ----------------
static void lcdShowPage(uint8_t page) {
  lcd.clear();
  switch (page % 6) {
    case 0: lcdPrintCentered(0, "VOLTAGE");      lcdPrintValueCentered(1, gV, 2, "V");   break;
    case 1: lcdPrintCentered(0, "CURRENT");      lcdPrintValueCentered(1, gI, 3, "A");   break;
    case 2: lcdPrintCentered(0, "POWER");        lcdPrintValueCentered(1, gP, 1, "W");   break;
    case 3: lcdPrintCentered(0, "ENERGY");       lcdPrintValueCentered(1, gE, 3, "KWH"); break;
    case 4: lcdPrintCentered(0, "FREQUENCY");    lcdPrintValueCentered(1, gF, 2, "HZ");  break;
    case 5: lcdPrintCentered(0, "POWER FACTOR"); lcdPrintValueCentered(1, gPF,3, "");    break;
  }
}

// ---------------- Dynamic periodic policy by mode ----------------
void setupPeriodicByMode(SendMode mode) {
  // Remove previous periodic timer (if any)
  if (tPeriodic >= 0) {
    timer.deleteTimer(tPeriodic);
    tPeriodic = -1;
  }

  currentMode = mode;

  if (currentMode == MODE_LOW) {
    // I < 0.1 A -> send all every 60s (use latest sampled values)
    tPeriodic = timer.setInterval(60000, [](){
      blynkPushAll();
    });
    Serial.println(F("[MODE] LOW load: send ALL every 60s"));
  } else {
    // I >= 0.1 A -> send I/P/E every 3s (use latest sampled values)
    tPeriodic = timer.setInterval(3000, [](){
      blynkPushIPE();
    });
    Serial.println(F("[MODE] HIGH load: send I/P/E every 3s"));
  }
}

// ---------------- Arduino standard ----------------
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println(F("\n=== PZEM + LCD + Blynk (auto policy by I=0.1A) ==="));

  // LCD
  lcd.begin();
  lcd.backlight();
  lcd.clear();
  lcdPrintCentered(0, "BOOTING");
  lcdPrintCentered(1, "WIFI & PZEM");

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print(F("[WiFi] Connecting"));
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    Serial.print('.');
    delay(300);
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("[WiFi] OK IP="));
    Serial.println(WiFi.localIP());
  } else {
    Serial.println(F("[WiFi] Failed (continue)"));
  }

  // Blynk
  Blynk.config(BLYNK_AUTH_TOKEN);
  if (WiFi.status() == WL_CONNECTED) Blynk.connect(5000);

  // Initial mode (default LOW until we read a valid I)
  setupPeriodicByMode(MODE_LOW);

  last1s = millis();
}

void loop() {
  Blynk.run();
  timer.run();

  const unsigned long now = millis();

  // 1) Sample + Serial + LCD every ~1s
  if (now - last1s >= 1000UL) {
    last1s = now;

    bool ok = readPZEMAll();
    serialPrintAll();
    lcdShowPage(lcdPage++);

    // Event check (>=20% change)
    detectAndPushCurrentChange();

    // One-shot after first valid read
    if (!firstSent && ok) {
      firstSent = true;
      blynkPushAll();
      Serial.println(F("[BOOT] One-shot push to Blynk done."));
    }

    // ---- Dynamic mode switching by current threshold ----
    if (!isnan(gI)) {
      if (gI >= CURRENT_MODE_THRESHOLD && currentMode != MODE_HIGH) {
        setupPeriodicByMode(MODE_HIGH);
        // Optional: immediate push to mark transition
        blynkPushIPE();
      } else if (gI < CURRENT_MODE_THRESHOLD && currentMode != MODE_LOW) {
        setupPeriodicByMode(MODE_LOW);
        // Optional: immediate push to mark transition
        blynkPushAll();
      }
    }
  }
}
