// Power Buggy ECM - ESP32 Fuel Controller
// 4-Magnet Distributor, 2x Hall Sensors (90° apart), Dual Injector Banks
// FULLY COMPATIBLE WITH WEB DASHBOARD (Web Bluetooth)
// (C) 2021 John Patterson - Enhanced 2025

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <esp_task_wdt.h>

#define WDT_TIMEOUT 3

// ----------------- Pinout -----------------
const int hallPinA = 19;
const int hallPinB = 18;
const int injPinA = 5;
const int injPinB = 4;
const int pumpPin = 2;
const int statusLEDPin = 13;
const int redlineLEDPin = 12;
const int mapPin = 34;
const int coolantPin = 35;

// ----------------- Engine Constants -----------------
const int pulsesPerRevolution = 4;
const double Pascals_Per_ADC_Unit = 122.1;
const int vacuum_ADC_value = 102;
const double atmospherePascals = 101000.0;
const unsigned long injectorUpdateInterval = 30000;
const unsigned long primeTime = 120;
const unsigned long pumpTime = 300;
const unsigned long richStartupTime = 12000;
const double displacement_Liters = 1.776;
const double injector_MaxGramsPerMinute = 345; // per injector
const double stallRPM = 120.0;
const double crankingRPM = 400.0;
const double crankingDC = 0.18;
const double min_safe_OnTime = 1800;

// Air model
const double airMolarMass = 28.9;
const double R_Liter_Pascal_Kelvin = 8314.0;

// Rev limit
const double RevLimiter = 4500;

// ----------------- Tunable Parameters (Flash Saved) -----------------
struct TuneParams {
  double min_DC_running = 0.018;
  double min_DC_startup = 0.045;
  double vacuum_ROC_Multiplier = 2.0e-9;
  double vacuum_ROC_Cut_In = 45000;
  double fuel_comp = 1.0;
  double airTempKelvin = 298.0;
  double AFR[10][10] = {
    {12.0,12.0,12.0,12.0,12.0,12.0,11.0,11.0,11.0,11.0},
    {12.0,13.0,13.0,13.0,13.0,12.0,12.0,12.0,11.0,11.0},
    {12.0,13.0,13.0,13.0,13.0,13.0,12.0,12.0,12.0,11.0},
    {14.0,14.0,14.0,14.0,13.0,12.0,12.0,12.0,12.0,11.0},
    {14.0,14.0,14.0,13.0,13.0,12.0,12.0,12.0,12.0,11.0},
    {14.0,14.0,14.0,13.0,13.0,12.0,12.0,12.0,12.0,11.0},
    {14.0,14.0,13.0,13.0,12.0,12.0,12.0,12.0,12.0,11.0},
    {14.0,14.0,13.0,13.0,13.0,12.0,12.0,12.0,12.0,11.0},
    {14.0,14.0,13.0,13.0,13.0,13.0,12.0,12.0,11.0,11.0},
    {14.0,14.0,13.0,13.0,13.0,13.0,12.0,11.0,11.0,11.0}
  };
} tune;

Preferences prefs;
double min_DC = 0.045;  // startup value

// ----------------- Runtime Variables -----------------
volatile unsigned long lastTriggerMicros = 0;
volatile unsigned long pulseInterval = 1000000;
volatile int triggerCount = 0;

unsigned long injOnTimeA = 0, injOffTimeA = 0;
unsigned long injOnTimeB = 0, injOffTimeB = 0;
unsigned long injOnDelayA = 0, injOffDelayA = 0;
unsigned long injOnDelayB = 0, injOffDelayB = 0;

bool injActiveA = false, injActiveB = false;
bool stalled = true;

double engineRPM = 0;
double enginePressure = 0;
double engineAFR = 14.0;
double engineDC = 0;
double vacROC = 0;
unsigned long lastMAP = 0;

// ----------------- BLE UUIDs (Web Dashboard) -----------------
#define SERVICE_UUID        "0000abcd-0000-1000-8000-00805f9b34fb"
#define CHAR_LIVE_UUID      "0000abc1-0000-1000-8000-00805f9b34fb"  // Notify: RPM,MAP,AFR,DC,Temp
#define CHAR_PARAMS_UUID    "0000abc3-0000-1000-8000-00805f9b34fb"  // Write: cmd + float
#define CHAR_SAVE_UUID      "0000abc4-0000-1000-8000-00805f9b34fb"  // Write: save

BLECharacteristic *pCharLive, *pCharParams, *pCharSave;

// ----------------- BLE Callbacks -----------------
class ParamsCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) {
    std::string value = pChar->getValue();
    if (value.length() < 5) return;

    uint8_t cmd = value[0];
    float fval = *(float*)(value.c_str() + 1);

    switch (cmd) {
      case 0x01: tune.min_DC_running = fval; if (!stalled) min_DC = fval; break;
      case 0x02: tune.min_DC_startup = fval; if (millis() < richStartupTime) min_DC = fval; break;
      case 0x03: tune.vacuum_ROC_Multiplier = fval; break;
      case 0x04: tune.vacuum_ROC_Cut_In = fval; break;
      case 0x05: tune.fuel_comp = fval; break;
      case 0x06: tune.airTempKelvin = fval; break;
      default:
        if (cmd >= 0x10 && cmd < 0x74) {
          int rpmIdx = (cmd - 0x10) / 10;
          int mapIdx = (cmd - 0x10) % 10;
          if (rpmIdx < 10 && mapIdx < 10) {
            tune.AFR[rpmIdx][mapIdx] = fval;
          }
        }
        break;
    }
  }
};

class SaveCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) {
    prefs.begin("tune", false);
    prefs.putBytes("params", &tune, sizeof(tune));
    prefs.end();
    Serial.println("Tune saved to flash");
  }
};

// ----------------- ISR: Hall Trigger -----------------
void IRAM_ATTR hallISR() {
  unsigned long now = micros();
  pulseInterval = now - lastTriggerMicros;
  lastTriggerMicros = now;
  triggerCount++;

  bool bankA = (triggerCount % 2 == 1);
  scheduleInjection(bankA);
}

// ----------------- Core Functions -----------------
double readMAP() {
  int raw = analogRead(mapPin);
  double p = (raw - vacuum_ADC_value) * Pascals_Per_ADC_Unit;
  return max(p, 0.0);
}

double readCoolantTempC() {
  int raw = analogRead(coolantPin);
  if (raw < 50) return 120;
  double r = 10000.0 * (4095.0 / raw - 1.0);
  double tK = 1.0 / (log(r / 10000.0) / 3950.0 + 1.0 / 298.15);
  return tK - 273.15;
}

double getRPM() {
  if (pulseInterval > 1000000) return 0;
  return (1000000.0 * 60.0) / (pulseInterval * pulsesPerRevolution);
}

int getMAPIndex(double p) {
  double t[] = {10342,20684,31026,41368,51710,62052,72395,82737,93079,999999};
  for (int i = 0; i < 9; i++) if (p < t[i]) return i;
  return 9;
}

int getRPMBand(double rpm) {
  int b[] = {500,1000,1500,2000,2500,3000,3500,4000,4500,5000};
  for (int i = 0; i < 9; i++) if (rpm < b[i]) return i;
  return 9;
}

double getTargetAFR() {
  int m = getMAPIndex(enginePressure);
  int r = getRPMBand(engineRPM);
  return tune.AFR[r][m];
}

void updateVacROC() {
  vacROC = enginePressure - lastMAP;
  if (vacROC < 0) vacROC = 0;
  lastMAP = enginePressure;
}

double getInjectorDC() {
  double volFlow = displacement_Liters * engineRPM / 2.0;
  double airDensity = enginePressure * airMolarMass / (R_Liter_Pascal_Kelvin * tune.airTempKelvin);
  double massAir = volFlow * airDensity;

  double afr = getTargetAFR();
  if (enginePressure > tune.vacuum_ROC_Cut_In) {
    afr -= tune.vacuum_ROC_Multiplier * vacROC;
  }
  afr *= tune.fuel_comp;

  double massFuelPerInj = (massAir / 2.0) / afr;
  double dc = massFuelPerInj / injector_MaxGramsPerMinute;

  if (engineRPM < crankingRPM && engineRPM > 50) dc = max(dc, crankingDC);
  double tempC = readCoolantTempC();
  if (tempC < 70) dc *= (1.0 + (70 - tempC) * 0.012);

  return constrain(dc, min_DC, 1.0);
}

void scheduleInjection(bool bankA) {
  engineRPM = getRPM();
  enginePressure = readMAP();
  updateVacROC();
  engineAFR = getTargetAFR();
  engineDC = getInjectorDC();

  unsigned long on = (unsigned long)(injectorUpdateInterval * engineDC);
  if (on < min_safe_OnTime) on = min_safe_OnTime;
  unsigned long total = (unsigned long)(on / engineDC);
  unsigned long off = total - on;

  if (bankA) {
    injOnDelayA = on; injOffDelayA = off;
    if (!injActiveA) { digitalWrite(injPinA, HIGH); injActiveA = true; injOnTimeA = micros(); }
  } else {
    injOnDelayB = on; injOffDelayB = off;
    if (!injActiveB) { digitalWrite(injPinB, HIGH); injActiveB = true; injOnTimeB = micros(); }
  }
}

// ----------------- Setup -----------------
void setup() {
  Serial.begin(115200);
  Serial.println("Power Buggy ECM + Web Dashboard");

  // Load tune
  prefs.begin("tune", true);
  if (prefs.getBytesLength("params") == sizeof(tune)) {
    prefs.getBytes("params", &tune, sizeof(tune));
    Serial.println("Tune loaded");
  }
  prefs.end();
  min_DC = tune.min_DC_startup;

  // Pins
  pinMode(hallPinA, INPUT_PULLUP);
  pinMode(hallPinB, INPUT_PULLUP);
  pinMode(injPinA, OUTPUT); pinMode(injPinB, OUTPUT);
  pinMode(pumpPin, OUTPUT); pinMode(statusLEDPin, OUTPUT); pinMode(redlineLEDPin, OUTPUT);
  digitalWrite(injPinA, LOW); digitalWrite(injPinB, LOW);

  // Prime
  digitalWrite(pumpPin, HIGH);
  delay(pumpTime);
  digitalWrite(injPinA, HIGH); digitalWrite(injPinB, HIGH);
  delay(primeTime);
  digitalWrite(injPinA, LOW); digitalWrite(injPinB, LOW);

  // Interrupts
  attachInterrupt(digitalPinToInterrupt(hallPinA), hallISR, RISING);
  attachInterrupt(digitalPinToInterrupt(hallPinB), hallISR, RISING);

  // BLE
  BLEDevice::init("PowerBuggy_ECM");
  BLEServer *pServer = BLEDevice::createServer();
  BLEService *pService = pServer->createService(SERVICE_UUID);

  pCharLive = pService->createCharacteristic(CHAR_LIVE_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pCharLive->addDescriptor(new BLE2902());

  pCharParams = pService->createCharacteristic(CHAR_PARAMS_UUID, BLECharacteristic::PROPERTY_WRITE);
  pCharParams->setCallbacks(new ParamsCallback());

  pCharSave = pService->createCharacteristic(CHAR_SAVE_UUID, BLECharacteristic::PROPERTY_WRITE);
  pCharSave->setCallbacks(new SaveCallback());

  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setAppearance(0x0540);  // Car dashboard
  //pAdvertising->setName("PowerBuggy_ECM");
  pAdvertising->start();

  // Watchdog
  esp_task_wdt_init(WDT_TIMEOUT, true);
  esp_task_wdt_add(NULL);

  Serial.println("Web Dashboard Ready!");
}

// ----------------- Loop -----------------
void loop() {
  esp_task_wdt_reset();
  unsigned long now = micros();

  // Injector A
  if (injActiveA && now - injOnTimeA > injOnDelayA) {
    digitalWrite(injPinA, LOW); injActiveA = false; injOffTimeA = now;
  }
  if (!injActiveA && injOffDelayA > 0 && now - injOffTimeA > injOffDelayA) injOffDelayA = 0;

  // Injector B
  if (injActiveB && now - injOnTimeB > injOnDelayB) {
    digitalWrite(injPinB, LOW); injActiveB = false; injOffTimeB = now;
  }
  if (!injActiveB && injOffDelayB > 0 && now - injOffTimeB > injOffDelayB) injOffDelayB = 0;

  // Status
  stalled = (engineRPM < stallRPM);
  digitalWrite(statusLEDPin, stalled ? (millis() % 600 < 300) : HIGH);
  if (millis() > richStartupTime) min_DC = tune.min_DC_running;
  digitalWrite(redlineLEDPin, engineRPM > RevLimiter ? HIGH : LOW);

  // BLE Notify (50 Hz)
  static unsigned long lastNotify = 0;
  if (millis() - lastNotify >= 20) {
    lastNotify = millis();
    char buf[48];
    snprintf(buf, sizeof(buf), "%.0f,%.1f,%.2f,%.1f,%.1f",
             engineRPM,
             enginePressure / 1000.0,
             engineAFR,
             engineDC * 100.0,
             readCoolantTempC());
    pCharLive->setValue(buf);
    pCharLive->notify();
  }
}
