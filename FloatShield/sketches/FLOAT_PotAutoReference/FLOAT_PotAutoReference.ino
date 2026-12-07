/*
  FLOAT_PotAutoReference - FloatShield RELEASE 1 (brez DAC, ventilator preko MOSFET-a, PWM na pinu 3).
  Visina valja sledi referencnemu potenciometru na ploscici (A0).
  Enako kot FLOAT_PotReference, vendar SE ZAGNE SAM: ko prikljucis 12 V adapter, ni treba USB ne ukaza g.

  NE uporablja knjiznice AutomationShield (njen .cpp je vedno preveden za release 4 = DAC,
  ki ga ta ploscica nima). Uporablja kopijo gonilnika VL53L0X iz te mape.

  NAPAJANJE: 12 V adapter v Arduino. USB ni potreben (z USB samo je ventilator presibak).
  BREZ USB NI UKAZOV x IN s: ventilator ustavis z izklopom 12 V adapterja.
  Ob napaki (senzor, valj ni na dnu ...) se ventilator ugasne, LED na plosci (pin 13) pa hitro utripa.

  Potek vsakih 25 ms (loop):
    1. readCylinder()     visina valja iz laserskega senzorja (0 % dno .. 100 % vrh)
    2. updateReference()  potenciometer -> gladka referenca (prefilter z omejitvijo hitrosti in pospeska)
    3. computeFan()       ventilator % = feed-forward iz modela + PID popravek (+ varnostni primeri)
    4. applyFan()         omejitev spreminjanja ventilatorja in zapis PWM
    5. printLog()         r (referenca), y (valj), u (ventilator), p (potenciometer) za Serial Plotter

  Potek programa:
    1. Ventilator OFF, preverjanje senzorja (20 meritev) = razdalja do dna. Slab senzor -> STOP.
    2. Premor AUTO_START_DELAY_MS, nato samodejni zagon.
    3. Valj sledi potenciometru.

  Tipke (samo ce je prikljucen USB in odprt Serial Monitor, nato Send):
    x = STOP, ventilator se takoj izklopi.
    s = konec: referenca se mehko spusti na 5 %, ventilator se upocasni na 0 in program se konca.

  Serial Plotter 115200: r (zglajena referenca %), y (valj %), u (ventilator %), p (potenciometer %).

  Nastavitve:
    WN, V_MAX, A_MAX  kako gladko/pocasi se premika referenca (manjse = pocasneje; WN 0.6 .. 1.0)
    KP, TI, TD        PID popravek
    K_FF, TB_FF       model valja za feed-forward

  Varnost:
    - Samo FAN_PIN (3) je izhod. A0 se samo bere.
    - Izklop ventilatorja je prva stvar v setup(); pin 3 je LOW ob resetu Arduina.
    - Ventilator je vedno omejen na 0..U_MAX, hitrost spreminjanja je omejena, deluje zascita pred stropom.
    - Watchdog: ce se program zatakne za 2 s, se plosca resetira -> pin 3 postane vhod
      -> gate MOSFET-a je na LOW -> ventilator OFF.
*/
#include <Wire.h>
#include <avr/wdt.h>
#include "VL53L0X.h"

// ----------------------------------------------------------------- nastavitve
const int FAN_PIN = 3;                 // ventilator (gate MOSFET-a)
const int POT_PIN = A0;                // potenciometer za referenco
const unsigned long TS_MS = 25;        // vzorcenje
const float TS_SEC = TS_MS / 1000.0;       // vzorcenje v sekundah
const unsigned long AUTO_START_DELAY_MS = 3000;   // premor po meritvi dna do zagona ventilatorja

// valj in senzor
const float D_TOP_MM = 14.0;           // izmerjeno: valj ob vrhu je 14 mm od senzorja
const float CEIL_GUARD_MM = 45.0;      // blizje kot to -> ventilator se zmanjsa (valj ~ 92 %)
const float Y_ON_BOTTOM = 3.0;         // pod to vrednostjo (%) valj lezi na dnu
const float Y_ALPHA = 0.5;             // glajenje visine valja
const float V_ALPHA = 0.15;            // glajenje hitrosti valja

// ventilator
const float U_HOVER = 42.5;            // izmerjeno lebdenje 41-44 % (identificirano 42.4)
const float U_LIFT = 47.0;             // najmanj % ventilatorja, ko valj lezi na dnu in je referenca nad njim
const float U_GUARD = 32.0;            // % ventilatorja v zascitu pred stropom (valj se pocasi spusti)
const float U_MAX = 60.0;              // ventilator nikoli nad tem
const float MAX_UP_STEP = 0.5;         // % ventilatorja na vzorec navzgor   (= 20 %/s)
const float MAX_DOWN_STEP = 2.0;       // % ventilatorja na vzorec navzdol   (= 80 %/s)
const unsigned long FANOFF_MS = 2000;  // ob koncu se ventilator v tem casu upocasni do 0

// referenca s potenciometra
const float R_MIN = 10.0, R_MAX = 75.0;       // potenciometer 0..100 % -> obmocje reference (%)
const float BOTTOM_PCT = 5.0;                 // referenca ob koncu (tipka s)
const float POT_ALPHA = 0.2;                  // glajenje potenciometra
const float POT_RAW_MAX = 1020.0;             // izmerjeno: gumb doseze ~1021 od 1023

// prefilter reference
const float WN = 0.8;                         // 1/s: manjse = gladkeje in pocasneje
const float V_MAX = 6.0;                      // omejitev hitrosti reference, % na sekundo
const float A_MAX = 2.0;                      // omejitev pospeska reference, % na sekundo^2

// model za feed-forward
const float K_FF = 4.35;                      // hitrost valja v %/s za 1 % ventilatorja nad lebdenjem
const float TB_FF = 1.1;                      // casovna konstanta valja, s

// PID popravek
const float KP = 0.6, TI = 4.0, TD = 0.4;

// pragovi, ki jih uporabljata zagon z dna in konec
const float REF_WAIT_ABOVE_CYLINDER = Y_ON_BOTTOM + 5.0;   // valj se se ne dvigne -> referenca caka tu
const float LIFT_REF_MIN = Y_ON_BOTTOM + 3.0;          // referenca nad tem -> valj je treba dvigniti
const float FINISH_REF_MAX = BOTTOM_PCT + 1.0;         // referenca je prisla na dno
const float FINISH_CYLINDER_MAX = BOTTOM_PCT + 5.0;        // valj je prisel na dno

// ----------------------------------------------------------------- spremenljivke
VL53L0X sensor;
bool sensorRunning = false;
float dBottom = 0;                            // izmerjena razdalja do dna (mm)
float dist = 0;                               // trenutna razdalja od senzorja (mm)

float yF = 0, yPrev = 0, vF = 0;              // valj: visina (zglajena), prejsnja visina, hitrost (zglajena)
float potF = 0, rPot = 0;                     // potenciometer (zglajen) in referenca, ki jo zahteva
float rF = 0, rV = 0, rAcc = 0;               // gladka referenca: pozicija, hitrost, pospesek
float eSum = 0;                               // integral PID
float uCmd = 0, uStart = 0;                   // ventilator %, ki je zapisan; ventilator % ob zacetku upocasnjevanja

bool firstSample = true, finishing = false, rampDown = false;
int badCount = 0;
unsigned long tNext = 0, tRamp = 0, logCount = 0, guardCount = 0;

// Po resetu z watchdogom AVR watchdog se naprej tece (15 ms) -> izklopimo ga cim prej,
// pred setup(), da se plosca ne resetira v neskoncnost.
void earlyWdtOff(void) __attribute__((naked, used, section(".init3")));
void earlyWdtOff(void) { MCUSR = 0; wdt_disable(); }

// ================================================================= strojna oprema
void fanWrite(float pct) {
  pct = constrain(pct, 0.0, U_MAX);
  analogWrite(FAN_PIN, (int)(pct * 255.0 / 100.0));
}

void stopAll(const __FlashStringHelper *why, bool error) {
  analogWrite(FAN_PIN, 0);
  digitalWrite(FAN_PIN, LOW);
  wdt_disable();
  if (sensorRunning) sensor.stopContinuous();
  Serial.print(error ? F("!!! STOP: ") : F(">> Stop: ")); Serial.println(why);
  Serial.print(F(">> Zascita pred stropom je bila aktivna v ")); Serial.print(guardCount); Serial.println(F(" vzorcih."));
  Serial.println(F(">> Ventilator OFF. Za nov zagon izklopi in vklopi napajanje (ali pritisni RESET)."));
  pinMode(LED_BUILTIN, OUTPUT);               // brez USB: LED na plosci utripa ob ustavitvi
  while (1) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(error ? 150 : 1000);
  }
}

// Razdalja v mm ali -1, ce meritev ni uspela ali ni verjetna.
float checkedDistance() {
  float d = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred() || d <= 0 || d > 600) return -1;
  return d;
}

// Polozaj potenciometra 0..100 %
float readPot() {
  float p = analogRead(POT_PIN) / POT_RAW_MAX;
  return constrain(p, 0.0, 1.0) * 100.0;
}

float potToReference(float pot) {
  return R_MIN + pot * (R_MAX - R_MIN) / 100.0;
}

// Tipke iz Serial Monitorja: x = stop, s = konec.
void checkUserInput() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'x' || c == 'X') stopAll(F("ustavljeno s tipko x"), false);
  if (c == 's' || c == 'S') {
    finishing = true;
    Serial.println(F(">> Konec: spuscam valj, nato se ventilator upocasni do 0."));
  }
}

// ================================================================= zagon senzorja
// VL53L0X ostane pod napetostjo tudi ob resetu Arduina (upload, RESET, odprt Serial Monitor).
// Ce je ostal v continuous nacinu, init() ne uspe. Programski reset senzorja (register 0xBF,
// kot ST VL53L0X_ResetDevice) ga vrne v zacetno stanje, enako kot odklop napajanja.
// Vrne true, ce se je senzor odzval.
bool sensorSoftReset() {
  sensor.writeReg(0xBF, 0x00);
  delay(5);
  sensor.writeReg(0xBF, 0x01);
  for (int i = 0; i < 100; i++) {              // najvec ~200 ms cakanja na model ID (0xEE)
    delay(2);
    if (sensor.readReg(0xC0) == 0xEE) return true;
  }
  return false;
}

void initSensor() {
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  sensor.setTimeout(500);
  if (!sensorSoftReset()) Serial.println(F("Opomba: reset senzorja ni potrjen, poskusam init"));
  if (!sensor.init()) stopAll(F("init senzorja ni uspel - odklopi VSE napajanje za 10 s"), true);
  sensor.setMeasurementTimingBudget(20000);
  sensor.startContinuous();
  sensorRunning = true;
}

// Preverjanje senzorja z ugasnjenim ventilatorjem = kalibracija dna.
void calibrateBottom() {
  int good = 0;
  float dSum = 0;
  Serial.print(F("Preverjanje senzorja (ventilator OFF), mm:"));
  for (int i = 0; i < 20; i++) {
    float d = checkedDistance();
    Serial.print(' '); Serial.print(d, 0);
    if (d > 0) { good++; dSum += d; }
  }
  Serial.println();
  if (good < 18) stopAll(F("senzor ni zanesljiv - ventilator ostane OFF"), true);

  dBottom = dSum / good;
  Serial.print(F("Dno (valj miruje): ")); Serial.print(dBottom, 0);
  Serial.print(F(" mm, vrh (konstanta): ")); Serial.print(D_TOP_MM, 0); Serial.println(F(" mm"));
  if (dBottom < 300) stopAll(F("valj ne miruje na dnu - preveri in naredi RESET"), true);
}

void printStartReference() {
  potF = readPot();
  Serial.print(F("Potenciometer: ")); Serial.print(potF, 1);
  Serial.print(F(" % -> referenca ")); Serial.print(potToReference(potF), 1); Serial.println(F(" %"));
}

void autoStart() {
  Serial.print(F("Samodejni zagon cez ")); Serial.print(AUTO_START_DELAY_MS / 1000.0, 0); Serial.println(F(" s."));
  delay(AUTO_START_DELAY_MS);
}

// ================================================================= 1. korak: valj
float heightFromDistance(float d) {
  return constrain((dBottom - d) * 100.0 / (dBottom - D_TOP_MM), 0.0, 100.0);   // 0 dno .. 100 vrh
}

// Vse se zacne pri prvi pravi meritvi.
void startFromCylinder(float y) {
  yF = y; yPrev = y; rF = y; rV = 0; vF = 0;
  firstSample = false;
}

void filterCylinder(float y) {
  yF += Y_ALPHA * (y - yF);
  vF += V_ALPHA * ((yF - yPrev) / TS_SEC - vF);   // hitrost valja, % na sekundo
  yPrev = yF;
}

// Vrne false, ce senzor ni dal veljavne meritve (vzorec se preskoci; 3 zaporedne napake = STOP).
bool readCylinder() {
  dist = checkedDistance();
  if (dist < 0) {
    if (++badCount >= 3) stopAll(F("meritve senzorja ne uspejo"), true);
    return false;
  }
  badCount = 0;

  float y = heightFromDistance(dist);
  if (firstSample) startFromCylinder(y);
  filterCylinder(y);
  return true;
}

// ================================================================= 2. korak: referenca
// Kriticno dusen sistem 2. reda z omejitvijo hitrosti in pospeska.
void moveReference(float rTarget) {
  rAcc = WN * WN * (rTarget - rF) - 2.0 * WN * rV;
  rAcc = constrain(rAcc, -A_MAX, A_MAX);
  rV = constrain(rV + TS_SEC * rAcc, -V_MAX, V_MAX);
  rF += TS_SEC * rV;
}

bool cylinderOnBottom() {
  return yF < Y_ON_BOTTOM;
}

// Dokler valj lezi na dnu, ventilator potrebuje ~2 s do moci za dvig. Referenca zato caka tik
// nad valjem (sicer pobegne in valj prestreli).
void holdReferenceAboveCylinder() {
  if (cylinderOnBottom() && rF > REF_WAIT_ABOVE_CYLINDER) {
    rF = REF_WAIT_ABOVE_CYLINDER; rV = 0; rAcc = 0;
  }
}

// Ob koncu: ko sta referenca in valj nizko, zacni upocasnjevati ventilator do 0.
void startRampDownWhenLow() {
  if (finishing && !rampDown && rF <= FINISH_REF_MAX && yF <= FINISH_CYLINDER_MAX) {
    rampDown = true; tRamp = millis(); uStart = uCmd;
  }
}

void updateReference() {
  potF += POT_ALPHA * (readPot() - potF);
  rPot = potToReference(potF);

  moveReference(finishing ? BOTTOM_PCT : rPot);
  holdReferenceAboveCylinder();
  startRampDownWhenLow();
}

// ================================================================= 3. korak: ventilator
// CEILING GUARD: valj je preblizu vrha -> ventilator pod lebdenjem, valj se pocasi spusti.
float ceilingGuardFan() {
  eSum = 0;
  guardCount++;
  return U_GUARD;
}

// Konec: ventilator linearno pade z trenutne vrednosti na 0 v FANOFF_MS, nato se program konca.
float rampDownFan() {
  float s = (millis() - tRamp) / (float)FANOFF_MS;
  if (s >= 1.0) stopAll(F("valj spuscen, konec"), false);
  return uStart * (1.0 - s);
}

// hover + (hitrost reference + Tb * pospesek reference) / K
float feedForwardFan() {
  return U_HOVER + (rV + TB_FF * rAcc) / K_FF;
}

// P na napaki, I na vsoti napak, D na napaki hitrosti.
float pidCorrection(float e, float eSumNew) {
  float pTerm = e;
  float iTerm = TS_SEC / TI * eSumNew;
  float dTerm = TD * (rV - vF);
  return KP * (pTerm + iTerm + dTerm);
}

// Anti-windup: integriramo samo, ko ni nasicenja IN se valj lahko prosto giblje.
bool canIntegrate(float u) {
  return u > 0.0 && u < U_MAX && !cylinderOnBottom();
}

// Valj se na dnu "prilepi" do ~46 %, zato mu to damo, ko je referenca nad njo.
float liftOffFan(float u) {
  if (cylinderOnBottom() && rF > LIFT_REF_MIN && u < U_LIFT) return U_LIFT;
  return u;
}

float regulatedFan() {
  float e = rF - yF;
  float eSumNew = eSum + e;
  float u = feedForwardFan() + pidCorrection(e, eSumNew);

  if (canIntegrate(u)) eSum = eSumNew;
  return liftOffFan(u);
}

float computeFan() {
  if (dist < CEIL_GUARD_MM) return ceilingGuardFan();
  if (rampDown) return rampDownFan();
  return regulatedFan();
}

// ================================================================= 4. in 5. korak
// Ventilator se sme na vzorec spremeniti le malo (pocasi navzgor, hitreje navzdol).
void applyFan(float u) {
  uCmd += constrain(u - uCmd, -MAX_DOWN_STEP, MAX_UP_STEP);
  uCmd = constrain(uCmd, 0.0, U_MAX);
  fanWrite(uCmd);
}

// Vsak 4. vzorec (10 vrstic na sekundo) za Serial Plotter.
void printLog() {
  if (++logCount % 4 != 0) return;
  Serial.print(F("r:")); Serial.print(rF, 1);
  Serial.print(F(",y:")); Serial.print(yF, 1);
  Serial.print(F(",u:")); Serial.print(uCmd, 1);
  Serial.print(F(",p:")); Serial.println(rPot, 1);
}

// ================================================================= setup in loop
void setup() {
  digitalWrite(FAN_PIN, LOW);                 // ventilator OFF pred vsem drugim
  pinMode(FAN_PIN, OUTPUT);

  Serial.begin(115200);
  Serial.println(F("\n=== FloatShield R1 PotAutoReference - referenca s potenciometra, samodejni zagon (A0), ventilator na pinu 3 ==="));

  initSensor();
  calibrateBottom();
  printStartReference();
  autoStart();

  wdt_enable(WDTO_2S);                        // zatakne > 2 s -> reset -> ventilator OFF
  Serial.println(F(">> Tece. Vrti gumb. Brez USB: ventilator ustavis z izklopom 12 V. Z USB: x = stop, s = spusti in koncaj."));
  tNext = millis();
}

void loop() {
  wdt_reset();
  checkUserInput();
  if (millis() - tNext < TS_MS) return;       // fiksno vzorcenje
  tNext += TS_MS;

  if (!readCylinder()) return;                    // ni veljavne meritve: preskoci vzorec
  updateReference();
  applyFan(computeFan());
  printLog();
}
