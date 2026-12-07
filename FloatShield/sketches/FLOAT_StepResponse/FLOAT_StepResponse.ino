/*
  FLOAT_StepResponse - FloatShield RELEASE 1 (ventilator na pinu 3, laser VL53L0X).
  Zaprta zanka (regulator iz v2.6) z referenco in STEPOM ventilatorja, ki ju nastavljamo iz Serial Monitorja.

  Preurejena razlicica FLOAT_StepR1 (v3.2) z ISTO logiko in ISTIMI stevili. Spremenjena je samo organizacija kode:
  loop() je kratek seznam korakov, vsaka naloga je v svoji funkciji. Odstranjena je mrtva koda
  (zascita pred stropom je bila ze izklopljena, omejitvi pozicije koraka sta bili izklopljeni).

  NE uporablja knjiznice AutomationShield. Uporablja kopijo gonilnika VL53L0X iz te mape
  (VL53L0X.h / VL53L0X.cpp). Potenciometer se NE uporablja.

  NAPAJANJE: 12 V adapter v Arduino + USB. Samo z USB je ventilator presibak.

  SERIAL MONITOR: 115200 baud. Konec vrstice "Newline" ali "No line ending" (ukaz se izvede tudi,
  ce 200 ms ne pride noben nov znak).
  Ukazi (vpisi, nato Send):
    g       zagon (po preverjanjih na zacetku)
    r45     REFERENCA 45 % (dovoljeno 10..75). Premakne se gladko (prefilter iz v2.6).
    d10     STEP ventilatorja: ventilator takoj skoci za +10 % (dovoljeno -20..+20) glede na moc,
            ki jo ima v tistem trenutku, in tam ostane. Primer: lebdenje 42 % -> 52 %.
    d-5     enako, a 5 % manj ventilatorja.
    d0      takoj konca step (regulator spet prevzame).
    h       ventilator takoj na LEBDENJE (U_HOVER = 42.5 %) in tam ostane (regulator zamrznjen),
            dokler ne poslas  d0 . Deluje tudi med stepom. Ne deluje med APRBS.
    k1      med stepom regulator dela naprej (step se prisesta njegovemu izhodu).
    k0      med stepom je regulator zamrznjen: ventilator ostane tocno na (moc ob zacetku + step).
            To je privzeto in da cist odziv valja na step.
    t5      najdaljse trajanje stepa d, v sekundah (1..120, privzeto 60).
    a2      APRBS test: 90 s nakljucni stepi ventilatorja do +-2 % (dovoljeno 1..6) se PRISTEJEJO
            izhodu regulatorja, regulator pa drzi valj na referenci. To je nacin za identifikacijo
            sistema v zaprti zanki (varno: valj ne more pobegniti). Cas drzanja 0.5..2.5 s.
            Vsakic isto zaporedje (fiksen seed). Konca se sam po 90 s, ob  d0 , ali ce valj
            zapusti obmocje 12..80 %.
    x       STOP, ventilator takoj OFF (Newline ni potreben).
    s       konec: valj se spusti na 5 %, ventilator se upocasni na 0 in program se konca
            (Newline ni potreben).

  Step se konca sam po 60 s (ukaz t to spremeni; normalno ga koncas z d0) ali ob  d0 . Nato regulator
  prevzame in vrne valj na referenco. Pred naslednjim stepom pocakaj, da se valj umiri.
  Step se ne zacne, ce je valj ze preblizu vrhu (nad 96 %, step navzgor) ali dnu (pod 4 %, step navzdol).
  Nasvet za cist odziv: referenca 30 %, pocakaj da se valj umiri, nato  d10 .

  Log (CSV, glava na zacetku):
    t_ms,ref,r,y_raw,y_filt,u_ctrl,u_app,step,mode
      ref = referenca, ki si jo nastavil, r = zglajena referenca, ki ji regulator sledi,
      y_raw / y_filt = visina valja % (surova / zglajena), u_ctrl = ventilator % pred omejitvijo
      hitrosti, u_app = ventilator %, ki je res zapisan v PWM, step = aktivni step v %, 0 ce ga ni,
      mode: 0 zaprta zanka, 1 step z zamrznjenim regulatorjem, 2 step z aktivnim regulatorjem,
            3 konec, 4 APRBS test (stolpec step takrat vsebuje pristeti ventilator %).
    Hitrost loga: 5 vrstic/s normalno, 40 vrstic/s ob stepu / med APRBS do 4 s po koncu.
    Vrstice, ki se zacnejo z  >>  ali  # , so sporocila, ne podatki.

  Varnost:
    - Samo FAN_PIN (3) je izhod. A0 se sploh ne bere.
    - Izklop ventilatorja je prva stvar v setup(); pin 3 je LOW ob resetu Arduina.
    - Ventilator je vedno 0..U_MAX (65 %); zascite pred stropom NI; watchdog 2 s.
*/
#include <Wire.h>
#include <avr/wdt.h>
#include "VL53L0X.h"

// ----------------------------------------------------------------- nastavitve
const int FAN_PIN = 3;
const unsigned long TS_MS = 25;               // vzorcenje
const float TS_SEC = TS_MS / 1000.0;          // vzorcenje v sekundah

// valj in senzor
const float D_TOP_MM = 14.0;                  // izmerjeno: valj ob vrhu je 14 mm od senzorja
const float Y_ON_BOTTOM = 3.0;                // pod to vrednostjo (%) valj lezi na dnu
const float Y_ALPHA = 0.5;                    // glajenje visine valja
const float V_ALPHA = 0.15;                   // glajenje hitrosti valja

// ventilator
const float U_HOVER = 42.5;                   // lebdenje
const float U_LIFT = 47.0;                    // najmanj % ventilatorja, ko valj lezi na dnu in je referenca nad njim
const float U_MAX = 65.0;                     // ventilator nikoli nad tem (42 % lebdenje + step 20 % potrebuje ~63)
const float MAX_UP_STEP = 0.5;                // normalno: % ventilatorja na vzorec navzgor (20 %/s)
const float MAX_DOWN_STEP = 2.0;              // normalno: % ventilatorja na vzorec navzdol (80 %/s)
const float STEP_SLEW = 10.0;                 // med stepom se ventilator sme spremeniti za toliko na vzorec (= takoj)
const unsigned long FANOFF_MS = 2000;         // ob koncu se ventilator v tem casu upocasni do 0

// referenca
const float R_MIN = 10.0, R_MAX = 75.0;       // dovoljeno obmocje reference (%)
const float BOTTOM_PCT = 5.0;                 // referenca ob koncu (ukaz s)

// regulator (isti kot v2.6)
const float WN = 0.8, V_MAX = 6.0, A_MAX = 2.0;
const float K_FF = 4.35, TB_FF = 1.1;
const float KP = 0.6, TI = 4.0, TD = 0.4;

// pragovi, ki jih uporabljata zagon z dna in konec
const float REF_WAIT_ABOVE_CYLINDER = Y_ON_BOTTOM + 5.0;   // valj se ni dvignjen -> referenca caka tu
const float LIFT_REF_MIN = Y_ON_BOTTOM + 3.0;              // referenca nad tem -> valj je treba dvigniti
const float FINISH_REF_MAX = BOTTOM_PCT + 1.0;             // referenca je prisla na dno
const float FINISH_CYLINDER_MAX = BOTTOM_PCT + 5.0;        // valj je prisel na dno

// step
const float STEP_MAX = 20.0;                  // najvecji step (%)
const float STEP_UP_MAX_Y = 96.0;             // step navzgor se ne zacne nad to visino (%)
const float STEP_DOWN_MIN_Y = 4.0;            // step navzdol se ne zacne pod to visino (%)
const unsigned long BRAKE_MS = 1000;          // po stepu navzgor sme ventilator tako dolgo takoj pasti (zavira valj)
const unsigned long FAST_LOG_AFTER_MS = 4000; // hiter log toliko casa po stepu

// APRBS
const unsigned long APRBS_MS = 90000;         // dolzina APRBS testa
const float APRBS_MAX = 6.0;                  // najvecja amplituda APRBS (%)
const float APRBS_Y_LO = 12.0, APRBS_Y_HI = 80.0;   // APRBS se konca zunaj tega obmocja valja

// ----------------------------------------------------------------- spremenljivke
VL53L0X sensor;
bool sensorRunning = false;
float dBottom = 0;                            // izmerjena razdalja do dna (mm)

float yRaw = 0, yF = 0, yPrev = 0, vF = 0;    // valj: surova visina, zglajena visina, prejsnja visina, zglajena hitrost
float refSet = 30.0;                          // referenca iz Serial Monitorja (%)
float rF = 0, rV = 0, rAcc = 0;               // gladka referenca: pozicija, hitrost, pospesek
float eSum = 0;                               // integral PID
float uCmd = 0, uStart = 0;                   // ventilator %, ki je zapisan; ventilator % ob zacetku upocasnjevanja

bool firstSample = true, finishing = false, rampDown = false;
int badCount = 0, logCount = 0;
unsigned long tNext = 0, tRamp = 0, t0 = 0;

bool stepActive = false, stepKeep = false;    // stepKeep: regulator dela tudi med stepom
bool stepFrozen = false;                      // regulator je zamrznjen v stepu, ki tece (stepKeep ob zacetku, ali ukaz h)
float stepVal = 0, stepBase = 0;              // velikost stepa, ventilator % ob zacetku stepa
unsigned long stepMaxMs = 60000;              // step traja najvec toliko (ukaz t)
unsigned long stepT0 = 0, logFastUntil = 0, brakeUntil = 0;

bool aprbsActive = false;
float aprbsAmp = 0, aprbsVal = 0;
unsigned long aprbsT0 = 0, aprbsNext = 0;

char cmdBuf[16];
byte cmdLen = 0;
unsigned long lastCharMs = 0;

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
  Serial.println(F(">> Ventilator OFF. Pritisni RESET za nov zagon."));
  while (1) {}
}

// Razdalja v mm ali -1, ce meritev ni uspela ali ni verjetna.
float checkedDistance() {
  float d = sensor.readRangeContinuousMillimeters();
  if (sensor.timeoutOccurred() || d <= 0 || d > 600) return -1;
  return d;
}

void printTime() {
  Serial.print(F(">> t=")); Serial.print(millis() - t0);
}

// ================================================================= zagon senzorja
// VL53L0X ostane pod napetostjo tudi ob resetu Arduina. Ce je ostal v continuous nacinu, init() ne
// uspe. Programski reset (register 0xBF) ga vrne v zacetno stanje. Vrne true, ce se je senzor odzval.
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

void printHelp() {
  Serial.println(F("Serial Monitor: 115200 baud, konec vrstice Newline."));
  Serial.println(F("Ukazi: r45 = referenca, d10 = step ventilatorja +10 %, d0 = konec stepa, h = ventilator na lebdenje, k0/k1 = regulator zamrznjen/aktiven, t5 = najdaljsi step v s, a2 = APRBS test, x = stop, s = konec."));
}

void waitForStart() {
  Serial.println(F("Je 12 V adapter prikljucen na Arduino? Vpisi  g  + Send za zagon (referenca 30 %)."));
  while (true) {
    if (Serial.available() && Serial.read() == 'g') break;
  }
}

void printLogHeader() {
  Serial.println(F("# StepResponse (brez omejitev pozicije, brez zascite pred stropom); Ts=25 ms; U_MAX=65; regulator kot v2.6 (WN 0.8, V_MAX 6, A_MAX 2, KP 0.6, TI 4, TD 0.4)"));
  Serial.print(F("# dBottom_mm=")); Serial.println(dBottom, 1);
  Serial.println(F("t_ms,ref,r,y_raw,y_filt,u_ctrl,u_app,step,mode"));
}

// ================================================================= step in APRBS
void endStep(const __FlashStringHelper *why) {
  if (!stepActive) return;
  stepActive = false;
  if (stepVal > 0) brakeUntil = millis() + BRAKE_MS;
  logFastUntil = millis() + FAST_LOG_AFTER_MS;
  printTime();
  Serial.print(F(" ms: step konec (")); Serial.print(why); Serial.println(F("), regulator prevzame."));
}

void endAprbs(const __FlashStringHelper *why) {
  if (!aprbsActive) return;
  aprbsActive = false;
  aprbsVal = 0;
  logFastUntil = millis() + FAST_LOG_AFTER_MS;
  printTime();
  Serial.print(F(" ms: APRBS konec (")); Serial.print(why); Serial.println(F(")."));
}

void startStep(float v) {
  if (finishing) { Serial.println(F(">> Konec poteka, stepov ni vec.")); return; }
  if (v == 0.0) { endStep(F("d0")); endAprbs(F("d0")); return; }
  if (stepActive) { Serial.println(F(">> Step ze tece. Najprej  d0 .")); return; }
  if (aprbsActive) { Serial.println(F(">> APRBS tece. Najprej  d0 .")); return; }

  v = constrain(v, -STEP_MAX, STEP_MAX);
  if ((v > 0 && yF > STEP_UP_MAX_Y) || (v < 0 && yF < STEP_DOWN_MIN_Y)) {
    Serial.println(F(">> Valj je preblizu roba za ta step. Najprej nastavi referenco (npr. r30) in pocakaj."));
    return;
  }

  stepActive = true; stepFrozen = !stepKeep; stepVal = v; stepBase = uCmd; stepT0 = millis();
  logFastUntil = millis() + stepMaxMs + FAST_LOG_AFTER_MS;
  printTime();
  Serial.print(F(" ms: STEP ")); Serial.print(v, 1); Serial.print(F(" % od ventilatorja ")); Serial.print(stepBase, 1);
  Serial.println(stepKeep ? F(" % (regulator aktiven)") : F(" % (regulator zamrznjen)"));
}

// Ventilator takoj na lebdenje in tam ostane (step 0 % od U_HOVER, regulator zamrznjen). Konec: d0.
void startHover() {
  if (finishing) { Serial.println(F(">> Konec poteka, ukaza h ni vec.")); return; }
  if (aprbsActive) { Serial.println(F(">> APRBS tece. Najprej  d0 .")); return; }

  stepActive = true; stepFrozen = true; stepVal = 0; stepBase = U_HOVER; stepT0 = millis();
  logFastUntil = millis() + stepMaxMs + FAST_LOG_AFTER_MS;
  printTime();
  Serial.print(F(" ms: ventilator na lebdenje ")); Serial.print(U_HOVER, 1); Serial.println(F(" %, regulator zamrznjen. Konec: d0."));
}

void startAprbs(float amp) {
  if (finishing) { Serial.println(F(">> Konec poteka, testov ni vec.")); return; }
  if (stepActive) { Serial.println(F(">> Step tece. Najprej  d0 .")); return; }
  if (aprbsActive) { Serial.println(F(">> APRBS ze tece. Za konec  d0 .")); return; }
  if (yF < APRBS_Y_LO + 5.0 || yF > APRBS_Y_HI - 5.0) {
    Serial.println(F(">> Valj ni v srednjem obmocju. Nastavi referenco (npr. r40), pocakaj da se umiri in poskusi znova."));
    return;
  }

  amp = constrain(amp, 1.0, APRBS_MAX);
  randomSeed(12345);
  aprbsActive = true; aprbsAmp = amp; aprbsVal = 0; aprbsT0 = millis(); aprbsNext = millis();
  logFastUntil = millis() + APRBS_MS + FAST_LOG_AFTER_MS;
  printTime();
  Serial.print(F(" ms: APRBS +-")); Serial.print(amp, 1); Serial.println(F(" % za 90 s, regulator aktiven."));
}

void checkStepEnd() {
  if (!stepActive) return;
  if (finishing) endStep(F("konec programa"));
  else if (millis() - stepT0 >= stepMaxMs) endStep(F("cas potekel"));
}

// Nova nakljucna stopnja APRBS: 35..100 % amplitude, drzi 0.5 .. 2.5 s (veckratniki 0.25 s).
void newAprbsLevel() {
  float mag = aprbsAmp * (0.35 + 0.65 * random(0, 1001) / 1000.0);
  aprbsVal = (random(0, 2) ? mag : -mag);
  aprbsNext = millis() + 250UL * (unsigned long)random(2, 11);
}

void updateAprbs() {
  if (!aprbsActive) return;
  if (finishing) endAprbs(F("konec programa"));
  else if (millis() - aprbsT0 >= APRBS_MS) endAprbs(F("90 s koncano"));
  else if (yF < APRBS_Y_LO || yF > APRBS_Y_HI) endAprbs(F("valj izven 12..80 %"));
  else if (millis() >= aprbsNext) newAprbsLevel();
}

// ================================================================= ukazi iz Serial Monitorja
void setReference(float v) {
  refSet = constrain(v, R_MIN, R_MAX);
  printTime();
  Serial.print(F(" ms: referenca ")); Serial.print(refSet, 1); Serial.println(F(" %"));
}

void setLongestStep(float v) {
  stepMaxMs = (unsigned long)(constrain(v, 1.0, 120.0) * 1000.0);
  Serial.print(F(">> Najdaljsi step: ")); Serial.print(stepMaxMs / 1000.0, 1); Serial.println(F(" s"));
}

void setStepKeep(float v) {
  stepKeep = (v > 0.5);
  Serial.println(stepKeep ? F(">> Naslednji stepi: regulator AKTIVEN med stepom.") : F(">> Naslednji stepi: regulator ZAMRZNJEN med stepom."));
}

void runCommand() {
  char k = cmdBuf[0];
  float v = atof(cmdBuf + 1);
  if (k == 'r' || k == 'R') setReference(v);
  else if (k == 'd' || k == 'D') startStep(v);
  else if (k == 'h' || k == 'H') startHover();
  else if (k == 'a' || k == 'A') startAprbs(v);
  else if (k == 't' || k == 'T') setLongestStep(v);
  else if (k == 'k' || k == 'K') setStepKeep(v);
  else Serial.println(F(">> Neznan ukaz. Uporabi r45, d10, d-5, d0, h, k0, k1, t5, a2, x, s."));
}

void runPendingCommand() {
  if (cmdLen == 0) return;
  cmdBuf[cmdLen] = 0;
  runCommand();
  cmdLen = 0;
}

void startFinishing() {
  finishing = true;
  Serial.println(F(">> Konec: spuscam valj, nato se ventilator upocasni do 0."));
}

// x in s delujeta takoj, ostalo je ukaz, ki se izvede ob koncu vrstice ali po 200 ms tisine.
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { runPendingCommand(); continue; }
    if (cmdLen == 0 && (c == 'x' || c == 'X')) stopAll(F("ustavljeno s tipko x"), false);
    if (cmdLen == 0 && (c == 's' || c == 'S')) { startFinishing(); continue; }
    if (cmdLen < sizeof(cmdBuf) - 1) { cmdBuf[cmdLen++] = c; lastCharMs = millis(); }
  }
  if (cmdLen > 0 && millis() - lastCharMs > 200) runPendingCommand();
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
  float d = checkedDistance();
  if (d < 0) {
    if (++badCount >= 3) stopAll(F("meritve senzorja ne uspejo"), true);
    return false;
  }
  badCount = 0;

  yRaw = heightFromDistance(d);
  if (firstSample) startFromCylinder(yRaw);
  filterCylinder(yRaw);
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
  moveReference(finishing ? BOTTOM_PCT : refSet);
  holdReferenceAboveCylinder();
  startRampDownWhenLow();
}

// ================================================================= 3. korak: ventilator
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

// Anti-windup: integriramo samo, ko ni nasicenja, se valj lahko prosto giblje in regulator ni zamrznjen.
bool canIntegrate(float u) {
  return u > 0.0 && u < U_MAX && !cylinderOnBottom() && !(stepActive && stepFrozen);
}

// Valj se na dnu "prilepi" do ~46 %, zato mu to damo, ko je referenca nad njim.
float liftOffFan(float u) {
  if (cylinderOnBottom() && rF > LIFT_REF_MIN && u < U_LIFT) return U_LIFT;
  return u;
}

// Izhod regulatorja + APRBS ali step. Pri stepu z zamrznjenim regulatorjem je ventilator
// natancno (moc ob zacetku stepa + step).
float addTestSignal(float uCtrl) {
  float u = uCtrl;
  if (aprbsActive) u = uCtrl + aprbsVal;
  if (stepActive) u = stepFrozen ? stepBase + stepVal : uCtrl + stepVal;
  return u;
}

float regulatedFan() {
  float e = rF - yF;
  float eSumNew = eSum + e;
  float uCtrl = feedForwardFan() + pidCorrection(e, eSumNew);

  if (canIntegrate(uCtrl)) eSum = eSumNew;
  uCtrl = liftOffFan(uCtrl);
  return addTestSignal(uCtrl);
}

float computeFan() {
  float u = rampDown ? rampDownFan() : regulatedFan();
  return constrain(u, 0.0, U_MAX);
}

// ================================================================= 4. in 5. korak
// Med stepom ali APRBS se ventilator sme spremeniti takoj, sicer le malo (pocasi navzgor, hitreje navzdol).
void applyFan(float u) {
  bool fast = stepActive || aprbsActive;
  float upLim = fast ? STEP_SLEW : MAX_UP_STEP;
  float dnLim = (fast || millis() < brakeUntil) ? STEP_SLEW : MAX_DOWN_STEP;
  uCmd += constrain(u - uCmd, -dnLim, upLim);
  uCmd = constrain(uCmd, 0.0, U_MAX);
  fanWrite(uCmd);
}

byte currentMode() {
  if (finishing) return 3;
  if (stepActive) return stepFrozen ? 1 : 2;
  if (aprbsActive) return 4;
  return 0;
}

// 5 vrstic/s normalno, 40 vrstic/s med stepom in kratek cas po njem.
void printLog(float u) {
  int every = (stepActive || aprbsActive || millis() < logFastUntil) ? 1 : 8;
  if (++logCount < every) return;
  logCount = 0;

  Serial.print(millis() - t0); Serial.print(',');
  Serial.print(refSet, 1); Serial.print(',');
  Serial.print(rF, 1); Serial.print(',');
  Serial.print(yRaw, 1); Serial.print(',');
  Serial.print(yF, 1); Serial.print(',');
  Serial.print(u, 1); Serial.print(',');
  Serial.print(uCmd, 1); Serial.print(',');
  Serial.print(stepActive ? stepVal : (aprbsActive ? aprbsVal : 0.0), 1); Serial.print(',');
  Serial.println(currentMode());
}

// ================================================================= setup in loop
void setup() {
  digitalWrite(FAN_PIN, LOW);                 // ventilator OFF pred vsem drugim
  pinMode(FAN_PIN, OUTPUT);

  Serial.begin(115200);
  Serial.println(F("\n=== FloatShield R1 StepResponse - referenca in step ventilatorja iz Serial Monitorja ==="));

  initSensor();
  calibrateBottom();
  printHelp();
  waitForStart();

  wdt_enable(WDTO_2S);                        // zatakne > 2 s -> reset -> ventilator OFF
  printLogHeader();
  t0 = millis();
  tNext = millis();
}

void loop() {
  wdt_reset();
  handleSerial();
  if (millis() - tNext < TS_MS) return;       // fiksno vzorcenje
  tNext += TS_MS;

  if (!readCylinder()) return;                // ni veljavne meritve: preskoci vzorec
  checkStepEnd();
  updateAprbs();
  updateReference();
  float u = computeFan();
  applyFan(u);
  printLog(u);
}
