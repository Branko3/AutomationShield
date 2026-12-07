# FLOAT_StepResponse – opis programa

## 1. Kaj program dela

Program je namenjen **testiranju in identifikaciji** sistema FloatShield R1 (ventilator preko MOSFET-a, brez DAC). Regulator (isti kot v `FLOAT_PotReference`) drži valj na referenci, ki jo vpišemo v Serial Monitor. Poleg tega lahko:

- **spremenimo referenco** (`r45`): valj se gladko premakne na novo višino;
- **naredimo step ventilatorja** (`d10`): ventilator skoči za +10 % glede na trenutno moč in tam ostane, nato opazujemo odziv valja;
- **ventilator vrnemo na lebdenje** (`h`): ventilator gre takoj na `U_HOVER` (42,5 %) in tam ostane;
- **zaženemo APRBS test** (`a2`): 90 s majhnih naključnih stepov, prištetih izhodu regulatorja, medtem ko regulator drži valj na referenci.

Potenciometer se ne uporablja. Vse se nastavlja iz Serial Monitorja.

**Potek:** ventilator OFF → preverjanje senzorja in meritev dna → čakanje na `g` + Send → vsakih 25 ms: meritev, referenca, ventilator, izpis v CSV.

## 2. Ukazi (Serial Monitor, 115200 baud, Newline)

Ukaz se izvede tudi brez Newline, če 200 ms ne pride noben nov znak.

| Ukaz | Kaj naredi |
|---|---|
| `g` | zagon po preverjanjih na začetku (referenca 30 %) |
| `r45` | referenca 45 % (dovoljeno 10..75) |
| `d10`, `d-5` | step ventilatorja za +10 % / -5 % glede na moč v tistem trenutku (dovoljeno -20..+20) |
| `d0` | takoj konča step ali APRBS, regulator spet prevzame |
| `h` | ventilator takoj na `U_HOVER`, regulator zamrznjen; konec z `d0` ali po času `t`; ne deluje med APRBS |
| `k0` | med stepom je regulator zamrznjen: ventilator je natančno (moč ob začetku + step). **Privzeto** |
| `k1` | med stepom regulator dela naprej, step se prišteje njegovemu izhodu |
| `t5` | najdaljše trajanje stepa v sekundah (1..120, privzeto 60) |
| `a2` | APRBS test z amplitudo do ±2 % (dovoljeno 1..6), 90 s |
| `x` | STOP, ventilator takoj OFF |
| `s` | konec: referenca se mehko spusti na 5 %, ventilator se upočasni na 0 in program se konča |

`x` in `s` delujeta takoj, brez Newline.

**Kdaj se step ne začne:** če je valj že nad 96 % (step navzgor) ali pod 4 % (step navzdol), če je že aktiven step ali APRBS, ali če poteka konec (`s`). APRBS se začne le, če je valj v srednjem območju (17..75 %).

**Kdaj se step ali APRBS konča sam:** step po času `t` (privzeto 60 s); APRBS po 90 s ali če valj zapusti območje 12..80 %; oba ob ukazu `s`.

**Nasvet za čist odziv na step:** referenca 30 %, počakaj, da se valj umiri, nato `d10`.

## 3. Zgradba kode

`loop()` je kratek seznam korakov:

```cpp
if (!readCylinder()) return;
checkStepEnd();
updateAprbs();
updateReference();
float u = computeFan();
applyFan(u);
printLog(u);
```

| Funkcija | Kaj dela |
|---|---|
| `fanWrite()` | omeji ventilator na `0..U_MAX` in zapiše PWM |
| `stopAll()` | ugasne ventilator, ustavi senzor, izpiše razlog in ustavi program |
| `checkedDistance()` | razdalja v mm ali -1, če meritev ni veljavna |
| `sensorSoftReset()`, `initSensor()` | zagon senzorja (programski reset, init, continuous način) |
| `calibrateBottom()` | 20 meritev z ugasnjenim ventilatorjem = razdalja do dna (`dBottom`) |
| `printHelp()`, `waitForStart()`, `printLogHeader()` | pomoč, čakanje na `g`, glava CSV |
| `handleSerial()` | bere znake; `x` in `s` takoj, ostalo zbere v ukaz |
| `runPendingCommand()`, `runCommand()` | izvede zbrani ukaz |
| `setReference()`, `setLongestStep()`, `setStepKeep()` | ukazi `r`, `t`, `k` |
| `startStep()`, `endStep()` | začetek in konec stepa (`d`) |
| `startHover()` | ukaz `h`: ventilator na `U_HOVER`, regulator zamrznjen |
| `startAprbs()`, `updateAprbs()`, `newAprbsLevel()`, `endAprbs()` | APRBS test: zagon, spremljanje, nova naključna stopnja, konec |
| `checkStepEnd()` | konec stepa po času ali ob koncu programa |
| `readCylinder()` | korak 1: veljavna meritev (3 napake zapored = STOP), višina in hitrost valja |
| `heightFromDistance()`, `startFromCylinder()`, `filterCylinder()` | pretvorba mm → %, začetno stanje, glajenje |
| `updateReference()` | korak 2: gladka referenca iz `refSet` |
| `moveReference()` | prefilter 2. reda z omejitvijo hitrosti in pospeška |
| `holdReferenceAboveCylinder()` | dokler valj leži na dnu, referenca počaka tik nad njim |
| `startRampDownWhenLow()` | ob koncu (`s`) začne upočasnjevanje ventilatorja |
| `computeFan()` | korak 3: konec ali regulacija, nato omejitev na `0..U_MAX` |
| `rampDownFan()` | ventilator linearno pade na 0 |
| `regulatedFan()` | `feedForwardFan()` + `pidCorrection()`, nato `liftOffFan()` in `addTestSignal()` |
| `canIntegrate()`, `liftOffFan()` | anti-windup in zagon valja z dna |
| `addTestSignal()` | prišteje APRBS ali step izhodu regulatorja (ali ga nadomesti, če je regulator zamrznjen) |
| `applyFan()` | korak 4: med stepom in APRBS se sme ventilator spremeniti takoj, sicer omejitev na vzorec |
| `currentMode()`, `printLog()` | korak 5: izpis CSV |

## 4. Log (CSV)

Glava: `t_ms,ref,r,y_raw,y_filt,u_ctrl,u_app,step,mode`

- `ref` = referenca, ki si jo nastavil, `r` = zglajena referenca, ki ji regulator sledi;
- `y_raw`, `y_filt` = višina valja v % (surova, zglajena);
- `u_ctrl` = ventilator % pred omejitvijo hitrosti, `u_app` = ventilator %, ki je res zapisan v PWM;
- `step` = aktivni step v % (pri APRBS prišteti ventilator %), 0 če ga ni;
- `mode`: 0 zaprta zanka, 1 step z zamrznjenim regulatorjem (tudi `h`), 2 step z aktivnim regulatorjem, 3 konec, 4 APRBS.

Hitrost: 5 vrstic/s normalno, 40 vrstic/s med stepom in APRBS ter 4 s po njunem koncu. Vrstice, ki se začnejo z `>>` ali `#`, so sporočila, ne podatki.

## 5. Varnost

- Samo `FAN_PIN` (3) je izhod, ventilator je prva stvar, ki se izklopi v `setup()`.
- Ventilator je vedno omejen na `0..U_MAX` (65 %). `U_MAX` je višji kot v `FLOAT_PotReference` (60 %), ker lebdenje 42 % + step 20 % potrebuje ~63 %.
- Watchdog 2 s: če se program zatakne, se plošča resetira in ventilator se izklopi.
- Tri neveljavne meritve senzorja zapored = STOP.
- Zaščite pred stropom **ni** (glej poglavje 6). Pri stepih navzgor ali APRBS pri visoki referenci lahko valj pride do vrha cevi.

## 6. Kako vklopiti zaščito pred stropom

V `FLOAT_StepResponse` je zaščita odstranjena (v originalnem `FLOAT_StepR1` je bila izklopljena z `CEIL_GUARD_MM = 0.0`). Če jo želiš, jo dodaš z naslednjimi tremi spremembami. Druge spremembe niso potrebne.

**Parametra, ki ju nastavljaš:**

| Parameter | Predlog | Pomen |
|---|---|---|
| `CEIL_GUARD_MM` | 45.0 | zaščita se sproži, ko je valj bližje senzorju kot toliko mm. Pri `dBottom` ≈ 389 mm je to ≈ 92 % |
| `U_GUARD` | 32.0 | ventilator v zaščiti. Mora biti **pod lebdenjem** (`U_HOVER` = 42,5 %), da se valj spusti |

Razdalja za dano višino je `d = dBottom − y · (dBottom − 14) / 100`. Pri `dBottom` ≈ 389 mm: 80 % ≈ 89 mm, 92 % ≈ 44 mm, 95 % ≈ 33 mm. Prag mora biti manjši od razdalje pri najvišji višini, ki jo želiš doseči, sicer zaščita omejuje uporabo.

**Sprememba 1 – konstanti** (v razdelek nastavitev):

```cpp
const float CEIL_GUARD_MM = 45.0;
const float U_GUARD = 32.0;
```

**Sprememba 2 – shrani razdaljo.** Zaščita gleda surovo razdaljo, `readCylinder()` pa jo trenutno hrani le lokalno. Dodaj globalno spremenljivko `float dist = 0;` in v `readCylinder()` takoj po preverjanju veljavnosti dodaj `dist = d;`.

**Sprememba 3 – nova funkcija in en pogoj v `computeFan()`:**

```cpp
float ceilingGuardFan() {
  eSum = 0;
  endStep(F("zascita pred stropom"));
  endAprbs(F("zascita pred stropom"));
  return U_GUARD;
}

float computeFan() {
  float u;
  if (dist < CEIL_GUARD_MM) u = ceilingGuardFan();
  else if (rampDown) u = rampDownFan();
  else u = regulatedFan();
  return constrain(u, 0.0, U_MAX);
}
```

Zaščita ima prednost pred vsem ostalim. Ko se sproži, se tekoči step ali APRBS konča, integral se ponastavi in ventilator pade na `U_GUARD`, tako da se valj počasi spusti. Ko je razdalja spet nad pragom, regulator prevzame.

Če želiš zaščito spet izklopiti brez brisanja kode, nastavi `CEIL_GUARD_MM = 0.0`: pogoj `dist < 0` nikoli ni izpolnjen.
