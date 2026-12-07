# FLOAT_PotReference – opis programa

## 1. Kaj program dela

Program uravnava višino valja v FloatShield R1 (ventilator preko MOSFET-a, brez DAC). Na ploščici je potenciometer (A0), ki določa **referenco**:

- ko zasukamo gumb, se spremeni referenca, in s tem se spremeni **položaj valja**;
- gumb na minimumu = valj pri najnižji dovoljeni referenci (`R_MIN`), gumb na maksimumu = valj pri najvišji dovoljeni referenci (`R_MAX`);
- referenca se ne premakne skokovito, ampak se gladko pomakne na novo vrednost (prefilter z omejitvijo hitrosti in pospeška), zato se valj premika mirno ne glede na to, kako hitro vrtimo gumb.

Višino valja meri laserski senzor VL53L0X z vrha cevi (0 % = valj na dnu, 100 % = valj ob vrhu). Ventilator se izračuna iz modela valja (feed-forward) in popravka PID.

**Potek:** ventilator OFF → preverjanje senzorja in meritev dna → čakanje na `g` + Send → vsakih 25 ms: meritev, referenca, ventilator, izpis.

**Tipke v Serial Monitorju:** `x` = takojšen STOP (ventilator OFF), `s` = valj se mehko spusti na 5 %, ventilator se upočasni na 0 in program se konča.

**Serial Plotter (115200):** `r` = zglajena referenca, `y` = valj, `u` = ventilator, `p` = referenca s potenciometra.

**Varnost:** samo pin 3 je izhod, ventilator je vedno omejen na `0..U_MAX`, hitrost spreminjanja ventilatorja je omejena, watchdog (2 s) resetira ploščico in ugasne ventilator, če se program zatakne.

## 2. Zgradba kode

`loop()` je kratek seznam korakov:

```cpp
if (!readCylinder()) return;
updateReference();
applyFan(computeFan());
printLog();
```

| Funkcija | Kaj dela |
|---|---|
| `fanWrite()` | omeji ventilator na `0..U_MAX` in zapiše PWM |
| `stopAll()` | ugasne ventilator, ustavi senzor, izpiše razlog in ustavi program |
| `checkedDistance()` | razdalja v mm ali -1, če meritev ni veljavna |
| `readPot()`, `potToReference()` | potenciometer 0..100 % → referenca `R_MIN..R_MAX` |
| `checkUserInput()` | tipki `x` in `s` |
| `sensorSoftReset()`, `initSensor()` | zagon senzorja (programski reset, init, continuous način) |
| `calibrateBottom()` | 20 meritev z ugasnjenim ventilatorjem = razdalja do dna (`dBottom`) |
| `printStartReference()`, `waitForStart()` | izpis potenciometra in čakanje na `g` |
| `readCylinder()` | korak 1: veljavna meritev (3 napake zapored = STOP), višina in hitrost valja |
| `heightFromDistance()`, `startFromCylinder()`, `filterCylinder()` | pretvorba mm → %, začetno stanje, glajenje višine in hitrosti |
| `updateReference()` | korak 2: potenciometer → gladka referenca |
| `moveReference()` | prefilter 2. reda z omejitvijo hitrosti in pospeška |
| `holdReferenceAboveCylinder()` | dokler valj leži na dnu, referenca počaka tik nad njim |
| `startRampDownWhenLow()` | ob koncu (`s`) začne upočasnjevanje ventilatorja |
| `computeFan()` | korak 3: izbere način (zaščita pred stropom / konec / regulacija) |
| `ceilingGuardFan()` | zaščita pred stropom (poglavje 4) |
| `rampDownFan()` | ventilator linearno pade na 0 |
| `regulatedFan()` | normalna regulacija: `feedForwardFan()` + `pidCorrection()` |
| `canIntegrate()`, `liftOffFan()` | anti-windup in zagon valja z dna |
| `applyFan()` | korak 4: omejitev spremembe ventilatorja na vzorec in zapis PWM |
| `printLog()` | korak 5: izpis za Serial Plotter (vsak 4. vzorec) |

## 3. Kako spremeniti najnižji in najvišji položaj valja

### 3.1 Kaj trenutno omejuje položaj

| Konstanta | Vrednost | Kaj omejuje |
|---|---|---|
| `R_MIN` | 10 % | najnižja referenca (gumb na minimumu) |
| `R_MAX` | 75 % | najvišja referenca (gumb na maksimumu) |
| `CEIL_GUARD_MM` | 45 mm | zaščita pred stropom (pri `dBottom` ≈ 389 mm to ustreza ≈ 92 %) |
| `U_MAX` | 60 % | zgornja meja ventilatorja |
| `D_TOP_MM` | 14 mm | razdalja, ko je valj ob vrhu (= 100 %) |
| `Y_ON_BOTTOM`, `LIFT_REF_MIN`, `REF_WAIT_ABOVE_CYLINDER` | 3 %, 6 %, 8 % | obnašanje, ko valj leži na dnu |

Položaj v % se računa iz razdalje: `y = (dBottom − d) · 100 / (dBottom − D_TOP_MM)`, torej razdalja za dani položaj je `d = dBottom − y · (dBottom − 14) / 100`. Pri `dBottom` ≈ 389 mm je 1 % ≈ 3,75 mm.

### 3.2 Koraki za višji maksimum

1. V `R_MAX` vpiši želeno vrednost (največ 100.0). Gumb na maksimumu bo zdaj dal to višino.
2. **Preveri zaščito pred stropom** (poglavje 4). Če je `R_MAX` nad ≈ 92 %, jo moraš prilagoditi ali izklopiti, sicer valja ne bo pustila višje.
3. Preveri `D_TOP_MM`: 100 % je samo toliko, kolikor je ta razdalja pravilna. Če je valj ob vrhu na drugi razdalji, jo popravi.
4. Preveri `U_MAX`. Če na Serial Plotterju `u` obstane na 60 %, valj pa ne doseže reference, je ventilator na meji in `U_MAX` je treba zvišati. Zvišaj ga previdno in postopoma.
5. Zaženi in gumb obračaj počasi proti maksimumu. Opazuj `y` in `u`.

### 3.3 Koraki za nižji minimum

1. V `R_MIN` vpiši želeno vrednost (najmanj 0.0).
2. Valj lahko lebdi le nad dnom. Referenca ≤ `LIFT_REF_MIN` (6 %) pomeni, da se valj ne dvigne z dna (zagon z dna se sproži le pri referenci nad 6 %). To je pričakovano obnašanje.
3. Če želiš lebdenje tudi pri zelo nizkih vrednostih, preveri `Y_ON_BOTTOM`, `LIFT_REF_MIN` in `REF_WAIT_ABOVE_CYLINDER`. Ti trije so povezani s tem, kdaj program šteje, da valj leži na dnu.
4. `BOTTOM_PCT` (5 %) je cilj ob koncu s tipko `s`. Če spustiš `R_MIN` pod 5 %, ga lahko pustiš, kakršen je.

## 4. Zaščita pred stropom

### 4.1 Kako deluje

V `computeFan()` je prva preverjena stvar:

```cpp
if (dist < CEIL_GUARD_MM) return ceilingGuardFan();
```

Če je valj bližje senzorju kot 45 mm, se PID zaobide: ventilator gre na `U_GUARD` (32 %, pod lebdenjem), integral se ponastavi in valj se počasi spusti. Zaščita se vedno sproži glede na **razdaljo**, ne glede na referenco.

### 4.2 Kdaj moti

Zaščita deluje pri ≈ 92 %. Če je `R_MAX` večji, bo regulator valj poskušal dvigniti nad to točko, zaščita pa ga bo spustila nazaj. Valj bo zato nihal okoli 92 % in uporabnik ne bo mogel uporabiti celotnega območja do `R_MAX`.

### 4.3 Kako jo prilagoditi ali odstraniti

**Pravilo:** `CEIL_GUARD_MM` mora biti *manjši* od razdalje pri `R_MAX`, sicer zaščita omejuje uporabnika.

Razdalja pri `R_MAX` je `d = dBottom − R_MAX · (dBottom − 14) / 100`. Pri `dBottom` ≈ 389 mm:

| `R_MAX` | razdalja pri `R_MAX` | primeren `CEIL_GUARD_MM` |
|---|---|---|
| 90 % | ≈ 51 mm | 45 (kot zdaj) |
| 95 % | ≈ 33 mm | 25 |
| 100 % | 14 mm | 0 (zaščita izklopljena) |

**Možnost A – samo spremeni prag.** Znižaj `CEIL_GUARD_MM` po zgornji tabeli.

**Možnost B – izklopi zaščito brez brisanja kode.** Nastavi `CEIL_GUARD_MM = 0.0`. Pogoj `dist < 0` nikoli ni izpolnjen (veljavna razdalja je vedno > 0), zato se `ceilingGuardFan()` ne pokliče nikoli.

**Možnost C – prag se samodejno prilagodi `R_MAX`.** Zaščita ostane, a nikoli ne omejuje izbranega maksimuma. Zamenjaj konstanto `CEIL_GUARD_MM` s funkcijo in jo uporabi v `computeFan()`:

```cpp
const float CEIL_MARGIN_PCT = 3.0;     // zaščita se sproži 3 % nad R_MAX

float ceilingGuardDistance() {
  float yGuard = R_MAX + CEIL_MARGIN_PCT;
  if (yGuard >= 100.0) return 0.0;     // R_MAX blizu vrha: zaščita izklopljena
  return dBottom - yGuard * (dBottom - D_TOP_MM) / 100.0;
}

// v computeFan():
if (dist < ceilingGuardDistance()) return ceilingGuardFan();
```

**Možnost D – popolna odstranitev.** Izbriši:

1. vrstico `if (dist < CEIL_GUARD_MM) return ceilingGuardFan();` v `computeFan()`,
2. funkcijo `ceilingGuardFan()`,
3. konstanti `CEIL_GUARD_MM` in `U_GUARD`,
4. spremenljivko `guardCount` in vrstico z njo v `stopAll()`.

### 4.4 Opozorilo

Brez zaščite (možnosti B in D) valj pri visoki referenci lahko pride do vrha cevi. Takrat ga ščitijo le še `U_MAX`, omejitev hitrosti ventilatorja in gumb `x`. Če nastavljaš `R_MAX` blizu 100 %, najprej testiraj počasi, z roko ob tipki `x`.
