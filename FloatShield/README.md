# FloatShield

## Opis

FloatShield je Arduino ploščica za učenje regulacije: ventilator piha zrak v navpično cev, laserski senzor VL53L0X z vrha cevi meri razdaljo do **valja** v cevi, program pa z regulatorjem drži valj na želeni višini.

Ta mapa vsebuje skici za **FloatShield release 1 (R1)**:

- ventilator poganja MOSFET s PWM signalom na pinu 3 (brez DAC);
- višina valja se meri z laserskim senzorjem VL53L0X (I2C);
- referenca je lahko potenciometer na ploščici (A0) ali ukaz iz Serial Monitorja.

## Pomembno: knjižnica AutomationShield se tu ne uporablja

Skice **ne uporabljajo knjižnice AutomationShield**. Naša ploščica je release 1 (ventilator preko MOSFET-a, brez DAC), knjižnica pa se za FloatShield vedno prevede za release 4 (z DAC). Zato krmiljenje ventilatorja v knjižnici ne ustreza naši ploščici.

Namesto tega vsaka skica vsebuje svojo kopijo originalnega gonilnika senzorja (`VL53L0X.h` in `VL53L0X.cpp`), ki leži v isti mapi kot `.ino`. Arduino IDE ju prevede skupaj s skico, zato **ni treba nameščati nobene dodatne knjižnice**. Če imaš v Arduino IDE nameščeno še kakšno knjižnico VL53L0X, skica kljub temu uporabi kopijo iz svoje mape.

## Hitri začetek

- Ožičenje: ventilator (gate MOSFET-a) na pin 3, senzor VL53L0X na I2C, potenciometer za referenco na A0 (samo `FLOAT_PotReference`). Shema, seznam delov in podrobnosti ožičenja: [wiki FloatShield](https://github.com/gergelytakacs/AutomationShield/wiki/FloatShield).
- **Napajanje:** 12 V adapter v vtičnici Arduina in hkrati USB. Samo z USB je ventilator prešibak.
- Odpri `.ino` iz ene od map v `sketches/`, naloži program in odpri Serial Monitor (115200 baud).
- Ob zagonu se ventilator izklopi, senzor se preveri (20 meritev) in izmeri se razdalja do dna. Program čaka na ukaz `g` + Send (razen `FLOAT_PotAutoReference`, ki se zažene sam).

| Skica | Namen | Serijski ukazi |
|---|---|---|
| [FLOAT_PotReference](sketches/FLOAT_PotReference/FLOAT_PotReference.ino) | Višina valja sledi potenciometru na ploščici | `g` zagon, `x` stop, `s` konec |
| [FLOAT_PotAutoReference](sketches/FLOAT_PotAutoReference/FLOAT_PotAutoReference.ino) | Enako kot `FLOAT_PotReference`, vendar se zažene sam po vklopu 12 V (brez USB in ukaza `g`) | brez ukazov; `x`, `s` samo z USB |
| [FLOAT_StepResponse](sketches/FLOAT_StepResponse/FLOAT_StepResponse.ino) | Referenca, step ventilatorja in APRBS test iz Serial Monitorja za identifikacijo | `g`, `r45`, `d10`, `d0`, `h`, `k0`/`k1`, `t5`, `a2`, `x`, `s` |

Natančen opis vsake skice (potek, funkcije, ukazi, log) je v datoteki `_opis.md` v njeni mapi.

## Varnost

- Samo pin 3 je izhod; ventilator se izklopi kot prva stvar ob zagonu.
- Ventilator je vedno omejen na `0..U_MAX` (60 % v `FLOAT_PotReference`, 65 % v `FLOAT_StepResponse`), hitrost spreminjanja je omejena.
- Watchdog 2 s: če se program zatakne, se plošča resetira in ventilator se izklopi.
- Ukaz `x` v Serial Monitorju takoj izklopi ventilator, `s` valj mehko spusti in konča program.
- Zaščita pred stropom je v `FLOAT_PotReference` vklopljena (privzeto pri 45 mm), v `FLOAT_StepResponse` je ni. Navodila za nastavitev sta v obeh `_opis.md`.

## Vsebina mape

- `sketches/` – skice Arduino
- `docs/` – [model](docs/model.md), [parametri](docs/parametri.md) in [meritve](docs/meritve.md) (s slikami v `docs/img/`)
- `analysis/` – skripta `plot_koraki.py` (grafi stepov) in `ident_aprbs.py` (identifikacija modela iz APRBS testov); zahtevata Python z `numpy`, `scipy` in `matplotlib`
- `data/` – majhni vzorčni dnevniki (stepi, APRBS, sledenje potenciometru)
