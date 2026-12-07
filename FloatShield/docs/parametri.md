# Sistemski parametri

Višina valja je v % (0 % dno, 100 % vrh), čas v s. Stolpec »Vir« pove, ali je vrednost izmerjena, prilagojena modelu (fit), izračunana ali nastavljena v skici.

## Model valja

| Parameter | Vrednost | Enota | Vir | Opombe |
|---|---|---|---|---|
| Hod valja | okoli 375 | mm | izmerjeno | 1 % višine = 3,75 mm |
| Razdalja ob vrhu `D_TOP_MM` | 14 | mm | izmerjeno | valj ob vrhu je 14 mm od senzorja |
| Razdalja do dna | okoli 389 | mm | izmerjeno | skica jo izmeri ob vsakem zagonu (ventilator OFF) |
| `g` | 2616 | %/s² | znano | 9,81 m/s² / 3,75 mm |
| Lebdenje `u₀` | 42,4 | % | izmerjeno | povprečni `u_app` med APRBS; v skicah `U_HOVER` = 42,5 % |
| `K` | 4,06 | %/s na 1 % ventilatorja | fit | 15,2 mm/s na 1 %; po testih 3,6 do 4,8 |
| `τ1` | 0,667 | s | fit | po testih 0,58 do 0,76 s |
| `K/τ1` | 6,08 | s⁻² | fit | po testih 5,8 do 6,3; to razmerje je najbolje določeno |
| `v_eq = K·u₀` | 172 | %/s | izračun | hitrost zraka pri lebdenju (okoli 0,65 m/s) |
| `τ2 = v_eq/(2g)` | 0,033 | s | izračun | časovna konstanta valja |
| `β = g/v_eq²` | 0,089 | 1/% | izračun | koeficient upora |
| `K/(τ1·τ2)` | 185,0 | 1/s² | izračun | ojačenje v zapisu s poli |
| Poli | 0; −1,50; −30,4 | 1/s | izračun | integrator, ventilator, valj |

Masa, površina in koeficient upora valja se ne uporabljajo. Model identificira samo skupino `β`.

## Napajanje in izvršni člen

| Parameter | Vrednost | Opombe |
|---|---|---|
| Izhod | pin 3 (PWM, MOSFET) | brez DAC |
| Napajanje | 12 V adapter + USB | samo z USB je ventilator prešibak |
| Lebdenje | 41 do 44 % | enako na vsaki višini |
| Zagon z dna `U_LIFT` | 47 % | najmanj, da se valj dvigne z dna |
| Vzorčenje `TS_MS` | 25 ms | |
| Senzor | VL53L0X (I2C) | šum 2 do 3 mm (okoli 0,7 % višine) |

## Regulator (isti v obeh skicah)

| Parameter | Vrednost | Opombe |
|---|---|---|
| Prefilter reference `WN` | 0,8 1/s | gladka referenca (kritično dušen 2. red) |
| Omejitev hitrosti reference `V_MAX` | 6 %/s | |
| Omejitev pospeška reference `A_MAX` | 2 %/s² | |
| Feed-forward `K_FF` | 4,35 %/s na 1 % | blizu identificiranega K (4,06); v območju razpona po testih (3,6 do 4,8) |
| Feed-forward `TB_FF` | 1,1 s | |
| PID `KP`, `TI`, `TD` | 0,6; 4 s; 0,4 s | D deluje na hitrost valja |
| Hitrost ventilatorja navzgor | 0,5 % na vzorec (20 %/s) | |
| Hitrost ventilatorja navzdol | 2 % na vzorec (80 %/s) | med stepom in APRBS je omejitev razrešena |
| Zgornja meja ventilatorja `U_MAX` | 60 % (`FLOAT_PotReference`), 65 % (`FLOAT_StepResponse`) | 65 % zadošča za step +20 % |
| Območje reference | 10 do 75 % | `R_MIN`, `R_MAX` |
| Watchdog | 2 s | ob zatikanju se plošča resetira, ventilator se izklopi |
| Zaščita pred stropom | `CEIL_GUARD_MM` = 45 mm, `U_GUARD` = 32 % | samo v `FLOAT_PotReference` |

## Testi

| Parameter | Vrednost |
|---|---|
| APRBS | 90 s, amplituda do ±2 % (`a2`), skok drži 0,5 do 2,5 s |
| Meja APRBS | konča se, če valj zapusti 12 do 80 % |
| Stepi | ±5, ±10, ±20 % ventilatorja, regulator zamrznjen (`k0`) |
