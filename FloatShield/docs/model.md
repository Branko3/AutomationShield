# Model valja

Model velja za FloatShield **R1** (ventilator preko MOSFET-a, valj namesto kroglice). Identificiran je iz treh APRBS testov v zaprti zanki (glej [meritve.md](meritve.md)); vrednosti so v [parametri.md](parametri.md).

## Spremenljivke

- vhod: moč ventilatorja `u` [%] (PWM na pinu 3);
- izhod: višina valja `h` [%]: 0 % je dno, 100 % vrh. Hod je okoli 375 mm, zato je **1 % = 3,75 mm**;
- `δ` pomeni odstopanje od lebdenja: `δu = u − u₀`, `δh = h − h₀`.

## Nelinearni model

Stanja: `x1 = h`, `x2 = ḣ` (hitrost valja) in `x3 = v` (hitrost zraka v cevi, v %/s).

```
ẋ1 = x2
ẋ2 = β·(x3 − x2)·|x3 − x2| − g
ẋ3 = (K·u − x3) / τ1
```

Teža valja je `g`, upor zraka je sorazmeren kvadratu relativne hitrosti zraka `(x3 − x2)`, ventilator pa se obnaša kot člen prvega reda. Oblika je ista kot v članku o FloatShieldu (Takács et al., IFAC 2020); parametri iz članka veljajo za plutovinasto kroglico, zato jih za valj ne smemo prevzeti.

## Linearni model okoli lebdenja

Pri lebdenju valj miruje (`x2 = 0`), zato je hitrost zraka `v_eq = √(g/β) = K·u₀`. Linearizacija okoli te točke da

```
G(s) = δH(s) / δU(s) = K / ( s · (τ1·s + 1) · (τ2·s + 1) )
```

kjer je `τ2 = K·u₀ / (2g)` in `β = g / (K·u₀)²`. Prosta parametra sta samo **K** (ojačenje ventilatorja) in **τ1** (časovna konstanta ventilatorja); `τ2` in `β` sledita iz formul.

Z vrednostmi iz [parametri.md](parametri.md):

```
G(s) = 4,06 / ( s · (0,667·s + 1) · (0,033·s + 1) ) = 185,0 / ( s · (s + 1,50) · (s + 30,4) )
```

- Poli: 0 (integrator), −1,50 s⁻¹ (ventilator), −30,4 s⁻¹ (valj). Ničel ni.
- Sistem je **mejno stabilen** (pol v ničli). Stalna sprememba ventilatorja za 1 % povzroči stalno gibanje okoli 4 %/s do vrha ali dna. Zato je lebdenje enako na vsaki višini in zato je potreben regulator.
- Prostor stanj, `x = [δh, δḣ, δv]ᵀ`, vhod `δu`:

```
A = [[0, 1, 0], [0, −30,4, 30,4], [0, 0, −1,50]]    B = [0, 0, 6,08]ᵀ    C = [1, 0, 0]
```

Element `B` je `K/τ1`.

## Kako je bil model identificiran

Podrobnosti so v `analysis/ident_aprbs.py`.

1. Regulator drži valj na referenci, izhodu pa se 90 s prištevajo naključni skoki ventilatorja do ±2 % (APRBS, ukaz `a2`).
2. Podatki se razrežejo na okna po 3 s, ki se prekrivajo za pol okna.
3. V vsakem oknu so začetna stanja in odmik lebdenja linearni parametri, ki se izračunajo z najmanjšimi kvadrati.
4. `scipy.optimize.least_squares` poišče K in τ1, ki najbolje opišeta vsa okna vseh testov skupaj.
5. `τ2` in `β` se izračunata iz K in povprečnega ventilatorja `u₀` med testom.

## Zanesljivost in meje

- Napaka prileganja je 0,73 % (rms), kar je blizu šuma senzorja. Model torej opiše vse, kar v meritvah ni šum, vendar to ne pomeni, da sta K in τ1 posebej natančno določena.
- **K in τ1 sta povezana.** Po testih posebej je K med 3,6 in 4,8, τ1 med 0,58 in 0,76 s, razmerje `K/τ1` pa je skoraj enako (5,8 do 6,3 s⁻²). Zanesljiva sta razmerje in skupna zakasnitev, ne posamezni vrednosti.
- `τ2` in `β` se **ne merita**, ampak sta izračunana iz zveze `v_eq = K·u₀`. Meritve te zveze ne potrdijo neposredno.
- Model velja za majhne spremembe okoli lebdenja (test ±2 %, valj se je gibal približno ±5 % okoli reference na višinah 25, 40 in 55 %).
- Pri večjih skokih ventilatorja je sistem nelinearen in asimetričen: padec je hitrejši od vzpona (glej stepe v [meritve.md](meritve.md)). Linearni model za takšne skoke ni zanesljiv. Prav tako ne velja ob dnu (dvig valja) in ob stropu.
- Test na realni strojni opremi je narejen samo pri referencah 25, 40 in 55 %. Pri drugih višinah model ni preverjen.
