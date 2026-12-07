# Meritve

Vse meritve so narejene na FloatShield R1 z valjem, z 12 V adapterjem in USB. Surovi izpisi so v mapi `data/`, grafi v `docs/img/`, skripti za obdelavo pa v `analysis/`. Format logov je opisan v [data/README.md](../data/README.md).

## 1. Stepi ventilatorja

Skica `FLOAT_StepResponse`, regulator zamrznjen (`k0`): ventilator je natančno moč ob začetku stepa plus step. Valj je pred stepom držal regulator na referenci 10, 20 ali 40 %.

Grafe naredi `analysis/plot_koraki.py`, ki izpiše tudi spodnjo tabelo. Step je končan, ko valj doseže vrh (99 %) oziroma dno (0,5 %).

![Stepi navzgor](img/vsi_koraki_navzgor.png)

![Stepi navzdol](img/vsi_koraki_navzdol.png)

| Referenca [%] | Step [%] | Ventilator pred stepom [%] | Ventilator med stepom [%] | Največja hitrost [%/s] | Čas do vrha / dna [s] |
|---|---|---|---|---|---|
| 10 | +5 | 42,8 | 48,3 | 28 | 6,5 |
| 10 | +10 | 43,1 | 52,1 | 40 | 3,7 |
| 10 | +20 | 42,4 | 63,4 | 109 | 1,6 |
| 20 | +5 | 42,3 | 47,0 | 18 | 8,0 |
| 20 | +10 | 42,9 | 51,9 | 30 | 4,5 |
| 20 | +20 | 42,4 | 62,4 | 124 | 1,3 |
| 40 | +5 | 42,3 | 47,6 | 21 | 5,3 |
| 40 | +10 | 42,1 | 51,7 | 36 | 2,9 |
| 40 | +20 | 41,6 | 60,2 | 58 | 1,6 |
| 10 | −5 | 40,9 | 35,8 | −28 | 0,6 |
| 10 | −10 | 42,3 | 34,6 | −25 | 0,7 |
| 10 | −20 | 42,8 | 22,0 | −30 | 0,5 |
| 20 | −5 | 42,7 | 37,7 | −33 | 1,3 |
| 20 | −10 | 43,0 | 32,8 | −46 | 0,8 |
| 20 | −20 | 41,9 | 22,2 | −54 | 0,6 |
| 40 | −5 | 41,9 | 36,3 | −62 | 1,2 |
| 40 | −10 | 42,6 | 32,3 | −80 | 0,9 |
| 40 | −20 | 42,5 | 21,4 | −99 | 0,8 |

Ventilator pred stepom je okoli 42 %, kar je lebdenje. Valj se pri stalni spremembi ventilatorja ne ustavi, ampak se giblje do vrha ali dna.

Opažanja:

- Odziv je **nelinearen**. Največja hitrost navzgor je pri +5 % 18 do 28 %/s, pri +10 % 30 do 40 %/s, pri +20 % pa 58 do 124 %/s, torej ne raste sorazmerno s stepom.
- Odziv je **asimetričen**. Valj pade bistveno hitreje, kot se dvigne. Pri −5 % je valj na dnu v približno 1 s, pri +5 % v 5 do 8 s.
- Stepi so prekratki (valj hitro zapusti območje merjenja) in začetni ventilator ima šum ±0,5 %, zato iz njih ni mogoče stabilno identificirati modela. Zato je model identificiran iz APRBS (poglavje 2).

## 2. APRBS in identifikacija

Skica `FLOAT_StepResponse`, ukaz `a2`: regulator drži valj na referenci, izhodu pa se 90 s prištevajo naključni skoki ventilatorja do ±2 %, ki trajajo 0,5 do 2,5 s. Trije testi pri referencah 25, 40 in 55 %.

| Datoteka | Višina povprečje [%] | Višina razpon [%] | Ventilator povprečje [%] | Ventilator razpon [%] |
|---|---|---|---|---|
| `aprbs_ref25_a2.txt` | 25,0 | 19,3 do 31,1 | 42,7 | 37,3 do 48,1 |
| `aprbs_ref40_a2.txt` | 40,0 | 34,2 do 45,9 | 42,0 | 36,7 do 47,6 |
| `aprbs_ref55_a2.txt` | 55,0 | 49,3 do 60,5 | 42,5 | 35,9 do 48,5 |

Povprečni ventilator je na vseh treh višinah okoli 42 %, torej je lebdenje res enako na vsaki višini.

Identifikacijo naredi `analysis/ident_aprbs.py` (metoda je opisana v [model.md](model.md)). Rezultat:

| Test | K [%/s na 1 %] | τ1 [s] | K/τ1 [s⁻²] | Napaka fita (rms) [%] |
|---|---|---|---|---|
| ref 25 % | 3,78 | 0,650 | 5,82 | 0,75 |
| ref 40 % | 3,58 | 0,575 | 6,23 | 0,71 |
| ref 55 % | 4,81 | 0,761 | 6,32 | 0,74 |
| **vsi trije skupaj** | **4,06** | **0,667** | **6,08** | **0,73** |

![APRBS: meritev in model](img/aprbs_ident.png)

Rdeča črta je model, izračunan po oknih po 3 s; začetna stanja v vsakem oknu so določena z najmanjšimi kvadrati iz meritve. Slika torej kaže, kako dobro model v 3 s napove odziv ob znanem začetnem stanju, ne pa proste simulacije celotnega testa.

Opažanja:

- Napaka prileganja (0,73 %) je blizu šuma senzorja (okoli 0,7 %).
- K in τ1 se po testih precej razlikujeta (K od 3,6 do 4,8, τ1 od 0,58 do 0,76 s), njuno razmerje K/τ1 pa je skoraj enako. Podatki torej dobro določajo razmerje in skupno zakasnitev, ne pa K in τ1 posebej.
- Skupen fit vseh treh testov (K = 4,06, τ1 = 0,667 s) je uporabljen v [model.md](model.md) in [parametri.md](parametri.md). Feed-forward v skicah (`K_FF` = 4,35) je v območju razpona po testih.

## 3. Sledenje potenciometru

Datoteka `pot_reference_v26.txt` je izpis regulatorja, ki je enak tistemu v `FLOAT_PotReference`: valj sledi potenciometru, na koncu pa uporabnik pošlje `s`. Referenca je dosegla 75 % (zgornja meja), valj pa največ 76,6 %, ventilator je bil največ 47,3 %. Zaščita pred stropom ni reagirala. Konec je potekal brez težav (valj se je spustil na dno, ventilator se je ugasnil).
