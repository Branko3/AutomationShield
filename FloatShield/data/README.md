# Podatki (logi)

Majhni vzorčni logi iz FloatShield R1. Surovi izpis iz Serial Monitorja, brez obdelave.

## Step odzivi

Datoteke `step_*.txt` so izpis skice `FLOAT_StepResponse` (v času meritve še pod imenom `FLOAT_StepR1` v3.2, logika je ista). Regulator je bil med stepom **zamrznjen** (`k0`): ventilator je bil natančno (moč ob začetku stepa + step). Vsak step je bil končan z ukazom `d0`, na koncu pa je bil program končan s tipko `s`.

| Datoteka | Reference | Stepi |
|---|---|---|
| `step_navzgor_ref10.txt` | 10 % | +5, +10, +20 % |
| `step_navzgor_ref20_40.txt` | 20 % in nato 40 % | +5, +10, +20 % pri vsaki referenci |
| `step_navzdol_ref40_20_10.txt` | 40 %, 20 % in 10 % | -5, -10, -20 % pri vsaki referenci |

Format (CSV, glava je v datoteki): `t_ms,ref,r,y_raw,y_filt,u_ctrl,u_app,step,mode`

- `ref` = referenca, ki je bila nastavljena, `r` = zglajena referenca, `y_raw` / `y_filt` = višina valja v % (surova / zglajena), `u_ctrl` = ventilator % pred omejitvijo hitrosti, `u_app` = ventilator %, ki je zapisan v PWM, `step` = aktivni step v %, `mode` = 1 pri stepu z zamrznjenim regulatorjem.
- Vzorčenje 25 ms, med stepom 40 vrstic na sekundo, drugače 5 vrstic na sekundo.
- Vrstice, ki se začnejo z `>>` ali `#`, so sporočila skice, ne podatki. V `# dBottom_mm=` je izmerjena razdalja do dna.

Grafi vseh stepov so v `docs/img/`.

## APRBS testi

Datoteke `aprbs_ref<referenca>_a2.txt` so izpis skice `FLOAT_StepResponse` med ukazom `a2`: regulator drži valj na referenci 25, 40 ali 55 %, izhodu pa se 90 s prištevajo naključni skoki ventilatorja do ±2 %. Ukaz `a2` je bil poslan po tem, ko se je valj umiril na referenci; na koncu je bil program končan z `s`.

Format je isti kot pri stepih. Vrstice APRBS so tiste z `mode = 4` (3600 vrstic, vzorčenje 25 ms); stolpec `step` takrat vsebuje prišteti ventilator v %. Datoteke vsebujejo tudi zaglavje skice in vrstice pred in po testu, zato jih obdela `analysis/ident_aprbs.py`, ki vzame samo vrstice z `mode = 4`.

## Sledenje potenciometru

`pot_reference_v26.txt` je izpis regulatorja v2.6 (isti regulator kot v `FLOAT_PotReference`) med sledenjem potenciometru in koncem s tipko `s`.

Format: `r:<referenca %>,y:<višina %>,u:<ventilator %>,p:<potenciometer %>`. Izpis vsak 4. vzorec (100 ms), Ts = 25 ms. Vrstice z `>>` so sporočila, uvodne vrstice so zaglavje. `y` je zglajen (`Y_ALPHA` 0,5), surove razdalje v mm ni.
