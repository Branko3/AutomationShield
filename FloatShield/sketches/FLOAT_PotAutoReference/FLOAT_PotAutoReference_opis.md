# FLOAT_PotAutoReference – opis programa

`FLOAT_PotAutoReference` je enak programu [FLOAT_PotReference](../FLOAT_PotReference/FLOAT_PotReference_opis.md) (isti regulator, referenca s potenciometra, iste omejitve in zaščita pred stropom), le da se **zažene sam**. Ko priključiš 12 V adapter, ni treba USB kabla, Serial Monitorja ali ukaza `g`.

Opis delovanja, zgradbe kode, spreminjanja najnižjega in najvišjega položaja valja ter zaščite pred stropom je v opisu `FLOAT_PotReference`; velja tudi tukaj.

## 1. Kaj je drugače

| | `FLOAT_PotReference` | `FLOAT_PotAutoReference` |
|---|---|---|
| Zagon | čaka na `g` + Send | po `AUTO_START_DELAY_MS` (3 s) sam |
| Napajanje | 12 V adapter + USB | samo 12 V adapter (USB ni potreben) |
| Serial Monitor | potreben za `g` | ni potreben; izpis in Serial Plotter delujeta, če je USB priključen |
| Funkcija | `waitForStart()` | `autoStart()` |
| Ustavitev brez USB | ni mogoča | izklop 12 V adapterja |
| Ukazi `x`, `s` | Serial Monitor | samo če je USB priključen |
| Ob napaki | izpis v Serial Monitor | izpis, LED na plošči (pin 13) hitro utripa |

## 2. Uporaba

1. Naloži program prek USB.
2. Odklopi USB in priključi samo 12 V adapter. Valj mora ležati na dnu.
3. Ventilator je ugasnjen, senzor se preveri (20 meritev), izmeri se dno. Po 3 s program steče in valj sledi potenciometru.

**Zaustavitev:** izklopi 12 V adapter. Ukaza `x` in `s` delujeta samo z USB in odprtim Serial Monitorjem.

**LED utripa hitro (pribl. 3x na sekundo):** program se je ustavil zaradi napake, ventilator je ugasnjen. Izklopi napajanje, preveri, da valj leži na dnu in da senzor deluje, nato napajanje vklopi znova. Vzrok izpiše Serial Monitor, če je USB priključen.

## 3. Varnost

- Watchdog (2 s), omejitev ventilatorja `U_MAX` in zaščita pred stropom so enaki kot v `FLOAT_PotReference`.
- Če se program po watchdogu ali padcu napetosti sam resetira, se ponovno zažene in izmeri dno. Če valj tedaj ne leži na dnu (razdalja do dna < 300 mm, to je valj više od okoli 24 %), se program ustavi in ventilator ostane ugasnjen.
- **Brez USB ukaza `x` ni.** Z roko ob vtiču adapterja preizkusi prvo vožnjo.
- Senzor VL53L0X dobiva napajanje iz Arduina in ob izklopu izgubi vse stanje, zato izklop kabla ne pokvari nobenih nastavitev. Ob vsakem zagonu program senzor programsko resetira, preden ga inicializira.
