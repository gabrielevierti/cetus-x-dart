# Cetus X DART v0.4

Kit stampato in 3D che trasforma un BetaFPV Cetus X in un drone a freccia. Fusoliera snella a goccia (Ø 39 mm), eliche sopra come sul Cetus originale, quattro piloni a freccia con le gondole a goccia rivolte indietro e alette di coda che fanno anche da gambe. Riusa tutta l'elettronica del kit, senza saldature e senza toccare Betaflight.

![hero](docs/img/hero.png)

## Novità della v0.4 (più robusta, più leggera)

La v0.3 stampata si spezzava lungo le linee dei layer, soprattutto le alette stampate in verticale. Cosa cambia:

- **Alette separate, stampate in piano.** Ogni aletta è una piastra da 1,2 mm con i layer nel suo piano, quindi non può aprirsi lungo i layer. Una linguetta entra in una fessura della coda, si fissa con una goccia di colla CA e tiene anche dritte le batterie.
- **Testa, piloni e gondole con pareti da 1,0 mm** (2 linee da 0,5 mm, più larghe e meglio incollate tra loro). Muso e coda restano a 0,8 mm.
- **Testa più corta** (fondo a −16 invece di −24): piloni e gondole più compatti, meno leva sugli attacchi e meno materiale.
- **Coda con base piatta** sulla punta: stampa stabile e appoggio a terra più solido.
- **Peso:** ~29 g in totale, contro ~30 g della v0.3, con le parti caricate più spesse.

Resta tutto quello della v0.3: niente pinne spigolose sul muso, piloni profilati, nessun foro a vista, nessuna regione flottante, nessun supporto.

### Impostazioni di stampa per la tenuta dei layer (importanti col PLA)

- Profilo **0.20mm Strength**.
- **Solo per la testa** (impostazione per oggetto: tasto destro → Aggiungi impostazioni → Qualità): **larghezza linea parete 0,5 mm**, così le pareti da 1,0 mm escono come 2 linee piene. Muso e coda restano a 0,42 mm.
- **Temperatura ugello 230 °C** invece di 220 °C.
- **Ventola raffreddamento pezzo al 50–60 %** (Filamento → Raffreddamento) invece del 100 %: i layer si saldano molto meglio.
- Le alette sono piastre piatte: si stampano bene anche a 100 % di ventola.

## Come funziona

Intorno alla FC la geometria è quella del Cetus X: interasse 95 mm, FC in piano sotto le eliche con gli angoli verso i motori. I cavi motore da 32 mm arrivano e **Betaflight resta di serie**.

- A terra sta in piedi sulle alette e decolla in verticale.
- In avanti lo inclini molto (60–70°) e la fusoliera si allinea al vento. La camera è inclinata di 25° verso il davanti (`x`): con il drone inclinato vedi l'orizzonte.

## Pezzi

| File | Quantità | Note |
|---|---|---|
| `body` | 1 | testa: sedi FC, piloni, gondole, attacchi per muso e coda |
| `nose` | 1 | muso con raccordi, sede camera C04 (14 mm), si innesta a scatto |
| `tail` | 1 | coda: porta le batterie, fessure per le alette, attacco a baionetta |
| `fin` | 4 | aletta/gamba, stampata in piano |
| `motor_cup` | 4 | supporto motore, si blocca nella gondola con un quarto di giro |
| `dock` | 1 | tiene i due BT2.0 femmina sopra le batterie |

`motor_cup_3hole` serve solo se i tuoi 1103 hanno 3 fori invece di 4.

## Stampa (Bambu P1P, PLA)

- I file `print/*.3mf` sono già orientati. Gli STL singoli sono in `print/stl/`.
- Layer 0,2 mm, **2 pareti**, infill 15%, **nessun supporto**.
- La **testa** si stampa dritta, appoggiata sulle punte delle gondole e sull'anello inferiore.
- La **coda** si stampa in piedi sulla base piatta della punta: metti un **brim di 5 mm**.
- Le **alette** si stampano in piano.

| Piatto | Contenuto |
|---|---|
| `plate0_fit_test` | parte alta della testa (sedi FC, gondole, baionette motori), anello basso della testa, attacco della coda, base del muso, 1 supporto motore, dock, 1 aletta |
| `plate1_body_cups_dock` | testa, 4 supporti motore, dock |
| `plate2_nose_tail_fins` | muso, coda, 4 alette |

Peso stimato in PLA: testa ~11 g, muso ~5 g, coda ~9 g, 4 alette ~2 g, supporti motore ~2,3 g, dock ~0,6 g, per un totale di **~29 g**. Al decollo ~82 g, poco sopra il Cetus di serie (~80 g).

## Prima di stampare tutto: fit test

Stampa `plate0_fit_test` e controlla:

1. **FC**: entra dall'alto con gli angoli nelle fessure dei piloni e appoggia sulle 4 sedi. Viti M1.4 originali.
2. **Motore**: avvita un 1103 al supporto. Le viti M1.6×4 originali entrano da dentro il tubetto. Se i fori non tornano, usa `motor_cup_3hole`.
3. **Baionetta motore**: il supporto entra nella gondola con la tacca del cavo verso la fusoliera e si blocca girandolo di circa 25°.
4. **Coda**: l'anello della coda entra nell'anello basso della testa e si blocca con circa 15° di rotazione.
5. **Muso**: la base del muso scatta sull'anello in cima alla testa.
6. **Dock**: i due BT2.0 femmina entrano da sotto nelle tasche, con i fili che escono dai fori sopra.

Se un incastro è troppo duro o troppo lasco, cambia `fit` in `src/dart.py` e rigenera.

## Montaggio

![esploso](docs/img/exploded.png)

1. **Smonta il Cetus X**: motori, FC, camera C04 + VTX, cavo batterie.
2. **Cavi motore**: infila ogni connettore JST dalla gondola, giù nel foro, lungo il canale del pilone fino al vano FC.
3. **Motori**: avvita ogni motore al suo supporto, inseriscilo con la tacca verso la fusoliera e giralo **nel verso opposto a quello dell'elica**. Così la coppia del motore tende a stringere la baionetta.
4. **Dock**: infila i due BT2.0 femmina del cavo batterie nelle tasche del dock, da sotto.
5. **FC**: dall'alto, con gli angoli nelle fessure e la freccia verso `x` (il lato dove guarda la camera). 4 viti M1.4, poi collega motori e batterie come in origine.
6. **Camera e VTX**: la camera entra da dentro nella sede del muso, con l'obiettivo nel foro. Il VTX si fissa col biadesivo dentro il muso. Le antenne restano dentro: il PLA non le scherma.
7. **Muso**: a pressione, con i raccordi allineati ai piloni, finché scatta.
8. **Alette**: infila la linguetta di ogni aletta nella sua fessura della coda, fino in fondo, e fissala con una goccia di colla CA da fuori. Fallo prima di mettere le batterie.
9. **Batterie**: metti le due BT2.0 450 mAh impilate nella coda, con il lato da 15,5 mm lungo `x`: si centrano da sole nella tasca sul fondo. Innesta il dock sulle batterie, avvicina la coda alla testa e chiudila con un quarto di giro scarso.

Per cambiare batteria: gira la coda, sfilala, stacca il dock dalle batterie e rimetti tutto con quelle nuove.

## Volo

- Primi voli in hover, bassi, in modalità angle. Il limite di inclinazione di default (55°) è poco per questo drone: per andare veloce usa acro, oppure alza `angle_limit`.
- Si atterra in verticale, piano, sulle alette e sulla punta della coda. Se un'aletta si rompe, ne ristampi solo una (pochi minuti).
- La FC è dentro un guscio chiuso. Dopo i primi voli tocca la testa: se è molto calda, accorcia i voli.

## Modificarlo

Tutto è parametrico in `src/dart.py`, classe `P`:

```
pip install manifold3d trimesh numpy scipy shapely numba pillow
python3 src/check.py      # collisioni, eliche, percorso cavi, incastri, pesi
python3 src/overhang.py   # sbalzi e isole flottanti nell'orientamento di stampa
python3 src/build.py      # rigenera print/
python3 src/render.py     # rigenera le immagini
```

## Verificato sul modello

- Gioco minimo tra eliche e muso: 3,8 mm. Tra eliche vicine: 16,9 mm.
- Nessuna collisione tra FC, camera, motori, batterie, dock e telaio.
- Il connettore JST ha un passaggio libero dalla FC a ogni gondola.
- Il muso è trattenuto dallo scatto, la coda e i motori dalle baionette, il dock dalle sedi della FC.
- 0 isole flottanti e 0 spigoli non-manifold in tutti i file.

## Ancora da verificare

- Fori dei motori 1103 (3 o 4 su Ø8,5).
- Misure dei BT2.0 femmina (tasche 9,6 × 5,6 mm) e lunghezza del cavo batterie.
- Lato della scheda FC (considerato 32 mm).
- La v0.4 non è ancora stata stampata.
