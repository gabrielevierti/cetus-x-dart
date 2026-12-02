# Cetus X DART v0.3

Kit stampato in 3D che trasforma un BetaFPV Cetus X in un drone a freccia. Fusoliera snella a goccia (Ø 39 mm), eliche sopra come sul Cetus originale, quattro piloni a freccia con le gondole a goccia rivolte indietro e alette di coda che fanno anche da gambe. Riusa tutta l'elettronica del kit, senza saldature e senza toccare Betaflight.

![hero](docs/img/hero.png)

## Rispetto alla v0.1

Stessa impostazione e stessi ingombri, ma rifinito:

- **Niente pinne spigolose sul muso.** Le fessure in cui entrano gli angoli della FC sono chiuse da quattro raccordi morbidi. Continuano i piloni e sfumano nel muso prima delle eliche.
- **Piloni profilati:** bordo d'attacco arrotondato, leggera freccia, base raccordata. Niente più lastre squadrate.
- **Gondole a goccia** con la coda verso il basso. La coda della fusoliera è una curva continua.
- **Nessun foro a vista** (via le prese d'aria a diamante).
- **Più leggero:** ~31 g contro ~42 g, con pareti da 0,8 mm e pezzi cavi.
- **Nessuna regione flottante:** ogni pezzo è controllato strato per strato come fa Bambu Studio, senza supporti. Tutte le mesh sono chiuse e senza spigoli non-manifold.

![fianco](docs/img/side.png)

## Come funziona

Intorno alla FC la geometria è quella del Cetus X: interasse 95 mm, FC in piano sotto le eliche con gli angoli verso i motori. I cavi motore da 32 mm arrivano e **Betaflight resta di serie**.

- A terra sta in piedi sulle alette e decolla in verticale.
- In avanti lo inclini molto (60–70°) e la fusoliera si allinea al vento. La camera è inclinata di 25° verso il davanti (`x`): con il drone inclinato vedi l'orizzonte.

## Pezzi

| File | Quantità | Note |
|---|---|---|
| `body` | 1 | testa: sedi FC, piloni, gondole, attacchi per muso e coda |
| `nose` | 1 | muso con raccordi, sede camera C04 (14 mm), si innesta a scatto |
| `tail` | 1 | coda: porta le batterie, alette/gambe, attacco a baionetta |
| `motor_cup` | 4 | supporto motore, si blocca nella gondola con un quarto di giro |
| `dock` | 1 | tiene i due BT2.0 femmina sopra le batterie |

`motor_cup_3hole` serve solo se i tuoi 1103 hanno 3 fori invece di 4.

## Stampa (Bambu P1P, PLA)

- I file `print/*.3mf` sono già orientati. Gli STL singoli sono in `print/stl/`.
- Layer 0,2 mm, **2 pareti**, infill 15%, **nessun supporto**.
- La **testa** si stampa dritta, appoggiata sulle punte delle gondole e sull'anello inferiore.
- La **coda** si stampa in piedi sulla punta e sui 4 piedini: metti un **brim di 5–8 mm**.

| Piatto | Contenuto |
|---|---|
| `plate0_fit_test` | parte alta della testa (sedi FC, gondole, baionette motori), anello basso della testa, attacco della coda, base del muso, 1 supporto motore, dock |
| `plate1_body_cups_dock` | testa, 4 supporti motore, dock |
| `plate2_nose_tail` | muso, coda |

Peso stimato in PLA: testa ~14 g, muso ~5 g, coda ~9 g, supporti motore ~2,3 g, dock ~0,6 g, per un totale di **~31 g**. Al decollo ~84 g: poco sopra il Cetus di serie (~80 g), sotto il Cetus X HD (92 g, stessi motori).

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
8. **Batterie**: metti le due BT2.0 450 mAh impilate nella coda, con il lato da 15,5 mm lungo `x`: si centrano da sole nella tasca sul fondo. Innesta il dock sulle batterie, avvicina la coda alla testa e chiudila con un quarto di giro scarso.

Per cambiare batteria: gira la coda, sfilala, stacca il dock dalle batterie e rimetti tutto con quelle nuove.

## Volo

- Primi voli in hover, bassi, in modalità angle. Il limite di inclinazione di default (55°) è poco per questo drone: per andare veloce usa acro, oppure alza `angle_limit`.
- Si atterra in verticale, piano, sulle alette.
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
- È una v0.3: non è ancora stata stampata né fatta volare.
