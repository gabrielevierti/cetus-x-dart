# Cetus X DART

Kit stampato in 3D che trasforma un BetaFPV Cetus X in un drone a forma di freccia: fusoliera a goccia, quattro piloni a freccia con le gondole dei motori e coda con alette. Riusa tutta l'elettronica del kit e non richiede saldature.

![hero](docs/img/hero.png)

## Come funziona

Elettricamente resta un normale quadricottero X. L'interasse è sempre di 95 mm, la FC sta in piano sotto le eliche e i suoi angoli puntano ai motori, esattamente come sul telaio originale. Per questo i cavi motore da 32 mm arrivano e **Betaflight non va riconfigurato**.

L'asse della fusoliera coincide con l'asse di spinta:

- **a terra** sta in piedi sulla coda, appoggiato sulle 4 alette, e decolla in verticale;
- **in avanti** lo inclini molto (60–70°) e la fusoliera si allinea al vento. La camera è inclinata di 25° verso il davanti, così con il drone inclinato di circa 65° vedi l'orizzonte dritto.

Il davanti per Betaflight è la direzione `x`: sta tra due piloni, dalla parte verso cui guarda la camera.

## Pezzi

| File | Quantità | Note |
|---|---|---|
| `body` | 1 | fusoliera, piloni, gondole, vano FC, tubo batterie |
| `nose` | 1 | muso con la sede della camera C04 (14 mm) |
| `ring` | 1 | anello che centra il muso sulla fusoliera |
| `tail_cap` | 1 | tappo di coda con alette/gambe, attacco a baionetta |
| `motor_cup` | 4 | supporto motore, si incastra nella gondola con un quarto di giro |
| `dock` | 1 | tiene fermi i due connettori BT2.0 femmina in cima al tubo batterie |
| `fit_test_body_top` | 1 | i primi 8 mm della fusoliera, per le prove di montaggio |

`motor_cup_3hole` serve solo se i tuoi 1103 hanno 3 fori invece di 4.

## Stampa (Bambu P1P)

- I file `print/*.3mf` sono già orientati e disposti sul piatto. Gli STL singoli sono in `print/stl/`.
- PLA, layer 0,2 mm, **2 pareti**, infill gyroid 15%, **nessun supporto**.
- La fusoliera si stampa capovolta, con la faccia del giunto col muso sul piatto. Gli unici sbalzi sono piccoli ponti: le sedi della FC, i canali dei cavi e le scanalature delle baionette.
- Nel muso, il "soffitto" della sede camera è un ponte inclinato di circa 14 mm. Se viene sporco, basta pulirlo col cutter.

| Piatto | Contenuto | Peso stimato |
|---|---|---|
| `plate0_fit_test` | anello di prova della fusoliera, 1 supporto motore, dock | ~8 g |
| `plate1_body` | fusoliera | ~29 g |
| `plate2_nose_tail_small_parts` | muso, coda, anello, 4 supporti motore, dock | ~12 g |

Telaio stampato: **~42 g in PLA**, contro i 24 g del telaio originale. Il peso al decollo stimato è 94–98 g. Gli stessi motori volano sul Cetus X HD a 92 g, quindi vola, ma è un po' più pesante del Cetus di serie. Con PLA alleggerito (es. Bambu PLA Aero) la fusoliera pesa molto meno.

## Prima di stampare tutto: fit test

Stampa `plate0_fit_test` (circa 20 minuti) e controlla:

1. **FC**: deve entrare dall'alto con gli angoli nelle fessure dei piloni e appoggiarsi sulle 4 sedi. Le viti sono le M1.4 originali, autofilettanti nei fori da 1,2 mm.
2. **Motore**: avvita un 1103 al supporto. Le viti M1.6×4 originali vanno dal sotto, dentro il tubetto. Se i fori non coincidono, usa `motor_cup_3hole`.
3. **Baionetta**: infila il supporto nella gondola con la tacca del cavo verso la fusoliera e giralo di circa 25° per bloccarlo. Non deve sfilarsi tirando.
4. **Dock**: i due connettori BT2.0 femmina devono entrare a pressione nelle due tasche.

Se un incastro è troppo duro o troppo lasco, cambia `fit` in `src/dart.py` e rigenera i file.

## Montaggio

![esploso](docs/img/exploded.png)

1. **Smonta il Cetus X**: motori (scollega i JST), FC, camera C04 + VTX, cavo batteria.
2. **Dock**: premi i due BT2.0 femmina del cavo batteria nelle tasche del dock, con i fili verso l'alto. Fai passare il cavo dal tubo batterie verso il vano FC, poi spingi il dock in su dalla coda finché si ferma contro l'imbuto.
3. **Cavi motore**: infila ogni connettore JST dalla gondola, giù nel foro, lungo il canale interno del pilone e fuori nel vano FC.
4. **FC**: con la freccia verso `x` (la parte dove guarda la camera), angoli nelle fessure, 4 viti M1.4. Collega motori e batteria come in origine.
5. **Motori**: avvita ogni motore al suo supporto, inserisci il supporto con la tacca verso la fusoliera e giralo **nel verso opposto a quello dell'elica**. Così la coppia del motore tende a stringere la baionetta.
6. **Camera e VTX**: la camera entra dall'interno nella sede del muso, con l'obiettivo nel foro (un velo di colla a caldo se balla). Il VTX va nel muso, subito dietro la camera, fissato col biadesivo. Le antenne restano dentro: il PLA non le scherma.
7. **Muso**: anello nella fusoliera, con le tacche sopra le fessure della FC. Poi il muso, con le 4 "pinne" allineate ai piloni. Tiene a pressione; un giro di nastro sul giunto non guasta.
8. **Batterie**: due BT2.0 450 mAh impilate, con il lato da 15,5 mm lungo `x`. Infilale dalla coda e spingile nei connettori del dock. Chiudi il tappo con un quarto di giro.

![sezione](docs/img/section.png)

## Volo

- Primi voli in hover, a pochi metri, in modalità angle. Il limite di inclinazione di default della modalità angle (55°) è basso per questo drone: per volare in avanti usa acro, oppure alza `angle_limit`.
- Elettronicamente è un quad normale: per cominciare tieni PID e filtri di serie. Se oscilla nei passaggi veloci, ritocca da lì.
- Atterra in verticale, piano, sulle alette. Le punte delle alette sono la parte che si rompe per prima: stampane una di scorta.

## Modificarlo

Tutto è parametrico in `src/dart.py`, nella classe `P`:

```
pip install manifold3d trimesh numpy matplotlib
python3 src/check.py      # controlli: collisioni, distanze eliche, pesi, baricentro
python3 src/overhang.py   # sbalzi nell'orientamento di stampa
python3 src/build.py      # rigenera print/
python3 src/render.py     # rigenera le immagini
```

Parametri utili: `cam_tilt` (0 = camera sull'asse), `fit`, `motor_holes`, `fc_pilot_d` (1,7 per viti M2), `bt_plug` (tasche del dock), `wall`.

## Numeri verificati dal modello

- Gioco minimo tra le eliche e la fusoliera: 2,9 mm. Tra eliche vicine: 16,9 mm.
- Nessuna collisione tra FC, camera, motori, batterie, dock e telaio. Le baionette di motori e coda bloccano l'estrazione.
- Tutte le mesh sono chiuse e senza bordi non-manifold.

## Non ancora verificato (dati non confermati)

- Fori dei motori 1103 (3 o 4 su Ø8,5): lo dice il fit test.
- Misura dei connettori BT2.0 femmina (tasche 9,6 × 5,6 mm) e il fatto che il cavo batteria del tuo kit abbia due spine separate.
- Lato della scheda FC (considerato fino a 33 mm).
- Il prototipo non è ancora stato stampato né fatto volare: è una v0.1.
