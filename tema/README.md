# Lab 06 - Teme: Comportamente Reactive

## Structura

```
tema/
├── tema_a_recuperare.py         # Tema A - Masina de stari cu recuperare
├── tema_b_logging.py            # Tema B - Braitenberg cu CSV + grafice
├── tema_c_explorer.py           # Tema C - Robot Explorer (60s+ autonomie)
├── tema_d_bonus_iubire.py       # Tema D - Braitenberg 'Iubire' (bonus)
└── README.md
```

---

## Tema A - Evitare cu recuperare

**Comportament implementat:**  
Masina de stari cu 3 stari: `FORWARD → BACKWARD → TURNING → FORWARD`.

Când robotul detectează un obstacol frontal la mai puțin de `0.5 m`:
1. Trece în starea `BACKWARD` → merge înapoi 1 secundă
2. Trece în starea `TURNING` → virează aleatoriu stânga sau dreapta ~90°
3. Revine în `FORWARD` → reia mersul înainte

**Parametri cheie:**
- `STOP_DIST = 0.5 m` — prag de declanșare recuperare
- `T_BACKWARD = 1.0 s` — timp mers înapoi
- `T_TURN = 1.57 s` — timp viraj (~π/2 rad, empiric)
- Direcția de viraj este aleasă **aleatoriu** la fiecare recuperare, prevenind blocarea în același unghi

**Observații:**
- Fără recuperare, robotul ar rămâne blocat indefinit în fața unui obstacol
- Alegerea aleatorie a direcției de viraj previne cicluri (robot blocat între doi pereți față-spate)
- Mașina de stări bazată pe timp este *open-loop*: nu se adaptează la forma obstacolului

---

## Tema B - Braitenberg cu înregistrare de date

**Comportament implementat:**  
Vehicul Braitenberg tip "Frică" (identic cu cerința 3.5) extins cu logging și vizualizare.

**Date înregistrate** (CSV, câte un rând la fiecare 50ms):
- `timestamp` — timpul de simulare (secunde)
- `v_left`, `v_right` — vitezele motoarelor (rad/s)
- `s0`–`s7` — valorile normalizate ale celor 8 senzori frontali [0=liber, 1=obstacol aproape]
- `pos_x`, `pos_y` — poziția robotului în plan (metri)

**Grafice generate automat la Ctrl+C:**
1. **Traiectoria XY** — scatter plot cu gradient temporal (violet→galben = timp)
2. **Viteze în timp** — v_left și v_right suprapuse, cu linie la zero
3. **Heatmap senzori** — matricea `s0–s7 × timp`, culori calde = obstacol aproape

**Cum se rulează:**
```bash
python tema_b_logging.py
# ... robot navighează ...
# Ctrl+C → CSV salvat + 3 grafice PNG generate automat
```

---

## Tema C - Robot Explorer

**Comportament implementat:**  
Explorare autonomă care combină wall-following cu recuperare la blocaj.

**Mașina de stări:**

```
SEARCH_WALL  ──(perete găsit)──►  WALL_FOLLOW
WALL_FOLLOW  ──(obstacol frontal)──►  BACKWARD
WALL_FOLLOW  ──(perete pierdut)──►  SEARCH_WALL
BACKWARD     ──(1s expirat)──►  TURNING
TURNING      ──(1.4s expirat)──►  SEARCH_WALL
```

**Parametri cheie:**
- `TARGET_DIST = 0.4 m` — distanța dorită față de peretele drept
- `K_P = 3.0` — coeficientul P al controller-ului proporțional
- `FRONT_STOP = 0.4 m` — prag declanșare recuperare frontală
- `T_TURN = 1.4 s` — viraj ușor sub 90° pentru a evita blocarea în colțuri

**Strategia de explorare:**
1. Caută un perete la dreapta (viraj ușor dreapta până găsește)
2. Urmărește peretele la distanță `TARGET_DIST` cu controller P
3. La obstacol frontal → recuperare (înapoi + viraj aleatoriu)
4. La pierderea peretelui → revine la căutare

**Output:**
- Afișare stare curentă la fiecare iterație
- La final: grafic PNG cu traiectoria completă (`tema_c_traiectorie.png`)

---

## Tema D - Braitenberg "Iubire" (Bonus)

**Comportament implementat:**  
Vehicul Braitenberg cu conexiuni ipsilaterale **inhibitorii** — opus față de "Frică".

**Teoria Braitenberg:**

| Vehicul | Conexiune | Efect | Comportament |
|---------|-----------|-------|--------------|
| "Frică" | Ipsilaterală excitatoare | Obstacol stânga → roată stângă mai rapidă → viraj dreapta | **Evitare** |
| "Iubire" | Ipsilaterală inhibitorie | Obstacol stânga → roată stângă mai lentă → viraj stânga | **Atracție + oprire** |

**Ponderile "Iubire"** sunt inversul semnelor față de "Frică":
- `S0: (-0.5, +0.5)` vs `S0 Frică: (+0.5, -0.5)`
- Când stimulul frontal e maxim (proximity ≈ 1.0), ambele motoare se reduc spre 0 → **robotul se oprește lângă sursă**

**Observații comportamentale:**
- La distanță mare față de obstacol: robotul merge drept înainte (stimul = 0, v = V_BASE)
- Pe măsură ce se apropie: robotirul virează *spre* obstacol și **încetinește**
- Aproape de obstacol: robotul se **oprește** (viteza → 0), comportament de "iubire" conform Braitenberg
- Diferența față de "Frică": nu apar viraje bruște, ci o decelerare graduală cu orientare spre sursă

**Cum demonstrezi diferența:**
```bash
python tema_d_bonus_iubire.py
# Alege 1 = Iubire -> plasează un obiect în față -> robotul se apropie și se oprește
# Ctrl+C, relansează
# Alege 2 = Frică  -> plasează același obiect    -> robotul virează și îl evită
```

---

## Note tehnice

- Toate scripturile folosesc șablonul `try/finally` cu oprire garantată a motoarelor
- Frecvența buclei de control: **20 Hz** (`time.sleep(0.05)`)
- Senzori frontali folosiți: **S2, S3, S4, S5** (centru-stânga și centru-dreapta)
- Senzori laterali dreapta: **S8, S9**
- Dependențe: `coppeliasim-zmqremoteapi-client`, `matplotlib` (doar pentru Tema B și C)
