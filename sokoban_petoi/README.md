# Assignment 3 – Vision-Based Sokoban mit Petoi und Pocketbot

> **Deutscher Teil (Petoi-Rescue auf dem Linienraster):** siehe
> [`README_GERMAN_PART.md`](README_GERMAN_PART.md) und
> [`REPORT_GERMAN_PART.md`](REPORT_GERMAN_PART.md).
> Schnellstart: `python petoi_rescue.py --sim --from 0,0 --to 2,1`

Komplettes System: Marker-Erkennung → Karte → Pfadplanung → Steuerung des Petoi
→ Greifen → Tragen → Stapeln → Erfolgsprüfung. Mit **Simulator**, damit alles
ohne Hardware in PyCharm getestet werden kann.

---

## 1. Installation in PyCharm

1. ZIP entpacken, in PyCharm **File → Open** → Ordner `sokoban_petoi` öffnen.
2. Python-Interpreter wählen (Python 3.9 oder neuer). PyCharm schlägt ein
   virtuelles Environment vor → akzeptieren.
3. Terminal in PyCharm öffnen (unten) und eingeben:
   ```
   pip install -r requirements.txt
   ```
   > **Wichtig:** Nur `opencv-contrib-python` installieren, **nicht** zusätzlich
   > `opencv-python` – sonst fehlt das ArUco-Modul. Falls beide installiert sind:
   > `pip uninstall opencv-python opencv-contrib-python` und dann nochmal
   > `pip install opencv-contrib-python`.

## 2. Sofort testen (Simulation, keine Hardware nötig)

```
python main.py
```
Oder in PyCharm: Rechtsklick auf `main.py` → **Run 'main'**.

Es öffnet sich ein Fenster:
- **links** das (simulierte) Kamerabild mit erkannten Markern, IDs, Positionen
  und dem geplanten Pfad (lila),
- **rechts** die Karte (blau = belegt + Sicherheitsabstand) und der Status.

Tasten: `q` Ende · `r` neues Zufallsszenario · `Leertaste` Pause ·
`s` Screenshot · `l` Homographie fixieren (echte Kamera)

Weitere Optionen:
```
python main.py --seed 7            # bestimmtes Szenario
python main.py --speed 3           # 3x schneller
python main.py --record            # Video in logs/ speichern (für den Report!)
```

### Automatische Evaluation (für den Report)
```
python evaluate.py --runs 20
python evaluate.py --runs 10 --no-pocketbot-motion
python evaluate.py --runs 10 --grip-fail 0.3     # schwierigere Bedingungen
```
Ergebnis: `results/evaluation.csv` + Bilder `trial_XXX_plan.png` /
`trial_XXX_end.png` + Logs pro Durchlauf.

### Tests
```
python tests/test_core.py
```

---

## 3. Echter Aufbau – Schritt für Schritt

### Schritt 1: Marker drucken
```
python tools/generate_markers.py
```
→ `markers/sheet_1.png`, `sheet_2.png` mit **100 % / tatsächlicher Größe** drucken.
Mit dem Lineal prüfen: Das schwarze Quadrat muss 5 cm groß sein.
Matt drucken, auf Karton kleben, weißen Rand **nicht** abschneiden.

| ID | Wohin |
|----|-------|
| 1  | Petoi (oben, **obere Markerkante zeigt nach vorne**) |
| 10 | Pocketbot (mit Taiwan-Team abstimmen!) |
| 20 | Zylinder, der getragen wird (oben auf den Deckel) |
| 21 | Ziel-Zylinder (oben auf den Deckel) |
| 40 | Feldecke (0, 0) |
| 41 | Feldecke (Breite, 0) |
| 42 | Feldecke (Breite, Höhe) |
| 43 | Feldecke (0, Höhe) |

### Schritt 2: Feld vermessen → `config.py`
- `FIELD_W`, `FIELD_H`: Abstand der Markermitten 40→41 und 40→43 in cm.
- Alle Werte mit `[MESSEN]` in `config.py` am echten Aufbau messen
  (Petoi-Größe, Greifpunkt-Abstand `GRIP_OFFSET`, Zylinderradius …).

### Schritt 3: Kamera
- Kamera möglichst **senkrecht von oben**, fest montiert, gleichmäßiges Licht.
- Optional (empfohlen): Kamera kalibrieren
  ```
  python tools/calibrate_camera.py --camera 0
  ```
- Erkennung testen:
  ```
  python tools/test_detection.py --camera 0
  ```
- Genauigkeit für den Report messen (Marker 20 an bekannte Stelle legen):
  ```
  python tools/test_detection.py --measure 20 --frames 200 --true-x 100 --true-y 50
  ```

### Schritt 4: Petoi-Befehle prüfen
```
python tools/test_petoi.py --port COM5        (Windows)
python tools/test_petoi.py --port /dev/ttyUSB0 (Linux/Mac)
```
Port in Windows: Geräte-Manager → Anschlüsse (COM & LPT).
Prüfen, ob `kwkF`, `kbk`, `kvtL`, `kvtR`, `kbalance` funktionieren, sonst in
`config.PETOI_COMMANDS` anpassen. **Greifer-Sequenzen** (`GRIP_SEQUENCE`,
`RELEASE_SEQUENCE`) sind Platzhalter → mit eurem Arm ausprobieren und eintragen.

### Schritt 5: Gesamtsystem
```
python main.py --mode real --camera 0                 # nur Kamera, Befehle werden nur ausgegeben
python main.py --mode real --camera 0 --port COM5     # mit echtem Petoi
python main.py --mode real --camera 0 --port COM5 --record
```

---

## 4. Projektstruktur

```
sokoban_petoi/
├── main.py               Hauptprogramm (Simulation oder echte Hardware)
├── evaluate.py           automatische Evaluation (viele Durchläufe)
├── config.py             ALLE Einstellungen an einer Stelle
├── core/
│   ├── detection.py      ArUco-Erkennung
│   ├── mapping.py        Homographie Bild→Welt, Objekt-Tracking
│   ├── planner.py        Belegungsgitter, A*, Pfadglättung, Greifposition
│   ├── controller.py     Regler: Wegpunkte, Ausrichten, Anfahren
│   ├── task.py           Zustandsautomat der ganzen Aufgabe
│   ├── visualize.py      Kamera-Overlay + Karte + Status
│   ├── interface.py      UDP/JSON-Schnittstelle zum Taiwan-Team
│   └── logger.py         CSV-Logs für die Evaluation
├── robot/petoi.py        serielle Ansteuerung Petoi (OpenCat) + Dry-Run
├── sim/simulator.py      Simulator (rendert echte ArUco-Marker)
├── tools/                Marker drucken, Kalibrierung, Tests
└── tests/test_core.py
```

## 5. Ablauf (Zustandsautomat)

```
WAIT_DETECT → PLAN_PICK → NAV_PICK → ALIGN_PICK → APPROACH_PICK → GRIP → VERIFY_GRIP
→ PLAN_PLACE → NAV_PLACE → ALIGN_PLACE → APPROACH_PLACE → RELEASE → BACK_OFF → CHECK
→ SUCCESS / FAILED
```
- **Planung:** Hindernisse (Pocketbot, Zylinder, Rand) werden um den Roboterradius
  vergrößert (Konfigurationsraum). A* plant zu einer freien **Vorposition**
  40 cm vor dem Zylinder; danach fährt der Petoi geradeaus heran.
- **Replanning:** alle 0,5 s – wenn der Petoi > 12 cm vom Pfad abweicht oder
  der Pfad blockiert ist (z.B. Pocketbot bewegt sich).
- **Sicherheitsstopp:** Pocketbot zu nah vor dem Petoi → anhalten; nach 4 s
  neu planen mit größerem Abstand. Ist der Pocketbot-Marker verdeckt, wird
  seine letzte bekannte Position verwendet.
- **Griffprüfung:** nach dem Greifen kurz rückwärts – bewegt sich der Zylinder
  mit, war der Griff erfolgreich, sonst neuer Versuch (max. 3).
- **Erfolg:** getragener Zylinder < 3,5 cm über dem Ziel. Zusätzlich wird
  geprüft, ob der Zielmarker verdeckt ist (= Zylinder steht oben drauf).

## 6. Schnittstelle zum Taiwan-Team

Unser System sendet 10× pro Sekunde per UDP (Ziel in `config.UDP_TARGET`):
```json
{"t": 1734000000.12, "frame": "field_cm",
 "objects": [{"id": 1, "type": "petoi", "x": 50.2, "y": 30.1, "theta": 90.0, "age": 0.0},
             {"id": 10, "type": "pocketbot", "x": 85.2, "y": 40.1, "theta": 0.0, "age": 0.0}],
 "petoi_path": [[50.2, 30.1], [80.0, 60.0]],
 "task_state": "NAV_PICK"}
```
Koordinaten: Ursprung = Marker 40, Einheit cm, Winkel in Grad gegen den
Uhrzeigersinn ab x-Achse. Testen: `python tools/udp_receiver.py`.

Offene Punkte mit dem Taiwan-Team (in `config.py` mit `[TAIWAN]` markiert):
Marker-ID/-Größe Pocketbot, Größe des Pocketbot, Transport (UDP/ROS 2),
ob und wann sich der Pocketbot bewegt.

## 7. Häufige Probleme

| Problem | Lösung |
|---|---|
| `module 'cv2' has no attribute 'aruco'` | `opencv-contrib-python` installieren (siehe oben) |
| „Eckmarker 40–43 nicht gefunden“ | alle 4 Ecken im Bild? Licht/Spiegelungen prüfen |
| Positionen springen | Kamera fixieren, Taste `l` (Homographie fixieren), Licht verbessern |
| Petoi dreht in die falsche Richtung | `left`/`right` in `PETOI_COMMANDS` tauschen oder `PETOI_HEADING_OFFSET_DEG` prüfen |
| Petoi läuft in die falsche Richtung | Marker ist verdreht aufgeklebt → `PETOI_HEADING_OFFSET_DEG` (z.B. 180) |
| Fenster zu groß | `CAMERA_RESOLUTION` verkleinern |
| Positionsfehler bei hohen Markern | `CAMERA_HEIGHT_CM` und `MARKER_HEIGHT_CM` eintragen |
