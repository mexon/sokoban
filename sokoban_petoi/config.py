"""
Zentrale Konfiguration fuer das Vision-basierte Sokoban (Assignment 3).

Alle Laengen in cm, alle Winkel in Grad, Zeiten in Sekunden.
Weltkoordinaten: Ursprung (0, 0) = Mitte des Eckmarkers ID 40,
x nach rechts (Richtung Marker 41), y nach "oben" (Richtung Marker 43),
Winkel 0 Grad = x-Achse, gegen den Uhrzeigersinn positiv.

Werte, die mit dem Taiwan-Team abgestimmt werden muessen, sind mit
[TAIWAN] markiert. Werte, die am echten Aufbau gemessen werden muessen,
sind mit [MESSEN] markiert.
"""

# ---------------------------------------------------------------------------
# Spielfeld
# ---------------------------------------------------------------------------
FIELD_W = 200.0   # [MESSEN] Breite des Feldes (Abstand Marker 40 -> 41)
FIELD_H = 150.0   # [MESSEN] Hoehe des Feldes (Abstand Marker 40 -> 43)

# ---------------------------------------------------------------------------
# Marker
# ---------------------------------------------------------------------------
ARUCO_DICT = "DICT_4X4_50"      # [TAIWAN]
MARKER_SIZE_CM = 5.0            # [TAIWAN] Kantenlaenge des schwarzen Quadrats

# Druckgroessen pro Objekt (schwarzes Quadrat, cm) – abgestimmt mit Yoricks
# Playground-Simulation. Fuer die Positionsberechnung ist die Groesse egal
# (Homographie), sie wird nur zum Drucken der Marker gebraucht.
MARKER_SIZES = {
    "petoi": 5.6,
    "pocketbot": 2.6,      # Pocketbot ist nur 4.6 x 3.9 cm gross
    "cylinder": 3.0,       # 5 cm Zylinder -> 3 cm Marker + 1 cm weisser Rand
    "corner": 5.0,
}

ID_PETOI = 1
ID_POCKETBOT = 10               # [TAIWAN]
CYLINDER_IDS = list(range(20, 30))
SOURCE_CYLINDER_ID = 20         # dieser Zylinder wird getragen
TARGET_CYLINDER_ID = 21         # auf diesen Zylinder wird gestellt

# Eckmarker: ID -> Weltposition der Markermitte
CORNER_MARKERS = {
    40: (0.0, 0.0),
    41: (FIELD_W, 0.0),
    42: (FIELD_W, FIELD_H),
    43: (0.0, FIELD_H),
}

# Marker auf dem Petoi: die obere Kante des Markers zeigt nach vorne.
# Falls der Marker anders aufgeklebt ist, hier den Winkel korrigieren.
PETOI_HEADING_OFFSET_DEG = 0.0  # [MESSEN]

# ---------------------------------------------------------------------------
# Kamera
# ---------------------------------------------------------------------------
CAMERA_INDEX = 0
CAMERA_RESOLUTION = (1280, 720)
CALIBRATION_FILE = "camera_calib.npz"   # erzeugt von tools/calibrate_camera.py

# Hoehenkorrektur (Parallaxe): Marker liegen nicht auf dem Boden, sondern
# auf den Objekten. Wenn die Kamerahoehe bekannt ist, wird das korrigiert.
CAMERA_HEIGHT_CM = None             # [MESSEN] z.B. 180.0 ; None = aus
CAMERA_GROUND_XY = (FIELD_W / 2, FIELD_H / 2)  # [MESSEN] Punkt unter der Kamera
MARKER_HEIGHT_CM = {                # [MESSEN] Hoehe der Marker ueber dem Boden
    "petoi": 10.0,
    "pocketbot": 6.0,
    "cylinder": 8.0,
    "corner": 0.0,
}

# ---------------------------------------------------------------------------
# Objektgroessen fuer die Planung
# ---------------------------------------------------------------------------
PETOI_LENGTH = 20.0         # [MESSEN]
PETOI_WIDTH = 12.0          # [MESSEN]
ROBOT_RADIUS = 12.0         # Kreis um den Petoi fuer die Planung
CARRY_RADIUS = 16.0         # Kreis um den Petoi, wenn er einen Zylinder traegt
CYLINDER_RADIUS = 3.5       # [MESSEN]
POCKETBOT_SIZE = (12.0, 12.0)   # [TAIWAN] Laenge x Breite
SAFETY_MARGIN = 3.0
GRID_RESOLUTION = 2.0       # Zellgroesse des Belegungsgitters

# ---------------------------------------------------------------------------
# Greifen / Abstellen
# ---------------------------------------------------------------------------
GRIP_OFFSET = 14.0          # [MESSEN] Abstand Petoi-Mitte -> Greifpunkt
PRE_APPROACH_DIST = 40.0    # Abstand Petoi-Mitte -> Zylinder an der Vorposition
APPROACH_STOP_TOL = 1.0     # Anfahrt stoppt bei Abstand GRIP_OFFSET + diesem Wert
VERIFY_BACKUP_TIME = 1.5    # so lange rueckwaerts laufen, um den Griff zu pruefen
VERIFY_TOL = 5.0            # Zylinder muss so nah am Greifpunkt sein
BACKOFF_TIME = 2.0          # nach dem Abstellen rueckwaerts laufen
STACK_TOL = 3.5             # Erfolg: Zylinder so nah ueber dem Ziel
MAX_ATTEMPTS = 3            # max. Greif-/Abstellversuche

# ---------------------------------------------------------------------------
# Regler
# ---------------------------------------------------------------------------
WAYPOINT_TOL = 5.0
FINAL_TOL = 4.0
TURN_ENTER_DEG = 20.0       # ab diesem Winkelfehler auf der Stelle drehen
TURN_EXIT_DEG = 8.0         # unter diesem Winkelfehler wieder geradeaus
ALIGN_TOL_DEG = 6.0
APPROACH_TURN_DEG = 10.0
APPROACH_TIMEOUT = 25.0

# Replanning
REPLAN_DEVIATION = 12.0     # Abweichung vom Pfad in cm
REPLAN_CHECK_INTERVAL = 0.5
SAFETY_STOP_MARGIN = 2.0    # Pocketbot naeher als Radien + Marge vor dem Petoi -> anhalten
SAFETY_LOOKAHEAD = 5.0      # Vorausschau vor Koerper/Greifer fuer den Sicherheitsstopp
MAX_BLOCKED_APPROACHES = 3  # so oft darf die Anfahrt blockiert sein, dann FAILED
SAFETY_WAIT_REPLAN = 4.0    # nach so langer Wartezeit neu planen
POCKETBOT_EXTRA_MARGIN = 10.0  # zusaetzlicher Abstand nach einem Replan wegen Pocketbot
LOST_TIMEOUT = 1.0          # Objekt gilt als verloren nach dieser Zeit
STABLE_FRAMES = 5           # so viele Bilder muss alles sichtbar sein
TASK_TIMEOUT = 300.0

# ---------------------------------------------------------------------------
# Petoi (echte Hardware, OpenCat-Firmware)
# ---------------------------------------------------------------------------
PETOI_PORT = None           # z.B. "COM5" (Windows) oder "/dev/ttyUSB0"
PETOI_BAUD = 115200

# [MESSEN] Mit tools/test_petoi.py pruefen, welche Befehle euer Petoi kennt!
PETOI_COMMANDS = {
    "forward": "kwkF",      # vorwaerts laufen
    "backward": "kbk",      # rueckwaerts
    "left": "kvtL",         # auf der Stelle links drehen (alternativ "kwkL")
    "right": "kvtR",        # auf der Stelle rechts drehen (alternativ "kwkR")
    "stop": "kbalance",     # stehen bleiben
}

# Greif- und Abstell-Sequenzen: Liste von (Befehl, Wartezeit in s).
# "i <gelenk> <winkel> ..." bewegt Gelenke gleichzeitig (OpenCat).
# [MESSEN] Gelenknummern und Winkel fuer euren Arm/Greifer anpassen!
GRIP_SEQUENCE = [
    ("kbalance", 0.5),
    ("i 0 0", 0.8),          # Platzhalter: Greifer oeffnen
    ("i 1 30", 0.8),         # Platzhalter: Arm absenken
    ("i 0 60", 0.8),         # Platzhalter: Greifer schliessen
    ("i 1 -30", 0.8),        # Platzhalter: Arm anheben (hoch genug zum Stapeln!)
]
RELEASE_SEQUENCE = [
    ("kbalance", 0.5),
    ("i 1 -10", 0.8),        # Platzhalter: Arm leicht absenken auf Zielhoehe
    ("i 0 0", 0.8),          # Platzhalter: Greifer oeffnen
    ("i 1 -30", 0.8),        # Platzhalter: Arm wieder anheben
]

# ---------------------------------------------------------------------------
# Schnittstelle zum Taiwan-Team (UDP, JSON)
# ---------------------------------------------------------------------------
UDP_ENABLED = True
UDP_TARGET = ("127.0.0.1", 5005)    # [TAIWAN] wohin die Positionen gesendet werden
UDP_RATE_HZ = 10.0
UDP_LISTEN_PORT = 5006              # optional: Pocketbot-Plan empfangen

# ---------------------------------------------------------------------------
# Petoi-Rescue auf dem Linienraster (petoi_rescue.py)
# ---------------------------------------------------------------------------
RESCUE_CMD_PORT = 5007      # hier nimmt der Petoi Befehle vom Solver an
RESCUE_REPLY_PORT = 5008    # Standard-Antwortport, falls der Absender keinen nennt
CORNER_OFFSET_CM = 6.0      # [MESSEN] Eckmarker liegen so weit diagonal ausserhalb
                            # der aeussersten Kreuzungen des Rasters
RETURN_HOME = True          # Petoi faehrt nach dem Rescue zur Parkposition

# ---------------------------------------------------------------------------
# Simulator
# ---------------------------------------------------------------------------
SIM_DT = 0.1
SIM_PX_PER_CM = 5.0
SIM_MARGIN_PX = 50
SIM_WALK_SPEED = 8.0        # cm/s
SIM_TURN_RATE = 45.0        # Grad/s
SIM_SPEED_NOISE = 0.15
SIM_DRIFT_DEG_S = 3.0       # zufaelliges Abdriften beim Laufen
SIM_GRIP_TOL = 3.5
SIM_GRIP_FAIL_PROB = 0.10
SIM_ACTION_TIME = 2.5
SIM_POCKETBOT_MOVES = True
SIM_POCKETBOT_SPEED = 4.0
SIM_POCKETBOT_YIELDS = True # Pocketbot haelt an, wenn der Petoi vor ihm ist (nutzt unsere UDP-Daten)
SIM_IMAGE_NOISE = 4.0
