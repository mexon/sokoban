"""Erkennung von ArUco-Markern im Kamerabild."""
import cv2
import numpy as np


def get_dictionary(name):
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


class MarkerDetector:
    """Findet ArUco-Marker und gibt {id: corners(4x2, Bildpixel)} zurueck.

    Eckenreihenfolge: oben-links, oben-rechts, unten-rechts, unten-links
    (bezogen auf das Markerbild).
    """

    def __init__(self, dict_name):
        dictionary = get_dictionary(dict_name)
        if hasattr(cv2.aruco, "ArucoDetector"):          # OpenCV >= 4.7
            params = cv2.aruco.DetectorParameters()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            detector = cv2.aruco.ArucoDetector(dictionary, params)
            self._detect = detector.detectMarkers
        else:                                             # aeltere Versionen
            params = cv2.aruco.DetectorParameters_create()
            params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detect = lambda g: cv2.aruco.detectMarkers(g, dictionary, parameters=params)

    def detect(self, frame):
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._detect(gray)
        result = {}
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                result[int(i)] = c.reshape(4, 2).astype(np.float32)
        return result
