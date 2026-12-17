"""ArUco detection (DICT_ARUCO_ORIGINAL), for both the old and the new OpenCV API.

Taken from the detection part of Assignment 1.
"""
import cv2
import numpy as np


class ArucoDetector:

    def __init__(self, dictionary=cv2.aruco.DICT_ARUCO_ORIGINAL):
        if hasattr(cv2.aruco, 'getPredefinedDictionary'):
            self._dict = cv2.aruco.getPredefinedDictionary(dictionary)
        else:
            self._dict = cv2.aruco.Dictionary_get(dictionary)
        if hasattr(cv2.aruco, 'ArucoDetector'):          # OpenCV >= 4.7
            self._params = cv2.aruco.DetectorParameters()
            self._detector = cv2.aruco.ArucoDetector(self._dict, self._params)
        else:                                              # OpenCV 4.6 (Ubuntu 24.04)
            if hasattr(cv2.aruco, 'DetectorParameters_create'):
                self._params = cv2.aruco.DetectorParameters_create()
            else:
                self._params = cv2.aruco.DetectorParameters()
            self._detector = None

    def detect(self, img):
        """List of markers in the image: dicts with id, size (px), u, v (centre, px), corners."""
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(img)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(img, self._dict, parameters=self._params)
        markers = []
        if ids is None:
            return markers
        for c, i in zip(corners, ids):
            pts = c[0]
            size = float(np.mean([np.linalg.norm(pts[(j + 1) % 4] - pts[j]) for j in range(4)]))
            markers.append({'id': int(i[0]), 'size': size,
                            'u': float(np.mean(pts[:, 0])), 'v': float(np.mean(pts[:, 1])),
                            'corners': pts})
        return markers

    @staticmethod
    def draw(img, marker, text=None):
        """Circle and ID of a marker on a copy of the image (as in Assignment 1)."""
        out = img.copy()
        u, v = int(round(marker['u'])), int(round(marker['v']))
        r = int(round(marker['size'] / np.sqrt(2.0)))
        cv2.polylines(out, [marker['corners'].astype(np.int32)], True, (0, 0, 255), 2)
        cv2.circle(out, (u, v), r, (0, 255, 0), 3)
        cv2.putText(out, text or f'id {marker["id"]}', (u - r, max(20, v - r - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        return out
