# Acceso a la herramienta AprilTag del docente (vendor/granprix/estacion/herramientas, sin modificar).

from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]  # raíz del repositorio
sys.path.insert(0, str(RAIZ / 'vendor' / 'granprix' / 'estacion' / 'herramientas'))
import herramienta_apriltag as ht

FAMILIA = 'tag36h11'  # familia de tags
_DETECTOR = None  # detector (se crea al primer uso)
NOMBRE_DETECTOR = None  # 'pupil-apriltags' o 'opencv-aruco' cuando ya se creó
VARIABLE_DETECTOR = 'GRANPRIX_DETECTOR'  # 'aruco' fuerza el respaldo; 'pupil' lo prohíbe


# Detector AprilTag (se crea una sola vez). Usa pupil-apriltags; si no está instalado (el Pi del carrito no tiene
# internet y no hay versión aarch64), usa el respaldo con cv2.aruco de vision/detector_aruco.py.
def detector():
    global _DETECTOR, NOMBRE_DETECTOR
    if _DETECTOR is None:
        modo = os.environ.get(VARIABLE_DETECTOR, '').strip().lower()
        if modo not in ('', 'pupil', 'aruco'):
            raise ValueError(f'{VARIABLE_DETECTOR}={modo!r}: usa pupil, aruco o déjala vacía')
        if modo != 'aruco':
            try:
                _DETECTOR, NOMBRE_DETECTOR = ht.crear_detector(FAMILIA), 'pupil-apriltags'
            except ImportError:
                if modo == 'pupil':
                    raise
        if _DETECTOR is None:
            from .detector_aruco import DetectorAruco
            _DETECTOR, NOMBRE_DETECTOR = DetectorAruco(FAMILIA), 'opencv-aruco'
            print(f'AVISO: sin pupil-apriltags; se usa el detector de respaldo con cv2.aruco (OpenCV {cv2.__version__})',
                  file=sys.stderr)
    return _DETECTOR


# Pose del tag respecto de la cámara
def pose_tag(imagen, params: Tuple[float, float, float, float], tamano_m: float,
             tag_id: Optional[int] = None) -> Optional[dict]:
    dets = [d for d in ht.detectar_en(detector(), imagen, params, tamano_m) if tag_id is None or d['id'] == tag_id]
    return dets[0] if len(dets) == 1 and dets[0]['pose'] else None


# Quita la distorsión del lente de las imágenes de una cámara calibrada
class Corrector:

    # Guarda tamaño y calibración
    def __init__(self, cam) -> None:
        self._tam = (cam.ancho, cam.alto)
        self._mapas = None
        if cam.distorsion is not None:
            K = np.array([[cam.fx, 0, cam.cx], [0, cam.fy, cam.cy], [0, 0, 1.0]])
            self._mapas = cv2.initUndistortRectifyMap(K, np.array(cam.distorsion), None, K, self._tam, cv2.CV_16SC2)

    # Devuelve la imagen sin distorsión
    def __call__(self, imagen: np.ndarray) -> np.ndarray:
        if self._mapas is None:
            return imagen
        if (imagen.shape[1], imagen.shape[0]) != self._tam:
            raise ValueError(f'la imagen es {imagen.shape[1]}x{imagen.shape[0]} y la calibración de {self._tam[0]}x{self._tam[1]}')
        return cv2.remap(imagen, self._mapas[0], self._mapas[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                         borderValue=128)


# Pose del tag con una cámara calibrada
def pose_tag_calibrada(imagen, cam, corrector: Optional[Corrector] = None, tamano_m: Optional[float] = None,
                       tag_id: Optional[int] = None) -> Optional[dict]:
    tamano = tamano_m if tamano_m is not None else cam.tamano_tag_m
    if tamano is None:
        raise ValueError('falta el tamaño del tag (la calibración de damero no lo guarda)')
    corrector = corrector or Corrector(cam)
    return pose_tag(corrector(imagen), cam.tupla(), tamano, tag_id)

