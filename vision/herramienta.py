# Acceso a la herramienta AprilTag del docente (vendor/granprix/estacion/herramientas, sin modificar).

from __future__ import annotations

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


# Detector AprilTag (se crea una sola vez)
def detector():
    global _DETECTOR
    if _DETECTOR is None:
        _DETECTOR = ht.crear_detector(FAMILIA)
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

