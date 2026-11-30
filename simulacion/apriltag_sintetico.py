# Imágenes sintéticas de un AprilTag con una pose conocida, para probar la visión sin robot ni cámara.

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
from simulacion.lente import distorsionar
from vision import herramienta as hv
ht = hv.ht  # herramienta AprilTag del docente

FAMILIA = 'tag36h11'  # familia de tags
TAMANO_M = 0.06  # lado del cuadrado negro del tag del reto
CELDAS_TAG = 8  # celdas por lado de tag36h11 incluido el borde negro


# Intrínsecos (fx, fy, cx, cy) desde el campo de visión
def parametros_camara(ancho: int, alto: int, fov_h_deg: float) -> Tuple[float, float, float, float]:
    f = (ancho / 2) / math.tan(math.radians(fov_h_deg) / 2)
    return f, f, ancho / 2, alto / 2


# Matriz de rotación alrededor de y
def rot_y(grados: float) -> np.ndarray:
    c, s = math.cos(math.radians(grados)), math.sin(math.radians(grados))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


# Imagen en gris de 8 bits
def renderizar(tag_id: int, R: np.ndarray, t: Tuple[float, float, float], ancho: int, alto: int, fov_h_deg: float,
               *, desenfoque_px: float = 0.0, ruido: float = 0.0, fondo: int = 200, supermuestreo: int = 4,
               semilla: int = 0, tamano_m: float = TAMANO_M, k1: float = 0.0, dist=None) -> np.ndarray:
    fx, fy, cx, cy = parametros_camara(ancho, alto, fov_h_deg)
    tag = ht.imagen_png(FAMILIA, tag_id, 40)
    h, w = tag.shape
    mitad = tamano_m * (CELDAS_TAG + 2 * ht.MARGEN_CELDAS) / CELDAS_TAG / 2  # con el margen blanco
    esquinas_tag = np.array([[-mitad, -mitad, 0], [mitad, -mitad, 0], [mitad, mitad, 0], [-mitad, mitad, 0]])
    cam = esquinas_tag @ np.asarray(R).T + np.asarray(t)
    if np.any(cam[:, 2] <= 0.01):
        raise ValueError('el tag queda detrás de la cámara')
    px = np.stack([fx * cam[:, 0] / cam[:, 2] + cx, fy * cam[:, 1] / cam[:, 2] + cy], axis=1)
    # convención de píxel: coordenadas de centro de píxel
    origen = np.array([[-0.5, -0.5], [w - 0.5, -0.5], [w - 0.5, h - 0.5], [-0.5, h - 0.5]], np.float32)
    H = cv2.getPerspectiveTransform(origen, ((px + 0.5) * supermuestreo - 0.5).astype(np.float32))
    grande = cv2.warpPerspective(tag, H, (ancho * supermuestreo, alto * supermuestreo), flags=cv2.INTER_LINEAR,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=fondo)
    img = cv2.resize(grande, (ancho, alto), interpolation=cv2.INTER_AREA)
    coef = tuple(dist) if dist is not None else ((k1,) if k1 != 0.0 else ())
    if coef:
        img = distorsionar(img, np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]), coef, fondo)
    img = img.astype(np.float32)
    if desenfoque_px > 0:
        img = cv2.GaussianBlur(img, (0, 0), desenfoque_px)
    if ruido > 0:
        img += np.random.default_rng(semilla).normal(0.0, ruido, img.shape).astype(np.float32)
    return np.clip(img, 0, 255).astype(np.uint8)


detector = hv.detector  # un solo detector por proceso (compartido con vision.herramienta)


# Pose que da la herramienta del docente, o None si no ve el tag
def medir(imagen: np.ndarray, fov_h_deg: float, tag_id: Optional[int] = None) -> Optional[dict]:
    alto, ancho = imagen.shape[:2]
    params = parametros_camara(ancho, alto, fov_h_deg)
    dets = ht.detectar_en(detector(), imagen, params, TAMANO_M)
    dets = [d for d in dets if tag_id is None or d['id'] == tag_id]
    return dets[0] if len(dets) == 1 and dets[0]['pose'] else None

