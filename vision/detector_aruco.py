# Detector AprilTag de respaldo con el módulo aruco de OpenCV, para cuando no se puede instalar pupil-apriltags
# (el Pi del carrito no tiene internet y pupil-apriltags no publica versión para aarch64).
#
# Imita la interfaz de pupil_apriltags.Detector que usa la herramienta del docente (detectar_en):
#   detect(gris, estimate_tag_pose, camera_params, tag_size) -> lista de detecciones con
#   tag_id, center, corners, decision_margin, hamming, pose_R, pose_t, pose_err
# con las mismas convenciones:
#   - corners en el orden de pupil_apriltags: (en la imagen del tag derecho) arriba-derecha, arriba-izquierda,
#     abajo-izquierda, abajo-derecha;
#   - el mismo marco del tag que pupil_apriltags (z hacia dentro del tag); pose_t en metros;
#   - pose_err como error en el espacio del objeto (el mismo criterio que usa AprilTag);
#   - decision_margin como diferencia media de intensidad entre los bits y el umbral (0-255).
# Funciona con la API vieja de aruco (OpenCV < 4.7, la de Ubuntu 22.04) y con la nueva (>= 4.7).

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence

import cv2
import numpy as np

DICCIONARIOS = {'tag36h11': ('DICT_APRILTAG_36h11', 6)}  # familia -> (constante de OpenCV, bits por lado)
CELDA_PX = 10  # píxeles por celda al enderezar el tag para leer sus bits


# No hay aruco o la familia no está en este OpenCV
class ErrorAruco(RuntimeError):
    pass


# Una detección con los mismos campos que pupil_apriltags.Detection
@dataclass
class Deteccion:
    tag_id: int
    center: np.ndarray
    corners: np.ndarray
    decision_margin: float
    hamming: int
    pose_R: Optional[np.ndarray] = None
    pose_t: Optional[np.ndarray] = None
    pose_err: Optional[float] = None
    tag_family: bytes = b'tag36h11'


# Comprueba que este OpenCV tiene aruco con la familia pedida; devuelve un texto para el diagnóstico
def disponible(familia: str = 'tag36h11') -> str:
    if not hasattr(cv2, 'aruco'):
        raise ErrorAruco(f'este OpenCV ({cv2.__version__}) no trae el módulo aruco')
    if familia not in DICCIONARIOS or not hasattr(cv2.aruco, DICCIONARIOS[familia][0]):
        raise ErrorAruco(f'este OpenCV ({cv2.__version__}) no trae el diccionario {familia}')
    api = 'nueva' if hasattr(cv2.aruco, 'ArucoDetector') else 'vieja'
    return f'OpenCV {cv2.__version__}, aruco con {familia} (API {api})'


# Imagen ideal del tag (celdas de 1 px, con el borde negro): 0 negro, 255 blanco
def _imagen_ideal(diccionario, tag_id: int, celdas: int) -> np.ndarray:
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(diccionario, tag_id, celdas)
    return cv2.aruco.drawMarker(diccionario, tag_id, celdas)


# Pose por IPPE con las esquinas en el orden de pupil_apriltags; devuelve (R, t, error en el espacio del objeto)
def estimar_pose(esquinas: np.ndarray, params: Sequence[float], tamano_m: float):
    fx, fy, cx, cy = (float(v) for v in params)
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    m = tamano_m / 2
    # SOLVEPNP_IPPE_SQUARE pide este orden de puntos. Con las esquinas de pupil reordenadas (abajo-izq, abajo-der,
    # arriba-der, arriba-izq) el marco sale con x a la derecha e y hacia abajo; OpenCV 4.5 da una pose mala si se le
    # pasan en otro orden (comprobado con OpenCV 4.5.4, el de Ubuntu 22.04).
    objeto = np.array([[-m, m, 0], [m, m, 0], [m, -m, 0], [-m, -m, 0]], np.float64)
    ordenadas = np.asarray(esquinas, np.float64)[[2, 3, 0, 1]]
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(objeto, ordenadas.reshape(4, 1, 2), K, None,
                                             flags=cv2.SOLVEPNP_IPPE_SQUARE)
    mejor = None
    for i in range(int(n)):
        R, _ = cv2.Rodrigues(rvecs[i])
        t = np.asarray(tvecs[i], np.float64).reshape(3)
        if t[2] <= 0:
            continue
        err = error_objeto(objeto, R, t, ordenadas, K)
        if mejor is None or err < mejor[2]:
            mejor = (R, t, err)
    if mejor is None:
        return None, None, None
    R, t, err = mejor
    # el marco de pupil_apriltags es este mismo girado 180° alrededor de z (comprobado contra pupil)
    return R @ np.diag([-1.0, -1.0, 1.0]), t.reshape(3, 1), err


# Error en el espacio del objeto (como AprilTag): suma de las distancias^2 de cada esquina 3D a su rayo de visión
def error_objeto(objeto: np.ndarray, R: np.ndarray, t: np.ndarray, esquinas: np.ndarray, K: np.ndarray) -> float:
    Kinv = np.linalg.inv(K)
    total = 0.0
    for X, (u, v) in zip(objeto, np.asarray(esquinas, np.float64)):
        p = R @ X + t
        rayo = Kinv @ np.array([u, v, 1.0])
        F = np.outer(rayo, rayo) / float(rayo @ rayo)
        d = (np.eye(3) - F) @ p
        total += float(d @ d)
    return total


# Centro del tag como AprilTag: cruce de las diagonales (no el promedio de las esquinas, que se sesga en perspectiva)
def centro(esquinas: np.ndarray) -> np.ndarray:
    a, b, c, d = np.asarray(esquinas, np.float64)
    l1 = np.cross(np.append(a, 1.0), np.append(c, 1.0))
    l2 = np.cross(np.append(b, 1.0), np.append(d, 1.0))
    x = np.cross(l1, l2)
    return x[:2] / x[2] if abs(x[2]) > 1e-12 else esquinas.mean(axis=0)


# Detector con la interfaz de pupil_apriltags.Detector
class DetectorAruco:

    # Crea el diccionario y los parámetros del detector
    def __init__(self, families: str = 'tag36h11', nthreads: int = 1, quad_decimate: float = 1.0, **_ignorados):
        familia = families.split()[0] if isinstance(families, str) else str(families)
        disponible(familia)
        constante, self.bits = DICCIONARIOS[familia]
        self.familia = familia
        self.diccionario = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, constante))
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            p = cv2.aruco.DetectorParameters_create()
        else:
            p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        # con el valor por defecto (3) se perdía el borde exterior de un tag cerca del borde de una imagen corregida
        # (sin distorsión) y no se detectaba nada; con 0 se detecta con las esquinas correctas (prueba en tests/vision)
        p.minDistanceToBorder = 0
        self.parametros = p
        self._detector = cv2.aruco.ArucoDetector(self.diccionario, p) if hasattr(cv2.aruco, 'ArucoDetector') else None
        self._ideales = {}

    # Esquinas (orden de aruco: arriba-izq, arriba-der, abajo-der, abajo-izq) e ids
    def _detectar(self, gris: np.ndarray):
        if self._detector is not None:
            esquinas, ids, _ = self._detector.detectMarkers(gris)
        else:
            esquinas, ids, _ = cv2.aruco.detectMarkers(gris, self.diccionario, parameters=self.parametros)
        if ids is None:
            return []
        return [(int(i), np.asarray(c, np.float64).reshape(4, 2)) for i, c in zip(np.asarray(ids).reshape(-1), esquinas)]

    # Bits ideales del tag (True = blanco), celdas interiores
    def _bits_ideales(self, tag_id: int) -> np.ndarray:
        if tag_id not in self._ideales:
            celdas = self.bits + 2
            self._ideales[tag_id] = _imagen_ideal(self.diccionario, tag_id, celdas)[1:-1, 1:-1] > 127
        return self._ideales[tag_id]

    # Lee las celdas del tag enderezado: margen de decisión y distancia Hamming al código ideal
    def calidad(self, gris: np.ndarray, esquinas_aruco: np.ndarray, tag_id: int):
        celdas = self.bits + 2
        lado = celdas * CELDA_PX
        destino = np.array([[0, 0], [lado, 0], [lado, lado], [0, lado]], np.float32)
        H = cv2.getPerspectiveTransform(esquinas_aruco.astype(np.float32), destino)
        plano = cv2.warpPerspective(gris, H, (lado, lado), flags=cv2.INTER_LINEAR).astype(np.float64)
        q = CELDA_PX // 4  # se lee el centro de cada celda, lejos de los bordes
        medias = np.array([[plano[f * CELDA_PX + q:(f + 1) * CELDA_PX - q, c * CELDA_PX + q:(c + 1) * CELDA_PX - q].mean()
                            for c in range(celdas)] for f in range(celdas)])
        interior = medias[1:-1, 1:-1]
        ideal = self._bits_ideales(tag_id)
        negro = np.concatenate([medias[0, :], medias[-1, :], medias[1:-1, 0], medias[1:-1, -1], interior[~ideal]])
        blanco = interior[ideal]
        if blanco.size == 0 or negro.size == 0:
            return 0.0, int(ideal.size)
        umbral = (negro.mean() + blanco.mean()) / 2
        margen = max(0.0, min(float((blanco - umbral).mean()), float((umbral - negro).mean())))
        hamming = int(np.count_nonzero((interior > umbral) != ideal))
        return margen, hamming

    # Misma firma que pupil_apriltags.Detector.detect
    def detect(self, img: np.ndarray, estimate_tag_pose: bool = False, camera_params=None,
               tag_size: Optional[float] = None) -> List[Deteccion]:
        gris = np.ascontiguousarray(img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), dtype=np.uint8)
        if estimate_tag_pose and (camera_params is None or tag_size is None):
            raise ValueError('para estimar la pose hacen falta camera_params y tag_size')
        salida = []
        for tag_id, c in self._detectar(gris):
            margen, hamming = self.calidad(gris, c, tag_id)
            esquinas = c[[1, 0, 3, 2]]  # al orden de pupil_apriltags (comprobado contra pupil con imágenes sintéticas)
            d = Deteccion(tag_id=tag_id, center=centro(esquinas), corners=esquinas,
                          decision_margin=margen, hamming=hamming, tag_family=self.familia.encode())
            if estimate_tag_pose:
                d.pose_R, d.pose_t, d.pose_err = estimar_pose(esquinas, camera_params, float(tag_size))
            salida.append(d)
        return salida
