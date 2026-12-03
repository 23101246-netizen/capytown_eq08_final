# Detector de respaldo con cv2.aruco (vision/detector_aruco.py): mismas detecciones y poses que pupil-apriltags
# en imágenes sintéticas, y vision/herramienta.py lo elige solo cuando falta pupil-apriltags.

import math
import os
import sys
import unittest
from pathlib import Path
from unittest import mock

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
try:
    import cv2
    import numpy as np
    if hasattr(cv2, 'aruco') and not hasattr(cv2.aruco, 'generateImageMarker'):
        # OpenCV < 4.7 (Ubuntu 22.04): el render sintético del docente usa el nombre nuevo; solo para estas pruebas
        cv2.aruco.generateImageMarker = cv2.aruco.drawMarker
    from simulacion import apriltag_sintetico as s
    from vision import detector_aruco as da
    from vision import herramienta as hv
    da.disponible()
    HAY = True
except Exception as e:
    HAY, MOTIVO = False, repr(e)

try:
    import pupil_apriltags  # noqa: F401  (solo para comparar)
    HAY_PUPIL = HAY
except Exception:
    HAY_PUPIL = False

ANCHO, ALTO, FOV = 640, 480, 60.0  # cámara sintética
VISTAS = [  # (giro en y en grados, x, z) a distancias del dock
    (0.0, 0.0, 0.28), (20.0, 0.03, 0.28), (-30.0, -0.04, 0.36), (45.0, 0.02, 0.22), (-10.0, 0.05, 0.20),
]


# Imagen sintética de un tag con pose conocida
def escena(tag_id=2, giro=0.0, x=0.0, z=0.28, ruido=3.0, blur=0.8, semilla=0):
    return s.renderizar(tag_id, s.rot_y(giro), (x, 0.0, z), ANCHO, ALTO, FOV, desenfoque_px=blur, ruido=ruido,
                        semilla=semilla)


def params():
    return s.parametros_camara(ANCHO, ALTO, FOV)


# Pruebas del detector solo
@unittest.skipUnless(HAY, 'OpenCV sin aruco o sin tag36h11')
class TestDetectorAruco(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.det = da.DetectorAruco('tag36h11')

    # Verifica: lee los ids de las cuatro estaciones sin errores de bits y con buen margen
    def test_lee_los_ids_de_las_estaciones(self):
        for tag_id in (1, 2, 3, 4, 100, 586):
            dets = self.det.detect(escena(tag_id))
            self.assertEqual([d.tag_id for d in dets], [tag_id])
            self.assertEqual(dets[0].hamming, 0)
            self.assertGreater(dets[0].decision_margin, 30.0)  # el umbral por defecto de vision/medicion.py

    # Verifica: la pose coincide con la verdad del render (lo que pide el acople: ≤ 1 cm y ≤ 2°)
    def test_la_pose_coincide_con_la_verdad(self):
        for giro, x, z in VISTAS:
            d = s.ht.detectar_en(self.det, escena(2, giro, x, z), params(), s.TAMANO_M)[0]['pose']
            self.assertAlmostEqual(d['z'], z, delta=0.005, msg=(giro, x, z))
            self.assertAlmostEqual(d['x'], x, delta=0.003, msg=(giro, x, z))
            self.assertAlmostEqual(d['dth'], giro, delta=1.5, msg=(giro, x, z))

    # Verifica: el error de pose es el del espacio del objeto (casi cero con esquinas exactas)
    def test_error_de_pose_pequeno(self):
        dets = self.det.detect(escena(2, 20.0, 0.03, 0.28, ruido=0.0, blur=0.0), True, params(), s.TAMANO_M)
        self.assertLess(dets[0].pose_err, 1e-6)
        self.assertGreater(float(np.asarray(dets[0].pose_t).reshape(3)[2]), 0)

    # Verifica: imagen sin tag y en color
    def test_sin_tag_y_en_color(self):
        self.assertEqual(self.det.detect(np.full((ALTO, ANCHO), 200, np.uint8)), [])
        color = np.dstack([escena(3)] * 3)
        self.assertEqual([d.tag_id for d in self.det.detect(color)], [3])

    # Verifica: pedir pose sin intrínsecos es un error claro
    def test_pose_sin_parametros(self):
        with self.assertRaises(ValueError):
            self.det.detect(escena(2), True, None, None)

    # Verifica: la herramienta del docente lo acepta tal cual (detectar_en)
    def test_formato_de_la_herramienta_del_docente(self):
        d = s.ht.detectar_en(self.det, escena(4), params(), s.TAMANO_M)[0]
        self.assertEqual(set(d), {'id', 'centro', 'esquinas', 'margen', 'hamming', 'pose'})
        self.assertEqual(len(d['esquinas']), 4)
        self.assertEqual(set(d['pose']), {'x', 'y', 'z', 'dth', 'error'})


# Comparación directa con pupil-apriltags (donde está instalado)
@unittest.skipUnless(HAY_PUPIL, 'pupil-apriltags no instalado: no se puede comparar')
class TestIgualQuePupil(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.aruco = da.DetectorAruco('tag36h11')
        cls.pupil = s.ht.crear_detector('tag36h11')

    # Verifica: mismas esquinas (en el mismo orden), centro y pose
    def test_mismas_esquinas_y_pose(self):
        for i, (giro, x, z) in enumerate(VISTAS):
            img = escena(2, giro, x, z, semilla=i)
            a = self.aruco.detect(img, True, params(), s.TAMANO_M)[0]
            p = self.pupil.detect(img, True, params(), s.TAMANO_M)[0]
            self.assertEqual(a.tag_id, p.tag_id)
            # pupil tiene un desfase conocido de ~0.5 px; se acepta hasta 1 px
            self.assertLess(np.abs(np.asarray(a.corners) - np.asarray(p.corners)).max(), 1.0, (giro, x, z))
            self.assertLess(np.abs(np.asarray(a.center) - np.asarray(p.center)).max(), 1.0, (giro, x, z))
            self.assertLess(np.abs(np.asarray(a.pose_R) - np.asarray(p.pose_R)).max(), 0.05, (giro, x, z))
            self.assertLess(np.abs(np.asarray(a.pose_t) - np.asarray(p.pose_t)).max(), 0.005, (giro, x, z))
            self.assertAlmostEqual(a.decision_margin, p.decision_margin, delta=30.0)


# Elección del detector en vision/herramienta.py
@unittest.skipUnless(HAY, 'OpenCV sin aruco o sin tag36h11')
class TestEleccion(unittest.TestCase):
    def setUp(self):
        self._antes = (hv._DETECTOR, hv.NOMBRE_DETECTOR)
        hv._DETECTOR, hv.NOMBRE_DETECTOR = None, None

    def tearDown(self):
        hv._DETECTOR, hv.NOMBRE_DETECTOR = self._antes

    def _sin_pupil(self):
        return mock.patch.object(hv.ht, 'crear_detector', side_effect=ImportError('sin pupil_apriltags'))

    # Verifica: sin pupil-apriltags usa el respaldo y avisa
    def test_sin_pupil_usa_aruco(self):
        with self._sin_pupil(), mock.patch.dict(os.environ, {hv.VARIABLE_DETECTOR: ''}), \
                mock.patch('sys.stderr') as err:
            d = hv.detector()
        self.assertIsInstance(d, da.DetectorAruco)
        self.assertEqual(hv.NOMBRE_DETECTOR, 'opencv-aruco')
        self.assertTrue(err.write.called)
        self.assertIs(hv.detector(), d)  # uno solo por proceso

    # Verifica: con la variable en pupil no hay respaldo silencioso
    def test_pupil_obligatorio(self):
        with self._sin_pupil(), mock.patch.dict(os.environ, {hv.VARIABLE_DETECTOR: 'pupil'}):
            with self.assertRaises(ImportError):
                hv.detector()

    # Verifica: con la variable en aruco se usa el respaldo aunque pupil esté
    def test_aruco_forzado(self):
        with mock.patch.dict(os.environ, {hv.VARIABLE_DETECTOR: 'aruco'}), mock.patch('sys.stderr'):
            self.assertIsInstance(hv.detector(), da.DetectorAruco)

    # Verifica: un valor raro de la variable es un error
    def test_valor_invalido(self):
        with mock.patch.dict(os.environ, {hv.VARIABLE_DETECTOR: 'otro'}):
            with self.assertRaises(ValueError):
                hv.detector()

    # Verifica: pose_tag de la herramienta funciona con el respaldo
    def test_pose_tag_con_respaldo(self):
        with self._sin_pupil(), mock.patch('sys.stderr'):
            d = hv.pose_tag(escena(1, 10.0, 0.0, 0.28), params(), s.TAMANO_M, tag_id=1)
        self.assertIsNotNone(d)
        self.assertAlmostEqual(d['pose']['z'], 0.28, delta=0.005)
        self.assertAlmostEqual(d['pose']['dth'], 10.0, delta=1.5)


if __name__ == '__main__':
    unittest.main()
