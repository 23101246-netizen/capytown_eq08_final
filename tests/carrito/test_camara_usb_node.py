# Pruebas de camara_usb_node (solo las funciones puras: sin cámara ni ROS).

import sys
import unittest
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))

from carrito.nodos import camara_usb_node as cu

try:
    import numpy as np
    HAY = True
except Exception:
    HAY = False


class TestFuente(unittest.TestCase):
    # Un número es un índice; lo demás, una ruta
    def test_indice_y_ruta(self):
        self.assertEqual(cu.fuente('0'), 0)
        self.assertEqual(cu.fuente(' 2 '), 2)
        self.assertEqual(cu.fuente('/dev/video0'), '/dev/video0')

    # Vacío es un error
    def test_vacio(self):
        with self.assertRaises(ValueError):
            cu.fuente('  ')


@unittest.skipUnless(HAY, 'numpy no disponible')
class TestCamposImagen(unittest.TestCase):
    # Un cuadro BGR da bgr8 con step = ancho * 3
    def test_bgr(self):
        img = np.zeros((480, 640, 3), np.uint8)
        img[0, 0] = (1, 2, 3)
        c = cu.campos_imagen(img)
        self.assertEqual((c['height'], c['width'], c['encoding'], c['step']), (480, 640, 'bgr8', 1920))
        self.assertEqual(len(c['data']), 480 * 1920)
        self.assertEqual(c['data'][:3], bytes((1, 2, 3)))

    # Un cuadro gris da mono8
    def test_gris(self):
        c = cu.campos_imagen(np.zeros((10, 20), np.uint8))
        self.assertEqual((c['encoding'], c['step'], len(c['data'])), ('mono8', 20, 200))

    # Un recorte no contiguo se copia bien
    def test_no_contiguo(self):
        img = np.arange(4 * 6 * 3, dtype=np.uint8).reshape(4, 6, 3)[:, ::2]
        c = cu.campos_imagen(img)
        self.assertEqual(c['data'], np.ascontiguousarray(img).tobytes())

    # Se rechaza lo que el nodo de la cámara no sabría leer
    def test_rechazos(self):
        for malo in (None, np.zeros((4, 4, 4), np.uint8), np.zeros((4, 4, 3), np.float32), np.zeros(5, np.uint8)):
            with self.assertRaises(ValueError):
                cu.campos_imagen(malo)

    # El resultado lo lee imagen_a_gris del nodo AprilTag (la cadena real cámara -> detector)
    def test_compatible_con_nodo_apriltag(self):
        try:
            from carrito.nodos.camara_apriltag_node import imagen_a_gris
            import cv2  # noqa: F401
        except Exception:
            self.skipTest('OpenCV no disponible')
        img = np.random.default_rng(1).integers(0, 255, (48, 64, 3), dtype=np.uint8)
        c = cu.campos_imagen(img)
        gris = imagen_a_gris(c['height'], c['width'], c['encoding'], c['step'], c['data'])
        self.assertEqual(gris.shape, (48, 64))


if __name__ == '__main__':
    unittest.main()
