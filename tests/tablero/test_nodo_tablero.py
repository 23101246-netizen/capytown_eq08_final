# Nodo ROS 2 del tablero contra un rclpy sustituto (sin ROS ni robot).

import importlib
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'tests' / 'carrito'))
import ros_falso as rf
from carrito.granprix_carrito.eventos_mision import RegistroEventos
from ros_falso import Mensaje, Node, Ns

nt = None  # módulo del nodo (se carga en setUpModule)


def setUpModule():
    global nt
    rf.instalar()
    nt = importlib.import_module('tablero.nodo_tablero')


def tearDownModule():
    rf.desinstalar('tablero.nodo_tablero')


# Odometry de prueba
def odom(v, w):
    return Ns(twist=Ns(twist=Ns(linear=Ns(x=v), angular=Ns(z=w))))


class TestNodoTablero(unittest.TestCase):
    # Crea el nodo con un eventos.jsonl donde la tanda ya empezó
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.ruta = os.path.join(self.dir.name, 'eventos.jsonl')
        r = RegistroEventos(lambda: 1.7e9, self.ruta)
        r.registrar('inicio', 'ESPERA', 1, 1)
        r.registrar('estado', 'NAVEGANDO', 1, 1, datos={'de': 'SALIENDO'})
        r.cerrar()
        Node.sobrescribe = {'eventos_path': self.ruta, 'cmd_topic': '/cmd_eq08'}
        self.n = nt._clase_nodo()()
        self.t = self.n.tablero

    def tearDown(self):
        Node.sobrescribe = {}
        self.dir.cleanup()

    # Verifica: sin eventos_path no arranca
    def test_falta_eventos_path(self):
        Node.sobrescribe = {}
        with self.assertRaises(ValueError):
            nt._clase_nodo()()

    # Verifica: las entradas llegan al tablero
    def test_entradas(self):
        n = self.n
        n.callback('/odom')(odom(0.12, -0.3))
        n.callback('/granprix/turno')(Mensaje(json.dumps({'autorizado': True})))
        n.callback('/granprix/bandera')(Mensaje(json.dumps({'bandera': 'roja'})))
        n.callback('/granprix/enlace')(Mensaje(True))
        n.callback('/granprix/estacion_estado')(Mensaje(json.dumps({'estacion': 3, 'estado': 'CAMBIANDO'})))
        n.callback('/granprix/turno')(Mensaje('basura'))  # se ignora
        n._on_bateria(Ns(data=81))
        p = self.t.paquete()
        self.assertEqual((p['telemetria']['v'], p['telemetria']['w']), (0.12, -0.3))
        self.assertAlmostEqual(p['telemetria']['bateria'], 8.1)
        self.assertEqual((p['banderas']['turno'], p['banderas']['bandera_rc'], p['banderas']['enlace']), (True, 'roja', True))
        self.assertEqual(p['banderas']['bandera'], 'roja')
        self.assertEqual(p['estaciones'][2]['estado'], 'intercambiando')

    # Verifica: el E-stop publica ceros al instante, llama a parar y se publica como intervención web
    def test_estop(self):
        n = self.n
        cmd = n.publicador('/cmd_eq08')
        ok, _ = self.t.orden('estop')
        self.assertTrue(ok)
        self.assertEqual(len(cmd.enviados), 1)
        ev = json.loads(n.publicador('/granprix/evento').enviados[-1].data)
        self.assertEqual((ev['tipo'], ev['subtipo'], ev['equipo'], ev['declarada']), ('intervencion', 'web', 8, True))
        n._tick()
        self.assertEqual(len(n.clientes['parar'].llamadas), 1)
        self.assertEqual(json.loads(n.publicador('/granprix/orden').enviados[-1].data)['orden'], 'estop')
        self.assertGreater(len(cmd.enviados), 1)  # sigue mandando ceros

    # Verifica: si maquina_pit no está, la orden se rechaza y no cuenta
    def test_mision_no_responde(self):
        self.n.clientes['reiniciar_vuelta'].disponible = False
        ok, msg = self.t.orden('reiniciar_vuelta')
        self.assertFalse(ok)
        self.assertIn('no responde', msg)
        self.assertEqual(self.t.paquete()['intervenciones']['contador'], 0)

    # Verifica: un rechazo de maquina_pit aparece como aviso
    def test_rechazo_se_avisa(self):
        self.t.orden('reset_carrito')
        self.n._tick()
        f = self.n.clientes['reset_carrito'].llamadas[0]
        f.listo, f.valor = True, Ns(success=False, message='')
        self.n._tick()
        self.assertIn('rechazó', self.t.paquete()['avisos'][-1]['texto'])

    # Verifica: número de la batería en varios tipos de mensaje
    def test_numero_bateria(self):
        self.assertEqual(nt.numero_bateria(Ns(data=75)), 75.0)
        self.assertEqual(nt.numero_bateria(Ns(voltage=7.6)), 7.6)
        self.assertIsNone(nt.numero_bateria(Ns(otra=1)))
        self.assertIsNone(nt.numero_bateria(Ns(data=True)))

    # Verifica: la imagen se convierte a JPEG solo si alguien mira el video
    def test_video(self):
        try:
            import cv2  # noqa: F401
            import numpy  # noqa: F401
        except ImportError:
            self.skipTest('sin OpenCV')
        img = Ns(height=4, width=6, encoding='bgr8', step=18, data=bytes(4 * 18))
        self.n.callback('/camera/image_raw')(img)
        self.n._tick()
        self.assertIsNone(self.t.ultimo_cuadro()[0])
        self.t.clientes_video = 1
        self.n._tick()
        jpeg, _ = self.t.ultimo_cuadro()
        self.assertTrue(jpeg.startswith(b'\xff\xd8'))
        self.assertIsNone(nt.imagen_a_jpeg(2, 2, 'yuv422', 4, bytes(8)))


if __name__ == '__main__':
    unittest.main()
