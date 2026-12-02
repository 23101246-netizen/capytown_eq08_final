# Brazo de LABORATORIO: cumple el puerto BrazoJetCobot de estacion/src/app_equipo/puerto.py usando pymycobot.
#
# Solo sirve para probar la estrategia y medir tiempos en el laboratorio mientras el curso no publique su
# adaptador oficial (adaptadores/brazo_jetcobot.py del supervisor_estacion). NO es parte de app_equipo y no se
# despliega en la carrera: en la carrera el brazo lo entrega el supervisor del curso.
#
# La lógica de la pinza (valores 100 y 14, espera con is_gripper_moving y clasificación agarrado/vacia/error)
# viene de PinzaMyCobot de Harold855 (El-Gran-Reto-de-JetCobot---Grupo-8, src/jetcobot/pick_and_place.py),
# que a su vez usa la heurística del Nivel 5 del Reto 1. Hay que volver a calibrarla con los cubos de 25 mm.

import math
import time

PINZA_ABIERTA = 100  # valor de get_gripper_value con la pinza abierta (Reto 1)
PINZA_CERRADA = 14  # valor con la pinza cerrada del todo, sin pieza (Reto 1)
TOLERANCIA_PINZA = 5  # margen para decidir abierta, vacía o con pieza
VEL_PINZA = 50  # velocidad de la pinza (0 a 100)
TIMEOUT_PINZA_S = 4.0  # tiempo máximo esperando a la pinza
ESPERA_INICIO_PINZA_S = 0.2  # el firmware tarda en marcar is_gripper_moving


# True si es una lista de 6 números finitos
def pose_valida(valores):
    return (isinstance(valores, (list, tuple)) and len(valores) == 6 and
            all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in valores))


# Distancia en mm entre las posiciones x, y, z de dos poses
def distancia_mm(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


# Abre la conexión real con el brazo (solo en la Jetson)
def conectar(puerto, baudios):
    try:
        from pymycobot.mycobot import MyCobot
    except ImportError:
        from pymycobot import MyCobot  # versiones nuevas de pymycobot
    return MyCobot(puerto, baudios)


# Brazo de laboratorio sobre un objeto MyCobot (o uno falso en las pruebas)
class BrazoLaboratorio:
    # mc: objeto MyCobot; velocidad: 1 a 100; modo: 0 angular, 1 lineal (send_coords)
    def __init__(self, mc, velocidad=30, modo=0, tol_mm=5.0, timeout_mov_s=10.0, periodo_s=0.02,
                 reloj=time.monotonic, dormir=time.sleep):
        if not 1 <= velocidad <= 100:
            raise ValueError('velocidad debe estar entre 1 y 100')
        if modo not in (0, 1):
            raise ValueError('modo debe ser 0 (angular) o 1 (lineal)')
        self.mc, self.velocidad, self.modo = mc, velocidad, modo
        self.tol_mm, self.timeout_mov_s, self.periodo_s = tol_mm, timeout_mov_s, periodo_s
        self._reloj, self._dormir = reloj, dormir
        self.ultimo_mov_s = None  # duración del último movimiento (s), para medir

    # Mueve a una pose; True solo si get_coords confirma que llegó (x, y, z dentro de tol_mm)
    def mover_coords(self, pose):
        if not pose_valida(pose):
            return False
        t0 = self._reloj()
        self.ultimo_mov_s = None
        self.mc.send_coords([float(v) for v in pose], self.velocidad, self.modo)
        while self._reloj() - t0 <= self.timeout_mov_s:
            actual = self.mc.get_coords()
            if pose_valida(actual) and distancia_mm(actual, pose) <= self.tol_mm:
                self.ultimo_mov_s = self._reloj() - t0
                return True
            self._dormir(self.periodo_s)
        return False

    # Espera a que la pinza termine; False si no responde o se pasa del tiempo
    def _esperar_pinza(self):
        t0 = self._reloj()
        self._dormir(ESPERA_INICIO_PINZA_S)
        while self._reloj() - t0 <= TIMEOUT_PINZA_S:
            estado = self.mc.is_gripper_moving()
            if estado == 0:
                return True
            if estado != 1:
                return False
            self._dormir(0.05)
        return False

    # Valor de la pinza (0 a 100) o None si la lectura no sirve
    def _leer_pinza(self):
        v = self.mc.get_gripper_value()
        if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and 0 <= v <= 100:
            return v
        return None

    # Abre la pinza; True si quedó abierta
    def abrir_pinza(self):
        self.mc.set_gripper_value(PINZA_ABIERTA, VEL_PINZA)
        if not self._esperar_pinza():
            return False
        v = self._leer_pinza()
        return v is not None and abs(v - PINZA_ABIERTA) <= TOLERANCIA_PINZA

    # Cierra la pinza: 'agarrado', 'vacia' (cerró del todo, sin pieza) o 'error'
    def cerrar_pinza(self):
        self.mc.set_gripper_value(PINZA_CERRADA, VEL_PINZA)
        if not self._esperar_pinza():
            return 'error'
        v = self._leer_pinza()
        if v is None or v >= PINZA_ABIERTA - TOLERANCIA_PINZA:
            return 'error'
        if v <= PINZA_CERRADA + TOLERANCIA_PINZA:
            return 'vacia'
        return 'agarrado'

    # Suelta el torque de todos los servos (el brazo queda libre para moverlo a mano)
    def soltar_torque(self):
        self.mc.release_all_servos()
