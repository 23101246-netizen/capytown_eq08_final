#!/usr/bin/env python3
# Cuadrado supervisado de 2 x 2 m con el ROSCar, para probar en el laboratorio cómo avanza y gira el robot.
#
# Dos modos:
#   cerrado (por defecto)  corrige con /odom: en las rectas sigue una línea virtual entre las esquinas ideales del
#                          cuadrado y en los giros lleva el rumbo al ángulo pedido con un PID. Es la idea del RC-1
#                          (ganancias del ROSCar 4 de ese reto), escrita de nuevo para este repositorio.
#   abierto                avanza y gira por tiempo, corregido con las escalas cd y ca (como el ejecutor del carrito).
#
# Las esquinas y los rumbos se calculan una vez desde la pose inicial: el error de un lado no se arrastra al siguiente
# según /odom. Lo que /odom no ve (patinaje en las esquinas) se mide con cinta al final.
#
# Seguridad: límites del reto (0.20 m/s y 0.80 rad/s), pide escribir MOVER, cuenta atrás, frena si /odom se calla
# y publica ceros al terminar o con Ctrl+C. Siempre alguien con la mano en el interruptor del robot.

import argparse
import csv
import math
import signal
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

V_MAX_RETO, W_MAX_RETO = 0.20, 0.80  # límites del reto (m/s, rad/s)


# Ángulo en (-pi, pi]
def envolver(a):
    return math.atan2(math.sin(a), math.cos(a))


# Limita v entre lo y hi
def limitar(v, lo, hi):
    return max(lo, min(hi, v))


# Parámetros del cuadrado; los de control son los del ROSCar 4 en el RC-1 (giro probado; recta y cuadrado analizados)
@dataclass
class Parametros:
    modo: str = 'cerrado'      # cerrado | abierto
    lado_m: float = 2.0        # largo de cada lado (0 = solo giros en el sitio, para medir escala_giro)
    lados: int = 4             # lados (y giros) del recorrido
    sentido: int = 1           # +1 gira a la izquierda (antihorario), -1 a la derecha
    v: float = 0.10            # m/s en las rectas
    w_giro: float = 0.50       # rad/s de los giros en lazo abierto
    w_max: float = 0.80        # rad/s, tope del control
    # Recta: error lateral d (m), positivo si el robot está a la izquierda de la línea
    kp: float = 1.0            # 3-dic en el ROSCar 4: con kp 3 / kd 8 (RC-1) el rumbo oscilaba ±10° y crecía,
    ki: float = 0.1            # porque el robot reacciona con ~1 s de retardo. kp 1 / kd 4 lo amortigua; ki 0.1 quita la deriva propia hacia la izquierda
    kd: float = 4.0            # actúa sobre d' = v·sin(error de rumbo)
    # Giro: error de rumbo (rad)
    kp_yaw: float = 1.0        # RC-1: con 10 el robot real oscilaba ±15-20°
    ki_yaw: float = 0.2        # RC-1: sin integral el giro quedaba 1-2° corto y a veces se pegaba
    kd_yaw: float = 0.6
    i_lim: float = 0.5         # anti-windup
    w_min: float = 0.07        # rad/s mínimos fuera de tolerancia: por debajo los motores no mueven el robot
    tol_yaw_deg: float = 2.0   # giro terminado dentro de esta tolerancia...
    asentar_s: float = 0.3     # ...durante este tiempo
    t_max_giro_s: float = 12.0  # si un giro tarda más...
    tol_tarde_deg: float = 5.0  # ...se acepta solo si está dentro de esto; si no, se aborta
    frenado_m: float = 0.15    # en los últimos metros baja la velocidad
    v_min: float = 0.04        # velocidad mínima al frenar
    pausa_s: float = 0.5       # ceros entre tramos (/odom llega con retardo)
    linea: str = 'inicio'      # inicio: cada lado parte de donde quedó el robot (como el nodo del RC-1)
                               # ideal: cada lado pasa por la esquina ideal (corrige con una curva en S al empezar)
    w_lat_max: float = 0.25    # rad/s, tope de la corrección lateral (evita la S fuerte si arranca desplazado)
    anticipo_m: float = 0.01   # termina el lado un poco antes: /odom llega con retardo y el robot se pasa
    escala_giro: float = 1.0   # giro real / giro según /odom en las esquinas (> 1 si el robot gira de más y
                               # se mete hacia el centro). Se mide con el transportador; 1.0 = sin corrección
    cd: float = 1.0            # escala de distancia real/comandada (lazo abierto)
    ca: float = 1.0            # escala de giro real/comandado (lazo abierto)

    # Comprueba que los valores tienen sentido y respetan el reto
    def validar(self):
        if self.modo not in ('cerrado', 'abierto'):
            raise ValueError('modo debe ser cerrado o abierto')
        if self.sentido not in (1, -1):
            raise ValueError('sentido debe ser 1 (izquierda) o -1 (derecha)')
        if not 0 <= self.lado_m <= 3.0:
            raise ValueError('lado_m debe estar entre 0 y 3 m')
        if not 1 <= self.lados <= 8:
            raise ValueError('lados debe estar entre 1 y 8')
        if not 0 < self.v <= V_MAX_RETO or not 0 < self.v_min <= self.v:
            raise ValueError(f'v debe estar en (0, {V_MAX_RETO}] m/s y v_min en (0, v]')
        if not 0 < self.w_max <= W_MAX_RETO or not 0 < self.w_giro <= self.w_max or not 0 <= self.w_min < self.w_max:
            raise ValueError(f'w_max debe estar en (0, {W_MAX_RETO}] rad/s, w_giro en (0, w_max] y w_min en [0, w_max)')
        if not (0.5 <= self.cd <= 1.5 and 0.5 <= self.ca <= 1.5):
            raise ValueError('cd y ca deben estar entre 0.5 y 1.5')
        if self.linea not in ('inicio', 'ideal'):
            raise ValueError('linea debe ser inicio o ideal')
        if not 0.8 <= self.escala_giro <= 1.2:
            raise ValueError('escala_giro debe estar entre 0.8 y 1.2')
        if not 0.5 <= self.tol_yaw_deg <= 10.0:
            raise ValueError('tol_yaw_deg debe estar entre 0.5 y 10 grados')
        if not 0 < self.w_lat_max <= self.w_max or not 0 <= self.anticipo_m <= 0.05:
            raise ValueError('w_lat_max debe estar en (0, w_max] y anticipo_m entre 0 y 0.05 m')
        for n in ('kp', 'ki', 'kd', 'kp_yaw', 'ki_yaw', 'kd_yaw', 'i_lim', 'frenado_m', 'pausa_s', 'asentar_s'):
            v = getattr(self, n)
            if not math.isfinite(v) or v < 0:
                raise ValueError(f'{n} debe ser un número >= 0')
        return self


# Lo que pasó en un paso de control
@dataclass
class Info:
    estado: str
    lado: int
    e_lat: float = 0.0  # m
    e_yaw: float = 0.0  # rad


# Máquina ESPERA -> AVANZA -> PAUSA -> GIRA -> PAUSA -> ... -> FIN (o ABORTADO)
class Cuadrado:
    # Recibe los parámetros ya validados
    def __init__(self, p):
        self.p = p.validar()
        self.estado, self.lado, self.t, self.t_estado = 'ESPERA', 0, 0.0, 0.0
        self.inicio = None  # pose inicial (x, y, yaw)
        self.esquinas, self.rumbos = [], []
        self.i_lat = self.i_yaw = 0.0
        self.dentro_s = 0.0
        self.siguiente = None  # estado tras la pausa
        self.motivo = ''
        self.giros_tarde = 0
        self.origen = None  # (x, y) donde empezó el lado actual

    # True al terminar (bien o mal)
    @property
    def terminado(self):
        return self.estado in ('FIN', 'ABORTADO')

    # Fija la pose inicial y calcula esquinas y rumbos ideales
    def _empezar(self, x, y, yaw):
        p = self.p
        self.inicio = (x, y, yaw)
        paso_giro = p.sentido * (math.pi / 2) / p.escala_giro  # lo que /odom debe girar para 90° reales
        self.rumbos = [envolver(yaw + i * paso_giro) for i in range(p.lados + 1)]
        self.esquinas = [(x, y)]
        for i in range(p.lados):
            cx, cy = self.esquinas[-1]
            self.esquinas.append((cx + p.lado_m * math.cos(self.rumbos[i]), cy + p.lado_m * math.sin(self.rumbos[i])))
        self._cambiar('AVANZA')

    # Cambia de estado y reinicia lo que corresponde
    def _cambiar(self, estado):
        self.estado, self.t_estado = estado, 0.0
        if estado == 'AVANZA':
            self.origen = None  # se fija con la primera lectura del lado
        self.i_lat = self.i_yaw = 0.0
        self.dentro_s = 0.0

    # Pausa con ceros y luego pasa a `siguiente`
    def _pausar(self, siguiente):
        self.siguiente = siguiente
        self._cambiar('PAUSA')

    # Error lateral (m) y avance (m) respecto de la línea del lado actual
    def _linea(self, x, y):
        cx, cy = self.esquinas[self.lado] if self.p.linea == 'ideal' else self.origen
        r = self.rumbos[self.lado]
        dx, dy = x - cx, y - cy
        return -math.sin(r) * dx + math.cos(r) * dy, math.cos(r) * dx + math.sin(r) * dy

    # Un paso de control: pose de /odom, velocidades medidas y dt; devuelve (v, w, info)
    def paso(self, x, y, yaw, v_med, w_med, dt):
        p = self.p
        if self.terminado:
            return 0.0, 0.0, Info(self.estado, self.lado)
        if not all(math.isfinite(a) for a in (x, y, yaw, v_med, w_med, dt)) or dt <= 0:
            return 0.0, 0.0, Info(self.estado, self.lado)
        self.t += dt
        self.t_estado += dt
        if self.estado == 'ESPERA':
            self._empezar(x, y, yaw)
        if self.estado == 'PAUSA':
            if self.t_estado >= p.pausa_s:
                self._cambiar(self.siguiente)
            return 0.0, 0.0, Info('PAUSA', self.lado)
        if self.estado == 'AVANZA':
            return self._avanzar(x, y, yaw, dt)
        return self._girar(yaw, w_med, dt)

    # Recta del lado actual
    def _avanzar(self, x, y, yaw, dt):
        p = self.p
        if self.origen is None:
            self.origen = (x, y)
        d, s = self._linea(x, y)
        e_rumbo = envolver(yaw - self.rumbos[self.lado])
        if p.modo == 'abierto':
            hecho = self.t_estado >= p.lado_m / (p.cd * p.v)
            v, w = p.v, 0.0
        else:
            falta = self._largo() - s
            hecho = falta <= max(p.anticipo_m, 0.005)
            v = p.v if falta > p.frenado_m else max(p.v_min, p.v * falta / p.frenado_m)
            self.i_lat = limitar(self.i_lat + d * dt, -p.i_lim, p.i_lim)
            lateral = limitar(p.kp * d + p.ki * self.i_lat, -p.w_lat_max, p.w_lat_max)
            w = -(lateral + p.kd * v * math.sin(e_rumbo))
            w = limitar(w, -p.w_max, p.w_max)
        if hecho:
            self._pausar('GIRA')
            return 0.0, 0.0, Info('AVANZA', self.lado, d, e_rumbo)
        return v, w, Info('AVANZA', self.lado, d, e_rumbo)

    # Cuánto avanzar en el lado actual, medido desde su línea: hasta la esquina ideal siguiente (así el error de
    # avance no se acumula), salvo que eso se aleje mucho del largo pedido
    def _largo(self):
        p = self.p
        if p.linea == 'ideal':
            return p.lado_m
        ex, ey = self.esquinas[self.lado + 1]
        ox, oy = self.origen
        r = self.rumbos[self.lado]
        s = math.cos(r) * (ex - ox) + math.sin(r) * (ey - oy)
        return s if 0.8 * p.lado_m <= s <= 1.2 * p.lado_m else p.lado_m

    # Giro hacia el rumbo del lado siguiente
    def _girar(self, yaw, w_med, dt):
        p = self.p
        objetivo = self.rumbos[self.lado + 1]
        e = envolver(objetivo - yaw)
        if p.modo == 'abierto':
            hecho = self.t_estado >= (math.pi / 2) / (p.ca * p.w_giro)
            w = p.sentido * p.w_giro
        else:
            tol = math.radians(p.tol_yaw_deg)
            if abs(e) <= tol:
                self.dentro_s += dt
                w = 0.0
            else:
                self.dentro_s = 0.0
                self.i_yaw = limitar(self.i_yaw + e * dt, -p.i_lim, p.i_lim)
                w = p.kp_yaw * e + p.ki_yaw * self.i_yaw - p.kd_yaw * w_med
                w = limitar(w, -p.w_max, p.w_max)
                if abs(w) < p.w_min:
                    w = math.copysign(p.w_min, e)  # sin esto el robot se queda pegado a 2-3° (pasó en el RC-1)
            hecho = self.dentro_s >= p.asentar_s
            if not hecho and self.t_estado > p.t_max_giro_s:
                if abs(e) <= math.radians(p.tol_tarde_deg):
                    hecho = True
                    self.giros_tarde += 1
                else:
                    self.motivo = f'GIRO_SIN_TERMINAR en el giro {self.lado + 1} (faltan {math.degrees(e):.1f}°)'
                    self._cambiar('ABORTADO')
                    return 0.0, 0.0, Info('ABORTADO', self.lado, 0.0, e)
        if hecho:
            self.lado += 1
            if self.lado >= p.lados:
                self._cambiar('FIN')
                return 0.0, 0.0, Info('FIN', self.lado, 0.0, e)
            self._pausar('AVANZA')
            return 0.0, 0.0, Info('GIRA', self.lado - 1, 0.0, e)
        return 0.0, w, Info('GIRA', self.lado, 0.0, e)

    # Error de cierre según /odom: distancia (m) y ángulo (rad) entre la pose final y la inicial
    def cierre(self, x, y, yaw):
        if self.inicio is None:
            return None
        x0, y0, yaw0 = self.inicio
        return math.hypot(x - x0, y - y0), envolver(yaw - yaw0)


# Rumbo desde el giroscopio (/imu) y posición con el avance de /odom: el giroscopio mide lo que gira el cuerpo del
# robot, así que no le afecta el patinaje de las ruedas en las esquinas (que /odom no ve).
class FusionImu:
    # signo: +1 si angular_velocity.z positivo es giro a la izquierda (convención REP-103)
    def __init__(self, signo=1):
        if signo not in (1, -1):
            raise ValueError('signo debe ser 1 o -1')
        self.signo, self.muestras, self.sesgo = signo, [], None
        self.x = self.y = self.yaw = None
        self.wz = 0.0  # rad/s corregido, último
        self.previo = None  # última lectura de /odom usada
        self.giro_imu = self.giro_odom = 0.0  # giro acumulado en los giros en el sitio (rad)
        self.desacuerdo = 0  # votos de signo contrario entre /imu y /odom
        self.girando = False  # el control está en un giro en el sitio

    # Muestra con el robot quieto, para estimar el sesgo del giroscopio
    def calibrar(self, wz):
        if math.isfinite(wz):
            self.muestras.append(wz)

    # Empieza desde la pose de /odom (x, y, yaw, v, w)
    def iniciar(self, odom):
        if len(self.muestras) < 10:
            raise ValueError(f'pocas lecturas de /imu con el robot quieto ({len(self.muestras)}; hacen falta 10)')
        self.sesgo = sum(self.muestras) / len(self.muestras)
        self.x, self.y, self.yaw = odom[:3]
        self.previo = odom

    # Integra una lectura del giroscopio
    def imu(self, wz, dt):
        if self.sesgo is None or not math.isfinite(wz) or not 0 < dt < 1.0:
            return
        self.wz = self.signo * (wz - self.sesgo)
        self.yaw = envolver(self.yaw + self.wz * dt)
        if self.girando:
            self.giro_imu += abs(self.wz) * dt

    # Integra una lectura de /odom: el avance se toma de /odom y la dirección del giroscopio
    def odom(self, o):
        x, y, yaw_o, v, w = o
        px, py, pyaw = self.previo[:3]
        ds = math.hypot(x - px, y - py)
        if ds > 0 and math.cos(math.atan2(y - py, x - px) - pyaw) < 0:
            ds = -ds  # marcha atrás
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)
        if self.girando:
            self.giro_odom += abs(envolver(yaw_o - pyaw))
        if abs(v) < 0.01 and abs(w) > 0.2:  # girando en el sitio: ¿giran hacia el mismo lado?
            if abs(self.wz) > 0.1:
                self.desacuerdo += 1 if w * self.wz < 0 else -1
                self.desacuerdo = max(self.desacuerdo, -20)
        self.previo = o
        return self.pose(v)

    # Indica si el control está girando en el sitio (para comparar el giro de /imu y de /odom)
    def marcar_giro(self, girando):
        self.girando = bool(girando)

    # Pose para el control: (x, y, yaw, v, w)
    def pose(self, v=0.0):
        return self.x, self.y, self.yaw, v, self.wz

    # True si el giroscopio parece girar al revés que /odom
    @property
    def signo_dudoso(self):
        return self.desacuerdo >= 10

    # Giro real (giroscopio) / giro según /odom en las esquinas: es el --escala-giro medido
    @property
    def escala_medida(self):
        return self.giro_imu / self.giro_odom if self.giro_odom > math.radians(30) else None


# Yaw de un cuaternión
def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# Opciones de la línea de comandos
def argumentos(argv=None):
    d = Parametros()
    a = argparse.ArgumentParser(description='Cuadrado supervisado con el ROSCar (MUEVE el robot; pide escribir MOVER)')
    a.add_argument('--modo', choices=['cerrado', 'abierto'], default=d.modo)
    a.add_argument('--lado', type=float, default=d.lado_m, help='metros por lado (máx. 3)')
    a.add_argument('--lados', type=int, default=d.lados, help='1 = solo una recta y un giro')
    a.add_argument('--sentido', choices=['izquierda', 'derecha'], default='izquierda')
    a.add_argument('--velocidad', type=float, default=d.v, help=f'm/s (máx. {V_MAX_RETO})')
    a.add_argument('--w-max', type=float, default=d.w_max, help=f'rad/s (máx. {W_MAX_RETO})')
    for n in ('kp', 'ki', 'kd', 'kp_yaw', 'ki_yaw', 'kd_yaw', 'w_min', 'cd', 'ca', 'tol_yaw_deg'):
        a.add_argument('--' + n.replace('_', '-'), type=float, default=getattr(d, n))
    a.add_argument('--solo-giros', action='store_true',
                   help='gira --lados veces 90° en el sitio sin avanzar (para medir escala_giro con transportador)')
    a.add_argument('--linea', choices=['inicio', 'ideal'], default=d.linea,
                   help='inicio: cada lado parte de donde quedó el robot; ideal: pasa por la esquina ideal')
    a.add_argument('--escala-giro', type=float, default=d.escala_giro,
                   help='giro real/giro de /odom en las esquinas (transportador); > 1 si se mete hacia el centro')
    a.add_argument('--w-lat-max', type=float, default=d.w_lat_max, help='rad/s, tope de la corrección lateral')
    a.add_argument('--yaw', choices=['odom', 'imu'], default='odom',
                   help='imu: el rumbo sale del giroscopio (no le afecta el patinaje); usar con --escala-giro 1.0')
    a.add_argument('--topic-imu', default='/imu')
    a.add_argument('--imu-signo', type=int, choices=[1, -1], default=1,
                   help='-1 si el giroscopio del robot cuenta el giro a la izquierda como negativo')
    a.add_argument('--csv', type=Path, default=None, help='por defecto experimentos/cuadrado/cuadrado_<modo>_<hora>.csv')
    a.add_argument('--topic-cmd', default='/cmd_vel')
    a.add_argument('--topic-odom', default='/odom')
    a.add_argument('--solo-calculo', action='store_true', help='muestra el plan sin ROS y sin mover nada')
    a.add_argument('--simular', action='store_true', help='corre con un robot simulado (sin ROS) y muestra el cierre')
    a.add_argument('--sim-patinaje', type=float, nargs='+', default=[1.0],
                   help='con --simular: giro real/giro de /odom en cada esquina (p. ej. 1.06 1.02 1.08 1.04)')
    o = a.parse_args(argv)
    p = Parametros(modo=o.modo, lado_m=0.0 if o.solo_giros else o.lado, lados=o.lados, sentido=1 if o.sentido == 'izquierda' else -1,
                   v=o.velocidad, w_max=o.w_max, w_giro=min(d.w_giro, o.w_max), kp=o.kp, ki=o.ki, kd=o.kd,
                   kp_yaw=o.kp_yaw, ki_yaw=o.ki_yaw, kd_yaw=o.kd_yaw, w_min=o.w_min, cd=o.cd, ca=o.ca,
                   v_min=min(d.v_min, o.velocidad), linea=o.linea, escala_giro=o.escala_giro,
                   w_lat_max=min(o.w_lat_max, o.w_max), tol_yaw_deg=o.tol_yaw_deg)
    try:
        p.validar()
    except ValueError as e:
        a.error(str(e))
    if o.csv is None:
        o.csv = Path('experimentos/cuadrado') / f'cuadrado_{p.modo}_{datetime.now():%Y%m%d_%H%M%S}.csv'
    return o, p


# Texto con el plan
def plan(p):
    lado = 'izquierda' if p.sentido == 1 else 'derecha'
    t = p.lados * (p.lado_m / p.v + math.pi / 2 / min(p.w_giro, p.w_max) + 2 * p.pausa_s)
    return (f'Cuadrado {p.modo}: {p.lados} lados de {p.lado_m:.2f} m, gira a la {lado}, v={p.v:.2f} m/s, '
            f'w_max={p.w_max:.2f} rad/s. Recta kp={p.kp} ki={p.ki} kd={p.kd}; giro kp={p.kp_yaw} ki={p.ki_yaw} '
            f'kd={p.kd_yaw}; línea desde {p.linea}, escala de giro {p.escala_giro}. Duración aproximada {t:.0f} s. Espacio libre: {p.lado_m + 0.5:.1f} x {p.lado_m + 0.5:.1f} m '
            f'hacia adelante y a la {lado}.')


# Robot simulado: unicycle con retardo de órdenes, zona muerta y /odom a 11 Hz (para --simular y las pruebas)
class RobotSimulado:
    # Crea el robot en el origen
    def __init__(self, retardo_s=0.3, zona_muerta_w=0.04, periodo_odom_s=1 / 11, sesgo_w=0.0, patinaje_giro=1.0,
                 sesgo_imu=0.0):
        self.x = self.y = self.yaw = 0.0  # pose real
        self.xo = self.yo = self.yawo = 0.0  # pose según /odom (no ve el patinaje)
        # giro real / giro de /odom cuando gira en el sitio; una lista da un valor distinto a cada esquina
        self.patinajes = list(patinaje_giro) if isinstance(patinaje_giro, (list, tuple)) else [patinaje_giro]
        self.esquina, self.girando_antes = -1, False
        self.sesgo_imu, self.wz_imu = sesgo_imu, sesgo_imu  # giroscopio: giro real del cuerpo + sesgo
        self.v = self.w = 0.0
        self.cola, self.t, self.retardo_s = [], 0.0, retardo_s
        self.zona_muerta_w, self.sesgo_w = zona_muerta_w, sesgo_w
        self.periodo_odom_s, self.t_odom = periodo_odom_s, -1.0
        self.odom = (0.0, 0.0, 0.0, 0.0, 0.0)

    # Avanza dt con la orden (v, w); devuelve la última lectura de /odom
    def paso(self, v, w, dt):
        self.t += dt
        self.cola.append((self.t + self.retardo_s, v, w))
        while self.cola and self.cola[0][0] <= self.t:
            _, self.v, self.w = self.cola.pop(0)
        w_real = 0.0 if abs(self.w) < self.zona_muerta_w and self.v == 0 else self.w + (self.sesgo_w if self.v else 0)
        girando = self.v == 0 and w_real != 0
        if girando and not self.girando_antes:
            self.esquina += 1
        self.girando_antes = girando
        patinaje = self.patinajes[max(self.esquina, 0) % len(self.patinajes)] if girando else 1.0
        w_cuerpo = w_real * patinaje
        self.wz_imu = w_cuerpo + self.sesgo_imu
        self.yaw = envolver(self.yaw + w_cuerpo * dt)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yawo = envolver(self.yawo + w_real * dt)
        self.xo += self.v * math.cos(self.yawo) * dt
        self.yo += self.v * math.sin(self.yawo) * dt
        if self.t - self.t_odom >= self.periodo_odom_s:
            self.t_odom, self.odom = self.t, (self.xo, self.yo, self.yawo, self.v, w_real)
        return self.odom


# Corre el cuadrado contra el robot simulado; devuelve (control, robot)
def simular(p, robot=None, dt=0.05, t_max=400.0, usar_imu=False):
    c, r = Cuadrado(p), robot or RobotSimulado()
    odom = r.paso(0.0, 0.0, dt)
    f = None
    if usar_imu:
        f = FusionImu()
        for _ in range(int(1.0 / dt)):  # 1 s quieto para el sesgo del giroscopio
            odom = r.paso(0.0, 0.0, dt)
            f.calibrar(r.wz_imu)
        f.iniciar(odom)
        r.fusion = f
    previo = None
    while not c.terminado and r.t < t_max:
        if f is not None:
            f.marcar_giro(c.estado == 'GIRA')
            f.imu(r.wz_imu, dt)
            entrada = f.odom(odom) if odom is not previo else f.pose(odom[3])
            previo = odom
        else:
            entrada = odom
        v, w, _ = c.paso(*entrada, dt)
        odom = r.paso(v, w, dt)
    for _ in range(int(1.0 / dt)):  # deja que se asiente tras FIN
        odom = r.paso(0.0, 0.0, dt)
    return c, r


# Nodo de ROS 2 que corre el cuadrado
def correr_ros(o, p):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C no apaga ROS: así se pueden publicar ceros
    except ImportError:
        rclpy.init()

    nodo = Node('cuadrado_eq08')
    pub = nodo.create_publisher(Twist, o.topic_cmd, 10)
    estado = {'odom': None, 't_odom': None, 'fusion': None, 't_imu': None, 'stamp_imu': None, 'n_imu': 0}
    fusion = FusionImu(o.imu_signo) if o.yaw == 'imu' else None

    # Guarda la última lectura de /odom
    def al_recibir(m):
        q = m.pose.pose.orientation
        estado['odom'] = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_de(q),
                          m.twist.twist.linear.x, m.twist.twist.angular.z)
        estado['t_odom'] = time.monotonic()
        if fusion is not None and fusion.sesgo is not None:
            estado['fusion'] = fusion.odom(estado['odom'])

    # Giroscopio: calibra con el robot quieto y luego integra. El dt sale de la marca de tiempo del mensaje (si la
    # trae): así no importa cuándo lo atiende este programa
    def al_recibir_imu(m):
        ahora = time.monotonic()
        wz = m.angular_velocity.z
        cab = getattr(m, 'header', None)
        stamp = cab.stamp.sec + cab.stamp.nanosec * 1e-9 if cab is not None else 0.0
        estado['n_imu'] += 1
        if fusion.sesgo is None:
            fusion.calibrar(wz)
        elif estado['t_imu'] is not None:
            dt = stamp - estado['stamp_imu'] if stamp > 0 and estado['stamp_imu'] else 0.0
            if not 0 < dt < 0.5:
                dt = ahora - estado['t_imu']
            fusion.imu(wz, dt)
        estado['t_imu'], estado['stamp_imu'] = ahora, stamp

    nodo.create_subscription(Odometry, o.topic_odom, al_recibir, qos_profile_sensor_data)
    if fusion is not None:
        nodo.create_subscription(Imu, o.topic_imu, al_recibir_imu, qos_profile_sensor_data)

    # Publica una orden
    def publicar(v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        pub.publish(t)

    # Publica ceros varias veces (un segundo Ctrl+C no lo corta)
    def frenar():
        for _ in range(10):
            try:
                publicar(0.0, 0.0)
                time.sleep(0.05)
            except KeyboardInterrupt:
                pass

    # Atiende TODOS los mensajes en espera (/odom y /imu): spin_once atiende uno solo por llamada
    def atender(espera=0.0):
        rclpy.spin_once(nodo, timeout_sec=espera)
        for _ in range(100):
            rclpy.spin_once(nodo, timeout_sec=0.0)

    # SIGTERM o SIGHUP (se cierra la terminal o el docker exec) frenan igual que Ctrl+C
    def _senal(*_):
        raise KeyboardInterrupt
    for sig in ('SIGTERM', 'SIGHUP'):
        if hasattr(signal, sig):
            signal.signal(getattr(signal, sig), _senal)

    c = Cuadrado(p)
    o.csv.parent.mkdir(parents=True, exist_ok=True)
    f = o.csv.open('w', newline='', encoding='utf-8')
    w_csv = csv.writer(f)
    w_csv.writerow(['t', 'x', 'y', 'yaw_deg', 'v', 'w', 'e_lat_cm', 'e_yaw_deg', 'estado', 'lado', 'yaw_odom_deg'])
    codigo, periodo = 0, 0.05
    try:
        print('Esperando /odom...')
        t0 = time.monotonic()
        while estado['odom'] is None:
            rclpy.spin_once(nodo, timeout_sec=0.1)
            if time.monotonic() - t0 > 10:
                print('ERROR: no llega /odom en 10 s (¿bringup corriendo? ¿ROS_DOMAIN_ID=8?)', file=sys.stderr)
                return 2
        x, y, yaw = estado['odom'][:3]
        print(f'/odom OK: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}°')
        print(plan(p))
        if input('Mano en el interruptor y zona libre. Escribe MOVER para empezar: ').strip() != 'MOVER':
            print('Cancelado. No se movió nada.')
            return 1
        if fusion is not None:
            atender()
            fusion.muestras.clear()  # el sesgo solo con el robot quieto en la cuenta atrás
        for n in (3, 2, 1):
            print(f'  {n}...')
            fin_cuenta = time.monotonic() + 1
            while time.monotonic() < fin_cuenta:  # el robot está quieto: el giroscopio sigue calibrando
                atender(0.05)
        if fusion is not None:
            try:
                fusion.iniciar(estado['odom'])
            except ValueError as e:
                print(f'ERROR: --yaw imu: {e}. ¿Publica el robot {o.topic_imu}?', file=sys.stderr)
                return 2
            estado['fusion'] = fusion.pose()
            estado['t_imu'] = time.monotonic() if estado['t_imu'] is None else estado['t_imu']
            print(f'Giroscopio listo: {estado["n_imu"]} lecturas, sesgo {math.degrees(fusion.sesgo):+.2f}°/s')
        t_ant = time.monotonic()
        while rclpy.ok() and not c.terminado:
            atender()
            ahora = time.monotonic()
            dt, t_ant = ahora - t_ant, ahora
            edad = ahora - estado['t_odom']
            if edad > 3.0:
                c.motivo = f'ODOM_PERDIDA ({edad:.1f} s sin /odom)'
                c.estado = 'ABORTADO'
                break
            if edad > 0.5:  # /odom atrasada: frenar sin avanzar el control
                publicar(0.0, 0.0)
            elif fusion is not None and ahora - estado['t_imu'] > 0.3:
                c.motivo = f'IMU_PERDIDA ({ahora - estado["t_imu"]:.1f} s sin {o.topic_imu})'
                c.estado = 'ABORTADO'
                break
            elif fusion is not None and abs(fusion.wz) > 2.0:
                c.motivo = (f'IMU_ESCALA_RARA: el giroscopio marca {fusion.wz:.1f} rad/s y el robot no pasa de 0.8 '
                            '(¿/imu en grados por segundo?); seguir con --yaw odom')
                c.estado = 'ABORTADO'
                break
            elif fusion is not None and fusion.signo_dudoso:
                c.motivo = 'IMU_AL_REVES: el giroscopio gira al contrario que /odom; repetir con --imu-signo -1'
                c.estado = 'ABORTADO'
                break
            elif fusion is not None and c.lado >= 1 and fusion.escala_medida is not None \
                    and not 0.7 <= fusion.escala_medida <= 1.4:
                c.motivo = (f'IMU_ESCALA_RARA: el giroscopio midió {fusion.escala_medida:.2f} veces el giro de /odom '
                            '(¿/imu en grados por segundo?); seguir con --yaw odom')
                c.estado = 'ABORTADO'
                break
            else:
                if fusion is not None:
                    fusion.marcar_giro(c.estado == 'GIRA')
                # con giroscopio: rumbo al día en cada ciclo y posición de la última /odom
                entrada = fusion.pose(estado['odom'][3]) if fusion is not None else estado['odom']
                v, w, info = c.paso(*entrada, dt)
                v, w = limitar(v, 0.0, V_MAX_RETO), limitar(w, -W_MAX_RETO, W_MAX_RETO)
                publicar(v, w)
                x, y, yaw = entrada[:3]
                w_csv.writerow([f'{c.t:.3f}', f'{x:.4f}', f'{y:.4f}', f'{math.degrees(yaw):.2f}', f'{v:.3f}', f'{w:.3f}',
                                f'{info.e_lat * 100:.2f}', f'{math.degrees(info.e_yaw):.2f}', info.estado, info.lado,
                                f'{math.degrees(estado["odom"][2]):.2f}' if fusion is not None else ''])
            time.sleep(max(0.0, periodo - (time.monotonic() - ahora)))
    except KeyboardInterrupt:
        c.motivo, codigo = 'CORTADO con Ctrl+C', 130
    finally:
        try:
            f.close()
        finally:
            frenar()
    for _ in range(20):  # recoge la última /odom antes de calcular el cierre
        rclpy.spin_once(nodo, timeout_sec=0.05)
    final = fusion.pose() if fusion is not None and fusion.sesgo is not None else estado['odom']
    cierre = c.cierre(*final[:3]) if final else None
    if c.estado == 'FIN':
        print(f'FIN en {c.t:.1f} s. Cierre según /odom: {cierre[0] * 100:.1f} cm y {math.degrees(cierre[1]):.1f}°.'
              + (f' ({c.giros_tarde} giro(s) aceptados tarde)' if c.giros_tarde else ''))
        if fusion is not None and fusion.escala_medida:
            print(f'En las esquinas el giroscopio midió {fusion.escala_medida:.3f} veces lo que dice /odom '
                  f'(es el --escala-giro de este piso para el modo odom).')
        print('Ahora MIDE con cinta la distancia de la cruz al centro del robot y el ángulo con el transportador.')
    else:
        print(f'DETENIDO: {c.motivo or c.estado}', file=sys.stderr)
        codigo = codigo or 1
    print(f'CSV: {o.csv}')
    nodo.destroy_node()
    rclpy.shutdown()
    return codigo


# Programa principal
def main(argv=None):
    o, p = argumentos(argv)
    print(plan(p) + (f' Rumbo desde el giroscopio ({o.topic_imu}, signo {o.imu_signo}).' if o.yaw == 'imu' else ''))
    if o.yaw == 'imu' and p.escala_giro != 1.0:
        print('AVISO: con --yaw imu el giroscopio ya mide el giro real: lo normal es --escala-giro 1.0')
    if o.solo_calculo:
        print('SOLO CÁLCULO. No se enviaron comandos ROS.')
        return 0
    if o.simular:
        c, r = simular(p, RobotSimulado(patinaje_giro=o.sim_patinaje), usar_imu=o.yaw == 'imu')
        cierre = c.cierre(r.x, r.y, r.yaw)
        print(f'Simulado: {c.estado} en {c.t:.1f} s; cierre real {cierre[0] * 100:.1f} cm y {math.degrees(cierre[1]):.1f}°'
              + (f' ({c.motivo})' if c.motivo else ''))
        return 0 if c.estado == 'FIN' else 1
    return correr_ros(o, p)


if __name__ == '__main__':
    raise SystemExit(main())
