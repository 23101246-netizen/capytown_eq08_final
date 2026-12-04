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
# escala_giro (v0.6): grados que marca /odom por cada grado que el robot gira de verdad. Si /odom se queda corta
# (b_eff un poco grande), cada giro real sale de más, el error se suma esquina tras esquina y la última recta se va
# hacia el lado del giro aunque /odom diga que todo está bien. Con escala_giro < 1 cada esquina pide a /odom
# 90°·escala_giro y el robot gira 90° reales. Se mide con --solo-giros y analizar_cuadrado.py.
#
# Seguridad: límites del reto (0.20 m/s y 0.80 rad/s), pide escribir MOVER, cuenta atrás, frena si /odom se calla
# y publica ceros al terminar o con Ctrl+C. Siempre alguien con la mano en el interruptor del robot.

import argparse
import csv
import math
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
    lado_m: float = 2.0        # largo de cada lado (0 = solo giros en el sitio, para calibrar escala_giro)
    lados: int = 4             # lados (y giros) del recorrido
    sentido: int = 1           # +1 gira a la izquierda (antihorario), -1 a la derecha
    v: float = 0.10            # m/s en las rectas
    w_giro: float = 0.50       # rad/s de los giros en lazo abierto
    w_max: float = 0.80        # rad/s, tope del control
    # Recta: error lateral d (m), positivo si el robot está a la izquierda de la línea
    kp: float = 3.0
    ki: float = 0.0
    kd: float = 8.0            # actúa sobre d' = v·sin(error de rumbo); RC-1: con 4 zigzagueaba a 0.10 m/s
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
    cd: float = 1.0            # escala de distancia real/comandada (lazo abierto)
    ca: float = 1.0            # escala de giro real/comandado (lazo abierto)
    escala_giro: float = 1.0   # grados de /odom por grado real (lazo cerrado); < 1 si el robot gira de más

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
        if not (math.isfinite(self.escala_giro) and 0.9 <= self.escala_giro <= 1.1):
            raise ValueError('escala_giro debe estar entre 0.9 y 1.1 (más del 10 % es otro problema: revisa b_eff)')
        for n in ('kp', 'ki', 'kd', 'kp_yaw', 'ki_yaw', 'kd_yaw', 'i_lim', 'frenado_m', 'pausa_s', 'asentar_s',
                  'tol_yaw_deg'):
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

    # True al terminar (bien o mal)
    @property
    def terminado(self):
        return self.estado in ('FIN', 'ABORTADO')

    # Fija la pose inicial y calcula esquinas y rumbos ideales
    def _empezar(self, x, y, yaw):
        p = self.p
        self.inicio = (x, y, yaw)
        giro = p.sentido * math.pi / 2 * (p.escala_giro if p.modo == 'cerrado' else 1.0)
        self.rumbos = [envolver(yaw + i * giro) for i in range(p.lados + 1)]
        self.esquinas = [(x, y)]
        for i in range(p.lados):
            cx, cy = self.esquinas[-1]
            self.esquinas.append((cx + p.lado_m * math.cos(self.rumbos[i]), cy + p.lado_m * math.sin(self.rumbos[i])))
        self._cambiar('AVANZA')

    # Cambia de estado y reinicia lo que corresponde
    def _cambiar(self, estado):
        self.estado, self.t_estado = estado, 0.0
        self.i_lat = self.i_yaw = 0.0
        self.dentro_s = 0.0

    # Pausa con ceros y luego pasa a `siguiente`
    def _pausar(self, siguiente):
        self.siguiente = siguiente
        self._cambiar('PAUSA')

    # Error lateral (m) y avance (m) respecto de la línea del lado actual
    def _linea(self, x, y):
        cx, cy = self.esquinas[self.lado]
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
        d, s = self._linea(x, y)
        e_rumbo = envolver(yaw - self.rumbos[self.lado])
        if p.modo == 'abierto':
            hecho = self.t_estado >= p.lado_m / (p.cd * p.v)
            v, w = p.v, 0.0
        else:
            falta = p.lado_m - s
            hecho = falta <= 0.005
            v = p.v if falta > p.frenado_m else max(p.v_min, p.v * falta / p.frenado_m)
            self.i_lat = limitar(self.i_lat + d * dt, -p.i_lim, p.i_lim)
            w = -(p.kp * d + p.ki * self.i_lat + p.kd * v * math.sin(e_rumbo))
            w = limitar(w, -p.w_max, p.w_max)
        if hecho:
            self._pausar('GIRA')
            return 0.0, 0.0, Info('AVANZA', self.lado, d, e_rumbo)
        return v, w, Info('AVANZA', self.lado, d, e_rumbo)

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

    # Error al final: distancia (m) y ángulo (rad) entre la pose dada y la última esquina ideal (con 4 lados y
    # escala_giro = 1 es la pose inicial). Con escala_giro != 1 la esquina ideal está en el marco de /odom: con la
    # pose de /odom da lo que /odom cree; con la pose real del simulador (o medida con cinta) da el cierre real.
    def cierre(self, x, y, yaw):
        if self.inicio is None:
            return None
        x0, y0 = self.esquinas[-1]
        return math.hypot(x - x0, y - y0), envolver(yaw - self.rumbos[-1])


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
    for n in ('kp', 'ki', 'kd', 'kp_yaw', 'ki_yaw', 'kd_yaw', 'w_min', 'cd', 'ca', 'escala_giro', 'tol_yaw_deg'):
        a.add_argument('--' + n.replace('_', '-'), type=float, default=getattr(d, n))
    a.add_argument('--solo-giros', action='store_true',
                   help='gira en el sitio --lados veces 90° sin avanzar (para medir escala_giro con cinta en el piso)')
    a.add_argument('--csv', type=Path, default=None, help='por defecto experimentos/cuadrado/cuadrado_<modo>_<hora>.csv')
    a.add_argument('--topic-cmd', default='/cmd_vel')
    a.add_argument('--topic-odom', default='/odom')
    a.add_argument('--solo-calculo', action='store_true', help='muestra el plan sin ROS y sin mover nada')
    a.add_argument('--simular', action='store_true', help='corre con un robot simulado (sin ROS) y muestra el cierre')
    a.add_argument('--sim-escala-odom', type=float, default=1.0,
                   help='con --simular: grados que cuenta la /odom simulada por grado real (0.989 = 91° reales por 90°)')
    o = a.parse_args(argv)
    p = Parametros(modo=o.modo, lado_m=0.0 if o.solo_giros else o.lado, lados=o.lados, sentido=1 if o.sentido == 'izquierda' else -1,
                   v=o.velocidad, w_max=o.w_max, w_giro=min(d.w_giro, o.w_max), kp=o.kp, ki=o.ki, kd=o.kd,
                   kp_yaw=o.kp_yaw, ki_yaw=o.ki_yaw, kd_yaw=o.kd_yaw, w_min=o.w_min, cd=o.cd, ca=o.ca,
                   escala_giro=o.escala_giro, tol_yaw_deg=o.tol_yaw_deg, v_min=min(d.v_min, o.velocidad))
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
            f'kd={p.kd_yaw}, tolerancia {p.tol_yaw_deg}°, escala_giro={p.escala_giro} '
            f'({90 * p.escala_giro:.1f}° de /odom por esquina). Duración aproximada {t:.0f} s. Espacio libre: {p.lado_m + 0.5:.1f} x {p.lado_m + 0.5:.1f} m '
            f'hacia adelante y a la {lado}.')


# Robot simulado: unicycle con retardo de órdenes, zona muerta, /odom a 11 Hz y /odom que puede contar mal los giros
class RobotSimulado:
    # Crea el robot en el origen
    # escala_odom_yaw: grados que cuenta /odom por grado real (1.0 = /odom perfecta; 0.99 = se queda 1 % corta)
    def __init__(self, retardo_s=0.3, zona_muerta_w=0.04, periodo_odom_s=1 / 11, sesgo_w=0.0, escala_odom_yaw=1.0):
        self.x = self.y = self.yaw = 0.0
        self.ox = self.oy = self.oyaw = 0.0  # pose que cree /odom
        self.escala_odom_yaw = escala_odom_yaw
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
        self.yaw = envolver(self.yaw + w_real * dt)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        w_odom = w_real * self.escala_odom_yaw
        self.oyaw = envolver(self.oyaw + w_odom * dt)
        self.ox += self.v * math.cos(self.oyaw) * dt
        self.oy += self.v * math.sin(self.oyaw) * dt
        if self.t - self.t_odom >= self.periodo_odom_s:
            self.t_odom, self.odom = self.t, (self.ox, self.oy, self.oyaw, self.v, w_odom)
        return self.odom


# Corre el cuadrado contra el robot simulado; devuelve (control, robot)
def simular(p, robot=None, dt=0.05, t_max=400.0):
    c, r = Cuadrado(p), robot or RobotSimulado()
    odom = r.paso(0.0, 0.0, dt)
    while not c.terminado and r.t < t_max:
        v, w, _ = c.paso(*odom, dt)
        odom = r.paso(v, w, dt)
    for _ in range(int(1.0 / dt)):  # deja que se asiente tras FIN
        odom = r.paso(0.0, 0.0, dt)
    return c, r


# Cierre real del robot simulado (empieza en el origen): distancia y ángulo a donde termina el recorrido ideal
def cierre_real(p, r):
    x = y = 0.0
    for i in range(p.lados):
        x += p.lado_m * math.cos(i * p.sentido * math.pi / 2)
        y += p.lado_m * math.sin(i * p.sentido * math.pi / 2)
    return math.hypot(r.x - x, r.y - y), envolver(r.yaw - p.lados * p.sentido * math.pi / 2)


# Nodo de ROS 2 que corre el cuadrado
def correr_ros(o, p):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C no apaga ROS: así se pueden publicar ceros
    except ImportError:
        rclpy.init()

    nodo = Node('cuadrado_eq08')
    pub = nodo.create_publisher(Twist, o.topic_cmd, 10)
    estado = {'odom': None, 't_odom': None}

    # Guarda la última lectura de /odom
    def al_recibir(m):
        q = m.pose.pose.orientation
        estado['odom'] = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_de(q),
                          m.twist.twist.linear.x, m.twist.twist.angular.z)
        estado['t_odom'] = time.monotonic()

    nodo.create_subscription(Odometry, o.topic_odom, al_recibir, qos_profile_sensor_data)

    # Publica una orden
    def publicar(v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        pub.publish(t)

    # Publica ceros varias veces
    def frenar():
        for _ in range(10):
            publicar(0.0, 0.0)
            time.sleep(0.05)

    c = Cuadrado(p)
    o.csv.parent.mkdir(parents=True, exist_ok=True)
    f = o.csv.open('w', newline='', encoding='utf-8')
    w_csv = csv.writer(f)
    w_csv.writerow(['t', 'x', 'y', 'yaw_deg', 'v', 'w', 'e_lat_cm', 'e_yaw_deg', 'estado', 'lado'])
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
        for n in (3, 2, 1):
            print(f'  {n}...')
            time.sleep(1)
        t_ant = time.monotonic()
        while rclpy.ok() and not c.terminado:
            rclpy.spin_once(nodo, timeout_sec=0.0)
            ahora = time.monotonic()
            dt, t_ant = ahora - t_ant, ahora
            edad = ahora - estado['t_odom']
            if edad > 3.0:
                c.motivo = f'ODOM_PERDIDA ({edad:.1f} s sin /odom)'
                c.estado = 'ABORTADO'
                break
            if edad > 0.5:  # /odom atrasada: frenar sin avanzar el control
                publicar(0.0, 0.0)
            else:
                v, w, info = c.paso(*estado['odom'], dt)
                v, w = limitar(v, 0.0, V_MAX_RETO), limitar(w, -W_MAX_RETO, W_MAX_RETO)
                publicar(v, w)
                x, y, yaw = estado['odom'][:3]
                w_csv.writerow([f'{c.t:.3f}', f'{x:.4f}', f'{y:.4f}', f'{math.degrees(yaw):.2f}', f'{v:.3f}', f'{w:.3f}',
                                f'{info.e_lat * 100:.2f}', f'{math.degrees(info.e_yaw):.2f}', info.estado, info.lado])
            time.sleep(max(0.0, periodo - (time.monotonic() - ahora)))
    except KeyboardInterrupt:
        c.motivo, codigo = 'CORTADO con Ctrl+C', 130
    finally:
        frenar()
        f.close()
    for _ in range(20):  # recoge la última /odom antes de calcular el cierre
        rclpy.spin_once(nodo, timeout_sec=0.05)
    cierre = c.cierre(*estado['odom'][:3]) if estado['odom'] else None
    if c.estado == 'FIN':
        print(f'FIN en {c.t:.1f} s. Error al final según /odom: {cierre[0] * 100:.1f} cm y {math.degrees(cierre[1]):.1f}°.'
              + (f' ({c.giros_tarde} giro(s) aceptados tarde)' if c.giros_tarde else ''))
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
    print(plan(p))
    if o.solo_calculo:
        print('SOLO CÁLCULO. No se enviaron comandos ROS.')
        return 0
    if o.simular:
        c, r = simular(p, RobotSimulado(escala_odom_yaw=o.sim_escala_odom))
        cierre = cierre_real(p, r)
        print(f'Simulado: {c.estado} en {c.t:.1f} s; cierre real {cierre[0] * 100:.1f} cm y {math.degrees(cierre[1]):.1f}°'
              + (f' ({c.motivo})' if c.motivo else ''))
        return 0 if c.estado == 'FIN' else 1
    return correr_ros(o, p)


if __name__ == '__main__':
    raise SystemExit(main())
