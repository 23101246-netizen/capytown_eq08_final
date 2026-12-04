#!/usr/bin/env python3
# Nodo `tablero`: sirve el tablero web en http://IP:8080 desde el Pi5 y lo conecta con ROS 2.
#  - Lee: /odom (v, ω), la batería, la cámara, turno, bandera, enlace y estado de las estaciones,
#    y eventos.jsonl de la misión (lo escribe el nodo maquina_pit con su parámetro eventos_path).
#  - Órdenes: llama a los servicios de maquina_pit (iniciar, parar, reset_carrito, reiniciar_vuelta);
#    el E-stop además publica ceros en el tópico de mando; cada acción web se publica en /granprix/evento
#    (el puente del curso la lleva a granprix/eqNN/evento).

import json
import queue
import sys
import time
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'scripts' / 'roscar'))  # mensajes_contrato.py

PARAMETROS = {  # parámetros del nodo y valores por defecto
    'host': '0.0.0.0', 'puerto': 8080, 'eventos_path': '', 'mision_yaml': '', 'maquina': '/maquina_pit',
    'odom_topic': '/odom', 'bateria_topic': '/battery', 'bateria_escala': 0.1, 'image_topic': '/camera/image_raw',
    'cmd_topic': '', 'turno_topic': '/granprix/turno', 'bandera_topic': '/granprix/bandera', 'enlace_topic': '/granprix/enlace',
    'estacion_topic': '/granprix/estacion_estado', 'evento_topic': '/granprix/evento', 'orden_topic': '/granprix/orden',
    'video_fps': 5.0, 'video_calidad': 70, 'video_ancho': 480,
}
SERVICIOS = {'iniciar': 'iniciar', 'estop': 'parar', 'reset_carrito': 'reset_carrito', 'reiniciar_vuelta': 'reiniciar_vuelta'}
ESTOP_CEROS_S = 1.0  # tras el E-stop se publican ceros durante este tiempo, y luego a 5 Hz mientras siga activo
CAMPOS_BATERIA = ('data', 'voltage', 'percentage')  # dónde buscar el número en el mensaje de batería


# Dict del JSON o None
def leer_json(texto):
    try:
        d = json.loads(texto)
    except (TypeError, ValueError):
        return None
    return d if isinstance(d, dict) else None


# Número del mensaje de batería (std_msgs/UInt16, Float32, sensor_msgs/BatteryState...) o None
def numero_bateria(msg):
    for c in CAMPOS_BATERIA:
        v = getattr(msg, c, None)
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            return float(v)
    return None


# Imagen ROS (mono8, rgb8, bgr8) a JPEG reducido; None si no se puede
def imagen_a_jpeg(alto, ancho, encoding, step, datos, ancho_max=480, calidad=70):
    import cv2
    import numpy as np
    canales = {'mono8': 1, 'rgb8': 3, 'bgr8': 3}.get(encoding)
    if canales is None:
        return None
    a = np.frombuffer(bytes(datos), dtype=np.uint8).reshape(alto, step)[:, :ancho * canales].reshape(alto, ancho, canales)
    if encoding == 'rgb8':
        a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if ancho > ancho_max:
        a = cv2.resize(a, (ancho_max, int(alto * ancho_max / ancho)))
    ok, buf = cv2.imencode('.jpg', a, [int(cv2.IMWRITE_JPEG_QUALITY), int(calidad)])
    return buf.tobytes() if ok else None


# Acciones del tablero en ROS 2: se encolan y las ejecuta el temporizador del nodo
class AccionesRos:
    # Guarda el nodo
    def __init__(self, nodo):
        self.nodo = nodo

    def _encolar(self, orden):
        if not self.nodo.servicio_listo(SERVICIOS[orden]):
            raise RuntimeError(f"la misión no responde ({self.nodo.p['maquina']}/{SERVICIOS[orden]} no disponible)")
        self.nodo.ordenes.put(orden)

    def iniciar(self):
        self._encolar('iniciar')

    # El E-stop no depende de la misión: los ceros salen ya, aunque maquina_pit no responda
    def estop(self):
        self.nodo.t_estop = time.monotonic()
        self.nodo.publicar_ceros()
        self.nodo.ordenes.put('estop')

    def reset_carrito(self):
        self._encolar('reset_carrito')

    def reiniciar_vuelta(self):
        self._encolar('reiniciar_vuelta')

    def publicar_intervencion(self, subtipo):
        self.nodo.publicar_intervencion(subtipo)


# Define el nodo `tablero` (rclpy se importa aquí)
def _clase_nodo():
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger

    import mensajes_contrato as mc
    from carrito.granprix_carrito.mision import cargar_mision
    from tablero.estado import LectorEventos, Tablero

    # Nodo ROS 2 del tablero
    class NodoTablero(Node):
        # Crea suscripciones, clientes, publicadores y el tablero
        def __init__(self):
            super().__init__('tablero')
            for nombre, defecto in PARAMETROS.items():
                self.declare_parameter(nombre, defecto)
            p = {nombre: self.get_parameter(nombre).value for nombre in PARAMETROS}
            if not p['eventos_path']:
                raise ValueError('falta el parámetro eventos_path (el mismo eventos.jsonl que escribe maquina_pit)')
            self.p = p
            cfg = cargar_mision(p['mision_yaml'] or None)
            self.equipo = cfg.equipo
            self.ordenes = queue.Queue()
            self.t_estop = None
            self._pendientes = []  # (orden, futuro)
            self._imagen, self._t_jpeg, self._aviso_video = None, 0.0, False
            self.acciones = AccionesRos(self)
            self.tablero = Tablero(self.acciones, LectorEventos(p['eventos_path']), cfg)
            self.clientes = {s: self.create_client(Trigger, f"{p['maquina']}/{s}") for s in set(SERVICIOS.values())}
            self.pub_cmd = self.create_publisher(Twist, p['cmd_topic'], 10) if p['cmd_topic'] else None
            if self.pub_cmd is None:
                self.get_logger().warning('sin cmd_topic: el E-stop del tablero solo llama a maquina_pit/parar')
            self.pub_evento = self.create_publisher(String, p['evento_topic'], 10)
            self.pub_orden = self.create_publisher(String, p['orden_topic'], 10)
            for tipo, topico, cb, qos in ((Odometry, p['odom_topic'], self._on_odom, qos_profile_sensor_data),
                                          (Image, p['image_topic'], self._on_imagen, qos_profile_sensor_data),
                                          (String, p['turno_topic'], self._on_turno, 10), (String, p['bandera_topic'], self._on_bandera, 10),
                                          (Bool, p['enlace_topic'], self._on_enlace, 10), (String, p['estacion_topic'], self._on_estacion, 10)):
                self.create_subscription(tipo, topico, cb, qos)
            self._bateria_suscrita = False
            self.create_timer(0.05, self._tick)
            self.create_timer(2.0, self._buscar_bateria)

        # True si el servicio de maquina_pit está disponible
        def servicio_listo(self, servicio):
            return self.clientes[servicio].service_is_ready()

        # Publica ceros en el tópico de mando
        def publicar_ceros(self):
            if self.pub_cmd is not None:
                self.pub_cmd.publish(Twist())

        # Publica la intervención web o declarada (granprix/eqNN/evento)
        def publicar_intervencion(self, subtipo):
            self.pub_evento.publish(String(data=mc.a_json(mc.evento_intervencion(self.equipo, subtipo, True))))

        # ---- entradas

        def _on_odom(self, msg):
            t = msg.twist.twist
            self.tablero.movimiento(t.linear.x, t.angular.z)

        # Guarda la última imagen; se convierte a JPEG solo si alguien mira el video
        def _on_imagen(self, msg):
            self._imagen = msg

        def _on_turno(self, msg):
            d = leer_json(msg.data) or {}
            if isinstance(d.get('autorizado'), bool):
                self.tablero.entrada(turno=d['autorizado'])

        def _on_bandera(self, msg):
            d = leer_json(msg.data) or {}
            if isinstance(d.get('bandera'), str):
                self.tablero.entrada(bandera=d['bandera'])

        def _on_enlace(self, msg):
            self.tablero.entrada(enlace=bool(msg.data))

        def _on_estacion(self, msg):
            d = leer_json(msg.data) or {}
            n = d.get('estacion')
            if isinstance(n, int) and not isinstance(n, bool) and isinstance(d.get('estado'), str):
                self.tablero.entrada(estacion=(n, d['estado']))

        def _on_bateria(self, msg):
            x = numero_bateria(msg)
            if x is not None:
                esc = float(self.p['bateria_escala'])
                self.tablero.bateria(x, x * esc if esc > 0 else None)

        # La batería del Yahboom no tiene un tipo confirmado: se suscribe con el tipo que anuncie el tópico
        def _buscar_bateria(self):
            if self._bateria_suscrita:
                return
            try:
                from rosidl_runtime_py.utilities import get_message
                tipos = dict(self.get_topic_names_and_types())
                nombre = (tipos.get(self.p['bateria_topic']) or [None])[0]
                if nombre is None:
                    return
                self.create_subscription(get_message(nombre), self.p['bateria_topic'], self._on_bateria, 10)
                self._bateria_suscrita = True
                self.get_logger().info(f"batería: {self.p['bateria_topic']} ({nombre})")
            except Exception as e:  # sin batería el tablero sigue
                self.get_logger().warning(f'no se pudo suscribir a la batería: {e}')
                self._bateria_suscrita = True

        # ---- ciclo de 20 Hz: órdenes, E-stop, respuestas y video

        def _tick(self):
            ahora = time.monotonic()
            while True:
                try:
                    orden = self.ordenes.get_nowait()
                except queue.Empty:
                    break
                self.pub_orden.publish(String(data=json.dumps({'orden': orden, 'ts': time.time()})))
                cli = self.clientes[SERVICIOS[orden]]
                if cli.service_is_ready():
                    self._pendientes.append((orden, cli.call_async(Trigger.Request())))
                else:
                    self.tablero.aviso(f'{orden}: maquina_pit no responde')
            if self.tablero.estop and self.t_estop is not None:
                if ahora - self.t_estop <= ESTOP_CEROS_S or int(ahora * 20) % 4 == 0:
                    self.publicar_ceros()
            sigue = []
            for orden, f in self._pendientes:
                if not f.done():
                    sigue.append((orden, f))
                    continue
                r = f.result()
                if r is None or not r.success:
                    self.tablero.aviso(f'{orden}: maquina_pit la rechazó')
            self._pendientes = sigue
            self._video(ahora)

        def _video(self, ahora):
            if self.tablero.clientes_video <= 0 or self._imagen is None or ahora - self._t_jpeg < 1.0 / float(self.p['video_fps']):
                return
            self._t_jpeg = ahora
            m, self._imagen = self._imagen, None
            try:
                jpeg = imagen_a_jpeg(m.height, m.width, m.encoding, m.step, m.data, int(self.p['video_ancho']), int(self.p['video_calidad']))
            except Exception as e:  # sin OpenCV o imagen rara: el tablero sigue sin video (se avisa una vez)
                if not self._aviso_video:
                    self._aviso_video = True
                    self.get_logger().warning(f'video no disponible: {type(e).__name__}: {e}')
                return
            if jpeg is not None:
                self.tablero.cuadro(jpeg)

    return NodoTablero


# Arranca el nodo y el servidor web
def main(args=None):
    import rclpy

    from tablero.servidor import arrancar_en_hilo
    rclpy.init(args=args)
    nodo = _clase_nodo()()
    srv = arrancar_en_hilo(nodo.tablero, nodo.p['host'], int(nodo.p['puerto']))
    nodo.get_logger().info(f"tablero en http://{nodo.p['host']}:{nodo.p['puerto']}/")
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        srv.server_close()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
