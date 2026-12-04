#!/usr/bin/env python3
# Nodo `maquina_pit`: conecta la máquina del pit con ROS 2.

import json
import os
import sys
import time
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'scripts' / 'roscar'))  # mensajes_contrato.py: constructores del contrato

from carrito.granprix_carrito.eventos_mision import RegistroEventos
from carrito.granprix_carrito.gestor_reset import dth_de_cuaternion, yaw_de_cuaternion

DOCK_CADA_S = 1.0  # periodo de repetición de /pit/dock (s)
PERFILES = ('fisico', 'simulado')  # perfiles de ejecución
CMD_SIMULADO = '/cmd_vel'  # tópico del simulador del docente (RC-1)
PARAMETROS = {  # parámetros del nodo y valores por defecto
    'carrito_dir': str(RAIZ / 'carrito' / 'config'), 'robot': 'eq08-roscar', 'marcos_yaml': '', 'mision_yaml': '', 'acople_yaml': '',
    'perfil': 'fisico', 'odom_topic': '/odom', 'tag_topic': '/tag/pose', 'cmd_topic': '', 'reset_service': '/reset_pose/aplicar',
    'turno_topic': '/granprix/turno', 'bandera_topic': '/granprix/bandera', 'enlace_topic': '/granprix/enlace',
    'estacion_topic': '/granprix/estacion_estado', 'resultado_topic': '/granprix/resultado',
    'solicitud_topic': '/granprix/solicitud', 'evento_topic': '/granprix/evento', 'vuelta_topic': '/granprix/vuelta',
    'telemetria_topic': '/granprix/telemetria', 'estado_topic': '/pit/estado', 'dock_topic': '/pit/dock',
    'hz': 20.0, 'telemetria_hz': 5.0, 'odom_max_s': 0.75, 'lecturas': 3, 'espera_s': 0.8, 'timeout_tag_s': 3.0,
    'resultados_dir': '', 'eventos_path': '', 'esperar_iniciar': False,
}


# Dict del JSON o None si no es un objeto JSON válido
def leer_json(texto):
    try:
        d = json.loads(texto)
    except (TypeError, ValueError):
        return None
    return d if isinstance(d, dict) else None


# Valida y devuelve el tópico de mando según el perfil
def resolver_cmd_topic(p):
    if p['perfil'] not in PERFILES:
        raise ValueError(f"perfil debe ser uno de {PERFILES}, no {p['perfil']!r}")
    cmd = p['cmd_topic'].strip() if isinstance(p['cmd_topic'], str) else ''
    if not cmd and p['perfil'] == 'simulado':
        cmd = CMD_SIMULADO
    if not cmd:
        raise ValueError('perfil físico: falta el parámetro cmd_topic (la entrada de twist_mux asignada al equipo; no se asume /cmd_vel). '
                         'Para probar sin robot use perfil:=simulado')
    if not cmd.startswith('/') or ' ' in cmd:
        raise ValueError(f'cmd_topic {cmd!r} no es un nombre de tópico absoluto (empieza con /)')
    return cmd


# Define el nodo `maquina_pit` (rclpy se importa aquí)
def _clase_nodo():
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool, Int32, String
    from std_srvs.srv import Trigger

    import mensajes_contrato as mc
    from carrito.granprix_carrito.acople import MedidorTag, cargar_acople
    from carrito.granprix_carrito.calibracion_tramo import CalibradorTramo
    from carrito.granprix_carrito.configuracion import cargar_carrito
    from carrito.granprix_carrito.eventos_mision import RegistroEventos
    from carrito.granprix_carrito.maquina_pit import Estado, MaquinaPit
    from carrito.granprix_carrito.mision import Mision, cargar_mision
    from carrito.granprix_carrito.pose_dock import LocalizadorDock
    from carrito.granprix_carrito.transformacion_camara_dock import cargar_marcos

    # Nodo ROS 2 de la máquina del pit
    class Maquina(Node):
        # Crea publicadores, suscripciones, servicios y temporizadores
        def __init__(self):
            super().__init__('maquina_pit')
            for nombre, defecto in PARAMETROS.items():
                self.declare_parameter(nombre, defecto)
            p = {nombre: self.get_parameter(nombre).value for nombre in PARAMETROS}
            if not p['marcos_yaml']:
                raise ValueError('falta el parámetro marcos_yaml (carrito/config/marcos.yaml con el montaje medido)')
            p['cmd_topic'] = resolver_cmd_topic(p)
            self.p = p
            if p['perfil'] == 'fisico' and p['cmd_topic'] == '/cmd_vel':
                self.get_logger().warning('perfil físico publicando en /cmd_vel: confirme que es la entrada de twist_mux de este equipo y no su salida')
            mov, estimador = cargar_carrito(p['carrito_dir'], p['robot'])
            cfg_mision = cargar_mision(p['mision_yaml'] or None)
            cfg_acople = cargar_acople(p['acople_yaml'] or None, mov)
            self.equipo = cfg_mision.equipo
            self.localizador = LocalizadorDock(cargar_marcos(p['marcos_yaml']))
            medidor = MedidorTag(time.monotonic, lambda s: None, int(p['lecturas']), p['espera_s'], p['timeout_tag_s'])
            self.calibrador = CalibradorTramo(estimador)
            self.pub_cmd = self.create_publisher(Twist, p['cmd_topic'], 10)
            self.pub = {k: self.create_publisher(String, p[f'{k}_topic'], 10) for k in ('solicitud', 'evento', 'vuelta', 'telemetria', 'estado')}
            self.pub_dock = self.create_publisher(Int32, p['dock_topic'], 10)
            self.reset = self.create_client(Trigger, p['reset_service'])
            self._reset_futuro = None
            self._t_odom, self._odom, self._ruido = None, None, {}
            # eventos.jsonl: lo lee el tablero (tablero/nodo_tablero.py) y de ahí salen vueltas.csv y pits.csv.
            # eventos_path manda; si no se da, con resultados_dir se escribe en <resultados_dir>/eventos.jsonl
            ruta_eventos = p['eventos_path'] or (os.path.join(p['resultados_dir'], 'eventos.jsonl') if p['resultados_dir'] else '')
            eventos = RegistroEventos(time.time, ruta_eventos) if ruta_eventos else None
            if eventos is not None and eventos.error_escritura:
                self.get_logger().error(f"no se puede escribir {ruta_eventos}: {eventos.error_escritura}")
            self.fsm = MaquinaPit(Mision(cfg_mision), mov, cfg_acople, self.calibrador, medidor, self, self, time.monotonic,
                                  time.time, self._odom_ok, eventos, bool(p['esperar_iniciar']))
            self._ultimo = None
            self._dock, self._t_dock = None, 0.0
            for tipo, clave, cb, qos in ((Odometry, 'odom', self._on_odom, qos_profile_sensor_data),
                                         (PoseStamped, 'tag', self._on_tag, qos_profile_sensor_data),
                                         (Bool, 'enlace', self._on_enlace, 10), (String, 'turno', self._on_turno, 10),
                                         (String, 'bandera', self._on_bandera, 10), (String, 'estacion', self._on_estacion, 10),
                                         (String, 'resultado', self._on_resultado, 10)):
                self.create_subscription(tipo, p[f'{clave}_topic'], cb, qos)
            self.create_service(Trigger, '~/reiniciar', self._srv_reiniciar)
            self.create_service(Trigger, '~/parar', self._srv_parar)
            # órdenes del tablero
            for nombre in ('iniciar', 'reset_carrito', 'reiniciar_vuelta'):
                self.create_service(Trigger, f'~/{nombre}', self._srv_orden(nombre))
            self.create_timer(1.0 / p['hz'], self._tick)
            self.create_timer(1.0 / p['telemetria_hz'], self._telemetria)

        # Publica el Twist (v, w) en el tópico de mando
        def publicar(self, v, w):
            m = Twist()
            m.linear.x, m.angular.z = float(v), float(w)
            self.pub_cmd.publish(m)

        # Publica un mensaje del contrato como JSON
        def _enviar(self, canal, msg):
            self.pub[canal].publish(String(data=mc.a_json(msg)))

        # Envía la solicitud a la estación
        def solicitud(self, estacion, pose, pieza_trae):
            self._enviar('solicitud', mc.solicitud(self.equipo, estacion, pose.dx, pose.dy, pose.dth, pieza_trae))

        # Envía un evento del pit
        def evento(self, tipo, estacion):
            self._enviar('evento', mc.evento_pit(self.equipo, tipo, estacion))

        # Envía el cierre de vuelta
        def vuelta(self, numero, t_inicio, t_fin, estaciones):
            self._enviar('vuelta', mc.vuelta(self.equipo, numero, t_inicio, t_fin, estaciones))

        # Llama al reset de pose; False si no está disponible
        def pedir_reset(self):
            if not self.reset.service_is_ready():
                return False
            self._reset_futuro = self.reset.call_async(Trigger.Request())
            return True

        # Resultado del reset si ya llegó (ok, motivo); si no, None
        def resultado_reset(self):
            f = self._reset_futuro
            if f is None or not f.done():
                return None
            self._reset_futuro = None
            r = f.result()
            detalle = leer_json(r.message) or {}
            return bool(r.success), detalle.get('motivo')

        # Escribe un aviso en el log según su nivel
        def aviso(self, nivel, texto):
            log = self.get_logger()
            (log.error if nivel == 'error' else log.warning if nivel == 'aviso' else log.info)(texto)

        # Cuenta descartes y avisa 1 de cada 50
        def _avisar(self, clave, texto):
            self._ruido[clave] = self._ruido.get(clave, 0) + 1
            if self._ruido[clave] % 50 == 1:
                self.get_logger().warning(f'{texto} (ocurrencia {self._ruido[clave]})')

        # True si /odom es reciente
        def _odom_ok(self):
            return self._t_odom is not None and time.monotonic() - self._t_odom <= self.p['odom_max_s']

        # Guarda la odometría (x, y, yaw)
        def _on_odom(self, msg):
            o, pos = msg.pose.pose.orientation, msg.pose.pose.position
            try:
                self._odom = (pos.x, pos.y, yaw_de_cuaternion(o.x, o.y, o.z, o.w))
            except ValueError:
                return self._avisar('odom', 'cuaternión de /odom no unitario: se descarta')
            self._t_odom = time.monotonic()

        # Convierte la pose del tag y se la pasa a la máquina
        def _on_tag(self, msg):
            o, pos = msg.pose.orientation, msg.pose.position
            try:
                dth = dth_de_cuaternion(o.x, o.y, o.z, o.w)
                med = {'aceptada': True, 'x_m': pos.x, 'y_m': pos.y, 'z_m': pos.z, 'dth_deg': dth}
                self.fsm.recibir_tag(self.localizador.pose_desde_tag(med, self.fsm.mision.estacion))
            except ValueError:
                self._avisar('tag', '/tag/pose no válido: se descarta')

        # Pasa el estado del enlace a la máquina
        def _on_enlace(self, msg):
            self.fsm.recibir_enlace(msg.data)

        # Lee un campo tipado del JSON del mensaje
        def _campo(self, msg, clave, tipo):
            d = leer_json(msg.data)
            v = None if d is None else d.get(clave)
            if not isinstance(v, tipo) or isinstance(v, bool) != (tipo is bool):
                self._avisar(clave, f'mensaje sin {clave!r} válido: se descarta')
                return None, d
            return v, d

        # Pasa el turno autorizado
        def _on_turno(self, msg):
            v, _ = self._campo(msg, 'autorizado', bool)
            if v is not None:
                self.fsm.recibir_turno(v)

        # Pasa la bandera
        def _on_bandera(self, msg):
            v, _ = self._campo(msg, 'bandera', str)
            if v is not None:
                self.fsm.recibir_bandera(v)

        # Pasa el estado de una estación
        def _on_estacion(self, msg):
            n, d = self._campo(msg, 'estacion', int)
            if n is not None and isinstance(d.get('estado'), str):
                self.fsm.recibir_estacion(n, d['estado'])

        # Pasa el resultado de nuestro equipo
        def _on_resultado(self, msg):
            n, d = self._campo(msg, 'estacion', int)
            if n is not None and d.get('equipo') == self.equipo and isinstance(d.get('ok'), bool):
                tc = d.get('t_cambio')
                self.fsm.recibir_resultado(n, d['ok'], d.get('pieza_dejo'), d['motivo'] if isinstance(d.get('motivo'), str) else None,
                                           tc if isinstance(tc, (int, float)) and not isinstance(tc, bool) else None)

        # Servicio: reinicia la misión
        def _srv_reiniciar(self, peticion, respuesta):
            respuesta.success = self.fsm.reiniciar()
            respuesta.message = json.dumps(self.fsm.instantanea())
            return respuesta

        # Servicio: parada manual
        def _srv_parar(self, peticion, respuesta):
            self.fsm.parar()
            respuesta.success = True
            respuesta.message = json.dumps(self.fsm.instantanea())
            return respuesta

        # Servicio de una orden del tablero (llama al método del mismo nombre)
        def _srv_orden(self, nombre):
            def atender(peticion, respuesta):
                respuesta.success = bool(getattr(self.fsm, nombre)())
                respuesta.message = json.dumps(self.fsm.instantanea())
                if respuesta.success:
                    self.pub['estado'].publish(String(data=respuesta.message))
                return respuesta
            return atender

        # Ciclo de 20 Hz: avanza la máquina y publica dock y estado
        def _tick(self):
            f = self.fsm
            antes = f.estado
            f.paso()
            ahora = time.monotonic()
            # se repite: quien arranque tarde también se entera
            if f.mision.estacion != self._dock or ahora - self._t_dock >= DOCK_CADA_S:
                self._dock, self._t_dock = f.mision.estacion, ahora
                self.pub_dock.publish(Int32(data=int(self._dock)))
            if f.estado is not self._ultimo:
                self._ultimo = f.estado
                self.pub['estado'].publish(String(data=json.dumps(f.instantanea())))
            if f.estado is not antes and f.estado in (Estado.FIN, Estado.FALLA):
                self._guardar()

        # Publica la telemetría (pose por odometría y estado)
        def _telemetria(self):
            f = self.fsm
            if self._odom is None:
                return
            x, y, th = self._odom
            snap = f.instantanea()
            self._enviar('telemetria', mc.telemetria(self.equipo, x, y, th, estado=snap['estado'], vuelta=snap['vuelta'],
                                                     pieza=snap['pieza'], cd=snap['cd'], ca=snap['ca']))

        # Guarda pits.csv, paradas.csv y tramos.csv
        def _guardar(self):
            d = self.p['resultados_dir']
            if not d:
                return
            try:
                os.makedirs(d, exist_ok=True)
                self.fsm.mision.exportar_pits(os.path.join(d, 'pits.csv'))
                self.calibrador.exportar_paradas(os.path.join(d, 'paradas.csv'))
                self.calibrador.exportar_tramos(os.path.join(d, 'tramos.csv'))
            except OSError as e:
                self.get_logger().error(f'no se pudo guardar la evidencia en {d}: {e}')

        # Publica ceros varias veces
        def detener(self):
            for _ in range(5):
                self.publicar(0.0, 0.0)

    return Maquina


# Arranca el nodo y publica ceros al salir
def main(args=None):
    import rclpy
    rclpy.init(args=args)
    nodo = _clase_nodo()()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            nodo.detener()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

