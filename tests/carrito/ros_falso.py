# Sustituto mínimo de rclpy y de los mensajes para probar los nodos sin ROS.

import sys
import types


# Objeto con atributos arbitrarios
class Ns:
    # Guarda los campos como atributos
    def __init__(self, **kw):
        self.__dict__.update(kw)


# Vector con los campos dados en 0
def vector(*campos):
    return Ns(**{c: 0.0 for c in campos})


# Sustituto de TransformStamped
class TransformStamped:
    # Crea los campos vacíos
    def __init__(self):
        self.header = Ns(stamp=None, frame_id='')
        self.child_frame_id = ''
        self.transform = Ns(translation=vector('x', 'y', 'z'), rotation=vector('x', 'y', 'z', 'w'))


# Sustituto de PoseStamped
class PoseStamped:
    # Crea los campos vacíos
    def __init__(self):
        self.header = Ns(stamp=None, frame_id='')
        self.pose = Ns(position=vector('x', 'y', 'z'), orientation=vector('x', 'y', 'z', 'w'))


# Mensaje con un dato
class Mensaje:
    # Guarda el dato
    def __init__(self, data=None):
        self.data = data


# Mensajes de log recogidos
class Registro:
    # Listas de info, advertencias y errores
    def __init__(self):
        self.info, self.advertencias, self.errores = [], [], []


# Logger que guarda los mensajes
class Logger:
    # Guarda el registro
    def __init__(self, reg):
        self.reg = reg

    # Guarda un mensaje de info
    def info(self, t):
        self.reg.info.append(t)

    # Guarda una advertencia
    def warning(self, t):
        self.reg.advertencias.append(t)

    # Guarda un error
    def error(self, t):
        self.reg.errores.append(t)


# Publicador que guarda lo publicado
class Publicador:
    # Lista de mensajes enviados
    def __init__(self):
        self.enviados = []
        self.suscriptores = 1

    # Guarda el mensaje
    def publish(self, m):
        self.enviados.append(m)

    # Número de suscriptores
    def get_subscription_count(self):
        return self.suscriptores


# Futuro de una llamada a servicio
class Futuro:
    # Sin resultado todavía
    def __init__(self):
        self.listo, self.valor = False, None

    # True si ya hay resultado
    def done(self):
        return self.listo

    # Valor del resultado
    def result(self):
        return self.valor


# Cliente de servicio falso
class Cliente:
    # Disponible y sin llamadas
    def __init__(self):
        self.disponible, self.llamadas = True, []

    # True si el servicio está disponible
    def service_is_ready(self):
        return self.disponible

    # Registra la llamada y devuelve su futuro
    def call_async(self, peticion):
        f = Futuro()
        self.llamadas.append(f)
        return f


# Sustituto de Twist
class Twist:
    # Velocidades lineal y angular en cero
    def __init__(self):
        self.linear, self.angular = vector('x', 'y', 'z'), vector('x', 'y', 'z')


# Reloj ROS falso
class Reloj:
    # Guarda el nodo
    def __init__(self, nodo):
        self.nodo = nodo

    # Hora actual del nodo
    def now(self):
        ns = self.nodo.ns
        return Ns(nanoseconds=ns, to_msg=lambda: Ns(sec=ns // 10 ** 9, nanosec=ns % 10 ** 9))


# Nodo ROS falso que registra sus interfaces
class Node:
    sobrescribe = {}

    # Crea las listas de interfaces
    def __init__(self, nombre):
        self.nombre, self._params, self.subs, self.servicios, self.timers, self.pubs = nombre, {}, [], [], [], []
        self.ns, self.reg = 0, Registro()

    # Declara un parámetro (con valor de prueba si lo hay)
    def declare_parameter(self, n, d):
        self._params[n] = Ns(value=Node.sobrescribe.get(n, d))

    # Devuelve un parámetro
    def get_parameter(self, n):
        return self._params[n]

    # Registra una suscripción
    def create_subscription(self, tipo, topico, cb, qos):
        self.subs.append((tipo, topico, cb))

    # Registra un servicio
    def create_service(self, tipo, nombre, cb):
        self.servicios.append((tipo, nombre, cb))

    # Registra un temporizador
    def create_timer(self, periodo, cb):
        self.timers.append((periodo, cb))

    # Crea un cliente de servicio falso
    def create_client(self, tipo, nombre):
        c = Cliente()
        self.clientes = getattr(self, 'clientes', []) + [(tipo, nombre, c)]
        return c

    # Crea un publicador falso
    def create_publisher(self, tipo, topico, qos):
        p = Publicador()
        self.pubs.append((tipo, topico, p))
        return p

    # Reloj del nodo
    def get_clock(self):
        return Reloj(self)

    # Logger del nodo
    def get_logger(self):
        return Logger(self.reg)

    # Nombre del nodo
    def get_name(self):
        return self.nombre

    def get_namespace(self):
        # Espacio de nombres
        return '/'

    # Sin otros publicadores
    def get_publishers_info_by_topic(self, topico):
        return []

    # No hace nada
    def destroy_node(self):
        pass

    # Publicador de un tópico
    def publicador(self, topico):
        return next(p for _, t, p in self.pubs if t == topico)

    # Callback suscrito a un tópico
    def callback(self, topico):
        return next(cb for _, t, cb in self.subs if t == topico)


# Difusor de TF falso
class Difusor:
    # Lista de transformaciones enviadas
    def __init__(self, nodo):
        self.enviados = []

    # Guarda la transformación
    def sendTransform(self, t):
        self.enviados.append(t)


# módulos que se sustituyen
NOMBRES = ('rclpy', 'rclpy.node', 'rclpy.qos', 'rclpy.signals', 'geometry_msgs', 'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg', 'std_msgs',
           'std_msgs.msg', 'std_srvs', 'std_srvs.srv', 'sensor_msgs', 'sensor_msgs.msg', 'tf2_ros')


# Instala los módulos rclpy falsos
def instalar():
    # Crea un módulo falso
    def modulo(nombre, **atributos):
        m = types.ModuleType(nombre)
        m.__dict__.update(atributos)
        sys.modules[nombre] = m
    modulo('rclpy', init=lambda args=None, **kw: None, spin=lambda n: None, spin_once=lambda n, timeout_sec=0: None,
           ok=lambda: True, shutdown=lambda: None)
    modulo('rclpy.signals', SignalHandlerOptions=Ns(NO=0))
    modulo('rclpy.node', Node=Node)
    modulo('rclpy.qos', qos_profile_sensor_data='SENSOR')
    modulo('geometry_msgs')
    modulo('geometry_msgs.msg', PoseStamped=PoseStamped, TransformStamped=TransformStamped, Twist=Twist)
    modulo('nav_msgs')
    modulo('nav_msgs.msg', Odometry=type('Odometry', (), {}))
    modulo('sensor_msgs')
    modulo('sensor_msgs.msg', Image=type('Image', (), {}))
    modulo('std_msgs')
    modulo('std_msgs.msg', Int32=type('Int32', (Mensaje,), {}), String=type('String', (Mensaje,), {}),
           Bool=type('Bool', (Mensaje,), {}))
    modulo('std_srvs')
    modulo('std_srvs.srv', Trigger=type('Trigger', (), {'Request': type('Request', (), {})}))
    modulo('tf2_ros', TransformBroadcaster=Difusor)


# Quita los módulos falsos
def desinstalar(*modulos_nodo):
    for m in NOMBRES + tuple(modulos_nodo):
        sys.modules.pop(m, None)
    Node.sobrescribe = {}

