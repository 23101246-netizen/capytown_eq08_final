#!/usr/bin/env python3
# Nodo ROS 2 que publica la cámara USB del carrito como sensor_msgs/Image.
# Úsalo SOLO si en el robot no hay ya un nodo que publique la imagen (revisar `ros2 topic list | grep image`).
# Dos programas no pueden abrir la misma cámara a la vez.

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

PARAMETROS = {  # parámetros del nodo y valores por defecto
    'dispositivo': '0', 'ancho': 640, 'alto': 480, 'fps': 15.0, 'image_topic': '/camera/image_raw',
    'frame_id': 'camera_optical_frame', 'fallos_max': 30,
}


# Convierte el texto del dispositivo en lo que acepta cv2.VideoCapture: un índice o una ruta
def fuente(dispositivo):
    texto = str(dispositivo).strip()
    if not texto:
        raise ValueError('dispositivo vacío: usar un índice (0) o una ruta (/dev/video0)')
    return int(texto) if texto.isdigit() else texto


# Campos de sensor_msgs/Image para un cuadro de OpenCV (BGR de 3 canales o gris)
def campos_imagen(cuadro):
    if cuadro is None or getattr(cuadro, 'ndim', 0) not in (2, 3):
        raise ValueError('cuadro vacío o con forma inesperada')
    alto, ancho = int(cuadro.shape[0]), int(cuadro.shape[1])
    if cuadro.ndim == 2:
        encoding, canales = 'mono8', 1
    elif cuadro.shape[2] == 3:
        encoding, canales = 'bgr8', 3
    else:
        raise ValueError(f'{cuadro.shape[2]} canales no soportados (1 o 3)')
    if str(cuadro.dtype) != 'uint8':
        raise ValueError(f'tipo {cuadro.dtype} no soportado (uint8)')
    datos = cuadro.tobytes() if cuadro.flags['C_CONTIGUOUS'] else cuadro.copy().tobytes()
    return {'height': alto, 'width': ancho, 'encoding': encoding, 'is_bigendian': 0, 'step': ancho * canales, 'data': datos}


# Define el nodo (rclpy se importa aquí)
def _clase_nodo():
    import cv2
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    # Nodo que lee la cámara y publica cada cuadro
    class CamaraUSB(Node):
        # Abre la cámara y crea el publicador
        def __init__(self):
            super().__init__('camara_usb')
            for nombre, defecto in PARAMETROS.items():
                self.declare_parameter(nombre, defecto)
            p = {nombre: self.get_parameter(nombre).value for nombre in PARAMETROS}
            if not 0 < float(p['fps']) <= 60:
                raise ValueError('fps fuera de rango (0, 60]')
            self.p = p
            self.cap = cv2.VideoCapture(fuente(p['dispositivo']))
            if not self.cap.isOpened():
                raise RuntimeError(f'no se pudo abrir la cámara {p["dispositivo"]!r} (¿otro nodo la tiene abierta?)')
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(p['ancho']))
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(p['alto']))
            self.cap.set(cv2.CAP_PROP_FPS, float(p['fps']))
            self.fallos = 0
            self.enviados = 0
            self.t0 = time.monotonic()
            self.pub = self.create_publisher(Image, p['image_topic'], qos_profile_sensor_data)
            self.create_timer(1.0 / float(p['fps']), self._leer)
            self.create_timer(5.0, self._informar)
            self.get_logger().info(f'cámara {p["dispositivo"]} -> {p["image_topic"]}')

        # Lee un cuadro y lo publica
        def _leer(self):
            ok, cuadro = self.cap.read()
            if not ok:
                self.fallos += 1
                if self.fallos >= int(self.p['fallos_max']):
                    self.get_logger().error(f'{self.fallos} lecturas fallidas seguidas: la cámara no responde')
                    self.fallos = 0
                return
            self.fallos = 0
            c = campos_imagen(cuadro)
            if (c['width'], c['height']) != (int(self.p['ancho']), int(self.p['alto'])) and self.enviados == 0:
                self.get_logger().warning(f'la cámara entrega {c["width"]}x{c["height"]}, no {self.p["ancho"]}x{self.p["alto"]}: '
                                          'la calibración solo vale para su resolución')
            m = Image()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.p['frame_id']
            m.height, m.width, m.encoding = c['height'], c['width'], c['encoding']
            m.is_bigendian, m.step, m.data = c['is_bigendian'], c['step'], c['data']
            self.pub.publish(m)
            self.enviados += 1

        # Informa la frecuencia real cada 5 s
        def _informar(self):
            dt = time.monotonic() - self.t0
            self.get_logger().info(f'{self.enviados / dt:.1f} cuadros/s publicados')
            self.enviados, self.t0 = 0, time.monotonic()

        # Libera la cámara
        def destroy_node(self):
            self.cap.release()
            return super().destroy_node()

    return CamaraUSB


# Arranca el nodo
def main(args=None):
    import rclpy
    rclpy.init(args=args)
    nodo = _clase_nodo()()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
