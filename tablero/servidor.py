#!/usr/bin/env python3
# Servidor web del tablero (solo biblioteca estándar: el Pi5 no tiene internet).
#   GET  /                -> panel.html          GET /datos.json -> estado actual (también /datos/datos.json)
#   POST /orden           -> {"orden": "iniciar|estop|reset_carrito|reiniciar_vuelta|declarar", "subtipo": "..."}
#   GET  /video.mjpg      -> video en vivo (MJPEG) si el nodo recibe imágenes
# En el carrito lo arranca `nodo_tablero.py`. Para probar sin robot: python3 tablero/servidor.py --simulado

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional, Sequence

CARPETA = os.path.dirname(os.path.abspath(__file__))  # tablero/
sys.path.insert(0, os.path.dirname(CARPETA))

from tablero.estado import Tablero  # noqa: E402

ESTATICOS = {'/': ('panel.html', 'text/html; charset=utf-8'), '/panel.html': ('panel.html', 'text/html; charset=utf-8'),
             '/panel.js': ('panel.js', 'text/javascript; charset=utf-8'), '/panel.css': ('panel.css', 'text/css; charset=utf-8')}
MAX_CUERPO = 2048  # bytes máximos de una orden
VIDEO_FPS = 5.0  # cuadros por segundo del video hacia el navegador
MAX_CLIENTES_VIDEO = 3  # el Pi5 no debe gastar CPU en más


# Atiende las peticiones HTTP del tablero
class Manejador(BaseHTTPRequestHandler):
    server_version = 'TableroEq08/1'
    tablero: Tablero = None  # se fija en crear_servidor

    # Sin registro por petición (serían 2 por segundo por navegador)
    def log_message(self, formato, *args):
        pass

    # Envía una respuesta completa
    def _responder(self, codigo: int, tipo: str, cuerpo: bytes) -> None:
        self.send_response(codigo)
        self.send_header('Content-Type', tipo)
        self.send_header('Content-Length', str(len(cuerpo)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(cuerpo)

    # Envía un JSON
    def _json(self, codigo: int, datos: dict) -> None:
        self._responder(codigo, 'application/json; charset=utf-8', json.dumps(datos, ensure_ascii=False, allow_nan=False).encode('utf-8'))

    # GET: archivos de la página, datos y video
    def do_GET(self):
        ruta = self.path.split('?', 1)[0]
        if ruta in ESTATICOS:
            nombre, tipo = ESTATICOS[ruta]
            with open(os.path.join(CARPETA, nombre), 'rb') as f:
                return self._responder(200, tipo, f.read())
        if ruta in ('/datos.json', '/datos/datos.json'):
            return self._json(200, self.tablero.paquete())
        if ruta == '/datos/datos.js':  # solo hace falta al abrir el archivo con doble clic
            return self._responder(200, 'text/javascript; charset=utf-8', b'')
        if ruta == '/video.mjpg':
            return self._video()
        if ruta == '/salud':
            return self._json(200, {'ok': True})
        self._json(404, {'error': 'no existe'})

    # POST /orden
    def do_POST(self):
        if self.path.split('?', 1)[0] != '/orden':
            return self._json(404, {'error': 'no existe'})
        try:
            n = int(self.headers.get('Content-Length') or 0)
        except ValueError:
            n = -1
        if not 0 < n <= MAX_CUERPO:
            return self._json(400, {'ok': False, 'mensaje': 'cuerpo vacío o demasiado grande'})
        try:
            d = json.loads(self.rfile.read(n).decode('utf-8'))
        except (UnicodeDecodeError, ValueError):
            return self._json(400, {'ok': False, 'mensaje': 'JSON inválido'})
        if not isinstance(d, dict) or not isinstance(d.get('orden'), str):
            return self._json(400, {'ok': False, 'mensaje': 'falta "orden"'})
        sub = d.get('subtipo') if isinstance(d.get('subtipo'), str) else None
        ok, mensaje = self.tablero.orden(d['orden'], sub)
        self._json(200 if ok else 409, {'ok': ok, 'mensaje': mensaje})

    # Video MJPEG: manda el último cuadro a VIDEO_FPS mientras el navegador lo pida
    def _video(self):
        t = self.tablero
        with t._lock:
            if t.clientes_video >= MAX_CLIENTES_VIDEO:
                return self._json(503, {'error': 'demasiados videos abiertos'})
            t.clientes_video += 1
        try:
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=cuadro')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            ultimo = None
            while True:
                jpeg, ts = t.ultimo_cuadro()
                if jpeg is not None and ts != ultimo:
                    ultimo = ts
                    self.wfile.write(b'--cuadro\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                    self.wfile.flush()
                time.sleep(1.0 / VIDEO_FPS)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass  # el navegador cerró
        finally:
            with t._lock:
                t.clientes_video -= 1


# Crea el servidor (no lo arranca)
def crear_servidor(tablero: Tablero, host: str = '0.0.0.0', puerto: int = 8080) -> ThreadingHTTPServer:
    manejador = type('ManejadorTablero', (Manejador,), {'tablero': tablero})
    srv = ThreadingHTTPServer((host, puerto), manejador)
    srv.daemon_threads = True
    return srv


# Arranca el servidor en un hilo; devuelve el servidor (srv.shutdown() lo detiene)
def arrancar_en_hilo(tablero: Tablero, host: str = '0.0.0.0', puerto: int = 8080) -> ThreadingHTTPServer:
    srv = crear_servidor(tablero, host, puerto)
    threading.Thread(target=srv.serve_forever, name='tablero-http', daemon=True).start()
    return srv


# ---------------------------------------------------------------- modo simulado (sin robot ni ROS)

# Acciones sobre la misión simulada (hacen lo que el nodo hace en el carrito)
class AccionesSimuladas:
    # Guarda el mundo simulado y su candado
    def __init__(self, mundo, candado: threading.Lock) -> None:
        self.m, self.candado, self.publicadas = mundo, candado, []

    def iniciar(self):
        with self.candado:
            if not self.m.fsm.iniciar():
                raise RuntimeError('la misión no está en ESPERA')

    def estop(self):
        with self.candado:
            self.m.fsm.parar('ESTOP_TABLERO')

    def reset_carrito(self):
        with self.candado:
            self.m.planta.colocar_en_dock(0.0, 0.0, 0.0, 1)  # en la pista lo hace una persona
            self.m.fsm.reset_carrito()

    def reiniciar_vuelta(self):
        with self.candado:
            self.m.planta.colocar_en_dock(0.0, 0.0, 0.0, 1)  # en la pista lo hace una persona
            if not self.m.fsm.reiniciar_vuelta():
                raise RuntimeError('la misión ya terminó')

    def publicar_intervencion(self, subtipo):
        self.publicadas.append(subtipo)


# Corre la misión simulada en tiempo real (por `ritmo`) y alimenta el tablero
def simulacion(escenario: str = 'normal', ritmo: float = 1.0, semilla: int = 0, turno_tras_s: float = 3.0):
    from tablero.datos_simulados import crear_mundo
    m = crear_mundo(escenario, semilla)
    m.fsm.esperar_iniciar = True
    candado = threading.Lock()
    acciones = AccionesSimuladas(m, candado)
    t_real0, t_sim0 = time.monotonic(), m.t

    def eventos():
        with candado:
            return m.fsm.eventos.eventos

    tablero = Tablero(acciones, eventos, m.cfg_mision, reloj=lambda: 1.7e9 + m.t, fuente='simulado', ritmo=ritmo)
    turno = {'dado': False}

    # El turno llega solo tras unos segundos, como desde Race Control
    def externos(mundo):
        dado = mundo.t - t_sim0 >= turno_tras_s * ritmo
        turno['dado'] = dado
        mundo.externos(autorizado=dado)

    def bucle():
        while True:
            objetivo = t_sim0 + (time.monotonic() - t_real0) * ritmo
            with candado:
                while m.t < objetivo:
                    m.paso(externos)
                v, w = (m.vel[-1][1], m.vel[-1][2]) if m.vel else (0.0, 0.0)
                e = m.fsm.entorno
                ests = dict(e.estaciones)
            tablero.movimiento(v, w)
            tablero.entrada(turno=turno['dado'], bandera='verde', enlace=True)
            for n, s in ests.items():
                tablero.entrada(estacion=(n, s))
            time.sleep(0.05)

    threading.Thread(target=bucle, name='simulacion', daemon=True).start()
    return tablero, acciones


# Línea de comandos
def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description='Servidor web del tablero. En el carrito se usa nodo_tablero.py; aquí, --simulado o --eventos')
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--puerto', type=int, default=8080)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument('--simulado', action='store_true', help='misión simulada en vivo; las órdenes actúan sobre ella')
    g.add_argument('--eventos', help='solo lectura de un eventos.jsonl (por ejemplo, para repasar una tanda)')
    p.add_argument('--escenario', default='normal', choices=('normal', 'aprendiendo', 'falla'))
    p.add_argument('--ritmo', type=float, default=1.0, help='segundos simulados por segundo real')
    a = p.parse_args(argv)
    if a.simulado:
        tablero, _ = simulacion(a.escenario, a.ritmo)
    else:
        from tablero.estado import LectorEventos

        class SoloLectura:
            def __getattr__(self, nombre):
                def no(*args):
                    raise RuntimeError('servidor de solo lectura (--eventos)')
                return no
        tablero = Tablero(SoloLectura(), LectorEventos(a.eventos), fuente='registro')
    srv = crear_servidor(tablero, a.host, a.puerto)
    print(f'tablero en http://{a.host}:{a.puerto}/  (Ctrl+C para salir)')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
