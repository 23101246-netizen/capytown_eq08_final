# Genera los cinco CSV de evidencia que pide el enunciado (sección 9) a partir de lo que se graba en la tanda:
#   sensores.csv        <- bag de ROS 2 (sqlite3): /odom, /imu y la batería, a 10 Hz
#   vueltas.csv         <- eventos.jsonl de la misión (+ intervenciones.csv para contarlas por vuelta)
#   pits.csv            <- eventos.jsonl (eventos `pit`) o el pits.csv que ya guarda la misión
#   intervenciones.csv  <- anotaciones a mano (juez o web) + eventos `intervencion` vistos en MQTT
#   mensajes.csv        <- lo que se grabó del broker con mosquitto_sub (o con paho si está instalado)
#
# Solo lee archivos y escribe CSV: no publica nada en ROS ni en MQTT y no mueve el robot.
# Las columnas siguen la tabla del enunciado; los nombres exactos los revisará `validador_evidencia.py` del curso,
# que aún no tenemos (SUPUESTO: si pide otros nombres, se cambian aquí en COLUMNAS_*).
#
# Uso rápido (ver docs/evidencia_csv.md):
#   python3 evidencia/generar_csv.py todo --tanda experimentos/tanda_01 --salida evidencia_tanda_01
#   python3 evidencia/generar_csv.py revisar evidencia_tanda_01

from __future__ import annotations

import argparse
import csv
import glob
import heapq
import json
import math
import os
import re
import sqlite3
import struct
import sys
import time
from typing import Dict, Iterable, Iterator, List, Optional, Sequence, Tuple

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # raíz del repositorio
if RAIZ not in sys.path:
    sys.path.insert(0, RAIZ)

from carrito.granprix_carrito.cronometro import vueltas_desde_eventos  # noqa: E402
from carrito.granprix_carrito.eventos_mision import leer_eventos  # noqa: E402
from carrito.granprix_carrito.mision import CAMPOS_PITS  # noqa: E402

# Columnas de cada CSV (enunciado, tabla "Evidencia que se guarda")
COLUMNAS_SENSORES = ('t', 'x', 'y', 'theta', 'v', 'omega', 'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'bateria_v', 'bateria_pct')
COLUMNAS_VUELTAS = ('vuelta', 'inicio', 'fin', 'tiempo_s', 'sector1_s', 'sector2_s', 'sector3_s', 'sector4_s',
                    'intervenciones', 'valida')
COLUMNAS_PITS = CAMPOS_PITS  # las mismas que ya escribe la misión
COLUMNAS_INTERVENCIONES = ('tiempo', 'tipo', 'origen', 'descripcion', 'declarada', 'vuelta')
COLUMNAS_MENSAJES = ('t', 'direccion', 'topico', 'qos', 'retenido', 'contenido')

TOPICOS_DEFECTO = {  # tópicos del bag que se leen. SUPUESTO: confirmar con `ros2 bag info` del primer bag real
    'odom': ['/odom'],
    'imu': ['/imu'],
    'bateria': ['/battery_state', '/battery'],  # el enunciado pide /battery_state; el ROSCar publica /battery (UInt16)
}
HZ_SENSORES = 10.0  # [reto] sensores.csv a 10 Hz
EDAD_MAX_S = 0.5  # [propio] un dato más viejo que esto deja la celda vacía (no se inventa)
TIPOS_INTERVENCION = ('fisica', 'web', 'teleoperacion', 'software')  # los de Race Control (vendor/.../intervencion.py)
ORIGENES = ('web', 'juez')  # [reto] "origen (web o juez)"


class ErrorEvidencia(ValueError):
    pass


# ----------------------------------------------------------------------------------------------- CDR (sin ROS)
# Lector mínimo de CDR (lo que usa rosbag2) para los pocos mensajes que hacen falta. Así el script corre también
# en una PC sin ROS. Solo little-endian, que es lo que escribe el Pi.
class _Cdr:
    def __init__(self, datos: bytes) -> None:
        if len(datos) < 4:
            raise ErrorEvidencia('mensaje CDR vacío')
        if datos[1] not in (0x01, 0x03):  # CDR_LE / PL_CDR_LE
            raise ErrorEvidencia('mensaje CDR big-endian: no soportado')
        self.b, self.i = datos, 4

    def _al(self, n: int) -> None:
        self.i += (-(self.i - 4)) % n

    def _u(self, fmt: str, n: int):
        self._al(n)
        v = struct.unpack_from('<' + fmt, self.b, self.i)[0]
        self.i += n
        return v

    def f64(self) -> float:
        return self._u('d', 8)

    def f32(self) -> float:
        return self._u('f', 4)

    def u16(self) -> int:
        return self._u('H', 2)

    def u32(self) -> int:
        return self._u('I', 4)

    def i32(self) -> int:
        return self._u('i', 4)

    def texto(self) -> str:
        n = self.u32()
        s = self.b[self.i:self.i + n]
        self.i += n
        return s.rstrip(b'\0').decode('utf-8', 'replace')

    def saltar_f64(self, n: int) -> None:
        for _ in range(n):
            self.f64()

    def cabecera(self) -> None:  # std_msgs/Header: stamp + frame_id
        self.i32()
        self.u32()
        self.texto()


# Escritor CDR (solo para las pruebas: arma bags sintéticos)
class EscritorCdr:
    def __init__(self) -> None:
        self.b = bytearray(b'\x00\x01\x00\x00')

    def _al(self, n: int) -> None:
        self.b += b'\0' * ((-(len(self.b) - 4)) % n)

    def _p(self, fmt: str, n: int, v) -> 'EscritorCdr':
        self._al(n)
        self.b += struct.pack('<' + fmt, v)
        return self

    def f64(self, *vs: float) -> 'EscritorCdr':
        for v in vs:
            self._p('d', 8, v)
        return self

    def f32(self, *vs: float) -> 'EscritorCdr':
        for v in vs:
            self._p('f', 4, v)
        return self

    def u16(self, v: int) -> 'EscritorCdr':
        return self._p('H', 2, v)

    def u32(self, v: int) -> 'EscritorCdr':
        return self._p('I', 4, v)

    def i32(self, v: int) -> 'EscritorCdr':
        return self._p('i', 4, v)

    def texto(self, s: str) -> 'EscritorCdr':
        d = s.encode() + b'\0'
        self.u32(len(d))
        self.b += d
        return self

    def cabecera(self, t: float = 0.0, marco: str = '') -> 'EscritorCdr':
        return self.i32(int(t)).u32(int((t % 1) * 1e9)).texto(marco)

    def bytes(self) -> bytes:
        return bytes(self.b)


# nav_msgs/Odometry -> x, y, theta, v, omega
def leer_odom(datos: bytes) -> Dict[str, float]:
    c = _Cdr(datos)
    c.cabecera()
    c.texto()  # child_frame_id
    x, y, _z = c.f64(), c.f64(), c.f64()
    qx, qy, qz, qw = c.f64(), c.f64(), c.f64(), c.f64()
    c.saltar_f64(36)
    vx, _vy, _vz = c.f64(), c.f64(), c.f64()
    _wx, _wy, wz = c.f64(), c.f64(), c.f64()
    theta = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return {'x': x, 'y': y, 'theta': theta, 'v': vx, 'omega': wz}


# sensor_msgs/Imu -> aceleraciones y giro
def leer_imu(datos: bytes) -> Dict[str, float]:
    c = _Cdr(datos)
    c.cabecera()
    c.saltar_f64(4 + 9)  # orientación y su covarianza
    gx, gy, gz = c.f64(), c.f64(), c.f64()
    c.saltar_f64(9)
    ax, ay, az = c.f64(), c.f64(), c.f64()
    return {'ax': ax, 'ay': ay, 'az': az, 'gx': gx, 'gy': gy, 'gz': gz}


# Batería: sensor_msgs/BatteryState, std_msgs/Float32 o std_msgs/UInt16 (ROSCar)
def leer_bateria(tipo: str, datos: bytes) -> Dict[str, Optional[float]]:
    c = _Cdr(datos)
    if tipo.endswith('BatteryState'):
        c.cabecera()
        voltaje = c.f32()
        c.f32(), c.f32(), c.f32(), c.f32(), c.f32()  # temperatura, corriente, carga, capacidad, de diseño
        pct = c.f32()
        return {'bateria_v': voltaje, 'bateria_pct': None if math.isnan(pct) else pct * 100.0}
    if tipo.endswith('Float32'):
        return {'bateria_v': c.f32(), 'bateria_pct': None}
    if tipo.endswith('UInt16'):
        # SUPUESTO: el ROSCar publica el voltaje x10 (82 = 8,2 V). Confirmar con un voltímetro en el laboratorio.
        return {'bateria_v': c.u16() / 10.0, 'bateria_pct': None}
    raise ErrorEvidencia(f'tipo de batería no soportado: {tipo}')


# ----------------------------------------------------------------------------------------------- bag (sqlite3)
# Archivos .db3 del bag, en orden
def _db3(carpeta: str) -> List[str]:
    if os.path.isfile(carpeta) and carpeta.endswith('.db3'):
        return [carpeta]
    rutas = sorted(glob.glob(os.path.join(carpeta, '*.db3')), key=lambda r: [int(n) if n.isdigit() else n
                                                                             for n in re.split(r'(\d+)', r)])
    if not rutas:
        if glob.glob(os.path.join(carpeta, '*.mcap')):
            raise ErrorEvidencia(f'{carpeta}: el bag es mcap; grabar con `-s sqlite3` (lo hace scripts/roscar/grabar_tanda.sh)')
        raise ErrorEvidencia(f'{carpeta}: no hay archivos .db3 (¿es la carpeta del bag?)')
    return rutas


# Mensajes de un .db3, en orden de tiempo
def _mensajes_db3(ruta: str, quiero: set) -> Iterator[Tuple[float, str, str, bytes]]:
    con = sqlite3.connect(f'file:{ruta}?mode=ro', uri=True)
    try:
        tipos = {i: (n, t) for i, n, t in con.execute('SELECT id, name, type FROM topics') if n in quiero}
        if not tipos:
            return
        marcas = ','.join('?' * len(tipos))
        for tid, ts, datos in con.execute(f'SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN ({marcas}) '
                                          'ORDER BY timestamp', list(tipos)):
            n, t = tipos[tid]
            yield ts / 1e9, n, t, bytes(datos)
    finally:
        con.close()


# (tiempo s, tópico, tipo, datos) de los tópicos pedidos, en orden de tiempo de grabación (aunque el bag esté dividido)
def mensajes_bag(carpeta: str, topicos: Iterable[str]) -> Iterator[Tuple[float, str, str, bytes]]:
    quiero = set(topicos)
    return heapq.merge(*(_mensajes_db3(r, quiero) for r in _db3(carpeta)), key=lambda m: m[0])


# Tópicos que hay en el bag: nombre -> tipo
def topicos_bag(carpeta: str) -> Dict[str, str]:
    out: Dict[str, str] = {}
    for ruta in _db3(carpeta):
        con = sqlite3.connect(f'file:{ruta}?mode=ro', uri=True)
        try:
            out.update({n: t for n, t in con.execute('SELECT name, type FROM topics')})
        finally:
            con.close()
    return out


# Elige el primer tópico de la lista que esté en el bag
def _elegir(disponibles: Dict[str, str], candidatos: Sequence[str]) -> Optional[str]:
    return next((t for t in candidatos if t in disponibles), None)


# Número con pocas cifras para el CSV; vacío si no hay dato
def _num(v: Optional[float], dec: int = 4) -> str:
    return '' if v is None or (isinstance(v, float) and not math.isfinite(v)) else f'{v:.{dec}f}'


# sensores.csv: una fila cada 1/hz s con el último dato de cada sensor (si no tiene más de EDAD_MAX_S)
def generar_sensores(bag: str, salida: str, hz: float = HZ_SENSORES, topicos: Optional[Dict[str, Sequence[str]]] = None,
                     edad_max_s: float = EDAD_MAX_S) -> dict:
    topicos = {**TOPICOS_DEFECTO, **(topicos or {})}
    hay = topicos_bag(bag)
    elegidos = {k: _elegir(hay, v) for k, v in topicos.items()}
    if elegidos['odom'] is None:
        raise ErrorEvidencia(f'el bag no tiene odometría ({", ".join(topicos["odom"])}); tópicos: {", ".join(sorted(hay))}')
    usados = {t: k for k, t in elegidos.items() if t}
    ultimo: Dict[str, Tuple[float, Dict[str, Optional[float]]]] = {}
    paso = 1.0 / hz
    filas, t_sig, malos = 0, None, 0
    os.makedirs(os.path.dirname(os.path.abspath(salida)), exist_ok=True)
    with open(salida, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(COLUMNAS_SENSORES)

        def volcar(hasta: float) -> None:
            nonlocal t_sig, filas
            while t_sig is not None and t_sig <= hasta:
                fila: Dict[str, Optional[float]] = {}
                for clave, (ts, vals) in ultimo.items():
                    if t_sig - ts <= edad_max_s:
                        fila.update(vals)
                if 'x' in fila:  # sin odometría reciente no se escribe la fila
                    w.writerow([f'{t_sig:.3f}'] + [_num(fila.get(c), 2 if c.startswith('bateria') else 4)
                                                   for c in COLUMNAS_SENSORES[1:]])
                    filas += 1
                t_sig = round(t_sig + paso, 6)

        for ts, top, tipo, datos in mensajes_bag(bag, usados):
            clave = usados[top]
            try:
                vals = leer_odom(datos) if clave == 'odom' else leer_imu(datos) if clave == 'imu' else leer_bateria(tipo, datos)
            except (ErrorEvidencia, struct.error):
                malos += 1
                continue
            volcar(ts - 1e-9)  # las filas anteriores a este mensaje usan lo que había antes
            if clave == 'odom' and t_sig is None:
                t_sig = math.ceil(ts * hz) / hz
            ultimo[clave] = (ts, vals)
        if ultimo.get('odom'):
            volcar(ultimo['odom'][0])
    return {'archivo': salida, 'filas': filas, 'topicos': {k: v for k, v in elegidos.items()}, 'mensajes_ilegibles': malos}


# ----------------------------------------------------------------------------------------------- intervenciones
# Lee un intervenciones.csv (el que se llena a mano o uno generado)
def leer_intervenciones(ruta: str) -> List[dict]:
    if not ruta or not os.path.exists(ruta):
        return []
    with open(ruta, newline='', encoding='utf-8') as f:
        filas = list(csv.DictReader(f))
    for i, r in enumerate(filas, 2):
        try:
            r['tiempo'] = float(r['tiempo'])
        except (KeyError, TypeError, ValueError):
            raise ErrorEvidencia(f'{ruta}:{i}: tiempo inválido {r.get("tiempo")!r}')
        if r.get('origen') not in ORIGENES:
            raise ErrorEvidencia(f'{ruta}:{i}: origen debe ser web o juez, no {r.get("origen")!r}')
    return filas


# Anota una intervención al final del CSV (lo usa quien lleva la cuenta durante la tanda)
def anotar_intervencion(ruta: str, tipo: str, origen: str, descripcion: str, declarada: bool = True,
                        tiempo: Optional[float] = None) -> dict:
    if tipo not in TIPOS_INTERVENCION:
        raise ErrorEvidencia(f'tipo debe ser uno de {", ".join(TIPOS_INTERVENCION)}')
    if origen not in ORIGENES:
        raise ErrorEvidencia('origen debe ser web o juez')
    fila = {'tiempo': f'{time.time() if tiempo is None else tiempo:.3f}', 'tipo': tipo, 'origen': origen,
            'descripcion': descripcion, 'declarada': 'true' if declarada else 'false', 'vuelta': ''}
    nuevo = not os.path.exists(ruta) or os.path.getsize(ruta) == 0
    os.makedirs(os.path.dirname(os.path.abspath(ruta)), exist_ok=True)
    with open(ruta, 'a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=COLUMNAS_INTERVENCIONES)
        if nuevo:
            w.writeheader()
        w.writerow(fila)
    return fila


# Intervenciones que el carrito publicó en granprix/eqNN/evento (vienen de mensajes.csv)
def intervenciones_desde_mensajes(filas_mensajes: Iterable[dict]) -> List[dict]:
    out = []
    for m in filas_mensajes:
        if not re.fullmatch(r'granprix/eq\d+/evento', m.get('topico', '')):
            continue
        try:
            d = json.loads(m.get('contenido') or '')
        except ValueError:
            continue
        if not isinstance(d, dict) or d.get('tipo') != 'intervencion':
            continue
        sub = d.get('subtipo', '')
        t = d.get('ts')
        out.append({'tiempo': float(t) if isinstance(t, (int, float)) and not isinstance(t, bool) else float(m['t']),
                    'tipo': sub, 'origen': 'web', 'descripcion': f'declarada por el equipo ({sub})',
                    'declarada': 'true' if d.get('declarada', True) else 'false', 'vuelta': ''})
    return out


# Vuelta de una hora: la primera vuelta que aún no terminó a esa hora (el traslado E4 -> E1 cuenta en la siguiente)
def _vuelta_de(t: float, vueltas: Sequence[Tuple[int, float, float]]) -> Optional[int]:
    return next((n for n, _ini, fin in sorted(vueltas, key=lambda v: v[2]) if t <= fin), None)


# intervenciones.csv: anotaciones a mano + las publicadas, ordenadas y sin repetidas, con su vuelta
def generar_intervenciones(salida: str, manuales: Sequence[dict] = (), de_mensajes: Sequence[dict] = (),
                           vueltas: Sequence[Tuple[int, float, float]] = ()) -> List[dict]:
    vistas, out = set(), []
    for r in sorted([*manuales, *de_mensajes], key=lambda r: float(r['tiempo'])):
        clave = (round(float(r['tiempo']), 2), r.get('tipo'), r.get('origen'))
        if clave in vistas:
            continue
        vistas.add(clave)
        n = _vuelta_de(float(r['tiempo']), vueltas)
        out.append({**{c: r.get(c, '') for c in COLUMNAS_INTERVENCIONES}, 'tiempo': f'{float(r["tiempo"]):.3f}',
                    'vuelta': '' if n is None else n})
    _escribir(salida, COLUMNAS_INTERVENCIONES, out)
    return out


# ----------------------------------------------------------------------------------------------- vueltas y pits
# Escribe un CSV con encabezado fijo
def _escribir(ruta: str, columnas: Sequence[str], filas: Iterable[dict]) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(ruta)), exist_ok=True)
    tmp = ruta + '.tmp'
    with open(tmp, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=columnas, extrasaction='ignore')
        w.writeheader()
        for r in filas:
            w.writerow({k: '' if v is None else v for k, v in r.items()})
    os.replace(tmp, ruta)


# vueltas.csv desde los eventos; cuenta las intervenciones de cada vuelta
def generar_vueltas(eventos_jsonl: str, salida: str, intervenciones: Sequence[dict] = ()) -> List[dict]:
    vt = vueltas_desde_eventos(leer_eventos(eventos_jsonl))
    rangos = [(v.numero, v.t_inicio, v.t_fin) for v in vt]
    cuenta: Dict[int, int] = {}
    for r in intervenciones:
        n = _vuelta_de(float(r['tiempo']), rangos)
        if n is not None:
            cuenta[n] = cuenta.get(n, 0) + 1
    filas = [{'vuelta': v.numero, 'inicio': f'{v.t_inicio:.3f}', 'fin': f'{v.t_fin:.3f}', 'tiempo_s': _num(v.duracion, 2),
              **{f'sector{i}_s': _num(s, 2) for i, s in enumerate(v.sectores, 1)},
              'intervenciones': cuenta.get(v.numero, 0), 'valida': 'true' if v.valida else 'false'} for v in vt]
    _escribir(salida, COLUMNAS_VUELTAS, filas)
    return filas


# (número, inicio, fin) de cada vuelta cerrada
def rangos_vueltas(eventos_jsonl: Optional[str]) -> List[Tuple[int, float, float]]:
    if not eventos_jsonl or not os.path.exists(eventos_jsonl):
        return []
    return [(v.numero, v.t_inicio, v.t_fin) for v in vueltas_desde_eventos(leer_eventos(eventos_jsonl))]


# pits.csv desde los eventos `pit` (una fila por parada, la última si se repite)
def generar_pits(eventos_jsonl: str, salida: str) -> List[dict]:
    filas: Dict[Tuple[int, int], dict] = {}
    for e in leer_eventos(eventos_jsonl):
        if e.tipo == 'pit' and e.datos.get('vuelta') is not None and e.datos.get('estacion') is not None:
            filas[(e.datos['vuelta'], e.datos['estacion'])] = e.datos
    out = [filas[k] for k in sorted(filas)]
    _escribir(salida, COLUMNAS_PITS, out)
    return out


# ----------------------------------------------------------------------------------------------- mensajes MQTT
# Plantillas de mqtt.yaml como expresiones regulares -> quién publica
def _quien_publica() -> List[Tuple[re.Pattern, str]]:
    try:
        from integracion.mqtt_config import cargar_mqtt
        cfg = cargar_mqtt()
    except Exception:  # sin PyYAML o sin archivo: no se clasifica
        return []
    out = []
    for t in cfg.topicos.values():
        rx = re.escape(t.plantilla).replace(r'\{eq\}', f'{cfg.equipo:02d}').replace(r'\{n\}', r'\d+')
        out.append((re.compile(rx + '$'), t.publica))
    return out


# 'publicado' si lo escribe nuestro carrito, 'recibido' si lo escribe otro, '' si no se sabe
def direccion(topico: str, reglas: Optional[List[Tuple[re.Pattern, str]]] = None) -> str:
    for rx, quien in (reglas if reglas is not None else _quien_publica()):
        if rx.match(topico):
            return 'publicado' if quien == 'carrito' else 'recibido'
    return ''


# Convierte la salida de `mosquitto_sub -v -F '%U\t%t\t%q\t%r\t%p'` en filas de mensajes.csv
def mensajes_desde_mosquitto(lineas: Iterable[str]) -> Tuple[List[dict], int]:
    reglas, out, malas = _quien_publica(), [], 0
    for ln in lineas:
        ln = ln.rstrip('\r\n')
        if not ln:
            continue
        partes = ln.split('\t', 4)
        try:
            t = float(partes[0])
            fila = {'t': f'{t:.3f}', 'topico': partes[1], 'qos': int(partes[2]), 'retenido': partes[3] in ('1', 'true'),
                    'contenido': partes[4] if len(partes) > 4 else ''}
        except (ValueError, IndexError):
            malas += 1
            continue
        fila['retenido'] = 'true' if fila['retenido'] else 'false'
        fila['direccion'] = direccion(fila['topico'], reglas)
        out.append(fila)
    return out, malas


# Lee un mensajes.csv ya generado
def leer_mensajes(ruta: str) -> List[dict]:
    if not ruta or not os.path.exists(ruta):
        return []
    with open(ruta, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


# Graba el broker con paho-mqtt (si está instalado) hasta Ctrl+C. Solo se suscribe: no publica nada.
def grabar_mqtt(host: str, puerto: int, salida: str, usuario: Optional[str] = None, clave: Optional[str] = None,
                filtro: str = '#') -> int:
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        print('paho-mqtt no está instalado. Usa mosquitto_sub (ver docs/evidencia_csv.md):\n'
              f"  mosquitto_sub -h {host} -p {puerto} -t '{filtro}' -v -F '%U\\t%t\\t%q\\t%r\\t%p' > mensajes_crudo.txt",
              file=sys.stderr)
        return 2
    reglas = _quien_publica()
    os.makedirs(os.path.dirname(os.path.abspath(salida)), exist_ok=True)
    f = open(salida, 'a', newline='', encoding='utf-8')
    w = csv.DictWriter(f, fieldnames=COLUMNAS_MENSAJES)
    if f.tell() == 0:
        w.writeheader()

    def al_mensaje(_c, _u, m) -> None:
        w.writerow({'t': f'{time.time():.3f}', 'direccion': direccion(m.topic, reglas), 'topico': m.topic, 'qos': m.qos,
                    'retenido': 'true' if m.retain else 'false', 'contenido': m.payload.decode('utf-8', 'replace')})
        f.flush()

    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)  # paho >= 2
    except AttributeError:
        c = mqtt.Client()
    if usuario:
        c.username_pw_set(usuario, clave)
    c.on_message = al_mensaje
    c.on_connect = lambda cl, *_a: cl.subscribe(filtro, qos=1)
    c.connect(host, puerto)
    print(f'Grabando {filtro} de {host}:{puerto} en {salida}. Ctrl+C para terminar.')
    try:
        c.loop_forever()
    except KeyboardInterrupt:
        pass
    finally:
        c.disconnect()
        f.close()
    return 0


# ----------------------------------------------------------------------------------------------- revisar
MINIMOS = {  # archivo -> (columnas, filas mínimas)
    'sensores.csv': (COLUMNAS_SENSORES, 1),
    'vueltas.csv': (COLUMNAS_VUELTAS, 1),
    'pits.csv': (('vuelta', 'estacion', 't_llegada', 't_pit_s', 'err_pos_pre_m', 'err_ang_pre_deg', 'err_pos_post_m',
                  'err_ang_post_deg', 'reintentos', 'cd', 'ca', 'pieza_esperada', 'pieza_recibida'), 1),
    'intervenciones.csv': (('tiempo', 'tipo', 'origen', 'descripcion'), 0),  # 0 filas = 0 intervenciones (lo ideal)
    'mensajes.csv': (('t', 'topico', 'contenido'), 1),
}


# Revisa que estén los cinco CSV con sus columnas; devuelve (fallas, avisos)
def revisar(carpeta: str, vueltas: int = 4, hz: float = HZ_SENSORES) -> Tuple[List[str], List[str]]:
    fallas, avisos = [], []
    for nombre, (cols, minimo) in MINIMOS.items():
        ruta = os.path.join(carpeta, nombre)
        if not os.path.exists(ruta):
            fallas.append(f'{nombre}: falta')
            continue
        with open(ruta, newline='', encoding='utf-8') as f:
            r = csv.DictReader(f)
            cab, filas = r.fieldnames or [], list(r)
        faltan = [c for c in cols if c not in cab]
        if faltan:
            fallas.append(f'{nombre}: faltan columnas {", ".join(faltan)}')
        if len(filas) < minimo:
            fallas.append(f'{nombre}: sin filas')
        if nombre == 'vueltas.csv' and len(filas) != vueltas:
            avisos.append(f'vueltas.csv: {len(filas)} vueltas (se esperan {vueltas})')
        if nombre == 'pits.csv' and len(filas) != 4 * vueltas:
            avisos.append(f'pits.csv: {len(filas)} paradas (se esperan {4 * vueltas})')
        if nombre == 'sensores.csv' and len(filas) > 1 and not faltan:
            ts = [float(x['t']) for x in filas]
            dur = ts[-1] - ts[0]
            real = (len(ts) - 1) / dur if dur > 0 else 0.0
            if real < 0.9 * hz:
                avisos.append(f'sensores.csv: {real:.1f} Hz efectivos (hay huecos sin odometría; se piden {hz:g} Hz)')
            for col in ('ax', 'bateria_v'):
                if all(not x[col] for x in filas):
                    avisos.append(f'sensores.csv: columna {col} vacía (¿se grabó ese tópico?)')
        if nombre == 'mensajes.csv' and filas and not any(x.get('direccion') == 'publicado' for x in filas):
            avisos.append('mensajes.csv: no hay nada publicado por el carrito')
    return fallas, avisos


# ----------------------------------------------------------------------------------------------- todo
# Busca en la carpeta de la tanda los archivos de entrada (el primero que exista)
def _buscar(tanda: str, *patrones: str) -> Optional[str]:
    for p in patrones:
        hallados = sorted(glob.glob(os.path.join(tanda, p), recursive=True))
        if hallados:
            return hallados[0]
    return None


# Genera los cinco CSV desde la carpeta de una tanda. Lo que falta se informa; no se inventa.
def generar_todo(tanda: str, salida: str, hz: float = HZ_SENSORES) -> dict:
    os.makedirs(salida, exist_ok=True)
    inf: Dict[str, str] = {}
    eventos = _buscar(tanda, 'eventos.jsonl', '**/eventos.jsonl')
    bag = _buscar(tanda, 'bags/*/metadata.yaml', 'bags/**/metadata.yaml', '**/metadata.yaml', '**/*.db3')
    crudo = _buscar(tanda, 'mensajes_crudo.txt', '**/mensajes_crudo.txt')
    mensajes_csv = _buscar(tanda, 'mqtt/mensajes.csv', '**/mensajes_mqtt.csv')
    manual = _buscar(tanda, 'intervenciones_manual.csv', '**/intervenciones_manual.csv')
    pits_mision = _buscar(tanda, '**/resultados/pits.csv')
    rangos = rangos_vueltas(eventos)

    # mensajes
    msgs: List[dict] = []
    if crudo:
        with open(crudo, encoding='utf-8', errors='replace') as f:
            msgs, malas = mensajes_desde_mosquitto(f)
        _escribir(os.path.join(salida, 'mensajes.csv'), COLUMNAS_MENSAJES, msgs)
        inf['mensajes.csv'] = f'{len(msgs)} mensajes desde {crudo}' + (f' ({malas} líneas ilegibles)' if malas else '')
    elif mensajes_csv:
        msgs = leer_mensajes(mensajes_csv)
        _escribir(os.path.join(salida, 'mensajes.csv'), COLUMNAS_MENSAJES, msgs)
        inf['mensajes.csv'] = f'{len(msgs)} mensajes desde {mensajes_csv}'
    else:
        inf['mensajes.csv'] = 'PENDIENTE: no hay mensajes_crudo.txt (grabación de mosquitto_sub)'

    # intervenciones (antes que vueltas, que las cuenta)
    interv = generar_intervenciones(os.path.join(salida, 'intervenciones.csv'), leer_intervenciones(manual),
                                    intervenciones_desde_mensajes(msgs), rangos)
    inf['intervenciones.csv'] = f'{len(interv)} intervenciones' + ('' if manual else ' (no hay intervenciones_manual.csv: '
                                                                   'si el juez marcó alguna, anotarla)')

    # vueltas y pits
    if eventos:
        n = len(generar_vueltas(eventos, os.path.join(salida, 'vueltas.csv'), interv))
        inf['vueltas.csv'] = f'{n} vueltas desde {eventos}'
        p = len(generar_pits(eventos, os.path.join(salida, 'pits.csv')))
        inf['pits.csv'] = f'{p} paradas desde {eventos}'
    else:
        inf['vueltas.csv'] = 'PENDIENTE: no hay eventos.jsonl de la misión'
        inf['pits.csv'] = 'PENDIENTE: no hay eventos.jsonl de la misión'
    if (not eventos or inf['pits.csv'].startswith('0 ')) and pits_mision:
        with open(pits_mision, newline='', encoding='utf-8') as f:
            filas = list(csv.DictReader(f))
        _escribir(os.path.join(salida, 'pits.csv'), COLUMNAS_PITS, filas)
        inf['pits.csv'] = f'{len(filas)} paradas copiadas de {pits_mision}'

    # sensores
    if bag:
        carpeta_bag = os.path.dirname(bag)
        r = generar_sensores(carpeta_bag, os.path.join(salida, 'sensores.csv'), hz)
        inf['sensores.csv'] = (f'{r["filas"]} filas desde {carpeta_bag} (odom={r["topicos"]["odom"]}, imu={r["topicos"]["imu"]}, '
                               f'batería={r["topicos"]["bateria"]})')
    else:
        inf['sensores.csv'] = 'PENDIENTE: no hay bag (carpeta con metadata.yaml y .db3)'
    return inf


# ----------------------------------------------------------------------------------------------- línea de órdenes
def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description='Genera los cinco CSV de evidencia (sensores, vueltas, pits, intervenciones, '
                                            'mensajes). Solo lee archivos: no mueve el robot.')
    sub = p.add_subparsers(dest='orden', required=True)

    a = sub.add_parser('todo', help='los cinco CSV desde la carpeta de una tanda')
    a.add_argument('--tanda', required=True, help='carpeta con eventos.jsonl, bags/, mensajes_crudo.txt...')
    a.add_argument('--salida', required=True)
    a.add_argument('--hz', type=float, default=HZ_SENSORES)

    a = sub.add_parser('sensores', help='sensores.csv desde un bag')
    a.add_argument('--bag', required=True)
    a.add_argument('--salida', default='sensores.csv')
    a.add_argument('--hz', type=float, default=HZ_SENSORES)
    a.add_argument('--odom', nargs='+')
    a.add_argument('--imu', nargs='+')
    a.add_argument('--bateria', nargs='+')

    a = sub.add_parser('vueltas', help='vueltas.csv desde eventos.jsonl')
    a.add_argument('--eventos', required=True)
    a.add_argument('--intervenciones', help='intervenciones.csv para contarlas por vuelta')
    a.add_argument('--salida', default='vueltas.csv')

    a = sub.add_parser('pits', help='pits.csv desde eventos.jsonl')
    a.add_argument('--eventos', required=True)
    a.add_argument('--salida', default='pits.csv')

    a = sub.add_parser('anotar', help='anota una intervención (durante la tanda)')
    a.add_argument('--archivo', default='intervenciones_manual.csv')
    a.add_argument('--tipo', required=True, choices=TIPOS_INTERVENCION)
    a.add_argument('--origen', required=True, choices=ORIGENES)
    a.add_argument('--descripcion', required=True)
    a.add_argument('--no-declarada', action='store_true', help='el juez la vio y el equipo no la declaró')
    a.add_argument('--tiempo', type=float, help='hora Unix (por defecto, ahora)')

    a = sub.add_parser('mensajes', help='mensajes.csv desde la salida de mosquitto_sub')
    a.add_argument('--crudo', required=True, help="archivo de mosquitto_sub -F '%%U\\t%%t\\t%%q\\t%%r\\t%%p' (- = entrada)")
    a.add_argument('--salida', default='mensajes.csv')

    a = sub.add_parser('grabar-mqtt', help='graba el broker en mensajes.csv con paho-mqtt (solo se suscribe)')
    a.add_argument('--host', required=True)
    a.add_argument('--puerto', type=int, default=1883)
    a.add_argument('--usuario')
    a.add_argument('--clave-env', default='GRANPRIX_MQTT_CLAVE')
    a.add_argument('--salida', default='mensajes.csv')

    a = sub.add_parser('revisar', help='comprueba que estén los cinco CSV con sus columnas')
    a.add_argument('carpeta')
    a.add_argument('--vueltas', type=int, default=4)

    args = p.parse_args(argv)
    try:
        if args.orden == 'todo':
            for k, v in generar_todo(args.tanda, args.salida, args.hz).items():
                print(f'{k:20s} {v}')
            fallas, avisos = revisar(args.salida)
            for t in avisos:
                print('AVISO ', t)
            for t in fallas:
                print('FALLA ', t)
            return 1 if fallas else 0
        if args.orden == 'sensores':
            tops = {k: getattr(args, k) for k in ('odom', 'imu', 'bateria') if getattr(args, k)}
            r = generar_sensores(args.bag, args.salida, args.hz, tops)
            print(f'{r["filas"]} filas en {args.salida}; tópicos: {r["topicos"]}')
            return 0 if r['filas'] else 1
        if args.orden == 'vueltas':
            n = generar_vueltas(args.eventos, args.salida, leer_intervenciones(args.intervenciones))
            print(f'{len(n)} vueltas en {args.salida}')
            return 0
        if args.orden == 'pits':
            print(f'{len(generar_pits(args.eventos, args.salida))} paradas en {args.salida}')
            return 0
        if args.orden == 'anotar':
            fila = anotar_intervencion(args.archivo, args.tipo, args.origen, args.descripcion, not args.no_declarada, args.tiempo)
            print(f'anotada: {fila}')
            return 0
        if args.orden == 'mensajes':
            if args.crudo == '-':
                filas, malas = mensajes_desde_mosquitto(sys.stdin)
            else:
                with open(args.crudo, encoding='utf-8', errors='replace') as f:
                    filas, malas = mensajes_desde_mosquitto(f)
            _escribir(args.salida, COLUMNAS_MENSAJES, filas)
            print(f'{len(filas)} mensajes en {args.salida}' + (f' ({malas} líneas ilegibles)' if malas else ''))
            return 0
        if args.orden == 'grabar-mqtt':
            return grabar_mqtt(args.host, args.puerto, args.salida, args.usuario, os.environ.get(args.clave_env))
        if args.orden == 'revisar':
            fallas, avisos = revisar(args.carpeta, args.vueltas)
            for t in avisos:
                print('AVISO ', t)
            for t in fallas:
                print('FALLA ', t)
            if not fallas:
                print('OK: están los cinco CSV')
            return 1 if fallas else 0
    except (ErrorEvidencia, OSError, sqlite3.Error) as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 1
    return 2


if __name__ == '__main__':
    sys.exit(main())
