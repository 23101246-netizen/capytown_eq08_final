# Pruebas de evidencia/generar_csv.py con una tanda simulada (misión simulada + bag sintético + MQTT sintético).

import csv
import io
import json
import math
import os
import sqlite3
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
from carrito.granprix_carrito.eventos_mision import RegistroEventos
from evidencia import generar_csv as g
from simulacion.mision_simulada import Mundo

T0 = 1.7e9 + 1000.0  # hora Unix del inicio de la tanda simulada (Mundo arranca en t=1000)


# nav_msgs/Odometry en CDR
def odom_cdr(t, x, y, th, v, w):
    e = g.EscritorCdr().cabecera(t, 'odom').texto('base_link')
    e.f64(x, y, 0.0, 0.0, 0.0, math.sin(th / 2), math.cos(th / 2)).f64(*([0.0] * 36))
    return e.f64(v, 0.0, 0.0, 0.0, 0.0, w).f64(*([0.0] * 36)).bytes()


# sensor_msgs/Imu en CDR
def imu_cdr(t, ax, gz):
    e = g.EscritorCdr().cabecera(t, 'imu').f64(0, 0, 0, 1).f64(*([0.0] * 9))
    return e.f64(0.0, 0.0, gz).f64(*([0.0] * 9)).f64(ax, 0.0, 9.8).f64(*([0.0] * 9)).bytes()


# sensor_msgs/BatteryState en CDR (los campos que se leen y los que siguen)
def bateria_cdr(t, voltaje, pct):
    e = g.EscritorCdr().cabecera(t, 'bat').f32(voltaje, 25.0, -1.0, 1.0, 2.0, 2.0, pct)
    return e.bytes() + bytes([0, 0, 0, 1])


# Bag sqlite3 con los mensajes dados: {tópico: (tipo, [(t, bytes)])}
def crear_bag(carpeta, topicos, nombre='bag_0.db3'):
    os.makedirs(carpeta, exist_ok=True)
    con = sqlite3.connect(os.path.join(carpeta, nombre))
    con.execute('CREATE TABLE IF NOT EXISTS topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, '
                'offered_qos_profiles TEXT)')
    con.execute('CREATE TABLE IF NOT EXISTS messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)')
    for i, (top, (tipo, msgs)) in enumerate(topicos.items(), 1):
        con.execute('INSERT INTO topics VALUES (?,?,?,?,?)', (i, top, tipo, 'cdr', ''))
        con.executemany('INSERT INTO messages(topic_id, timestamp, data) VALUES (?,?,?)',
                        ((i, int(round(t * 1e9)), d) for t, d in msgs))
    con.commit()
    con.close()
    Path(carpeta, 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n')


# Lee un CSV como lista de diccionarios
def leer(ruta):
    with open(ruta, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


# Bag típico del ROSCar: odom a 20 Hz, imu a 50 Hz, /battery UInt16
def bag_roscar(carpeta, t0, dur, hueco=None):
    odom = [(t0 + k / 20, odom_cdr(t0 + k / 20, 0.1 * k / 20, 0.0, 0.0, 0.1, 0.0)) for k in range(int(dur * 20))
            if not (hueco and hueco[0] <= k / 20 < hueco[1])]
    imu = [(t0 + k / 50, imu_cdr(t0 + k / 50, 0.05, 0.01)) for k in range(int(dur * 50))]
    bat = [(t0 + k * 0.2, g.EscritorCdr().u16(82).bytes()) for k in range(int(dur * 5))]
    crear_bag(carpeta, {'/odom': ('nav_msgs/msg/Odometry', odom), '/imu': ('sensor_msgs/msg/Imu', imu),
                        '/battery': ('std_msgs/msg/UInt16', bat)})


class PruebasCdr(unittest.TestCase):
    # Verifica: la odometría se decodifica con yaw desde el cuaternión
    def test_odom(self):
        d = g.leer_odom(odom_cdr(5.5, 1.25, -0.5, math.radians(90), 0.18, -0.7))
        self.assertAlmostEqual(d['x'], 1.25)
        self.assertAlmostEqual(d['y'], -0.5)
        self.assertAlmostEqual(d['theta'], math.radians(90))
        self.assertAlmostEqual(d['v'], 0.18)
        self.assertAlmostEqual(d['omega'], -0.7)

    # Verifica: la IMU da aceleraciones y giro en su lugar
    def test_imu(self):
        d = g.leer_imu(imu_cdr(1.0, 0.3, 0.4))
        self.assertEqual((d['ax'], d['az'], d['gz']), (0.3, 9.8, 0.4))

    # Verifica: batería de los tres tipos
    def test_bateria(self):
        self.assertAlmostEqual(g.leer_bateria('sensor_msgs/msg/BatteryState', bateria_cdr(1, 7.9, 0.5))['bateria_v'], 7.9, 5)
        self.assertAlmostEqual(g.leer_bateria('sensor_msgs/msg/BatteryState', bateria_cdr(1, 7.9, 0.5))['bateria_pct'], 50.0)
        self.assertEqual(g.leer_bateria('std_msgs/msg/UInt16', g.EscritorCdr().u16(82).bytes())['bateria_v'], 8.2)
        self.assertAlmostEqual(g.leer_bateria('std_msgs/msg/Float32', g.EscritorCdr().f32(8.1).bytes())['bateria_v'], 8.1, 5)
        with self.assertRaises(g.ErrorEvidencia):
            g.leer_bateria('std_msgs/msg/String', b'\x00\x01\x00\x00')

    # Verifica: big-endian y mensajes vacíos se rechazan
    def test_rechaza(self):
        with self.assertRaises(g.ErrorEvidencia):
            g.leer_imu(b'\x00\x00\x00\x00' + b'\0' * 400)
        with self.assertRaises(g.ErrorEvidencia):
            g.leer_odom(b'')


class PruebasSensores(unittest.TestCase):
    def setUp(self):
        self._d = tempfile.TemporaryDirectory()
        self.d = self._d.name

    def tearDown(self):
        self._d.cleanup()

    # Verifica: 10 Hz exactos, columnas del enunciado y valores de cada sensor
    def test_diez_hz(self):
        bag_roscar(os.path.join(self.d, 'bag'), T0, 30.0)
        r = g.generar_sensores(os.path.join(self.d, 'bag'), os.path.join(self.d, 'sensores.csv'))
        filas = leer(os.path.join(self.d, 'sensores.csv'))
        self.assertEqual(tuple(filas[0]), g.COLUMNAS_SENSORES)
        self.assertEqual(r['topicos'], {'odom': '/odom', 'imu': '/imu', 'bateria': '/battery'})
        ts = [float(f['t']) for f in filas]
        self.assertTrue(all(abs(b - a - 0.1) < 1e-6 for a, b in zip(ts, ts[1:])))
        self.assertAlmostEqual(len(filas), 300, delta=2)
        f = filas[100]
        self.assertAlmostEqual(float(f['x']), (float(f['t']) - T0) * 0.1, delta=0.006)  # el último odom (20 Hz)
        self.assertEqual((f['v'], f['ax'], f['gz'], f['bateria_v'], f['bateria_pct']), ('0.1000', '0.0500', '0.0100', '8.20', ''))

    # Verifica: en un hueco de odometría no se inventan filas
    def test_hueco_sin_filas(self):
        bag_roscar(os.path.join(self.d, 'bag'), T0, 20.0, hueco=(5.0, 10.0))
        g.generar_sensores(os.path.join(self.d, 'bag'), os.path.join(self.d, 'sensores.csv'))
        ts = [float(f['t']) - T0 for f in leer(os.path.join(self.d, 'sensores.csv'))]
        self.assertFalse(any(5.6 < t < 10.0 for t in ts))
        self.assertAlmostEqual(len(ts), 200 - 45, delta=3)

    # Verifica: sin odometría falla con un mensaje que lista los tópicos
    def test_sin_odom(self):
        crear_bag(os.path.join(self.d, 'bag'), {'/imu': ('sensor_msgs/msg/Imu', [(T0, imu_cdr(T0, 0, 0))])})
        with self.assertRaisesRegex(g.ErrorEvidencia, '/imu'):
            g.generar_sensores(os.path.join(self.d, 'bag'), os.path.join(self.d, 's.csv'))

    # Verifica: carpeta sin bag y bag mcap dan errores claros
    def test_sin_bag(self):
        with self.assertRaisesRegex(g.ErrorEvidencia, 'db3'):
            g.generar_sensores(self.d, os.path.join(self.d, 's.csv'))
        Path(self.d, 'x.mcap').write_bytes(b'')
        with self.assertRaisesRegex(g.ErrorEvidencia, 'mcap'):
            g.generar_sensores(self.d, os.path.join(self.d, 's.csv'))

    # Verifica: bag dividido en dos .db3 y /battery_state preferido a /battery
    def test_bag_dividido_y_battery_state(self):
        b = os.path.join(self.d, 'bag')
        mitad = [(T0 + k / 20, odom_cdr(0, k, 0, 0, 0, 0)) for k in range(100)]
        resto = [(T0 + 5 + k / 20, odom_cdr(0, 100 + k, 0, 0, 0, 0)) for k in range(100)]
        bs = [(T0 + k, bateria_cdr(0, 8.0, 0.9)) for k in range(10)]
        crear_bag(b, {'/odom': ('nav_msgs/msg/Odometry', mitad), '/battery_state': ('sensor_msgs/msg/BatteryState', bs)}, 'bag_0.db3')
        crear_bag(b, {'/odom': ('nav_msgs/msg/Odometry', resto)}, 'bag_1.db3')
        r = g.generar_sensores(b, os.path.join(self.d, 's.csv'))
        filas = leer(os.path.join(self.d, 's.csv'))
        self.assertEqual(r['topicos']['bateria'], '/battery_state')
        self.assertAlmostEqual(len(filas), 100, delta=2)
        self.assertEqual(filas[5]['bateria_pct'], '90.00')


# Tanda simulada completa: eventos.jsonl de la misión, bag, MQTT crudo e intervención anotada
def tanda_simulada(d):
    reloj = {'m': None}
    eventos = RegistroEventos(lambda: 1.7e9 + reloj['m'].t, os.path.join(d, 'resultados', 'eventos.jsonl'))
    m = Mundo(escalas_ini=(1.01, 1.09), eventos=eventos)
    reloj['m'] = m
    m.correr()
    eventos.cerrar()
    t_fin = 1.7e9 + m.t
    bag_roscar(os.path.join(d, 'bags', 'tanda'), T0, min(t_fin - T0, 900.0))
    t_v2 = (m.puerto.vueltas[1][1] + m.puerto.vueltas[1][2]) / 2  # mitad de la vuelta 2
    lineas = [
        f'{T0 + 1:.6f}\tgranprix/carrera/estado\t1\t1\t{{"estado":"EN_CURSO"}}',
        f'{T0 + 2:.6f}\tgranprix/eq08/telemetria\t0\t0\t{{"x":0.1,"y":0.0}}',
        f'{T0 + 3:.6f}\tgranprix/estacion/1/solicitud\t1\t0\t{{"equipo":8,"dock":1}}',
        f'{t_v2:.6f}\tgranprix/eq08/evento\t1\t0\t' + json.dumps({'v': 1, 'ts': t_v2, 'equipo': 8, 'tipo': 'intervencion',
                                                               'subtipo': 'web', 'declarada': True}),
        'línea rota',
    ]
    Path(d, 'mensajes_crudo.txt').write_text('\n'.join(lineas) + '\n', encoding='utf-8')
    g.anotar_intervencion(os.path.join(d, 'intervenciones_manual.csv'), 'fisica', 'juez', 'se empujó el carro en E3',
                          declarada=False, tiempo=m.puerto.vueltas[2][1] + 5)
    return m


class PruebasTanda(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._d = tempfile.TemporaryDirectory()
        cls.tanda = os.path.join(cls._d.name, 'tanda')
        cls.salida = os.path.join(cls._d.name, 'evidencia')
        cls.m = tanda_simulada(cls.tanda)
        with redirect_stdout(io.StringIO()):
            cls.rc = g.main(['todo', '--tanda', cls.tanda, '--salida', cls.salida])

    @classmethod
    def tearDownClass(cls):
        cls._d.cleanup()

    def csv(self, nombre):
        return leer(os.path.join(self.salida, nombre))

    # Verifica: salen los cinco y la revisión no da fallas
    def test_cinco_csv(self):
        self.assertEqual(self.rc, 0)
        self.assertEqual(sorted(os.listdir(self.salida)), sorted(g.MINIMOS))
        self.assertEqual(g.revisar(self.salida)[0], [])

    # Verifica: vueltas.csv coincide con las vueltas que publicó la misión y cuenta intervenciones
    def test_vueltas(self):
        filas = self.csv('vueltas.csv')
        self.assertEqual(len(filas), 4)
        self.assertEqual(tuple(filas[0]), g.COLUMNAS_VUELTAS)
        for f, (n, ini, fin) in zip(filas, [v[:3] for v in self.m.puerto.vueltas]):
            self.assertEqual(int(f['vuelta']), n)
            self.assertAlmostEqual(float(f['tiempo_s']), fin - ini, delta=0.01)
            self.assertAlmostEqual(sum(float(f[f'sector{i}_s']) for i in range(1, 5)), float(f['tiempo_s']), delta=0.03)
            self.assertEqual(f['valida'], 'true')
        self.assertEqual([f['intervenciones'] for f in filas], ['0', '1', '1', '0'])

    # Verifica: pits.csv tiene 16 paradas con las columnas de la misión
    def test_pits(self):
        filas = self.csv('pits.csv')
        self.assertEqual(len(filas), 16)
        self.assertEqual([(int(f['vuelta']), int(f['estacion'])) for f in filas[:5]], [(1, 1), (1, 2), (1, 3), (1, 4), (2, 1)])
        self.assertTrue(all(f['t_pit_s'] and f['err_pos_pre_m'] for f in filas))

    # Verifica: intervenciones de las dos fuentes, ordenadas y con su vuelta
    def test_intervenciones(self):
        filas = self.csv('intervenciones.csv')
        self.assertEqual([(f['origen'], f['tipo'], f['declarada'], f['vuelta']) for f in filas],
                         [('web', 'web', 'true', '2'), ('juez', 'fisica', 'false', '3')])

    # Verifica: mensajes con dirección según quién publica el tópico; la línea rota se descarta
    def test_mensajes(self):
        filas = self.csv('mensajes.csv')
        self.assertEqual(len(filas), 4)
        self.assertEqual([f['direccion'] for f in filas], ['recibido', 'publicado', 'publicado', 'publicado'])
        self.assertEqual(filas[0]['retenido'], 'true')
        self.assertEqual(json.loads(filas[3]['contenido'])['tipo'], 'intervencion')

    # Verifica: sensores.csv cubre la tanda a 10 Hz
    def test_sensores(self):
        filas = self.csv('sensores.csv')
        self.assertGreater(len(filas), 1000)
        self.assertEqual(g.revisar(self.salida)[1], [])


class PruebasFaltantes(unittest.TestCase):
    # Verifica: sin nada grabado, dice qué falta y sale con 1
    def test_tanda_vacia(self):
        with tempfile.TemporaryDirectory() as d:
            inf = g.generar_todo(d, os.path.join(d, 'out'))
            for k in ('mensajes.csv', 'vueltas.csv', 'pits.csv', 'sensores.csv'):
                self.assertIn('PENDIENTE', inf[k])
            fallas, _ = g.revisar(os.path.join(d, 'out'))
            self.assertEqual(sorted(f.split(':')[0] for f in fallas), ['mensajes.csv', 'pits.csv', 'sensores.csv', 'vueltas.csv'])
            with redirect_stdout(io.StringIO()):
                self.assertEqual(g.main(['todo', '--tanda', d, '--salida', os.path.join(d, 'out')]), 1)

    # Verifica: sin eventos, se copia el pits.csv que guardó la misión
    def test_copia_pits_de_la_mision(self):
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, 'resultados'))
            g._escribir(os.path.join(d, 'resultados', 'pits.csv'), g.COLUMNAS_PITS, [{'vuelta': 1, 'estacion': 1}])
            inf = g.generar_todo(d, os.path.join(d, 'out'))
            self.assertIn('copiadas', inf['pits.csv'])
            self.assertEqual(len(leer(os.path.join(d, 'out', 'pits.csv'))), 1)

    # Verifica: columnas faltantes y pocas vueltas se informan
    def test_revisar_columnas(self):
        with tempfile.TemporaryDirectory() as d:
            for nombre, (cols, _) in g.MINIMOS.items():
                g._escribir(os.path.join(d, nombre), cols, [{c: '1' for c in cols}])
            g._escribir(os.path.join(d, 'vueltas.csv'), ('vuelta',), [{'vuelta': 1}])
            fallas, avisos = g.revisar(d)
            self.assertTrue(any('vueltas.csv: faltan columnas' in f for f in fallas))
            self.assertTrue(any('1 vueltas' in a for a in avisos))


class PruebasIntervenciones(unittest.TestCase):
    # Verifica: anotar valida tipo y origen y crea el encabezado una sola vez
    def test_anotar(self):
        with tempfile.TemporaryDirectory() as d:
            r = os.path.join(d, 'i.csv')
            g.anotar_intervencion(r, 'fisica', 'juez', 'a', tiempo=10.0)
            g.anotar_intervencion(r, 'web', 'web', 'b, con coma', tiempo=11.0)
            self.assertEqual([f['descripcion'] for f in leer(r)], ['a', 'b, con coma'])
            with self.assertRaises(g.ErrorEvidencia):
                g.anotar_intervencion(r, 'empujon', 'juez', 'x')
            with self.assertRaises(g.ErrorEvidencia):
                g.anotar_intervencion(r, 'fisica', 'publico', 'x')
            with redirect_stdout(io.StringIO()):
                self.assertEqual(g.main(['anotar', '--archivo', r, '--tipo', 'software', '--origen', 'web',
                                         '--descripcion', 'reinicio del nodo']), 0)
            self.assertEqual(len(leer(r)), 3)

    # Verifica: un CSV a mano con origen inválido se rechaza con la línea
    def test_csv_manual_malo(self):
        with tempfile.TemporaryDirectory() as d:
            r = os.path.join(d, 'i.csv')
            Path(r).write_text('tiempo,tipo,origen,descripcion\n12,fisica,otro,x\n', encoding='utf-8')
            with self.assertRaisesRegex(g.ErrorEvidencia, ':2:'):
                g.leer_intervenciones(r)

    # Verifica: repetidas (QoS 1) se cuentan una vez; fuera de toda vuelta queda sin vuelta
    def test_repetidas(self):
        with tempfile.TemporaryDirectory() as d:
            a = {'tiempo': 5.0, 'tipo': 'web', 'origen': 'web', 'descripcion': 'x'}
            out = g.generar_intervenciones(os.path.join(d, 'i.csv'), [a], [dict(a)], [(1, 0.0, 4.0)])
            self.assertEqual(len(out), 1)
            self.assertEqual(out[0]['vuelta'], '')


class PruebasLinea(unittest.TestCase):
    # Verifica: subcomando mensajes desde archivo y grabar-mqtt sin paho no se cuelga
    def test_mensajes_y_grabar(self):
        with tempfile.TemporaryDirectory() as d:
            crudo = os.path.join(d, 'c.txt')
            Path(crudo).write_text('1.5\tgranprix/eq08/vuelta\t1\t0\t{"numero":1}\n', encoding='utf-8')
            with redirect_stdout(io.StringIO()):
                self.assertEqual(g.main(['mensajes', '--crudo', crudo, '--salida', os.path.join(d, 'm.csv')]), 0)
            self.assertEqual(leer(os.path.join(d, 'm.csv'))[0]['direccion'], 'publicado')
            try:
                import paho.mqtt.client  # noqa: F401
            except ImportError:
                with redirect_stderr(io.StringIO()) as err:
                    self.assertEqual(g.main(['grabar-mqtt', '--host', '127.0.0.1']), 2)
                self.assertIn('mosquitto_sub', err.getvalue())

    # Verifica: errores de archivo salen con 1 y mensaje, sin traza
    def test_error(self):
        with tempfile.TemporaryDirectory() as d, redirect_stderr(io.StringIO()) as err:
            self.assertEqual(g.main(['sensores', '--bag', d]), 1)
        self.assertIn('ERROR', err.getvalue())


if __name__ == '__main__':
    unittest.main()
