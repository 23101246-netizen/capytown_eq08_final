# Tablero web: estado vivo, órdenes, intervenciones, servidor HTTP y simulación en vivo (sin robot ni ROS).

import json
import os
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
from carrito.granprix_carrito.eventos_mision import Evento, RegistroEventos
from tablero import estado as te
from tablero import servidor as sv


# Acciones que solo anotan lo que se pidió
class Acciones:
    def __init__(self, falla=None):
        self.llamadas, self.publicadas, self.falla = [], [], falla

    def _hacer(self, n):
        if self.falla == n:
            raise RuntimeError('no responde')
        self.llamadas.append(n)

    def iniciar(self):
        self._hacer('iniciar')

    def estop(self):
        self._hacer('estop')

    def reset_carrito(self):
        self._hacer('reset_carrito')

    def reiniciar_vuelta(self):
        self._hacer('reiniciar_vuelta')

    def publicar_intervencion(self, subtipo):
        self.publicadas.append(subtipo)


# Evento de prueba
def ev(ts, tipo, estado=None, estacion=None, motivo=None, vuelta=1, **datos):
    return Evento(ts, tipo, estado, vuelta, estacion, motivo, datos)


# Tablero con una lista de eventos que el test cambia
def tablero(eventos=None, acciones=None, t=1000.0):
    lista = eventos if eventos is not None else []
    reloj = {'t': t}
    tb = te.Tablero(acciones or Acciones(), lambda: lista, reloj=lambda: reloj['t'])
    return tb, lista, reloj


EN_PIT_E2 = [ev(100, 'inicio', 'ESPERA', 1), ev(100, 'estado', 'MIDIENDO', 1, de='ESPERA'), ev(110, 'estado', 'NAVEGANDO', 1, de='SALIENDO'),
             ev(120, 'estado', 'MIDIENDO', 2, de='NAVEGANDO'), ev(122, 'estado', 'ACOPLANDO', 2, de='MIDIENDO')]


class TestReglas(unittest.TestCase):
    # Verifica: bandera del tablero
    def test_bandera(self):
        self.assertEqual(te.bandera_tablero('NAVEGANDO', True, 'verde', False), 'roja')  # E-stop
        self.assertEqual(te.bandera_tablero('NAVEGANDO', False, 'roja', False), 'roja')  # Race Control
        self.assertEqual(te.bandera_tablero('FIN', False, 'verde', False), 'cuadros')
        self.assertEqual(te.bandera_tablero('ACOPLANDO', False, 'verde', True), 'amarilla')
        self.assertEqual(te.bandera_tablero('NAVEGANDO', False, 'verde', False), 'verde')
        self.assertIsNone(te.bandera_tablero('ESPERA', False, 'verde', False))

    # Verifica: estados de estación con los nombres de la guía
    def test_estado_estacion(self):
        f = te.estado_estacion
        self.assertEqual(f(2, 'ACOPLANDO', 2, 'ESPERANDO', False), 'acoplando')
        self.assertEqual(f(2, 'ESPERANDO_RESULTADO', 2, 'CAMBIANDO', False), 'intercambiando')
        self.assertEqual(f(2, 'MIDIENDO', 2, 'ESPERANDO', True), 'reintento')
        self.assertEqual(f(2, 'FALLA', 2, 'ESPERANDO', False), 'falla')
        self.assertEqual(f(2, 'FALLA', 2, 'ESPERANDO', False, falla_en_pit=False), 'libre')  # E-stop camino a E2
        self.assertEqual(f(3, 'NAVEGANDO', 2, 'OFFLINE', False), 'falla')
        self.assertEqual(f(3, 'ACOPLANDO', 2, 'ESPERANDO', False), 'libre')
        self.assertEqual(f(1, 'ESPERA', None, None, False), 'libre')

    # Verifica: los reintentos se cuentan solo en el pit en curso
    def test_reintentos_pit_actual(self):
        evs = EN_PIT_E2 + [ev(125, 'rechazo', 'ESPERANDO_RESULTADO', 2), ev(125, 'estado', 'MIDIENDO', 2, de='ESPERANDO_RESULTADO')]
        self.assertEqual(te.reintentos_pit_actual(evs), 1)
        self.assertEqual(te.reintentos_pit_actual(evs + [ev(130, 'estado', 'NAVEGANDO', 2, de='SALIENDO')]), 0)
        self.assertEqual(te.reintentos_pit_actual(EN_PIT_E2), 0)


class TestOrdenes(unittest.TestCase):
    # Verifica: «Iniciar» solo con turno, sin E-stop y en espera; no cuenta como intervención
    def test_iniciar(self):
        tb, lista, _ = tablero()
        self.assertFalse(tb.paquete()['control']['puede_iniciar'])
        ok, msg = tb.orden('iniciar')
        self.assertFalse(ok)
        self.assertIn('turno', msg)
        tb.entrada(turno=True)
        self.assertTrue(tb.paquete()['control']['puede_iniciar'])
        self.assertEqual(tb.orden('iniciar'), (True, 'misión iniciada'))
        self.assertEqual(tb.acciones.llamadas, ['iniciar'])
        self.assertEqual(tb.paquete()['intervenciones']['contador'], 0)
        lista.extend(EN_PIT_E2)
        ok, msg = tb.orden('iniciar')
        self.assertFalse(ok)
        self.assertIn('ACOPLANDO', msg)

    # Verifica: acciones web después del inicio cuentan 1 por clic y se publican en evento
    def test_web_cuenta_uno_por_clic(self):
        tb, lista, reloj = tablero(list(EN_PIT_E2))
        for o in ('estop', 'reiniciar_vuelta', 'reset_carrito', 'estop'):
            self.assertTrue(tb.orden(o)[0])
            reloj['t'] += 1
        p = tb.paquete()
        self.assertEqual(p['intervenciones']['contador'], 4)
        self.assertEqual(tb.acciones.publicadas, ['web'] * 4)
        b = [x for x in p['intervenciones']['bitacora'] if x['cuenta']]
        self.assertEqual({x['origen'] for x in b}, {'web'})
        self.assertEqual(b[0]['descripcion'], 'E-stop del equipo')  # la más reciente primero
        self.assertEqual(p['metricas']['rubrica_estimada']['intervenciones'], 4)

    # Verifica: antes del inicio no cuentan (ajustes previos)
    def test_antes_del_inicio_no_cuenta(self):
        tb, _, _ = tablero()
        self.assertTrue(tb.orden('reset_carrito')[0])
        self.assertEqual(tb.paquete()['intervenciones']['contador'], 0)
        self.assertEqual(tb.acciones.publicadas, [])

    # Verifica: declarar una intervención física, de teleoperación o de software
    def test_declarar(self):
        tb, _, _ = tablero(list(EN_PIT_E2))
        self.assertTrue(tb.orden('declarar', 'software')[0])
        self.assertFalse(tb.orden('declarar', 'magia')[0])
        self.assertFalse(tb.orden('declarar')[0])
        self.assertEqual(tb.acciones.publicadas, ['software'])
        self.assertEqual(tb.acciones.llamadas, [])  # no toca el carrito
        self.assertEqual(tb.paquete()['intervenciones']['contador'], 1)

    # Verifica: E-stop deja la bandera roja y bloquea «Iniciar» hasta un reset
    def test_estop(self):
        tb, lista, _ = tablero(list(EN_PIT_E2))
        tb.entrada(turno=True, bandera='verde')
        self.assertEqual(tb.paquete()['banderas']['bandera'], 'verde')
        tb.orden('estop')
        p = tb.paquete()
        self.assertEqual((p['banderas']['bandera'], p['control']['estop'], p['control']['puede_iniciar']), ('roja', True, False))
        lista.append(ev(130, 'estado', 'ESPERA', 1, de='FALLA'))
        self.assertIn('E-stop', tb.orden('iniciar')[1])
        tb.orden('reiniciar_vuelta')
        self.assertTrue(tb.paquete()['control']['puede_iniciar'])

    # Verifica: si la orden no sale no se cuenta ni se marca el E-stop
    def test_orden_que_falla_no_cuenta(self):
        tb, _, _ = tablero(list(EN_PIT_E2), Acciones(falla='estop'))
        ok, msg = tb.orden('estop')
        self.assertFalse(ok)
        self.assertIn('no responde', msg)
        p = tb.paquete()
        self.assertEqual((p['intervenciones']['contador'], p['control']['estop']), (0, False))

    # Verifica: órdenes desconocidas
    def test_orden_desconocida(self):
        tb, _, _ = tablero()
        self.assertFalse(tb.orden('autodestruir')[0])


class TestPaquete(unittest.TestCase):
    # Verifica: cronómetro, estaciones y telemetría vieja
    def test_paquete_en_pit(self):
        tb, lista, reloj = tablero(list(EN_PIT_E2), t=150.0)
        tb.entrada(estacion=(2, 'ESPERANDO'))
        tb.movimiento(0.1, 0.0)
        tb.bateria(79, 7.9)
        p = tb.paquete()
        self.assertEqual(p['cronometro']['s'], 50.0)
        self.assertTrue(p['cronometro']['corriendo'])
        self.assertEqual(p['banderas']['estaciones'], {'1': 'libre', '2': 'acoplando', '3': 'libre', '4': 'libre'})
        self.assertEqual((p['telemetria']['v'], p['telemetria']['bateria'], p['telemetria']['bateria_cruda']), (0.1, 7.9, 79.0))
        reloj['t'] += 5.0  # sin datos nuevos
        p = tb.paquete()
        self.assertIsNone(p['telemetria']['v'])
        self.assertIsNone(p['telemetria']['bateria'])
        self.assertIsNone(p['telemetria']['video'])
        tb.cuadro(b'jpeg')
        self.assertEqual(tb.paquete()['telemetria']['video'], 'video.mjpg')

    # Verifica: tras «Reset carrito» las métricas empiezan de nuevo, pero la tanda no
    def test_reset_carrito_corta_las_metricas(self):
        lista = list(EN_PIT_E2) + [ev(130, 'orden', 'ESPERA', 1, orden='reset_carrito'), ev(130, 'estado', 'ESPERA', 1, de='FALLA')]
        tb, _, _ = tablero(lista, t=200.0)
        p = tb.paquete()
        self.assertEqual(p['metricas']['estado']['estado'], 'ESPERA')
        self.assertEqual(p['cronometro']['s'], 100.0)  # desde el primer inicio


class TestLectorEventos(unittest.TestCase):
    # Verifica: lee el archivo solo cuando cambia y tolera que aún no exista
    def test_lector(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = os.path.join(d, 'eventos.jsonl')
            le = te.LectorEventos(ruta)
            self.assertEqual(le(), [])
            r = RegistroEventos(lambda: 1.0, ruta)
            r.registrar('inicio', 'ESPERA', 1, 1)
            self.assertEqual(len(le()), 1)
            r.registrar('estado', 'MIDIENDO', 1, 1)
            self.assertEqual(len(le()), 2)
            r.cerrar()


# Petición HTTP al servidor de prueba
def pedir(url, datos=None, crudo=None):
    cuerpo = crudo if crudo is not None else (None if datos is None else json.dumps(datos).encode())
    req = urllib.request.Request(url, cuerpo, {'Content-Type': 'application/json'} if cuerpo is not None else {})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read(), r.headers
    except urllib.error.HTTPError as e:
        return e.code, e.read(), e.headers


class TestServidor(unittest.TestCase):
    # Arranca el servidor en un puerto libre
    def setUp(self):
        self.tb, self.lista, _ = tablero(list(EN_PIT_E2))
        self.srv = sv.arrancar_en_hilo(self.tb, '127.0.0.1', 0)
        self.url = f'http://127.0.0.1:{self.srv.server_address[1]}'

    def tearDown(self):
        self.srv.shutdown()
        self.srv.server_close()

    # Verifica: sirve la página sin nada externo (el Pi5 no tiene internet)
    def test_pagina_sin_recursos_externos(self):
        for ruta in ('/', '/panel.js', '/panel.css'):
            st, cuerpo, h = pedir(self.url + ruta)
            self.assertEqual(st, 200)
            self.assertNotIn(b'http://', cuerpo.replace(b'http://IP', b''))
            self.assertNotIn(b'https://', cuerpo)
        self.assertIn('text/html', pedir(self.url + '/')[2]['Content-Type'])

    # Verifica: datos.json en las dos rutas y sin caché
    def test_datos(self):
        for ruta in ('/datos.json', '/datos/datos.json?t=1'):
            st, cuerpo, h = pedir(self.url + ruta)
            d = json.loads(cuerpo)
            self.assertEqual((st, d['servidor'], d['metricas']['estado']['estado']), (200, True, 'ACOPLANDO'))
            self.assertEqual(h['Cache-Control'], 'no-store')

    # Verifica: órdenes por POST
    def test_ordenes(self):
        st, cuerpo, _ = pedir(self.url + '/orden', {'orden': 'estop'})
        self.assertEqual((st, json.loads(cuerpo)['ok']), (200, True))
        self.assertEqual(self.tb.acciones.llamadas, ['estop'])
        st, cuerpo, _ = pedir(self.url + '/orden', {'orden': 'iniciar'})
        self.assertEqual(st, 409)
        self.assertFalse(json.loads(cuerpo)['ok'])
        st, _, _ = pedir(self.url + '/orden', {'orden': 'declarar', 'subtipo': 'fisica'})
        self.assertEqual(st, 200)
        self.assertEqual(self.tb.acciones.publicadas, ['web', 'fisica'])

    # Verifica: peticiones malas
    def test_peticiones_malas(self):
        self.assertEqual(pedir(self.url + '/orden', crudo=b'no es json')[0], 400)
        self.assertEqual(pedir(self.url + '/orden', crudo=b'[1]')[0], 400)
        self.assertEqual(pedir(self.url + '/orden', crudo=b'{"orden":"' + b'x' * 3000 + b'"}')[0], 400)
        self.assertEqual(pedir(self.url + '/../servidor.py')[0], 404)
        self.assertEqual(pedir(self.url + '/estado.py')[0], 404)
        self.assertEqual(pedir(self.url + '/otra', {'orden': 'estop'})[0], 404)
        self.assertEqual(self.tb.acciones.llamadas, [])

    # Verifica: el video manda cuadros JPEG en MJPEG
    def test_video(self):
        self.tb.cuadro(b'\xff\xd8cuadro\xff\xd9')
        with urllib.request.urlopen(self.url + '/video.mjpg', timeout=5) as r:
            self.assertIn('multipart/x-mixed-replace', r.headers['Content-Type'])
            trozo = b''.join(r.readline() for _ in range(5))
        self.assertIn(b'Content-Type: image/jpeg', trozo)
        self.assertIn(b'cuadro', trozo)


class TestSimulacionEnVivo(unittest.TestCase):
    # Verifica: con la misión simulada, el ciclo completo del tablero: turno, Iniciar, E-stop, Reiniciar vuelta
    def test_ciclo_completo(self):
        tb, acc = sv.simulacion('normal', ritmo=40.0, turno_tras_s=1.0)

        def esperar(cond, s=20.0):
            fin = time.monotonic() + s
            while time.monotonic() < fin:
                p = tb.paquete()
                if cond(p):
                    return p
                time.sleep(0.02)
            self.fail(f'no se cumplió: {p["metricas"]["estado"]} {p["control"]}')

        p = tb.paquete()
        self.assertFalse(p['control']['puede_iniciar'])  # aún sin turno
        esperar(lambda p: p['control']['puede_iniciar'])
        self.assertTrue(tb.orden('iniciar')[0])
        p = esperar(lambda p: p['metricas']['estado']['estado'] == 'NAVEGANDO')
        self.assertEqual(p['banderas']['bandera'], 'verde')
        self.assertTrue(tb.orden('estop')[0])
        p = esperar(lambda p: p['metricas']['estado']['estado'] == 'FALLA')
        self.assertEqual((p['banderas']['bandera'], p['intervenciones']['contador']), ('roja', 1))
        self.assertTrue(tb.orden('reiniciar_vuelta')[0])
        p = esperar(lambda p: p['control']['puede_iniciar'])
        self.assertEqual(p['intervenciones']['contador'], 2)
        self.assertEqual(acc.publicadas, ['web', 'web'])
        self.assertTrue(tb.orden('iniciar')[0])
        esperar(lambda p: p['metricas']['estado']['estado'] not in ('ESPERA', 'FALLA'))


if __name__ == '__main__':
    unittest.main()
