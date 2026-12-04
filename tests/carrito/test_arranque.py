# Pruebas del arranque repetible.

import contextlib
import importlib
import io
import os
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'scripts' / 'roscar_v01'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import ros_falso as rf
from ros_falso import Node

from carrito import arranque as ar

SIM = str(RAIZ / 'carrito' / 'config' / 'marcos_sim.yaml')  # marcos de simulación
NODOS = {}  # módulos de los nodos


# Instala rclpy falso e importa los nodos
def setUpModule():
    rf.instalar()
    for nombre in ('estacion_falsa', 'camara_apriltag_node', 'nodo_reset_pose', 'tag_emulado'):
        NODOS[nombre] = importlib.import_module(f'carrito.nodos.{nombre}')
    NODOS['adaptador'] = importlib.import_module('carrito.granprix_carrito.adaptador_ros')
    NODOS['tablero'] = importlib.import_module('tablero.nodo_tablero')


# Desinstala el rclpy falso
def tearDownModule():
    rf.desinstalar(*(f'carrito.nodos.{n}' for n in ('estacion_falsa', 'camara_apriltag_node', 'nodo_reset_pose', 'tag_emulado')),
                   'carrito.granprix_carrito.adaptador_ros', 'tablero.nodo_tablero')


# Convierte un texto a bool, número o texto
def valor(texto):
    if texto in ('true', 'false'):
        return texto == 'true'
    for tipo in (int, float):
        try:
            return tipo(texto)
        except ValueError:
            pass
    return texto


# Parámetros -p de un proceso
def parametros(proceso):
    c = proceso.cmd
    resto = list(c[c.index('--ros-args') + 1:]) if '--ros-args' in c else []
    assert resto[::2] == ['-p'] * (len(resto) // 2), resto
    return {k: valor(v) for k, v in (x.split(':=', 1) for x in resto[1::2])}


# Procesos por nombre
def por_nombre(lista):
    return {p.nombre: p for p in lista}


ROBOT = dict(cmd_topic='/mux/entrada_equipo', camara_yaml='cam.yaml', tamano_mm=60.0)  # argumentos mínimos del modo robot


# Pruebas de ordenes
class TestOrdenes(unittest.TestCase):
    # Verifica: pc arma tag emulado estacion falsa reset y mision en ese orden
    def test_pc_arma_tag_emulado_estacion_falsa_reset_y_mision_en_ese_orden(self):
        lista = ar.procesos('pc', carpeta='/tmp/x')
        self.assertEqual([p.nombre for p in lista], ['estacion_falsa', 'tag_emulado', 'reset', 'mision'])
        m = parametros(por_nombre(lista)['mision'])
        self.assertEqual((m['perfil'], m['marcos_yaml'], m['resultados_dir']), ('simulado', SIM, '/tmp/x/resultados'))
        self.assertNotIn('cmd_topic', m)  # el simulador del docente escucha en /cmd_vel (valor por defecto)
        self.assertEqual(parametros(por_nombre(lista)['estacion_falsa'])['autoiniciar_s'], 20.0)
        self.assertEqual(parametros(por_nombre(lista)['tag_emulado']), {'marcos_yaml': SIM, 'publicar_dock': False})

    # Verifica: robot arma camara sin tag id reset y mision con el mando explicito
    def test_robot_arma_camara_sin_tag_id_reset_y_mision_con_el_mando_explicito(self):
        lista = ar.procesos('robot', carpeta='/tmp/x', **ROBOT)
        self.assertEqual([p.nombre for p in lista], ['camara', 'reset', 'mision'])
        cam = parametros(por_nombre(lista)['camara'])
        self.assertNotIn('tag_id', cam)  # sigue a /pit/dock: mide las 4 estaciones
        self.assertEqual((cam['camara_yaml'], cam['tamano_mm']), ('cam.yaml', 60.0))
        m = parametros(por_nombre(lista)['mision'])
        self.assertEqual((m['perfil'], m['cmd_topic']), ('fisico', '/mux/entrada_equipo'))
        self.assertTrue(m['marcos_yaml'].endswith('marcos.yaml') and 'sim' not in m['marcos_yaml'])
        self.assertEqual(lista[-1].nombre, 'mision')

    # Verifica: robot con estacion falsa no da el turno por si sola
    def test_robot_con_estacion_falsa_no_da_el_turno_por_si_sola(self):
        lista = ar.procesos('robot', carpeta='/tmp/x', con_estacion_falsa=True, **ROBOT)
        self.assertEqual(lista[0].nombre, 'estacion_falsa')
        self.assertLess(parametros(lista[0])['autoiniciar_s'], 0)
        self.assertEqual(parametros(ar.procesos('robot', carpeta='/tmp/x', con_estacion_falsa=True, autoiniciar_s=5.0, **ROBOT)[0])['autoiniciar_s'], 5.0)

    # Verifica: robot falla si falta el mando la camara o el tamano
    def test_robot_falla_si_falta_el_mando_la_camara_o_el_tamano(self):
        for quita in ('cmd_topic', 'camara_yaml', 'tamano_mm'):
            kw = {k: v for k, v in ROBOT.items() if k != quita}
            with self.assertRaises(ValueError, msg=quita):
                ar.procesos('robot', carpeta='/tmp/x', **kw)
        with self.assertRaises(ValueError):
            ar.procesos('robot', carpeta='/tmp/x', **{**ROBOT, 'cmd_topic': 'sin_barra'})
        with self.assertRaises(ValueError):
            ar.procesos('robot', carpeta='/tmp/x', **{**ROBOT, 'tamano_mm': 0.0})
        with self.assertRaises(ValueError):
            ar.procesos('laboratorio', carpeta='/tmp/x')

    # Verifica: pc acepta un mando distinto y una mision propia
    def test_pc_acepta_un_mando_distinto_y_una_mision_propia(self):
        m = parametros(por_nombre(ar.procesos('pc', carpeta='/tmp/x', cmd_topic='/sim/cmd', mision_yaml='m.yaml'))['mision'])
        self.assertEqual((m['cmd_topic'], m['mision_yaml']), ('/sim/cmd', 'm.yaml'))

    # Verifica: los modos de falla de la estacion falsa pasan tal cual
    def test_los_modos_de_falla_de_la_estacion_falsa_pasan_tal_cual(self):
        f = parametros(ar.procesos('pc', carpeta='/tmp/x', modo_estacion='falla_manipulacion', estacion_modo=2, t_cambio_s=4.0)[0])
        self.assertEqual((f['modo'], f['estacion_modo'], f['t_cambio_s']), ('falla_manipulacion', 2, 4.0))

    # Verifica: cada parametro existe en su nodo
    def test_cada_parametro_existe_en_su_nodo(self):
        propios = {'estacion_falsa': NODOS['estacion_falsa'].PARAMETROS, 'camara': NODOS['camara_apriltag_node'].PARAMETROS,
                   'reset': NODOS['nodo_reset_pose'].PARAMETROS, 'tag_emulado': NODOS['tag_emulado'].PARAMETROS,
                   'mision': NODOS['adaptador'].PARAMETROS, 'tablero': NODOS['tablero'].PARAMETROS}
        casos = (ar.procesos('pc', carpeta='/tmp/x', mision_yaml='m.yaml'), ar.procesos('robot', carpeta='/tmp/x', con_estacion_falsa=True,
                                                                                       mision_yaml='m.yaml', **ROBOT),
                 ar.procesos('robot', carpeta='/tmp/x', mision_yaml='m.yaml', con_tablero=True, **ROBOT))
        for lista in casos:
            for p in lista:
                desconocidos = set(parametros(p)) - set(propios[p.nombre])
                self.assertEqual(desconocidos, set(), msg=p.nombre)
                self.assertTrue(Path(p.cmd[1]).is_file(), msg=p.cmd[1])

    # Verifica: los parametros de pc hacen arrancar los nodos reales con el rclpy sustituto
    def test_los_parametros_de_pc_hacen_arrancar_los_nodos_reales_con_el_rclpy_sustituto(self):
        self.addCleanup(lambda: setattr(Node, 'sobrescribe', {}))
        with tempfile.TemporaryDirectory() as d:
            lista = por_nombre(ar.procesos('pc', carpeta=d))
            publicados = {}
            for nombre, modulo in (('mision', 'adaptador'), ('estacion_falsa', 'estacion_falsa'), ('tag_emulado', 'tag_emulado')):
                Node.sobrescribe = parametros(lista[nombre])
                with mock.patch('time.monotonic', lambda: 1000.0):
                    nodo = NODOS[modulo]._clase_nodo()()
                publicados[nombre] = {t for _, t, _ in nodo.pubs}
        self.assertIn('/cmd_vel', publicados['mision'])  # perfil simulado: el del simulador del docente
        self.assertIn('/tag/pose', publicados['tag_emulado'])
        self.assertIn('/granprix/turno', publicados['estacion_falsa'])

    # Verifica: con --tablero la misión espera «Iniciar» y ambos usan el mismo eventos.jsonl y el mismo mando
    def test_con_tablero(self):
        lista = por_nombre(ar.procesos('robot', carpeta='/tmp/x', con_tablero=True, puerto_tablero=8081, **ROBOT))
        m, t = parametros(lista['mision']), parametros(lista['tablero'])
        self.assertEqual((m['esperar_iniciar'], m['eventos_path']), (True, '/tmp/x/resultados/eventos.jsonl'))
        self.assertEqual((t['eventos_path'], t['cmd_topic'], t['puerto']), (m['eventos_path'], m['cmd_topic'], 8081))
        self.assertEqual(ar.procesos('robot', carpeta='/tmp/x', con_tablero=True, **ROBOT)[-1].nombre, 'mision')  # la misión, al final
        self.assertNotIn('tablero', por_nombre(ar.procesos('robot', carpeta='/tmp/x', **ROBOT)))

    # Verifica: los parametros de robot sin marcos medidos no arrancan la mision
    def test_los_parametros_de_robot_sin_marcos_medidos_no_arrancan_la_mision(self):
        lista = por_nombre(ar.procesos('robot', carpeta='/tmp/x', **ROBOT))
        Node.sobrescribe = parametros(lista['mision'])
        self.addCleanup(lambda: setattr(Node, 'sobrescribe', {}))
        with self.assertRaisesRegex(ValueError, 'falta medir'):
            NODOS['adaptador']._clase_nodo()()


# Pruebas de entorno
class TestEntorno(unittest.TestCase):
    # Verifica: siempre el mismo dominio y solo local
    def test_siempre_el_mismo_dominio_y_solo_local(self):
        e = ar.entorno({'ROS_DOMAIN_ID': '3', 'ROS_LOCALHOST_ONLY': '0', 'OTRA': 'x'})
        self.assertEqual((e['ROS_DOMAIN_ID'], e['ROS_LOCALHOST_ONLY'], e['OTRA']), ('8', '1', 'x'))


# Guion de Python que duerme
def dormir(codigo='', extra=''):
    return f'import sys, time\n{extra}\n{codigo}\ntime.sleep(60)'


MARCADOR = ('import signal, sys, time\n'  # guion que anota la hora al recibir SIGINT
            'def h(*a):\n    open(sys.argv[1], "w").write(str(time.monotonic()))\n    sys.exit(0)\n'
            'signal.signal(signal.SIGINT, h)\ntime.sleep(60)\n')


# Pruebas de ejecucion
class TestEjecucion(unittest.TestCase):
    # Proceso de prueba con un guion
    def proc(self, nombre, guion, *args):
        return ar.Proceso(nombre, (sys.executable, '-c', guion, *args))

    # Verifica: si un nodo muere al arrancar se detiene todo y se muestra su registro
    def test_si_un_nodo_muere_al_arrancar_se_detiene_todo_y_se_muestra_su_registro(self):
        salida = []
        with tempfile.TemporaryDirectory() as d:
            lista = [self.proc('largo', dormir()), self.proc('malo', 'import sys; print("boom: falta marcos_yaml"); sys.exit(3)')]
            t0 = time.monotonic()
            rc = ar.ejecutar(lista, Path(d), espera_s=5.0, sondeo_s=0.05, esperas=(1.0, 0.5, 0.5), salida=salida.append)
            self.assertEqual(rc, 1)
            self.assertLess(time.monotonic() - t0, 8.0)
            texto = '\n'.join(salida)
            self.assertIn('FALLA: malo terminó al arrancar con código 3', texto)
            self.assertIn('boom: falta marcos_yaml', texto)
            self.assertTrue((Path(d) / 'logs' / 'largo.log').exists())
        self.assertEqual(salida[-1], 'todo detenido')

    # Verifica: al parar se detiene primero la mision con sigint
    def test_al_parar_se_detiene_primero_la_mision_con_sigint(self):
        with tempfile.TemporaryDirectory() as d:
            marcas = {n: os.path.join(d, f'{n}.t') for n in ('estacion', 'camara', 'mision')}
            lista = [self.proc(n, MARCADOR, marcas[n]) for n in ('estacion', 'camara', 'mision')]
            parar = threading.Event()
            threading.Timer(1.0, parar.set).start()
            rc = ar.ejecutar(lista, Path(d), espera_s=0.1, sondeo_s=0.05, esperas=(3.0, 1.0, 1.0), parar=parar, salida=lambda *_: None)
            self.assertEqual(rc, 0)
            t = {n: float(Path(ruta).read_text()) for n, ruta in marcas.items()}  # todos recibieron SIGINT (no SIGTERM)
            self.assertLessEqual(t['mision'], t['camara'])
            self.assertLessEqual(t['camara'], t['estacion'])

    # Verifica: un nodo que ignora las senales termina con sigkill
    def test_un_nodo_que_ignora_las_senales_termina_con_sigkill(self):
        guion = 'import signal, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\ntime.sleep(60)'
        with tempfile.TemporaryDirectory() as d:
            parar = threading.Event()
            threading.Timer(1.0, parar.set).start()
            t0 = time.monotonic()
            ar.ejecutar([self.proc('tozudo', guion)], Path(d), espera_s=0.1, sondeo_s=0.05, esperas=(0.3, 0.3, 2.0), parar=parar,
                        salida=lambda *_: None)
            self.assertLess(time.monotonic() - t0, 6.0)

    # Verifica: un nodo que cae en marcha se informa como tal
    def test_un_nodo_que_cae_en_marcha_se_informa_como_tal(self):
        salida = []
        with tempfile.TemporaryDirectory() as d:
            rc = ar.ejecutar([self.proc('cae', 'import time, sys; time.sleep(0.6); sys.exit(4)'), self.proc('largo', dormir())], Path(d),
                             espera_s=0.2, sondeo_s=0.05, esperas=(1.0, 0.5, 0.5), salida=salida.append)
        self.assertEqual(rc, 1)
        self.assertIn('FALLA: cae terminó en marcha con código 4', '\n'.join(salida))


# Pruebas de linea de ordenes
class TestLineaDeOrdenes(unittest.TestCase):
    # Corre main() y captura su salida
    def correr(self, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rc = ar.main(list(argv))
        return rc, out.getvalue()

    # Verifica: dry run muestra el entorno y las ordenes sin lanzar nada
    def test_dry_run_muestra_el_entorno_y_las_ordenes_sin_lanzar_nada(self):
        with mock.patch.object(ar, 'ejecutar') as ej:
            rc, texto = self.correr('pc', '--dry-run', '--carpeta', '/tmp/x')
        ej.assert_not_called()
        self.assertEqual(rc, 0)
        for esperado in ('ROS_DOMAIN_ID=8', 'ROS_LOCALHOST_ONLY=1', 'tag_emulado.py', 'perfil:=simulado', 'estacion_falsa.py'):
            self.assertIn(esperado, texto)

    # Verifica: robot sin mando explicito ni se intenta
    def test_robot_sin_mando_explicito_ni_se_intenta(self):
        with mock.patch.object(ar, 'ejecutar') as ej, contextlib.redirect_stderr(io.StringIO()) as err:
            with self.assertRaises(SystemExit) as c:
                ar.main(['robot', '--dry-run', '--camara-yaml', 'c.yaml', '--tamano-mm', '60'])
        self.assertEqual(c.exception.code, 2)
        self.assertIn('cmd_topic', err.getvalue())
        ej.assert_not_called()

    # Verifica: archivos inexistentes se avisan antes de lanzar
    def test_archivos_inexistentes_se_avisan_antes_de_lanzar(self):
        with mock.patch.object(ar, 'ejecutar') as ej, contextlib.redirect_stderr(io.StringIO()) as err, contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(SystemExit):
                ar.main(['pc', '--mision-yaml', '/no/existe.yaml'])
        self.assertIn('no existe', err.getvalue())
        ej.assert_not_called()

    # Verifica: lanza con el entorno fijo
    def test_lanza_con_el_entorno_fijo(self):
        with mock.patch.object(ar, 'ejecutar', return_value=0) as ej:
            rc, _ = self.correr('pc', '--carpeta', '/tmp/x')
        self.assertEqual(rc, 0)
        lista, carpeta = ej.call_args.args
        self.assertEqual([p.nombre for p in lista], ['estacion_falsa', 'tag_emulado', 'reset', 'mision'])
        self.assertEqual(str(carpeta), '/tmp/x')


if __name__ == '__main__':
    unittest.main()

