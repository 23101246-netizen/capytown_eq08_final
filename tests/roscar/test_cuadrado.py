# Pruebas del cuadrado supervisado (scripts/roscar/cuadrado.py) con un robot simulado, sin ROS.

import io
import math
import subprocess
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ / 'scripts' / 'roscar'))
import cuadrado as cu


# Máximos |v| y |w| que el control pide durante una corrida simulada
def maximos(p, robot=None, dt=0.05):
    c, r = cu.Cuadrado(p), robot or cu.RobotSimulado()
    odom, vmax, wmax = r.paso(0, 0, dt), 0.0, 0.0
    while not c.terminado and r.t < 400:
        v, w, _ = c.paso(*odom, dt)
        vmax, wmax = max(vmax, abs(v)), max(wmax, abs(w))
        odom = r.paso(v, w, dt)
    return c, vmax, wmax


# Pruebas del control
class TestCuadrado(unittest.TestCase):
    # Verifica: en lazo cerrado cierra a pocos cm del inicio (sin patinaje simulado)
    def test_cerrado_cierra(self):
        for sentido in (1, -1):
            c, r = cu.simular(cu.Parametros(sentido=sentido))
            d, a = c.cierre(r.x, r.y, r.yaw)
            self.assertEqual(c.estado, 'FIN')
            self.assertLess(d, 0.05, sentido)
            self.assertLess(abs(math.degrees(a)), 3.0, sentido)

    # Verifica: gira hacia el lado pedido (a la izquierda la y crece en el primer giro)
    def test_sentido(self):
        for sentido, signo in ((1, 1), (-1, -1)):
            p = cu.Parametros(sentido=sentido, lados=2, lado_m=1.0)
            c, r = cu.simular(p)
            self.assertEqual(c.estado, 'FIN')
            self.assertAlmostEqual(r.y * signo, 1.0, delta=0.05)

    # Verifica: robusto a retardo, zona muerta y sesgo como los del robot real del RC-1
    def test_robusto(self):
        for ret in (0.3, 0.65):
            for zm in (0.03, 0.06):
                for sesgo in (-0.03, 0.03):
                    c, r = cu.simular(cu.Parametros(), cu.RobotSimulado(retardo_s=ret, zona_muerta_w=zm, sesgo_w=sesgo))
                    self.assertEqual(c.estado, 'FIN', (ret, zm, sesgo))
                    self.assertLess(c.cierre(r.x, r.y, r.yaw)[0], 0.05, (ret, zm, sesgo))

    # Verifica: nunca pide más de los límites del reto
    def test_respeta_limites(self):
        for modo in ('cerrado', 'abierto'):
            c, vmax, wmax = maximos(cu.Parametros(modo=modo, v=0.20, w_max=0.80))
            self.assertLessEqual(vmax, cu.V_MAX_RETO + 1e-9)
            self.assertLessEqual(wmax, cu.W_MAX_RETO + 1e-9)

    # Verifica: el lazo abierto también termina y usa cd para alargar o acortar las rectas
    def test_abierto_y_escalas(self):
        c, r = cu.simular(cu.Parametros(modo='abierto', lados=1, lado_m=1.0))
        self.assertEqual(c.estado, 'FIN')
        x1 = r.x
        c, r = cu.simular(cu.Parametros(modo='abierto', lados=1, lado_m=1.0, cd=0.9))
        self.assertAlmostEqual(r.x / x1, 1 / 0.9, delta=0.03)

    # Verifica: si el robot no puede girar, aborta en vez de quedarse para siempre
    def test_aborta_si_no_gira(self):
        c, r = cu.simular(cu.Parametros(lados=1, lado_m=0.5), cu.RobotSimulado(zona_muerta_w=1.0))
        self.assertEqual(c.estado, 'ABORTADO')
        self.assertIn('GIRO_SIN_TERMINAR', c.motivo)
        self.assertLess(r.t, 40)

    # Verifica: con patinaje en las esquinas el robot se mete hacia el centro, y escala_giro lo corrige
    def test_escala_giro_corrige_patinaje(self):
        def cierre(**kw):
            c, r = cu.simular(cu.Parametros(**kw), cu.RobotSimulado(retardo_s=0.5, patinaje_giro=1.03))
            self.assertEqual(c.estado, 'FIN')
            return c.cierre(r.x, r.y, r.yaw)[0]
        self.assertGreater(cierre(), 0.15)  # sin corregir: más de 15 cm (lo que se vio el 3-dic)
        self.assertLess(cierre(escala_giro=1.03), 0.05)

    # Verifica: con la línea desde donde quedó el robot no hay curva en S al empezar cada lado
    def test_linea_desde_inicio_sin_s(self):
        for linea, tope in (('inicio', 0.005), ('ideal', 0.05)):
            c, r = cu.Cuadrado(cu.Parametros(linea=linea)), cu.RobotSimulado(retardo_s=0.5)
            odom, peor = r.paso(0, 0, 0.05), 0.0
            while not c.terminado and r.t < 400:
                v, w, i = c.paso(*odom, 0.05)
                odom = r.paso(v, w, 0.05)
                if i.estado == 'AVANZA' and i.lado > 0:
                    peor = max(peor, abs(i.e_lat))
            self.assertEqual(c.estado, 'FIN')
            self.assertLess(peor, tope, linea)

    # Verifica: las ganancias por defecto son las ajustadas el 3-dic (kp 1, ki 0.1, kd 4)
    def test_ganancias_por_defecto(self):
        p = cu.Parametros()
        self.assertEqual((p.kp, p.ki, p.kd), (1.0, 0.1, 4.0))

    # Verifica: con patinaje distinto en cada esquina, /odom con escala fija falla y el giroscopio cierra bien
    def test_giroscopio_con_patinaje_variable(self):
        def real(usar_imu, **kw):
            r = cu.RobotSimulado(retardo_s=0.5, patinaje_giro=[1.06, 1.0, 1.05, 1.01], sesgo_imu=0.01)
            c, r = cu.simular(cu.Parametros(lado_m=0.8, **kw), r, usar_imu=usar_imu)
            self.assertEqual(c.estado, 'FIN')
            return math.hypot(r.x, r.y), abs(math.degrees(r.yaw)), r
        d, a, _ = real(False)
        self.assertGreater(a, 8)  # sin corregir: se mete ~12°
        d, a, _ = real(False, escala_giro=1.059)
        self.assertGreater(a, 5)  # escala fija de 5°: se pasa al revés
        d, a, r = real(True)
        self.assertLess(d, 0.03)
        self.assertLess(a, 2)
        self.assertAlmostEqual(r.fusion.escala_medida, 1.03, delta=0.01)  # mide el patinaje medio

    # Verifica: la fusión estima el sesgo, exige calibración y detecta el signo al revés
    def test_fusion_imu(self):
        f = cu.FusionImu()
        with self.assertRaises(ValueError):
            f.iniciar((0, 0, 0, 0, 0))
        for _ in range(20):
            f.calibrar(0.02)
        f.iniciar((0, 0, 0, 0, 0))
        self.assertAlmostEqual(f.sesgo, 0.02)
        f.imu(0.02, 0.1)
        self.assertAlmostEqual(f.yaw, 0.0)  # el sesgo se descuenta
        for i in range(15):  # /odom gira a la izquierda y el giroscopio a la derecha
            f.imu(-0.5, 0.1)
            f.odom((0, 0, 0.05 * (i + 1), 0.0, 0.5))
        self.assertTrue(f.signo_dudoso)
        with self.assertRaises(ValueError):
            cu.FusionImu(signo=2)

    # Verifica: con --yaw imu la línea de comandos lo indica y avisa si se mezcla con escala
    def test_cli_yaw_imu(self):
        with redirect_stdout(io.StringIO()) as out:
            self.assertEqual(cu.main(['--solo-calculo', '--yaw', 'imu', '--escala-giro', '1.05']), 0)
        self.assertIn('giroscopio', out.getvalue())
        self.assertIn('AVISO', out.getvalue())

    # Verifica: lecturas inválidas dan orden cero
    def test_lectura_invalida(self):
        c = cu.Cuadrado(cu.Parametros())
        self.assertEqual(c.paso(float('nan'), 0, 0, 0, 0, 0.05)[:2], (0.0, 0.0))
        self.assertEqual(c.paso(0, 0, 0, 0, 0, 0)[:2], (0.0, 0.0))

    # Verifica: parámetros fuera del reto se rechazan
    def test_parametros_invalidos(self):
        for kw in ({'v': 0.25}, {'w_max': 1.0}, {'modo': 'x'}, {'sentido': 0}, {'lado_m': 5}, {'cd': 2.0}, {'kp': -1},
                   {'linea': 'x'}, {'escala_giro': 1.5}, {'w_lat_max': 0}, {'anticipo_m': 0.2}):
            with self.assertRaises(ValueError, msg=kw):
                cu.Parametros(**kw).validar()


# Pruebas de la línea de comandos y del lanzador
class TestComandos(unittest.TestCase):
    # Verifica: solo cálculo y simular no tocan ROS
    def test_sin_ros(self):
        with redirect_stdout(io.StringIO()) as out:
            self.assertEqual(cu.main(['--solo-calculo']), 0)
            self.assertEqual(cu.main(['--simular', '--lados', '1', '--lado', '0.5']), 0)
        self.assertIn('SOLO CÁLCULO', out.getvalue())

    # Verifica: velocidades por encima del reto se rechazan en la línea de comandos
    def test_cli_limites(self):
        for arg in (['--velocidad', '0.3'], ['--w-max', '1.0']):
            with self.assertRaises(SystemExit), redirect_stdout(io.StringIO()):
                cu.argumentos(arg + ['--solo-calculo'])

    # Verifica: los lanzadores tienen sintaxis válida y publican ceros al salir
    def test_lanzadores(self):
        for n in ('cuadrado_una_terminal.sh', 'cuadrado_en_contenedor.sh'):
            ruta = RAIZ / 'scripts' / 'roscar' / n
            self.assertEqual(subprocess.run(['bash', '-n', str(ruta)]).returncode, 0, n)
        texto = (RAIZ / 'scripts' / 'roscar' / 'cuadrado_en_contenedor.sh').read_text(encoding='utf-8')
        self.assertIn('trap limpiar EXIT', texto)
        self.assertIn("geometry_msgs/msg/Twist '{}'", texto)

    # Verifica: set -u se activa después de cargar ROS (el setup.bash de Humble usa variables sin definir)
    def test_set_u_despues_de_ros(self):
        texto = (RAIZ / 'scripts' / 'roscar' / 'cuadrado_en_contenedor.sh').read_text(encoding='utf-8')
        self.assertLess(texto.index('source /opt/ros/humble/setup.bash'), texto.index('\nset -u\n'))

    # Verifica: el código del docente no está copiado en el repositorio
    def test_sin_codigo_del_docente(self):
        for f in (RAIZ / 'scripts').rglob('*.py'):
            self.assertNotIn(f.name, ('cuadrado_controller.py', 'core_cuadrado.py'), f)
        self.assertNotIn('core_cuadrado', (RAIZ / 'scripts' / 'roscar' / 'cuadrado.py').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
