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

    # Verifica: lecturas inválidas dan orden cero
    def test_lectura_invalida(self):
        c = cu.Cuadrado(cu.Parametros())
        self.assertEqual(c.paso(float('nan'), 0, 0, 0, 0, 0.05)[:2], (0.0, 0.0))
        self.assertEqual(c.paso(0, 0, 0, 0, 0, 0)[:2], (0.0, 0.0))

    # Verifica: parámetros fuera del reto se rechazan
    def test_parametros_invalidos(self):
        for kw in ({'v': 0.25}, {'w_max': 1.0}, {'modo': 'x'}, {'sentido': 0}, {'lado_m': 5}, {'cd': 2.0}, {'kp': -1}):
            with self.assertRaises(ValueError, msg=kw):
                cu.Parametros(**kw).validar()


# Corre el cuadrado simulado y escribe el CSV con las mismas columnas que correr_ros
def csv_simulado(ruta, p, robot, dt=0.05):
    import csv
    c, odom = cu.Cuadrado(p), robot.paso(0, 0, dt)
    with open(ruta, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw_deg', 'v', 'w', 'e_lat_cm', 'e_yaw_deg', 'estado', 'lado'])
        while not c.terminado and robot.t < 400:
            v, om, info = c.paso(*odom, dt)
            odom = robot.paso(v, om, dt)
            w.writerow([c.t, odom[0], odom[1], math.degrees(odom[2]), v, om, info.e_lat * 100,
                        math.degrees(info.e_yaw), info.estado, info.lado])
    for _ in range(20):
        robot.paso(0, 0, dt)
    return c


# Pruebas de escala_giro: /odom que cuenta mal los giros (b_eff un poco grande) y su corrección
class TestEscalaGiro(unittest.TestCase):
    # Verifica (simulado): si /odom cuenta 1.1 % de menos, el cuadrado real no cierra y se va hacia el giro,
    # aunque /odom crea que cerró; con escala_giro igual a ese error vuelve a cerrar
    def test_deriva_y_correccion(self):
        for sentido in (1, -1):
            p = cu.Parametros(sentido=sentido)
            c, r = cu.simular(p, cu.RobotSimulado(escala_odom_yaw=0.989))
            d, a = cu.cierre_real(p, r)
            self.assertLess(c.cierre(*r.odom[:3])[0], 0.03)       # /odom cree que cerró
            self.assertGreater(d, 0.08, sentido)                     # en el piso no
            self.assertGreater(math.degrees(a) * sentido, 3.0)       # giró de más, hacia el lado del giro
            p = cu.Parametros(sentido=sentido, escala_giro=0.989)
            c, r = cu.simular(p, cu.RobotSimulado(escala_odom_yaw=0.989))
            d, a = cu.cierre_real(p, r)
            self.assertEqual(c.estado, 'FIN')
            self.assertLess(d, 0.03, sentido)
            self.assertLess(abs(math.degrees(a)), 1.0, sentido)

    # Verifica: --solo-giros gira en el sitio sin avanzar
    def test_solo_giros(self):
        o, p = cu.argumentos(['--solo-giros', '--solo-calculo'])
        self.assertEqual(p.lado_m, 0.0)
        c, r = cu.simular(p, cu.RobotSimulado(escala_odom_yaw=0.989))
        self.assertEqual(c.estado, 'FIN')
        self.assertLess(math.hypot(r.x, r.y), 0.01)
        self.assertAlmostEqual(math.degrees(r.yaw), 360 / 0.989 - 360, delta=1.0)

    # Verifica: escala_giro fuera de 0.9-1.1 se rechaza
    def test_escala_invalida(self):
        for e in (0.8, 1.2, float('nan')):
            with self.assertRaises(ValueError):
                cu.Parametros(escala_giro=e).validar()

    # Verifica (simulado): analizar_cuadrado.py recupera la escala con el ángulo final o con la deriva medidos
    def test_analizador(self):
        import tempfile
        import analizar_cuadrado as an
        with tempfile.TemporaryDirectory() as tmp:
            for solo_giros in (True, False):
                p = cu.Parametros(lado_m=0.0 if solo_giros else 2.0)
                robot = cu.RobotSimulado(escala_odom_yaw=0.989)
                ruta = Path(tmp) / 'c.csv'
                csv_simulado(ruta, p, robot)
                r = an.resumir(an.leer(ruta))
                self.assertEqual(len(r['giros']), 4)
                angulo = math.degrees(cu.envolver(robot.yaw))
                prop = an.proponer(r, angulo_final_deg=angulo)
                self.assertAlmostEqual(prop['escala'], 0.989, delta=0.003)
                texto = an.informe(r, prop)
                self.assertIn('--escala-giro 0.98', texto)
                if not solo_giros:
                    self.assertIn('siguió la línea', texto)
                    # deriva real de la última recta, hacia adentro del cuadrado (izquierda)
                    deriva = robot.x * 100  # al final la recta va hacia -y; x>0 es a la izquierda de esa recta
                    prop = an.proponer(r, deriva_ultima_cm=deriva)
                    self.assertAlmostEqual(prop['escala'], 0.989, delta=0.006)
            with redirect_stdout(io.StringIO()):
                self.assertEqual(an.main([str(ruta), '--angulo-final-deg', '4']), 0)
                self.assertEqual(an.main([str(Path(tmp) / 'no_existe.csv')]), 2)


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

    # Verifica: el código del docente no está copiado en el repositorio
    def test_sin_codigo_del_docente(self):
        for f in (RAIZ / 'scripts').rglob('*.py'):
            self.assertNotIn(f.name, ('cuadrado_controller.py', 'core_cuadrado.py'), f)
        self.assertNotIn('core_cuadrado', (RAIZ / 'scripts' / 'roscar' / 'cuadrado.py').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
