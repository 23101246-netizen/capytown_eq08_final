# Pruebas de --solo-giros, --tol-yaw-deg, --sim-patinaje y de analizar_cuadrado.py (todo simulado, sin ROS)
import csv
import io
import math
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(RAIZ / 'scripts' / 'roscar'))
import analizar_cuadrado as an  # noqa: E402
import cuadrado as cu  # noqa: E402


# Corre el cuadrado simulado y escribe el CSV con las mismas columnas que correr_ros
def csv_simulado(ruta, p, robot, dt=0.05, usar_imu=False):
    c, odom = cu.Cuadrado(p), robot.paso(0, 0, dt)
    fus = None
    if usar_imu:
        fus = cu.FusionImu()
        for _ in range(20):
            odom = robot.paso(0, 0, dt)
            fus.calibrar(robot.wz_imu)
        fus.iniciar(odom)
    previo = None
    with open(ruta, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw_deg', 'v', 'w', 'e_lat_cm', 'e_yaw_deg', 'estado', 'lado', 'yaw_odom_deg'])
        while not c.terminado and robot.t < 400:
            if fus is not None:
                fus.marcar_giro(c.estado == 'GIRA')
                fus.imu(robot.wz_imu, dt)
                entrada = fus.odom(odom) if odom is not previo else fus.pose(odom[3])
                previo = odom
            else:
                entrada = odom
            v, om, info = c.paso(*entrada, dt)
            w.writerow([c.t, entrada[0], entrada[1], math.degrees(entrada[2]), v, om, info.e_lat * 100,
                        math.degrees(info.e_yaw), info.estado, info.lado,
                        math.degrees(odom[2]) if usar_imu else ''])
            odom = robot.paso(v, om, dt)
    for _ in range(20):
        robot.paso(0, 0, dt)
    return c


class TestSoloGiros(unittest.TestCase):
    # Verifica (simulado): --solo-giros gira 4 × 90° en el sitio sin avanzar
    def test_gira_en_el_sitio(self):
        o, p = cu.argumentos(['--solo-giros', '--solo-calculo'])
        self.assertEqual(p.lado_m, 0.0)
        c, r = cu.simular(p, cu.RobotSimulado())
        self.assertEqual(c.estado, 'FIN')
        self.assertLess(math.hypot(r.x, r.y), 0.01)
        self.assertLess(abs(math.degrees(cu.envolver(r.yaw))), 2.5)

    # Verifica (simulado): con patinaje, en modo odom gira de más; con el giroscopio, no
    def test_patinaje_y_giroscopio(self):
        p = cu.argumentos(['--solo-giros', '--solo-calculo'])[1]
        c, r = cu.simular(p, cu.RobotSimulado(patinaje_giro=1.05))
        self.assertGreater(math.degrees(cu.envolver(r.yaw)), 10)
        c, r = cu.simular(p, cu.RobotSimulado(patinaje_giro=1.05), usar_imu=True)
        self.assertLess(abs(math.degrees(cu.envolver(r.yaw))), 2.5)

    # Verifica: --tol-yaw-deg llega a los parámetros y se valida
    def test_tolerancia(self):
        self.assertEqual(cu.argumentos(['--tol-yaw-deg', '1.5', '--solo-calculo'])[1].tol_yaw_deg, 1.5)
        for t in (0.1, 20, float('nan')):
            with self.assertRaises(ValueError):
                cu.Parametros(tol_yaw_deg=t).validar()

    # Verifica: --simular acepta patinaje por esquina y el giroscopio cierra mejor que /odom
    def test_cli_sim_patinaje(self):
        base = ['--lado', '0.8', '--simular', '--sim-patinaje', '1.06', '1.02', '1.08', '1.04']
        salida = {}
        for y in ('odom', 'imu'):
            buf = io.StringIO()
            with redirect_stdout(buf):
                self.assertEqual(cu.main(base + ['--yaw', y]), 0)
            linea = buf.getvalue().strip().splitlines()[-1]
            salida[y] = float(linea.split('cierre real ')[1].split(' cm')[0])
        self.assertGreater(salida['odom'], 8.0)
        self.assertLess(salida['imu'], 3.0)


class TestAnalizador(unittest.TestCase):
    # Verifica (simulado): con el ángulo final medido recupera escala real/odom, en solo giros y en el cuadrado
    def test_angulo_final(self):
        with tempfile.TemporaryDirectory() as tmp:
            for lado in (0.0, 0.8):
                p = cu.Parametros(lado_m=lado)
                robot = cu.RobotSimulado(patinaje_giro=1.03)
                ruta = Path(tmp) / 'c.csv'
                csv_simulado(ruta, p, robot)
                r = an.resumir(an.leer(ruta))
                self.assertEqual(len(r['giros']), 4)
                self.assertFalse(r['imu'])
                prop = an.proponer(r, angulo_final_deg=math.degrees(cu.envolver(robot.yaw)))
                self.assertAlmostEqual(prop['escala'], 1.03, delta=0.004)
                self.assertIn('--escala-giro 1.03', an.informe(r, prop))

    # Verifica (simulado): con la deriva de la última recta da una estimación cercana
    def test_deriva(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = cu.Parametros(lado_m=2.0)
            robot = cu.RobotSimulado(patinaje_giro=1.01)
            ruta = Path(tmp) / 'c.csv'
            csv_simulado(ruta, p, robot)
            r = an.resumir(an.leer(ruta))
            # la última recta va hacia -y: x > 0 es hacia adentro del cuadrado (izquierda)
            prop = an.proponer(r, deriva_ultima_cm=robot.x * 100, lado_m=2.0)
            self.assertAlmostEqual(prop['escala'], 1.01, delta=0.006)

    # Verifica (simulado): un CSV de --yaw imu trae la escala sola y avisa si varía por esquina
    def test_csv_imu(self):
        with tempfile.TemporaryDirectory() as tmp:
            ruta = Path(tmp) / 'c.csv'
            csv_simulado(ruta, cu.Parametros(lado_m=0.8), cu.RobotSimulado(patinaje_giro=[1.06, 1.02, 1.08, 1.04]),
                         usar_imu=True)
            r = an.resumir(an.leer(ruta))
            self.assertTrue(r['imu'])
            prop = an.proponer(r)
            self.assertAlmostEqual(prop['escala'], 1.05, delta=0.01)
            self.assertEqual(len(prop['por_esquina']), 4)
            self.assertIn('patinaje', an.informe(r, prop))

    # Verifica: un CSV de modo odom con la columna yaw_odom_deg llena (igual a yaw_deg) no se toma por uno de giroscopio
    def test_odom_con_columna_llena(self):
        with tempfile.TemporaryDirectory() as tmp:
            ruta = Path(tmp) / 'c.csv'
            robot = cu.RobotSimulado(patinaje_giro=1.05)
            csv_simulado(ruta, cu.Parametros(lado_m=0.8), robot)
            filas = list(csv.reader(open(ruta, encoding='utf-8')))
            for f in filas[1:]:
                f[10] = f[3]
            with open(ruta, 'w', newline='', encoding='utf-8') as g:
                csv.writer(g).writerows(filas)
            r = an.resumir(an.leer(ruta))
            self.assertFalse(r['imu'])
            prop = an.proponer(r, angulo_final_deg=math.degrees(cu.envolver(robot.yaw)))
            self.assertAlmostEqual(prop['escala'], 1.05, delta=0.005)

    # Verifica: códigos de salida del programa
    def test_main(self):
        with tempfile.TemporaryDirectory() as tmp:
            ruta = Path(tmp) / 'c.csv'
            csv_simulado(ruta, cu.Parametros(lado_m=0.0), cu.RobotSimulado())
            malo = Path(tmp) / 'malo.csv'
            malo.write_text('a,b\n1,2\n', encoding='utf-8')
            with redirect_stdout(io.StringIO()), unittest.mock.patch('sys.stderr', io.StringIO()):
                self.assertEqual(an.main([str(ruta), '--angulo-final-deg', '2']), 0)
                self.assertEqual(an.main([str(Path(tmp) / 'no_existe.csv')]), 2)
                self.assertEqual(an.main([str(malo)]), 2)


import unittest.mock  # noqa: E402

if __name__ == '__main__':
    unittest.main()
