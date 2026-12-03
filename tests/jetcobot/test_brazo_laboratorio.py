# Pruebas del brazo de laboratorio y de la herramienta laboratorio.py, con un pymycobot falso (sin hardware).

import csv
import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ / 'scripts' / 'jetcobot'))
import brazo_laboratorio as bl
import laboratorio as lab


# Reloj falso: dormir avanza el tiempo
class Reloj:
    # Empieza en 0 s
    def __init__(self): self.t = 0.0

    # Hora actual
    def __call__(self): return self.t

    # Avanza s segundos
    def dormir(self, s): self.t += s


# MyCobot falso: tarda dur_s en llegar; puede quedarse corto o fallar lecturas
class MyCobotFalso:
    # Configura el comportamiento
    def __init__(self, reloj, dur_s=0.6, corto_mm=0.0, lecturas_malas=0, pinza_cierra_en=40, estado_pinza=0):
        self.reloj, self.dur_s, self.corto_mm, self.lecturas_malas = reloj, dur_s, corto_mm, lecturas_malas
        self.pinza_cierra_en, self.estado_pinza = pinza_cierra_en, estado_pinza
        self.coords, self.objetivo, self.llega_en = [150.0, 0.0, 250.0, -180.0, 0.0, 0.0], None, 0.0
        self.pinza, self.llamadas = 100, []

    # Fija el objetivo y cuándo llega
    def send_coords(self, coords, velocidad, modo):
        self.llamadas.append(('send_coords', list(coords), velocidad, modo))
        self.objetivo, self.llega_en = list(coords), self.reloj() + self.dur_s

    # Pose actual (o lectura inválida las primeras veces)
    def get_coords(self):
        if self.lecturas_malas > 0:
            self.lecturas_malas -= 1
            return -1
        if self.objetivo is not None and self.reloj() >= self.llega_en:
            self.coords = list(self.objetivo)
            self.coords[0] -= self.corto_mm
        return list(self.coords)

    # Mueve la pinza
    def set_gripper_value(self, valor, velocidad):
        self.llamadas.append(('set_gripper_value', valor, velocidad))
        self.pinza = self.pinza_cierra_en if valor < 50 else valor

    # Estado de la pinza: 0 quieta, 1 moviéndose, otro valor = error
    def is_gripper_moving(self): return self.estado_pinza

    # Valor de la pinza
    def get_gripper_value(self): return self.pinza

    # Suelta el torque
    def release_all_servos(self): self.llamadas.append(('release_all_servos',))

    # Da torque
    def power_on(self): self.llamadas.append(('power_on',))


# Brazo de laboratorio con reloj falso
def brazo(mc_kw=None, **kw):
    r = Reloj()
    mc = MyCobotFalso(r, **(mc_kw or {}))
    return bl.BrazoLaboratorio(mc, reloj=r, dormir=r.dormir, **kw), mc, r


POSE = [200.0, 50.0, 180.0, -180.0, 0.0, 0.0]  # pose de prueba (no es del laboratorio)


# Pruebas del movimiento
class TestMover(unittest.TestCase):
    # Verifica: llega, devuelve True y mide la duración
    def test_llega_y_mide(self):
        b, mc, _ = brazo(velocidad=70, modo=1)
        self.assertTrue(b.mover_coords(POSE))
        self.assertEqual(mc.llamadas[0], ('send_coords', POSE, 70, 1))
        self.assertAlmostEqual(b.ultimo_mov_s, 0.6, delta=0.03)

    # Verifica: si se queda corto, devuelve False al vencer el tiempo y no se cuelga
    def test_se_queda_corto(self):
        b, _, r = brazo({'corto_mm': 20.0}, timeout_mov_s=3.0)
        self.assertFalse(b.mover_coords(POSE))
        self.assertIsNone(b.ultimo_mov_s)
        self.assertLess(r.t, 3.1)

    # Verifica: dentro de la tolerancia cuenta como llegada
    def test_dentro_de_tolerancia(self):
        b, _, _ = brazo({'corto_mm': 4.0}, tol_mm=5.0)
        self.assertTrue(b.mover_coords(POSE))

    # Verifica: lecturas inválidas intermedias no rompen nada
    def test_lecturas_invalidas(self):
        b, _, _ = brazo({'lecturas_malas': 5})
        self.assertTrue(b.mover_coords(POSE))

    # Verifica: una pose inválida no envía nada al brazo
    def test_pose_invalida_no_mueve(self):
        for mala in ([1, 2, 3], [0, 0, float('nan'), 0, 0, 0], 'x', [True] * 6):
            b, mc, _ = brazo()
            self.assertFalse(b.mover_coords(mala))
            self.assertEqual(mc.llamadas, [])

    # Verifica: velocidad o modo fuera de rango
    def test_parametros_invalidos(self):
        for kw in ({'velocidad': 0}, {'velocidad': 101}, {'modo': 2}):
            with self.assertRaises(ValueError):
                brazo(**kw)


# Pruebas de la pinza (lógica de PinzaMyCobot de Harold855)
class TestPinza(unittest.TestCase):
    # Verifica: abre y confirma el valor
    def test_abre(self):
        b, mc, _ = brazo({'pinza_cierra_en': 40})
        self.assertTrue(b.abrir_pinza())
        self.assertEqual(mc.llamadas[-1], ('set_gripper_value', bl.PINZA_ABIERTA, bl.VEL_PINZA))

    # Verifica: cierre con pieza, sin pieza y sin cerrar
    def test_cierre(self):
        self.assertEqual(brazo({'pinza_cierra_en': 40})[0].cerrar_pinza(), 'agarrado')
        self.assertEqual(brazo({'pinza_cierra_en': 14})[0].cerrar_pinza(), 'vacia')
        self.assertEqual(brazo({'pinza_cierra_en': 100})[0].cerrar_pinza(), 'error')

    # Verifica: estado desconocido de la pinza o tiempo vencido
    def test_pinza_no_responde(self):
        self.assertFalse(brazo({'estado_pinza': -1})[0].abrir_pinza())
        self.assertEqual(brazo({'estado_pinza': -1})[0].cerrar_pinza(), 'error')
        b, _, r = brazo({'estado_pinza': 1})
        self.assertFalse(b.abrir_pinza())
        self.assertLess(r.t, bl.TIMEOUT_PINZA_S + 0.2)

    # Verifica: soltar torque
    def test_soltar_torque(self):
        b, mc, _ = brazo()
        b.soltar_torque()
        self.assertEqual(mc.llamadas, [('release_all_servos',)])


# MyCobot que falla si alguien intenta mover
class NoMover(lab.MyCobotSimulado):
    # Prohíbe mover
    def send_coords(self, *a): raise AssertionError('no debía mover')

    # Prohíbe la pinza
    def set_gripper_value(self, *a): raise AssertionError('no debía mover la pinza')


# Pruebas de la herramienta de laboratorio
class TestLaboratorio(unittest.TestCase):
    # Carpeta temporal
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.d = Path(self.dir.name)

    # Corre la herramienta sin imprimir
    def correr(self, argv, entrada='MOVER', mc=None):
        out = io.StringIO()
        with redirect_stdout(out), redirect_stderr(io.StringIO()):
            rc = lab.main(argv, entrada=lambda _: entrada, mc=mc)
        return rc, out.getvalue()

    # Filas de un CSV
    def filas(self, nombre):
        with open(self.d / nombre, encoding='utf-8') as f:
            return list(csv.DictReader(f))

    # Poses de prueba en JSON
    def poses(self, rol):
        def p(x, y, z): return [x, y, z, -180.0, 0.0, 0.0]
        todas = {'cuna_aprox': p(200, 0, 150), 'cuna_agarre': p(200, 0, 120), 'cuna_dejar': p(200, 0, 120),
                 'pose_libre': p(100, 0, 250),
                 'recepcion_aprox': [p(100, 150 + 10 * i, 150) for i in range(4)],
                 'recepcion_dejar': [p(100, 150 + 10 * i, 125) for i in range(4)],
                 'almacen_aprox': [p(150, -150 + 10 * i, 150) for i in range(4)],
                 'almacen_agarre': [p(150, -150 + 10 * i, 125) for i in range(4)]}
        ruta = self.d / f'poses_rol{rol}.json'
        ruta.write_text(json.dumps({'rol': rol, 'poses': todas}))
        return str(ruta)

    # Verifica: leer-pose no mueve, imprime YAML y guarda el CSV
    def test_leer_pose(self):
        rc, out = self.correr(['--autor', 'jorge', '--csv', str(self.d / 'p.csv'), 'leer-pose', '--rol', '2',
                               '--nombre', 'almacen_aprox', '--ranura', '1'], mc=NoMover())
        self.assertEqual(rc, 0)
        self.assertIn('almacen_aprox[1]: [150.0, 0.0, 250.0, -180.0, 0.0, 0.0]', out)
        self.assertEqual(self.filas('p.csv')[0]['autor'], 'jorge')

    # Verifica: sin escribir MOVER no se mueve nada
    def test_sin_confirmacion_no_mueve(self):
        rc, _ = self.correr(['medir', '--desde', '[150,0,200,-180,0,0]', '--hasta', '[200,50,180,-180,0,0]'],
                            entrada='no', mc=NoMover())
        self.assertEqual(rc, 1)
        rc, _ = self.correr(['ciclo', '--rol', '2', '--poses', self.poses(2)], entrada='mover', mc=NoMover())
        self.assertEqual(rc, 1)

    # Verifica: soltar exige escribir SOLTAR
    def test_soltar_exige_confirmacion(self):
        mc = lab.MyCobotSimulado()
        self.assertEqual(self.correr(['soltar'], entrada='MOVER', mc=mc)[0], 1)
        self.assertTrue(mc.torque)
        self.assertEqual(self.correr(['soltar'], entrada='SOLTAR', mc=mc)[0], 0)
        self.assertFalse(mc.torque)

    # Verifica: medir guarda una fila por movimiento y por acción de pinza
    def test_medir(self):
        rc, out = self.correr(['--csv', str(self.d / 'm.csv'), 'medir', '--desde', '[150,0,200,-180,0,0]',
                               '--hasta', '[200,50,180,-180,0,0]', '--velocidades', '30', '90',
                               '--repeticiones', '2', '--pinza'], mc=lab.MyCobotSimulado())
        self.assertEqual(rc, 0, out)
        f = self.filas('m.csv')
        self.assertEqual(sum(1 for x in f if x['accion'] == 'mover'), 8)  # 2 velocidades × 2 repeticiones × ida/vuelta
        self.assertEqual(sum(1 for x in f if x['accion'] != 'mover'), 5)  # 2 × (abrir + cerrar) + abrir final

    # Verifica: medir rechaza poses mal escritas
    def test_medir_pose_mal_escrita(self):
        rc, _ = self.correr(['medir', '--desde', '[1,2,3]', '--hasta', '[200,50,180,-180,0,0]'], mc=NoMover())
        self.assertEqual(rc, 2)

    # Verifica: ciclo de E2 con la estrategia real; el CSV nombra cada paso
    def test_ciclo_e2(self):
        rc, out = self.correr(['--csv', str(self.d / 'c.csv'), 'ciclo', '--rol', '2', '--poses', self.poses(2),
                               '--sin-tope'], mc=lab.MyCobotSimulado())
        self.assertEqual(rc, 0, out)
        self.assertIn('cambio 1: OK', out)
        pasos = [x['paso'] for x in self.filas('c.csv')]
        self.assertEqual(pasos[:3], ['abrir_pinza', 'cuna_aprox', 'cuna_agarre'])
        self.assertEqual(pasos[-2:], ['pose_libre', 'TOTAL'])
        self.assertEqual(len(pasos), 18 + 1)  # 13 movimientos + 5 de pinza + total

    # Verifica: ciclo sin pieza en la pinza falla y lo dice
    def test_ciclo_agarre_en_vacio(self):
        rc, out = self.correr(['--csv', str(self.d / 'c.csv'), 'ciclo', '--rol', '2', '--poses', self.poses(2),
                               '--sin-tope'], mc=lab.MyCobotSimulado(con_pieza=False))
        self.assertEqual(rc, 1)
        self.assertIn('AGARRE_EN_VACIO', out)

    # Verifica: poses de otro rol se rechazan antes de mover
    def test_ciclo_poses_de_otro_rol(self):
        rc, _ = self.correr(['ciclo', '--rol', '3', '--poses', self.poses(2)], mc=NoMover())
        self.assertEqual(rc, 2)

    # Verifica: velocidades fuera de rango
    def test_velocidad_fuera_de_rango(self):
        with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
            lab.main(['medir', '--desde', '[150,0,200,-180,0,0]', '--hasta', '[200,50,180,-180,0,0]',
                      '--velocidades', '120'], mc=NoMover())


if __name__ == '__main__':
    unittest.main()
