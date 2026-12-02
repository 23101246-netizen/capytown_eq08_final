# Pruebas de configuracion.

import os
import sys
import tempfile
import unittest
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'estacion' / 'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from app_equipo.brazo_simulado import BrazoSimulado
from app_equipo.compensacion_pose import GeometriaEstacion
from app_equipo.configuracion import cargar_estacion
from app_equipo.estrategia import EstrategiaCambio
from app_equipo.posiciones import ErrorConfiguracion, cargar
from app_equipo.puerto import PoseDock
from test_estacion import poses_ejemplo

CONFIG = RAIZ / 'estacion' / 'config' / 'estacion.yaml'  # estacion.yaml del repositorio
PLANTILLA = RAIZ / 'estacion' / 'config' / 'poses.plantilla.yaml'  # plantilla de poses


# Base: carpeta temporal
class Base(unittest.TestCase):
    # Crea la carpeta
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)

    # Escribe un archivo en la carpeta temporal
    def escribir(self, nombre, texto):
        ruta = os.path.join(self.dir.name, nombre)
        with open(ruta, 'w', encoding='utf-8') as f:
            f.write(texto)
        return ruta

    # estacion.yaml con un cambio
    def variante(self, viejo, nuevo):
        texto = CONFIG.read_text(encoding='utf-8')
        self.assertIn(viejo, texto)
        return self.escribir('estacion.yaml', texto.replace(viejo, nuevo, 1))


# Pruebas de estacion yaml
class TestEstacionYaml(Base):
    # Verifica: coincide con los valores del codigo
    def test_coincide_con_los_valores_del_codigo(self):
        c = cargar_estacion(str(CONFIG))
        self.assertEqual(c.geometria, GeometriaEstacion())
        self.assertEqual((c.tol_pos_m, c.tol_ang_deg, c.tiempo_max_s), (0.04, 6.0, 8.0))

    # Verifica: construye una estrategia que funciona
    def test_construye_una_estrategia_que_funciona(self):
        c = cargar_estacion(str(CONFIG))
        args = c.argumentos_estrategia()
        args['tiempo_max_s'] = 60.0  # las duraciones del brazo simulado son placeholders (E2 tarda 15.0 s)
        brazo = BrazoSimulado()
        e = EstrategiaCambio(2, brazo, poses_ejemplo(2), reloj=brazo.reloj, **args)
        r = e.cambiar(PoseDock(0.0, 0.0, 0.0), 'A')
        self.assertTrue(r.ok, r)

    # Verifica: con el tope del yaml el brazo simulado tarda de mas
    def test_con_el_tope_del_yaml_el_brazo_simulado_tarda_de_mas(self):
        args = cargar_estacion(str(CONFIG)).argumentos_estrategia()
        brazo = BrazoSimulado()
        r = EstrategiaCambio(2, brazo, poses_ejemplo(2), reloj=brazo.reloj, **args).cambiar(PoseDock(0, 0, 0), 'A')
        self.assertFalse(r.ok)

    # Verifica: no se puede ser mas laxo que el reto
    def test_no_se_puede_ser_mas_laxo_que_el_reto(self):
        casos = {'tol_pos_m: 0.04': 'tol_pos_m: 0.05', 'tol_ang_deg: 6.0': 'tol_ang_deg: 7.0',
                 'tiempo_max_s: 8.0': 'tiempo_max_s: 12.0'}
        for viejo, nuevo in casos.items():
            with self.assertRaises(ErrorConfiguracion, msg=nuevo):
                cargar_estacion(self.variante(viejo, nuevo))

    # Verifica: los atajos del pit vienen apagados en el yaml del repositorio
    def test_atajos_apagados_por_defecto(self):
        c = cargar_estacion(str(CONFIG))
        self.assertFalse(c.reusar_pinza_abierta); self.assertFalse(c.atajo_tras_recepcion)
        args = c.argumentos_estrategia()
        self.assertIs(args['reusar_pinza_abierta'], False); self.assertIs(args['atajo_tras_recepcion'], False)

    # Verifica: los atajos se pueden encender y son opcionales
    def test_atajos_se_encienden_y_son_opcionales(self):
        c = cargar_estacion(self.variante('atajo_tras_recepcion: false', 'atajo_tras_recepcion: true'))
        self.assertTrue(c.atajo_tras_recepcion); self.assertFalse(c.reusar_pinza_abierta)
        texto = CONFIG.read_text(encoding='utf-8')
        sin = '\n'.join(l for l in texto.splitlines()
                         if not l.lstrip().startswith(('reusar_pinza_abierta', 'atajo_tras_recepcion')))
        c = cargar_estacion(self.escribir('sin_atajos.yaml', sin))
        self.assertFalse(c.reusar_pinza_abierta); self.assertFalse(c.atajo_tras_recepcion)

    # Verifica: un atajo que no es booleano se rechaza
    def test_atajo_no_booleano(self):
        for valor in ('1', '"true"', 'si'):
            with self.assertRaises(ErrorConfiguracion, msg=valor):
                cargar_estacion(self.variante('reusar_pinza_abierta: false', f'reusar_pinza_abierta: {valor}'))

    # Verifica: si puede ser mas estricto
    def test_si_puede_ser_mas_estricto(self):
        c = cargar_estacion(self.variante('tol_pos_m: 0.04', 'tol_pos_m: 0.03'))
        self.assertEqual(c.tol_pos_m, 0.03)

    # Verifica: valores absurdos
    def test_valores_absurdos(self):
        casos = [('tol_pos_m: 0.04', 'tol_pos_m: 0'), ('tiempo_max_s: 8.0', 'tiempo_max_s: -1'),
                 ('y_m: -0.11', 'y_m: -11'),  # metros escritos como centímetros
                 ('alcance_max_m: 0.22', 'alcance_max_m: 0.10'),  # máximo menor que el mínimo
                 ('alcance_min_m: 0.14', 'alcance_min_m: 0'),
                 ('th_deg: 0.0', 'th_deg: 720'),
                 ('x_m: 0.0', 'x_m: "0.0"')]
        for viejo, nuevo in casos:
            with self.assertRaises(ErrorConfiguracion, msg=nuevo):
                cargar_estacion(self.variante(viejo, nuevo))

    # Verifica: claves desconocidas duplicadas y versiones
    def test_claves_desconocidas_duplicadas_y_versiones(self):
        for viejo, nuevo in (('tol_pos_m:', 'tol_pos:'), ('version: 1', 'version: 1\nversion: 1'),
                             ('version: 1', 'version: 2'), ('alcance_min_m: 0.14', '')):
            with self.assertRaises(ErrorConfiguracion, msg=nuevo):
                cargar_estacion(self.variante(viejo, nuevo))

    # Verifica: archivo ausente
    def test_archivo_ausente(self):
        with self.assertRaises(ErrorConfiguracion):
            cargar_estacion(os.path.join(self.dir.name, 'no_existe.yaml'))


# Pruebas de poses yaml
class TestPosesYaml(Base):
    # Verifica: la plantilla falla cerrada y dice que falta
    def test_la_plantilla_falla_cerrada_y_dice_que_falta(self):
        with self.assertRaisesRegex(ErrorConfiguracion, 'faltan poses por enseñar'):
            cargar(str(PLANTILLA))

    # Verifica: poses en yaml y en json dan lo mismo
    def test_poses_en_yaml_y_en_json_dan_lo_mismo(self):
        import dataclasses
        import json
        crudo = dataclasses.asdict(poses_ejemplo(2))
        datos = {'rol': 2, 'poses': {k: v for k, v in crudo.items() if k != 'rol' and v is not None}}
        como_json = self.escribir('p.json', json.dumps(datos))
        como_yaml = self.escribir('p.yaml', json.dumps(datos))  # JSON es YAML válido
        otro = self.escribir('p2.yml', 'rol: 2\nposes:\n' + ''.join(
            f'  {k}: {json.dumps(v)}\n' for k, v in datos['poses'].items()))
        self.assertEqual(cargar(como_json), cargar(como_yaml))
        self.assertEqual(cargar(como_json), cargar(otro))

    # Verifica: clave duplicada en poses falla
    def test_clave_duplicada_en_poses_falla(self):
        with self.assertRaisesRegex(ErrorConfiguracion, 'duplicada'):
            cargar(self.escribir('d.yaml', 'rol: 2\nrol: 3\nposes: {}\n'))

    # Verifica: metros en vez de milimetros sigue rechazado
    def test_metros_en_vez_de_milimetros_sigue_rechazado(self):
        import json
        import dataclasses
        crudo = dataclasses.asdict(poses_ejemplo(1))
        poses = {k: v for k, v in crudo.items() if k != 'rol' and v is not None}
        poses['cuna_aprox'] = [0.2, 0.0, 0.15, -180.0, 0.0, 0.0]
        with self.assertRaises(ErrorConfiguracion):
            cargar(self.escribir('m.yaml', json.dumps({'rol': 1, 'poses': poses})))

    # Verifica: json roto o ausente es error de configuracion
    def test_json_roto_o_ausente_es_error_de_configuracion(self):
        with self.assertRaises(ErrorConfiguracion):
            cargar(self.escribir('roto.json', '{no es json'))
        with self.assertRaises(ErrorConfiguracion):
            cargar(os.path.join(self.dir.name, 'no_existe.json'))


if __name__ == '__main__':
    unittest.main()

