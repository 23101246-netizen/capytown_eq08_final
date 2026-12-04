# Calibración con damero de extremo a extremo con una cámara sintética.

import os
import sys
import tempfile
import unittest
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import cv2
    import numpy as np
    from simulacion import apriltag_sintetico as st
    from simulacion import damero_sintetico as ds
    from vision import calibracion_damero as dm
    from vision import calibracion_focal as cf
    from vision import calibrar as cal
    from vision import herramienta as hv
    HAY = True
except Exception as e:
    HAY, MOTIVO = False, repr(e)

ANCHO, ALTO = 640, 480  # tamaño de imagen
F = 522.19  # focal (px)
K = np.array([[F, 0, ANCHO / 2], [0, F, ALTO / 2], [0, 0, 1.0]]) if HAY else None  # matriz de la cámara
DIST = (-0.30, 0.08, 0.0, 0.0, 0.0)  # distorsión de la cámara
PATRON = dm.Patron(9, 6, 0.02) if HAY else None  # damero de 9x6 esquinas, cuadro de 2 cm
SALTAR = 'OpenCV no disponible (pip install -r requirements-vision.txt)'  # motivo para saltar sin OpenCV


# Imágenes sintéticas del damero con poses aleatorias
def fotos(n, semilla, dist=DIST, **kw):
    poses = ds.poses_aleatorias(n, PATRON, K, ANCHO, ALTO, semilla=semilla)
    return poses, [(f'{i:02d}.png', ds.renderizar(PATRON, rv, tv, K, dist, ANCHO, ALTO, semilla=semilla * 100 + i, **kw))
                   for i, (rv, tv) in enumerate(poses)]


# Guarda las imágenes en una carpeta
def guardar(carpeta, imgs):
    Path(carpeta).mkdir(parents=True, exist_ok=True)
    for nombre, img in imgs:
        dm.ht.guardar_png(Path(carpeta) / nombre, img)


# Pruebas de patron y damero
@unittest.skipUnless(HAY, SALTAR)
class TestPatronYDamero(unittest.TestCase):
    # Verifica: patron invalido
    def test_patron_invalido(self):
        for args in ((2, 6, 0.02), (9, 60, 0.02), (6, 6, 0.02), (9, 6, 0.0), (9, 6, 1.0), (9, 6, float('nan'))):
            with self.assertRaises(cf.ErrorCalibracion, msg=str(args)):
                dm.Patron(*args)

    # Verifica: el damero que se imprime se detecta
    def test_el_damero_que_se_imprime_se_detecta(self):
        for cols, filas in ((9, 6), (7, 5)):
            p = dm.Patron(cols, filas, 0.025)
            e = dm.encontrar_esquinas(dm.imagen_damero(p), p)
            self.assertIsNotNone(e)
            self.assertEqual(len(e), cols * filas)

    # Verifica: el svg tiene tamano real
    def test_el_svg_tiene_tamano_real(self):
        svg = dm.svg_damero(dm.Patron(9, 6, 0.025))
        self.assertIn('width="300.000mm"', svg)  # (9 + 1 cuadros + 2 de margen) * 25 mm
        self.assertIn('height="225.000mm"', svg)  # (6 + 1 cuadros + 2 de margen) * 25 mm
        self.assertEqual(svg.count('<rect x='), 35)  # 10 x 7 = 70 cuadros alternados: 35 negros

    # Verifica: orientacion invertida no se detecta
    def test_orientacion_invertida_no_se_detecta(self):
        e = dm.encontrar_esquinas(dm.imagen_damero(PATRON), dm.Patron(6, 9, 0.02))
        self.assertTrue(e is None or len(e) == 54)


# Pruebas de calibrar
@unittest.skipUnless(HAY, SALTAR)
class TestCalibrar(unittest.TestCase):
    # Genera 20 fotos
    @classmethod
    def setUpClass(cls):
        cls.poses, cls.imgs = fotos(20, 1)
        cls.esq, cls.nom, cls.sin, cls.w, cls.h = dm._detectar_todas(cls.imgs, PATRON)
        cls.res = dm.calibrar(cls.esq, cls.nom, PATRON, cls.w, cls.h, 'simple', cls.sin)

    # Verifica: recupera la camara
    def test_recupera_la_camara(self):
        p = self.res.parametros
        self.assertAlmostEqual(p.fx / F, 1.0, delta=0.01)
        self.assertAlmostEqual(p.cx, ANCHO / 2, delta=2.0)
        self.assertAlmostEqual(p.cy, ALTO / 2, delta=2.0)
        self.assertAlmostEqual(p.distorsion[0], -0.30, delta=0.02)
        self.assertAlmostEqual(p.distorsion[1], 0.08, delta=0.05)
        self.assertEqual(p.distorsion[2:], (0.0, 0.0, 0.0))  # modelo simple: sin tangencial ni k3
        self.assertLess(p.damero.rms_px, 0.3)
        self.assertLess(p.damero.rms_validacion_px, 0.3)
        self.assertEqual(p.metodo, 'damero')

    # Verifica: cuantifica cuanto distorsiona
    def test_cuantifica_cuanto_distorsiona(self):
        self.assertGreater(self.res.desplazamiento_esquina_px, 30.0)  # k1 = -0.3 mueve la esquina decenas de px
        self.assertNotIn('regla ya bastaba', dm.informe(self.res))

    # Verifica: con poca distorsion lo dice
    def test_con_poca_distorsion_lo_dice(self):
        _, imgs = fotos(15, 4, dist=(-0.004, 0.0, 0, 0, 0))
        esq, nom, sin, w, h = dm._detectar_todas(imgs, PATRON)
        r = dm.calibrar(esq, nom, PATRON, w, h)
        self.assertLess(r.desplazamiento_esquina_px, dm.DESPLAZAMIENTO_DESPRECIABLE_PX)
        self.assertIn('regla ya bastaba', dm.informe(r))

    # Verifica: modelo completo recupera tambien la tangencial
    def test_modelo_completo_recupera_tambien_la_tangencial(self):
        d = (-0.25, 0.05, 0.002, -0.001, 0.0)
        _, imgs = fotos(25, 6, dist=d)
        esq, nom, sin, w, h = dm._detectar_todas(imgs, PATRON)
        r = dm.calibrar(esq, nom, PATRON, w, h, 'completo', sin)
        p = r.parametros
        self.assertAlmostEqual(p.fx / F, 1.0, delta=0.02)
        self.assertAlmostEqual(p.distorsion[2], 0.002, delta=0.002)
        self.assertAlmostEqual(p.distorsion[3], -0.001, delta=0.002)
        self.assertLess(p.damero.rms_px, 0.3)

    # Verifica: una imagen con esquinas mal localizadas se descarta
    def test_una_imagen_con_esquinas_mal_localizadas_se_descarta(self):
        mala = [e.copy() for e in self.esq]
        mala[3] = mala[3] + np.random.default_rng(0).normal(0, 4.0, mala[3].shape).astype(np.float32)
        r = dm.calibrar(mala, self.nom, PATRON, self.w, self.h)
        self.assertIn(self.nom[3], r.descartadas)
        self.assertEqual(r.parametros.damero.n_imagenes, len(self.esq) - len(r.descartadas))
        self.assertAlmostEqual(r.parametros.fx / F, 1.0, delta=0.01)
        self.assertTrue(any('descartada' in a for a in r.parametros.advertencias))
        # control: sin rechazo, esa sola imagen estropea la calibración
        _, K0, D0, _, _ = dm._calibrar_cv(mala, PATRON, self.w, self.h, 'simple')
        self.assertGreater(abs(K0[0, 0] / F - 1.0), 0.01)

    # Verifica: no descarta mas de un cuarto
    def test_no_descarta_mas_de_un_cuarto(self):
        mala = [e + np.random.default_rng(i).normal(0, 4.0, e.shape).astype(np.float32) if i % 2 == 0 else e
                for i, e in enumerate(self.esq)]
        try:
            r = dm.calibrar(mala, self.nom, PATRON, self.w, self.h)
            self.assertLessEqual(len(r.descartadas), 5)
        except cf.ErrorCalibracion as e:
            self.assertIn('reproyección', str(e))  # con la mitad de las imágenes mal, rechaza el conjunto

    # Verifica: ruido excesivo en todas las imagenes falla
    def test_ruido_excesivo_en_todas_las_imagenes_falla(self):
        ruido = [e + np.random.default_rng(i).normal(0, 3.0, e.shape).astype(np.float32) for i, e in enumerate(self.esq)]
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'reproyección'):
            dm.calibrar(ruido, self.nom, PATRON, self.w, self.h)

    # Verifica: pocas imagenes
    def test_pocas_imagenes(self):
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'al menos 10'):
            dm.calibrar(self.esq[:9], self.nom[:9], PATRON, self.w, self.h)

    # Verifica: pocas pero suficientes avisa
    def test_pocas_pero_suficientes_avisa(self):
        r = dm.calibrar(self.esq[:12], self.nom[:12], PATRON, self.w, self.h)
        self.assertTrue(any(a.startswith('solo ') and 'imágenes (<' in a for a in r.parametros.advertencias))
        self.assertIsNone(r.parametros.damero.rms_validacion_px)  # sin validación cruzada con < 15

    # Verifica: damero siempre de frente no determina la focal
    def test_damero_siempre_de_frente_no_determina_la_focal(self):
        _, imgs = fotos(14, 8)  # inclinación hasta 40°...
        poses = ds.poses_aleatorias(14, PATRON, K, ANCHO, ALTO, semilla=8, inclinacion_max_deg=6.0)
        frente = [(f'{i}.png', ds.renderizar(PATRON, rv, tv, K, DIST, ANCHO, ALTO, semilla=i)) for i, (rv, tv) in enumerate(poses)]
        esq, nom, sin, w, h = dm._detectar_todas(frente, PATRON)
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'inclinado'):
            dm.calibrar(esq, nom, PATRON, w, h)

    # Verifica: cobertura pobre avisa y dice donde falta
    def test_cobertura_pobre_avisa_y_dice_donde_falta(self):
        rng = np.random.default_rng(3)
        imgs = []
        for i in range(14):  # siempre en el centro del cuadro
            ang = np.radians(rng.uniform(18, 35)); eje = np.array([1.0, 0, 0]) if i % 2 else np.array([0, 1.0, 0])
            rv = eje * ang * (1 if i % 4 < 2 else -1)
            R, _ = cv2.Rodrigues(rv)
            tv = np.array([0, 0, 0.45]) - R @ np.array([(PATRON.cols - 1) * 0.01, (PATRON.filas - 1) * 0.01, 0])
            imgs.append((f'{i}.png', ds.renderizar(PATRON, rv, tv, K, DIST, ANCHO, ALTO, semilla=i)))
        esq, nom, sin, w, h = dm._detectar_todas(imgs, PATRON)
        r = dm.calibrar(esq, nom, PATRON, w, h)
        self.assertLess(r.celdas_cubiertas, dm.COBERTURA_AVISO_CELDAS)
        aviso = [a for a in r.parametros.advertencias if 'zonas' in a][0]
        self.assertIn('arriba-izquierda', aviso)

    # Verifica: modelo desconocido
    def test_modelo_desconocido(self):
        with self.assertRaises(cf.ErrorCalibracion):
            dm.calibrar(self.esq, self.nom, PATRON, self.w, self.h, 'magico')


# Pruebas de carpeta y archivo
@unittest.skipUnless(HAY, SALTAR)
class TestCarpetaYArchivo(unittest.TestCase):
    # Crea la carpeta temporal
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.base = Path(cls.dir.name)
        cls.poses, cls.imgs = fotos(20, 1)
        guardar(cls.base / 'cal', cls.imgs)
        cls.res = dm.calcular(cls.base / 'cal', PATRON)
        cls.yaml = str(cls.base / 'camara.yaml')
        cf.guardar_camara(cls.yaml, cls.res.parametros)

    # La borra
    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    # Verifica: calcular desde carpeta y recargar
    def test_calcular_desde_carpeta_y_recargar(self):
        q = cf.cargar_camara(self.yaml)
        self.assertEqual(q.distorsion, self.res.parametros.distorsion)
        self.assertAlmostEqual(q.fx / F, 1.0, delta=0.01)

    # Verifica: imagenes sin damero solo avisan
    def test_imagenes_sin_damero_solo_avisan(self):
        d = self.base / 'con_basura'
        guardar(d, self.imgs + [('zz_vacia.png', np.full((ALTO, ANCHO), 120, np.uint8))])
        r = dm.calcular(d, PATRON)
        self.assertEqual(r.sin_damero, ('zz_vacia.png',))
        self.assertTrue(any('sin damero' in a for a in r.parametros.advertencias))

    # Verifica: carpeta vacia ausente o tamanos mezclados
    def test_carpeta_vacia_ausente_o_tamanos_mezclados(self):
        (self.base / 'vacia').mkdir()
        for ruta in (self.base / 'vacia', self.base / 'no_existe'):
            with self.assertRaises(cf.ErrorCalibracion):
                dm.calcular(ruta, PATRON)
        d = self.base / 'mezcla'
        guardar(d, self.imgs[:12] + [('chica.png', np.full((240, 320), 120, np.uint8))])
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'tamaños distintos'):
            dm.calcular(d, PATRON)

    # Verifica: patron equivocado dice que revise cols y filas
    def test_patron_equivocado_dice_que_revise_cols_y_filas(self):
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'INTERIORES'):
            dm.calcular(self.base / 'cal', dm.Patron(11, 8, 0.02))

    # Verifica: validar con imagenes nuevas
    def test_validar_con_imagenes_nuevas(self):
        _, nuevas = fotos(8, 50)
        guardar(self.base / 'val', nuevas)
        v = dm.validar(self.yaml, self.base / 'val')
        self.assertTrue(v.ok, dm.informe_validacion(v))
        self.assertLess(v.rms_px, 0.4)

    # Verifica: validar detecta una distorsion mal calibrada
    def test_validar_detecta_una_distorsion_mal_calibrada(self):
        _, nuevas = fotos(8, 50)
        guardar(self.base / 'val3', nuevas)
        p = self.res.parametros
        sin_dist = cf.ParametrosCamara(p.ancho, p.alto, p.fx, p.fy, p.cx, p.cy, None, None, None, None, None, 'x', (),
                                       (0.0, 0.0, 0.0, 0.0, 0.0), p.damero)
        ruta = str(self.base / 'sin_dist.yaml')
        cf.guardar_camara(ruta, sin_dist)
        v = dm.validar(ruta, self.base / 'val3')
        self.assertFalse(v.ok, dm.informe_validacion(v))  # k1 = -0.3 ignorada: 0.89 px > 0.7 px
        self.assertGreater(v.rms_px, 0.7)

    # Verifica: validar NO detecta un error de escala de la focal
    def test_validar_NO_detecta_un_error_de_escala_de_la_focal(self):
        _, nuevas = fotos(8, 50)
        guardar(self.base / 'val4', nuevas)
        p = self.res.parametros
        mala = cf.ParametrosCamara(p.ancho, p.alto, p.fx * 1.1, p.fy * 1.1, p.cx, p.cy, None, None, None, None, None, 'x',
                                   (), p.distorsion, p.damero)
        ruta = str(self.base / 'focal_mala.yaml')
        cf.guardar_camara(ruta, mala)
        v = dm.validar(ruta, self.base / 'val4')
        self.assertTrue(v.ok, dm.informe_validacion(v))
        self.assertIn('NO la escala', dm.informe_validacion(v))

    # Verifica: validar rechaza otra resolucion y metodo regla
    def test_validar_rechaza_otra_resolucion_y_metodo_regla(self):
        _, nuevas = fotos(8, 50)
        guardar(self.base / 'val2', nuevas)
        guardar(self.base / 'chicas', [(f'{i}.png', np.full((240, 320), 120, np.uint8)) for i in range(2)])
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'son 320x240'):
            dm.validar(self.yaml, self.base / 'chicas')
        regla = cf.parametros_desde_ajuste(cf.Ajuste(F, 1.8, 0.1, 2, (0.1,), ()), ANCHO, ALTO, 0.0595, [15, 20, 25])
        ruta_regla = str(self.base / 'regla.yaml')
        cf.guardar_camara(ruta_regla, regla)
        with self.assertRaisesRegex(cf.ErrorCalibracion, "método 'regla'"):
            dm.validar(ruta_regla, self.base / 'val2')


# Pruebas de corrector
@unittest.skipUnless(HAY, SALTAR)
class TestCorrector(unittest.TestCase):
    # Genera 20 fotos
    @classmethod
    def setUpClass(cls):
        _, imgs = fotos(20, 1)
        esq, nom, sin, w, h = dm._detectar_todas(imgs, PATRON)
        cls.cam = dm.calibrar(esq, nom, PATRON, w, h).parametros

    # Verifica: la imagen corregida coincide con la ideal
    def test_la_imagen_corregida_coincide_con_la_ideal(self):
        rv, tv = ds.poses_aleatorias(1, PATRON, K, ANCHO, ALTO, semilla=77)[0]
        ideal = ds.renderizar(PATRON, rv, tv, K, (0, 0, 0, 0, 0), ANCHO, ALTO, ruido=0, desenfoque_px=0)
        distorsionada = ds.renderizar(PATRON, rv, tv, K, DIST, ANCHO, ALTO, ruido=0, desenfoque_px=0)
        corregida = hv.Corrector(self.cam)(distorsionada)
        e_ideal = dm.encontrar_esquinas(ideal, PATRON).reshape(-1, 2)
        e_dist = dm.encontrar_esquinas(distorsionada, PATRON).reshape(-1, 2)
        e_corr = dm.encontrar_esquinas(corregida, PATRON).reshape(-1, 2)
        self.assertGreater(np.linalg.norm(e_dist - e_ideal, axis=1).max(), 5.0)  # distorsionada: lejos
        self.assertLess(np.linalg.norm(e_corr - e_ideal, axis=1).max(), 0.6)  # corregida: a medio píxel

    # Verifica: sin distorsion devuelve la misma imagen y valida el tamano
    def test_sin_distorsion_devuelve_la_misma_imagen_y_valida_el_tamano(self):
        regla = cf.parametros_desde_ajuste(cf.Ajuste(F, 1.8, 0.1, 2, (0.1,), ()), ANCHO, ALTO, 0.0595, [15, 20, 25])
        img = np.zeros((ALTO, ANCHO), np.uint8)
        self.assertIs(hv.Corrector(regla)(img), img)
        with self.assertRaisesRegex(ValueError, 'imagen es 320x240'):
            hv.Corrector(self.cam)(np.zeros((240, 320), np.uint8))

    # Verifica: pose tag calibrada pide el tamano si es de damero
    def test_pose_tag_calibrada_pide_el_tamano_si_es_de_damero(self):
        img = np.zeros((ALTO, ANCHO), np.uint8)
        with self.assertRaisesRegex(ValueError, 'tamaño del tag'):
            hv.pose_tag_calibrada(img, self.cam)
        self.assertIsNone(hv.pose_tag_calibrada(img, self.cam, tamano_m=0.0595))  # imagen vacía: sin tag, sin error


# Lo que importa: el error de z fuera del eje que el método de la regla
@unittest.skipUnless(HAY, SALTAR)
class TestCierreConElTag(unittest.TestCase):
    TAG_M, OFFSET_M = 0.0595, 0.018
    DISTORSION = (-0.40, 0.10, 0.0, 0.0, 0.0)

    # Crea la carpeta temporal
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.base = Path(cls.dir.name)
        _, imgs = fotos(20, 2, dist=cls.DISTORSION)
        guardar(cls.base / 'cal', imgs)
        cls.yaml_damero = str(cls.base / 'damero.yaml')
        cf.guardar_camara(cls.yaml_damero, dm.calcular(cls.base / 'cal', PATRON).parametros)

    # La borra
    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    # Foto de un tag a una distancia de regla
    def foto_tag(self, dist_regla_cm, lateral_m, semilla):
        t = (lateral_m, 0.0, dist_regla_cm / 100 + self.OFFSET_M)
        return st.renderizar(3, st.rot_y(2.0), t, ANCHO, ALTO, 63.0, desenfoque_px=0.8, ruido=3.0, semilla=semilla,
                             tamano_m=self.TAG_M, dist=self.DISTORSION)

    # CSV de capturas para validar
    def csv_validacion(self, nombre):
        carpeta = self.base / nombre
        (carpeta / 'imagenes').mkdir(parents=True)
        filas = ['imagen,distancia_cm,posicion']
        for pos, x in (('centro', 0.0), ('izq', -0.10), ('der', 0.10)):
            for i, d in enumerate((20, 30)):
                n = f'imagenes/{pos}_{d}.png'
                st.ht.guardar_png(carpeta / n, self.foto_tag(d, x, 10 * i + len(pos)))
                filas.append(f'{n},{d},{pos}')
        (carpeta / 'c.csv').write_text('\n'.join(filas) + '\n', encoding='utf-8')
        return carpeta / 'c.csv'

    # Verifica: el damero corrige el error fuera del eje
    def test_el_damero_corrige_el_error_fuera_del_eje(self):
        csv_ = self.csv_validacion('v1')
        regla_csv = self.base / 'regla' / 'c.csv'  # 1) con el método de la regla
        (self.base / 'regla' / 'imagenes').mkdir(parents=True)
        filas = ['imagen,distancia_cm,posicion']
        for i, d in enumerate((15, 20, 25, 30, 35, 40)):
            n = f'imagenes/r{d}.png'
            st.ht.guardar_png(self.base / 'regla' / n, self.foto_tag(d, 0.0, 200 + i))
            filas.append(f'{n},{d},centro')
        regla_csv.write_text('\n'.join(filas) + '\n', encoding='utf-8')
        yaml_regla = str(self.base / 'regla.yaml')
        cf.guardar_camara(yaml_regla, cal.calcular(regla_csv, 59.5).parametros)
        v_regla = cal.validar(yaml_regla, csv_)
        self.assertFalse(v_regla.ok, cal.informe_validacion(v_regla))
        self.assertGreater(v_regla.max_error_cm, 1.0)
        v = cal.validar(self.yaml_damero, csv_, tamano_mm=59.5)  # 2) con la calibración de damero
        self.assertTrue(v.ok, cal.informe_validacion(v))
        self.assertLess(v.max_error_cm, 0.7)
        self.assertTrue(v.corregida)
        self.assertTrue(v.offset_estimado)
        self.assertAlmostEqual(v.offset_cm, self.OFFSET_M * 100, delta=0.5)  # recupera el offset de la regla
        self.assertEqual({f[1] for f in v.filas}, {'centro', 'izq', 'der'})

    # Verifica: desde la linea de comandos con el yaml del damero
    def test_desde_la_linea_de_comandos_con_el_yaml_del_damero(self):
        sys.path.insert(0, str(RAIZ / 'scripts' / 'camara'))
        import importlib
        import calibrar_focal
        importlib.reload(calibrar_focal)
        csv_ = self.csv_validacion('v3')
        base = ['validar', '--camara-yaml', self.yaml_damero, '--csv', str(csv_)]
        self.assertEqual(calibrar_focal.main(base + ['--tamano-mm', '59.5']), 0)
        self.assertEqual(calibrar_focal.main(base), 1)  # el damero no guarda el tamaño del tag

    # Verifica: con damero hace falta el tamano del tag
    def test_con_damero_hace_falta_el_tamano_del_tag(self):
        csv_ = self.csv_validacion('v2')
        with self.assertRaisesRegex(cf.ErrorCalibracion, '--tamano-mm'):
            cal.validar(self.yaml_damero, csv_)
        for mm in (0.0, 1000.0, float('nan')):
            with self.assertRaises(cf.ErrorCalibracion):
                cal.validar(self.yaml_damero, csv_, tamano_mm=mm)


# Reproduce una secuencia de fotogramas
class CamaraDamero:
    # Guarda los fotogramas
    def __init__(self, frames, abierta=True):
        self.frames, self.i, self.abierta, self.liberada = frames, 0, abierta, False

    # True si está abierta
    def isOpened(self):
        return self.abierta

    # Siguiente fotograma
    def read(self):
        if self.i >= len(self.frames):
            return False, None
        f = self.frames[self.i]
        self.i += 1
        return True, f

    # Marca la cámara como liberada
    def release(self):
        self.liberada = True


# Pruebas de capturar
@unittest.skipUnless(HAY, SALTAR)
class TestCapturar(unittest.TestCase):
    # Genera las poses
    @classmethod
    def setUpClass(cls):
        cls.poses = ds.poses_aleatorias(14, PATRON, K, ANCHO, ALTO, semilla=9)
        cls.quieto = [[ds.renderizar(PATRON, rv, tv, K, DIST, ANCHO, ALTO, semilla=10 * i + j) for j in range(3)]
                      for i, (rv, tv) in enumerate(cls.poses)]
        cls.movido = [ds.renderizar(PATRON, rv, tv + np.array([0.01, 0.0, 0]), K, DIST, ANCHO, ALTO, semilla=999 + i)
                      for i, (rv, tv) in enumerate(cls.poses)]
        cls.vacio = np.full((ALTO, ANCHO), 120, np.uint8)

    # Crea una carpeta temporal
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.d = Path(self.dir.name)
        self.t = [0.0]
        self.msgs = []

    # Corre la captura con los fotogramas dados
    def correr(self, frames, **kw):
        cam = CamaraDamero(frames)

        # Avanza el reloj
        def dormir(s):
            self.t[0] += s
        r = dm.capturar(lambda: cam, PATRON, self.d, escribir=self.msgs.append, dormir=dormir, reloj=lambda: self.t[0], **kw)
        return r, cam

    # Fotogramas elegidos por índice
    def secuencia(self, indices):
        out = []
        for i in indices:
            out += [self.movido[i], self.quieto[i][0], self.quieto[i][1], self.quieto[i][2], self.vacio]
        return out

    # Verifica: guarda solo poses quietas y nuevas
    def test_guarda_solo_poses_quietas_y_nuevas(self):
        frames = self.secuencia(range(12))
        r, cam = self.correr(frames, objetivo=12)
        self.assertEqual(len(r), 12)
        self.assertTrue(cam.liberada)
        self.assertEqual(sorted(p.name for p in r), [f'damero_{i:02d}.png' for i in range(12)])
        self.assertTrue(any('resolución de captura: 640x480' in m for m in self.msgs))
        calib = dm.calcular(self.d, PATRON)  # lo capturado sirve para calibrar
        self.assertAlmostEqual(calib.parametros.fx / F, 1.0, delta=0.02)

    # Verifica: no guarda la misma pose dos veces
    def test_no_guarda_la_misma_pose_dos_veces(self):
        frames = self.secuencia(range(12)) + self.secuencia(range(12))  # se repite todo
        r, _ = self.correr(frames, objetivo=10)
        self.assertEqual(len(r), 10)
        n = len(list(self.d.glob('damero_*.png')))
        self.assertEqual(n, 10)

    # Verifica: no guarda si se mueve o no se ve
    def test_no_guarda_si_se_mueve_o_no_se_ve(self):
        frames = [self.movido[0], self.vacio, self.movido[1], self.vacio, self.movido[2]] * 60
        r, _ = self.correr(frames, objetivo=10, max_s=5.0)
        self.assertEqual(r, [])
        self.assertTrue(any('tiempo agotado' in m for m in self.msgs))

    # Verifica: tiempo agotado avisa y conserva lo guardado
    def test_tiempo_agotado_avisa_y_conserva_lo_guardado(self):
        r, _ = self.correr(self.secuencia(range(12)) * 3, objetivo=12, max_s=3.0, intervalo_s=0.2)
        self.assertLess(len(r), 12)
        self.assertTrue(any('tiempo agotado' in m for m in self.msgs))

    # Verifica: la camara muere o no abre
    def test_la_camara_muere_o_no_abre(self):
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'dejó de entregar'):
            self.correr(self.secuencia(range(2)), objetivo=10, max_s=1000)
        with self.assertRaisesRegex(cf.ErrorCalibracion, 'no se pudo abrir'):
            dm.capturar(lambda: CamaraDamero([], abierta=False), PATRON, self.d, escribir=print)

    # Verifica: objetivo invalido
    def test_objetivo_invalido(self):
        for o in (0, 5, 500):
            with self.assertRaises(cf.ErrorCalibracion):
                self.correr([], objetivo=o)

    # Verifica: los nombres continuan si ya hay imagenes
    def test_los_nombres_continuan_si_ya_hay_imagenes(self):
        self.correr(self.secuencia(range(10)), objetivo=10)
        r, _ = self.correr(self.secuencia(range(10, 14)) + self.secuencia(range(6)), objetivo=10)
        self.assertEqual(sorted(p.name for p in r), [f'damero_{i:02d}.png' for i in range(10, 20)])
        self.assertEqual(len(list(self.d.glob('damero_*.png'))), 20)


# Pruebas de cli
@unittest.skipUnless(HAY, SALTAR)
class TestCli(unittest.TestCase):
    # Crea una carpeta temporal
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.d = Path(self.dir.name)
        sys.path.insert(0, str(RAIZ / 'scripts' / 'camara'))
        import importlib
        import calibrar_damero
        importlib.reload(calibrar_damero)
        self.cli = calibrar_damero.main

    # Verifica: crear calcular validar y no sobrescribir
    def test_crear_calcular_validar_y_no_sobrescribir(self):
        self.assertEqual(self.cli(['crear', '--cols', '9', '--filas', '6', '--cuadro-mm', '20', '--salida', str(self.d / 'imp')]), 0)
        self.assertEqual(sorted(p.suffix for p in (self.d / 'imp').iterdir()), ['.png', '.svg'])
        _, imgs = fotos(16, 1)
        guardar(self.d / 'cal', imgs)
        args = ['calcular', '--imagenes', str(self.d / 'cal'), '--cuadro-mm', '20']
        self.assertEqual(self.cli(args), 0)
        yaml_ = self.d / 'cal' / 'camara_calibrada.yaml'
        self.assertTrue(yaml_.is_file())
        self.assertEqual(self.cli(args), 1)  # no pisa
        self.assertEqual(self.cli(args + ['--sobrescribir']), 0)
        _, nuevas = fotos(6, 60)
        guardar(self.d / 'val', nuevas)
        self.assertEqual(self.cli(['validar', '--camara-yaml', str(yaml_), '--imagenes', str(self.d / 'val')]), 0)
        self.assertEqual(self.cli(['validar', '--camara-yaml', str(yaml_), '--imagenes', str(self.d / 'val'),
                                   '--tolerancia-px', '0.0001']), 2)

    # Verifica: errores dan codigo 1
    def test_errores_dan_codigo_1(self):
        self.assertEqual(self.cli(['calcular', '--imagenes', str(self.d / 'no_existe')]), 1)
        self.assertEqual(self.cli(['validar', '--camara-yaml', str(self.d / 'no.yaml'), '--imagenes', str(self.d)]), 1)
        self.assertEqual(self.cli(['crear', '--cols', '6', '--filas', '6', '--salida', str(self.d / 'x')]), 1)  # cuadrado


if __name__ == '__main__':
    unittest.main()



# Cámara que no abre o que abre pero no entrega imágenes (como la entrada de metadatos de una webcam)
class CamaraMuda(CamaraDamero):
    def __init__(self, abierta):
        super().__init__([], abierta=abierta)


# Pruebas de la revisión de cámaras (¿cuál de /dev/videoN es la del carrito?)
@unittest.skipUnless(HAY, SALTAR)
class TestRevisarCamaras(unittest.TestCase):
    # Verifica: distingue la que funciona, la que no abre y la que no entrega
    def test_distingue_cada_caso_y_guarda_foto(self):
        img = ds.renderizar(PATRON, (0, 0, 0), (-0.08, -0.05, 0.28), K, DIST, ANCHO, ALTO)
        camaras = {'/dev/video0': lambda: CamaraDamero([img] * 12), '/dev/video1': lambda: CamaraMuda(True),
                   '/dev/video2': lambda: CamaraMuda(False)}
        with tempfile.TemporaryDirectory() as d:
            estados = dm.revisar_camaras(list(camaras), lambda f: camaras[f](), Path(d))
            e0, e1, e2 = estados
            self.assertTrue(e0.entrega and e0.abre)
            self.assertEqual((e0.ancho, e0.alto), (ANCHO, ALTO))
            self.assertTrue(Path(e0.foto).is_file())
            self.assertTrue(e1.abre and not e1.entrega)
            self.assertFalse(e2.abre)
            texto = dm.informe_camaras(estados)
        self.assertIn('Usar --camara /dev/video0', texto)
        self.assertIn('metadatos', texto)

    # Verifica: avisa si ninguna sirve, si hay varias o si está a oscuras
    def test_ninguna_varias_y_oscura(self):
        self.assertIn('NINGUNA', dm.informe_camaras([dm.EstadoCamara('/dev/video0', False, False)]))
        negra = np.zeros((ALTO, ANCHO, 3), np.uint8)
        with tempfile.TemporaryDirectory() as d:
            est = dm.revisar_camaras(['0', '1'], lambda f: CamaraDamero([negra] * 12), Path(d))
        texto = dm.informe_camaras(est)
        self.assertIn('más de una', texto)
        self.assertIn('MUY OSCURA', texto)


# Pruebas de la comprobación de la escala con el damero de frente y una regla
@unittest.skipUnless(HAY, SALTAR)
class TestDistancia(unittest.TestCase):
    # Guarda una calibración de damero con la cámara verdadera (o con la focal alterada)
    def yaml(self, d, escala_focal=1.0, dist=DIST):
        p = cf.ParametrosCamara(ANCHO, ALTO, F * escala_focal, F * escala_focal, ANCHO / 2, ALTO / 2, None, None, None,
                                None, None, '2026-12-04T00:00:00', (), tuple(dist),
                                cf.DetalleDamero(9, 6, 0.02, 'simple', 0.3, 0.4, 20))
        ruta = str(Path(d) / f'cam_{escala_focal}.yaml')
        cf.guardar_camara(ruta, p)
        return ruta

    # Fotos del damero de frente con su centro a z metros
    def frente(self, z, n=6):
        c = PATRON.puntos_objeto().mean(axis=0)
        return [ds.renderizar(PATRON, (0, 0, 0), (-c[0], -c[1], z), K, DIST, ANCHO, ALTO, semilla=i) for i in range(n)]

    # Verifica: con la calibración correcta mide la distancia de la regla con menos de 3 mm de error
    def test_mide_la_distancia_de_la_regla(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = self.yaml(d)
            for z in (0.22, 0.28, 0.35):
                m = dm.medir_distancia(lambda: CamaraDamero(self.frente(z)), ruta, cuadros=5)
                self.assertAlmostEqual(m.z_cm, 100 * z, delta=0.3)
                self.assertLess(m.inclinacion_deg, 2)
                texto, cumple = dm.informe_distancia(m, 100 * z)
                self.assertTrue(cumple, texto)
                self.assertIn('CUMPLE', texto)

    # Verifica: una focal 5 % mal da una distancia 5 % mal, y la comprobación lo detecta
    def test_detecta_una_focal_equivocada(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = self.yaml(d, escala_focal=1.05)
            m = dm.medir_distancia(lambda: CamaraDamero(self.frente(0.28)), ruta, cuadros=5)
        self.assertAlmostEqual(m.z_cm / 28.0, 1.05, delta=0.01)
        texto, cumple = dm.informe_distancia(m, 28.0)
        self.assertFalse(cumple)
        self.assertIn('NO CUMPLE', texto)

    # Verifica: damero inclinado avisa; sin damero o con otra resolución falla con un mensaje claro
    def test_avisos_y_errores(self):
        c = PATRON.puntos_objeto().mean(axis=0)
        incl = [ds.renderizar(PATRON, (0, 0.25, 0), (-c[0], -c[1], 0.30), K, DIST, ANCHO, ALTO, semilla=i) for i in range(5)]
        with tempfile.TemporaryDirectory() as d:
            ruta = self.yaml(d)
            m = dm.medir_distancia(lambda: CamaraDamero(incl), ruta, cuadros=5)
            self.assertIn('no está de frente', dm.informe_distancia(m)[0])
            self.assertIsNone(dm.informe_distancia(m)[1])
            vacio = np.full((ALTO, ANCHO), 120, np.uint8)
            with self.assertRaisesRegex(cf.ErrorCalibracion, 'completo en solo 0'):
                dm.medir_distancia(lambda: CamaraDamero([vacio] * 300), ruta, cuadros=5)
            chica = np.full((240, 320), 120, np.uint8)
            with self.assertRaisesRegex(cf.ErrorCalibracion, 'misma resolución'):
                dm.medir_distancia(lambda: CamaraDamero([chica]), ruta)
            with self.assertRaisesRegex(cf.ErrorCalibracion, 'no se pudo abrir'):
                dm.medir_distancia(lambda: CamaraDamero([], abierta=False), ruta)
