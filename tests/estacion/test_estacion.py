# Pruebas de estacion.

import math
import sys
import unittest
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'estacion' / 'src'))
from app_equipo.brazo_simulado import BrazoSimulado
from app_equipo.compensacion_pose import GeometriaEstacion, compensar
from app_equipo.estrategia import EstrategiaCambio, contar, secuencia
from app_equipo.posiciones import ErrorConfiguracion, desde_dict, requeridas
from app_equipo.puerto import PoseDock
from app_equipo.roles import ROLES

NOMINAL = PoseDock(0.0, 0.0, 0.0)  # pose nominal del carrito


# Poses de PRUEBA (no son coordenadas reales del laboratorio)
def poses_ejemplo(rol):
    # Pose de 6 valores con rotación fija
    def p(x, y, z): return [x, y, z, -180.0, 0.0, 0.0]
    todas = {
        'cuna_aprox': p(200, 0, 150), 'cuna_agarre': p(200, 0, 120), 'cuna_dejar': p(200, 0, 120),
        'pose_libre': p(100, 0, 250),
        'recepcion_aprox': [p(100, 150 + 10 * i, 150) for i in range(4)],
        'recepcion_dejar': [p(100, 150 + 10 * i, 125) for i in range(4)],
        'almacen_aprox': [p(150, -150 + 10 * i, 150) for i in range(4)],
        'almacen_agarre': [p(150, -150 + 10 * i, 125) for i in range(4)],
    }
    return desde_dict({'rol': rol, 'poses': {c: todas[c] for c in requeridas(rol)}})


# Estrategia de un rol con brazo simulado
def estrategia(rol, **kw):
    brazo = kw.pop('brazo', None) or BrazoSimulado()
    return EstrategiaCambio(rol, brazo, kw.pop('poses', poses_ejemplo(rol)), reloj=brazo.reloj, **kw), brazo


# Pruebas de compensacion
class TestCompensacion(unittest.TestCase):
    # Verifica: nominal a 18 cm del eje
    def test_nominal_a_18_cm_del_eje(self):
        c = compensar(NOMINAL)
        self.assertAlmostEqual(c.distancia_al_eje_m, 0.18)
        self.assertTrue(c.alcanzable)
        self.assertAlmostEqual(c.delta_en_brazo[0], 0); self.assertAlmostEqual(c.delta_en_brazo[1], 0)

    # Verifica: extremos de 4 cm hacia y desde el brazo
    def test_extremos_de_4_cm_hacia_y_desde_el_brazo(self):
        self.assertAlmostEqual(compensar(PoseDock(0, -0.04, 0)).distancia_al_eje_m, 0.14)
        self.assertAlmostEqual(compensar(PoseDock(0, 0.04, 0)).distancia_al_eje_m, 0.22)
        self.assertTrue(compensar(PoseDock(0, -0.04, 0)).alcanzable)
        self.assertFalse(compensar(PoseDock(0, 0.06, 0)).alcanzable)

    # Verifica: el offset lateral rota con dth
    def test_el_offset_lateral_rota_con_dth(self):
        c = compensar(PoseDock(0, 0, 6.0))
        self.assertAlmostEqual(c.delta_en_brazo[0], 0.11 * math.sin(math.radians(6)), places=6)


# Pruebas de configuracion
class TestConfiguracion(unittest.TestCase):
    # Verifica: faltan poses
    def test_faltan_poses(self):
        with self.assertRaises(ErrorConfiguracion):
            desde_dict({'rol': 2, 'poses': {'cuna_aprox': None}})

    # Verifica: metros en vez de milimetros
    def test_metros_en_vez_de_milimetros(self):
        with self.assertRaises(ErrorConfiguracion):
            desde_dict({'rol': 4, 'poses': {'cuna_aprox': [0.2, 0, 0.15, 0, 0, 0], 'pose_libre': [100, 0, 250, 0, 0, 0],
                                            'cuna_agarre': [200, 0, 120, 0, 0, 0],
                                            'recepcion_aprox': [[1, 1, 1, 0, 0, 0]] * 4, 'recepcion_dejar': [[1, 1, 1, 0, 0, 0]] * 4}})

    # Verifica: bandeja de 4
    def test_bandeja_de_4(self):
        datos = {'rol': 4, 'poses': {c: [200, 0, 120, 0, 0, 0] for c in ('cuna_aprox', 'cuna_agarre', 'pose_libre')}}
        datos['poses']['recepcion_aprox'] = [[100, 100, 100, 0, 0, 0]] * 3
        datos['poses']['recepcion_dejar'] = [[100, 100, 100, 0, 0, 0]] * 4
        with self.assertRaises(ErrorConfiguracion):
            desde_dict(datos)

    # Verifica: rol invalido
    def test_rol_invalido(self):
        with self.assertRaises(ErrorConfiguracion):
            desde_dict({'rol': 7, 'poses': {}})


# Pruebas de estrategia
class TestEstrategia(unittest.TestCase):
    # Verifica: e1 carga a
    def test_e1_carga_a(self):
        e, b = estrategia(1)
        r = e.cambiar(NOMINAL, None)
        self.assertTrue(r.ok); self.assertEqual(r.pieza_dejo, 'A'); self.assertIsNone(r.error)
        self.assertEqual(b.nombres().count('cerrar_pinza'), 1)
        self.assertEqual(b.llamadas[-1][1], (100, 0, 250, -180, 0, 0))  # termina en pose libre

    # Verifica: e2 retira a y coloca b
    def test_e2_retira_a_y_coloca_b(self):
        e, b = estrategia(2, tiempo_max_s=60.0)
        r = e.cambiar(NOMINAL, 'A')
        self.assertTrue(r.ok); self.assertEqual(r.pieza_dejo, 'B')
        n = b.nombres()
        self.assertEqual(n.count('cerrar_pinza'), 2)
        # retira de la cuna (primer movimiento a la cuna) antes de tomar del
        primero_cuna = next(i for i, (nom, a) in enumerate(b.llamadas) if nom == 'mover_coords' and a[0] == 200)
        primero_almacen = next(i for i, (nom, a) in enumerate(b.llamadas) if nom == 'mover_coords' and a[0] == 150)
        self.assertLess(primero_cuna, primero_almacen)

    # Verifica: e4 solo retira
    def test_e4_solo_retira(self):
        e, _ = estrategia(4)
        r = e.cambiar(NOMINAL, 'C')
        self.assertTrue(r.ok); self.assertIsNone(r.pieza_dejo)

    # Verifica: pasos por rol con duraciones de ejemplo
    def test_pasos_por_rol_con_duraciones_de_ejemplo(self):
        t = {}
        for rol, pieza in ((1, None), (2, 'A'), (3, 'B'), (4, 'C')):
            e, b = estrategia(rol, tiempo_max_s=60.0)
            self.assertTrue(e.cambiar(NOMINAL, pieza).ok)
            t[rol] = b.reloj.t
        self.assertAlmostEqual(t[1], 8.2); self.assertAlmostEqual(t[4], 8.2)
        # E2/E3: 13 movimientos + 5 de pinza (antes 6: la apertura antes del almacén sobraba)
        self.assertAlmostEqual(t[2], 15.0); self.assertAlmostEqual(t[3], 15.0)

    # Verifica: pieza inesperada no mueve
    def test_pieza_inesperada_no_mueve(self):
        e, b = estrategia(2)
        r = e.cambiar(NOMINAL, 'B')
        self.assertFalse(r.ok); self.assertEqual(r.error, 'PIEZA_INESPERADA'); self.assertEqual(b.llamadas, [])

    # Verifica: fuera de tolerancia
    def test_fuera_de_tolerancia(self):
        e, b = estrategia(2)
        self.assertEqual(e.cambiar(PoseDock(0.05, 0, 0), 'A').error, 'FUERA_DE_TOLERANCIA')
        self.assertEqual(e.cambiar(PoseDock(0, 0, 7.0), 'A').error, 'FUERA_DE_TOLERANCIA')
        self.assertEqual(b.llamadas, [])

    # Verifica: sin configuracion falla cerrado
    def test_sin_configuracion_falla_cerrado(self):
        e, b = estrategia(2, poses=None)
        r = e.cambiar(NOMINAL, 'A')
        self.assertEqual(r.error, 'NO_CONFIGURADO'); self.assertEqual(b.llamadas, [])

    # Verifica: poses de otro rol
    def test_poses_de_otro_rol(self):
        e, b = estrategia(2, poses=poses_ejemplo(3))
        self.assertEqual(e.cambiar(NOMINAL, 'A').error, 'NO_CONFIGURADO')

    # Verifica: compensacion solo sobre la cuna
    def test_compensacion_solo_sobre_la_cuna(self):
        e, b = estrategia(1)
        e.cambiar(PoseDock(0.02, 0.01, 0.0), None)
        moves = [a for n, a in b.llamadas if n == 'mover_coords']
        cuna = [m for m in moves if abs(m[0] - 200.0) < 30]
        almacen = [m for m in moves if m[0] == 150.0]
        self.assertTrue(all(abs(m[0] - 220.0) < 1e-6 and abs(m[1] - 10.0) < 1e-6 for m in cuna))
        self.assertTrue(almacen and all(m[1] < 0 for m in almacen))
        self.assertEqual(almacen[0][0], 150.0)  # el almacén no se desplaza

    # Verifica: agarre en vacio
    def test_agarre_en_vacio(self):
        e, b = estrategia(1, brazo=BrazoSimulado(agarre='vacia'))
        r = e.cambiar(NOMINAL, None)
        self.assertFalse(r.ok); self.assertTrue(r.error.startswith('AGARRE_EN_VACIO'))
        self.assertEqual(e.indice, 0)  # no consume la ranura

    # Verifica: movimiento fallido no sigue
    def test_movimiento_fallido_no_sigue(self):
        e, b = estrategia(2, brazo=BrazoSimulado(fallar_en=2))
        r = e.cambiar(NOMINAL, 'A')
        self.assertFalse(r.ok); self.assertIn('MOVIMIENTO_FALLIDO', r.error)
        self.assertEqual(len(b.llamadas), 3)  # se detiene en la llamada fallida

    # Verifica: excepcion se captura
    def test_excepcion_se_captura(self):
        e, _ = estrategia(2, brazo=BrazoSimulado(lanzar_en=1))
        r = e.cambiar(NOMINAL, 'A')
        self.assertFalse(r.ok); self.assertTrue(r.error.startswith('EXCEPCION'))

    # Verifica: limite de tiempo
    def test_limite_de_tiempo(self):
        e, _ = estrategia(2, brazo=BrazoSimulado(dur_mover=3.0), tiempo_max_s=8.0)
        r = e.cambiar(NOMINAL, 'A')
        self.assertFalse(r.ok); self.assertTrue(r.error.startswith('TIEMPO_EXCEDIDO'))

    # Verifica: tiempo registrado con duraciones simuladas
    def test_tiempo_registrado_con_duraciones_simuladas(self):
        e, b = estrategia(1, brazo=BrazoSimulado(dur_mover=0.5, dur_pinza=0.2))
        r = e.cambiar(NOMINAL, None)
        self.assertAlmostEqual(r.t_cambio, b.reloj.t)
        self.assertGreater(r.t_cambio, 0)

    # Verifica: bandeja se agota a la quinta
    def test_bandeja_se_agota_a_la_quinta(self):
        e, _ = estrategia(1)
        for _ in range(4):
            self.assertTrue(e.cambiar(NOMINAL, None).ok)
        self.assertEqual(e.cambiar(NOMINAL, None).error, 'BANDEJA_AGOTADA')

    # Verifica: usa una ranura distinta por pit
    def test_usa_una_ranura_distinta_por_pit(self):
        e, b = estrategia(4)
        e.cambiar(NOMINAL, 'C'); e.cambiar(NOMINAL, 'C')
        dejar = [a for n, a in b.llamadas if n == 'mover_coords' and a[2] == 125]
        self.assertEqual(sorted({d[1] for d in dejar}), [150.0, 160.0])

    # Verifica: fuera de alcance
    def test_fuera_de_alcance(self):
        geo = GeometriaEstacion(alcance_min_m=0.14, alcance_max_m=0.17)
        e, b = estrategia(1, geo=geo)
        self.assertEqual(e.cambiar(NOMINAL, None).error, 'FUERA_DE_ALCANCE')
        self.assertEqual(b.llamadas, [])

    # Verifica: roles coinciden con el reto
    def test_roles_coinciden_con_el_reto(self):
        self.assertEqual([(r.retira, r.coloca) for r in ROLES.values()],
                         [(None, 'A'), ('A', 'B'), ('B', 'C'), ('C', None)])


if __name__ == '__main__':
    unittest.main()



# Pruebas de los pasos y los atajos del pit
class TestPasosDelPit(unittest.TestCase):
    # Verifica: conteo por rol sin atajos (movimientos, pinza)
    def test_conteo_sin_atajos(self):
        self.assertEqual(contar(secuencia(1)), (7, 3))
        self.assertEqual(contar(secuencia(2)), (13, 5))
        self.assertEqual(contar(secuencia(3)), (13, 5))
        self.assertEqual(contar(secuencia(4)), (7, 3))

    # Verifica: conteo por rol con los dos atajos
    def test_conteo_con_atajos(self):
        c = {r: contar(secuencia(r, pinza_abierta=True, atajo_tras_recepcion=True)) for r in ROLES}
        self.assertEqual(c, {1: (7, 2), 2: (12, 4), 3: (12, 4), 4: (6, 2)})

    # Verifica: nunca se cierra la pinza sin haberla abierto antes en la misma secuencia o al empezar
    def test_la_pinza_se_abre_antes_de_cada_cierre(self):
        for rol in ROLES:
            for abierta in (False, True):
                estado = abierta
                for n in secuencia(rol, pinza_abierta=abierta):
                    if n.startswith('cerrar_pinza'):
                        self.assertTrue(estado, f'rol {rol}: {n} con la pinza cerrada')
                        estado = False
                    elif n.startswith('abrir_pinza'):
                        estado = True
                self.assertTrue(estado, f'rol {rol}: termina con la pinza cerrada')

    # Verifica: todas las secuencias terminan en la pose libre
    def test_termina_en_pose_libre(self):
        for rol in ROLES:
            self.assertEqual(secuencia(rol, atajo_tras_recepcion=True)[-1], 'pose_libre')

    # Verifica: el primer cambio siempre abre la pinza aunque se pida reusarla
    def test_primer_cambio_abre_la_pinza(self):
        e, b = estrategia(2, tiempo_max_s=60.0, reusar_pinza_abierta=True)
        e.cambiar(NOMINAL, 'A')
        self.assertEqual(b.nombres()[0], 'abrir_pinza')

    # Verifica: tras un cambio exitoso, el siguiente omite la apertura inicial
    def test_segundo_cambio_reusa_la_pinza(self):
        e, b = estrategia(2, tiempo_max_s=60.0, reusar_pinza_abierta=True)
        self.assertTrue(e.cambiar(NOMINAL, 'A').ok)
        n = len(b.llamadas)
        self.assertTrue(e.cambiar(NOMINAL, 'A').ok)
        self.assertEqual(b.nombres()[n], 'mover_coords')
        self.assertEqual(contar(e.pasos_previstos()), (13, 4))

    # Verifica: sin la opción, siempre abre al empezar
    def test_sin_opcion_siempre_abre(self):
        e, b = estrategia(2, tiempo_max_s=60.0)
        e.cambiar(NOMINAL, 'A'); n = len(b.llamadas); e.cambiar(NOMINAL, 'A')
        self.assertEqual(b.nombres()[n], 'abrir_pinza')

    # Verifica: tras un fallo a medio cambio, el siguiente vuelve a abrir
    def test_tras_un_fallo_vuelve_a_abrir(self):
        b = BrazoSimulado(fallar_en=22)  # falla dentro del segundo cambio
        e, _ = estrategia(2, brazo=b, tiempo_max_s=60.0, reusar_pinza_abierta=True)
        self.assertTrue(e.cambiar(NOMINAL, 'A').ok)
        self.assertFalse(e.cambiar(NOMINAL, 'A').ok)
        n = len(b.llamadas)
        e.cambiar(NOMINAL, 'A')
        self.assertEqual(b.nombres()[n], 'abrir_pinza')

    # Verifica: un rechazo sin movimiento no olvida que la pinza está abierta
    def test_rechazo_sin_mover_conserva_la_pinza(self):
        e, b = estrategia(2, tiempo_max_s=60.0, reusar_pinza_abierta=True)
        e.cambiar(NOMINAL, 'A')
        self.assertEqual(e.cambiar(NOMINAL, 'B').error, 'PIEZA_INESPERADA')
        n = len(b.llamadas)
        e.cambiar(NOMINAL, 'A')
        self.assertEqual(b.nombres()[n], 'mover_coords')

    # Verifica: al reanudar con fijar_indice se vuelve a abrir
    def test_reanudar_vuelve_a_abrir(self):
        e, b = estrategia(2, tiempo_max_s=60.0, reusar_pinza_abierta=True)
        e.cambiar(NOMINAL, 'A'); e.fijar_indice(1); n = len(b.llamadas)
        e.cambiar(NOMINAL, 'A')
        self.assertEqual(b.nombres()[n], 'abrir_pinza')

    # Verifica: con el atajo no vuelve a la aproximación de la recepción
    def test_atajo_no_sube_tras_recepcion(self):
        e, b = estrategia(4, atajo_tras_recepcion=True)
        self.assertTrue(e.cambiar(NOMINAL, 'C').ok)
        movs = [a for n, a in b.llamadas if n == 'mover_coords']
        i = movs.index((100, 150, 125, -180, 0, 0))  # recepcion_dejar[0]
        self.assertEqual(movs[i + 1], (100, 0, 250, -180, 0, 0))  # directo a la pose libre

    # Verifica: tiempos simulados con atajos
    def test_tiempos_con_atajos(self):
        e, b = estrategia(3, tiempo_max_s=60.0, atajo_tras_recepcion=True, reusar_pinza_abierta=True)
        e.cambiar(NOMINAL, 'B'); t1 = b.reloj.t
        e.cambiar(NOMINAL, 'B')
        self.assertAlmostEqual(t1, 14.0)  # primer cambio: 12 mov + 5 pinza
        self.assertAlmostEqual(b.reloj.t - t1, 13.6)  # siguientes: 12 mov + 4 pinza
