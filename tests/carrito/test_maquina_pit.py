# Pruebas de la máquina del pit: estados, temporización y seguridad.

import bisect
import csv
import dataclasses
import itertools
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
from carrito.granprix_carrito import maquina_pit as mp
from carrito.granprix_carrito.maquina_pit import Estado, SalidaSegura, TRANSICIONES
from carrito.granprix_carrito.eventos_mision import RegistroEventos
from carrito.granprix_carrito.docks import DOCKS_HTML, mapa_a_dock
from carrito.granprix_carrito.mision import ConfigMision, Tiempos
from carrito.granprix_carrito.planificador import acople_valido
from simulacion.mision_simulada import Mundo

E = Estado  # alias del enum de estados
CALIBRADO = dict(escalas_ini=(1.01, 1.09))  # escalas iniciales cercanas a las reales
CICLO = ['ACOPLANDO', 'SOLICITANDO', 'ESPERANDO_RESULTADO', 'RECALIBRANDO', 'SALIENDO']  # estados del ciclo de un pit


# Avanza la misión hasta un estado
def hasta(m, estado, max_s=900.0, externos=None):
    fin = m.t + max_s
    while m.fsm.estado is not estado and m.t < fin:
        m.paso(externos)
    assert m.fsm.estado is estado, f'no se llegó a {estado}: {m.fsm.estado} {m.fsm.motivo}'
    return m


# Avanza s segundos
def avanzar(m, s, externos=None):
    fin = m.t + s
    while m.t < fin:
        m.paso(externos)


# Config de misión con otros plazos
def cfg_tiempos(**kw):
    return dataclasses.replace(ConfigMision(), tiempos=dataclasses.replace(Tiempos(), **kw))


# True si solo se publicaron ceros desde un instante
def solo_ceros(m, desde=0.0):
    return all((v, w) == (0.0, 0.0) for t, v, w in m.vel if t >= desde)


# Lo que el curso le dice al carrito; el test lo cambia en caliente
class Banderas:

    # Turno, bandera y enlace normales
    def __init__(self):
        self.turno, self.bandera, self.enlace = True, 'verde', True

    # Envía turno, bandera y enlace a la máquina
    def __call__(self, m):
        m.fsm.recibir_turno(self.turno)
        m.fsm.recibir_bandera(self.bandera)
        if self.enlace:
            m.fsm.recibir_enlace(True)


# Pruebas de mision completa
class TestMisionCompleta(unittest.TestCase):
    # Corre una misión completa una vez
    @classmethod
    def setUpClass(cls):
        cls.m = Mundo(**CALIBRADO, semilla=0)
        cls.estado = cls.m.correr()

    # Verifica: termina en fin con cuatro vueltas en menos de 12 minutos
    def test_termina_en_fin_con_cuatro_vueltas_en_menos_de_12_minutos(self):
        m = self.m
        self.assertEqual((self.estado, m.fsm.motivo), (E.FIN, None))
        self.assertEqual([v[0] for v in m.puerto.vueltas], [1, 2, 3, 4])
        self.assertLess(m.t - 1000.0, 720.0)

    # Verifica: secuencia de estados exacta
    def test_secuencia_de_estados_exacta(self):
        esperado = ['MIDIENDO'] + (CICLO + ['NAVEGANDO', 'MIDIENDO']) * 15 + CICLO + ['FIN']
        self.assertEqual([s for _, s in self.m.estados], esperado)

    # Verifica: una solicitud por parada con la pieza que trae
    def test_una_solicitud_por_parada_con_la_pieza_que_trae(self):
        sol = self.m.estacion.solicitudes
        self.assertEqual([e for e, _ in sol], [1, 2, 3, 4] * 4)
        self.assertEqual([d['pieza_trae'] for _, d in sol], [None, 'A', 'B', 'C'] * 4)

    # Verifica: nunca se solicita fuera de tolerancia segun la pose verdadera
    def test_nunca_se_solicita_fuera_de_tolerancia_segun_la_pose_verdadera(self):
        for e, d in self.m.estacion.solicitudes:
            dx, dy, deg = d['verdadera']
            self.assertLessEqual(dx * dx + dy * dy, 0.04 ** 2, msg=e)
            self.assertLessEqual(abs(deg), 6.0, msg=e)
            mx, my, mdeg = d['medida']['dx'], d['medida']['dy'], d['medida']['dth']
            self.assertLess(abs(mx - dx), 0.01)
            self.assertLess(abs(my - dy), 0.01)
            self.assertLess(abs(mdeg - deg), 1.0)

    # Verifica: eventos y vueltas del contrato
    def test_eventos_y_vueltas_del_contrato(self):
        m = self.m
        self.assertEqual([e for _, t, e in m.puerto.eventos if t == 'pit_ok'], [1, 2, 3, 4] * 4)
        for numero, t_ini, t_fin, est in m.puerto.vueltas:
            self.assertGreater(t_fin, t_ini)
            self.assertEqual(est, (1, 2, 3, 4))
        self.assertEqual(sum(1 for _, t, _ in m.puerto.eventos if t == 'reintento'),
                         sum(p.reintentos for p in m.mision.pits))

    # Verifica: solo hay velocidad en navegando y acoplando
    def test_solo_hay_velocidad_en_navegando_y_acoplando(self):
        m, tiempos = self.m, [t for t, _ in self.m.estados]
        nombres = [s for _, s in self.m.estados]
        self.assertTrue(m.vel)
        for t, v, w in m.vel:
            i = bisect.bisect_right(tiempos, t) - 1
            estado = nombres[i] if i >= 0 else 'ESPERA'
            if estado not in ('NAVEGANDO', 'ACOPLANDO'):
                self.assertEqual((v, w), (0.0, 0.0), msg=(t - 1000.0, estado))

    # Verifica: registro de pits completo y pits lentos contados
    def test_registro_de_pits_completo_y_pits_lentos_contados(self):
        m = self.m
        pits = m.mision.pits
        self.assertEqual(len(pits), 16)
        self.assertTrue(all(p.valido and p.t_pit_s is not None and p.cd is not None for p in pits))
        self.assertEqual(m.fsm.pits_lentos, sum(1 for p in pits if p.t_pit_s > 10.0))
        for p in pits:
            if p.correcciones == 0:
                self.assertLess(p.t_pit_s, 10.0)  # sin corrección cabe (con 5.8 s de intercambio)
            self.assertAlmostEqual(p.t_pit_s > 10.0, p.correcciones > 0, msg=p)  # y con corrección no

    # Verifica: un reset de pose por parada
    def test_un_reset_de_pose_por_parada(self):
        self.assertEqual(self.m.puerto.resets, 16)

    # Verifica: exporta pits csv
    def test_exporta_pits_csv(self):
        with tempfile.TemporaryDirectory() as d:
            self.m.mision.exportar_pits(str(Path(d) / 'p.csv'))
            self.assertEqual(len((Path(d) / 'p.csv').read_text().strip().splitlines()), 17)

    # Verifica: fin mantiene ceros y no se mueve
    def test_fin_mantiene_ceros_y_no_se_mueve(self):
        m, n = self.m, len(self.m.vel)
        avanzar(m, 2.0)
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertGreaterEqual(len(m.vel) - n, 35)
        self.assertTrue(solo_ceros(m, m.vel[n][0]))


# Pruebas de transiciones
class TestTransiciones(unittest.TestCase):
    # Verifica: solo las transiciones declaradas
    def test_solo_las_transiciones_declaradas(self):
        m = Mundo()
        for a, b in itertools.product(Estado, Estado):
            m.fsm.estado = a
            if b is E.FALLA or b in TRANSICIONES[a]:
                m.fsm._ir(b)
            else:
                with self.assertRaises(RuntimeError, msg=(a, b)):
                    m.fsm._ir(b)

    # Verifica: falla es alcanzable desde cualquier estado y solo sale por reiniciar
    def test_falla_es_alcanzable_desde_cualquier_estado_y_solo_sale_por_reiniciar(self):
        for e in Estado:
            self.assertTrue(e is E.FALLA or e in TRANSICIONES)
        self.assertEqual(TRANSICIONES[E.FALLA], {E.ESPERA})
        self.assertEqual(TRANSICIONES[E.FIN], {E.ESPERA})

    # Verifica: los diez estados de la especificacion
    def test_los_diez_estados_de_la_especificacion(self):
        self.assertEqual([e.value for e in Estado], ['ESPERA', 'NAVEGANDO', 'MIDIENDO', 'ACOPLANDO', 'SOLICITANDO',
                                                     'ESPERANDO_RESULTADO', 'RECALIBRANDO', 'SALIENDO', 'FIN', 'FALLA'])


# Pruebas de autorizacion
class TestAutorizacion(unittest.TestCase):
    # Verifica: sin turno no arranca ni publica nada
    def test_sin_turno_no_arranca_ni_publica_nada(self):
        for turno in (None, False):
            m = Mundo(**CALIBRADO)
            b = Banderas()
            b.turno = turno
            if turno is None:
                b.__call__ = None
            avanzar(m, 30.0, (lambda mm: (mm.fsm.recibir_enlace(True), mm.fsm.recibir_bandera('verde')) if turno is None else b(mm)))
            self.assertEqual((m.fsm.estado, m.vel, m.estacion.solicitudes), (E.ESPERA, [], []))

    # Verifica: sin enlace no arranca
    def test_sin_enlace_no_arranca(self):
        m = Mundo(**CALIBRADO)
        b = Banderas()
        b.enlace = False
        avanzar(m, 30.0, b)
        self.assertEqual((m.fsm.estado, m.vel), (E.ESPERA, []))

    # Verifica: bandera roja no arranca
    def test_bandera_roja_no_arranca(self):
        m = Mundo(**CALIBRADO)
        b = Banderas()
        b.bandera = 'roja'
        avanzar(m, 10.0, b)
        self.assertEqual(m.fsm.estado, E.ESPERA)
        b.bandera = 'verde'
        avanzar(m, 1.0, b)
        self.assertNotEqual(m.fsm.estado, E.ESPERA)

    # Verifica: turno retirado en marcha frena de inmediato
    def test_turno_retirado_en_marcha_frena_de_inmediato(self):
        m, b = Mundo(**CALIBRADO), Banderas()
        hasta(m, E.NAVEGANDO, externos=b)
        avanzar(m, 5.0, b)
        self.assertNotEqual((m.planta._v, m.planta._w), (0.0, 0.0))  # ya está avanzando
        b.turno = False
        m.fsm.recibir_turno(False)
        m.paso(b)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'SIN_AUTORIZACION'))
        self.assertEqual((m.planta._v, m.planta._w), (0.0, 0.0))
        self.assertTrue(solo_ceros(m, m.estados[-1][0]))

    # Verifica: bandera roja detiene en cada estado activo
    def test_bandera_roja_detiene_en_cada_estado_activo(self):
        for objetivo in (E.MIDIENDO, E.ACOPLANDO, E.SOLICITANDO, E.ESPERANDO_RESULTADO, E.RECALIBRANDO, E.SALIENDO, E.NAVEGANDO):
            m, b = Mundo(**CALIBRADO), Banderas()
            hasta(m, objetivo, externos=b)
            m.fsm.recibir_bandera('roja')
            b.bandera = 'roja'
            m.paso(b)
            self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'BANDERA_ROJA'), msg=objetivo)
            self.assertEqual(m.planta._v, 0.0)

    # Verifica: enlace perdido detiene tras enlace max
    def test_enlace_perdido_detiene_tras_enlace_max(self):
        m, b = Mundo(**CALIBRADO), Banderas()
        hasta(m, E.NAVEGANDO, externos=b)
        avanzar(m, 5.0, b)
        b.enlace = False
        t0 = m.t
        while m.fsm.estado is E.NAVEGANDO and m.t - t0 < 10:
            m.paso(b)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'ENLACE_PERDIDO'))
        self.assertAlmostEqual(m.t - t0, 2.0, delta=0.6)
        self.assertEqual(m.planta._v, 0.0)

    # Verifica: estacion offline detiene
    def test_estacion_offline_detiene(self):
        m, b = Mundo(**CALIBRADO), Banderas()
        hasta(m, E.NAVEGANDO, externos=b)
        m.fsm.recibir_estacion(m.mision.estacion, 'OFFLINE')
        m.paso(b)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'ESTACION_OFFLINE'))

    # Verifica: tanda agotada
    def test_tanda_agotada(self):
        m = Mundo(cfg_mision=cfg_tiempos(tanda_max_s=60.0), **CALIBRADO)
        m.correr(200.0)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'TANDA_AGOTADA'))
        self.assertAlmostEqual(m.t - 1000.0, 60.0, delta=1.0)


# Pruebas de intercambio
class TestIntercambio(unittest.TestCase):
    # Verifica: la salida segura filtra la velocidad
    def test_la_salida_segura_filtra_la_velocidad(self):
        enviados, permitido = [], [True]

        # Salida cruda que guarda lo enviado
        class Raw:
            # Guarda (v, w)
            def publicar(self, v, w):
                enviados.append((v, w))
        s = SalidaSegura(Raw(), lambda: permitido[0])
        s.publicar(0.1, 0.3)
        permitido[0] = False
        s.publicar(0.1, 0.3)
        self.assertEqual(enviados, [(0.1, 0.3), (0.0, 0.0)])

    # Verifica: puede mover solo en navegando y acoplando y sin intercambio
    def test_puede_mover_solo_en_navegando_y_acoplando_y_sin_intercambio(self):
        m = Mundo(**CALIBRADO)
        Banderas()(m)
        s = m.fsm.seg
        m.fsm.entorno.t_inicio = m.t
        for e in Estado:
            self.assertEqual(s.puede_mover(e), e in (E.NAVEGANDO, E.ACOPLANDO), msg=e)
        m.fsm.entorno.intercambio = True
        self.assertFalse(s.puede_mover(E.NAVEGANDO))
        m.fsm.entorno.intercambio = False
        m.fsm.recibir_estacion(3, 'CAMBIANDO')  # otra estación (la 1 la maneja la simulada)
        self.assertFalse(s.puede_mover(E.ACOPLANDO))

    # Verifica: el carrito espera quieto hasta el resultado
    def test_el_carrito_espera_quieto_hasta_el_resultado(self):
        m = Mundo(**CALIBRADO, t_cambio=9.0)
        hasta(m, E.ESPERANDO_RESULTADO)
        t0 = m.t
        avanzar(m, 8.0)
        self.assertEqual(m.fsm.estado, E.ESPERANDO_RESULTADO)
        self.assertTrue(m.fsm.entorno.intercambio)
        self.assertTrue(solo_ceros(m, t0))
        hasta(m, E.SALIENDO)
        self.assertFalse(m.fsm.entorno.intercambio)

    # Verifica: no sale mientras alguna estacion siga cambiando
    def test_no_sale_mientras_alguna_estacion_siga_cambiando(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.SALIENDO)
        m.fsm.recibir_estacion(3, 'CAMBIANDO')
        t0 = m.t
        avanzar(m, 2.0)
        self.assertEqual(m.fsm.estado, E.SALIENDO)
        self.assertTrue(solo_ceros(m, t0))
        m.fsm.recibir_estacion(3, 'LISTA')
        avanzar(m, 0.2)
        self.assertEqual(m.fsm.estado, E.NAVEGANDO)

    # Verifica: si el intercambio no termina falla por plazo
    def test_si_el_intercambio_no_termina_falla_por_plazo(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.SALIENDO)
        m.fsm.recibir_estacion(3, 'CAMBIANDO')
        avanzar(m, 4.0)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'TIMEOUT_SALIENDO'))
        self.assertEqual(m.planta._v, 0.0)

    # Verifica: un intercambio que arranca en plena marcha detiene el tramo
    def test_un_intercambio_que_arranca_en_plena_marcha_detiene_el_tramo(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.NAVEGANDO)
        avanzar(m, 5.0)
        m.fsm.recibir_estacion(2, 'CAMBIANDO')
        m.paso()
        self.assertEqual(m.fsm.estado, E.FALLA)
        self.assertEqual(m.planta._v, 0.0)


# Pruebas de resultado
class TestResultado(unittest.TestCase):
    # La estación rechaza las primeras `veces` solicitudes de `est`
    def rechazar(self, m, veces, est=2):
        cuenta = []

        # Rechaza las primeras solicitudes de la estación
        def respuesta(e, ok, deja):
            if e == est and len(cuenta) < veces:
                cuenta.append(e)
                return False, None
            return ok, deja
        m.estacion.respuesta = respuesta

    # Verifica: un rechazo no es falla ni intervencion el carrito reintenta
    def test_un_rechazo_no_es_falla_ni_intervencion_el_carrito_reintenta(self):
        m = Mundo(**CALIBRADO)
        self.rechazar(m, 1)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertEqual(len(m.estacion.solicitudes), 17)
        pit = m.mision.pits[1]
        self.assertEqual((pit.estacion, pit.valido, pit.rechazos, pit.reintentos), (2, True, 1, 1))
        self.assertEqual(m.mision.pits_invalidos, 0)
        tipos = [t for _, t, _ in m.puerto.eventos]
        self.assertEqual((tipos.count('reintento'), tipos.count('intervencion'), tipos.count('pit_ok')), (1, 0, 16))

    # Verifica: dos rechazos seguidos aun se toleran y el tercero es falla
    def test_dos_rechazos_seguidos_aun_se_toleran_y_el_tercero_es_falla(self):
        m = Mundo(**CALIBRADO)
        self.rechazar(m, 2)
        m.correr()
        self.assertEqual((m.fsm.estado, len(m.estacion.solicitudes), m.mision.pits[1].rechazos), (E.FIN, 18, 2))
        m = Mundo(**CALIBRADO)
        self.rechazar(m, 99)
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo, m.mision.estacion), (E.FALLA, 'RESULTADO_NO_OK', 2))
        self.assertEqual(len(m.estacion.solicitudes), 4)  # una de la estación 1 y tres de la 2
        self.assertFalse(m.mision.pits[-1].valido)
        self.assertEqual((m.mision.pits[-1].motivo, m.mision.pits[-1].rechazos), ('RESULTADO_NO_OK', 2))
        self.assertTrue(solo_ceros(m, m.t - 1.0))

    # Verifica: el presupuesto de reintentos se cuenta por parada
    def test_el_presupuesto_de_reintentos_se_cuenta_por_parada(self):
        m = Mundo(cfg_mision=cfg_tiempos(reintentos_por_parada=1), **CALIBRADO)
        self.rechazar(m, 1)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        m = Mundo(cfg_mision=cfg_tiempos(reintentos_por_parada=1), **CALIBRADO)
        self.rechazar(m, 2)
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'RESULTADO_NO_OK'))
        m = Mundo(cfg_mision=cfg_tiempos(reintentos_por_parada=0), **CALIBRADO)
        self.rechazar(m, 1)
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'RESULTADO_NO_OK'))

    # Verifica: el presupuesto se renueva en cada parada
    def test_el_presupuesto_se_renueva_en_cada_parada(self):
        m = Mundo(**CALIBRADO)
        rechazos = {}

        # Rechaza dos veces cada estación y luego acepta
        def respuesta(e, ok, deja):
            rechazos[e] = rechazos.get(e, 0) + 1
            return (False, None) if rechazos[e] <= 2 else (ok, deja)  # cada estación rechaza dos veces y luego acepta
        m.estacion.respuesta = respuesta
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertEqual([p.rechazos for p in m.mision.pits[:4]], [2, 2, 2, 2])

    # Verifica: un rechazo vuelve a medir y a acoplar antes de solicitar
    def test_un_rechazo_vuelve_a_medir_y_a_acoplar_antes_de_solicitar(self):
        m = Mundo(**CALIBRADO)
        self.rechazar(m, 1, est=1)
        hasta(m, E.ESPERANDO_RESULTADO)
        hasta(m, E.MIDIENDO)  # el rechazo lo devuelve a medir
        self.assertFalse(m.fsm.entorno.intercambio)
        self.assertTrue(solo_ceros(m, m.t - 0.5))
        hasta(m, E.ESPERANDO_RESULTADO)
        self.assertEqual(len(m.estacion.solicitudes), 2)

    # Verifica: solicita solo cuando la estacion esta esperando
    def test_solicita_solo_cuando_la_estacion_esta_esperando(self):
        m = Mundo(**CALIBRADO)
        m.fsm.recibir_estacion(1, 'LIBRE')
        hasta(m, E.SOLICITANDO)
        avanzar(m, 2.0)
        self.assertEqual((m.fsm.estado, len(m.estacion.solicitudes)), (E.SOLICITANDO, 0))
        m.fsm.recibir_estacion(1, 'ESPERANDO')
        avanzar(m, 0.2)
        self.assertEqual((m.fsm.estado, len(m.estacion.solicitudes)), (E.ESPERANDO_RESULTADO, 1))
        self.assertEqual((m.mision.pits[0].rechazos, m.mision.pits[0].reintentos), (0, 0))

    # Verifica: si la estacion no pasa a esperando falla por plazo sin solicitar
    def test_si_la_estacion_no_pasa_a_esperando_falla_por_plazo_sin_solicitar(self):
        m = Mundo(**CALIBRADO)
        m.fsm.recibir_estacion(1, 'CAMBIANDO')
        avanzar(m, 60.0)
        self.assertEqual((m.fsm.estado, m.fsm.motivo, len(m.estacion.solicitudes)), (E.FALLA, 'TIMEOUT_SOLICITANDO', 0))

    # Verifica: sin la compuerta de esperando solicita de inmediato
    def test_sin_la_compuerta_de_esperando_solicita_de_inmediato(self):
        cfg = dataclasses.replace(ConfigMision(), seguridad=dataclasses.replace(ConfigMision().seguridad, solicitar_solo_si_esperando=False))
        m = Mundo(cfg_mision=cfg, **CALIBRADO)
        m.fsm.recibir_estacion(1, 'LIBRE')
        hasta(m, E.ESPERANDO_RESULTADO)
        self.assertEqual(len(m.estacion.solicitudes), 1)

    # Verifica: el acople solo dispone de los reintentos que quedan en la parada
    def test_el_acople_solo_dispone_de_los_reintentos_que_quedan_en_la_parada(self):
        m = Mundo(**CALIBRADO)
        vistos, real = [], mp.acoplar_pasos

        # Registra los reintentos que recibe el acople
        def espia(medir, mover, cfg, *resto):
            vistos.append(cfg.reintentos)
            return real(medir, mover, cfg, *resto)
        self.rechazar(m, 2, est=1)
        with mock.patch.object(mp, 'acoplar_pasos', espia):
            m.correr()
        tope = m.fsm.cfg_acople.reintentos
        # 2 rechazos gastan 2 reintentos; la parada siguiente renueva
        self.assertEqual(vistos[:4], [min(tope, 2), min(tope, 1), 0, min(tope, 2)])

    # Verifica: el rechazo queda registrado con su motivo
    def test_el_rechazo_queda_registrado_con_su_motivo(self):
        reg = RegistroEventos(lambda: 1.7e9)
        m = Mundo(eventos=reg, **CALIBRADO)
        self.rechazar(m, 1)
        m.correr()
        res = [e for e in reg.eventos if e.tipo == 'resultado' and e.datos.get('ok') is False]
        self.assertEqual([(e.estacion, e.motivo) for e in res], [(2, 'FUERA_DE_TOLERANCIA')])
        (rech,) = [e for e in reg.eventos if e.tipo == 'rechazo']
        self.assertEqual((rech.estacion, rech.datos['restantes']), (2, 1))

    # Verifica: pieza inesperada no detiene la mision pero la marca
    def test_pieza_inesperada_no_detiene_la_mision_pero_la_marca(self):
        m = Mundo(**CALIBRADO)
        m.estacion.respuesta = lambda est, ok, deja: (True, 'Z') if est == 2 and len(m.estacion.solicitudes) == 2 else (ok, deja)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertEqual(m.mision.pits_invalidos, 1)
        self.assertEqual(m.mision.vueltas[0].estaciones, (1, 3, 4))
        self.assertTrue(any('PIEZA_INESPERADA' in t for _, _, t in m.puerto.avisos))
        self.assertEqual(sum(1 for _, t, _ in m.puerto.eventos if t == 'pit_ok'), 15)

    # Verifica: resultados fuera de lugar se ignoran
    def test_resultados_fuera_de_lugar_se_ignoran(self):
        m = Mundo(**CALIBRADO, t_cambio=9.0)
        self.assertFalse(m.fsm.recibir_resultado(1, True, 'A'))  # nadie lo esperaba
        hasta(m, E.ESPERANDO_RESULTADO)
        self.assertFalse(m.fsm.recibir_resultado(3, True, 'C'))  # de otra estación
        self.assertEqual(m.fsm.ignorados, 2)
        self.assertEqual(m.fsm.estado, E.ESPERANDO_RESULTADO)
        self.assertTrue(m.fsm.recibir_resultado(1, True, 'A'))
        self.assertFalse(m.fsm.recibir_resultado(1, False, None))  # duplicado
        hasta(m, E.SALIENDO)
        self.assertTrue(m.mision.pits[0].valido)


# Pruebas de acople y medicion
class TestAcopleYMedicion(unittest.TestCase):
    # Verifica: sin tag al llegar falla por plazo sin solicitar
    def test_sin_tag_al_llegar_falla_por_plazo_sin_solicitar(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.NAVEGANDO)
        m.tag_activo = False
        m.correr(100.0)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'TIMEOUT_MIDIENDO'))
        self.assertEqual(len(m.estacion.solicitudes), 1)  # solo la del E1
        self.assertTrue(solo_ceros(m, m.estados[-1][0]))  # desde la falla, solo ceros

    # Verifica: un acople que no llega a tolerancia falla y no solicita
    def test_un_acople_que_no_llega_a_tolerancia_falla_y_no_solicita(self):
        m = Mundo(cfg_acople=dataclasses.replace(Mundo().cfg_acople, error_max_m=0.04), ca=1.04, escalas_ini=(1.0, 1.0))
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'ACOPLE_FUERA_DE_ALCANCE'))
        self.assertEqual(len(m.estacion.solicitudes), 1)

    # Verifica: aprende las escalas y llega cada vez mejor
    def test_aprende_las_escalas_y_llega_cada_vez_mejor(self):
        m = Mundo(ca=1.04, escalas_ini=(1.0, 1.0), semilla=3)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertAlmostEqual(m.fsm.calibrador.estimador.escalas.ca, 1.04, delta=0.02)
        pits = m.mision.pits
        self.assertGreater(sum(p.err_pos_pre_m for p in pits[1:5]) / 4, 2 * sum(p.err_pos_pre_m for p in pits[-8:]) / 8)
        self.assertTrue(all(p.valido for p in pits))


    # Verifica: cada reintento del acople se reporta en su estacion
    def test_cada_reintento_del_acople_se_reporta_en_su_estacion(self):
        base = Mundo().cfg_acople
        m = Mundo(**CALIBRADO, cfg_acople=dataclasses.replace(base, ganancia_pos=0.7, ganancia_ang=0.7, presupuesto_s=None), semilla=0)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        esperados = [p.estacion for p in m.mision.pits for _ in range(p.reintentos)]
        self.assertGreater(len(esperados), 0)
        self.assertEqual([e for _, t, e in m.puerto.eventos if t == 'reintento'], esperados)
        self.assertTrue(all(p.reintentos <= 2 for p in m.mision.pits))  # el reto permite 2

    # Verifica: con ganancia baja el presupuesto de tiempo del acople aborta la mision
    def test_con_ganancia_baja_el_presupuesto_de_tiempo_del_acople_aborta_la_mision(self):
        base = Mundo().cfg_acople
        m = Mundo(**CALIBRADO, cfg_acople=dataclasses.replace(base, ganancia_pos=0.7, ganancia_ang=0.7))
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'ACOPLE_SIN_TIEMPO'))
        self.assertEqual(len(m.estacion.solicitudes), sum(1 for p in m.mision.pits if p.valido))  # el pit fallido no solicitó


# Pruebas de reset
class TestReset(unittest.TestCase):
    # Verifica: reintenta si odom no ha llegado
    def test_reintenta_si_odom_no_ha_llegado(self):
        m = Mundo(**CALIBRADO, reset_tras_intentos=2)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertEqual(m.puerto.resets, 16)  # los dos rechazos se reintentaron
        self.assertFalse(any('reset de pose rechazado' in t for _, _, t in m.puerto.avisos))

    # Verifica: un reset rechazado no detiene la mision
    def test_un_reset_rechazado_no_detiene_la_mision(self):
        m = Mundo(**CALIBRADO, reset_tras_intentos=999)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertEqual(m.puerto.resets, 0)
        self.assertEqual(sum('reset de pose rechazado' in t for _, _, t in m.puerto.avisos), 16)

    # Verifica: sin servicio de reset se sigue
    def test_sin_servicio_de_reset_se_sigue(self):
        m = Mundo(**CALIBRADO)
        m.puerto.pedir_reset = lambda: False
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertTrue(any('no disponible' in t for _, _, t in m.puerto.avisos))


# E2 retiró A y falló antes de colocar B
class TestFallaEnLaManipulacion(unittest.TestCase):

    # Misión donde E2 falla en la manipulación
    def e2_falla(self, **kw):
        m = Mundo(**CALIBRADO, **kw)
        m.estacion.falla_manipulacion = lambda est: est == 2
        return m

    # Verifica: el carro queda detenido y no vuelve a solicitar
    def test_el_carro_queda_detenido_y_no_vuelve_a_solicitar(self):
        m = self.e2_falla()
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo, m.mision.estacion), (E.FALLA, 'FALLA_EN_MANIPULACION', 2))
        self.assertEqual([e for e, _ in m.estacion.solicitudes], [1, 2])
        pit = m.mision.pits[-1]
        self.assertEqual((pit.estacion, pit.valido, pit.motivo, pit.intercambio, pit.rechazos, pit.reintentos),
                         (2, False, 'FALLA_EN_MANIPULACION', 'falla_manipulacion', 0, 0))
        t0 = m.t
        for _ in range(1200):  # un minuto: la estación vuelve a ESPERANDO y no cambia nada
            m.paso(None)
        self.assertEqual(m.fsm.entorno.estaciones[2], 'ESPERANDO')
        self.assertEqual((m.fsm.estado, len(m.estacion.solicitudes)), (E.FALLA, 2))
        self.assertTrue(solo_ceros(m, t0 - 1.0))

    # Verifica: falla igual con los reintentos sin gastar
    def test_falla_igual_con_los_reintentos_sin_gastar(self):
        m = self.e2_falla()
        m.correr()
        self.assertEqual(m.fsm._restantes, 2)  # no se intentó "reparar" con otra solicitud

    # Verifica: un rechazo previo confirmado se reintenta pero la falla posterior no
    def test_un_rechazo_previo_confirmado_se_reintenta_pero_la_falla_posterior_no(self):
        m = self.e2_falla()
        intentos = []

        # Rechaza la primera solicitud de E2
        def respuesta(est, ok, deja):
            intentos.append(est)
            return (False, None, 'SIN_TURNO') if est == 2 and intentos.count(2) == 1 else (ok, deja)
        m.estacion.respuesta = respuesta
        m.correr()
        self.assertEqual([e for e, _ in m.estacion.solicitudes], [1, 2, 2])  # rechazada, reintentada y ya sí aceptada... y falló
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'FALLA_EN_MANIPULACION'))
        self.assertEqual(m.mision.pits[-1].rechazos, 1)

    # Verifica: todos los motivos previos confirmados se reintentan
    def test_todos_los_motivos_previos_confirmados_se_reintentan(self):
        for motivo in ConfigMision().seguridad.rechazos_previos:
            m = Mundo(**CALIBRADO)
            hechos = []
            m.estacion.respuesta = lambda est, ok, deja: (hechos.append(1) or False, None, motivo) if est == 1 and not hechos else (ok, deja)
            m.correr()
            self.assertEqual((m.fsm.estado, len(m.estacion.solicitudes)), (E.FIN, 17), msg=motivo)

    # Verifica: un rechazo sin motivo conocido no se reintenta
    def test_un_rechazo_sin_motivo_conocido_no_se_reintenta(self):
        for motivo in (None, 'MOTIVO_NUEVO', ''):
            m = Mundo(**CALIBRADO)
            m.estacion.respuesta = lambda est, ok, deja, motivo=motivo: (False, None, motivo) if est == 2 else (ok, deja)
            m.correr()
            self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'RECHAZO_NO_CONFIRMADO'), msg=motivo)
            self.assertEqual([e for e, _ in m.estacion.solicitudes], [1, 2], msg=motivo)
            self.assertEqual(m.mision.pits[-1].intercambio, 'rechazo_sin_confirmar')

    # Verifica: si la estacion llego a cambiando un motivo previo ya no basta
    def test_si_la_estacion_llego_a_cambiando_un_motivo_previo_ya_no_basta(self):
        m = Mundo(**CALIBRADO, t_cambio=99.0)
        hasta(m, E.ESPERANDO_RESULTADO)
        self.assertEqual(m.fsm.entorno.estaciones[1], 'CAMBIANDO')
        self.assertTrue(m.fsm.recibir_resultado(1, False, None, 'BANDERA_ROJA'))
        avanzar(m, 0.1)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'FALLA_EN_MANIPULACION'))

    # Verifica: un t cambio positivo tambien prueba que el brazo trabajo
    def test_un_t_cambio_positivo_tambien_prueba_que_el_brazo_trabajo(self):
        m = Mundo(**CALIBRADO, t_cambio=99.0)
        hasta(m, E.ESPERANDO_RESULTADO)
        m.fsm._manipulando = False  # aunque el estado CAMBIANDO se hubiera perdido
        self.assertTrue(m.fsm.recibir_resultado(1, False, None, 'SIN_TURNO', 3.2))
        avanzar(m, 0.1)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'FALLA_EN_MANIPULACION'))

    # Verifica: sin t cambio ni cambiando un motivo previo si se reintenta
    def test_sin_t_cambio_ni_cambiando_un_motivo_previo_si_se_reintenta(self):
        m = Mundo(**CALIBRADO, t_cambio=99.0)
        hasta(m, E.ESPERANDO_RESULTADO)
        m.fsm._manipulando = False
        self.assertTrue(m.fsm.recibir_resultado(1, False, None, 'SIN_TURNO', None))
        avanzar(m, 0.1)
        self.assertEqual(m.fsm.estado, E.MIDIENDO)

    # Verifica: los motivos previos se cargan de la configuracion
    def test_los_motivos_previos_se_cargan_de_la_configuracion(self):
        cfg = dataclasses.replace(ConfigMision(), seguridad=dataclasses.replace(ConfigMision().seguridad, rechazos_previos=('RARO',)))
        m = Mundo(cfg_mision=cfg, **CALIBRADO)
        m.estacion.respuesta = lambda est, ok, deja: (False, None, 'RARO') if est == 1 and not m.estacion.solicitudes[1:] else (ok, deja)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)


# El resultado del intercambio y el del reset se registran por separado
class TestSecuenciaDelPit(unittest.TestCase):

    # Misión con el reset en el modo dado
    def corrida(self, reset):
        m = Mundo(**CALIBRADO, reset=reset)
        self.assertEqual(m.correr(), E.FIN)
        return m

    # Verifica: reset aplicado la secuencia esta completa
    def test_reset_aplicado_la_secuencia_esta_completa(self):
        m = self.corrida('aplicado')
        self.assertTrue(all((p.intercambio, p.reset, p.reset_motivo, p.secuencia_completa) == ('ok', 'aplicado', None, True) for p in m.mision.pits))
        self.assertEqual((m.mision.pits_incompletos, m.fsm.instantanea()['pits_incompletos']), (0, 0))
        self.assertEqual(m.puerto.resets, 16)

    # Verifica: reset rechazado la entrega vale pero la secuencia queda incompleta
    def test_reset_rechazado_la_entrega_vale_pero_la_secuencia_queda_incompleta(self):
        m = self.corrida('rechazado')
        self.assertTrue(all((p.valido, p.intercambio, p.reset, p.reset_motivo, p.secuencia_completa) == (True, 'ok', 'rechazado', 'SALTO_EXCESIVO', False)
                            for p in m.mision.pits))
        self.assertEqual(m.fsm.instantanea()['pits_incompletos'], 16)
        self.assertEqual(sum('secuencia incompleta' in t for _, _, t in m.puerto.avisos), 16)

    # Verifica: reset no disponible la entrega vale pero la secuencia queda incompleta
    def test_reset_no_disponible_la_entrega_vale_pero_la_secuencia_queda_incompleta(self):
        m = self.corrida('no_disponible')
        self.assertTrue(all((p.valido, p.intercambio, p.reset, p.reset_motivo, p.secuencia_completa) == (True, 'ok', 'no_disponible', None, False)
                            for p in m.mision.pits))
        self.assertEqual(m.mision.pits_incompletos, 16)

    # Verifica: los tres casos son distinguibles en el csv y en los eventos
    def test_los_tres_casos_son_distinguibles_en_el_csv_y_en_los_eventos(self):
        for reset, motivo in (('aplicado', None), ('rechazado', 'SALTO_EXCESIVO'), ('no_disponible', None)):
            reg = RegistroEventos(lambda: 1.7e9)
            m = Mundo(eventos=reg, **CALIBRADO, reset=reset)
            m.correr()
            with tempfile.TemporaryDirectory() as d:
                ruta = f'{d}/pits.csv'
                m.mision.exportar_pits(ruta)
                with open(ruta, newline='') as f:
                    filas = list(csv.DictReader(f))
            self.assertEqual(len(filas), 16)
            self.assertEqual({(r['intercambio'], r['reset'], r['reset_motivo'], r['secuencia_completa']) for r in filas},
                             {('ok', reset, motivo or '', str(reset == 'aplicado'))}, msg=reset)
            cerrados = [e.datos for e in reg.eventos if e.tipo == 'pit_cerrado']
            self.assertEqual({(c['intercambio'], c['reset'], c['secuencia_completa']) for c in cerrados}, {('ok', reset, reset == 'aplicado')})

    # Verifica: un intercambio fallido no llega al reset
    def test_un_intercambio_fallido_no_llega_al_reset(self):
        m = Mundo(**CALIBRADO)
        m.estacion.falla_manipulacion = lambda est: est == 3
        m.correr()
        pit = m.mision.pits[-1]
        self.assertEqual((pit.intercambio, pit.reset, pit.secuencia_completa), ('falla_manipulacion', None, False))
        self.assertEqual(m.puerto.resets, 2)  # solo E1 y E2 alcanzaron a pedirlo

    # Verifica: pieza inesperada tampoco cuenta como secuencia completa
    def test_pieza_inesperada_tampoco_cuenta_como_secuencia_completa(self):
        m = Mundo(**CALIBRADO)
        m.estacion.respuesta = lambda est, ok, deja: (True, 'Z') if est == 2 and len(m.estacion.solicitudes) == 2 else (ok, deja)
        m.correr()
        p = m.mision.pits[1]
        self.assertEqual((p.valido, p.intercambio, p.reset, p.secuencia_completa), (False, 'pieza_inesperada', 'aplicado', False))

    # Verifica: el reset que nunca responde aborta sin inventar un resultado
    def test_el_reset_que_nunca_responde_aborta_sin_inventar_un_resultado(self):
        m = Mundo(**CALIBRADO)
        m.puerto.resultado_reset = lambda: None
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'TIMEOUT_RECALIBRANDO'))
        p = m.mision.pits[0]
        self.assertEqual((p.intercambio, p.reset, p.secuencia_completa), ('ok', None, False))

    # Verifica: el mundo rechaza un modo de reset desconocido
    def test_el_mundo_rechaza_un_modo_de_reset_desconocido(self):
        with self.assertRaises(ValueError):
            Mundo(**CALIBRADO, reset='a_medias')


# Pits que terminan a los 9
class TestTiempoDePit(unittest.TestCase):

    # Corre hasta cerrar el primer pit
    @staticmethod
    def primer_pit(t_cambio):
        reg = RegistroEventos(lambda: 1.7e9)
        m = Mundo(eventos=reg, t_cambio=t_cambio, **CALIBRADO)
        reg._reloj = lambda: 1.7e9 + m.t  # los eventos llevan el tiempo del reloj simulado
        while not (m.mision.pits and m.mision.pits[0].t_pit_s is not None) and m.fsm.estado is not E.FALLA:
            m.paso(None)
        return m, reg

    # El pit dura ~(base + t_cambio) y crece en escalones de 0.05 s
    @classmethod
    def t_cambio_para(cls, objetivo):
        lo, hi = 0.0, objetivo
        for _ in range(14):
            medio = (lo + hi) / 2
            if cls.primer_pit(medio)[0].mision.pits[0].t_pit_s > objetivo - 0.06:
                hi = medio
            else:
                lo = medio
        return hi

    # Eventos pit_vencido
    def vencidos(self, reg):
        return [e for e in reg.eventos if e.tipo == 'pit_vencido']

    # Verifica: pits de 9 y 10 s cumplen y el de 11 s registra su exceso
    def test_pits_de_9_y_10_s_cumplen_y_el_de_11_s_registra_su_exceso(self):
        for objetivo, lento in ((9.0, False), (10.0, False), (11.0, True)):
            m, reg = self.primer_pit(self.t_cambio_para(objetivo))
            pit = m.mision.pits[0]
            self.assertAlmostEqual(pit.t_pit_s, objetivo, delta=0.06, msg=objetivo)
            self.assertEqual(m.fsm.pits_lentos, int(lento), msg=objetivo)
            self.assertEqual(len(self.vencidos(reg)), int(lento), msg=objetivo)
            if lento:
                self.assertAlmostEqual(pit.exceso_s, pit.t_pit_s - 10.0, places=6)
                self.assertGreater(pit.exceso_s, 0.9)
            else:
                self.assertEqual(pit.exceso_s, 0.0, msg=objetivo)
            fila = next(e.datos for e in reg.eventos if e.tipo == 'pit')
            self.assertEqual(fila['exceso_s'], pit.exceso_s)
            self.assertEqual(m.fsm.estado, E.NAVEGANDO, msg='un pit lento no aborta')

    # Verifica: la frontera de 10 s cae entre dos pasos consecutivos
    def test_la_frontera_de_10_s_cae_entre_dos_pasos_consecutivos(self):
        previo = None
        for k in range(0, 400):
            tc = 7.4 + k * 0.01
            m, _ = self.primer_pit(tc)
            pit = m.mision.pits[0]
            self.assertEqual(pit.exceso_s > 0, pit.t_pit_s > 10.0 + 1e-9, msg=tc)
            self.assertEqual(m.fsm.pits_lentos, int(pit.exceso_s > 0), msg=tc)
            if pit.exceso_s > 0:
                self.assertIsNotNone(previo)
                self.assertLessEqual(previo, 10.0 + 1e-9)
                return
            previo = pit.t_pit_s
        self.fail('nunca pasó de 10 s')

    # Verifica: exactamente 10 s cumple con el reloj simulado y un pelo mas no
    def test_exactamente_10_s_cumple_con_el_reloj_simulado_y_un_pelo_mas_no(self):
        m = Mundo(**CALIBRADO)
        f = m.fsm
        for t_pit, lento in ((9.0, False), (10.0, False), (10.0 + 1e-12, False), (10.01, True), (11.0, True)):
            f.mision.reiniciar()
            f._reg = f.mision.abrir_pit(0.0)
            f._t_freno, f.pits_lentos, f._pit_vencido = 500.0, 0, False
            f.estado = E.SALIENDO
            f._cerrar_tiempo(500.0 + t_pit)
            self.assertEqual((f._reg.exceso_s > 0, f.pits_lentos), (lento, int(lento)), msg=t_pit)
            self.assertAlmostEqual(f._reg.exceso_s, max(0.0, t_pit - 10.0) if lento else 0.0, places=9)

    # Verifica: un pit lento se cuenta una sola vez
    def test_un_pit_lento_se_cuenta_una_sola_vez(self):
        m, reg = self.primer_pit(11.0)
        self.assertEqual((m.fsm.pits_lentos, len(self.vencidos(reg))), (1, 1))
        self.assertAlmostEqual(self.vencidos(reg)[0].datos['limite_s'], 10.0)

    # Verifica: pit que vence con el brazo ocupado registra el exceso y espera quieto
    def test_pit_que_vence_con_el_brazo_ocupado_registra_el_exceso_y_espera_quieto(self):
        m, reg = self.primer_pit(13.0)
        (v,) = self.vencidos(reg)
        self.assertTrue(v.datos['brazo_ocupado'])
        self.assertEqual(v.datos['en'], 'ESPERANDO_RESULTADO')
        self.assertAlmostEqual(v.datos['t_pit_s'], 10.0, delta=0.06)
        pit = m.mision.pits[0]
        self.assertGreater(pit.exceso_s, 3.0)
        self.assertEqual((pit.valido, pit.intercambio, pit.secuencia_completa), (True, 'ok', True))
        sol = next(e.ts for e in reg.eventos if e.tipo == 'solicitud')
        res = next(e.ts for e in reg.eventos if e.tipo == 'resultado')
        self.assertGreater(res - sol, 12.0)
        self.assertTrue(solo_ceros(m, 1000.0 + (sol - 1.7e9)))  # desde la solicitud, durante la espera, no salió velocidad

    # Verifica: pit que nunca termina se aborta y deja su duracion y su exceso
    def test_pit_que_nunca_termina_se_aborta_y_deja_su_duracion_y_su_exceso(self):
        m, reg = self.primer_pit(60.0)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'TIMEOUT_ESPERANDO_RESULTADO'))
        pit = m.mision.pits[0]
        self.assertEqual((pit.valido, pit.motivo, pit.intercambio, pit.reset, pit.secuencia_completa),
                         (False, 'TIMEOUT_ESPERANDO_RESULTADO', None, None, False))
        self.assertGreater(pit.t_pit_s, 15.0)
        self.assertAlmostEqual(pit.exceso_s, pit.t_pit_s - 10.0, places=6)
        (v,) = self.vencidos(reg)
        self.assertTrue(v.datos['brazo_ocupado'])
        tipos = [e.tipo for e in reg.eventos]
        self.assertLess(tipos.index('pit_vencido'), tipos.index('falla'))
        self.assertEqual((m.fsm.pits_lentos, len(m.estacion.solicitudes)), (1, 1))
        self.assertTrue(solo_ceros(m, m.t - 5.0))
        with tempfile.TemporaryDirectory() as d:
            m.mision.exportar_pits(f'{d}/pits.csv')
            with open(f'{d}/pits.csv', newline='') as f:
                (fila,) = list(csv.DictReader(f))
        self.assertEqual((fila['valido'], fila['motivo'], fila['secuencia_completa']), ('False', 'TIMEOUT_ESPERANDO_RESULTADO', 'False'))
        self.assertGreater(float(fila['exceso_s']), 5.0)

    # Verifica: un pit abortado antes de los 10 s no cuenta como lento
    def test_un_pit_abortado_antes_de_los_10_s_no_cuenta_como_lento(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.ACOPLANDO)
        m.fsm.parar()
        pit = m.mision.pits[0]
        self.assertEqual((m.fsm.estado, pit.valido, pit.exceso_s, m.fsm.pits_lentos), (E.FALLA, False, 0.0, 0))
        self.assertLess(pit.t_pit_s, 10.0)

    # Verifica: el reinicio pone a cero los pits lentos
    def test_el_reinicio_pone_a_cero_los_pits_lentos(self):
        m, _ = self.primer_pit(60.0)
        self.assertEqual(m.fsm.pits_lentos, 1)
        self.assertTrue(m.fsm.reiniciar())
        self.assertEqual(m.fsm.pits_lentos, 0)


# Deja fijado el comportamiento ACTUAL
class TestRetornos(unittest.TestCase):

    # Corre una misión completa una vez
    @classmethod
    def setUpClass(cls):
        cls.reg = RegistroEventos(lambda: 1.7e9)
        cls.m = Mundo(**CALIBRADO, eventos=cls.reg)
        cls.reg._reloj = lambda: 1.7e9 + cls.m.t
        cls.estado = cls.m.correr()

    # Verifica: la mision termina con los 16 servicios
    def test_la_mision_termina_con_los_16_servicios(self):
        self.assertEqual(self.estado, E.FIN)
        self.assertEqual([e for e, _ in self.m.estacion.solicitudes], [1, 2, 3, 4] * 4)
        self.assertEqual(len(self.m.mision.vueltas), 4)
        self.assertTrue(all(v.estaciones == (1, 2, 3, 4) for v in self.m.mision.vueltas))

    # Verifica: hay quince tramos y solo tres son retornos a e1
    def test_hay_quince_tramos_y_solo_tres_son_retornos_a_e1(self):
        destinos = [e.estacion for e in self.reg.eventos if e.tipo == 'estado' and e.estado == 'NAVEGANDO']
        self.assertEqual(destinos, [2, 3, 4, 1] * 3 + [2, 3, 4])
        self.assertEqual(destinos.count(1), 3)
        retornos = [(e.vuelta, e.estacion) for e in self.reg.eventos if e.tipo == 'estado' and e.estado == 'NAVEGANDO' and e.estacion == 1]
        self.assertEqual(retornos, [(2, 1), (3, 1), (4, 1)])  # a las vueltas 2, 3 y 4; ninguno tras la vuelta 4

    # Verifica: el carro se queda en e4 y no hay una carga 17
    def test_el_carro_se_queda_en_e4_y_no_hay_una_carga_17(self):
        x, y, th = mapa_a_dock(DOCKS_HTML[4], self.m.planta.pose)
        self.assertTrue(acople_valido(x, y, th))  # sigue acoplado en E4 (el último pit)
        self.assertGreater(math.hypot(self.m.planta.pose.x - DOCKS_HTML[1].x, self.m.planta.pose.y - DOCKS_HTML[1].y), 1.5)
        t0, n = self.m.t, len(self.m.estacion.solicitudes)
        for _ in range(1200):
            self.m.paso(None)
        self.assertEqual((self.m.fsm.estado, len(self.m.estacion.solicitudes)), (E.FIN, n))
        self.assertTrue(solo_ceros(self.m, t0 - 1.0))

    # Verifica: el ultimo pit es el de e4 de la vuelta 4
    def test_el_ultimo_pit_es_el_de_e4_de_la_vuelta_4(self):
        ultimo = self.m.mision.pits[-1]
        self.assertEqual((ultimo.vuelta, ultimo.estacion, len(self.m.mision.pits)), (4, 4, 16))


# Pruebas de temporizacion
class TestTemporizacion(unittest.TestCase):
    # Verifica: cada estado vence en su plazo
    def test_cada_estado_vence_en_su_plazo(self):
        m = Mundo(**CALIBRADO)
        t = m.fsm.mision.cfg.tiempos
        tabla = {E.MIDIENDO: t.midiendo_s, E.ACOPLANDO: t.acoplando_s, E.SOLICITANDO: t.solicitando_s,
                 E.ESPERANDO_RESULTADO: t.esperando_resultado_s, E.RECALIBRANDO: t.recalibrando_s, E.SALIENDO: t.saliendo_s}
        for estado, limite in tabla.items():
            m.fsm.estado, m.fsm.t_estado = estado, 500.0
            self.assertIsNone(m.fsm._plazo(500.0 + limite - 0.01), msg=estado)
            self.assertEqual(m.fsm._plazo(500.0 + limite + 0.01), f'TIMEOUT_{estado.value}')
        for estado in (E.ESPERA, E.FIN, E.FALLA):
            m.fsm.estado = estado
            self.assertIsNone(m.fsm._plazo(1e9))

    # Verifica: el plazo de navegacion depende del tramo
    def test_el_plazo_de_navegacion_depende_del_tramo(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.NAVEGANDO)
        c, ej, ti = m.fsm._cmd, m.fsm.mov.ejecutor, m.fsm.mision.cfg.tiempos
        self.assertAlmostEqual(m.fsm._lim_nav, c.t_total + ej.pausa_s + ej.asentamiento_s + ti.navegando_margen_s, places=9)
        self.assertGreater(m.fsm._lim_nav, 20.0)

    # Verifica: sin resultado falla a los 15 s y queda quieto
    def test_sin_resultado_falla_a_los_15_s_y_queda_quieto(self):
        m = Mundo(**CALIBRADO, t_cambio=1000.0)
        hasta(m, E.ESPERANDO_RESULTADO)
        t0 = m.t
        m.correr(60.0)
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'TIMEOUT_ESPERANDO_RESULTADO'))
        self.assertAlmostEqual(m.t - t0, 15.0, delta=0.2)
        self.assertTrue(solo_ceros(m, t0))
        self.assertTrue(m.fsm.entorno.intercambio)  # no se sabe si el brazo sigue: nunca se da por terminado

    # Verifica: el pit lento se cuenta pero no aborta
    def test_el_pit_lento_se_cuenta_pero_no_aborta(self):
        m = Mundo(**CALIBRADO, t_cambio=12.0)
        m.correr()
        self.assertEqual(m.fsm.estado, E.FIN)
        self.assertEqual(m.fsm.pits_lentos, 16)


# Pruebas de fallos
class TestFallos(unittest.TestCase):
    # Verifica: odometria perdida en marcha
    def test_odometria_perdida_en_marcha(self):
        corte = []
        m = Mundo(**CALIBRADO, odom_ok=lambda: not corte)
        hasta(m, E.NAVEGANDO)
        avanzar(m, 5.0)
        corte.append(1)
        m.paso()
        m.paso()
        self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, 'MOVIMIENTO_ODOM_PERDIDA'))
        self.assertEqual(m.planta._v, 0.0)

    # Verifica: un error interno termina en falla con cero
    def test_un_error_interno_termina_en_falla_con_cero(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.NAVEGANDO)
        avanzar(m, 5.0)

        # Falla siempre
        def roto():
            raise KeyError('x')
        m.fsm.ej.paso = roto
        m.paso()
        self.assertEqual(m.fsm.estado, E.FALLA)
        self.assertTrue(m.fsm.motivo.startswith('ERROR_INTERNO'))
        self.assertEqual(m.planta._v, 0.0)
        self.assertEqual(m.vel[-1][1:], (0.0, 0.0))

    # Verifica: parar a mano frena al instante
    def test_parar_a_mano_frena_al_instante(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.NAVEGANDO)
        avanzar(m, 5.0)
        m.fsm.parar()
        self.assertEqual((m.fsm.estado, m.fsm.motivo, m.planta._v), (E.FALLA, 'PARADA_MANUAL', 0.0))

    # Verifica: falla mantiene ceros y no se recupera sola
    def test_falla_mantiene_ceros_y_no_se_recupera_sola(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.NAVEGANDO)
        m.fsm.parar()
        n = len(m.vel)
        avanzar(m, 5.0)
        self.assertEqual(m.fsm.estado, E.FALLA)
        self.assertGreaterEqual(len(m.vel) - n, 90)
        self.assertTrue(solo_ceros(m, m.vel[n][0]))

    # Verifica: reiniciar solo desde espera fin o falla
    def test_reiniciar_solo_desde_espera_fin_o_falla(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.NAVEGANDO)
        self.assertFalse(m.fsm.reiniciar())
        self.assertEqual(m.fsm.estado, E.NAVEGANDO)
        m.fsm.parar()
        self.assertTrue(m.fsm.reiniciar())
        self.assertEqual((m.fsm.estado, m.fsm.motivo, m.mision.estacion, m.mision.pits), (E.ESPERA, None, 1, []))

    # Verifica: tras reiniciar se puede repetir la mision conservando las escalas
    def test_tras_reiniciar_se_puede_repetir_la_mision_conservando_las_escalas(self):
        m = Mundo(ca=1.04, escalas_ini=(1.0, 1.0), semilla=3)
        hasta(m, E.NAVEGANDO)
        avanzar(m, 5.0)
        m.fsm.parar()
        m.fsm.reiniciar()
        m.planta.colocar_en_dock(0.0, 0.0, 0.0, 1)
        m.correr()
        self.assertEqual((m.fsm.estado, m.fsm.motivo, len(m.mision.pits)), (E.FIN, None, 16))

    # Verifica: instantanea
    def test_instantanea(self):
        m = Mundo(**CALIBRADO)
        hasta(m, E.ESPERANDO_RESULTADO)
        s = m.fsm.instantanea()
        self.assertEqual((s['estado'], s['vuelta'], s['estacion'], s['pits']), ('ESPERANDO_RESULTADO', 1, 1, 1))
        self.assertEqual((s['cd'], s['ca']), (1.01, 1.09))


if __name__ == '__main__':
    unittest.main()

