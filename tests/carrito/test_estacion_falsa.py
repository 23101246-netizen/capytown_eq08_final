# Estación y curso falsos: núcleo, integración con la misión y nodo.

import dataclasses
import importlib
import json
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'scripts' / 'roscar_v01'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import mensajes_contrato as mc
import ros_falso as rf
from carrito.granprix_carrito.maquina_pit import Estado
from ros_falso import Mensaje, Node, Ns
from simulacion.mision_simulada import Mundo
from test_adaptador_ros import odom_msg, tag_msg

E = Estado  # alias del enum de estados
SIM = str(RAIZ / 'carrito' / 'config' / 'marcos_sim.yaml')  # marcos de simulación
ef = None  # módulo de la estación falsa
af = None  # módulo del adaptador


# Instala rclpy falso e importa los nodos
def setUpModule():
    global ef, af
    rf.instalar()
    ef = importlib.import_module('carrito.nodos.estacion_falsa')
    af = importlib.import_module('carrito.granprix_carrito.adaptador_ros')


# Desinstala el rclpy falso
def tearDownModule():
    rf.desinstalar('carrito.nodos.estacion_falsa', 'carrito.granprix_carrito.adaptador_ros')


# Solicitud de prueba (JSON del contrato)
def sol(estacion=1, equipo=8, dx=0.0, dy=0.0, dth=0.0, pieza='auto', **kw):
    trae = {1: None, 2: 'A', 3: 'B', 4: 'C'}[estacion] if pieza == 'auto' else pieza
    return {'v': 1, 'ts': 1.0, 'equipo': equipo, 'dock': estacion, 'pose': {'dx': dx, 'dy': dy, 'dth': dth}, 'pieza_trae': trae, **kw}


# Reloj manual
class Reloj:
    # Empieza en 100 s
    def __init__(self):
        self.t = 100.0

    # Hora actual
    def __call__(self):
        return self.t


# Entorno falso con reloj manual
def entorno(**kw):
    r = Reloj()
    return ef.EntornoFalso(ef.ConfigFalsa(**kw), r, lambda: 1.7e9 + r.t), r


# Entorno con turno dado y las estaciones ya en ESPERANDO
def listo(**kw):
    e, r = entorno(**kw)
    e.iniciar()
    correr(e, r, 0.3)
    return e, r


# Avanza s segundos y devuelve lo publicado
def correr(e, r, s, dt=0.1):
    salida = []
    fin = r.t + s
    while r.t < fin:
        salida += e.paso()
        r.t += dt
    return salida


# Cargas publicadas en un canal
def de(salida, canal):
    return [c for k, c in salida if k == canal]


# Pruebas de config
class TestConfig(unittest.TestCase):
    # Verifica: validaciones
    def test_validaciones(self):
        for kw in (dict(modo='raro'), dict(estacion_modo=5), dict(t_cambio_s=-1), dict(t_liberar_s=float('nan')), dict(autoiniciar_s=-2.0)):
            with self.assertRaises(ValueError, msg=kw):
                ef.ConfigFalsa(**kw)

    # Verifica: las piezas por defecto son las de mision yaml
    def test_las_piezas_por_defecto_son_las_de_mision_yaml(self):
        self.assertEqual(ef.ConfigFalsa().piezas, ((1, None, 'A'), (2, 'A', 'B'), (3, 'B', 'C'), (4, 'C', None)))


# Pruebas de curso
class TestCurso(unittest.TestCase):
    # Verifica: no da el turno por si sola y lo da al iniciar
    def test_no_da_el_turno_por_si_sola_y_lo_da_al_iniciar(self):
        e, r = entorno()
        t = de(correr(e, r, 30.0), 'turno')
        self.assertTrue(t and all(m['autorizado'] is False for m in t))
        e.iniciar()
        self.assertTrue(de(correr(e, r, 1.5), 'turno')[0]['autorizado'])

    # Verifica: autoiniciar y retirar el turno
    def test_autoiniciar_y_retirar_el_turno(self):
        e, r = entorno(autoiniciar_s=5.0)
        self.assertFalse(any(m['autorizado'] for m in de(correr(e, r, 4.0), 'turno')))
        self.assertTrue(de(correr(e, r, 2.0), 'turno')[-1]['autorizado'])
        e.retirar_turno()
        self.assertFalse(de(correr(e, r, 1.5), 'turno')[-1]['autorizado'])
        self.assertFalse(any(m['autorizado'] for m in de(correr(e, r, 20.0), 'turno')))  # no se reautoriza sola

    # Verifica: bandera y enlace cambian de inmediato
    def test_bandera_y_enlace_cambian_de_inmediato(self):
        e, r = entorno()
        correr(e, r, 1.0)
        e.bandera('roja')
        e.enlace(False)
        s = e.paso()
        self.assertEqual((de(s, 'bandera')[0]['bandera'], de(s, 'enlace')), ('roja', [False]))
        with self.assertRaises(ValueError):
            e.bandera('azul')

    # Verifica: reenvio periodico como un topico retenido
    def test_reenvio_periodico_como_un_topico_retenido(self):
        e, r = entorno()
        s = correr(e, r, 10.0)
        self.assertAlmostEqual(len(de(s, 'enlace')), 20, delta=2)  # 2 Hz
        self.assertAlmostEqual(len(de(s, 'turno')), 10, delta=2)  # 1 Hz
        self.assertAlmostEqual(len([m for m in de(s, 'estacion_estado') if m['estacion'] == 1]), 10, delta=2)

    # Verifica: enlace mudo deja de publicar
    def test_enlace_mudo_deja_de_publicar(self):
        e, r = entorno()
        correr(e, r, 1.0)
        e.enlace(True, mudo=True)
        self.assertEqual(de(correr(e, r, 5.0), 'enlace'), [])
        self.assertEqual(e.instantanea()['enlace'], 'mudo')
        e.enlace(True)
        self.assertTrue(de(correr(e, r, 1.0), 'enlace'))


# Pruebas de estacion
class TestEstacion(unittest.TestCase):
    # Entorno listo para un intercambio
    def intercambio(self, **kw):
        return listo(**kw)

    # Verifica: intercambio normal estados y resultado
    def test_intercambio_normal_estados_y_resultado(self):
        e, r = self.intercambio()
        self.assertIsNone(e.solicitud(2, sol(2)))
        self.assertEqual(e.estados[2], 'CAMBIANDO')
        s = correr(e, r, 5.0)
        self.assertEqual([m['ok'] for m in de(s, 'resultado')], [])
        self.assertEqual(e.estados[2], 'CAMBIANDO')
        s = correr(e, r, 1.0)
        (res,) = de(s, 'resultado')
        self.assertEqual((res['ok'], res['estacion'], res['equipo'], res['pieza_dejo'], res['t_cambio']), (True, 2, 8, 'B', 5.8))
        self.assertEqual(e.estados[2], 'LISTA')
        s = correr(e, r, 1.0)
        self.assertEqual(e.estados[2], 'ESPERANDO')  # LISTA -> LIBRE -> ESPERANDO: vuelve a recibir
        self.assertEqual(e.n['resultados'], 1)
        self.assertEqual([m['estado'] for m in de(s, 'estacion_estado') if m['estacion'] == 2][-1], 'ESPERANDO')

    # Verifica: el resultado llega antes o despues del estado segun la configuracion
    def test_el_resultado_llega_antes_o_despues_del_estado_segun_la_configuracion(self):
        for antes in (True, False):
            e, r = self.intercambio(resultado_antes_de_estado=antes, t_cambio_s=1.0)
            e.solicitud(1, sol(1))
            orden = [k for k, c in correr(e, r, 2.0) if k == 'resultado' or (k == 'estacion_estado' and c['estacion'] == 1 and c['estado'] == 'LISTA')]
            self.assertEqual(orden, ['resultado', 'estacion_estado'] if antes else ['estacion_estado', 'resultado'])

    # Verifica: pieza que deja cada estacion
    def test_pieza_que_deja_cada_estacion(self):
        for est, deja in ((1, 'A'), (2, 'B'), (3, 'C'), (4, None)):
            e, r = self.intercambio(t_cambio_s=0.2)
            e.solicitud(est, sol(est))
            (res,) = de(correr(e, r, 1.0), 'resultado')
            self.assertEqual((res['ok'], res['pieza_dejo']), (True, deja), msg=est)

    # Verifica: tolerancia de pose incluidos los bordes
    def test_tolerancia_de_pose_incluidos_los_bordes(self):
        casos = ((0.04, 0.0, 0.0, True), (0.0301, 0.0301, 0.0, False), (0.041, 0.0, 0.0, False), (0.0, 0.0, 6.0, True), (0.0, 0.0, -6.01, False),
                 (-0.03, 0.02, 3.0, True))
        for dx, dy, dth, ok in casos:
            e, r = self.intercambio(t_cambio_s=0.1)
            e.solicitud(1, sol(1, dx=dx, dy=dy, dth=dth))
            (res,) = de(correr(e, r, 1.0), 'resultado')
            self.assertEqual(res['ok'], ok, msg=(dx, dy, dth))
            self.assertEqual(res['motivo'], None if ok else 'FUERA_DE_TOLERANCIA')

    # Verifica: pieza o equipo equivocados son resultado no ok
    def test_pieza_o_equipo_equivocados_son_resultado_no_ok(self):
        for kw, motivo in ((dict(pieza='C'), 'PIEZA_INESPERADA'), (dict(pieza=None, estacion=2), 'PIEZA_INESPERADA'), (dict(equipo=7), 'SIN_TURNO')):
            e, r = self.intercambio(t_cambio_s=0.1)
            est = kw.pop('estacion', 2)
            e.solicitud(est, sol(est, **kw))
            (res,) = de(correr(e, r, 1.0), 'resultado')
            self.assertEqual((res['ok'], res['motivo']), (False, motivo))
            self.assertEqual(e.estados[est], 'ESPERANDO')  # un rechazo no cambia el estado de la estación

    # Verifica: un rechazo deja la estacion esperando y un exito la deja lista
    def test_un_rechazo_deja_la_estacion_esperando_y_un_exito_la_deja_lista(self):
        for pose, esperado in ((0.0, 'LISTA'), (0.1, 'ESPERANDO')):
            e, r = self.intercambio(t_cambio_s=0.1, t_liberar_s=5.0)
            e.solicitud(1, sol(1, dx=pose))
            correr(e, r, 0.5)  # ya respondió y aún no liberó
            self.assertEqual(e.estados[1], esperado, msg=pose)

    # Verifica: turno de otro equipo
    def test_turno_de_otro_equipo(self):
        e, r = self.intercambio(turno_equipo=3, t_cambio_s=0.1)
        e.solicitud(1, sol(1))
        self.assertEqual(de(correr(e, r, 1.0), 'resultado')[0]['motivo'], 'SIN_TURNO')

    # Verifica: mensajes mal formados se descartan sin responder
    def test_mensajes_mal_formados_se_descartan_sin_responder(self):
        malos = [None, [], 'x', {}, sol(equipo=True), sol(equipo='8'), sol(dock=2), {**sol(), 'dock': True}, {**sol(), 'pose': [1]},
                 {**sol(), 'pose': {'dx': float('nan'), 'dy': 0, 'dth': 0}}, {**sol(), 'pose': {'dx': 0, 'dy': 0}},
                 {**sol(), 'pose': {'dx': True, 'dy': 0, 'dth': 0}}, {**sol(), 'pieza_trae': 3}]
        e, r = self.intercambio(t_cambio_s=0.1)
        for m in malos:
            self.assertTrue(e.solicitud(1, m).startswith('DESCARTADO'), msg=m)
        for est in (0, 5, None, [1], True, 'x'):
            self.assertEqual(e.solicitud(est, sol()), 'DESCARTADO_ESTACION')
        self.assertEqual(de(correr(e, r, 2.0), 'resultado'), [])
        self.assertEqual((e.n['solicitudes'], e.estados[1]), (0, 'ESPERANDO'))

    # Verifica: solo se acepta con la estacion en esperando
    def test_solo_se_acepta_con_la_estacion_en_esperando(self):
        e, r = entorno(t_cambio_s=0.1)  # sin turno: las estaciones siguen LIBRE
        e.solicitud(1, sol(1))
        (res,) = de(correr(e, r, 1.0), 'resultado')
        self.assertEqual((res['ok'], res['motivo'], e.estados[1], e.ultima_solicitud['estado_al_recibir']), (False, 'NO_ESPERANDO', 'LIBRE', 'LIBRE'))
        e, r = entorno(t_cambio_s=0.1, esperando_retardo_s=3.0)  # con turno pero antes del retardo
        e.iniciar()
        correr(e, r, 1.0)
        self.assertEqual(e.estados[1], 'LIBRE')
        e.solicitud(1, sol(1))
        self.assertEqual(de(correr(e, r, 1.0), 'resultado')[0]['motivo'], 'NO_ESPERANDO')
        correr(e, r, 3.0)
        self.assertEqual(e.estados[1], 'ESPERANDO')
        e.solicitud(1, sol(1))
        self.assertTrue(de(correr(e, r, 1.0), 'resultado')[0]['ok'])

    # Verifica: si se retira el turno las estaciones dejan de esperar
    def test_si_se_retira_el_turno_las_estaciones_dejan_de_esperar(self):
        e, r = self.intercambio()
        e.retirar_turno()
        correr(e, r, 0.5)
        self.assertEqual(set(e.estados.values()), {'LIBRE'})

    # Verifica: orden de validacion estado equipo pose bandera
    def test_orden_de_validacion_estado_equipo_pose_bandera(self):
        casos = ((dict(equipo=7, dx=0.1), 'SIN_TURNO'), (dict(dx=0.1), 'FUERA_DE_TOLERANCIA'), (dict(dth=7.0), 'FUERA_DE_TOLERANCIA'), (dict(), 'BANDERA_ROJA'),
                 (dict(dx=0.1), 'FUERA_DE_TOLERANCIA'), (dict(pieza='C'), 'BANDERA_ROJA'))
        for i, (kw, motivo) in enumerate(casos):
            e, r = self.intercambio(t_cambio_s=0.1)
            if i >= 3:
                e.bandera('roja')
            e.solicitud(1, sol(1, **kw))
            self.assertEqual(de(correr(e, r, 1.0), 'resultado')[0]['motivo'], motivo, msg=(kw, i))
        e, r = entorno(t_cambio_s=0.1)  # el estado se valida antes que todo lo demás
        e.solicitud(1, sol(1, equipo=7, dx=0.5))
        self.assertEqual(de(correr(e, r, 1.0), 'resultado')[0]['motivo'], 'NO_ESPERANDO')

    # Verifica: el rechazo es inmediato no pasa por cambiando y se puede reintentar
    def test_el_rechazo_es_inmediato_no_pasa_por_cambiando_y_se_puede_reintentar(self):
        e, r = self.intercambio(t_cambio_s=5.8, t_rechazo_s=0.2)
        e.solicitud(1, sol(1, dx=0.1))
        s = correr(e, r, 0.5)
        (res,) = de(s, 'resultado')
        self.assertEqual((res['ok'], res['pieza_dejo'], res['t_cambio']), (False, None, None))
        self.assertNotIn('CAMBIANDO', {m['estado'] for m in de(s, 'estacion_estado')})
        self.assertEqual((e.estados[1], e.n['rechazos']), ('ESPERANDO', 1))
        self.assertIsNone(e.solicitud(1, sol(1)))  # libre otra vez: acepta
        self.assertEqual(e.estados[1], 'CAMBIANDO')

    # Verifica: una segunda solicitud mientras cambia se ignora
    def test_una_segunda_solicitud_mientras_cambia_se_ignora(self):
        e, r = self.intercambio(t_cambio_s=1.0)
        e.solicitud(1, sol(1))
        self.assertEqual(e.solicitud(1, sol(1)), 'OCUPADA')
        self.assertEqual(len(de(correr(e, r, 3.0), 'resultado')), 1)
        self.assertIsNone(e.solicitud(1, sol(1)))

    # Verifica: estaciones independientes
    def test_estaciones_independientes(self):
        e, r = self.intercambio(t_cambio_s=1.0)
        e.solicitud(1, sol(1))
        e.solicitud(3, sol(3))
        self.assertEqual(sorted(m['estacion'] for m in de(correr(e, r, 2.0), 'resultado')), [1, 3])


# Pruebas de modos de falla
class TestModosDeFalla(unittest.TestCase):
    # Verifica: rechazar
    def test_rechazar(self):
        e, r = entorno(modo='rechazar', t_cambio_s=0.1)
        e.solicitud(1, sol(1))
        (res,) = de(correr(e, r, 1.0), 'resultado')
        self.assertEqual((res['ok'], res['motivo']), (False, 'RECHAZO_FORZADO'))

    # Verifica: no responder deja la estacion cambiando para siempre
    def test_no_responder_deja_la_estacion_cambiando_para_siempre(self):
        e, r = listo(modo='no_responder', t_cambio_s=0.1)
        e.solicitud(1, sol(1))
        self.assertEqual(de(correr(e, r, 200.0), 'resultado'), [])
        self.assertEqual(e.estados[1], 'CAMBIANDO')

    # Verifica: pieza mala responde ok con otra pieza
    def test_pieza_mala_responde_ok_con_otra_pieza(self):
        e, r = listo(modo='pieza_mala', t_cambio_s=0.1)
        e.solicitud(2, sol(2))
        (res,) = de(correr(e, r, 1.0), 'resultado')
        self.assertEqual((res['ok'], res['pieza_dejo']), (True, 'Z'))

    # Verifica: falla manipulacion acepta se mueve y falla a mitad del cambio
    def test_falla_manipulacion_acepta_se_mueve_y_falla_a_mitad_del_cambio(self):
        e, r = listo(modo='falla_manipulacion', estacion_modo=2, t_cambio_s=4.0)
        e.solicitud(2, sol(2))
        self.assertEqual(e.estados[2], 'CAMBIANDO')  # aceptó: el brazo ya puede moverse
        s = correr(e, r, 1.5)
        self.assertEqual(de(s, 'resultado'), [])
        s = correr(e, r, 1.0)
        (res,) = de(s, 'resultado')
        self.assertEqual((res['ok'], res['pieza_dejo'], res['motivo'], res['t_cambio']), (False, None, 'FALLA_MANIPULACION', 2.0))
        self.assertEqual(e.estados[2], 'LISTA')
        correr(e, r, 2.0)
        self.assertEqual(e.estados[2], 'ESPERANDO')  # y vuelve a recibir: el carro no debe aprovecharlo
        self.assertEqual(e.n['rechazos'], 0)  # no fue un rechazo

    # Verifica: la pieza equivocada la descubre la estrategia despues de aceptar
    def test_la_pieza_equivocada_la_descubre_la_estrategia_despues_de_aceptar(self):
        e, r = listo(t_cambio_s=2.0)
        e.solicitud(2, sol(2, pieza='C'))
        self.assertEqual(e.estados[2], 'CAMBIANDO')
        (res,) = de(correr(e, r, 1.5), 'resultado')
        self.assertEqual((res['ok'], res['motivo'], res['t_cambio']), (False, 'PIEZA_INESPERADA', 1.0))

    # Verifica: las cuatro validaciones rechazan antes de mover el brazo
    def test_las_cuatro_validaciones_rechazan_antes_de_mover_el_brazo(self):
        for kw, bandera in ((dict(equipo=7), 'verde'), (dict(dx=0.1), 'verde'), (dict(dth=9.0), 'verde'), (dict(), 'roja')):
            e, r = listo(t_cambio_s=2.0)
            e.bandera(bandera)
            e.solicitud(1, sol(1, **kw))
            s = correr(e, r, 0.5)
            (res,) = de(s, 'resultado')
            self.assertEqual((res['ok'], res['t_cambio']), (False, None), msg=kw)
            self.assertNotIn('CAMBIANDO', {m['estado'] for m in de(s, 'estacion_estado')}, msg=kw)

    # Verifica: offline publica offline e ignora solicitudes
    def test_offline_publica_offline_e_ignora_solicitudes(self):
        e, r = entorno(modo='offline', estacion_modo=3)
        s = correr(e, r, 2.0)
        self.assertEqual({m['estado'] for m in de(s, 'estacion_estado') if m['estacion'] == 3}, {'OFFLINE'})
        self.assertEqual({m['estado'] for m in de(s, 'estacion_estado') if m['estacion'] == 2}, {'LIBRE'})
        self.assertEqual(e.solicitud(3, sol(3)), 'ESTACION_OFFLINE')

    # Verifica: estacion modo limita la falla a una estacion
    def test_estacion_modo_limita_la_falla_a_una_estacion(self):
        e, r = listo(modo='rechazar', estacion_modo=2, t_cambio_s=0.1)
        e.solicitud(1, sol(1))
        e.solicitud(2, sol(2))
        res = {m['estacion']: m['ok'] for m in de(correr(e, r, 1.0), 'resultado')}
        self.assertEqual(res, {1: True, 2: False})

    # Verifica: fallar proximo vale una sola vez
    def test_fallar_proximo_vale_una_sola_vez(self):
        e, r = listo(t_cambio_s=0.1)
        e.fallar_proximo('rechazar')
        e.solicitud(1, sol(1))
        correr(e, r, 1.0)
        e.solicitud(1, sol(1))
        oks = [m['ok'] for m in de(correr(e, r, 1.0), 'resultado')]
        self.assertEqual(oks, [True])
        with self.assertRaises(ValueError):
            e.fallar_proximo('offline')

    # Verifica: contadores de eventos y vueltas
    def test_contadores_de_eventos_y_vueltas(self):
        e, r = entorno()
        for m in ({'tipo': 'pit_ok'}, {'tipo': 'pit_ok'}, {'tipo': 'reintento'}, {'tipo': 'intervencion'}, 'x', None):
            e.evento(m)
        for m in ({'numero': 1}, {'numero': 2}, {'numero': 'x'}, {}):
            e.vuelta(m)
        i = e.instantanea()
        self.assertEqual((i['pit_ok'], i['reintento'], i['vueltas'], i['vueltas_vistas']), (2, 1, 2, [1, 2]))
        json.dumps(i, allow_nan=False)


# Une el entorno falso con `MaquinaPit` como lo harían el adaptador
class Puente:

    # Conecta mundo y entorno
    def __init__(self, mundo, e):
        self.m, self.e = mundo, e
        poner = mundo.puerto
        evento, vuelta = poner.evento, poner.vuelta
        poner.evento = lambda tipo, est: (evento(tipo, est), e.evento({'tipo': tipo, 'estacion': est}))
        poner.vuelta = lambda n, a, b, est: (vuelta(n, a, b, est), e.vuelta({'numero': n}))
        mundo.estacion = self

    # Pasa la solicitud al entorno falso
    def solicitud(self, estacion, pose, pieza_trae):
        self.e.solicitud(estacion, json.loads(mc.a_json(mc.solicitud(self.m.cfg_mision.equipo, estacion, pose.dx, pose.dy, pose.dth, pieza_trae))))

    # Entrega al carro lo que publica el curso
    def avanzar(self):
        f = self.m.fsm
        for canal, c in self.e.paso():
            if canal == 'turno':
                f.recibir_turno(c['autorizado'])
            elif canal == 'bandera':
                f.recibir_bandera(c['bandera'])
            elif canal == 'enlace':
                f.recibir_enlace(c)
            elif canal == 'estacion_estado':
                f.recibir_estacion(c['estacion'], c['estado'])
            elif canal == 'resultado' and c['equipo'] == self.m.cfg_mision.equipo:
                f.recibir_resultado(c['estacion'], c['ok'], c['pieza_dejo'], c.get('motivo'), c.get('t_cambio'))


# Misión simulada con el entorno falso
def mundo(iniciar=True, **kw):
    m = Mundo(escalas_ini=(1.01, 1.09), **kw['mundo'] if 'mundo' in kw else {})
    e = ef.EntornoFalso(ef.ConfigFalsa(**{k: v for k, v in kw.items() if k != 'mundo'}), lambda: m.t, lambda: 1.7e9 + m.t)
    Puente(m, e)
    if iniciar:
        e.iniciar()
    return m, e


# Corre la misión hasta FIN o FALLA
def correr_mision(m, max_s=900.0):
    fin = m.t + max_s
    while m.t < fin and m.fsm.estado not in (E.FIN, E.FALLA):
        m.paso(lambda mm: None)
    return m.fsm.estado


# Avanza hasta un estado
def hasta(m, estado):
    while m.fsm.estado is not estado and m.t < 3000:
        m.paso(lambda mm: None)
    assert m.fsm.estado is estado


# Pruebas de con la maquina de la mision
class TestConLaMaquinaDeLaMision(unittest.TestCase):
    # Verifica: cuatro vueltas con el curso y la estacion falsos
    def test_cuatro_vueltas_con_el_curso_y_la_estacion_falsos(self):
        m, e = mundo()
        self.assertEqual(correr_mision(m), E.FIN)
        i = e.instantanea()
        self.assertEqual((i['solicitudes'], i['resultados'], i['pit_ok'], i['vueltas'], i['vueltas_vistas']), (16, 16, 16, 4, [1, 2, 3, 4]))
        self.assertEqual(i['descartadas'] + i['ocupada'], 0)
        self.assertTrue(all(p.valido for p in m.mision.pits))

    # Verifica: la estacion falsa solo ve la pose que el carro reporta
    def test_la_estacion_falsa_solo_ve_la_pose_que_el_carro_reporta(self):
        m, e = mundo()
        correr_mision(m)
        self.assertEqual(e.ultima_solicitud['estacion'], 4)
        self.assertLessEqual(math.hypot(e.ultima_solicitud['dx'], e.ultima_solicitud['dy']), 0.04)

    # Verifica: resultado antes o despues del estado la mision completa
    def test_resultado_antes_o_despues_del_estado_la_mision_completa(self):
        for antes in (True, False):
            m, e = mundo(resultado_antes_de_estado=antes)
            self.assertEqual(correr_mision(m), E.FIN, msg=antes)

    # Verifica: intercambios de cualquier duracion
    def test_intercambios_de_cualquier_duracion(self):
        for t in (0.0, 2.0, 12.0):
            m, e = mundo(t_cambio_s=t)
            self.assertEqual(correr_mision(m), E.FIN, msg=t)
        self.assertEqual(m.fsm.pits_lentos, 16)

    # Verifica: sin el turno el carro no arranca y con autoiniciar si
    def test_sin_el_turno_el_carro_no_arranca_y_con_autoiniciar_si(self):
        m, e = mundo(iniciar=False)
        for _ in range(600):
            m.paso(lambda mm: None)
        self.assertEqual((m.fsm.estado, m.vel), (E.ESPERA, []))
        m2, e2 = mundo(iniciar=False, autoiniciar_s=2.0)
        for _ in range(200):
            m2.paso(lambda mm: None)
        self.assertNotEqual(m2.fsm.estado, E.ESPERA)

    # Verifica: modos de falla y la respuesta segura del carro
    def test_modos_de_falla_y_la_respuesta_segura_del_carro(self):
        casos = {'rechazar': ('RESULTADO_NO_OK', dict(modo='rechazar', estacion_modo=2)),
                 'falla_manipulacion': ('FALLA_EN_MANIPULACION', dict(modo='falla_manipulacion', estacion_modo=2)),
                 'no_responder': ('TIMEOUT_ESPERANDO_RESULTADO', dict(modo='no_responder', estacion_modo=2)),
                 'offline': ('ESTACION_OFFLINE', dict(modo='offline', estacion_modo=3)),
                 'otro_equipo': ('RESULTADO_NO_OK', dict(turno_equipo=5))}
        for nombre, (motivo, kw) in casos.items():
            m, e = mundo(**kw)
            self.assertEqual(correr_mision(m), E.FALLA, msg=nombre)
            self.assertEqual(m.fsm.motivo, motivo, msg=nombre)
            self.assertEqual(m.planta._v, 0.0)

    # Verifica: un rechazo pasajero del supervisor se reintenta y la mision termina
    def test_un_rechazo_pasajero_del_supervisor_se_reintenta_y_la_mision_termina(self):
        m, e = mundo()
        e.fallar_proximo('rechazar')
        self.assertEqual(correr_mision(m), E.FIN)
        i = e.instantanea()
        self.assertEqual((i['solicitudes'], i['rechazos'], i['resultados'], i['pit_ok'], i['reintento']), (17, 1, 16, 16, 1))
        self.assertEqual((m.mision.pits[0].rechazos, m.mision.pits[0].valido), (1, True))

    # Verifica: una estacion mas estricta que el acople agota los dos reintentos y falla
    def test_una_estacion_mas_estricta_que_el_acople_agota_los_dos_reintentos_y_falla(self):
        m, e = mundo(tol_pos_m=0.02)  # el acople se da por bueno hasta 3 cm: volver a medir no cambia la pose
        self.assertEqual(correr_mision(m), E.FALLA)
        self.assertEqual((m.fsm.motivo, e.instantanea()['rechazos'], e.ultimo_motivo), ('RESULTADO_NO_OK', 3, 'FUERA_DE_TOLERANCIA'))

    # Verifica: un rechazo previo no marca la entrega como falla de manipulacion
    def test_un_rechazo_previo_no_marca_la_entrega_como_falla_de_manipulacion(self):
        m, e = mundo()
        e.fallar_proximo('rechazar')
        self.assertEqual(correr_mision(m), E.FIN)
        self.assertEqual(m.mision.pits[0].intercambio, 'ok')

    # Verifica: una estacion que tarda en esperar no provoca rechazos
    def test_una_estacion_que_tarda_en_esperar_no_provoca_rechazos(self):
        m, e = mundo(esperando_retardo_s=2.5)
        self.assertEqual(correr_mision(m), E.FIN)
        i = e.instantanea()
        self.assertEqual((i['rechazos'], i['solicitudes'], i['reintento']), (0, 16, 0))

    # Verifica: falla en la manipulacion de e2 detiene al carro y no vuelve a solicitar
    def test_falla_en_la_manipulacion_de_e2_detiene_al_carro_y_no_vuelve_a_solicitar(self):
        m, e = mundo(modo='falla_manipulacion', estacion_modo=2)
        self.assertEqual(correr_mision(m), E.FALLA)
        self.assertEqual(m.fsm.motivo, 'FALLA_EN_MANIPULACION')
        for _ in range(1200):  # un minuto con la estación otra vez en ESPERANDO
            m.paso(lambda mm: None)
        i = e.instantanea()
        self.assertEqual((m.fsm.estado, i['solicitudes'], e.estados[2]), (E.FALLA, 2, 'ESPERANDO'))
        self.assertEqual((m.planta._v, m.planta._w), (0.0, 0.0))

    # Verifica: pieza mala marca los pits invalidos y sigue
    def test_pieza_mala_marca_los_pits_invalidos_y_sigue(self):
        m, e = mundo(modo='pieza_mala', estacion_modo=2)
        self.assertEqual(correr_mision(m), E.FIN)
        self.assertEqual(m.mision.pits_invalidos, 4)

    # Verifica: ordenes del curso en plena marcha
    def test_ordenes_del_curso_en_plena_marcha(self):
        casos = {'turno': (lambda e: e.retirar_turno(), 'SIN_AUTORIZACION'), 'roja': (lambda e: e.bandera('roja'), 'BANDERA_ROJA'),
                 'enlace_caido': (lambda e: e.enlace(False), 'ENLACE_PERDIDO'), 'enlace_mudo': (lambda e: e.enlace(True, mudo=True), 'ENLACE_PERDIDO')}
        for nombre, (orden, motivo) in casos.items():
            m, e = mundo()
            hasta(m, E.NAVEGANDO)
            for _ in range(100):
                m.paso(lambda mm: None)
            orden(e)
            for _ in range(200):
                m.paso(lambda mm: None)
            self.assertEqual((m.fsm.estado, m.fsm.motivo), (E.FALLA, motivo), msg=nombre)
            self.assertEqual((m.planta._v, m.planta._w), (0.0, 0.0), msg=nombre)

    # Verifica: un enlace que vuelve antes del plazo no aborta
    def test_un_enlace_que_vuelve_antes_del_plazo_no_aborta(self):
        m, e = mundo()
        hasta(m, E.NAVEGANDO)
        e.enlace(True, mudo=True)
        for _ in range(20):  # 1 s de silencio < 1.5 s de enlace_max_s
            m.paso(lambda mm: None)
        e.enlace(True)
        for _ in range(100):
            m.paso(lambda mm: None)
        self.assertEqual(m.fsm.estado, E.NAVEGANDO)


# Pruebas de nodo
class TestNodo(unittest.TestCase):
    # Crea el nodo con parámetros
    def crear(self, **parametros):
        Node.sobrescribe = parametros
        self.addCleanup(lambda: setattr(Node, 'sobrescribe', {}))
        self.t = [1000.0]
        for nombre in ('monotonic', 'time'):
            p = mock.patch(f'time.{nombre}', lambda: self.t[0] if nombre == 'monotonic' else 1.7e9 + self.t[0])
            p.start()
            self.addCleanup(p.stop)
        self.nodo = ef._clase_nodo()()
        return self.nodo

    # Avanza el nodo s segundos
    def avanzar(self, n, s):
        fin = self.t[0] + s
        while self.t[0] < fin:
            n.timers[0][1]()
            self.t[0] += 0.1

    # Mensajes publicados en un tópico
    def enviados(self, n, topico):
        return n.publicador(topico).enviados

    # Llama a un servicio del nodo
    def servicio(self, n, nombre):
        cb = next(c for _, nom, c in n.servicios if nom == f'~/{nombre}')
        return cb(None, Ns(success=None, message=None))

    # Verifica: interfaces
    def test_interfaces(self):
        n = self.crear()
        self.assertEqual({t for _, t, _ in n.subs}, {'/granprix/solicitud', '/granprix/evento', '/granprix/vuelta'})
        self.assertTrue({'/granprix/turno', '/granprix/bandera', '/granprix/enlace', '/granprix/estacion_estado', '/granprix/resultado'}
                        <= {t for _, t, _ in n.pubs})
        self.assertEqual({nom for _, nom, _ in n.servicios}, {f'~/{a}' for a in ef.ACCIONES})
        self.assertEqual(sorted(round(p, 2) for p, _ in n.timers), [0.1, 1.0])

    # Verifica: parametros
    def test_parametros(self):
        n = self.crear(modo='rechazar', estacion_modo=2, t_cambio_s=3.0, autoiniciar_s=4.0, turno_equipo=5, resultado_antes_de_estado=False)
        c = n.entorno.cfg
        self.assertEqual((c.modo, c.estacion_modo, c.t_cambio_s, c.autoiniciar_s, c.turno_equipo, c.resultado_antes_de_estado),
                         ('rechazar', 2, 3.0, 4.0, 5, False))
        n = self.crear()
        c = n.entorno.cfg
        self.assertEqual((c.modo, c.estacion_modo, c.autoiniciar_s, c.turno_equipo, c.equipo), ('ok', None, None, None, 8))
        with self.assertRaises(ValueError):
            self.crear(modo='raro')

    # Verifica: sin orden no da el turno y publica el resto
    def test_sin_orden_no_da_el_turno_y_publica_el_resto(self):
        n = self.crear()
        self.avanzar(n, 3.0)
        turno = json.loads(self.enviados(n, '/granprix/turno')[-1].data)
        self.assertEqual((turno['autorizado'], turno['v']), (False, 1))
        self.assertEqual(self.enviados(n, '/granprix/enlace')[-1].data, True)
        self.assertEqual(json.loads(self.enviados(n, '/granprix/bandera')[-1].data)['bandera'], 'verde')
        self.assertEqual({json.loads(m.data)['estacion'] for m in self.enviados(n, '/granprix/estacion_estado')}, {1, 2, 3, 4})

    # Verifica: servicios del curso
    def test_servicios_del_curso(self):
        n = self.crear()
        r = self.servicio(n, 'iniciar')
        self.assertTrue(r.success)
        self.avanzar(n, 1.5)
        self.assertTrue(json.loads(self.enviados(n, '/granprix/turno')[-1].data)['autorizado'])
        self.servicio(n, 'roja')
        self.avanzar(n, 0.3)
        self.assertEqual(json.loads(self.enviados(n, '/granprix/bandera')[-1].data)['bandera'], 'roja')
        self.servicio(n, 'cortar_enlace')
        self.avanzar(n, 0.7)
        self.assertEqual(self.enviados(n, '/granprix/enlace')[-1].data, False)
        self.servicio(n, 'silenciar_enlace')
        antes = len(self.enviados(n, '/granprix/enlace'))
        self.avanzar(n, 3.0)
        self.assertEqual(len(self.enviados(n, '/granprix/enlace')), antes)
        self.servicio(n, 'restaurar_enlace')
        self.avanzar(n, 1.0)
        self.assertEqual(self.enviados(n, '/granprix/enlace')[-1].data, True)
        self.servicio(n, 'retirar_turno')
        self.avanzar(n, 1.5)
        self.assertFalse(json.loads(self.enviados(n, '/granprix/turno')[-1].data)['autorizado'])
        self.assertEqual(json.loads(r.message)['modo'], 'ok')

    # Verifica: solicitud y resultado por los topicos
    def test_solicitud_y_resultado_por_los_topicos(self):
        n = self.crear(t_cambio_s=2.0)
        self.servicio(n, 'iniciar')
        self.avanzar(n, 0.5)
        n.callback('/granprix/solicitud')(Mensaje(json.dumps(sol(2))))
        self.avanzar(n, 1.0)
        estados = [json.loads(m.data) for m in self.enviados(n, '/granprix/estacion_estado')]
        self.assertEqual([x['estado'] for x in estados if x['estacion'] == 2][-1], 'CAMBIANDO')
        self.assertEqual(self.enviados(n, '/granprix/resultado'), [])
        self.avanzar(n, 2.0)
        (res,) = [json.loads(m.data) for m in self.enviados(n, '/granprix/resultado')]
        self.assertEqual((res['estacion'], res['equipo'], res['ok'], res['pieza_dejo'], res['t_cambio']), (2, 8, True, 'B', 2.0))

    # Verifica: mensajes que no son json se cuentan y no rompen
    def test_mensajes_que_no_son_json_se_cuentan_y_no_rompen(self):
        n = self.crear()
        for topico in ('/granprix/solicitud', '/granprix/evento', '/granprix/vuelta'):
            for basura in ('no es json', '[1,2]', None):
                n.callback(topico)(Mensaje(basura))
        n.callback('/granprix/solicitud')(Mensaje(json.dumps({**sol(1), 'dock': [1]})))
        self.assertEqual(n.entorno.n['descartadas'], 10)
        self.avanzar(n, 1.0)
        self.assertEqual(n.entorno.n['solicitudes'], 0)

    # Verifica: registro de mensajes y estado
    def test_registro_de_mensajes_y_estado(self):
        with tempfile.TemporaryDirectory() as d:
            n = self.crear(t_cambio_s=0.5, registro_dir=d)
            self.servicio(n, 'iniciar')
            self.avanzar(n, 0.5)
            n.callback('/granprix/solicitud')(Mensaje(json.dumps(sol(1))))
            n.callback('/granprix/evento')(Mensaje(json.dumps({'tipo': 'pit_ok', 'estacion': 1})))
            self.avanzar(n, 2.0)
            n._publicar_estado()
            with open(os.path.join(d, 'mensajes_falsos.jsonl')) as f:
                lineas = [json.loads(x) for x in f]
            self.assertEqual({(x['sentido'], x['canal']) for x in lineas}, {('rx', 'solicitud'), ('rx', 'evento'), ('tx', 'resultado'), ('tx', 'turno'), ('tx', 'bandera')})
            est = json.loads(self.enviados(n, '/estacion_falsa/estado')[-1].data) if False else json.loads(n.estado_pub.enviados[-1].data)
            self.assertEqual((est['solicitudes'], est['resultados'], est['pit_ok']), (1, 1, 1))
            n._log.close()


# El adaptador real (con rclpy sustituto)
class TestCompatibleConElAdaptador(unittest.TestCase):

    # Verifica: primer pit de punta a punta
    def test_primer_pit_de_punta_a_punta(self):
        Node.sobrescribe = {'marcos_yaml': SIM, 'perfil': 'simulado'}
        self.addCleanup(lambda: setattr(Node, 'sobrescribe', {}))
        t = [1000.0]
        for nombre in ('monotonic', 'time'):
            p = mock.patch(f'time.{nombre}', lambda nombre=nombre: t[0] if nombre == 'monotonic' else 1.7e9 + t[0])
            p.start()
            self.addCleanup(p.stop)
        auto = af._clase_nodo()()
        Node.sobrescribe = {'t_cambio_s': 3.0}
        falsa = ef._clase_nodo()()
        vistos = {}

        # Pasa lo publicado de un nodo al otro
        def cruzar(origen, destino):
            for _, topico, pub in origen.pubs:
                ya = vistos.get((id(origen), topico), 0)
                for m in pub.enviados[ya:]:
                    cb = next((c for _, tp, c in destino.subs if tp == topico), None)
                    if cb:
                        cb(m)
                vistos[(id(origen), topico)] = len(pub.enviados)

        # Un paso de la conversación entre nodos
        def paso():
            if round(t[0] * 20) % 2 == 0:
                auto.callback('/odom')(odom_msg())
                auto.callback('/tag/pose')(tag_msg(0.0, 0.0, 0.0))
            for f in auto.reset.llamadas:
                if not f.listo:
                    f.listo, f.valor = True, Ns(success=True, message=json.dumps({'motivo': None}))
            falsa.timers[0][1]()
            cruzar(falsa, auto)
            auto._tick()
            cruzar(auto, falsa)
            t[0] += 0.05

        for _ in range(40):
            paso()
        self.assertEqual(auto.fsm.estado, E.ESPERA)  # sin turno no arranca
        falsa.entorno.iniciar()
        for _ in range(400):
            paso()
            if auto.fsm.estado is E.NAVEGANDO:
                break
        self.assertEqual((auto.fsm.estado, auto.fsm.motivo), (E.NAVEGANDO, None))
        i = falsa.entorno.instantanea()
        self.assertEqual((i['solicitudes'], i['resultados'], i['pit_ok'], i['descartadas']), (1, 1, 1, 0))
        self.assertTrue(auto.fsm.mision.pits[0].valido)
        self.assertEqual(auto.fsm.mision.pits[0].pieza_recibida, 'A')


if __name__ == '__main__':
    unittest.main()
