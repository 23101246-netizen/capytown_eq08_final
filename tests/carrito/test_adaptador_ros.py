# Adaptador ROS 2 de la máquina del pit contra un rclpy sustituto.

import csv
import importlib
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import ros_falso as rf
from carrito.granprix_carrito.docks import DOCKS_HTML, dock_a_mapa
from carrito.granprix_carrito.gestor_reset import cuaternion_de_dth, cuaternion_de_yaw
from carrito.granprix_carrito.maquina_pit import Estado
from carrito.granprix_carrito.pose_dock import PoseDock
from escena_dock import tag_visto
from geometria_dock.transformaciones import Pose2D, desde_grados
from ros_falso import Mensaje, Node, Ns

E = Estado  # alias del enum de estados
SIM = str(RAIZ / 'carrito' / 'config' / 'marcos_sim.yaml')  # marcos de simulación
CAM, TAG, INCL = Pose2D(0.10, 0.0, 0.0), Pose2D(0.38, 0.0, 0.0), math.radians(20.05)  # montaje de cámara y tag de prueba
am = None  # módulo del adaptador (se carga en setUpModule)


# Instala rclpy falso y carga el adaptador
def setUpModule():
    global am
    rf.instalar()
    am = importlib.import_module('carrito.granprix_carrito.adaptador_ros')


# Desinstala el rclpy falso
def tearDownModule():
    rf.desinstalar('carrito.granprix_carrito.adaptador_ros')


# Mensaje JSON de prueba
def js(**kw):
    return Mensaje(json.dumps(kw))


# Mensaje /tag/pose con un error dado
def tag_msg(dx, dy, deg):
    x, y, z, dth, _ = tag_visto(desde_grados(dx, dy, deg), CAM, TAG, INCL)
    q = cuaternion_de_dth(dth)
    return Ns(header=Ns(stamp=Ns(sec=0, nanosec=0)),
              pose=Ns(position=Ns(x=x, y=y, z=z), orientation=Ns(x=q[0], y=q[1], z=q[2], w=q[3])))


# Mensaje /odom en una pose
def odom_msg(x=0.0, y=0.0, yaw=0.0):
    q = cuaternion_de_yaw(yaw)
    return Ns(pose=Ns(pose=Ns(position=Ns(x=x, y=y, z=0.0), orientation=Ns(x=q[0], y=q[1], z=q[2], w=q[3]))))


# Base de las pruebas del adaptador
class Base(unittest.TestCase):
    # Crea el nodo con parámetros de prueba
    def crear(self, **parametros):
        Node.sobrescribe = {'marcos_yaml': SIM, 'perfil': 'simulado', **parametros}
        self.addCleanup(lambda: setattr(Node, 'sobrescribe', {}))
        self.t = [1000.0]
        parche = mock.patch('time.monotonic', lambda: self.t[0])
        parche.start()
        self.addCleanup(parche.stop)
        self.nodo = am._clase_nodo()()
        return self.nodo

    # Callback de un tópico
    def cb(self, topico):
        return self.nodo.callback(topico)

    # Mensajes publicados en un tópico
    def pub(self, topico):
        return self.nodo.publicador(topico).enviados


# Pruebas de cableado
class TestCableado(Base):
    # Verifica: declara las interfaces
    def test_declara_las_interfaces(self):
        n = self.crear()
        suscritos = {t for _, t, _ in n.subs}
        self.assertEqual(suscritos, {'/odom', '/tag/pose', '/granprix/enlace', '/granprix/turno', '/granprix/bandera',
                                     '/granprix/estacion_estado', '/granprix/resultado'})
        publicados = {t for _, t, _ in n.pubs}
        self.assertTrue({'/cmd_vel', '/granprix/solicitud', '/granprix/evento', '/granprix/vuelta', '/granprix/telemetria',
                         '/pit/estado', '/pit/dock'} <= publicados)
        self.assertEqual({nombre for _, nombre, _ in n.servicios}, {'~/reiniciar', '~/parar', '~/iniciar', '~/reset_carrito', '~/reiniciar_vuelta'})
        self.assertEqual(sorted(round(p, 3) for p, _ in n.timers), [0.05, 0.2])
        self.assertEqual(n.clientes[0][1], '/reset_pose/aplicar')

    # Verifica: exige los marcos
    def test_exige_los_marcos(self):
        Node.sobrescribe = {}
        self.addCleanup(lambda: setattr(Node, 'sobrescribe', {}))
        with self.assertRaisesRegex(ValueError, 'marcos_yaml'):
            am._clase_nodo()()

    # Verifica: perfil fisico exige el topico de mando y falla al arrancar si falta
    def test_perfil_fisico_exige_el_topico_de_mando_y_falla_al_arrancar_si_falta(self):
        for perfil_cmd in ({}, {'cmd_topic': ''}, {'cmd_topic': '   '}):
            with self.assertRaisesRegex(ValueError, 'cmd_topic'):
                self.crear(perfil='fisico', **perfil_cmd)
        with self.assertRaisesRegex(ValueError, 'cmd_topic'):
            self.crear(**{'perfil': 'fisico', 'cmd_topic': 'sin_barra'})
        with self.assertRaisesRegex(ValueError, 'cmd_topic'):
            self.crear(**{'perfil': 'fisico', 'cmd_topic': '/con espacio'})

    # Verifica: el perfil fisico es el de por defecto y no asume cmd vel
    def test_el_perfil_fisico_es_el_de_por_defecto_y_no_asume_cmd_vel(self):
        Node.sobrescribe = {'marcos_yaml': SIM}
        self.addCleanup(lambda: setattr(Node, 'sobrescribe', {}))
        self.assertEqual(am.PARAMETROS['perfil'], 'fisico')
        self.assertEqual(am.PARAMETROS['cmd_topic'], '')
        with self.assertRaisesRegex(ValueError, 'perfil físico'):
            am._clase_nodo()()

    # Verifica: perfil fisico con topico explicito publica solo ahi
    def test_perfil_fisico_con_topico_explicito_publica_solo_ahi(self):
        n = self.crear(perfil='fisico', cmd_topic='/cmd_vel_equipo')
        n.publicar(0.1, 0.2)
        self.assertEqual([(m.linear.x, m.angular.z) for m in self.pub('/cmd_vel_equipo')], [(0.1, 0.2)])
        self.assertNotIn('/cmd_vel', {t for _, t, _ in n.pubs})  # ni siquiera crea el publicador en /cmd_vel

    # Verifica: perfil fisico avisa si publica directo en cmd vel
    def test_perfil_fisico_avisa_si_publica_directo_en_cmd_vel(self):
        n = self.crear(perfil='fisico', cmd_topic='/cmd_vel')
        self.assertTrue(any('twist_mux' in m for m in n.reg.advertencias))
        self.assertFalse(any('twist_mux' in m for m in self.crear(perfil='fisico', cmd_topic='/mux/entrada').reg.advertencias))

    # Verifica: perfil simulado usa el del simulador salvo que se indique
    def test_perfil_simulado_usa_el_del_simulador_salvo_que_se_indique(self):
        self.assertEqual(self.crear(perfil='simulado').p['cmd_topic'], '/cmd_vel')
        self.assertEqual(self.crear(perfil='simulado', cmd_topic='/otro').p['cmd_topic'], '/otro')

    # Verifica: perfil desconocido no arranca
    def test_perfil_desconocido_no_arranca(self):
        with self.assertRaisesRegex(ValueError, 'perfil'):
            self.crear(perfil='laboratorio')

    # Verifica: resolver cmd topic es una funcion pura
    def test_resolver_cmd_topic_es_una_funcion_pura(self):
        self.assertEqual(am.resolver_cmd_topic({'perfil': 'fisico', 'cmd_topic': ' /mux/entrada '}), '/mux/entrada')
        self.assertEqual(am.resolver_cmd_topic({'perfil': 'simulado', 'cmd_topic': ''}), '/cmd_vel')
        with self.assertRaises(ValueError):
            am.resolver_cmd_topic({'perfil': 'fisico', 'cmd_topic': None})

    # Verifica: los marcos sin medir se rechazan
    def test_los_marcos_sin_medir_se_rechazan(self):
        with self.assertRaisesRegex(ValueError, 'falta medir'):
            self.crear(marcos_yaml=str(RAIZ / 'carrito' / 'config' / 'marcos.yaml'))

    # Verifica: salida twist
    def test_salida_twist(self):
        n = self.crear()
        n.publicar(0.1, -0.3)
        m = self.pub('/cmd_vel')[-1]
        self.assertEqual((m.linear.x, m.angular.z, m.linear.y, m.angular.x), (0.1, -0.3, 0.0, 0.0))

    # Verifica: detener publica ceros
    def test_detener_publica_ceros(self):
        n = self.crear()
        n.detener()
        enviados = self.pub('/cmd_vel')
        self.assertEqual(len(enviados), 5)
        self.assertTrue(all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in enviados))


# Pruebas de entradas
class TestEntradas(Base):
    # Verifica: turno bandera enlace estacion validos
    def test_turno_bandera_enlace_estacion_validos(self):
        n = self.crear()
        self.cb('/granprix/turno')(js(autorizado=True, tanda='t1'))
        self.cb('/granprix/bandera')(js(bandera='roja'))
        self.cb('/granprix/enlace')(Mensaje(True))
        self.cb('/granprix/estacion_estado')(js(estacion=2, estado='CAMBIANDO'))
        e = n.fsm.entorno
        self.assertEqual((e.autorizado, e.bandera, e.enlace, e.estaciones), (True, 'roja', True, {2: 'CAMBIANDO'}))

    # Verifica: mensajes invalidos se descartan y nunca autorizan
    def test_mensajes_invalidos_se_descartan_y_nunca_autorizan(self):
        n = self.crear()
        malos = [Mensaje('no es json'), Mensaje('[1, 2]'), js(otra=1), js(autorizado='true'), js(autorizado=1), Mensaje(None)]
        for m in malos:
            self.cb('/granprix/turno')(m)
        self.cb('/granprix/bandera')(js(bandera=3))
        self.cb('/granprix/estacion_estado')(js(estacion=True, estado='LIBRE'))
        self.cb('/granprix/estacion_estado')(js(estacion=2, estado=5))
        e = n.fsm.entorno
        self.assertEqual((e.autorizado, e.bandera, e.estaciones), (None, None, {}))

    # Verifica: resultado de otro equipo se ignora
    def test_resultado_de_otro_equipo_se_ignora(self):
        n = self.crear()
        n.fsm.estado = E.ESPERANDO_RESULTADO
        self.cb('/granprix/resultado')(js(estacion=1, equipo=7, ok=True, pieza_dejo='A'))
        self.assertIsNone(n.fsm._res)
        self.cb('/granprix/resultado')(js(estacion=1, equipo=8, ok='si'))
        self.assertIsNone(n.fsm._res)
        self.cb('/granprix/resultado')(js(estacion=1, equipo=8, ok=True, pieza_dejo='A', t_cambio=5.8))
        self.assertEqual(n.fsm._res, (True, 'A'))

    # Verifica: el t cambio del resultado llega a la maquina y distingue falla de rechazo
    def test_el_t_cambio_del_resultado_llega_a_la_maquina_y_distingue_falla_de_rechazo(self):
        for t_cambio, esperado in ((None, 'MIDIENDO'), (2.5, 'FALLA'), ('x', 'MIDIENDO'), (True, 'MIDIENDO')):
            n = self.crear()
            n.fsm.estado = E.ESPERANDO_RESULTADO
            n.fsm._restantes = 2
            n.fsm._reg = n.fsm.mision.abrir_pit(0.0)
            self.cb('/granprix/resultado')(js(estacion=1, equipo=8, ok=False, pieza_dejo=None, motivo='SIN_TURNO', t_cambio=t_cambio))
            n.fsm._esperando(0.0)
            self.assertEqual(n.fsm.estado.value, esperado, msg=t_cambio)
        self.assertEqual(n.fsm.motivo, None)

    # Verifica: un resultado rechazado con motivo queda en el registro
    def test_un_resultado_rechazado_con_motivo_queda_en_el_registro(self):
        n = self.crear()
        n.fsm.estado = E.ESPERANDO_RESULTADO
        self.cb('/granprix/resultado')(js(estacion=1, equipo=8, ok=False, pieza_dejo=None, t_cambio=None, motivo='FUERA_DE_TOLERANCIA'))
        self.assertEqual(n.fsm._res, (False, None))
        e = [x for x in n.fsm.eventos.eventos if x.tipo == 'resultado'][-1]
        self.assertEqual((e.motivo, e.datos['ok']), ('FUERA_DE_TOLERANCIA', False))

    # Verifica: tag se convierte a pose en el dock de la estacion actual
    def test_tag_se_convierte_a_pose_en_el_dock_de_la_estacion_actual(self):
        n = self.crear()
        self.cb('/tag/pose')(tag_msg(-0.05, 0.02, 4.0))
        (_, p), = list(n.fsm.medidor._lect)
        self.assertEqual(p.estacion, 1)
        self.assertAlmostEqual(p.dx, -0.05, delta=2e-3)
        self.assertAlmostEqual(p.dy, 0.02, delta=2e-3)
        self.assertAlmostEqual(p.dth_deg, 4.0, delta=0.3)

    # Verifica: tag con cuaternion invalido se descarta
    def test_tag_con_cuaternion_invalido_se_descarta(self):
        n = self.crear()
        m = tag_msg(0, 0, 0)
        m.pose.orientation.w = 5.0
        self.cb('/tag/pose')(m)
        self.assertEqual(len(n.fsm.medidor._lect), 0)

    # Verifica: odometria vieja o ausente no es ok
    def test_odometria_vieja_o_ausente_no_es_ok(self):
        n = self.crear()
        self.assertFalse(n._odom_ok())
        q = cuaternion_de_yaw(0.3)
        msg = Ns(pose=Ns(pose=Ns(position=Ns(x=1.0, y=2.0, z=0.0), orientation=Ns(x=q[0], y=q[1], z=q[2], w=q[3]))))
        self.cb('/odom')(msg)
        self.assertTrue(n._odom_ok())
        self.t[0] += 1.0
        self.assertFalse(n._odom_ok())


# Pruebas de salidas
class TestSalidas(Base):
    # Verifica: solicitud con el contrato
    def test_solicitud_con_el_contrato(self):
        n = self.crear()
        pose = PoseDock(2, 0.021, -0.012, math.radians(1.8), dock_a_mapa(DOCKS_HTML[2], 0.021, -0.012, 1.8), 'tag', True)
        n.solicitud(2, pose, 'A')
        d = json.loads(self.pub('/granprix/solicitud')[-1].data)
        self.assertEqual((d['v'], d['equipo'], d['dock'], d['pieza_trae']), (1, 8, 2, 'A'))
        self.assertAlmostEqual(d['pose']['dx'], 0.021)
        self.assertAlmostEqual(d['pose']['dy'], -0.012)
        self.assertAlmostEqual(d['pose']['dth'], 1.8, places=6)  # en grados
        n.solicitud(1, pose, None)
        self.assertIsNone(json.loads(self.pub('/granprix/solicitud')[-1].data)['pieza_trae'])

    # Verifica: evento y vuelta
    def test_evento_y_vuelta(self):
        n = self.crear()
        n.evento('pit_ok', 3)
        n.evento('reintento', 3)
        ev = [json.loads(m.data) for m in self.pub('/granprix/evento')]
        self.assertEqual([(e['tipo'], e['estacion'], e['equipo']) for e in ev], [('pit_ok', 3, 8), ('reintento', 3, 8)])
        n.vuelta(2, 100.0, 190.5, (1, 2, 3, 4))
        v = json.loads(self.pub('/granprix/vuelta')[-1].data)
        self.assertEqual((v['numero'], v['t_inicio'], v['t_fin'], v['estaciones']), (2, 100.0, 190.5, [1, 2, 3, 4]))

    # Verifica: telemetria lleva la odometria y el estado
    def test_telemetria_lleva_la_odometria_y_el_estado(self):
        n = self.crear()
        n._telemetria()
        self.assertEqual(self.pub('/granprix/telemetria'), [])  # sin odometría no hay pose que decir
        q = cuaternion_de_yaw(0.5)
        self.cb('/odom')(Ns(pose=Ns(pose=Ns(position=Ns(x=1.0, y=2.0, z=0.0), orientation=Ns(x=q[0], y=q[1], z=q[2], w=q[3])))))
        n._telemetria()
        d = json.loads(self.pub('/granprix/telemetria')[-1].data)
        self.assertEqual((d['equipo'], d['estado'], d['vuelta']), (8, 'ESPERA', 1))
        self.assertAlmostEqual(d['pose']['theta'], 0.5)
        self.assertIn('cd', d)


# Pruebas de reset
class TestReset(Base):
    # Verifica: servicio no listo no se llama
    def test_servicio_no_listo_no_se_llama(self):
        n = self.crear()
        n.reset.disponible = False
        self.assertFalse(n.pedir_reset())
        self.assertEqual(n.reset.llamadas, [])

    # Verifica: pide y lee el resultado cuando llega
    def test_pide_y_lee_el_resultado_cuando_llega(self):
        n = self.crear()
        self.assertIsNone(n.resultado_reset())  # ya se consumió
        self.assertTrue(n.pedir_reset())
        self.assertIsNone(n.resultado_reset())
        f = n.reset.llamadas[0]
        f.listo, f.valor = True, Ns(success=False, message=json.dumps({'motivo': 'ODOM_INSUFICIENTE', 'estacion': 1}))
        self.assertEqual(n.resultado_reset(), (False, 'ODOM_INSUFICIENTE'))
        self.assertIsNone(n.resultado_reset())

    # Verifica: mensaje ilegible no rompe
    def test_mensaje_ilegible_no_rompe(self):
        n = self.crear()
        n.pedir_reset()
        f = n.reset.llamadas[0]
        f.listo, f.valor = True, Ns(success=True, message='???')
        self.assertEqual(n.resultado_reset(), (True, None))


# Pruebas de ciclo
class TestCiclo(Base):
    # Avanza el nodo con odometría, tag y enlace
    def avanzar(self, n, s, enlace=True, tag=(0.0, 0.0, 0.0), odom=True):
        fin = self.t[0] + s
        ultimo = -1.0
        while self.t[0] < fin:
            if enlace and self.t[0] - ultimo >= 0.5:
                ultimo = self.t[0]
                self.cb('/granprix/turno')(js(autorizado=True))
                self.cb('/granprix/bandera')(js(bandera='verde'))
                self.cb('/granprix/enlace')(Mensaje(True))
            if odom and round(self.t[0] * 20) % 2 == 0:
                self.cb('/odom')(odom_msg())
            if tag and round(self.t[0] * 20) % 2 == 0:
                self.cb('/tag/pose')(tag_msg(*tag))
            for f in n.reset.llamadas:
                if not f.listo:
                    f.listo, f.valor = True, Ns(success=True, message=json.dumps({'motivo': None}))
            n._tick()
            self.t[0] += 0.05

    # Verifica: de la autorizacion al primer tramo con el robot en el dock
    def test_de_la_autorizacion_al_primer_tramo_con_el_robot_en_el_dock(self):
        n = self.crear()
        self.avanzar(n, 0.3, enlace=False)
        self.assertEqual(n.fsm.estado, E.ESPERA)
        self.assertEqual(self.pub('/cmd_vel'), [])
        self.avanzar(n, 3.0)
        self.assertEqual(n.fsm.estado, E.ESPERANDO_RESULTADO)
        sol = json.loads(self.pub('/granprix/solicitud')[0].data)
        self.assertEqual((sol['dock'], sol['pieza_trae']), (1, None))
        self.assertAlmostEqual(sol['pose']['dx'], 0.0, delta=3e-3)
        self.cb('/granprix/resultado')(js(estacion=1, equipo=8, ok=True, pieza_dejo='A', t_cambio=5.8))
        self.avanzar(n, 6.0)
        self.assertEqual(n.fsm.estado, E.NAVEGANDO)
        self.assertEqual([json.loads(m.data)['tipo'] for m in self.pub('/granprix/evento')], ['pit_ok'])
        self.assertTrue(any(m.angular.z != 0.0 for m in self.pub('/cmd_vel')))
        docks = [m.data for m in self.nodo.publicador('/pit/dock').enviados]
        self.assertEqual([d for i, d in enumerate(docks) if i == 0 or d != docks[i - 1]], [1, 2])  # E1 y luego E2 (con repeticiones)
        estados = [json.loads(m.data)['estado'] for m in self.pub('/pit/estado')]
        self.assertEqual(estados[:2], ['ESPERA', 'MIDIENDO'])
        self.assertEqual(estados[-1], 'NAVEGANDO')

    # Verifica: el dock se repite cada segundo para quien arranque tarde
    def test_el_dock_se_repite_cada_segundo_para_quien_arranque_tarde(self):
        n = self.crear()
        n._tick()
        self.assertEqual(len(self.pub('/pit/dock')), 1)  # aún no
        self.t[0] += 0.9
        n._tick()
        self.assertEqual(len(self.pub('/pit/dock')), 1)
        self.t[0] += 0.2
        n._tick()
        self.assertEqual([m.data for m in self.pub('/pit/dock')], [1, 1])
        self.t[0] += 1.1
        n._tick()
        self.assertEqual(len(self.pub('/pit/dock')), 3)

    # Verifica: dock y estado solo se publican al cambiar
    def test_dock_y_estado_solo_se_publican_al_cambiar(self):
        n = self.crear()
        n._tick()
        n._tick()
        n._tick()
        self.assertEqual(len(self.pub('/pit/dock')), 1)
        self.assertEqual(len(self.pub('/pit/estado')), 1)

    # Verifica: perder el enlace en marcha frena y guarda la evidencia
    def test_perder_el_enlace_en_marcha_frena_y_guarda_la_evidencia(self):
        with tempfile.TemporaryDirectory() as d:
            n = self.crear(resultados_dir=d)
            self.avanzar(n, 3.0)
            self.cb('/granprix/resultado')(js(estacion=1, equipo=8, ok=True, pieza_dejo='A'))
            self.avanzar(n, 6.0)
            self.assertEqual(n.fsm.estado, E.NAVEGANDO)
            self.avanzar(n, 3.0, enlace=False)
            self.assertEqual((n.fsm.estado, n.fsm.motivo), (E.FALLA, 'ENLACE_PERDIDO'))
            ultimo = self.pub('/cmd_vel')[-1]
            self.assertEqual((ultimo.linear.x, ultimo.angular.z), (0.0, 0.0))
            for nombre in ('pits.csv', 'paradas.csv', 'tramos.csv'):
                self.assertTrue((Path(d) / nombre).exists(), nombre)
            with open(Path(d) / 'pits.csv', newline='') as f:
                filas = list(csv.DictReader(f))
            self.assertEqual((filas[0]['estacion'], filas[0]['valido']), ('1', 'True'))
            tipos = [json.loads(x)['tipo'] for x in (Path(d) / 'eventos.jsonl').read_text().splitlines()]
            self.assertIn('pit', tipos)
            self.assertIn('falla', tipos)

    # Verifica: servicios parar y reiniciar
    def test_servicios_parar_y_reiniciar(self):
        n = self.crear()
        srv = {nombre: cb for _, nombre, cb in n.servicios}
        r = srv['~/reiniciar'](None, Ns(success=None, message=None))
        self.assertTrue(r.success)  # en ESPERA se puede
        self.avanzar(n, 1.0)
        self.assertNotEqual(n.fsm.estado, E.ESPERA)
        self.assertFalse(srv['~/reiniciar'](None, Ns(success=None, message=None)).success)  # en marcha no
        r = srv['~/parar'](None, Ns(success=None, message=None))
        self.assertEqual((r.success, n.fsm.estado, json.loads(r.message)['motivo']), (True, E.FALLA, 'PARADA_MANUAL'))
        self.assertTrue(srv['~/reiniciar'](None, Ns(success=None, message=None)).success)
        self.assertEqual(n.fsm.estado, E.ESPERA)


    # Verifica: con esperar_iniciar la misión espera la orden del tablero y escribe eventos.jsonl
    def test_ordenes_del_tablero_y_eventos_en_archivo(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = str(Path(d) / 'eventos.jsonl')
            n = self.crear(esperar_iniciar=True, eventos_path=ruta)
            srv = {nombre: cb for _, nombre, cb in n.servicios}
            self.avanzar(n, 1.0)
            self.assertEqual(n.fsm.estado, E.ESPERA)  # con turno, pero sin «Iniciar»
            self.assertTrue(srv['~/iniciar'](None, Ns(success=None, message=None)).success)
            self.avanzar(n, 1.0)
            self.assertNotEqual(n.fsm.estado, E.ESPERA)
            self.assertFalse(srv['~/iniciar'](None, Ns(success=None, message=None)).success)
            r = srv['~/reiniciar_vuelta'](None, Ns(success=None, message=None))
            self.assertEqual((r.success, n.fsm.estado), (True, E.ESPERA))
            self.assertTrue(srv['~/reset_carrito'](None, Ns(success=None, message=None)).success)
            n.fsm.eventos.cerrar()
            with open(ruta, encoding='utf-8') as f:
                tipos = [json.loads(x)['tipo'] for x in f]
            self.assertIn('inicio', tipos)
            self.assertEqual(tipos.count('orden'), 3)


if __name__ == '__main__':
    unittest.main()

