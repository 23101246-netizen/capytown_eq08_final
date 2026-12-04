# Órdenes del tablero en la máquina del pit: «Iniciar», «Reset carrito» y «Reiniciar vuelta».

import sys
import unittest
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
from carrito.granprix_carrito import cronometro as cr
from carrito.granprix_carrito.maquina_pit import Estado
from simulacion.mision_simulada import Mundo

E = Estado  # alias del enum de estados


# Misión simulada que espera «Iniciar»
def mundo():
    m = Mundo(escalas_ini=(1.01, 1.09))
    m.fsm.esperar_iniciar = True
    return m


# Avanza hasta un estado
def hasta(m, estado, max_s=900.0):
    fin = m.t + max_s
    while m.fsm.estado is not estado and m.t < fin:
        m.paso()
    assert m.fsm.estado is estado, f'no se llegó a {estado}: {m.fsm.estado} {m.fsm.motivo}'


# Avanza s segundos
def avanzar(m, s):
    fin = m.t + s
    while m.t < fin:
        m.paso()


class TestIniciar(unittest.TestCase):
    # Verifica: con turno pero sin «Iniciar» se queda en ESPERA y no publica velocidad
    def test_sin_iniciar_no_arranca(self):
        m = mundo()
        avanzar(m, 10.0)
        self.assertIs(m.fsm.estado, E.ESPERA)
        self.assertTrue(all((v, w) == (0.0, 0.0) for _, v, w in m.vel))

    # Verifica: «Iniciar» arranca la misión y queda en el registro
    def test_iniciar_arranca(self):
        m = mundo()
        avanzar(m, 1.0)
        self.assertTrue(m.fsm.iniciar())
        avanzar(m, 1.0)
        self.assertIsNot(m.fsm.estado, E.ESPERA)
        ordenes = [e.datos.get('orden') for e in m.fsm.eventos.eventos if e.tipo == 'orden']
        self.assertEqual(ordenes, ['iniciar'])

    # Verifica: «Iniciar» solo vale en ESPERA
    def test_iniciar_fuera_de_espera(self):
        m = mundo()
        m.fsm.iniciar()
        hasta(m, E.NAVEGANDO)
        self.assertFalse(m.fsm.iniciar())

    # Verifica: sin esperar_iniciar todo sigue como antes (arranca solo con el turno)
    def test_por_defecto_arranca_solo(self):
        m = Mundo(escalas_ini=(1.01, 1.09))
        avanzar(m, 1.0)
        self.assertIsNot(m.fsm.estado, E.ESPERA)


class TestResetYReinicio(unittest.TestCase):
    # Verifica: «Reset carrito» en marcha para, vuelve a cero y espera otro «Iniciar»; conserva el turno
    def test_reset_carrito(self):
        m = mundo()
        m.fsm.iniciar()
        hasta(m, E.NAVEGANDO)
        hasta(m, E.MIDIENDO)  # llegó a E2
        self.assertTrue(m.fsm.reset_carrito())
        self.assertIs(m.fsm.estado, E.ESPERA)
        self.assertEqual((m.mision.estacion, m.mision.vuelta, len(m.mision.pits)), (1, 1, 0))
        self.assertTrue(m.fsm.entorno.autorizado)
        self.assertIn('RESET_CARRITO', [e.motivo for e in m.fsm.eventos.eventos if e.tipo == 'falla'])
        avanzar(m, 2.0)
        self.assertIs(m.fsm.estado, E.ESPERA)  # sin «Iniciar» no arranca

    # Verifica: «Reiniciar vuelta» vuelve a E1 de la misma vuelta, conserva pits y tanda, y la vuelta se completa
    def test_reiniciar_vuelta_y_terminar(self):
        m = mundo()
        m.fsm.iniciar()
        while m.mision.vuelta < 2 or m.mision.estacion != 3:  # a mitad de la vuelta 2
            m.paso()
        t_inicio = m.fsm.entorno.t_inicio
        pits = len(m.mision.pits)
        self.assertTrue(m.fsm.reiniciar_vuelta())
        self.assertIs(m.fsm.estado, E.ESPERA)
        self.assertEqual((m.mision.estacion, m.mision.vuelta, len(m.mision.pits)), (1, 2, pits))
        m.planta.colocar_en_dock(0.0, 0.0, 0.0, 1)  # la persona lo pone en E1
        m.fsm.iniciar()
        hasta(m, E.FIN, max_s=1500.0)
        self.assertEqual(m.fsm.entorno.t_inicio, t_inicio)  # la tanda siguió contando
        vueltas = cr.vueltas_desde_eventos(m.fsm.eventos.eventos)
        self.assertEqual([v.numero for v in vueltas], [1, 2, 3, 4])
        v2 = vueltas[1]
        self.assertAlmostEqual(sum(v2.sectores), v2.duracion, places=6)  # los sectores son de la vuelta repetida
        self.assertTrue(v2.valida)

    # Verifica: tras FIN no se reinicia la vuelta
    def test_no_reinicia_tras_fin(self):
        m = mundo()
        m.fsm.iniciar()
        hasta(m, E.FIN, max_s=1500.0)
        self.assertFalse(m.fsm.reiniciar_vuelta())
        self.assertIs(m.fsm.estado, E.FIN)


if __name__ == '__main__':
    unittest.main()
