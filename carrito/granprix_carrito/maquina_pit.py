# Máquina de estados de la misión del ROSCar.

from __future__ import annotations

import dataclasses
import time
from dataclasses import asdict
from enum import Enum
from typing import Callable, Dict, Optional, Protocol, Tuple

from geometria_dock.transformaciones import Pose2D

from .acople import ConfigAcople, MedidorTag, ResultadoAcople, acoplar_pasos, mover_con_ejecutor
from .calibracion_tramo import CalibradorTramo
from .configuracion import ConfigMovimiento
from .docks import DOCKS_HTML
from .eventos_mision import RegistroEventos
from .ejecutor import Estado as EstadoMov
from .ejecutor import EjecutorMovimiento, Salida
from .mision import Mision, RegistroPit
from .planificador import comandar, planificar_tramo
from .pose_dock import PoseDock


# Estados de la máquina
class Estado(Enum):
    ESPERA = 'ESPERA'
    NAVEGANDO = 'NAVEGANDO'
    MIDIENDO = 'MIDIENDO'
    ACOPLANDO = 'ACOPLANDO'
    SOLICITANDO = 'SOLICITANDO'
    ESPERANDO_RESULTADO = 'ESPERANDO_RESULTADO'
    RECALIBRANDO = 'RECALIBRANDO'
    SALIENDO = 'SALIENDO'
    FIN = 'FIN'
    FALLA = 'FALLA'


E = Estado  # alias corto
# transiciones permitidas
TRANSICIONES = {E.ESPERA: {E.MIDIENDO}, E.NAVEGANDO: {E.MIDIENDO}, E.MIDIENDO: {E.ACOPLANDO}, E.ACOPLANDO: {E.SOLICITANDO},
                E.SOLICITANDO: {E.ESPERANDO_RESULTADO}, E.ESPERANDO_RESULTADO: {E.RECALIBRANDO, E.MIDIENDO},
                E.RECALIBRANDO: {E.SALIENDO}, E.SALIENDO: {E.NAVEGANDO, E.FIN}, E.FIN: {E.ESPERA}, E.FALLA: {E.ESPERA}}
INACTIVOS = (E.ESPERA, E.FIN, E.FALLA)  # estados sin misión activa
PIT = (E.MIDIENDO, E.ACOPLANDO, E.SOLICITANDO, E.ESPERANDO_RESULTADO, E.RECALIBRANDO, E.SALIENDO)  # desde que frena hasta que arranca
TOL_S = 1e-9  # un pit de exactamente 10 s cumple
MOVIMIENTO = (E.NAVEGANDO, E.ACOPLANDO)  # estados en los que puede haber movimiento
QUIETOS = tuple(e for e in Estado if e not in MOVIMIENTO and e is not E.ESPERA)  # aquí se publican ceros en cada paso


# Salidas hacia el curso (solicitud, evento, vuelta, reset, aviso)
class Puerto(Protocol):
    # Envía la solicitud al supervisor de la estación
    def solicitud(self, estacion: int, pose: PoseDock, pieza_trae: Optional[str]) -> None: ...
    # Envía un evento (pit_ok, reintento...)
    def evento(self, tipo: str, estacion: int) -> None: ...
    # Reporta una vuelta cerrada
    def vuelta(self, numero: int, t_inicio: float, t_fin: float, estaciones: Tuple[int, ...]) -> None: ...
    # Pide el reset de pose; False si no existe el servicio
    def pedir_reset(self) -> bool: ...
    # Resultado del reset si ya llegó; si no, None
    def resultado_reset(self) -> Optional[Tuple[bool, Optional[str]]]: ...
    # Avisa al operador (info, aviso, error)
    def aviso(self, nivel: str, texto: str) -> None: ...


# Lo último que se supo del mundo (None = nunca llegó)
class Entorno:

    # Deja el entorno sin datos
    def __init__(self) -> None:
        self.reiniciar()

    # Borra turno, bandera, enlace y estaciones
    def reiniciar(self) -> None:
        self.autorizado: Optional[bool] = None
        self.bandera: Optional[str] = None
        self.enlace: Optional[bool] = None
        self.t_enlace: Optional[float] = None
        self.estaciones: Dict[int, str] = {}
        self.intercambio = False
        self.parada = False
        self.t_inicio: Optional[float] = None


# Decide si el carro puede moverse o debe fallar
class Seguridad:
    # Guarda misión, entorno y reloj
    def __init__(self, mision: Mision, entorno: Entorno, reloj: Callable[[], float]) -> None:
        self._m, self.e, self._reloj = mision, entorno, reloj

    # Motivo de aborto, o None
    def motivo(self) -> Optional[str]:
        e, s, t = self.e, self._m.cfg.seguridad, self._reloj()
        if e.parada:
            return 'PARADA_MANUAL'
        if s.requiere_autorizacion and e.autorizado is not True:
            return 'SIN_AUTORIZACION'
        if e.bandera == 'roja':
            return 'BANDERA_ROJA'
        if s.requiere_enlace and not (e.enlace is True and e.t_enlace is not None and t - e.t_enlace <= s.enlace_max_s):
            return 'ENLACE_PERDIDO'
        if s.estacion_offline_aborta and e.estaciones.get(self._m.estacion) == 'OFFLINE':
            return 'ESTACION_OFFLINE'
        if e.t_inicio is not None and t - e.t_inicio > self._m.cfg.tiempos.tanda_max_s:
            return 'TANDA_AGOTADA'
        return None

    # True si hay un intercambio en curso
    def intercambio(self) -> bool:
        return self.e.intercambio or 'CAMBIANDO' in self.e.estaciones.values()

    # True solo en NAVEGANDO/ACOPLANDO, sin intercambio ni motivo de aborto
    def puede_mover(self, estado: Estado) -> bool:
        return estado in MOVIMIENTO and not self.intercambio() and self.motivo() is None


# Filtra la velocidad: solo sale si hay permiso
class SalidaSegura:
    # Guarda la salida y el permiso
    def __init__(self, salida: Salida, permitido: Callable[[], bool]) -> None:
        self._salida, self._permitido = salida, permitido

    # Publica (v, w), o ceros si no hay permiso
    def publicar(self, v: float, w: float) -> None:
        self._salida.publicar(*((v, w) if self._permitido() else (0.0, 0.0)))


# Máquina de estados de la misión (paso() a 20 Hz)
class MaquinaPit:
    # Conecta misión, acople, calibrador, medidor, salida y puerto
    def __init__(self, mision: Mision, mov: ConfigMovimiento, cfg_acople: ConfigAcople, calibrador: CalibradorTramo,
                 medidor: MedidorTag, salida: Salida, puerto: Puerto, reloj: Callable[[], float] = time.monotonic,
                 reloj_ts: Callable[[], float] = time.time, odom_ok: Optional[Callable[[], bool]] = None,
                 eventos: Optional[RegistroEventos] = None, esperar_iniciar: bool = False) -> None:
        self.esperar_iniciar = esperar_iniciar  # True: no arranca sin la orden «Iniciar» del tablero
        self._iniciado = False  # se pulsó «Iniciar» desde la última espera
        self.mision, self.mov, self.cfg_acople, self.calibrador, self.medidor = mision, mov, cfg_acople, calibrador, medidor
        self.puerto, self.reloj, self.reloj_ts, self.odom_ok = puerto, reloj, reloj_ts, odom_ok
        self.eventos = eventos if eventos is not None else RegistroEventos(reloj_ts)
        self.entorno = Entorno()
        self.seg = Seguridad(mision, self.entorno, reloj)
        self.raw = salida
        self.salida = SalidaSegura(salida, lambda: self.seg.puede_mover(self.estado))
        self._mover = mover_con_ejecutor(self.salida, reloj, None, mov.ejecutor, cfg_acople, odom_ok, self._debe_parar,
                                         medidor.en_reposo)
        self._t = reloj()
        self.estado, self.motivo, self.t_estado, self.pits_lentos, self.ignorados = Estado.ESPERA, None, self._t, 0, 0
        self._limpiar()
        self._manejadores = {E.ESPERA: self._espera, E.NAVEGANDO: self._navegando, E.MIDIENDO: self._midiendo,
                             E.ACOPLANDO: self._acoplando, E.SOLICITANDO: self._solicitando,
                             E.ESPERANDO_RESULTADO: self._esperando, E.RECALIBRANDO: self._recalibrando,
                             E.SALIENDO: self._saliendo}

    # Registra un cambio en una entrada externa
    def _entrada(self, campo: str, antes: object, ahora: object) -> None:
        if antes != ahora:
            self._ev('entrada', campo=campo, antes=antes, ahora=ahora)

    # Entrada: turno autorizado
    def recibir_turno(self, autorizado: bool) -> None:
        self._entrada('turno', self.entorno.autorizado, bool(autorizado))
        self.entorno.autorizado = bool(autorizado)

    # Entrada: bandera
    def recibir_bandera(self, bandera: str) -> None:
        self._entrada('bandera', self.entorno.bandera, bandera)
        self.entorno.bandera = bandera

    # Entrada: latido del enlace
    def recibir_enlace(self, ok: bool) -> None:
        self._entrada('enlace', self.entorno.enlace, bool(ok))
        self.entorno.enlace, self.entorno.t_enlace = bool(ok), self.reloj()

    # Entrada: estado de una estación
    def recibir_estacion(self, estacion: int, estado: str) -> None:
        self._entrada(f'estacion{estacion}', self.entorno.estaciones.get(estacion), estado)
        self.entorno.estaciones[estacion] = estado
        if estado == 'CAMBIANDO' and estacion == self.mision.estacion and self.estado in (E.SOLICITANDO, E.ESPERANDO_RESULTADO):
            self._manipulando = True  # el supervisor aceptó: el brazo ya pudo moverse

    # Entrada: pose medida del tag
    def recibir_tag(self, pose: PoseDock) -> None:
        self.medidor.agregar(pose)

    # Entrada: resultado de la estación (False si se ignora)
    def recibir_resultado(self, estacion: int, ok: bool, pieza_dejo: Optional[str], motivo: Optional[str] = None,
                          t_cambio: Optional[float] = None) -> bool:
        if self.estado is not E.ESPERANDO_RESULTADO or estacion != self.mision.estacion or self._res is not None:
            self.ignorados += 1
            self._ev('ignorado', estacion_resultado=estacion, ok=ok)
            return False
        self._res, self._res_info = (bool(ok), pieza_dejo), (motivo, t_cambio)
        self._ev('resultado', motivo, ok=bool(ok), pieza_dejo=pieza_dejo, t_cambio=t_cambio)
        return True

    # Parada manual: pasa a FALLA
    def parar(self, motivo: str = 'PARADA_MANUAL') -> None:
        if self.estado not in INACTIVOS:
            self._fallar(motivo)

    # Vuelve a ESPERA con la misión desde cero
    def reiniciar(self) -> bool:
        if self.estado not in INACTIVOS:
            return False
        self.mision.reiniciar()
        self.entorno.reiniciar()
        self._limpiar()
        self.pits_lentos = 0
        self._iniciado = False
        self.motivo, self.estado, self.t_estado = None, E.ESPERA, self.reloj()
        return True

    # Orden «Iniciar» del tablero: solo en ESPERA (False si no aplica)
    def iniciar(self) -> bool:
        if self.estado is not E.ESPERA:
            return False
        self._iniciado = True
        self._ev('orden', orden='iniciar')
        return True

    # Orden «Reset carrito»: para y deja la misión desde cero, esperando «Iniciar»
    # (turno, bandera, enlace y estaciones se conservan: siguen siendo ciertos)
    def reset_carrito(self) -> bool:
        self.parar('RESET_CARRITO')
        antes = self.estado
        self.mision.reiniciar()
        self.entorno.t_inicio, self.entorno.parada, self.entorno.intercambio = None, False, False
        self._limpiar()
        self.pits_lentos = 0
        self._iniciado = False
        self.motivo, self.estado, self.t_estado = None, E.ESPERA, self.reloj()
        self._ev('orden', orden='reset_carrito')
        self._ev('estado', de=antes.value)
        return True

    # Orden «Reiniciar vuelta»: para y vuelve a E1 de la vuelta actual. La tanda sigue
    # contando; el carrito se pone a mano en E1, sin pieza, y espera «Iniciar»
    def reiniciar_vuelta(self) -> bool:
        if self.estado is E.FIN:
            return False
        self.parar('REINICIAR_VUELTA')
        antes = self.estado
        self.mision.reiniciar_vuelta()
        self.entorno.parada, self.entorno.intercambio = False, False
        self._limpiar()
        self._iniciado = False
        self.motivo, self.estado, self.t_estado = None, E.ESPERA, self.reloj()
        self._ev('orden', orden='reiniciar_vuelta')
        self._ev('estado', de=antes.value)
        return True

    # Un ciclo: seguridad, plazos y manejador del estado
    def paso(self) -> Estado:
        self._t = t = self.reloj()
        try:
            if self.estado not in INACTIVOS:
                motivo = self.seg.motivo() or self._plazo(t)
                if motivo:
                    self._fallar(motivo)
            if self.estado in PIT:
                self._vigilar_pit(t)
            if self.estado in self._manejadores:
                self._manejadores[self.estado](t)
            if self.estado in QUIETOS:
                self.raw.publicar(0.0, 0.0)
        except Exception as ex:  # un error nuestro nunca deja al robot con la última orden
            self._fallar(f'ERROR_INTERNO: {type(ex).__name__}: {ex}')
        return self.estado

    # Estado resumido como diccionario
    def instantanea(self) -> dict:
        esc = self.calibrador.estimador.escalas
        return {'estado': self.estado.value, 'motivo': self.motivo, 'vuelta': min(self.mision.vuelta, self.mision.cfg.vueltas),
                'estacion': self.mision.estacion, 'pieza': self.pieza, 'pits': len(self.mision.pits),
                'pits_lentos': self.pits_lentos, 'pits_invalidos': self.mision.pits_invalidos,
                'pits_incompletos': self.mision.pits_incompletos,
                'cd': esc.cd, 'ca': esc.ca, 'ignorados': self.ignorados}

    # Borra el estado interno del pit
    def _limpiar(self) -> None:
        self.ej: Optional[EjecutorMovimiento] = None
        self._gen = None
        self._cmd = None
        self._reg: Optional[RegistroPit] = None
        self._acople: Optional[ResultadoAcople] = None
        self._res: Optional[Tuple[bool, Optional[str]]] = None
        self._post: Optional[PoseDock] = None
        self._pose_salida: Optional[Pose2D] = None
        self._lim_nav = 0.0
        self._restantes = 0  # reintentos que quedan en esta parada (acople + rechazos de la estación)
        self._manipulando, self._res_info, self._pit_vencido = False, (None, None), False
        self._t_freno = self._t
        self.pieza: Optional[str] = None
        self._sub()

    # Reinicia los indicadores del reset
    def _sub(self) -> None:
        self._post_omitida, self._reset_pedido, self._reset_listo, self._reset_n, self._reset_desde = False, False, False, 0, 0.0

    # True si la seguridad exige parar
    def _debe_parar(self) -> bool:
        return not self.seg.puede_mover(self.estado)

    # Registra un evento (nunca falla)
    def _ev(self, tipo: str, motivo: Optional[str] = None, estacion: Optional[int] = None, vuelta: Optional[int] = None,
            fila: Optional[dict] = None, **datos: object) -> None:
        try:
            self.eventos.registrar(tipo, self.estado.value, vuelta or min(self.mision.vuelta, self.mision.cfg.vueltas),
                                   estacion or self.mision.estacion, motivo, {**(fila or {}), **datos})
        except Exception:  # registrar nunca debe detener al robot
            pass

    # Registra y envía un aviso
    def _aviso(self, nivel: str, texto: str) -> None:
        self._ev('aviso', nivel=nivel, texto=texto)
        self.puerto.aviso(nivel, texto)

    # Cambia de estado; valida la transición
    def _ir(self, nuevo: Estado) -> None:
        if nuevo is not E.FALLA and nuevo not in TRANSICIONES[self.estado]:
            raise RuntimeError(f'transición no permitida: {self.estado.value} -> {nuevo.value}')
        antes = self.estado
        self.estado, self.t_estado = nuevo, self._t
        self._ev('estado', de=antes.value)

    # Motivo de timeout si el estado venció
    def _plazo(self, t: float) -> Optional[str]:
        ti = self.mision.cfg.tiempos
        limite = {E.NAVEGANDO: self._lim_nav, E.MIDIENDO: ti.midiendo_s, E.ACOPLANDO: ti.acoplando_s,
                  E.SOLICITANDO: ti.solicitando_s, E.ESPERANDO_RESULTADO: ti.esperando_resultado_s,
                  E.RECALIBRANDO: ti.recalibrando_s, E.SALIENDO: ti.saliendo_s}.get(self.estado)
        return f'TIMEOUT_{self.estado.value}' if limite and t - self.t_estado > limite else None

    # Pasa a FALLA: ceros, cierra el pit abierto y registra
    def _fallar(self, motivo: str) -> None:
        if self.estado is E.FALLA:
            return
        if self.ej is not None and not self.ej.terminado:
            self.ej.abortar('FALLA')
        if self._gen is not None:
            self._gen.close()
            self._gen = None
        try:
            self.raw.publicar(0.0, 0.0)
        except Exception as ex:
            self._aviso('error', f'no se pudo publicar el cero: {ex}')
        if self._reg is not None and self._reg.valido is None:
            self._reg.valido, self._reg.motivo, self._reg.secuencia_completa = False, motivo, False
            if self.estado in PIT:
                self._cerrar_tiempo(self._t)  # un pit abortado también deja su duración y su exceso
        self.motivo = motivo
        self._ir(E.FALLA)
        self._ev('falla', motivo)
        self._aviso('error', f'FALLA: {motivo}')

    # Espera permiso para empezar el primer pit
    def _espera(self, t: float) -> None:
        if self.esperar_iniciar and not self._iniciado:
            return
        if self.seg.motivo() is None:
            if self.entorno.t_inicio is None:  # tras «Reiniciar vuelta» la tanda sigue contando
                self.entorno.t_inicio = t
            self._ev('inicio')
            self._entrar_pit(t)

    # Abre el pit y pasa a medir
    def _entrar_pit(self, t: float) -> None:
        self._t_freno = t
        self._reg = self.mision.abrir_pit(self.reloj_ts())
        self._acople, self._res, self._post = None, None, None
        self._restantes = self.mision.cfg.tiempos.reintentos_por_parada
        self._pit_vencido = False
        self.medidor.en_reposo()
        self._ir(E.MIDIENDO)

    # Espera una pose estable y prepara el acople
    def _midiendo(self, t: float) -> None:
        pose = self.medidor.intentar()
        if pose is not None:
            c = dataclasses.replace(self.cfg_acople, reintentos=min(self.cfg_acople.reintentos, self._restantes))
            self._gen = acoplar_pasos(self.medidor.esperar, self._mover, c, self.calibrador.estimador.escalas, self.reloj,
                                      self._debe_parar, pose)
            self._ir(E.ACOPLANDO)

    # Avanza el acople un paso; al terminar registra errores
    def _acoplando(self, t: float) -> None:
        try:
            next(self._gen)
            return
        except StopIteration as fin:
            res = fin.value
        self._gen, self._acople, reg = None, res, self._reg
        usados = max(0, res.correcciones - 1)  # la primera corrección no es un reintento
        self._restantes = max(0, self._restantes - usados)
        reg.correcciones += res.correcciones
        reg.reintentos += usados
        for _ in range(usados):
            self.puerto.evento('reintento', self.mision.estacion)
        for pose, lado in ((res.pose_inicial, 'pre'), (res.pose_final, 'post')):
            # el error previo es el de la primera medición
            if pose is not None and not (lado == 'pre' and reg.err_pos_pre_m is not None):
                pos, ang = pose.error
                setattr(reg, f'err_pos_{lado}_m', pos)
                setattr(reg, f'err_ang_{lado}_deg', ang)
        self._ev('acople', res.motivo, correcciones=res.correcciones, exito=res.exito, err_pos_pre_m=reg.err_pos_pre_m,
                 err_pos_post_m=reg.err_pos_post_m, duracion_s=res.duracion_s)
        if not res.exito:
            self._fallar(f'ACOPLE_{res.motivo}')
        else:
            self._ir(E.SOLICITANDO)

    # Envía la solicitud si la estación puede recibirla
    def _solicitando(self, t: float) -> None:
        if self.seg.intercambio():
            return  # se sabe que la rechazaría: se espera sin gastar un reintento
        if self.mision.cfg.seguridad.solicitar_solo_si_esperando and self.entorno.estaciones.get(self.mision.estacion) not in (None, 'ESPERANDO'):
            return
        self._manipulando = False
        self.puerto.solicitud(self.mision.estacion, self._acople.pose_final, self.mision.pieza_trae)
        self._ev('solicitud', pieza_trae=self.mision.pieza_trae, **self._acople.pose_final.a_contrato())
        self.entorno.intercambio = True
        self._ir(E.ESPERANDO_RESULTADO)

    # Procesa el resultado: continúa, reintenta o falla
    def _esperando(self, t: float) -> None:
        if self._res is None:
            return
        ok, pieza = self._res
        if not ok:
            self._no_ok()
            return
        # queda anotado aunque el reset no llegue
        self._reg.intercambio = 'ok' if pieza == self.mision.pieza_deja else 'pieza_inesperada'
        self.entorno.intercambio = False
        self.medidor.en_reposo(0.0)  # el robot no se movió: bastan lecturas posteriores al resultado
        self._sub()
        self._ir(E.RECALIBRANDO)

    # Solo un rechazo previo confirmado se reintenta
    def _no_ok(self) -> None:
        motivo, t_cambio = self._res_info
        reg, seg = self._reg, self.mision.cfg.seguridad
        if self._manipulando or t_cambio:  # la estación llegó a CAMBIANDO: la pieza pudo quedar en el aire
            reg.intercambio = 'falla_manipulacion'
            self._fallar('FALLA_EN_MANIPULACION')
        elif motivo not in seg.rechazos_previos:  # sin motivo conocido no se asume que el brazo no se movió
            reg.intercambio = 'rechazo_sin_confirmar'
            self._fallar('RECHAZO_NO_CONFIRMADO')
        elif self._restantes <= 0:
            reg.intercambio = 'rechazado'
            self._fallar('RESULTADO_NO_OK')
        else:
            self._restantes -= 1  # un rechazo no es una intervención
            self._reg.rechazos += 1
            self._reg.reintentos += 1
            self.puerto.evento('reintento', self.mision.estacion)
            self._ev('rechazo', restantes=self._restantes)
            self._res, self._acople = None, None
            self.entorno.intercambio = False  # no hubo intercambio
            self.medidor.en_reposo(0.0)  # el robot no se movió
            self._ir(E.MIDIENDO)

    # Segunda medición, reset de pose y cierre del pit
    def _recalibrando(self, t: float) -> None:
        ti = self.mision.cfg.tiempos
        if self._post is None and not self._post_omitida:
            self._post = self.medidor.intentar()
            if self._post is None and t - self.t_estado < ti.medicion_post_s:
                return
            self._post_omitida = self._post is None
            if self._post_omitida:
                self._aviso('aviso', 'sin segunda medición del tag: se usa la última del acople')
        if not self._reset_listo and t >= self._reset_desde:
            if not self._reset_pedido:
                if self.puerto.pedir_reset():
                    self._reset_pedido = True
                else:
                    self._reg.reset = 'no_disponible'
                    self._aviso('aviso', 'reset de pose no disponible: se sigue sin él')
                    self._reset_listo = True
                return
            r = self.puerto.resultado_reset()
            if r is None:
                return
            self._reset_pedido = False
            if not r[0] and r[1] == 'ODOM_INSUFICIENTE' and self._reset_n < ti.reset_reintentos:
                self._reset_n += 1
                self._reset_desde = t + ti.reset_espera_s
                return
            self._ev('reset', r[1], aceptado=r[0], intentos=self._reset_n + 1)
            self._reg.reset, self._reg.reset_motivo = ('aplicado', None) if r[0] else ('rechazado', r[1])
            if not r[0]:
                self._aviso('aviso', f'reset de pose rechazado: {r[1]}')
            self._reset_listo = True
        if self._reset_listo:
            self._cerrar_pit()

    # Cierra el pit: recalibra y registra secuencia y piezas
    def _cerrar_pit(self) -> None:
        m, ts, reg = self.mision, self.reloj_ts(), self._reg
        est = m.estacion
        parada = self.calibrador.cerrar_parada(est, self._acople, self._post, m.vuelta, ts)
        reg.err_pos_post_m, reg.err_ang_post_deg, reg.cd, reg.ca = parada.err_pos_post_m, parada.err_ang_post_deg, parada.cd, parada.ca
        final = self._post if self._post is not None else self._acople.pose_final
        self._pose_salida = final.mapa
        ok, pieza = self._res
        pit, vuelta = m.cerrar_pit(ok, pieza, ts)
        reg.secuencia_completa = bool(pit.valido and reg.reset == 'aplicado')
        self._ev('pit_cerrado', pit.motivo, estacion=est, vuelta=pit.vuelta, valido=pit.valido, pieza_recibida=pieza,
                 intercambio=reg.intercambio, reset=reg.reset, secuencia_completa=reg.secuencia_completa)
        if pit.valido and not reg.secuencia_completa:
            self._aviso('aviso', f'pit E{est}: entrega correcta pero secuencia incompleta (reset {reg.reset})')
        if pit.valido:
            self.pieza = pieza
            self.puerto.evento('pit_ok', est)
        else:
            self._aviso('aviso', f'pit E{est} con {pit.motivo}: esperada {pit.pieza_esperada!r}, recibida {pieza!r}')
        if vuelta is not None:
            self._ev('vuelta', vuelta=vuelta.numero, numero=vuelta.numero, t_inicio=vuelta.t_inicio, t_fin=vuelta.t_fin,
                     estaciones=list(vuelta.estaciones))
            self.puerto.vuelta(vuelta.numero, vuelta.t_inicio, vuelta.t_fin, vuelta.estaciones)
        self._ir(E.SALIENDO)

    # Registra una vez que el pit pasó del máximo
    def _vigilar_pit(self, t: float) -> None:
        limite = self.mision.cfg.tiempos.pit_max_s
        if self._pit_vencido or t - self._t_freno <= limite + TOL_S:
            return
        self._pit_vencido = True
        self.pits_lentos += 1
        self._ev('pit_vencido', t_pit_s=t - self._t_freno, limite_s=limite, brazo_ocupado=self.seg.intercambio(), en=self.estado.value)

    # Fija duración y exceso del pit
    def _cerrar_tiempo(self, t: float) -> None:
        reg, limite = self._reg, self.mision.cfg.tiempos.pit_max_s
        reg.t_pit_s = t - self._t_freno
        reg.exceso_s = reg.t_pit_s - limite if reg.t_pit_s > limite + TOL_S else 0.0
        self._vigilar_pit(t)

    # Cierra el tiempo del pit y lo registra
    def _medir_pit(self, t: float) -> None:
        self._cerrar_tiempo(t)
        fila = asdict(self._reg)
        self._ev('pit', estacion=fila['estacion'], vuelta=fila['vuelta'], fila=fila)

    # Planifica el tramo y sale; en la última parada pasa a FIN
    def _saliendo(self, t: float) -> None:
        if self.mision.completa:
            self._medir_pit(t)
            self._ir(E.FIN)
            self._ev('fin')
            self._aviso('info', 'misión completa')
            return
        if self.seg.intercambio():
            return
        destino = DOCKS_HTML[self.mision.estacion]
        mov = self.mov
        cmd = comandar(planificar_tramo(self._pose_salida, (destino.x, destino.y)), self.calibrador.estimador.escalas,
                       mov.v_ref, mov.w_ref, mov.v_max, mov.w_max)
        ej = EjecutorMovimiento(self.salida, self.reloj, mov.ejecutor, self.odom_ok, self._debe_parar)
        ej.iniciar(cmd)
        self.ej, self._cmd = ej, cmd
        c = mov.ejecutor
        self._lim_nav = cmd.t_total + c.pausa_s + c.asentamiento_s + self.mision.cfg.tiempos.navegando_margen_s
        self._medir_pit(t)
        self._ir(E.NAVEGANDO)

    # Avanza el tramo; al completarse abre el siguiente pit
    def _navegando(self, t: float) -> None:
        estado = self.ej.paso()
        if estado is EstadoMov.COMPLETO:
            self.calibrador.comando(self.ej.comando_efectivo(self._cmd))
            self.ej = None
            self._entrar_pit(t)
        elif self.ej.terminado:
            self._fallar(f'MOVIMIENTO_{self.ej.motivo or estado.name}')

