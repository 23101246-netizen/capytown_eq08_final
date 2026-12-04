# La misión: estaciones, vueltas y piezas, y su configuración (`config/mision.yaml`).

from __future__ import annotations

import csv
import os
from dataclasses import dataclass
from typing import List, Optional, Tuple

from comun import yaml_estricto as ye

from .configuracion import DIRECTORIO_DEFECTO
from .docks import ORDEN, siguiente

VERSION = 1  # versión del formato
ENLACE_MAX_RETO_S = 1.5  # reto: el carro para si pierde el broker 1.5 s; ninguna configuración puede pasar de aquí
# plazos que deben ser positivos
LIMITES_ESTADO = ('navegando_margen_s', 'midiendo_s', 'acoplando_s', 'solicitando_s', 'esperando_resultado_s',
                  'recalibrando_s', 'saliendo_s')


# Plazos de la misión (s)
@dataclass(frozen=True)
class Tiempos:
    tanda_max_s: float = 720.0  # tanda máxima (s; reto: 12 min)
    pit_max_s: float = 10.0  # pit máximo (s; reto: 10)
    navegando_margen_s: float = 8.0  # margen sobre la duración del tramo
    midiendo_s: float = 4.0  # plazo de MIDIENDO
    acoplando_s: float = 20.0  # plazo de ACOPLANDO
    solicitando_s: float = 3.0  # plazo de SOLICITANDO
    esperando_resultado_s: float = 15.0  # plazo de ESPERANDO_RESULTADO
    recalibrando_s: float = 6.0  # plazo de RECALIBRANDO
    saliendo_s: float = 3.0  # plazo de SALIENDO
    medicion_post_s: float = 2.0  # espera de la segunda medición
    reset_reintentos: int = 3  # reintentos del reset si /odom no llegó
    reset_espera_s: float = 0.3  # espera entre reintentos del reset
    reintentos_por_parada: int = 2  # reto: máximo 2; lo gastan los reintentos del acople


# Condiciones de seguridad de la misión
@dataclass(frozen=True)
class Seguridad:
    requiere_autorizacion: bool = True  # sin turno no hay movimiento
    requiere_enlace: bool = True  # sin enlace no hay movimiento
    enlace_max_s: float = ENLACE_MAX_RETO_S  # antigüedad máxima del enlace (s; reto: 1.5)
    estacion_offline_aborta: bool = True  # una estación OFFLINE aborta
    solicitar_solo_si_esperando: bool = True  # el supervisor solo acepta con la estación en ESPERANDO (doc. 02)
    # motivos que confirman que el brazo no se movió
    rechazos_previos: Tuple[str, ...] = ('NO_ESPERANDO', 'SIN_TURNO', 'FUERA_DE_TOLERANCIA', 'BANDERA_ROJA', 'RECHAZO_FORZADO')


# Configuración completa de la misión
@dataclass(frozen=True)
class ConfigMision:
    equipo: int = 8  # número de equipo
    vueltas: int = 4  # vueltas de la tanda
    piezas: Tuple[Tuple[int, Optional[str], Optional[str]], ...] = (
        (1, None, 'A'), (2, 'A', 'B'), (3, 'B', 'C'), (4, 'C', None))  # (estación, trae, deja)
    tiempos: Tiempos = Tiempos()  # plazos
    seguridad: Seguridad = Seguridad()  # seguridad

    # Valida equipo, vueltas, cadena de piezas y límites del reto
    def __post_init__(self) -> None:
        if not 1 <= self.equipo <= 99 or not 1 <= self.vueltas <= 10:
            raise ValueError('equipo de 1 a 99 y vueltas de 1 a 10')
        if tuple(e for e, _, _ in self.piezas) != ORDEN:
            raise ValueError('las estaciones deben ser E1, E2, E3 y E4 en ese orden')
        n = len(self.piezas)
        for i, (_, _, deja) in enumerate(self.piezas):
            if self.piezas[(i + 1) % n][1] != deja:
                raise ValueError(f'la cadena de piezas no cierra: E{i + 1} deja {deja!r} y E{(i + 1) % n + 1} '
                                 f'trae {self.piezas[(i + 1) % n][1]!r}')
        t = self.tiempos
        valores = (t.tanda_max_s, t.pit_max_s, t.medicion_post_s, t.reset_espera_s, self.seguridad.enlace_max_s,
                   *(getattr(t, k) for k in LIMITES_ESTADO))
        if not all(v > 0 for v in valores) or t.reset_reintentos < 0:
            raise ValueError('los plazos deben ser positivos')
        if not 0 <= t.reintentos_por_parada <= 2:
            raise ValueError('reintentos_por_parada debe estar entre 0 y 2 (reto: máximo dos)')
        if not self.seguridad.rechazos_previos or not all(isinstance(m, str) and m for m in self.seguridad.rechazos_previos):
            raise ValueError('rechazos_previos debe ser una lista no vacía de motivos')
        if t.tanda_max_s > 720.0 or t.pit_max_s > 10.0:
            raise ValueError('la tanda no puede pasar de 720 s ni el pit de 10 s (reglas del reto)')
        if self.seguridad.enlace_max_s > ENLACE_MAX_RETO_S:
            raise ValueError(f'enlace_max_s no puede pasar de {ENLACE_MAX_RETO_S} s (regla del reto: parar si se pierde el broker 1.5 s)')


# Resumen de un pit cerrado
@dataclass(frozen=True)
class PitCerrado:
    estacion: int  # estación del pit
    vuelta: int  # vuelta
    valido: bool  # pit válido
    motivo: Optional[str]  # motivo si es inválido
    pieza_esperada: Optional[str]  # pieza esperada
    pieza_recibida: Optional[str]  # pieza recibida
    cierra_vuelta: bool  # cierra la vuelta
    mision_completa: bool  # cierra la misión


# Resumen de una vuelta cerrada
@dataclass(frozen=True)
class VueltaCerrada:
    numero: int  # número de vuelta
    t_inicio: float  # inicio (s)
    t_fin: float  # fin (s)
    estaciones: Tuple[int, ...]  # estaciones válidas


# Una fila de pits.csv
@dataclass
class RegistroPit:
    vuelta: int  # vuelta
    estacion: int  # estación
    t_llegada: float  # hora de llegada (s Unix)
    t_pit_s: Optional[float] = None  # duración del pit (s)
    err_pos_pre_m: Optional[float] = None  # error de posición antes (m)
    err_ang_pre_deg: Optional[float] = None  # error angular antes (°)
    err_pos_post_m: Optional[float] = None  # error de posición después (m)
    err_ang_post_deg: Optional[float] = None  # error angular después (°)
    correcciones: int = 0  # correcciones del acople
    reintentos: int = 0  # reintentos gastados
    rechazos: int = 0  # rechazos de la estación
    cd: Optional[float] = None  # escala de distancia tras la parada
    ca: Optional[float] = None  # escala de giro tras la parada
    pieza_esperada: Optional[str] = None  # pieza esperada
    pieza_recibida: Optional[str] = None  # pieza recibida
    valido: Optional[bool] = None  # pit válido
    motivo: Optional[str] = None  # motivo si es inválido
    intercambio: Optional[str] = None  # ok | pieza_inesperada | rechazado | rechazo_sin_confirmar |
    reset: Optional[str] = None  # aplicado | rechazado | no_disponible | (vacío: no se llegó a pedirlo)
    reset_motivo: Optional[str] = None  # motivo del rechazo del reset
    secuencia_completa: Optional[bool] = None  # intercambio ok Y reset aplicado
    exceso_s: Optional[float] = None  # segundos sobre el máximo de pit (0 si cumplió)


CAMPOS_PITS = tuple(RegistroPit.__dataclass_fields__)  # columnas de pits.csv


# Estado de la misión: estación, vuelta y pits
class Mision:
    # Guarda la config y empieza de cero
    def __init__(self, cfg: ConfigMision = ConfigMision()) -> None:
        self.cfg = cfg
        self.reiniciar()

    # Vuelve a E1, vuelta 1, sin pits
    def reiniciar(self) -> None:
        self._i = 0
        self.vuelta = 1
        self.completa = False
        self.t_inicio_vuelta: Optional[float] = None
        self._validos: List[int] = []
        self.pits: List[RegistroPit] = []
        self.vueltas: List[VueltaCerrada] = []

    # Vuelve a E1 de la vuelta actual; los pits hechos se conservan
    def reiniciar_vuelta(self) -> None:
        self._i = 0
        self.completa = False
        self.t_inicio_vuelta = None
        self._validos = []

    # Estación actual
    @property
    def estacion(self) -> int:
        return self.cfg.piezas[self._i][0]

    # Pieza que trae a la estación actual
    @property
    def pieza_trae(self) -> Optional[str]:
        return self.cfg.piezas[self._i][1]

    # Pieza que se lleva de la estación actual
    @property
    def pieza_deja(self) -> Optional[str]:
        return self.cfg.piezas[self._i][2]

    # Estación siguiente
    @property
    def siguiente_estacion(self) -> int:
        return siguiente(self.estacion)

    # Pits inválidos
    @property
    def pits_invalidos(self) -> int:
        return sum(1 for p in self.pits if p.valido is False)

    # Pits con secuencia incompleta
    @property
    def pits_incompletos(self) -> int:
        return sum(1 for p in self.pits if p.secuencia_completa is False)

    # Abre la fila del pit de la estación actual
    def abrir_pit(self, t: float) -> RegistroPit:
        if self.t_inicio_vuelta is None:
            self.t_inicio_vuelta = t
        reg = RegistroPit(self.vuelta, self.estacion, t, pieza_esperada=self.pieza_deja)
        self.pits.append(reg)
        return reg

    # Registra el resultado del pit y avanza a la siguiente estación
    def cerrar_pit(self, ok: bool, pieza_dejo: Optional[str], t: float) -> Tuple[PitCerrado, Optional[VueltaCerrada]]:
        motivo = None if ok and pieza_dejo == self.pieza_deja else ('RESULTADO_NO_OK' if not ok else 'PIEZA_INESPERADA')
        valido = motivo is None
        if self.pits and self.pits[-1].estacion == self.estacion and self.pits[-1].valido is None:
            self.pits[-1].valido, self.pits[-1].motivo, self.pits[-1].pieza_recibida = valido, motivo, pieza_dejo
        if valido:
            self._validos.append(self.estacion)
        cierra = self._i == len(self.cfg.piezas) - 1
        vuelta_cerrada = None
        pit = PitCerrado(self.estacion, self.vuelta, valido, motivo, self.pieza_deja, pieza_dejo, cierra,
                         cierra and self.vuelta == self.cfg.vueltas)
        if cierra:
            vuelta_cerrada = VueltaCerrada(self.vuelta, self.t_inicio_vuelta if self.t_inicio_vuelta is not None else t,
                                           t, tuple(self._validos))
            self.vueltas.append(vuelta_cerrada)
            self.completa = self.vuelta == self.cfg.vueltas
            self.vuelta += 1
            self._validos, self.t_inicio_vuelta = [], None
        self._i = (self._i + 1) % len(self.cfg.piezas)
        return pit, vuelta_cerrada

    # Escribe pits.csv
    def exportar_pits(self, ruta: str) -> None:
        with open(ruta, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=CAMPOS_PITS)
            w.writeheader()
            for p in self.pits:
                w.writerow({k: getattr(p, k) for k in CAMPOS_PITS})


# Lee y valida mision.yaml
def cargar_mision(ruta: Optional[str] = None) -> ConfigMision:
    ruta = ruta or os.path.join(DIRECTORIO_DEFECTO, 'mision.yaml')
    d = ye.cargar_mapeo(ruta)
    ye.exigir_claves(d, 'mision', ('version', 'equipo', 'vueltas', 'estaciones', 'tiempos', 'seguridad'))
    if d['version'] != VERSION or isinstance(d['version'], bool):
        raise ye.ErrorYaml('mision: versión desconocida')
    est = ye.seccion(d, 'estaciones', 'mision')
    ye.exigir_claves(est, 'mision.estaciones', ('E1', 'E2', 'E3', 'E4'))
    piezas = []
    for n in ORDEN:
        e = ye.seccion(est, f'E{n}', 'mision.estaciones')
        ye.exigir_claves(e, f'mision.estaciones.E{n}', ('trae', 'deja'))
        piezas.append((n, ye.texto(e, 'trae', f'mision.estaciones.E{n}', True), ye.texto(e, 'deja', f'mision.estaciones.E{n}', True)))
    t = ye.seccion(d, 'tiempos', 'mision')
    ye.exigir_claves(t, 'mision.tiempos', ('tanda_max_s', 'pit_max_s', 'medicion_post_s', 'reset_reintentos', 'reset_espera_s',
                                           'reintentos_por_parada', *LIMITES_ESTADO))
    enteros = ('reset_reintentos', 'reintentos_por_parada')
    tiempos = Tiempos(**{k: ye.numero(t, k, 'mision.tiempos', 0, exclusivo_min=True) for k in t if k not in enteros},
                      reset_reintentos=ye.entero(t, 'reset_reintentos', 'mision.tiempos', 0, 10),
                      reintentos_por_parada=ye.entero(t, 'reintentos_por_parada', 'mision.tiempos', 0, 2))
    s = ye.seccion(d, 'seguridad', 'mision')
    ye.exigir_claves(s, 'mision.seguridad', ('requiere_autorizacion', 'requiere_enlace', 'enlace_max_s', 'estacion_offline_aborta',
                                             'solicitar_solo_si_esperando', 'rechazos_previos'))
    previos = s['rechazos_previos']
    if not isinstance(previos, list) or not previos or not all(isinstance(m, str) and m.strip() for m in previos) \
            or len(set(previos)) != len(previos):
        raise ye.ErrorYaml('mision.seguridad.rechazos_previos debe ser una lista no vacía de textos sin repetir')
    seg = Seguridad(ye.booleano(s, 'requiere_autorizacion', 'mision.seguridad'), ye.booleano(s, 'requiere_enlace', 'mision.seguridad'),
                    ye.numero(s, 'enlace_max_s', 'mision.seguridad', 0, ENLACE_MAX_RETO_S, exclusivo_min=True),
                    ye.booleano(s, 'estacion_offline_aborta', 'mision.seguridad'),
                    ye.booleano(s, 'solicitar_solo_si_esperando', 'mision.seguridad'), tuple(previos))
    try:
        return ConfigMision(ye.entero(d, 'equipo', 'mision', 1, 99), ye.entero(d, 'vueltas', 'mision', 1, 10), tuple(piezas), tiempos, seg)
    except ValueError as e:
        raise ye.ErrorYaml(f'mision: {e}') from e
