# Coordina las mediciones de cada parada con el estimador de escalas `EstimadorEscalas`.

from __future__ import annotations

import csv
import math
import os
from dataclasses import dataclass
from typing import List, Optional

from geometria_dock.transformaciones import Pose2D

from .acople import ResultadoAcople
from .calibracion import EstimadorEscalas, EvaluacionParadas, Registro, evaluar_reduccion
from .planificador import TOL_ANG_DEG, TOL_POS_M, Comando, error_acople
from .pose_dock import PoseDock


# 1.0 = justo en el límite del reto; menor es mejor
def error_normalizado(pos_m: float, ang_deg: float, tol_pos_m: float = TOL_POS_M, tol_ang_deg: float = TOL_ANG_DEG) -> float:
    return max(pos_m / tol_pos_m, ang_deg / tol_ang_deg)


# Un tramo recorrido: poses inicial y final y comando
@dataclass(frozen=True)
class TramoObservado:
    inicio: Optional[Pose2D]  # pose al inicio del tramo
    fin: Optional[Pose2D]  # pose al final del tramo
    cmd: Comando  # comando enviado
    t: Optional[float] = None  # instante (s)


# Datos de una parada (pit) para la evidencia
@dataclass(frozen=True)
class Parada:
    k: int  # número de parada
    vuelta: Optional[int]  # vuelta
    estacion: int  # estación
    err_pos_pre_m: Optional[float]  # error de posición antes del pit (m)
    err_ang_pre_deg: Optional[float]  # error angular antes del pit (°)
    err_pos_post_m: Optional[float]  # error de posición después (m)
    err_ang_post_deg: Optional[float]  # error angular después (°)
    correcciones: int  # correcciones del acople
    exito: bool  # acople válido
    motivo: Optional[str]  # motivo de fallo (None si ok)
    cd: float  # escala de distancia tras la parada
    ca: float  # escala de giro tras la parada
    registro: Optional[Registro] = None  # observación asociada del estimador

    # Error previo normalizado
    @property
    def error_pre(self) -> Optional[float]:
        return None if self.err_pos_pre_m is None else error_normalizado(self.err_pos_pre_m, self.err_ang_pre_deg)

    # Error posterior normalizado
    @property
    def error_post(self) -> Optional[float]:
        return None if self.err_pos_post_m is None else error_normalizado(self.err_pos_post_m, self.err_ang_post_deg)


# columnas de paradas.csv
CAMPOS_PARADAS = ('k', 'vuelta', 'estacion', 'err_pos_pre_m', 'err_ang_pre_deg', 'err_pos_post_m', 'err_ang_post_deg',
                  'err_norm_pre', 'err_norm_post', 'correcciones', 'exito', 'motivo', 'cd', 'ca', 'uso_cd', 'uso_ca')
CAMPOS_TRAMOS = ('k', 't', 'v', 'w', 'L_cmd', 'phi_cmd', 'x0', 'y0', 'th0', 'x1', 'y1', 'th1')  # columnas de tramos.csv


# Error (posición, ángulo) de una pose; (None, None) si falta
def _error(p: Optional[PoseDock]):
    return (None, None) if p is None else error_acople(p.dx, p.dy, p.dth_deg)


# Une las mediciones de cada parada con el estimador
class CalibradorTramo:
    # Guarda el estimador
    def __init__(self, estimador: EstimadorEscalas) -> None:
        self.estimador = estimador
        self._salida: Optional[Pose2D] = None
        self._cmd: Optional[Comando] = None
        self._paradas: List[Parada] = []
        self._tramos: List[TramoObservado] = []

    # Paradas cerradas
    @property
    def paradas(self) -> tuple:
        return tuple(self._paradas)

    # Tramos observados
    @property
    def tramos(self) -> tuple:
        return tuple(self._tramos)

    # Pose medida con el tag al salir del pit
    def salida(self, pose_mapa: Optional[Pose2D]) -> None:
        self._salida = pose_mapa

    # Lo realmente enviado en el tramo
    def comando(self, efectivo: Comando) -> None:
        self._cmd = efectivo

    # Al final del pit: observa el tramo recién recorrido
    def cerrar_parada(self, estacion: int, acople: ResultadoAcople, post: Optional[PoseDock] = None,
                      vuelta: Optional[int] = None, t: Optional[float] = None) -> Parada:
        fin = None if acople.pose_inicial is None else acople.pose_inicial.mapa
        registro = None
        if self._cmd is not None:
            registro = self.estimador.observar(self._salida, fin, self._cmd, t)
            self._tramos.append(TramoObservado(self._salida, fin, self._cmd, t))
        final = post if post is not None else acople.pose_final
        pre, pos = _error(acople.pose_inicial), _error(final)
        esc = self.estimador.escalas
        parada = Parada(len(self._paradas), vuelta, estacion, pre[0], pre[1], pos[0], pos[1], acople.correcciones,
                        acople.exito if post is None else post.en_tolerancia, acople.motivo, esc.cd, esc.ca, registro)
        self._paradas.append(parada)
        self._salida = None if final is None else final.mapa
        self._cmd = None
        return parada

    # Fracción de paradas con error posterior menor que el previo
    def evaluacion(self, excluir_dentro: bool = False) -> EvaluacionParadas:
        pares = [(p.error_pre, p.error_post) for p in self._paradas if p.error_pre is not None and p.error_post is not None]
        return evaluar_reduccion(pares, tolerancia=1.0, excluir_dentro=excluir_dentro)

    # `anexar` añade renglones a un archivo existente
    def exportar_paradas(self, ruta: str, anexar: bool = False) -> None:
        nuevo = not (anexar and os.path.exists(ruta) and os.path.getsize(ruta) > 0)
        with open(ruta, 'a' if anexar else 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=CAMPOS_PARADAS)
            if nuevo:
                w.writeheader()
            for p in self._paradas:
                r = p.registro
                w.writerow({'k': p.k, 'vuelta': p.vuelta, 'estacion': p.estacion, 'err_pos_pre_m': p.err_pos_pre_m,
                            'err_ang_pre_deg': p.err_ang_pre_deg, 'err_pos_post_m': p.err_pos_post_m,
                            'err_ang_post_deg': p.err_ang_post_deg, 'err_norm_pre': p.error_pre,
                            'err_norm_post': p.error_post, 'correcciones': p.correcciones, 'exito': p.exito,
                            'motivo': p.motivo, 'cd': p.cd, 'ca': p.ca, 'uso_cd': None if r is None else r.uso_cd,
                            'uso_ca': None if r is None else r.uso_ca})

    # Lo necesario para repetir la estimación fuera de línea (`leer_tramos`)
    def exportar_tramos(self, ruta: str) -> None:
        with open(ruta, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=CAMPOS_TRAMOS)
            w.writeheader()
            for k, tr in enumerate(self._tramos):
                fila = {'k': k, 't': tr.t, 'v': tr.cmd.v, 'w': tr.cmd.w, 'L_cmd': tr.cmd.L_cmd, 'phi_cmd': tr.cmd.phi_cmd}
                for nombre, p in (('0', tr.inicio), ('1', tr.fin)):
                    fila.update({f'x{nombre}': None if p is None else p.x, f'y{nombre}': None if p is None else p.y,
                                 f'th{nombre}': None if p is None else p.th})
                w.writerow(fila)


# Inverso de `exportar_tramos`
def leer_tramos(ruta: str) -> List[TramoObservado]:
    # Texto a float; None si está vacío
    def num(x: str) -> Optional[float]:
        return float(x) if x not in ('', None) else None

    # Pose (x, y, th) de una fila; None si falta
    def pose(f: dict, n: str) -> Optional[Pose2D]:
        v = [num(f[f'{c}{n}']) for c in ('x', 'y', 'th')]
        return None if any(x is None for x in v) else Pose2D(*v)

    out = []
    with open(ruta, newline='', encoding='utf-8') as f:
        for fila in csv.DictReader(f):
            phi, L, v, w = (float(fila[c]) for c in ('phi_cmd', 'L_cmd', 'v', 'w'))
            if not all(map(math.isfinite, (phi, L, v, w))) or v <= 0:
                raise ValueError(f'fila {fila["k"]}: comando inválido')
            cmd = Comando(phi, L, v, w, abs(phi) / abs(w) if w else 0.0, L / v)
            out.append(TramoObservado(pose(fila, '0'), pose(fila, '1'), cmd, num(fila['t'])))
    return out

