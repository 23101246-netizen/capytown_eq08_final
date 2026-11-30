# Tipos del contrato de la app del equipo y puerto del brazo.

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol, Sequence

Pieza = str  # 'A', 'B' o 'C'
Pose6 = Sequence[float]  # x, y, z en mm; rx, ry, rz en grados (convención de pymycobot)


# Pose del carrito en el dock
@dataclass(frozen=True)
class PoseDock:
    dx: float  # x del carrito en el dock (m)
    dy: float  # y del carrito en el dock (m)
    dth: float  # ángulo del carrito (°)


# Resultado del cambio de pieza
@dataclass(frozen=True)
class ResultadoCambio:
    ok: bool  # cambio correcto
    pieza_dejo: Optional[Pieza] = None  # pieza que queda en la cuna (None si no deja ninguna)
    t_cambio: Optional[float] = None  # segundos que tardó el cambio
    error: Optional[str] = None  # texto del error si falló


# Puerto del brazo (supuesto: aún no publicado)
class BrazoJetCobot(Protocol):

    # Mueve a una pose; True si llegó
    def mover_coords(self, pose: Pose6) -> bool: ...

    # Abre la pinza; True si salió bien
    def abrir_pinza(self) -> bool: ...

    # 'agarrado', 'vacia' (cerró sin pieza) o 'error'
    def cerrar_pinza(self) -> str:
        ...

    # Suelta el torque del brazo
    def soltar_torque(self) -> None: ...


# Interfaz de la estrategia del equipo
class EstrategiaDeCambio(Protocol):
    # Cambia la pieza con la pose medida
    def cambiar(self, pose: PoseDock, pieza_trae: Optional[Pieza]) -> ResultadoCambio: ...

