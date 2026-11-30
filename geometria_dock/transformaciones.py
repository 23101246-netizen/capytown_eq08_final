# Transformaciones rígidas 2D. Unidades SI: metros y radianes.

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple


# Normaliza un ángulo a [-pi, pi]
def wrap(a: float) -> float:
    if not math.isfinite(a):
        raise ValueError('ángulo no finito')
    return math.atan2(math.sin(a), math.cos(a))


# Pose 2D: x, y (m) y th (rad)
@dataclass(frozen=True)
class Pose2D:
    x: float  # x (m)
    y: float  # y (m)
    th: float  # rumbo (rad)

    # Valida que sean finitos
    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.x, self.y, self.th)):
            raise ValueError('pose no finita')


# T_A_C = T_A_B ∘ T_B_C, con a = T_A_B y b = T_B_C
def componer(a: Pose2D, b: Pose2D) -> Pose2D:
    c, s = math.cos(a.th), math.sin(a.th)
    return Pose2D(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.th + b.th))


# T_B_A a partir de T_A_B
def invertir(a: Pose2D) -> Pose2D:
    c, s = math.cos(a.th), math.sin(a.th)
    return Pose2D(-c * a.x - s * a.y, s * a.x - c * a.y, wrap(-a.th))


# Expresa en A un punto dado en B (a = T_A_B)
def aplicar(a: Pose2D, punto: Tuple[float, float]) -> Tuple[float, float]:
    c, s = math.cos(a.th), math.sin(a.th)
    return (a.x + c * punto[0] - s * punto[1], a.y + s * punto[0] + c * punto[1])


# Construye una pose con el ángulo en grados
def desde_grados(x: float, y: float, th_deg: float) -> Pose2D:
    return Pose2D(x, y, math.radians(th_deg))

