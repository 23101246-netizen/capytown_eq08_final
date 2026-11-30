# Los cuatro roles de la estación.

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional

from .puerto import Pieza


# Qué retira y qué coloca una estación
@dataclass(frozen=True)
class Rol:
    estacion: int  # estación
    retira: Optional[Pieza]  # pieza que trae el carrito y hay que retirar de la cuna
    coloca: Optional[Pieza]  # pieza que hay que dejar en la cuna


ROLES: Dict[int, Rol] = {  # roles por estación
    1: Rol(1, None, 'A'),  # E1 carga A
    2: Rol(2, 'A', 'B'),  # E2 retira A y coloca B
    3: Rol(3, 'B', 'C'),  # E3 retira B y coloca C
    4: Rol(4, 'C', None),  # E4 descarga C
}
PIEZAS_POR_BANDEJA = 4  # piezas por bandeja

