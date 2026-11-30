# Brazo simulado para probar la estrategia sin hardware ni broker.

from __future__ import annotations

from typing import List, Optional, Tuple

from .puerto import Pose6


# Reloj manual para las pruebas
class RelojFalso:
    # Empieza en 0 s
    def __init__(self) -> None:
        self.t = 0.0

    # Hora actual
    def __call__(self) -> float:
        return self.t

    # Avanza el reloj s segundos
    def avanzar(self, s: float) -> None:
        self.t += s


# Brazo simulado que registra las llamadas y avanza un reloj falso
class BrazoSimulado:
    # Fija el reloj y la duración de cada movimiento
    def __init__(self, reloj: Optional[RelojFalso] = None, dur_mover: float = 1.0, dur_pinza: float = 0.4,
                 agarre: str = 'agarrado', fallar_en: Optional[int] = None, lanzar_en: Optional[int] = None) -> None:
        self.reloj = reloj or RelojFalso()
        self.dur_mover, self.dur_pinza, self.agarre = dur_mover, dur_pinza, agarre
        self.fallar_en, self.lanzar_en = fallar_en, lanzar_en
        self.llamadas: List[Tuple[str, tuple]] = []

    # Registra una llamada, avanza el reloj y devuelve si salió bien
    def _llamada(self, nombre: str, args: tuple, duracion: float) -> bool:
        n = len(self.llamadas)
        self.llamadas.append((nombre, args))
        if self.lanzar_en == n:
            raise RuntimeError('fallo simulado del brazo')
        self.reloj.avanzar(duracion)
        return self.fallar_en != n

    # Mueve el brazo a una pose
    def mover_coords(self, pose: Pose6) -> bool:
        return self._llamada('mover_coords', tuple(pose), self.dur_mover)

    # Abre la pinza
    def abrir_pinza(self) -> bool:
        return self._llamada('abrir_pinza', (), self.dur_pinza)

    # Cierra la pinza y devuelve su estado
    def cerrar_pinza(self) -> str:
        ok = self._llamada('cerrar_pinza', (), self.dur_pinza)
        return self.agarre if ok else 'error'

    # Suelta el torque
    def soltar_torque(self) -> None:
        self._llamada('soltar_torque', (), 0.0)

    # Nombres de las llamadas hechas
    def nombres(self) -> List[str]:
        return [n for n, _ in self.llamadas]

