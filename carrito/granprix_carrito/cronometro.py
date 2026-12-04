# Tiempos de vueltas, sectores y pits calculados desde los eventos de la misión.

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from .eventos_mision import Evento


# Tiempos de una vuelta
@dataclass(frozen=True)
class VueltaTiempo:
    numero: int  # número de vuelta
    t_inicio: float  # inicio (s)
    t_fin: float  # fin (s)
    duracion: float  # duración (s)
    sectores: Tuple[Optional[float], ...]  # tiempo de cada sector (s)
    pits: Tuple[Optional[float], ...]  # tiempo de pit por estación (s)
    valida: bool  # vuelta con sus 4 paradas válidas


# a - b; None si falta alguno
def _resta(a: Optional[float], b: Optional[float]) -> Optional[float]:
    return None if a is None or b is None else a - b


# Calcula los tiempos de cada vuelta desde los eventos
def vueltas_desde_eventos(eventos: Sequence[Evento]) -> List[VueltaTiempo]:
    llegadas: Dict[Tuple[int, int], float] = {}
    pits: Dict[Tuple[int, int], dict] = {}
    cierres: List[Evento] = []
    for e in eventos:
        if e.tipo == 'estado' and e.estado == 'MIDIENDO' and e.vuelta and e.estacion:
            llegadas.setdefault((e.vuelta, e.estacion), e.ts)
        elif e.tipo == 'pit':
            pits[(e.datos.get('vuelta'), e.datos.get('estacion'))] = e.datos
        elif e.tipo == 'vuelta':
            cierres.append(e)
        elif e.tipo == 'orden' and e.datos.get('orden') == 'reiniciar_vuelta':
            for k in [k for k in llegadas if k[0] == e.vuelta]:  # la vuelta empieza de nuevo
                del llegadas[k]
    out = []
    for c in cierres:
        n, t_ini, t_fin = c.datos.get('numero'), c.datos.get('t_inicio'), c.datos.get('t_fin')
        if None in (n, t_ini, t_fin):
            continue
        llegada = [llegadas.get((n, s)) for s in (1, 2, 3, 4)]
        sectores = (_resta(llegada[1], llegada[0]), _resta(llegada[2], llegada[1]), _resta(llegada[3], llegada[2]),
                    _resta(t_fin, llegada[3]))
        por_estacion = [pits.get((n, s)) for s in (1, 2, 3, 4)]
        out.append(VueltaTiempo(n, t_ini, t_fin, t_fin - t_ini, sectores,
                                tuple(p.get('t_pit_s') if p else None for p in por_estacion),
                                all(p is not None and p.get('valido') is True for p in por_estacion)))
    return out


# Última, mejor y delta como en el tablero (delta = última − mejor)
def resumen_vueltas(vueltas: Sequence[VueltaTiempo]) -> dict:
    if not vueltas:
        return {'ultima': None, 'mejor': None, 'delta': None, 'media': None}
    d = [v.duracion for v in vueltas]
    return {'ultima': d[-1], 'mejor': min(d), 'delta': d[-1] - min(d), 'media': sum(d) / len(d)}


# (vuelta, estación de destino, duración) de cada tramo
def tramos_desde_eventos(eventos: Sequence[Evento]) -> List[Tuple[int, int, float]]:
    salida, out = None, []
    for e in eventos:
        if e.tipo == 'estado' and e.estado == 'NAVEGANDO':
            salida = e.ts
        elif e.tipo == 'estado' and e.estado == 'MIDIENDO' and salida is not None:
            out.append((e.vuelta, e.estacion, e.ts - salida))
            salida = None
        elif e.tipo == 'estado' and e.estado == 'FALLA':
            salida = None
    return out

