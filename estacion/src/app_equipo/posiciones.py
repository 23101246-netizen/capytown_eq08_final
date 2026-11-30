# Poses de trabajo de cada rol, enseñadas en el laboratorio.

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from .roles import PIEZAS_POR_BANDEJA, ROLES

Pose6T = Tuple[float, float, float, float, float, float]  # pose del brazo: x, y, z (mm) y rx, ry, rz (°)
CAMPOS_UNICOS = ('cuna_aprox', 'cuna_agarre', 'cuna_dejar', 'pose_libre')  # campos de una sola pose
CAMPOS_BANDEJA = ('almacen_aprox', 'almacen_agarre', 'recepcion_aprox', 'recepcion_dejar')  # campos con una pose por ranura de bandeja


# Poses de trabajo incompletas o inválidas
class ErrorConfiguracion(Exception):
    pass


# Poses de trabajo de un rol
@dataclass(frozen=True)
class PosesRol:
    rol: int  # rol (estación)
    cuna_aprox: Optional[Pose6T] = None  # acercamiento a la cuna
    cuna_agarre: Optional[Pose6T] = None  # agarre en la cuna
    cuna_dejar: Optional[Pose6T] = None  # dejar en la cuna
    pose_libre: Optional[Pose6T] = None  # pose libre al terminar
    almacen_aprox: Optional[Tuple[Pose6T, ...]] = None  # acercamiento al almacén
    almacen_agarre: Optional[Tuple[Pose6T, ...]] = None  # agarre en el almacén
    recepcion_aprox: Optional[Tuple[Pose6T, ...]] = None  # acercamiento a la recepción
    recepcion_dejar: Optional[Tuple[Pose6T, ...]] = None  # dejar en la recepción


# Campos que necesita un rol
def requeridas(rol: int) -> List[str]:
    r = ROLES[rol]
    campos = ['cuna_aprox', 'pose_libre']
    if r.retira:
        campos += ['cuna_agarre', 'recepcion_aprox', 'recepcion_dejar']
    if r.coloca:
        campos += ['cuna_dejar', 'almacen_aprox', 'almacen_agarre']
    return campos


# Valida una pose de 6 números
def _pose(valor: object, nombre: str) -> Pose6T:
    if not isinstance(valor, (list, tuple)) or len(valor) != 6:
        raise ErrorConfiguracion(f'{nombre}: se esperaban 6 valores [x, y, z, rx, ry, rz]')
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in valor):
        raise ErrorConfiguracion(f'{nombre}: valores no numéricos o no finitos')
    x, y, z = valor[0], valor[1], valor[2]
    if max(abs(x), abs(y), abs(z)) < 2.0:
        raise ErrorConfiguracion(f'{nombre}: x, y, z parecen estar en METROS; la API usa milímetros')
    if max(abs(x), abs(y), abs(z)) > 600.0:
        raise ErrorConfiguracion(f'{nombre}: |x|, |y| o |z| > 600 mm, fuera del alcance del JetCobot')
    return tuple(float(v) for v in valor)


# Crea las poses desde un diccionario
def desde_dict(datos: Dict[str, object]) -> PosesRol:
    rol = datos.get('rol')
    if rol not in ROLES:
        raise ErrorConfiguracion(f'rol debe ser uno de {sorted(ROLES)}')
    poses = datos.get('poses')
    if not isinstance(poses, dict):
        raise ErrorConfiguracion("falta el objeto 'poses'")
    faltan = [c for c in requeridas(rol) if poses.get(c) is None]
    if faltan:
        raise ErrorConfiguracion(f'rol {rol}: faltan poses por enseñar: {", ".join(faltan)}')
    campos: Dict[str, object] = {'rol': rol}
    for c in CAMPOS_UNICOS:
        if poses.get(c) is not None:
            campos[c] = _pose(poses[c], c)
    for c in CAMPOS_BANDEJA:
        if poses.get(c) is not None:
            lista = poses[c]
            if not isinstance(lista, (list, tuple)) or len(lista) != PIEZAS_POR_BANDEJA:
                raise ErrorConfiguracion(f'{c}: se esperaban {PIEZAS_POR_BANDEJA} poses (una por pieza)')
            campos[c] = tuple(_pose(p, f'{c}[{i}]') for i, p in enumerate(lista))
    return PosesRol(**campos)


# Lee las poses de un archivo .json
def cargar(ruta: str) -> PosesRol:
    if ruta.lower().endswith('.json'):
        try:
            with open(ruta, encoding='utf-8') as f:
                return desde_dict(json.load(f))
        except (OSError, ValueError) as e:
            raise ErrorConfiguracion(f'no se pudo leer {ruta}: {e}') from e
    from comun import yaml_estricto as ye
    try:
        datos = ye.cargar_mapeo(ruta)
    except ye.ErrorYaml as e:
        raise ErrorConfiguracion(str(e)) from e
    return desde_dict(datos)

