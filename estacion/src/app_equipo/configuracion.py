# Carga y validación de `estacion/config/estacion.yaml`.

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict

from comun import yaml_estricto as ye
from geometria_dock.transformaciones import Pose2D, desde_grados

from .compensacion_pose import GeometriaEstacion
from .posiciones import ErrorConfiguracion

VERSION = 1  # versión del formato
TOL_POS_MAX_M, TOL_ANG_MAX_DEG, TIEMPO_MAX_RETO_S = 0.04, 6.0, 10.0  # límites del reto: 4 cm, 6° y 10 s


# Configuración de la estación
@dataclass(frozen=True)
class ConfigEstacion:
    tol_pos_m: float  # tolerancia de posición (m)
    tol_ang_deg: float  # tolerancia angular (°)
    tiempo_max_s: float  # tiempo máximo del cambio (s)
    geometria: GeometriaEstacion  # geometría de la estación
    reusar_pinza_abierta: bool = False  # omite la primera apertura si el cambio anterior terminó bien
    atajo_tras_recepcion: bool = False  # tras soltar en la recepción va directo a la pose siguiente

    # Argumentos de la estrategia: geometría, tolerancias, tiempo y atajos
    def argumentos_estrategia(self) -> Dict[str, Any]:
        return {'geo': self.geometria, 'tol_pos_m': self.tol_pos_m, 'tol_ang_deg': self.tol_ang_deg,
                'tiempo_max_s': self.tiempo_max_s, 'reusar_pinza_abierta': self.reusar_pinza_abierta,
                'atajo_tras_recepcion': self.atajo_tras_recepcion}


# Lee una pose (x_m, y_m, th_deg) del YAML
def _pose2d(d: Dict[str, Any], clave: str) -> Pose2D:
    donde = f'geometria.{clave}'
    s = ye.seccion(d, clave, 'geometria')
    ye.exigir_claves(s, donde, ('x_m', 'y_m', 'th_deg'))
    return desde_grados(ye.numero(s, 'x_m', donde, -1.0, 1.0), ye.numero(s, 'y_m', donde, -1.0, 1.0),
                        ye.numero(s, 'th_deg', donde, -360.0, 360.0))


# Lee y valida estacion.yaml
def cargar_estacion(ruta: str) -> ConfigEstacion:
    try:
        d = ye.cargar_mapeo(ruta)
        ye.exigir_claves(d, 'estacion', ('version', 'estrategia', 'geometria'))
        if d['version'] != VERSION or isinstance(d['version'], bool):
            raise ye.ErrorYaml('estacion: versión desconocida')
        est = ye.seccion(d, 'estrategia', 'estacion')
        atajos = ('reusar_pinza_abierta', 'atajo_tras_recepcion')  # opcionales: si faltan, apagados
        ye.exigir_claves(est, 'estrategia', ('tol_pos_m', 'tol_ang_deg', 'tiempo_max_s'), atajos)
        tol_pos = ye.numero(est, 'tol_pos_m', 'estrategia', 0, TOL_POS_MAX_M, exclusivo_min=True)
        tol_ang = ye.numero(est, 'tol_ang_deg', 'estrategia', 0, TOL_ANG_MAX_DEG, exclusivo_min=True)
        tmax = ye.numero(est, 'tiempo_max_s', 'estrategia', 0, TIEMPO_MAX_RETO_S, exclusivo_min=True)
        reusar, atajo = (ye.booleano(est, k, 'estrategia') if k in est else False for k in atajos)

        geo = ye.seccion(d, 'geometria', 'estacion')
        ye.exigir_claves(geo, 'geometria', ('cuna_en_robot', 'brazo_en_dock', 'alcance_min_m', 'alcance_max_m'))
        a_min = ye.numero(geo, 'alcance_min_m', 'geometria', 0, 0.5, exclusivo_min=True)
        a_max = ye.numero(geo, 'alcance_max_m', 'geometria', 0, 0.5, exclusivo_min=True)
        if a_max <= a_min:
            raise ye.ErrorYaml('geometria: alcance_max_m debe ser mayor que alcance_min_m')
        g = GeometriaEstacion(cuna_en_robot=_pose2d(geo, 'cuna_en_robot'), brazo_en_dock=_pose2d(geo, 'brazo_en_dock'),
                              alcance_min_m=a_min, alcance_max_m=a_max)
        return ConfigEstacion(tol_pos, tol_ang, tmax, g, reusar, atajo)
    except ye.ErrorYaml as e:
        raise ErrorConfiguracion(str(e)) from e

