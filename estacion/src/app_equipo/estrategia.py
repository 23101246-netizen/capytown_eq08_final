# Estrategia de cambio de pieza: un solo programa, el rol es un parámetro.

from __future__ import annotations

import math
import time
from typing import Callable, Dict, List, Optional, Tuple

from .compensacion_pose import GeometriaEstacion, compensar
from .posiciones import PosesRol
from .puerto import BrazoJetCobot, Pieza, Pose6, PoseDock, ResultadoCambio
from .roles import PIEZAS_POR_BANDEJA, ROLES

Paso = Tuple[str, Callable[[], Optional[str]]]  # un paso: nombre y acción
PREFIJOS_PINZA = ('abrir_pinza', 'cerrar_pinza')  # pasos que mueven la pinza; el resto mueve el brazo


# Nombres de los pasos de un rol, en orden
#  pinza_abierta: la pinza ya está abierta al empezar (se omite la primera apertura)
#  atajo_tras_recepcion: tras soltar en la recepción no se vuelve a subir; va directo a la pose siguiente
def secuencia(rol: int, *, pinza_abierta: bool = False, atajo_tras_recepcion: bool = False) -> List[str]:
    if rol not in ROLES:
        raise ValueError(f'rol debe ser uno de {sorted(ROLES)}')
    r = ROLES[rol]
    pasos: List[str] = []
    if r.retira:
        pasos += [] if pinza_abierta else ['abrir_pinza']
        pasos += ['cuna_aprox', 'cuna_agarre', 'cerrar_pinza_cuna', 'cuna_subir',
                  'recepcion_aprox', 'recepcion_dejar', 'abrir_pinza_recepcion']
        pasos += [] if atajo_tras_recepcion else ['recepcion_subir']
    if r.coloca:
        # Tras soltar en la recepción la pinza ya quedó abierta: solo se abre si no hubo retiro
        pasos += [] if (r.retira or pinza_abierta) else ['abrir_pinza_almacen']
        pasos += ['almacen_aprox', 'almacen_agarre', 'cerrar_pinza_almacen', 'almacen_subir',
                  'cuna_aprox_colocar', 'cuna_dejar', 'abrir_pinza_cuna', 'cuna_subir_colocar']
    pasos.append('pose_libre')  # el carrito no debe salir con el brazo sobre su trayectoria
    return pasos


# Cuántos movimientos del brazo y cuántos de la pinza hay en una secuencia
def contar(pasos: List[str]) -> Tuple[int, int]:
    n_pinza = sum(1 for n in pasos if n.startswith(PREFIJOS_PINZA))
    return len(pasos) - n_pinza, n_pinza


# Estrategia de cambio de pieza de un rol (un solo programa)
class EstrategiaCambio:
    # Fija rol, brazo, poses y tolerancias
    def __init__(self, rol: int, brazo: BrazoJetCobot, poses: Optional[PosesRol],
                 geo: GeometriaEstacion = GeometriaEstacion(), *, tol_pos_m: float = 0.04,
                 tol_ang_deg: float = 6.0, tiempo_max_s: float = 8.0,
                 reusar_pinza_abierta: bool = False, atajo_tras_recepcion: bool = False,
                 reloj: Callable[[], float] = time.monotonic) -> None:
        if rol not in ROLES:
            raise ValueError(f'rol debe ser uno de {sorted(ROLES)}')
        self._num_rol = rol
        self._rol, self._brazo, self._poses, self._geo = ROLES[rol], brazo, poses, geo
        self._tol_pos, self._tol_ang, self._tmax, self._reloj = tol_pos_m, tol_ang_deg, tiempo_max_s, reloj
        self._reusar_pinza, self._atajo = reusar_pinza_abierta, atajo_tras_recepcion
        self._indice = 0  # siguiente ranura de bandeja (0 a 3)
        # Todo cambio exitoso termina con la pinza abierta. Solo se confía en eso si el cambio anterior
        # salió bien en este mismo proceso; tras un fallo, una excepción o una reanudación se vuelve a abrir.
        self._pinza_abierta = False

    # Pasos que hará el próximo cambio, sin mover nada (sirve para planear y medir)
    def pasos_previstos(self) -> List[str]:
        return secuencia(self._num_rol, pinza_abierta=self._reusar_pinza and self._pinza_abierta,
                         atajo_tras_recepcion=self._atajo)

    # Ranura de bandeja en uso
    @property
    def indice(self) -> int:
        return self._indice

    # Fija la ranura de bandeja al reanudar
    def fijar_indice(self, indice: int) -> None:
        if not 0 <= indice <= PIEZAS_POR_BANDEJA:
            raise ValueError('índice fuera de la bandeja')
        self._indice = indice
        self._pinza_abierta = False  # al reanudar no se sabe cómo quedó la pinza

    # Motivo de rechazo si la pose o la pieza no sirven; None si sirven
    def _validar(self, pose: PoseDock, pieza_trae: Optional[Pieza]) -> Optional[str]:
        if self._poses is None or self._poses.rol != self._rol.estacion:
            return 'NO_CONFIGURADO'
        if not all(math.isfinite(v) for v in (pose.dx, pose.dy, pose.dth)):
            return 'POSE_NO_FINITA'
        if math.hypot(pose.dx, pose.dy) > self._tol_pos or abs(pose.dth) > self._tol_ang:
            return 'FUERA_DE_TOLERANCIA'
        if pieza_trae != self._rol.retira:
            return 'PIEZA_INESPERADA'
        if self._indice >= PIEZAS_POR_BANDEJA:
            return 'BANDEJA_AGOTADA'
        if not compensar(pose, self._geo).alcanzable:
            return 'FUERA_DE_ALCANCE'
        return None

    # Mueve el brazo; devuelve un error o None
    def _mover(self, pose: Pose6) -> Optional[str]:
        return None if self._brazo.mover_coords(pose) else 'MOVIMIENTO_FALLIDO'

    # Abre la pinza; devuelve un error o None
    def _abrir(self) -> Optional[str]:
        return None if self._brazo.abrir_pinza() else 'PINZA_NO_ABRIO'

    # Cierra la pinza y valida que tomó la pieza
    def _cerrar(self) -> Optional[str]:
        r = self._brazo.cerrar_pinza()
        return None if r == 'agarrado' else ('AGARRE_EN_VACIO' if r == 'vacia' else 'PINZA_ERROR')

    # Pasos del rol con la pose medida
    def _plan(self, pose: PoseDock) -> List[Paso]:
        p, i = self._poses, self._indice
        assert p is not None
        dx_mm, dy_mm = (v * 1000.0 for v in compensar(pose, self._geo).delta_en_brazo)

        # Compensa una pose de la cuna con el desplazamiento medido
        def cuna(base: Pose6) -> Pose6:
            return (base[0] + dx_mm, base[1] + dy_mm, base[2], base[3], base[4], base[5])

        acciones: Dict[str, Callable[[], Optional[str]]] = {
            'abrir_pinza': self._abrir,
            'cuna_aprox': lambda: self._mover(cuna(p.cuna_aprox)),
            'cuna_agarre': lambda: self._mover(cuna(p.cuna_agarre)),
            'cerrar_pinza_cuna': self._cerrar,
            'cuna_subir': lambda: self._mover(cuna(p.cuna_aprox)),
            'recepcion_aprox': lambda: self._mover(p.recepcion_aprox[i]),
            'recepcion_dejar': lambda: self._mover(p.recepcion_dejar[i]),
            'abrir_pinza_recepcion': self._abrir,
            'recepcion_subir': lambda: self._mover(p.recepcion_aprox[i]),
            'abrir_pinza_almacen': self._abrir,
            'almacen_aprox': lambda: self._mover(p.almacen_aprox[i]),
            'almacen_agarre': lambda: self._mover(p.almacen_agarre[i]),
            'cerrar_pinza_almacen': self._cerrar,
            'almacen_subir': lambda: self._mover(p.almacen_aprox[i]),
            'cuna_aprox_colocar': lambda: self._mover(cuna(p.cuna_aprox)),
            'cuna_dejar': lambda: self._mover(cuna(p.cuna_dejar)),
            'abrir_pinza_cuna': self._abrir,
            'cuna_subir_colocar': lambda: self._mover(cuna(p.cuna_aprox)),
            'pose_libre': lambda: self._mover(p.pose_libre),
        }
        return [(n, acciones[n]) for n in self.pasos_previstos()]

    # Ejecuta el cambio de pieza y devuelve el resultado
    def cambiar(self, pose: PoseDock, pieza_trae: Optional[Pieza]) -> ResultadoCambio:
        t0 = self._reloj()

        # Arma el ResultadoCambio
        def fin(ok: bool, error: Optional[str] = None) -> ResultadoCambio:
            return ResultadoCambio(ok, self._rol.coloca if ok else None, self._reloj() - t0, error)

        try:
            error = self._validar(pose, pieza_trae)
            if error:
                return fin(False, error)
            plan = self._plan(pose)
            self._pinza_abierta = False  # desde que se mueve algo, el estado de la pinza es desconocido
            for nombre, accion in plan:
                if self._reloj() - t0 > self._tmax:
                    return fin(False, f'TIEMPO_EXCEDIDO antes de {nombre}')
                fallo = accion()
                if fallo:
                    return fin(False, f'{fallo} en {nombre}')
        except Exception as e:  # el supervisor congela el brazo; aquí solo se informa
            self._pinza_abierta = False
            return fin(False, f'EXCEPCION {type(e).__name__}: {e}')
        self._indice += 1
        self._pinza_abierta = True  # todas las secuencias terminan abriendo la pinza
        return fin(True)

