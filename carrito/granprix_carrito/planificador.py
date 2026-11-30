# Planificador matemático del carrito (sección 1.2 de la división; 1.4 para el acople).

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from geometria_dock.transformaciones import Pose2D, wrap

from .docks import ORDEN, Dock, siguiente

V_REF, W_REF = 0.10, 0.50  # referencia de RC-1 / HTML
V_MAX, W_MAX = 0.20, 0.80  # límites del reto
TOL_POS_M, TOL_ANG_DEG = 0.04, 6.0  # tolerancia del reto: 4 cm y 6°
EPS_DIST = 1e-9  # distancia que se considera cero (m)

LIMITES_ESCALA = (0.5, 1.5)  # Protecciones provisionales del estimador
PASO_MAX_ESCALA = 0.05  # cambio máximo de escala por actualización
MIN_L_ESTIMAR_M = 0.10  # tramo mínimo para estimar cd (m)
MIN_PHI_ESTIMAR = math.radians(20.0)  # giro mínimo para estimar ca (rad)
MAX_PHI_ESTIMAR = math.radians(150.0)  # cerca de ±pi el ángulo medido es ambiguo


# True si todos son finitos
def _finitos(*v: float) -> bool:
    return all(isinstance(x, (int, float)) and math.isfinite(x) for x in v)


# Escalas real/comandado: cd (distancia) y ca (giro)
@dataclass(frozen=True)
class Escalas:
    cd: float = 1.0  # escala de distancia
    ca: float = 1.0  # escala de giro

    # Valida que sean finitas y positivas
    def __post_init__(self) -> None:
        if not _finitos(self.cd, self.ca) or self.cd <= 0 or self.ca <= 0:
            raise ValueError('las escalas deben ser positivas y finitas')


# Giro y avance deseados
@dataclass(frozen=True)
class Tramo:
    phi: float  # giro geométrico, rad (+ antihorario)
    L: float  # distancia, m


# Comando compensado con sus duraciones
@dataclass(frozen=True)
class Comando:
    phi_cmd: float  # giro comandado (rad)
    L_cmd: float  # distancia comandada (m)
    v: float  # velocidad lineal (m/s)
    w: float  # con signo: el de phi_cmd
    t_giro: float  # duración del giro (s)
    t_avance: float  # duración del avance (s)

    # Duración total del comando (s)
    @property
    def t_total(self) -> float:
        return self.t_giro + self.t_avance


# Giro y distancia desde la pose creída hasta el destino
def planificar_tramo(pose: Pose2D, destino: Tuple[float, float]) -> Tramo:
    if not _finitos(*destino):
        raise ValueError('destino no finito')
    dx, dy = destino[0] - pose.x, destino[1] - pose.y
    L = math.hypot(dx, dy)
    phi = wrap(math.atan2(dy, dx) - pose.th) if L > EPS_DIST else 0.0
    return Tramo(phi, L)


# Comando compensado y sus duraciones
def comandar(tramo: Tramo, escalas: Escalas = Escalas(), v: float = V_REF, w: float = W_REF,
             v_max: float = V_MAX, w_max: float = W_MAX) -> Comando:
    if not _finitos(v, w) or not 0 < v <= v_max:
        raise ValueError(f'v debe estar en (0, {v_max}] m/s')
    if not 0 < w <= w_max:
        raise ValueError(f'w debe estar en (0, {w_max}] rad/s')
    phi_cmd, L_cmd = tramo.phi / escalas.ca, tramo.L / escalas.cd
    return Comando(phi_cmd, L_cmd, v, math.copysign(w, phi_cmd) if phi_cmd else 0.0,
                   abs(phi_cmd) / w, L_cmd / v)


# Pose a la que llegaría el carrito si ejecutara el tramo sin errores
def pose_prevista(pose: Pose2D, tramo: Tramo) -> Pose2D:
    th = wrap(pose.th + tramo.phi)
    return Pose2D(pose.x + tramo.L * math.cos(th), pose.y + tramo.L * math.sin(th), th)


# (distancia, giro con signo) entre dos poses medidas
def medir_tramo(inicio: Pose2D, fin: Pose2D) -> Tuple[float, float]:
    return math.hypot(fin.x - inicio.x, fin.y - inicio.y), wrap(fin.th - inicio.th)


# Escalas nuevas y cuáles se actualizaron
@dataclass(frozen=True)
class ResultadoEscalas:
    escalas: Escalas  # escalas actualizadas
    uso_cd: bool  # si se actualizó cd
    uso_ca: bool  # si se actualizó ca
    motivo_cd: Optional[str] = None  # motivo si no se usó cd
    motivo_ca: Optional[str] = None  # motivo si no se usó ca


# Un paso del filtro exponencial, acotado
def _paso(actual: float, ratio: float, alpha: float, proteger: bool) -> float:
    nuevo = actual + alpha * (ratio - actual)
    if proteger:
        nuevo = actual + max(-PASO_MAX_ESCALA, min(PASO_MAX_ESCALA, nuevo - actual))
        nuevo = max(LIMITES_ESCALA[0], min(LIMITES_ESCALA[1], nuevo))
    return nuevo


# Filtro exponencial de las escalas con lo medido en el tramo anterior
def actualizar_escalas(esc: Escalas, cmd: Comando, dist_medida: float, giro_medido: float,
                       alpha: float = 0.35, *, proteger: bool = True) -> ResultadoEscalas:
    if not _finitos(dist_medida, giro_medido, alpha) or not 0 < alpha <= 1:
        raise ValueError('datos inválidos para actualizar las escalas')
    cd, ca, uso_cd, uso_ca, m_cd, m_ca = esc.cd, esc.ca, False, False, None, None

    if cmd.L_cmd == 0:
        m_cd = 'sin_distancia_comandada'
    elif proteger and cmd.L_cmd < MIN_L_ESTIMAR_M:
        m_cd = 'distancia_comandada_pequena'
    else:
        ratio = dist_medida / cmd.L_cmd
        if proteger and not LIMITES_ESCALA[0] <= ratio <= LIMITES_ESCALA[1]:
            m_cd = 'razon_fuera_de_limites'
        else:
            cd, uso_cd = _paso(cd, ratio, alpha, proteger), True

    if cmd.phi_cmd == 0:
        m_ca = 'sin_giro_comandado'
    elif proteger and not MIN_PHI_ESTIMAR <= abs(cmd.phi_cmd) <= MAX_PHI_ESTIMAR:
        m_ca = 'giro_comandado_fuera_de_rango'
    else:
        ratio = giro_medido / cmd.phi_cmd
        if proteger and not LIMITES_ESCALA[0] <= ratio <= LIMITES_ESCALA[1]:
            m_ca = 'razon_fuera_de_limites'
        else:
            ca, uso_ca = _paso(ca, ratio, alpha, proteger), True
    return ResultadoEscalas(Escalas(cd, ca), uso_cd, uso_ca, m_cd, m_ca)


# Los 4 comandos de una vuelta con llegadas ideales
def planificar_vuelta(docks: Dict[int, Dock], escalas: Escalas = Escalas(), v: float = V_REF,
                      w: float = W_REF) -> List[Comando]:
    pose, out, est = docks[1].pose, [], 1
    for _ in ORDEN:
        destino = docks[siguiente(est)]
        tramo = planificar_tramo(pose, (destino.x, destino.y))
        out.append(comandar(tramo, escalas, v, w))
        pose, est = pose_prevista(pose, tramo), siguiente(est)
    return out


# Tiempo ideal de una vuelta
def tiempo_vuelta(comandos: List[Comando], t_pit: float) -> float:
    return sum(c.t_total for c in comandos) + t_pit * len(comandos)


# Un giro o un avance del acople
@dataclass(frozen=True)
class Primitiva:
    tipo: str  # 'giro' (rad) o 'avance' (m; negativo = reversa)
    valor: float  # giro (rad) o avance (m)


# Error (posición m, ángulo °) en el dock
def error_acople(dx: float, dy: float, dth_deg: float) -> Tuple[float, float]:
    return math.hypot(dx, dy), abs(math.degrees(wrap(math.radians(dth_deg))))


# Ambas condiciones a la vez: posición <= 4 cm y ángulo <= 6°
def acople_valido(dx: float, dy: float, dth_deg: float, tol_pos: float = TOL_POS_M,
                  tol_ang_deg: float = TOL_ANG_DEG) -> bool:
    pos, ang = error_acople(dx, dy, dth_deg)
    eps = 1e-9  # los bordes (4 cm, 6°) son válidos; evita el ruido de punto flotante
    return pos <= tol_pos + eps and ang <= tol_ang_deg + eps


# Corrección con giros y avances
def planificar_acople(dx: float, dy: float, dth_deg: float, *, permitir_reversa: bool = False,
                      min_dist: float = 0.01, min_giro: float = math.radians(0.5)) -> List[Primitiva]:
    if not _finitos(dx, dy, dth_deg):
        raise ValueError('pose no finita')
    th, dist = math.radians(dth_deg), math.hypot(dx, dy)
    prims: List[Primitiva] = []
    if dist < min_dist:
        phi = wrap(-th)
        return [Primitiva('giro', phi)] if abs(phi) >= min_giro else []
    rumbo = math.atan2(-dy, -dx)
    opciones = [(wrap(rumbo - th), dist, rumbo)]
    if permitir_reversa:
        opciones.append((wrap(rumbo + math.pi - th), -dist, rumbo + math.pi))

    # Costo de una opción de acople (menor es mejor)
    def costo(o: Tuple[float, float, float]) -> float:
        phi1, avance, rumbo_final = o
        return (abs(phi1) + abs(wrap(-rumbo_final))) / W_REF + abs(avance) / V_REF

    phi1, avance, _ = min(opciones, key=costo)
    aplicado = 0.0
    if abs(phi1) >= min_giro:
        prims.append(Primitiva('giro', phi1))
        aplicado = phi1
    prims.append(Primitiva('avance', avance))
    phi2 = wrap(-(th + aplicado))  # rumbo tras el avance = rumbo inicial + giro aplicado; objetivo: 0
    return prims + ([Primitiva('giro', phi2)] if abs(phi2) >= min_giro else [])


# Resultado ideal (sin ruido) de ejecutar las primitivas
def aplicar_primitivas(pose: Pose2D, prims: List[Primitiva]) -> Pose2D:
    x, y, th = pose.x, pose.y, pose.th
    for p in prims:
        if p.tipo == 'giro':
            th = wrap(th + p.valor)
        elif p.tipo == 'avance':
            x, y = x + p.valor * math.cos(th), y + p.valor * math.sin(th)
        else:
            raise ValueError(f'primitiva desconocida: {p.tipo}')
    return Pose2D(x, y, th)

