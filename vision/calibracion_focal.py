# Calibración de la focal de la cámara con un AprilTag y distancias medidas con regla.

from __future__ import annotations

import datetime
import math
import os
import tempfile
from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence, Tuple

from comun import yaml_estricto as ye

VERSION = 1  # versión del formato
MIN_DISTANCIAS = 3  # mínimo de distancias
MIN_RANGO_ERROR_CM = 8.0  # rango mínimo de distancias; con menos no se puede ajustar
MIN_RANGO_AVISO_CM = 15.0  # rango mínimo entre distancias (cm)
RMS_AVISO_CM = 0.3  # error rms que da aviso (cm)
RMS_FALLO_CM = 1.0  # error rms que impide guardar la calibración (cm)
OFFSET_AVISO_CM = 5.0  # offset que da aviso (cm)
FOV_PLAUSIBLE_DEG = (40.0, 120.0)  # campo de visión plausible (°)


# Calibración inválida
class ErrorCalibracion(ValueError):
    pass


# Focal (px) desde el campo de visión horizontal
def focal_desde_fov(ancho: int, fov_h_deg: float) -> float:
    if not 0 < fov_h_deg < 180:
        raise ValueError('fov_h debe estar entre 0 y 180 grados')
    return (ancho / 2) / math.tan(math.radians(fov_h_deg) / 2)


# Campo de visión horizontal (°) desde la focal
def fov_desde_focal(ancho: int, f_px: float) -> float:
    return math.degrees(2 * math.atan((ancho / 2) / f_px))


# Mínimos cuadrados y = k*x + b
def regresion(x: Sequence[float], y: Sequence[float]) -> Tuple[float, float, float]:
    n = len(x)
    mx, my = sum(x) / n, sum(y) / n
    sxx = sum((a - mx) ** 2 for a in x)
    if sxx <= 0:
        raise ErrorCalibracion('todas las distancias son iguales: hacen falta distancias distintas')
    k = sum((a - mx) * (b - my) for a, b in zip(x, y)) / sxx
    b = my - k * mx
    rms = math.sqrt(sum((yy - (k * xx + b)) ** 2 for xx, yy in zip(x, y)) / n)
    return k, b, rms


# Resultado del ajuste de la focal
@dataclass(frozen=True)
class Ajuste:
    f_px: float  # focal ajustada (px)
    offset_cm: float  # z_real = z_regla + offset
    rms_cm: float  # error rms (cm)
    iteraciones: int  # iteraciones
    residuos_cm: Tuple[float, ...]  # residuos por distancia (cm)
    advertencias: Tuple[str, ...]  # avisos


# Ajusta la focal para que la z medida coincida con la regla
def ajustar_focal(distancias_cm: Sequence[float], z_estimada_cm: Callable[[float], Sequence[float]],
                  f_inicial_px: float, ancho_px: int, max_iter: int = 10, tol: float = 1e-3) -> Ajuste:
    d = [float(v) for v in distancias_cm]
    if len(d) < MIN_DISTANCIAS:
        raise ErrorCalibracion(f'hacen falta al menos {MIN_DISTANCIAS} distancias distintas (hay {len(d)})')
    if not all(math.isfinite(v) and v > 0 for v in d):
        raise ErrorCalibracion('las distancias deben ser positivas y finitas')
    if not math.isfinite(f_inicial_px) or f_inicial_px <= 0:
        raise ErrorCalibracion('la focal inicial debe ser positiva')
    rango = max(d) - min(d)
    if rango < MIN_RANGO_ERROR_CM:
        raise ErrorCalibracion(f'las distancias cubren solo {rango:.1f} cm: se necesitan al menos '
                               f'{MIN_RANGO_ERROR_CM:g} cm de separación (mejor {MIN_RANGO_AVISO_CM:g} o más)')
    f, it = f_inicial_px, 0
    for it in range(1, max_iter + 1):
        z = [float(v) for v in z_estimada_cm(f)]
        if len(z) != len(d) or not all(math.isfinite(v) and v > 0 for v in z):
            raise ErrorCalibracion('la medición de z dio valores no válidos')
        k, b, _ = regresion(d, z)
        if k <= 0:
            raise ErrorCalibracion('la z medida no crece con la distancia de la regla: revisar las mediciones')
        f_nueva = f / k
        if abs(k - 1.0) < tol:
            break
        f = f_nueva
    else:
        raise ErrorCalibracion('el ajuste no convergió: las mediciones no son coherentes con una cámara pin-hole')
    offset = b / k  # z, k y b son los de la focal final (k ≈ 1): no se vuelve a medir
    res = tuple(zz - (dd + offset) for dd, zz in zip(d, z))
    rms = math.sqrt(sum(r * r for r in res) / len(res))
    adv: List[str] = []
    if rms > RMS_FALLO_CM:
        raise ErrorCalibracion(f'el ajuste deja un error de {rms:.2f} cm (máximo admitido {RMS_FALLO_CM:g}): '
                               'el tag o la regla se movieron, o la cámara se desenfocó. Repetir las capturas')
    if rms > RMS_AVISO_CM:
        adv.append(f'error del ajuste {rms:.2f} cm (> {RMS_AVISO_CM:g}): revisar las mediciones con regla')
    if rango < MIN_RANGO_AVISO_CM:
        adv.append(f'rango de distancias {rango:.1f} cm (< {MIN_RANGO_AVISO_CM:g}): el offset queda poco determinado')
    if abs(offset) > OFFSET_AVISO_CM:
        adv.append(f'offset {offset:+.1f} cm: el centro óptico no suele estar a más de {OFFSET_AVISO_CM:g} cm del frente de la lente')
    fov = fov_desde_focal(ancho_px, f)
    if not FOV_PLAUSIBLE_DEG[0] <= fov <= FOV_PLAUSIBLE_DEG[1]:
        adv.append(f'campo de visión resultante {fov:.0f}° fuera de lo habitual ({FOV_PLAUSIBLE_DEG[0]:g}-{FOV_PLAUSIBLE_DEG[1]:g}°): '
                   'revisar el tamaño del tag dado')
    return Ajuste(f, offset, rms, it, res, tuple(adv))


METODOS = ('regla', 'damero')
CLAVES_DISTORSION = ('k1', 'k2', 'p1', 'p2', 'k3')  # claves de distorsión (OpenCV)
LIMITES_DISTORSION = {'k1': 3.0, 'k2': 10.0, 'p1': 0.1, 'p2': 0.1, 'k3': 50.0}  # valores absurdos = ajuste roto


# Datos de la calibración con damero
@dataclass(frozen=True)
class DetalleDamero:
    cols: int  # esquinas interiores por fila
    filas: int  # esquinas por columna
    cuadro_m: float  # lado del cuadro (m)
    modelo: str  # 'simple' (k1, k2) o 'completo' (k1, k2, p1, p2, k3)
    rms_px: float  # error de reproyección con todas las imágenes
    rms_validacion_px: Optional[float]  # error en imágenes que no se usaron para ajustar
    n_imagenes: int  # imágenes usadas


# Intrínsecos de la cámara
@dataclass(frozen=True)
class ParametrosCamara:
    ancho: int  # ancho de imagen (px)
    alto: int  # alto de imagen (px)
    fx: float  # focal en x (px)
    fy: float  # focal en y (px)
    cx: float  # centro óptico x (px)
    cy: float  # centro óptico y (px)
    tamano_tag_m: Optional[float]  # lado del tag (m)
    offset_cm: Optional[float]  # offset de la regla (cm)
    rms_cm: Optional[float]  # error rms del ajuste (cm)
    n_distancias: Optional[int]  # distancias usadas
    rango_cm: Optional[Tuple[float, float]]  # rango de distancias (cm)
    fecha: str  # fecha de la calibración
    advertencias: Tuple[str, ...] = ()  # avisos
    distorsion: Optional[Tuple[float, float, float, float, float]] = None  # (k1, k2, p1, p2, k3)
    damero: Optional[DetalleDamero] = None  # detalle si fue con damero

    # 'damero' o 'regla'
    @property
    def metodo(self) -> str:
        return 'damero' if self.damero is not None else 'regla'

    # Campo de visión horizontal (°)
    @property
    def fov_h_deg(self) -> float:
        return fov_desde_focal(self.ancho, self.fx)

    # (fx, fy, cx, cy): lo que espera `herramienta_apriltag.detectar_en`
    def tupla(self) -> Tuple[float, float, float, float]:
        return self.fx, self.fy, self.cx, self.cy


# Arma los parámetros de la cámara desde un ajuste
def parametros_desde_ajuste(a: Ajuste, ancho: int, alto: int, tamano_tag_m: float, distancias_cm: Sequence[float],
                            fecha: Optional[str] = None) -> ParametrosCamara:
    return ParametrosCamara(
        ancho, alto, a.f_px, a.f_px, ancho / 2, alto / 2, tamano_tag_m, a.offset_cm, a.rms_cm,
        len(set(round(v, 2) for v in distancias_cm)), (min(distancias_cm), max(distancias_cm)),
        fecha or datetime.datetime.now().isoformat(timespec='seconds'), a.advertencias)


# Escribe un archivo de forma atómica
def _escribir_atomico(ruta: str, texto: str) -> None:
    carpeta = os.path.dirname(os.path.abspath(ruta))
    fd, tmp = tempfile.mkstemp(dir=carpeta, prefix='.camara_', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(texto)
        os.replace(tmp, ruta)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


# Escritura atómica
def guardar_camara(ruta: str, p: ParametrosCamara) -> None:
    datos = {'version': VERSION, 'imagen': {'ancho': p.ancho, 'alto': p.alto},
             'intrinsecos': {'fx': p.fx, 'fy': p.fy, 'cx': p.cx, 'cy': p.cy}}
    if p.metodo == 'regla':
        datos['tag'] = {'tamano_m': p.tamano_tag_m}
        datos['ajuste'] = {'metodo': 'regla', 'fov_h_deg': round(p.fov_h_deg, 3), 'offset_cm': p.offset_cm,
                           'rms_cm': p.rms_cm, 'n_distancias': p.n_distancias, 'rango_cm': list(p.rango_cm),
                           'fecha': p.fecha, 'advertencias': list(p.advertencias)}
        cabecera = ('Calibración de la cámara con regla y AprilTag, generada por vision/calibrar.py.\n'
                    'Supone punto principal en el centro y SIN distorsión. fx = fy.\n')
    else:
        d = p.damero
        datos['distorsion'] = dict(zip(CLAVES_DISTORSION, p.distorsion))
        datos['ajuste'] = {'metodo': 'damero', 'fov_h_deg': round(p.fov_h_deg, 3), 'modelo': d.modelo,
                           'rms_px': d.rms_px, 'rms_validacion_px': d.rms_validacion_px, 'n_imagenes': d.n_imagenes,
                           'patron': {'cols': d.cols, 'filas': d.filas, 'cuadro_m': d.cuadro_m},
                           'fecha': p.fecha, 'advertencias': list(p.advertencias)}
        cabecera = ('Calibración de la cámara con damero, generada por vision/calibracion_damero.py.\n'
                    'Hay distorsión: corregir cada imagen (vision.herramienta.Corrector) ANTES de detectar el tag; '
                    'fx, fy, cx, cy son los de la imagen corregida.\n')
    _escribir_atomico(ruta, ye.volcar(datos, cabecera + 'No editar a mano: repetir la calibración si cambia la '
                                                         'cámara, la resolución o el foco.'))


# Valida una lista de n números
def _lista_numeros(v, nombre: str, n: int) -> List[float]:
    if (not isinstance(v, list) or len(v) != n or any(isinstance(x, bool) or not isinstance(x, (int, float))
                                                      or not math.isfinite(x) for x in v)):
        raise ye.ErrorYaml(f'{nombre}: debe ser una lista de {n} números')
    return [float(x) for x in v]


# Lee la calibración; falla ante cualquier valor dudoso
def cargar_camara(ruta: str) -> ParametrosCamara:
    d = ye.cargar_mapeo(ruta)
    ye.exigir_claves(d, 'camara', ('version', 'imagen', 'intrinsecos', 'ajuste'), ('tag', 'distorsion'))
    if d['version'] != VERSION or isinstance(d['version'], bool):
        raise ye.ErrorYaml('camara: versión desconocida')
    im = ye.seccion(d, 'imagen', 'camara')
    ye.exigir_claves(im, 'camara.imagen', ('ancho', 'alto'))
    ancho, alto = ye.entero(im, 'ancho', 'camara.imagen', 16, 16384), ye.entero(im, 'alto', 'camara.imagen', 16, 16384)
    it = ye.seccion(d, 'intrinsecos', 'camara')
    ye.exigir_claves(it, 'camara.intrinsecos', ('fx', 'fy', 'cx', 'cy'))
    fx = ye.numero(it, 'fx', 'camara.intrinsecos', 0, exclusivo_min=True)
    fy = ye.numero(it, 'fy', 'camara.intrinsecos', 0, exclusivo_min=True)
    cx = ye.numero(it, 'cx', 'camara.intrinsecos', 0, ancho)
    cy = ye.numero(it, 'cy', 'camara.intrinsecos', 0, alto)
    aj = ye.seccion(d, 'ajuste', 'camara')
    metodo = aj.get('metodo')
    if metodo not in METODOS:
        raise ye.ErrorYaml(f"camara.ajuste.metodo: debe ser uno de {', '.join(METODOS)}")
    adv = aj.get('advertencias')
    if not isinstance(adv, list) or not all(isinstance(a, str) for a in adv):
        raise ye.ErrorYaml('camara.ajuste.advertencias: debe ser una lista de textos')
    fecha = ye.texto(aj, 'fecha', 'camara.ajuste')

    if metodo == 'regla':
        if 'distorsion' in d:
            raise ye.ErrorYaml("camara: el método 'regla' no admite 'distorsion' (supone un lente sin distorsión)")
        tag = ye.seccion(d, 'tag', 'camara')
        ye.exigir_claves(tag, 'camara.tag', ('tamano_m',))
        tamano = ye.numero(tag, 'tamano_m', 'camara.tag', 0.005, 0.5)
        ye.exigir_claves(aj, 'camara.ajuste', ('metodo', 'fov_h_deg', 'offset_cm', 'rms_cm', 'n_distancias', 'rango_cm',
                                               'fecha', 'advertencias'))
        rango = _lista_numeros(aj['rango_cm'], 'camara.ajuste.rango_cm', 2)
        return ParametrosCamara(
            ancho, alto, fx, fy, cx, cy, tamano, ye.numero(aj, 'offset_cm', 'camara.ajuste', -50, 50),
            ye.numero(aj, 'rms_cm', 'camara.ajuste', 0, 100), ye.entero(aj, 'n_distancias', 'camara.ajuste', 1, 1000),
            (rango[0], rango[1]), fecha, tuple(adv))

    if 'tag' in d:
        raise ye.ErrorYaml("camara: el método 'damero' no lleva 'tag' (el tamaño del tag se da al medir)")
    if 'distorsion' not in d:
        raise ye.ErrorYaml("camara: el método 'damero' requiere la sección 'distorsion'")
    dis = ye.seccion(d, 'distorsion', 'camara')
    ye.exigir_claves(dis, 'camara.distorsion', CLAVES_DISTORSION)
    coef = tuple(ye.numero(dis, k, 'camara.distorsion', -LIMITES_DISTORSION[k], LIMITES_DISTORSION[k])
                 for k in CLAVES_DISTORSION)
    ye.exigir_claves(aj, 'camara.ajuste', ('metodo', 'fov_h_deg', 'modelo', 'rms_px', 'rms_validacion_px',
                                           'n_imagenes', 'patron', 'fecha', 'advertencias'))
    if aj['modelo'] not in ('simple', 'completo'):
        raise ye.ErrorYaml("camara.ajuste.modelo: debe ser 'simple' o 'completo'")
    pat = ye.seccion(aj, 'patron', 'camara.ajuste')
    ye.exigir_claves(pat, 'camara.ajuste.patron', ('cols', 'filas', 'cuadro_m'))
    detalle = DetalleDamero(
        ye.entero(pat, 'cols', 'camara.ajuste.patron', 3, 50), ye.entero(pat, 'filas', 'camara.ajuste.patron', 3, 50),
        ye.numero(pat, 'cuadro_m', 'camara.ajuste.patron', 0.002, 0.2), aj['modelo'],
        ye.numero(aj, 'rms_px', 'camara.ajuste', 0, 1000),
        ye.numero(aj, 'rms_validacion_px', 'camara.ajuste', 0, 1000, permitir_none=True),
        ye.entero(aj, 'n_imagenes', 'camara.ajuste', 3, 10000))
    return ParametrosCamara(ancho, alto, fx, fy, cx, cy, None, None, None, None, None, fecha, tuple(adv), coef, detalle)

