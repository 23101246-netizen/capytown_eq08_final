#!/usr/bin/env python3
# Analiza un CSV de cuadrado.py (los de experimentos/cuadrado/ del Pi) y propone --escala-giro para el modo odom.
# No usa ROS ni mueve nada.
#
#   python3 scripts/roscar/analizar_cuadrado.py CSV                          # lo que vio el control, lado por lado
#   python3 scripts/roscar/analizar_cuadrado.py CSV --angulo-final-deg 4     # + ángulo final medido (transportador)
#   python3 scripts/roscar/analizar_cuadrado.py CSV --deriva-ultima-cm 10    # + deriva de la última recta (cinta)
#
# Convención (la misma de cuadrado.py): escala_giro = giro real / giro según /odom. > 1 si el robot gira de más
# (se mete hacia el centro). Si el CSV es de una corrida con --yaw imu, trae la columna yaw_odom_deg y la escala
# sale sola: giro del giroscopio / giro de /odom en las esquinas.
#
# Signos de lo medido: ángulo y deriva positivos = hacia el lado al que gira el cuadrado (con --sentido izquierda,
# hacia adentro del cuadrado). Positivo quiere decir que el robot giró de más.

import argparse
import csv
import math
import sys
from pathlib import Path

B_EFF_ROSCAR4 = 0.2138  # wheel_params_g8.yaml (RC-1)


# Lee el CSV de cuadrado.py
def leer(ruta):
    with open(ruta, newline='', encoding='utf-8') as f:
        filas = list(csv.DictReader(f))
    if not filas or 'yaw_deg' not in filas[0] or 'estado' not in filas[0]:
        raise ValueError(f'{ruta}: no parece un CSV de cuadrado.py (faltan columnas yaw_deg/estado)')
    out = []
    for r in filas:
        f = {'t': float(r['t']), 'yaw': float(r['yaw_deg']), 'e_lat': float(r['e_lat_cm']), 'estado': r['estado'],
             'lado': int(r['lado'])}
        if r.get('yaw_odom_deg') not in (None, ''):
            f['yaw_odom'] = float(r['yaw_odom_deg'])
        out.append(f)
    return out


# Ángulos en grados sin saltos de 360
def desenrollar(yaws):
    out = [yaws[0]]
    for a in yaws[1:]:
        out.append(out[-1] + (a - out[-1] + 180.0) % 360.0 - 180.0)
    return out


# Giro de cada esquina: desde que empieza GIRA hasta la primera fila de la recta siguiente (o el final)
def _giros(filas, clave):
    giros = []
    for i in range(max(f['lado'] for f in filas) + 1):
        k = [j for j, f in enumerate(filas) if f['estado'] == 'GIRA' and f['lado'] == i]
        if not k:
            continue
        ini = filas[k[0]][clave]
        sig = [f for f in filas[k[-1]:] if f['estado'] == 'AVANZA' and f['lado'] == i + 1]
        giros.append((sig[0] if sig else filas[-1])[clave] - ini)
    return giros


# Resumen: giro total, giro de cada esquina y error lateral de cada lado (según lo que usó el control)
def resumir(filas):
    for clave, origen in (('yaw_u', 'yaw'), ('yaw_odom_u', 'yaw_odom')):
        if all(origen in f for f in filas):
            for f, y in zip(filas, desenrollar([f[origen] for f in filas])):
                f[clave] = y
    lados = []
    for i in range(max(f['lado'] for f in filas) + 1):
        recta = [f['e_lat'] for f in filas if f['estado'] == 'AVANZA' and f['lado'] == i]
        if recta:
            lados.append({'lado': i + 1, 'max_cm': max(recta, key=abs), 'final_cm': recta[-1]})
    r = {'total_deg': filas[-1]['yaw_u'] - filas[0]['yaw_u'], 'giros': _giros(filas, 'yaw_u'), 'lados': lados,
         'estado_final': filas[-1]['estado'],
         # es de --yaw imu solo si el rumbo usado se separa del de /odom (versiones viejas llenaban la columna siempre)
         'imu': 'yaw_odom_u' in filas[0] and any(abs(f['yaw_u'] - f['yaw_odom_u']) > 0.05 for f in filas)}
    if r['imu']:
        r['giros_odom'] = _giros(filas, 'yaw_odom_u')
    return r


# escala_giro (real/odom) a partir de lo medido; None si no hay con qué
def proponer(r, angulo_final_deg=None, deriva_ultima_cm=None, lado_m=2.0, escala_usada=1.0):
    if r['imu']:
        g, o = sum(r['giros']), sum(r['giros_odom'])
        if abs(o) > 45:
            return {'fuente': 'giroscopio de la corrida (--yaw imu)', 'escala': g / o, 'giro_real_deg': g,
                    'odom_deg': o, 'por_esquina': [a / b for a, b in zip(r['giros'], r['giros_odom']) if abs(b) > 20]}
        return None
    total = r['total_deg']
    n = round(abs(total) / 90.0)
    if n == 0:
        return None
    signo = 1 if total > 0 else -1
    if angulo_final_deg is not None:
        real = signo * (n * 90.0 + angulo_final_deg)
        return {'fuente': 'ángulo final medido', 'escala': real / total, 'giro_real_deg': real, 'odom_deg': total}
    if deriva_ultima_cm is not None and n >= 2:
        # Supuesto: todas las esquinas con el mismo error; en la última recta van sumados n-1 errores
        error_rumbo = math.degrees(math.asin(max(-1.0, min(1.0, deriva_ultima_cm / 100.0 / lado_m))))
        por_esquina = error_rumbo / (n - 1)
        return {'fuente': 'deriva de la última recta (estimación)',
                'escala': escala_usada * (90.0 + por_esquina) / 90.0,
                'giro_real_deg': signo * n * (90.0 + por_esquina), 'odom_deg': total}
    return None


# Texto del informe
def informe(r, prop=None, b_eff=B_EFF_ROSCAR4, escala_usada=1.0):
    fuente = 'giroscopio' if r['imu'] else '/odom'
    lineas = [f'Estado final: {r["estado_final"]}. Giro total según {fuente}: {r["total_deg"]:.1f}°.']
    for i, g in enumerate(r['giros']):
        extra = f' (/odom {r["giros_odom"][i]:+.1f}°)' if r['imu'] and i < len(r['giros_odom']) else ''
        lineas.append(f'  esquina {i + 1}: {fuente} giró {g:+.1f}°{extra}')
    peor = 0.0
    for lado in r['lados']:
        peor = max(peor, abs(lado['max_cm']))
        lineas.append(f'  lado {lado["lado"]}: error lateral máx {lado["max_cm"]:+.1f} cm, al final {lado["final_cm"]:+.1f} cm')
    if r['lados']:
        if peor <= 3.0:
            lineas.append('El control siguió la línea (≤ 3 cm). Si en el piso se desvió, el error está en lo que '
                          'mide el rumbo (giros o patinaje), no en las ganancias.')
        else:
            lineas.append(f'El robot se salió {peor:.1f} cm de la línea: revisa ganancias de recta (kp/kd) antes de '
                          'tocar escala_giro.')
    if prop:
        e = prop['escala']
        lineas.append(f'Con {prop["fuente"]}: giro real {prop["giro_real_deg"]:.1f}°, /odom contó {prop["odom_deg"]:.1f}°.')
        if prop.get('por_esquina'):
            pe = prop['por_esquina']
            lineas.append('  real/odom por esquina: ' + ', '.join(f'{x:.3f}' for x in pe))
            if max(pe) - min(pe) > 0.02:
                lineas.append('  Varía más de 2 % entre esquinas: es patinaje, una escala fija no lo arregla; '
                              'seguir con --yaw imu.')
        if abs(e - escala_usada) < 0.002:
            lineas.append(f'escala_giro {escala_usada:.3f} ya está bien (diferencia < 0.2 %).')
        else:
            lineas.append(f'Para el modo odom: --escala-giro {e:.3f}  (si fuera de calibración y no de patinaje, '
                          f'b_eff equivalente {b_eff / e:.4f} en vez de {b_eff})')
        if not 0.8 <= e <= 1.2:
            lineas.append('OJO: más de 20 % de diferencia; cuadrado.py no la acepta. Revisa la medición o la '
                          'calibración (¿se cargó wheel_params_g8.yaml?).')
    return '\n'.join(lineas)


# Programa principal
def main(argv=None):
    a = argparse.ArgumentParser(description='Analiza un CSV de cuadrado.py y propone escala_giro (no mueve nada)')
    a.add_argument('csv', type=Path)
    a.add_argument('--angulo-final-deg', type=float, help='ángulo final medido; + = giró de más (hacia el giro)')
    a.add_argument('--deriva-ultima-cm', type=float, help='desvío de la última recta; + = hacia el lado del giro')
    a.add_argument('--lado', type=float, default=2.0, help='metros por lado de la corrida (para --deriva-ultima-cm)')
    a.add_argument('--b-eff', type=float, default=B_EFF_ROSCAR4)
    a.add_argument('--escala-usada', type=float, default=1.0, help='--escala-giro con la que se corrió el CSV')
    o = a.parse_args(argv)
    try:
        r = resumir(leer(o.csv))
    except (OSError, ValueError, KeyError) as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 2
    print(informe(r, proponer(r, o.angulo_final_deg, o.deriva_ultima_cm, o.lado, o.escala_usada), o.b_eff,
                  o.escala_usada))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
