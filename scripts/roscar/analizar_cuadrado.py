#!/usr/bin/env python3
# Analiza un CSV de cuadrado.py (los de ~/resultados_cuadrado/ del Pi) y, con lo medido con cinta o transportador,
# propone escala_giro para cuadrado.py y el b_eff equivalente para wheel_params. No usa ROS ni mueve nada.
#
#   python3 scripts/roscar/analizar_cuadrado.py CSV                          # lo que vio /odom, lado por lado
#   python3 scripts/roscar/analizar_cuadrado.py CSV --angulo-final-deg 4     # + ángulo final medido (transportador)
#   python3 scripts/roscar/analizar_cuadrado.py CSV --deriva-ultima-cm 10    # + deriva de la última recta (cinta)
#
# Signos: ángulo y deriva positivos = hacia el lado al que gira el cuadrado (con --sentido izquierda, hacia la
# izquierda, es decir hacia adentro del cuadrado). Positivo quiere decir que el robot giró de más.
#
# Idea: el control sigue a /odom. Si /odom dice que todo salió bien y aun así el robot real se desvía, el error está
# en lo que /odom cuenta: escala_giro = giro según /odom / giro real. b_eff equivalente = b_eff actual · escala_giro.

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
    return [{'t': float(r['t']), 'yaw': float(r['yaw_deg']), 'e_lat': float(r['e_lat_cm']), 'estado': r['estado'],
             'lado': int(r['lado'])} for r in filas]


# Yaw en grados sin saltos de 360
def desenrollar(yaws):
    out = [yaws[0]]
    for a in yaws[1:]:
        d = (a - out[-1] + 180.0) % 360.0 - 180.0
        out.append(out[-1] + d)
    return out


# Resumen de lo que vio /odom: giro total, giro de cada esquina y error lateral de cada lado
def resumir(filas):
    yaw = desenrollar([f['yaw'] for f in filas])
    for f, y in zip(filas, yaw):
        f['yaw_u'] = y
    giros, lados = [], []
    n_lados = max(f['lado'] for f in filas) + 1
    for i in range(n_lados):
        recta = [f for f in filas if f['estado'] == 'AVANZA' and f['lado'] == i]
        if recta:
            e = [f['e_lat'] for f in recta]
            lados.append({'lado': i + 1, 'max_cm': max(e, key=abs), 'final_cm': e[-1]})
        giro = [k for k, f in enumerate(filas) if f['estado'] == 'GIRA' and f['lado'] == i]
        if giro:
            ini = filas[giro[0]]['yaw_u']
            sig = [f for f in filas[giro[-1]:] if f['estado'] == 'AVANZA' and f['lado'] == i + 1]
            fin = sig[0]['yaw_u'] if sig else filas[-1]['yaw_u']
            giros.append({'giro': i + 1, 'odom_deg': fin - ini})
    total = yaw[-1] - yaw[0]
    return {'total_deg': total, 'giros': giros, 'lados': lados, 'estado_final': filas[-1]['estado']}


# escala_giro a partir del giro total según /odom y lo medido en el piso
def proponer(r, angulo_final_deg=None, deriva_ultima_cm=None, lado_m=2.0, escala_usada=1.0):
    total = r['total_deg']
    n = round(abs(total) / 90.0)
    if n == 0:
        return None
    signo = 1 if total > 0 else -1
    if angulo_final_deg is not None:
        real = signo * (n * 90.0 + angulo_final_deg)
        return {'fuente': 'ángulo final medido', 'escala': total / real, 'giro_real_deg': real}
    if deriva_ultima_cm is not None and n >= 2:
        # Supuesto: cada esquina tiene el mismo error y en la última recta van sumados n-1 errores
        error_rumbo = math.degrees(math.asin(max(-1.0, min(1.0, deriva_ultima_cm / 100.0 / lado_m))))
        por_esquina = error_rumbo / (n - 1)
        return {'fuente': 'deriva de la última recta (estimación)', 'escala': 90.0 * escala_usada / (90.0 + por_esquina),
                'giro_real_deg': signo * n * (90.0 + por_esquina)}
    return None


# Texto del informe
def informe(r, prop=None, b_eff=B_EFF_ROSCAR4, escala_usada=1.0):
    lineas = [f'Estado final: {r["estado_final"]}. Giro total según /odom: {r["total_deg"]:.1f}°.']
    for g in r['giros']:
        lineas.append(f'  esquina {g["giro"]}: /odom giró {g["odom_deg"]:+.1f}°')
    peor = 0.0
    for lado in r['lados']:
        peor = max(peor, abs(lado['max_cm']))
        lineas.append(f'  lado {lado["lado"]}: error lateral según /odom máx {lado["max_cm"]:+.1f} cm, '
                      f'al final {lado["final_cm"]:+.1f} cm')
    if r['lados']:
        if peor <= 3.0:
            lineas.append('Según /odom el control siguió la línea (≤ 3 cm). Si en el piso se desvió, el error está en '
                          'lo que /odom cuenta (giros o patinaje), no en las ganancias.')
        else:
            lineas.append(f'Según /odom el robot se salió {peor:.1f} cm de la línea: revisa ganancias de recta (kp/kd) '
                          'antes de tocar escala_giro.')
    if prop:
        escala = prop['escala']
        lineas.append(f'Con {prop["fuente"]}: el robot giró de verdad {prop["giro_real_deg"]:.1f}° '
                      f'mientras /odom contó {r["total_deg"]:.1f}°.')
        if abs(escala - escala_usada) < 0.002:
            lineas.append(f'escala_giro {escala_usada:.3f} ya está bien (diferencia < 0.2 %).')
        else:
            lineas.append(f'Propuesta: --escala-giro {escala:.3f}  (b_eff equivalente {b_eff * escala:.4f} en vez de '
                          f'{b_eff})')
        if not 0.9 <= escala <= 1.1:
            lineas.append('OJO: más de 10 % de diferencia; cuadrado.py no la acepta. Revisa la medición o la '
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
    a.add_argument('--escala-usada', type=float, default=1.0, help='escala_giro con la que se corrió el CSV')
    o = a.parse_args(argv)
    try:
        r = resumir(leer(o.csv))
    except (OSError, ValueError, KeyError) as e:
        print(f'ERROR: {e}', file=sys.stderr)
        return 2
    print(informe(r, proponer(r, o.angulo_final_deg, o.deriva_ultima_cm, o.lado, o.escala_usada), o.b_eff, o.escala_usada))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
