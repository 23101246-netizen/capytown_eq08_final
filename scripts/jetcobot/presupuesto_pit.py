#!/usr/bin/env python3
# Presupuesto de tiempo del cambio de pieza: cuántos pasos hace cada rol y cuánto puede durar cada movimiento.
# No mueve el brazo: solo cuenta los pasos de la estrategia y hace cuentas con las duraciones que se le den.

import argparse
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))  # geometria_dock y comun
sys.path.insert(0, str(RAIZ / 'estacion' / 'src'))
from app_equipo.estrategia import contar, secuencia  # noqa: E402

PRESUPUESTO_BRAZO_S = 8.0  # tope del cambio (tiempo_max_s de estacion.yaml); el pit completo es <= 10 s


# Fila del presupuesto de un rol
def calcular(rol, mover_s, pinza_s, presupuesto_s, pinza_abierta=False, atajo=False):
    n_mov, n_pin = contar(secuencia(rol, pinza_abierta=pinza_abierta, atajo_tras_recepcion=atajo))
    total = n_mov * mover_s + n_pin * pinza_s
    max_mov = (presupuesto_s - n_pin * pinza_s) / n_mov
    return {'rol': rol, 'movimientos': n_mov, 'pinza': n_pin, 'total_s': total,
            'margen_s': presupuesto_s - total, 'max_por_movimiento_s': max_mov}


# Línea de comandos
def main(argv=None):
    p = argparse.ArgumentParser(description='Presupuesto de tiempo del cambio de pieza por rol (no mueve el brazo)')
    p.add_argument('--mover', type=float, default=1.0, help='segundos por movimiento del brazo (medido en el lab)')
    p.add_argument('--pinza', type=float, default=0.4, help='segundos por apertura o cierre de la pinza')
    p.add_argument('--presupuesto', type=float, default=PRESUPUESTO_BRAZO_S, help='segundos disponibles para el brazo')
    p.add_argument('--rol', type=int, choices=[1, 2, 3, 4], action='append', help='rol a mostrar (por defecto, todos)')
    p.add_argument('--reusar-pinza', action='store_true', help='cambio con la pinza ya abierta (atajo reusar_pinza_abierta)')
    p.add_argument('--atajo', action='store_true', help='no subir tras soltar en la recepción (atajo_tras_recepcion)')
    a = p.parse_args(argv)
    if a.mover <= 0 or a.pinza < 0 or a.presupuesto <= 0:
        p.error('las duraciones y el presupuesto deben ser positivos')

    print(f'Movimiento {a.mover:.2f} s · pinza {a.pinza:.2f} s · presupuesto del brazo {a.presupuesto:.1f} s'
          f' · reusar pinza: {"sí" if a.reusar_pinza else "no"} · atajo recepción: {"sí" if a.atajo else "no"}')
    print('Rol  Mov  Pinza  Total (s)  Margen (s)  Máx. por movimiento (s)')
    peor = None
    for rol in sorted(set(a.rol or [1, 2, 3, 4])):
        f = calcular(rol, a.mover, a.pinza, a.presupuesto, a.reusar_pinza, a.atajo)
        estado = 'OK' if f['margen_s'] >= 0 else 'NO ALCANZA'
        print(f'E{rol}   {f["movimientos"]:3d}  {f["pinza"]:5d}  {f["total_s"]:9.2f}  {f["margen_s"]:10.2f}'
              f'  {f["max_por_movimiento_s"]:23.2f}  {estado}')
        peor = f if peor is None or f['max_por_movimiento_s'] < peor['max_por_movimiento_s'] else peor
    print(f'Para que entren todos los roles, cada movimiento debe durar como máximo '
          f'{peor["max_por_movimiento_s"]:.2f} s en promedio (lo exige E{peor["rol"]}).')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
