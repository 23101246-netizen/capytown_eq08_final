#!/usr/bin/env python3
# Herramienta del día de laboratorio con el JetCobot. La corre UNA PERSONA junto al brazo; Claude nunca la ejecuta.
#
#   leer-pose  lee get_coords (no mueve) y la deja lista para pegar en poses_rolN.yaml
#   soltar     suelta el torque para mover el brazo a mano (¡sujetarlo antes!)
#   fijar      vuelve a dar torque a los servos
#   medir      cronometra movimientos entre dos poses a varias velocidades y aperturas/cierres de la pinza
#   ciclo      ejecuta un cambio de pieza completo con la estrategia del equipo y cronometra cada paso
#
# Todo comando que mueve el brazo pide escribir MOVER antes de empezar. --simular usa un brazo falso.

import argparse
import csv
import json
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(RAIZ / 'estacion' / 'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from brazo_laboratorio import BrazoLaboratorio, conectar, pose_valida  # noqa: E402

CARPETA = Path('experimentos/jetcobot')  # salida por defecto (se copia luego a 05_Datos_del_laboratorio)
PIEZA_QUE_TRAE = {1: None, 2: 'A', 3: 'B', 4: 'C'}  # pieza que llega en el carrito a cada estación


# Brazo falso para --simular: llega al instante y la pinza agarra si cierra con pieza
class MyCobotSimulado:
    # Empieza en una pose cualquiera, con la pinza abierta
    def __init__(self, con_pieza=True):
        self.coords, self.pinza, self.con_pieza, self.torque = [150.0, 0.0, 250.0, -180.0, 0.0, 0.0], 100, con_pieza, True

    # Guarda la pose pedida como alcanzada
    def send_coords(self, coords, velocidad, modo): self.coords = list(coords)

    # Pose actual
    def get_coords(self): return list(self.coords)

    # Mueve la pinza: si cierra con pieza queda a medio cerrar
    def set_gripper_value(self, valor, velocidad): self.pinza = 40 if (valor < 50 and self.con_pieza) else valor

    # La pinza nunca está en movimiento
    def is_gripper_moving(self): return 0

    # Valor de la pinza
    def get_gripper_value(self): return self.pinza

    # Suelta el torque
    def release_all_servos(self): self.torque = False

    # Da torque
    def power_on(self): self.torque = True


# Brazo que anota la duración de cada llamada (para saber cuánto tarda cada movimiento y la pinza)
class BrazoCronometrado:
    # Envuelve un brazo que cumple el puerto
    def __init__(self, brazo, reloj=time.monotonic):
        self.brazo, self._reloj, self.registro = brazo, reloj, []

    # Llama y anota (nombre, segundos, resultado)
    def _llamar(self, nombre, *args):
        t0 = self._reloj()
        r = getattr(self.brazo, nombre)(*args)
        self.registro.append((nombre, self._reloj() - t0, r))
        return r

    # Mueve a una pose
    def mover_coords(self, pose): return self._llamar('mover_coords', pose)

    # Abre la pinza
    def abrir_pinza(self): return self._llamar('abrir_pinza')

    # Cierra la pinza
    def cerrar_pinza(self): return self._llamar('cerrar_pinza')

    # Suelta el torque
    def soltar_torque(self): return self._llamar('soltar_torque')


# Pide escribir la palabra; False si no la escriben
def confirmar(palabra, mensaje, entrada=input):
    print(mensaje)
    return entrada(f'Escribe {palabra} para continuar: ').strip() == palabra


# Añade filas a un CSV con cabecera
def guardar_csv(ruta, cabecera, filas):
    ruta = Path(ruta)
    ruta.parent.mkdir(parents=True, exist_ok=True)
    nuevo = not ruta.exists() or ruta.stat().st_size == 0
    with ruta.open('a', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        if nuevo:
            w.writerow(cabecera)
        w.writerows(filas)


# Promedio de duraciones por tipo (mover, pinza) de un registro cronometrado
def promedios(registro):
    mov = [s for n, s, r in registro if n == 'mover_coords' and r is True]
    pin = [s for n, s, r in registro if n in ('abrir_pinza', 'cerrar_pinza') and r not in (False, 'error')]
    return (statistics.mean(mov) if mov else None), (statistics.mean(pin) if pin else None)


# leer-pose: lee la pose actual y la imprime en formato YAML
def cmd_leer_pose(a, mc, entrada):
    c = mc.get_coords()
    if not pose_valida(c):
        print(f'ERROR: get_coords no devolvió 6 valores válidos: {c!r}', file=sys.stderr)
        return 1
    valores = [round(float(v), 1) for v in c]
    nombre = a.nombre + (f'[{a.ranura}]' if a.ranura is not None else '')
    print(f'{nombre}: {json.dumps(valores)}')
    guardar_csv(a.csv or CARPETA / 'poses_leidas.csv', ['fecha', 'autor', 'rol', 'pose', 'x', 'y', 'z', 'rx', 'ry', 'rz'],
                [[datetime.now().isoformat(timespec='seconds'), a.autor, a.rol, nombre] + valores])
    return 0


# soltar: suelta el torque
def cmd_soltar(a, mc, entrada):
    if not confirmar('SOLTAR', 'El brazo quedará sin fuerza y puede caer: SUJÉTALO con la mano antes.', entrada):
        print('Cancelado.')
        return 1
    mc.release_all_servos()
    print('Torque suelto. Mueve el brazo a mano, usa leer-pose y luego fijar.')
    return 0


# fijar: vuelve a dar torque
def cmd_fijar(a, mc, entrada):
    mc.power_on()
    print('Servos con torque.')
    return 0


# medir: cronometra movimientos entre dos poses y la pinza
def cmd_medir(a, mc, entrada):
    desde, hasta = json.loads(a.desde), json.loads(a.hasta)
    if not (pose_valida(desde) and pose_valida(hasta)):
        print('ERROR: --desde y --hasta deben ser listas de 6 números [x, y, z, rx, ry, rz] en mm y grados', file=sys.stderr)
        return 2
    if not confirmar('MOVER', f'Moverá el brazo entre {desde} y {hasta} a velocidades {a.velocidades}, '
                              f'{a.repeticiones} veces cada una. Despeja la zona y ten la mano en la parada.', entrada):
        print('Cancelado.')
        return 1
    filas, fecha = [], datetime.now().isoformat(timespec='seconds')
    for vel in a.velocidades:
        b = BrazoLaboratorio(mc, velocidad=vel, modo=a.modo, tol_mm=a.tol_mm)
        if not b.mover_coords(desde):
            print(f'ERROR: no llegó a la pose inicial a velocidad {vel}; se detiene.', file=sys.stderr)
            break
        tiempos = []
        for i in range(a.repeticiones):
            for nombre, pose in (('ida', hasta), ('vuelta', desde)):
                ok = b.mover_coords(pose)
                filas.append([fecha, a.autor, 'mover', vel, a.modo, nombre, i + 1,
                              '' if b.ultimo_mov_s is None else f'{b.ultimo_mov_s:.3f}', ok])
                if not ok:
                    print(f'ERROR: no llegó ({nombre}, velocidad {vel}); se detiene.', file=sys.stderr)
                    guardar_csv(a.csv or CARPETA / 'tiempos_movimiento.csv', CABECERA_MEDIR, filas)
                    return 1
                tiempos.append(b.ultimo_mov_s)
        print(f'velocidad {vel:3d}: {statistics.mean(tiempos):.2f} s por movimiento '
              f'(mín {min(tiempos):.2f}, máx {max(tiempos):.2f}, n={len(tiempos)})')
    if a.pinza:
        b = BrazoCronometrado(BrazoLaboratorio(mc))
        for i in range(a.repeticiones):
            b.abrir_pinza(); b.cerrar_pinza()
        b.abrir_pinza()
        for n, s, r in b.registro:
            filas.append([fecha, a.autor, n, '', '', '', '', f'{s:.3f}', r])
        print(f'pinza: {statistics.mean(s for _, s, _ in b.registro):.2f} s por apertura o cierre')
    guardar_csv(a.csv or CARPETA / 'tiempos_movimiento.csv', CABECERA_MEDIR, filas)
    print('Con estos tiempos: python3 scripts/jetcobot/presupuesto_pit.py --mover <s> --pinza <s>')
    return 0


CABECERA_MEDIR = ['fecha', 'autor', 'accion', 'velocidad', 'modo', 'tramo', 'repeticion', 't_s', 'ok']


# ciclo: un cambio de pieza completo con la estrategia del equipo
def cmd_ciclo(a, mc, entrada):
    from app_equipo.configuracion import cargar_estacion
    from app_equipo.estrategia import EstrategiaCambio
    from app_equipo.posiciones import cargar
    from app_equipo.puerto import PoseDock
    poses = cargar(str(a.poses))
    if poses.rol != a.rol:
        print(f'ERROR: {a.poses} es del rol {poses.rol}, no del {a.rol}', file=sys.stderr)
        return 2
    args = cargar_estacion(str(a.config)).argumentos_estrategia()
    if a.sin_tope:
        args['tiempo_max_s'] = 60.0  # solo para medir: el tope real lo pone estacion.yaml
    pieza = PIEZA_QUE_TRAE[a.rol]
    if not confirmar('MOVER', f'Hará {a.repeticiones} cambio(s) del rol {a.rol} a velocidad {a.velocidad}. El carrito '
                              f'(o su plantilla) debe estar en el dock con la pieza {pieza or "(ninguna)"} y la bandeja '
                              'cargada. Despeja la zona y ten la mano en la parada.', entrada):
        print('Cancelado.')
        return 1
    brazo = BrazoCronometrado(BrazoLaboratorio(mc, velocidad=a.velocidad, modo=a.modo, tol_mm=a.tol_mm))
    e = EstrategiaCambio(a.rol, brazo, poses, **args)
    e.fijar_indice(a.ranura)
    filas, fecha, codigo = [], datetime.now().isoformat(timespec='seconds'), 0
    for i in range(a.repeticiones):
        inicio, pasos = len(brazo.registro), e.pasos_previstos()  # cada llamada al brazo es un paso, en orden
        r = e.cambiar(PoseDock(a.dx, a.dy, a.dth), pieza)
        for paso, (n, s, res) in zip(pasos, brazo.registro[inicio:]):
            filas.append([fecha, a.autor, a.rol, a.velocidad, i + 1, paso, f'{s:.3f}', res])
        filas.append([fecha, a.autor, a.rol, a.velocidad, i + 1, 'TOTAL', f'{r.t_cambio:.3f}', r.error or 'ok'])
        print(f'cambio {i + 1}: {"OK" if r.ok else "FALLÓ"} en {r.t_cambio:.2f} s' + ('' if r.ok else f' ({r.error})'))
        if not r.ok:
            codigo = 1
            break
        if i + 1 < a.repeticiones and not confirmar('SEGUIR', 'Repón las piezas para el siguiente cambio.', entrada):
            break
    mov, pin = promedios(brazo.registro)
    if mov is not None:
        print(f'Promedios: movimiento {mov:.2f} s, pinza {pin:.2f} s' if pin is not None else f'Promedio: movimiento {mov:.2f} s')
    guardar_csv(a.csv or CARPETA / 'tiempos_ciclo.csv',
                ['fecha', 'autor', 'rol', 'velocidad', 'cambio', 'paso', 't_s', 'resultado'], filas)
    return codigo


# Línea de comandos
def main(argv=None, entrada=input, mc=None):
    p = argparse.ArgumentParser(description='Herramienta de laboratorio del JetCobot (la ejecuta una persona junto al brazo)')
    p.add_argument('--puerto', default='/dev/ttyUSB0')
    p.add_argument('--baudios', type=int, default=1000000)
    p.add_argument('--simular', action='store_true', help='brazo falso, sin hardware')
    p.add_argument('--autor', default='sin_autor', help='quién está midiendo (va en el CSV)')
    p.add_argument('--csv', type=Path, default=None, help='archivo de salida (por defecto en experimentos/jetcobot/)')
    sub = p.add_subparsers(dest='comando', required=True)

    s = sub.add_parser('leer-pose', help='lee la pose actual (no mueve)')
    s.add_argument('--nombre', required=True, help='cuna_aprox, cuna_agarre, almacen_aprox, ...')
    s.add_argument('--ranura', type=int, choices=[0, 1, 2, 3], help='para poses de bandeja (almacén y recepción)')
    s.add_argument('--rol', type=int, choices=[1, 2, 3, 4], required=True)
    sub.add_parser('soltar', help='suelta el torque para mover el brazo a mano')
    sub.add_parser('fijar', help='vuelve a dar torque')

    s = sub.add_parser('medir', help='cronometra movimientos entre dos poses (MUEVE el brazo)')
    s.add_argument('--desde', required=True, help='pose inicial, p. ej. "[150, 0, 200, -180, 0, 0]"')
    s.add_argument('--hasta', required=True, help='pose final, mismo formato')
    s.add_argument('--velocidades', type=int, nargs='+', default=[30, 50, 70, 90])
    s.add_argument('--repeticiones', type=int, default=3)
    s.add_argument('--modo', type=int, choices=[0, 1], default=0, help='0 angular, 1 lineal')
    s.add_argument('--tol-mm', type=float, default=5.0)
    s.add_argument('--pinza', action='store_true', help='también cronometra abrir y cerrar la pinza (sin pieza)')

    s = sub.add_parser('ciclo', help='cambio de pieza completo con la estrategia (MUEVE el brazo)')
    s.add_argument('--rol', type=int, choices=[1, 2, 3, 4], required=True)
    s.add_argument('--poses', type=Path, required=True, help='poses_rolN.yaml enseñadas')
    s.add_argument('--config', type=Path, default=RAIZ / 'estacion' / 'config' / 'estacion.yaml')
    s.add_argument('--velocidad', type=int, default=30)
    s.add_argument('--modo', type=int, choices=[0, 1], default=0)
    s.add_argument('--tol-mm', type=float, default=5.0)
    s.add_argument('--ranura', type=int, choices=[0, 1, 2, 3], default=0)
    s.add_argument('--repeticiones', type=int, default=1)
    s.add_argument('--dx', type=float, default=0.0, help='m'); s.add_argument('--dy', type=float, default=0.0, help='m')
    s.add_argument('--dth', type=float, default=0.0, help='grados')
    s.add_argument('--sin-tope', action='store_true', help='no corta a los tiempo_max_s del YAML (solo para medir)')
    a = p.parse_args(argv)

    if getattr(a, 'velocidad', 30) < 1 or getattr(a, 'velocidad', 30) > 100 or \
            any(not 1 <= v <= 100 for v in getattr(a, 'velocidades', [30])):
        p.error('las velocidades van de 1 a 100')
    if mc is None:
        if a.simular:
            mc = MyCobotSimulado()
        else:
            try:
                mc = conectar(a.puerto, a.baudios)
            except ImportError:
                print('ERROR: falta pymycobot (pip install pymycobot); se corre en la Jetson.', file=sys.stderr)
                return 2
    comandos = {'leer-pose': cmd_leer_pose, 'soltar': cmd_soltar, 'fijar': cmd_fijar, 'medir': cmd_medir, 'ciclo': cmd_ciclo}
    return comandos[a.comando](a, mc, entrada)


if __name__ == '__main__':
    raise SystemExit(main())
