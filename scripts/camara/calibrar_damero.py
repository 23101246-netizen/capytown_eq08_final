#!/usr/bin/env python3
# Calibra la cámara con un damero: focal, punto principal y DISTORSIÓN del lente.

import argparse
import sys
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[2]  # raíz del repositorio
sys.path.insert(0, str(RAIZ))


# Opciones de la línea de comandos
def construir_parser():
    p = argparse.ArgumentParser(description='Calibra la cámara con un damero: focal, punto principal y DISTORSIÓN del lente')
    sub = p.add_subparsers(dest='comando', required=True)

    # Añade las opciones del damero (columnas, filas, cuadro)
    def patron(q, cuadro=True):
        q.add_argument('--cols', type=int, default=9, help='esquinas interiores por fila (defecto 9)')
        q.add_argument('--filas', type=int, default=6, help='esquinas interiores por columna (defecto 6)')
        if cuadro:
            q.add_argument('--cuadro-mm', type=float, default=20.0,
                           help='lado del cuadro IMPRESO medido con regla (defecto 20: el damero 9x6 cabe en una hoja A4); no afecta a la focal ni a la distorsión')

    c = sub.add_parser('crear', help='genera el damero en PNG y SVG a tamaño real')
    patron(c)
    c.add_argument('--salida', default='damero', help='carpeta de salida')

    k = sub.add_parser('capturar', help='toma automática: el damero debe estar quieto y en una pose nueva')
    patron(k)
    k.add_argument('--camara', default='0', help='índice, ruta (/dev/video0) o pipeline GStreamer')
    k.add_argument('--ancho', type=int)
    k.add_argument('--alto', type=int)
    k.add_argument('--objetivo', type=int, default=20, help='imágenes a guardar (10 a 100)')
    k.add_argument('--max-segundos', type=float, default=300.0)
    k.add_argument('--salida', required=True)

    q = sub.add_parser('calcular', help='calibra con las imágenes de una carpeta')
    patron(q)
    q.add_argument('--imagenes', required=True)
    q.add_argument('--modelo', choices=('simple', 'completo'), default='simple',
                   help="simple = k1, k2 (defecto, estable con pocas vistas); completo = k1, k2, p1, p2, k3")
    q.add_argument('--salida', help='camara_calibrada.yaml (por defecto dentro de la carpeta de imágenes)')
    q.add_argument('--sobrescribir', action='store_true')

    r = sub.add_parser('camaras', help='prueba /dev/video0, /dev/video1... y guarda una foto de cada una que funcione')
    r.add_argument('--fuentes', default='/dev/video0,/dev/video1,/dev/video2,/dev/video3',
                   help='cámaras a probar, separadas por comas')
    r.add_argument('--ancho', type=int, default=640)
    r.add_argument('--alto', type=int, default=480)
    r.add_argument('--salida', default='fotos_camaras', help='carpeta donde guardar las fotos')
    r.add_argument('--anotar-elegida', help='si funciona UNA sola cámara, escribe su ruta en este archivo')

    d = sub.add_parser('distancia', help='con el damero de frente, mide la distancia y la compara con la regla')
    d.add_argument('--camara-yaml', required=True)
    d.add_argument('--camara', default='0')
    d.add_argument('--regla-cm', type=float, help='distancia medida con regla del lente al damero (cm)')
    d.add_argument('--tolerancia-cm', type=float, default=1.0)
    d.add_argument('--cuadros', type=int, default=15)

    v = sub.add_parser('validar', help='error de reproyección en imágenes nuevas')
    v.add_argument('--camara-yaml', required=True)
    v.add_argument('--imagenes', required=True)
    v.add_argument('--tolerancia-px', type=float, default=0.7, help='error de reproyección rms máximo (defecto 0.7)')
    return p


# Subcomandos: crear, capturar, calcular, validar
def main(argv=None):
    args = construir_parser().parse_args(argv)
    try:
        from vision import calibracion_damero as dm
        from vision.calibracion_focal import ErrorCalibracion, guardar_camara
        from comun.yaml_estricto import ErrorYaml
    except ImportError as e:
        print(f'faltan dependencias de visión: {e}\n  instalar con: bash scripts/preparar_entorno.sh --vision '
              '(o pip install -r requirements-vision.txt)', file=sys.stderr)
        return 3
    try:
        if args.comando in ('camaras', 'distancia'):
            import cv2

            # Abre una cámara (índice o ruta) con la resolución pedida
            def abrir_fuente(fuente, ancho, alto):
                cap = cv2.VideoCapture(int(fuente) if str(fuente).isdigit() else fuente)
                if ancho:
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
                if alto:
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
                return cap

            if args.comando == 'camaras':
                fuentes = [f.strip() for f in args.fuentes.split(',') if f.strip()]
                estados = dm.revisar_camaras(fuentes, lambda f: abrir_fuente(f, args.ancho, args.alto), Path(args.salida))
                print(dm.informe_camaras(estados))
                buenas = [e.fuente for e in estados if e.entrega]
                if args.anotar_elegida and len(buenas) == 1:
                    Path(args.anotar_elegida).write_text(buenas[0] + '\n', encoding='utf-8')
                return 0 if any(e.entrega for e in estados) else 1
            cam = dm.cargar_camara(args.camara_yaml)
            m = dm.medir_distancia(lambda: abrir_fuente(args.camara, cam.ancho, cam.alto), args.camara_yaml, args.cuadros)
            texto, cumple = dm.informe_distancia(m, args.regla_cm, args.tolerancia_cm, cam.ancho, cam.alto)
            print(texto)
            return 2 if cumple is False else 0
        if args.comando == 'validar':
            r = dm.validar(args.camara_yaml, Path(args.imagenes), args.tolerancia_px)
            print(dm.informe_validacion(r))
            return 0 if r.ok else 2
        pat = dm.Patron(args.cols, args.filas, args.cuadro_mm / 1000)
        if args.comando == 'crear':
            salida = Path(args.salida)
            salida.mkdir(parents=True, exist_ok=True)
            base = salida / f'damero_{args.cols}x{args.filas}_{args.cuadro_mm:g}mm'
            dm.ht.guardar_png(base.with_suffix('.png'), dm.imagen_damero(pat))
            base.with_suffix('.svg').write_text(dm.svg_damero(pat), encoding='utf-8')
            print(f'{base.with_suffix(".png")} y {base.with_suffix(".svg")}\nImprima el SVG al 100 % (sin "ajustar a la página") '
                  f'en una hoja que quepa ({(args.cols + 3) * args.cuadro_mm:g} x {(args.filas + 3) * args.cuadro_mm:g} mm), '
                  'péguelo en una superficie RÍGIDA y PLANA y mida con regla el lado de un cuadro.')
            return 0
        if args.comando == 'capturar':
            import cv2

            # Abre la cámara indicada (índice o ruta)
            def abrir():
                origen = int(args.camara) if str(args.camara).isdigit() else args.camara
                cap = cv2.VideoCapture(origen)
                if args.ancho:
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.ancho)
                if args.alto:
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.alto)
                return cap

            print('Mueva e incline el damero frente a la cámara: inclínelo en varias direcciones, acérquelo y aléjelo y llévelo '
                  'hasta los bordes y esquinas del cuadro. Se guarda solo cuando está quieto y en una pose nueva. Ctrl-C termina.')
            try:
                guardadas = dm.capturar(abrir, pat, Path(args.salida), objetivo=args.objetivo, max_s=args.max_segundos)
            except KeyboardInterrupt:
                print('\ninterrumpido: las imágenes ya guardadas se conservan')
                return 1
            print(f'\n{len(guardadas)} imágenes en {args.salida}\nsiguiente: python3 scripts/camara/calibrar_damero.py calcular '
                  f'--imagenes {args.salida} --cols {args.cols} --filas {args.filas} --cuadro-mm {args.cuadro_mm:g}')
            return 0 if len(guardadas) >= dm.MIN_IMAGENES_ERROR else 1
        carpeta = Path(args.imagenes)
        destino = Path(args.salida) if args.salida else carpeta / 'camara_calibrada.yaml'
        if destino.exists() and not args.sobrescribir:
            print(f'error: {destino} ya existe; use --salida otra ruta o --sobrescribir', file=sys.stderr)
            return 1
        r = dm.calcular(carpeta, pat, args.modelo)
        print(dm.informe(r))
        guardar_camara(str(destino), r.parametros)
        print(f'\nguardado: {destino}')
        return 0
    except (ErrorCalibracion, ErrorYaml, dm.ht.ErrorHerramienta) as e:
        print(f'error: {e}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('\ninterrumpido', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())

