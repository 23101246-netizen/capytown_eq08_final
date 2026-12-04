#!/usr/bin/env bash
# Ejecuta las pruebas de software del repositorio.

# falla si se usa una variable sin definir
set -u
# va a la raíz del repositorio
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
# 0 = todo bien; 1 = alguna carpeta falló
rc=0
# carpetas de pruebas
for d in tests/roscar tests/integracion tests/geometria_dock tests/estacion tests/jetcobot tests/carrito tests/tablero tests/evidencia tests/comun tests/vision; do
  [ -d "$d" ] || continue  # omite carpetas que no existen
  echo "=== $d"
  # corre las pruebas y muestra las últimas líneas
  python3 -m unittest discover -s "$d" -v 2>&1 | tail -n 6
  # marca fallo si unittest falló
  [ "${PIPESTATUS[0]}" -eq 0 ] || rc=1
done
# resumen y código de salida
[ "$rc" -eq 0 ] && echo "TODO OK" || echo "HAY FALLAS"
exit $rc
