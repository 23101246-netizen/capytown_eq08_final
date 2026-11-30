#!/usr/bin/env bash
# Prepara el entorno de desarrollo en la PC (.venv y dependencias).

# se detiene ante cualquier error
set -eu
# raíz del repositorio
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# intérprete: PYTHON o python3
PY=${PYTHON:-python3}
# exige Python 3.10 o superior
"$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)' \
  || { echo "ERROR: se necesita Python 3.10 o superior (hay $("$PY" --version 2>&1))"; exit 1; }
# crea el entorno virtual si no existe
[ -d .venv ] || "$PY" -m venv .venv
# lo activa
source .venv/bin/activate
# actualiza pip
python -m pip install -q --upgrade pip
# instala las dependencias de desarrollo
python -m pip install -q -r requirements-dev.txt
# con --vision: dependencias de visión
case " $* " in *" --vision "*) python -m pip install -q -r requirements-vision.txt ;; esac
# con --pc-race: instala Race Control
if case " $* " in *" --pc-race "*) true ;; *) false ;; esac; then
  "$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 12) else 1)' \
    || { echo "AVISO: pc-race pide Python 3.12 o superior; no se instala."; }
  python -c 'import sys; sys.exit(0 if sys.version_info >= (3, 12) else 1)' \
    && python -m pip install -q -e "vendor/granprix/pc-race[dev]"
fi
# instrucciones de uso
echo "Entorno listo. Activar con:  source .venv/bin/activate"
echo "Probar con:  bash scripts/ejecutar_pruebas.sh"
