# Eventos que genera NUESTRA lógica de misión, con un formato único: una línea JSON por evento (JSONL).

from __future__ import annotations

import json
import math
import os
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Callable, Deque, Dict, List, Optional

# tipos de evento válidos
TIPOS = ('inicio', 'estado', 'entrada', 'acople', 'solicitud', 'resultado', 'rechazo', 'ignorado', 'reset', 'pit_cerrado', 'pit', 'pit_vencido',
         'vuelta', 'aviso', 'falla', 'fin', 'orden')
DURABLES = ('falla', 'fin', 'vuelta')  # estos fuerzan fsync


# Un evento de la misión
@dataclass(frozen=True)
class Evento:
    ts: float  # hora (s Unix)
    tipo: str  # tipo de evento
    estado: Optional[str] = None  # estado de la máquina
    vuelta: Optional[int] = None  # vuelta
    estacion: Optional[int] = None  # estación
    motivo: Optional[str] = None  # motivo (falla, rechazo...)
    datos: Dict[str, Any] = field(default_factory=dict)  # datos propios del tipo

    # Evento como diccionario
    def a_dict(self) -> dict:
        return {'ts': self.ts, 'tipo': self.tipo, 'estado': self.estado, 'vuelta': self.vuelta, 'estacion': self.estacion,
                'motivo': self.motivo, 'datos': self.datos}

    # Crea un Evento desde un diccionario; falla si es inválido
    @classmethod
    def desde_dict(cls, d: dict) -> 'Evento':
        if not isinstance(d, dict) or d.get('tipo') not in TIPOS or not isinstance(d.get('ts'), (int, float)) \
                or isinstance(d['ts'], bool) or not math.isfinite(d['ts']):
            raise ValueError(f'evento inválido: {d!r}')
        datos = d.get('datos') or {}
        if not isinstance(datos, dict):
            raise ValueError('datos debe ser un objeto')
        return cls(float(d['ts']), d['tipo'], d.get('estado'), d.get('vuelta'), d.get('estacion'), d.get('motivo'), datos)


# Deja un valor listo para JSON
def _limpio(x: Any) -> Any:
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {str(k): _limpio(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_limpio(v) for v in x]
    return x if x is None or isinstance(x, (bool, int, str)) else str(x)


# Guarda los eventos en memoria y en un JSONL
class RegistroEventos:
    # Fija reloj, archivo y tope en memoria
    def __init__(self, reloj_ts: Callable[[], float] = time.time, ruta: Optional[str] = None, maximo: int = 50000) -> None:
        self._reloj, self._ruta, self._f = reloj_ts, ruta, None
        self._mem: Deque[Evento] = deque(maxlen=maximo)
        self.error_escritura: Optional[str] = None
        if ruta:
            try:
                os.makedirs(os.path.dirname(os.path.abspath(ruta)), exist_ok=True)
                self._f = open(ruta, 'a', encoding='utf-8')
            except OSError as e:
                self.error_escritura = str(e)

    # Eventos en memoria
    @property
    def eventos(self) -> List[Evento]:
        return list(self._mem)

    # Añade un evento (y lo escribe si hay archivo)
    def registrar(self, tipo: str, estado: Optional[str] = None, vuelta: Optional[int] = None, estacion: Optional[int] = None,
                  motivo: Optional[str] = None, datos: Optional[dict] = None) -> Evento:
        if tipo not in TIPOS:
            raise ValueError(f'tipo de evento desconocido: {tipo!r}')
        ev = Evento(self._reloj(), tipo, estado, vuelta, estacion, motivo, _limpio(datos or {}))
        self._mem.append(ev)
        if self._f is not None:
            try:
                self._f.write(json.dumps(ev.a_dict(), separators=(',', ':'), allow_nan=False) + '\n')
                self._f.flush()
                if tipo in DURABLES:
                    os.fsync(self._f.fileno())
            except (OSError, ValueError) as e:
                self.error_escritura, self._f = str(e), None
        return ev

    # Cierra el archivo
    def cerrar(self) -> None:
        if self._f is not None:
            self._f.close()
            self._f = None


# Lee un JSONL. La última línea incompleta (corte de energía) se descarta
def leer_eventos(ruta: str) -> List[Evento]:
    with open(ruta, encoding='utf-8') as f:
        lineas = f.read().split('\n')
    if lineas and lineas[-1] == '':
        lineas.pop()
    out = []
    for i, linea in enumerate(lineas):
        try:
            out.append(Evento.desde_dict(json.loads(linea)))
        except ValueError as e:
            if i == len(lineas) - 1:
                break
            raise ValueError(f'{ruta}, línea {i + 1}: {e}') from e
    return out

