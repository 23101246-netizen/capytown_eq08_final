# Estado vivo del tablero: lo que llega del carrito, las órdenes y el JSON que lee la página.
# No depende de ROS: el nodo (`nodo_tablero.py`) y la simulación (`servidor.py --simulado`) lo alimentan.

from __future__ import annotations

import os
import threading
import time
from typing import Callable, Dict, List, Optional, Protocol, Sequence, Tuple

from carrito.granprix_carrito.eventos_mision import Evento, leer_eventos
from carrito.granprix_carrito.mision import ConfigMision
from carrito.granprix_carrito.tablero_extension.metricas import calcular

ORDENES = ('iniciar', 'estop', 'reset_carrito', 'reiniciar_vuelta', 'declarar')  # órdenes que acepta el tablero
WEB = {'estop': 'E-stop del equipo', 'reset_carrito': 'Reset carrito', 'reiniciar_vuelta': 'Reiniciar vuelta'}  # cuentan 1 por clic
DECLARABLES = {'fisica': 'Física', 'teleoperacion': 'Teleoperación', 'software': 'Software'}  # se declaran a mano
ACOPLE = ('MIDIENDO', 'ACOPLANDO', 'SOLICITANDO', 'ESPERANDO_RESULTADO')  # el carrito se está acoplando
EN_PIT = ACOPLE + ('RECALIBRANDO', 'SALIENDO')  # desde que frena hasta que arranca
ACTIVOS = ('NAVEGANDO',) + EN_PIT  # en carrera
LISTOS = ('ESPERA', 'SIN_DATOS')  # se puede pulsar «Iniciar»
VIDEO_MAX_S = 3.0  # sin cuadro nuevo en este tiempo, el video se da por perdido
TELEMETRIA_MAX_S = 2.0  # dato de v, ω o batería más viejo que esto se muestra como —


# Lo que el tablero sabe hacer en el carrito (ROS 2 o simulación)
class Acciones(Protocol):
    def iniciar(self) -> None: ...
    def estop(self) -> None: ...
    def reset_carrito(self) -> None: ...
    def reiniciar_vuelta(self) -> None: ...
    # Publica la intervención en granprix/eqNN/evento
    def publicar_intervencion(self, subtipo: str) -> None: ...


# Lee eventos.jsonl solo cuando cambia (tamaño u hora de modificación)
class LectorEventos:
    # Guarda la ruta
    def __init__(self, ruta: str) -> None:
        self.ruta, self._firma, self._eventos, self.error = ruta, None, [], None

    # Eventos actuales ([] si el archivo aún no existe)
    def __call__(self) -> List[Evento]:
        try:
            st = os.stat(self.ruta)
        except OSError:
            self._firma, self._eventos = None, []
            return []
        firma = (st.st_size, st.st_mtime_ns)
        if firma != self._firma:
            try:
                self._eventos, self.error = leer_eventos(self.ruta), None
            except (OSError, ValueError) as e:  # se queda con lo último bueno
                self.error = str(e)
            self._firma = firma
        return self._eventos


# Índice del último «Reset carrito»: la misión empieza de nuevo ahí
def _corte(eventos: Sequence[Evento]) -> int:
    for i in range(len(eventos) - 1, -1, -1):
        e = eventos[i]
        if e.tipo == 'orden' and e.datos.get('orden') == 'reset_carrito':
            return i
    return 0


# Reintentos del pit en curso (rechazos desde que el carrito frenó)
def reintentos_pit_actual(eventos: Sequence[Evento]) -> int:
    n = 0
    for e in reversed(eventos):
        if e.tipo == 'rechazo':
            n += 1
        elif e.tipo == 'estado' and e.estado == 'MIDIENDO' and e.datos.get('de') in ('NAVEGANDO', 'ESPERA'):
            return n
        elif e.tipo == 'estado' and e.estado not in EN_PIT:
            return 0
    return n


# Bandera que muestra el tablero (verde, amarilla, roja, cuadros o None)
def bandera_tablero(estado: str, estop: bool, bandera_rc: Optional[str], reintento: bool) -> Optional[str]:
    if estop or bandera_rc == 'roja':
        return 'roja'
    if estado == 'FIN':
        return 'cuadros'
    if estado in ACTIVOS:
        return 'amarilla' if reintento else 'verde'
    return None


# Estado de una estación con los nombres de la guía
# (falla_en_pit: la FALLA llegó con el carrito en la estación, no camino a ella)
def estado_estacion(n: int, estado: str, estacion_actual: Optional[int], estado_rc: Optional[str], reintento: bool,
                    falla_en_pit: bool = True) -> str:
    aqui = estacion_actual == n
    if estado_rc == 'OFFLINE' or (aqui and estado == 'FALLA' and falla_en_pit):
        return 'falla'
    if aqui and estado in EN_PIT and reintento:
        return 'reintento'
    if estado_rc == 'CAMBIANDO':
        return 'intercambiando'
    if aqui and estado in ACOPLE:
        return 'acoplando'
    return 'libre'


# Entradas automáticas de la bitácora (no cuentan como intervención)
def _bitacora_auto(eventos: Sequence[Evento]) -> List[dict]:
    out = []
    for e in eventos:
        if e.tipo == 'rechazo':
            out.append({'ts': e.ts, 'tipo': 'reintento', 'origen': 'auto', 'descripcion': f'Reintento de acople E{e.estacion}', 'cuenta': False})
        elif e.tipo == 'vuelta':
            n = e.datos.get('numero')
            ok = len(e.datos.get('estaciones') or []) == 4
            out.append({'ts': e.ts, 'tipo': 'vuelta', 'origen': 'auto', 'descripcion': f'Vuelta {n} {"válida" if ok else "NO válida"}', 'cuenta': False})
        elif e.tipo == 'falla':
            out.append({'ts': e.ts, 'tipo': 'falla', 'origen': 'auto', 'descripcion': f'FALLA: {e.motivo}', 'cuenta': False})
        elif e.tipo == 'fin':
            out.append({'ts': e.ts, 'tipo': 'fin', 'origen': 'auto', 'descripcion': 'Misión completa', 'cuenta': False})
    return out


# Estado vivo del tablero (seguro entre hilos)
class Tablero:
    # Fija acciones, misión, fuente de eventos y reloj
    def __init__(self, acciones: Acciones, eventos: Callable[[], List[Evento]], cfg: ConfigMision = ConfigMision(),
                 reloj: Callable[[], float] = time.time, fuente: str = 'en_vivo', ritmo: float = 1.0) -> None:
        self.acciones, self._eventos, self.cfg, self.reloj, self.fuente, self.ritmo = acciones, eventos, cfg, reloj, fuente, ritmo
        self._lock = threading.RLock()
        self.v = self.w = self.bateria_v = self.bateria_cruda = None
        self._t_mov = self._t_bat = None
        self.bandera_rc: Optional[str] = None  # la de Race Control (verde o roja)
        self.turno: Optional[bool] = None
        self.enlace: Optional[bool] = None
        self.estaciones_rc: Dict[int, str] = {}  # LIBRE, ESPERANDO, CAMBIANDO, LISTA, OFFLINE
        self.estop = False
        self.intervenciones: List[dict] = []  # las del tablero (web y declaradas)
        self.avisos: List[Tuple[float, str]] = []  # problemas al ejecutar órdenes
        self._jpeg: Optional[bytes] = None
        self._t_jpeg: Optional[float] = None
        self.clientes_video = 0

    # ---- entradas (las llama el nodo o la simulación)

    # Velocidades medidas (m/s, rad/s)
    def movimiento(self, v: float, w: float) -> None:
        with self._lock:
            self.v, self.w, self._t_mov = float(v), float(w), self.reloj()

    # Batería: valor crudo y en voltios (si se conoce la escala)
    def bateria(self, cruda: float, voltios: Optional[float]) -> None:
        with self._lock:
            self.bateria_cruda, self.bateria_v, self._t_bat = float(cruda), voltios, self.reloj()

    # Turno, bandera, enlace o estado de una estación
    def entrada(self, turno: Optional[bool] = None, bandera: Optional[str] = None, enlace: Optional[bool] = None,
                estacion: Optional[Tuple[int, str]] = None) -> None:
        with self._lock:
            if turno is not None:
                self.turno = bool(turno)
            if bandera is not None:
                self.bandera_rc = bandera
            if enlace is not None:
                self.enlace = bool(enlace)
            if estacion is not None:
                self.estaciones_rc[int(estacion[0])] = estacion[1]

    # Último cuadro de video ya en JPEG
    def cuadro(self, jpeg: bytes) -> None:
        with self._lock:
            self._jpeg, self._t_jpeg = jpeg, self.reloj()

    # (jpeg, hora) del último cuadro, o (None, None)
    def ultimo_cuadro(self) -> Tuple[Optional[bytes], Optional[float]]:
        with self._lock:
            return self._jpeg, self._t_jpeg

    # Anota un problema para mostrarlo en la página
    def aviso(self, texto: str) -> None:
        with self._lock:
            self.avisos = (self.avisos + [(self.reloj(), texto)])[-5:]

    # ---- órdenes

    # Eventos de la misión desde el último «Reset carrito» y todos
    def _leer(self) -> Tuple[List[Evento], List[Evento]]:
        todos = self._eventos()
        return todos[_corte(todos):], todos

    # True si la tanda ya empezó (desde ahí se cuentan las intervenciones)
    def _empezo(self, todos: Sequence[Evento]) -> bool:
        return any(e.tipo == 'inicio' for e in todos) or any(i['tipo'] == 'inicio' for i in self.intervenciones)

    # Ejecuta una orden; devuelve (aceptada, mensaje)
    def orden(self, nombre: str, subtipo: Optional[str] = None) -> Tuple[bool, str]:
        if nombre not in ORDENES:
            return False, f'orden desconocida: {nombre!r}'
        with self._lock:
            evs, todos = self._leer()
            estado = calcular(evs, self.cfg)['estado']['estado'] if evs else 'SIN_DATOS'
            if nombre == 'iniciar':
                if self.turno is not True:
                    return False, 'sin turno: «Iniciar» solo se habilita cuando Race Control da el turno'
                if self.estop:
                    return False, 'E-stop activo: usa «Reset carrito» o «Reiniciar vuelta» primero'
                if estado not in LISTOS:
                    return False, f'la misión está en {estado}: no se puede iniciar'
            if nombre == 'declarar' and subtipo not in DECLARABLES:
                return False, f'tipo de intervención desconocido: {subtipo!r}'
            try:
                if nombre != 'declarar':
                    getattr(self.acciones, nombre)()
            except Exception as e:  # la orden no salió: se dice, no se cuenta
                return False, f'la orden {nombre} no se pudo enviar: {e}'
            if nombre == 'estop':
                self.estop = True
            elif nombre in ('reset_carrito', 'reiniciar_vuelta'):
                self.estop = False
            cuenta = nombre in WEB or nombre == 'declarar'
            empezo = self._empezo(todos)
            if nombre == 'iniciar':
                self._anotar('inicio', 'web', '«Iniciar» (no cuenta)', False)
                return True, 'misión iniciada'
            sub = 'web' if nombre in WEB else subtipo
            desc = WEB.get(nombre) or f'Intervención {DECLARABLES[subtipo].lower()} declarada'
            if cuenta and empezo:
                self._anotar(sub, 'web' if nombre in WEB else 'equipo', desc, True)
                try:
                    self.acciones.publicar_intervencion(sub)
                except Exception as e:
                    self.aviso(f'no se pudo publicar la intervención en evento: {e}')
                return True, f'{desc}: cuenta como 1 intervención'
            self._anotar(sub, 'web' if nombre in WEB else 'equipo', desc + ' (antes del inicio, no cuenta)', False)
            return True, f'{desc} (antes del inicio: no cuenta)'

    # Añade una entrada a la bitácora del tablero
    def _anotar(self, tipo: str, origen: str, descripcion: str, cuenta: bool) -> None:
        self.intervenciones.append({'ts': self.reloj(), 'tipo': tipo, 'origen': origen, 'descripcion': descripcion, 'cuenta': cuenta})

    # ---- salida

    # Lo que lee la página (datos.json)
    def paquete(self) -> dict:
        with self._lock:
            ahora = self.reloj()
            evs, todos = self._leer()
            contador = sum(1 for i in self.intervenciones if i['cuenta'])
            m = calcular(evs, self.cfg, intervenciones=contador, ahora=ahora)
            est = m['estado']
            estado, actual = est['estado'], est['estacion']
            reintento = reintentos_pit_actual(evs) > 0
            ult = next((e for e in reversed(evs) if e.tipo == 'estado'), None)
            falla_en_pit = ult is not None and ult.estado == 'FALLA' and ult.datos.get('de') in EN_PIT
            t0 = next((e.ts for e in todos if e.tipo == 'inicio'), None)
            t_fin = next((e.ts for e in reversed(evs) if e.tipo == 'fin'), None) if estado == 'FIN' else None
            crono = None if t0 is None else max(0.0, (t_fin if t_fin is not None else ahora) - t0)
            por = {s['estacion']: s for s in m['estaciones']}
            estaciones = []
            for n in (1, 2, 3, 4):
                s = por.get(n, {})
                estaciones.append({'estacion': n, 'estado': estado_estacion(n, estado, actual, self.estaciones_rc.get(n), reintento, falla_en_pit),
                                   'estado_rc': self.estaciones_rc.get(n), 't_pit_s': s.get('t_pit_s'), 'err_pos_pre_cm': s.get('err_pos_pre_cm'),
                                   'err_pos_post_cm': s.get('err_pos_post_cm'), 'valido': s.get('valido')})
            fresco = lambda t: t is not None and ahora - t <= TELEMETRIA_MAX_S  # noqa: E731
            _, t_jpeg = self._jpeg, self._t_jpeg
            bitacora = sorted(self.intervenciones + _bitacora_auto(evs), key=lambda x: x['ts'], reverse=True)[:40]
            return {
                'fuente': self.fuente, 'servidor': True, 'generado': ahora, 'ritmo': self.ritmo, 'metricas': m,
                'cronometro': {'t_inicio': t0, 's': crono, 'corriendo': t0 is not None and estado != 'FIN', 'tanda_max_s': self.cfg.tiempos.tanda_max_s},
                'control': {'puede_iniciar': self.turno is True and not self.estop and estado in LISTOS, 'estop': self.estop},
                'telemetria': {'v': self.v if fresco(self._t_mov) else None, 'w': self.w if fresco(self._t_mov) else None,
                               'bateria': self.bateria_v if fresco(self._t_bat) else None,
                               'bateria_cruda': self.bateria_cruda if fresco(self._t_bat) else None,
                               'latencia_ms': None, 'video': 'video.mjpg' if t_jpeg is not None and ahora - t_jpeg <= VIDEO_MAX_S else None},
                'banderas': {'bandera': bandera_tablero(estado, self.estop, self.bandera_rc, reintento), 'bandera_rc': self.bandera_rc,
                             'turno': self.turno, 'enlace': self.enlace, 'reintento': reintento,
                             'estaciones': {str(e['estacion']): e['estado'] for e in estaciones}},
                'estaciones': estaciones,
                'intervenciones': {'contador': contador, 'bitacora': bitacora},
                'avisos': [{'ts': t, 'texto': x} for t, x in self.avisos if ahora - t <= 30.0],
                'evidencia': None,
            }
