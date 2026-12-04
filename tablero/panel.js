'use strict';
// Tablero de Pits: lee datos.json cada 0.5 s (2 Hz) y manda las órdenes a POST orden. No decide nada por su cuenta.
const P = new URLSearchParams(location.search);  // parámetros de la URL
const FUENTE = P.get('fuente') || 'datos/datos.json';  // archivo de datos (?fuente=)
const CADA = Math.max(250, Math.min(500, Number(P.get('cada')) || 500));  // refresco en ms: nunca más lento que 2 Hz
const TERMINALES = ['FIN', 'FALLA'];  // estados que terminan la misión
const BANDERAS = { verde: 'VERDE', amarilla: 'AMARILLA', roja: 'ROJA', cuadros: 'A CUADROS' };  // texto de cada bandera
const $ = (id) => document.getElementById(id);  // atajo para getElementById
const el = (tag, cls, txt) => { const e = document.createElement(tag); if (cls) e.className = cls; if (txt !== undefined) e.textContent = txt; return e; };  // crea un elemento
const num = (x) => typeof x === 'number' && Number.isFinite(x);  // true si es un número finito
const fmt = (x, d = 1, u = '') => (num(x) ? x.toFixed(d) + u : '—');  // número con decimales y unidad; — si falta
const tiempo = (s) => (num(s) ? `${Math.floor(s / 60)}:${(s % 60).toFixed(1).padStart(4, '0')}` : '—');  // segundos -> m:ss.s
const reloj = (s) => (num(s) ? `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(Math.floor(s % 60)).padStart(2, '0')}` : '—');  // s -> mm:ss
const vaciar = (n) => { while (n.firstChild) n.removeChild(n.firstChild); };  // borra los hijos de un nodo

let ultimo = null;  // últimos datos recibidos
let recibido = 0;  // performance.now() de la última respuesta buena
let latencia = null;  // ida y vuelta de la última petición (ms)
let enCuenta = false;  // cuenta regresiva en curso

// pinta pares clave-valor en un nodo
function kv(nodo, filas) {
  vaciar(nodo);
  for (const [k, v, cls] of filas) { nodo.appendChild(el('span', '', k)); nodo.appendChild(el('span', cls || '', v)); }
}

let avisoLocal = { texto: '', hasta: 0 };  // aviso propio del navegador (órdenes, conexión)

// muestra u oculta el aviso rojo
function mostrarAviso(texto) { const a = $('aviso'); a.hidden = !texto; a.textContent = texto || ''; }

// fija un aviso propio durante s segundos ('' lo borra)
function aviso(texto, s = 8) { avisoLocal = { texto, hasta: performance.now() + s * 1000 }; mostrarAviso(texto); }

// clase CSS según el estado de la misión
function claseEstado(e) { return e === 'FALLA' ? 'mal' : e === 'FIN' ? 'ok' : e === 'ESPERA' || e === 'SIN_DATOS' ? '' : 'activo'; }

// cabecera, marcador y bandera
function cabecera(d, m) {
  const f = $('fuente');
  f.textContent = d.fuente === 'simulado' ? 'DATOS SIMULADOS' : d.fuente === 'registro' ? 'REPASO DE UN REGISTRO' : 'EN VIVO';
  f.className = 'chip ' + (d.fuente === 'en_vivo' ? 'ok' : 'aviso-c');
  const e = $('estado');
  e.textContent = m.estado.estado + (m.estado.motivo && m.estado.estado === 'FALLA' ? ` · ${m.estado.motivo}` : '');
  e.className = 'chip grande ' + claseEstado(m.estado.estado);
  const b = (d.banderas || {}).bandera;
  for (const n of [$('bandera-chip'), $('bandera-txt')]) { n.textContent = BANDERAS[b] || '—'; n.className = n.id === 'bandera-chip' ? 'bandera-chip b-' + (b || 'nada') : 'b-txt-' + (b || 'nada'); }
  $('vuelta').textContent = `${Math.min(m.estado.vuelta || 0, m.mision.vueltas_total)}/${m.mision.vueltas_total}`;
  const n = String((d.intervenciones || {}).contador || 0);
  $('interv').textContent = n; $('interv-grande').textContent = n;
  const es = $('estop');
  es.classList.toggle('activo-estop', !!(d.control && d.control.estop));
}

// cronómetro: avanza entre lecturas con el reloj del navegador (el del Pi5 puede estar desfasado)
function pintarCrono() {
  const c = ultimo && ultimo.cronometro;
  if (!c || !num(c.s)) { $('crono').textContent = '00:00.0'; return; }
  const s = c.s + (c.corriendo ? ((performance.now() - recibido) / 1000) * (ultimo.ritmo || 1) : 0);
  $('crono').textContent = `${reloj(s)}.${Math.floor((s * 10) % 10)}`;
  $('crono').className = num(c.tanda_max_s) && s > c.tanda_max_s ? 'mal' : '';
}

// color F1 de un sector: morado = mejor de la tanda, verde = mejor personal en ese momento, amarillo = más lento
function colorSector(vueltas, n, i) {
  const v = vueltas[n].sectores[i];
  if (!num(v)) return '';
  const todos = vueltas.map((x) => x.sectores[i]).filter(num);
  if (v <= Math.min(...todos)) return 'morado';
  const antes = vueltas.slice(0, n).map((x) => x.sectores[i]).filter(num);
  return !antes.length || v < Math.min(...antes) ? 'verde' : 'amarillo';
}

// bloque de cronometraje: resumen y tabla de vueltas
function cronometraje(m) {
  const c = m.cronometraje;
  kv($('crono-resumen'), [['Vuelta', `${Math.min(m.estado.vuelta || 0, m.mision.vueltas_total)}/${m.mision.vueltas_total}`], ['Última', tiempo(c.ultima)],
    ['Mejor', tiempo(c.mejor)], ['Delta', num(c.delta) ? (c.delta >= 0 ? '+' : '−') + Math.abs(c.delta).toFixed(1) + ' s' : '—']]);
  const t = $('vueltas');
  vaciar(t);
  const cab = el('tr');
  for (const h of ['Vuelta', 'Tiempo', 'E1→E2', 'E2→E3', 'E3→E4', 'E4→E1']) cab.appendChild(el('th', '', h));
  t.appendChild(cab);
  c.vueltas.forEach((v, n) => {
    const fila = el('tr');
    fila.appendChild(el('td', '', `${v.numero}${v.valida ? '' : ' ✗'}`));
    fila.appendChild(el('td', '', tiempo(v.duracion)));
    v.sectores.forEach((s, i) => fila.appendChild(el('td', colorSector(c.vueltas, n, i), tiempo(s))));
    t.appendChild(fila);
  });
}

// bloque de estaciones (libre, acoplando, intercambiando, reintento, falla)
function estaciones(d, m) {
  const g = $('est-grid');
  vaciar(g);
  const lista = d.estaciones || [];
  for (let n = 1; n <= 4; n++) {
    const s = lista.find((x) => x.estacion === n) || {};
    const estado = s.estado || ((d.banderas || {}).estaciones || {})[n] || '—';
    const caja = el('div', 'est e-' + estado + (m.estado.estacion === n && !TERMINALES.includes(m.estado.estado) ? ' actual' : ''));
    caja.appendChild(el('b', '', `E${n}`));
    caja.appendChild(el('span', 'est-estado', estado));
    caja.appendChild(el('span', num(s.t_pit_s) && s.t_pit_s > m.pits.limite_s ? 'lento' : '', `pit ${fmt(s.t_pit_s, 1, ' s')}`));
    caja.appendChild(el('span', '', `error ${fmt(s.err_pos_pre_cm, 1)} → ${fmt(s.err_pos_post_cm, 1, ' cm')}`));
    g.appendChild(caja);
  }
}

// bloque del carrito: pieza, escalas, v, ω, batería, latencia y video
function carrito(d, m) {
  const t = d.telemetria || {};
  const bat = num(t.bateria) ? `${t.bateria.toFixed(1)} V (crudo ${fmt(t.bateria_cruda, 0)})` : num(t.bateria_cruda) ? `crudo ${fmt(t.bateria_cruda, 0)}` : '—';
  kv($('carrito-kv'), [['Pieza a bordo', m.estado.pieza || 'ninguna'], ['Escala distancia', fmt(m.estado.cd, 3)], ['Escala giro', fmt(m.estado.ca, 3)],
    ['v', fmt(t.v, 2, ' m/s')], ['ω', fmt(t.w, 2, ' rad/s')], ['Batería', bat], ['Latencia', num(latencia) ? `${latencia.toFixed(0)} ms` : '—']]);
  const img = $('video');
  if (t.video && d.servidor) {
    if (!img.getAttribute('src')) img.src = t.video;
    img.hidden = false; $('video-nota').hidden = true;
  } else {
    if (img.getAttribute('src')) img.removeAttribute('src');  // corta el video y libera al Pi5
    img.hidden = true; $('video-nota').hidden = false;
    $('video-nota').textContent = d.servidor ? 'sin video (la cámara no publica)' : 'sin video en el modo de archivo';
  }
}

// bloque de banderas: la del tablero, la de Race Control, turno y enlace
function banderas(d) {
  const b = d.banderas || {};
  kv($('banderas-kv'), [['Bandera', BANDERAS[b.bandera] || '—', 'b-txt-' + (b.bandera || 'nada')], ['Race Control', b.bandera_rc || '—', b.bandera_rc === 'roja' ? 'mal' : ''],
    ['Turno', b.turno === true ? 'autorizado' : b.turno === false ? 'NO autorizado' : '—', b.turno ? 'ok' : ''],
    ['Enlace', b.enlace === true ? 'vivo' : b.enlace === false ? 'PERDIDO' : '—', b.enlace === false ? 'mal' : ''],
    ['E-stop', d.control && d.control.estop ? 'ACTIVO' : 'no', d.control && d.control.estop ? 'mal' : '']]);
}

// hora de una entrada de la bitácora: mm:ss desde el inicio, o «antes»
function horaBitacora(d, ts) {
  const t0 = d.cronometro && d.cronometro.t_inicio;
  return num(t0) && ts >= t0 ? reloj(ts - t0) : 'antes';
}

// bloque de intervenciones: bitácora con hora, tipo y origen
function intervenciones(d) {
  const i = d.intervenciones || { contador: 0, bitacora: [] };
  const ul = $('bitacora');
  vaciar(ul);
  for (const x of i.bitacora) {
    const li = el('li', x.cuenta ? 'suma' : '');
    li.appendChild(el('span', 'mono', horaBitacora(d, x.ts) + ' '));
    li.appendChild(el('span', '', `${x.descripcion} (${x.origen})`));
    li.appendChild(el('span', 'tipo', x.cuenta ? `${x.tipo} · +1` : x.tipo));
    ul.appendChild(li);
  }
  if (!i.bitacora.length) ul.appendChild(el('li', 'tenue', 'sin registros todavía'));
}

// bloque de pits: tiempos, errores y reducción
function pits(m) {
  const p = m.pits, r = p.reduccion, e = m.escalas, ru = m.rubrica_estimada;
  kv($('pits-kv'), [['Pits', `${m.mision.pits_validos}/${m.mision.pits} válidos (de ${m.mision.pits_esperados})`], ['Tiempo medio / máx.', `${fmt(p.t_medio_s)} / ${fmt(p.t_max_s)} s`],
    [`Más de ${p.limite_s} s`, String(p.lentos), p.lentos ? 'aviso-c' : ''], ['Con corrección', String(p.con_correccion)], ['Reintentos', String(p.reintentos)],
    ['Error antes (media / p95)', `${fmt(p.err_pos_pre_cm.media)} / ${fmt(p.err_pos_pre_cm.p95)} cm`], ['Error después', `${fmt(p.err_pos_post_cm.media)} / ${fmt(p.err_pos_post_cm.p95)} cm`],
    ['Error menor tras el pit', r ? `${r.mejoran}/${r.n} (${(r.fraccion * 100).toFixed(0)} %)` : '—', r ? (r.cumple ? 'ok' : 'mal') : ''],
    ['Escalas convergen', e.convergio ? 'sí' : 'no', e.convergio ? 'ok' : ''], ['Vueltas válidas', `${m.mision.vueltas_validas}/${m.mision.vueltas_total}`],
    ['Puntos (estimación)', `tanda ${ru.tanda_pts}/4 · pieza ${ru.pieza_pts}/3`]]);
}

// bloque del verificador de evidencias
function evidencia(d) {
  const ev = d.evidencia, ul = $('evidencia-lista');
  vaciar(ul);
  if (!ev) {
    kv($('evidencia-kv'), [['Estado', 'sin verificar']]);
    ul.appendChild(el('li', 'tenue', 'python3 evidencia/verificar_evidencias.py CARPETA --json informe.json'));
    return;
  }
  kv($('evidencia-kv'), [['Estado', ev.ok ? 'COMPLETA' : 'INCOMPLETA', ev.ok ? 'ok' : 'mal'], ['Fallas / avisos', `${ev.fallas} / ${ev.avisos}`]]);
  for (const h of ev.hallazgos.filter((x) => x.nivel !== 'OK').slice(0, 14)) ul.appendChild(el('li', h.nivel, `${h.nivel} ${h.item}: ${h.detalle}`));
}

// últimos eventos de la misión
function eventos(d, m) {
  const ul = $('eventos-lista');
  vaciar(ul);
  for (const e of m.eventos_recientes.slice().reverse().slice(0, 18)) {
    const dato = e.motivo || (e.datos && (e.datos.texto || e.datos.campo || e.datos.orden || e.datos.de)) || '';
    ul.appendChild(el('li', e.tipo === 'falla' ? 'FALLA' : '', `${horaBitacora(d, e.ts)}  ${e.tipo}  ${e.estado || ''} ${e.estacion ? 'E' + e.estacion : ''}  ${dato}`));
  }
}

// botones según el turno y el modo
function controles(d) {
  const c = d.control || {};
  $('b-iniciar').disabled = !d.servidor || !c.puede_iniciar || enCuenta;
  for (const b of document.querySelectorAll('[data-confirmar]')) b.disabled = !d.servidor;
  $('ctrl-nota').textContent = !d.servidor ? 'Modo archivo: los botones no mandan órdenes. En el carrito: http://IP:8080'
    : c.estop ? 'E-stop activo: «Reset carrito» o «Reiniciar vuelta» para seguir (cada uno cuenta 1 intervención).'
    : c.puede_iniciar ? 'Turno dado: «Iniciar» hace la cuenta 3-2-1 y arranca.' : '«Iniciar» se habilita solo con el turno de Race Control y la misión en espera.';
}

// pinta todos los bloques
function pintar(d) {
  const m = d.metricas;
  cabecera(d, m); cronometraje(m); estaciones(d, m); carrito(d, m); banderas(d); intervenciones(d); pits(m); evidencia(d); eventos(d, m); controles(d);
  const av = (d.avisos || []).slice(-1)[0];
  mostrarAviso(performance.now() < avisoLocal.hasta && avisoLocal.texto ? avisoLocal.texto : av ? av.texto : '');
}

// lee los datos (fetch, o datos.js con doble clic)
async function cargar() {
  if (location.protocol === 'file:' && window.DATOS) return window.DATOS;
  const t = performance.now();
  try {
    const r = await fetch(FUENTE + (FUENTE.includes('?') ? '&' : '?') + 't=' + Date.now(), { cache: 'no-store' });
    if (!r.ok) throw new Error('HTTP ' + r.status);
    const d = await r.json();
    latencia = performance.now() - t;
    return d;
  } catch (e) {
    if (window.DATOS) return window.DATOS;
    throw e;
  }
}

// envía una orden al carrito
async function orden(nombre, extra) {
  if (!ultimo || !ultimo.servidor) { aviso('Modo archivo: este panel no manda órdenes. Ábrelo desde el carrito: http://IP:8080'); return false; }
  try {
    const r = await fetch('orden', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ orden: nombre, ...(extra || {}) }) });
    const j = await r.json().catch(() => ({}));
    if (!r.ok || !j.ok) throw new Error(j.mensaje || 'HTTP ' + r.status);
    aviso('');
    return true;
  } catch (e) { aviso(`La orden "${nombre}" NO se ejecutó: ${e.message}`); return false; }
}

// cuenta regresiva 3-2-1 y luego «Iniciar»; el E-stop la cancela
async function iniciarConCuenta() {
  if (enCuenta) return;
  enCuenta = true;
  $('b-iniciar').disabled = true;
  const c = $('cuenta');
  c.hidden = false;
  for (const n of ['3', '2', '1']) {
    c.textContent = n;
    await new Promise((ok) => setTimeout(ok, 1000));
    if (!enCuenta) { c.hidden = true; return; }
  }
  c.textContent = '¡YA!';
  await orden('iniciar');
  setTimeout(() => { c.hidden = true; }, 600);
  enCuenta = false;
}

// botones que cuentan como intervención: piden un segundo clic en 4 s
function conConfirmacion(b, accion) {
  b.addEventListener('click', async () => {
    if (b.dataset.armado) { delete b.dataset.armado; b.textContent = b.dataset.texto; await accion(); return; }
    b.dataset.texto = b.textContent; b.dataset.armado = '1';
    b.textContent = '¿Seguro? Cuenta 1 intervención';
    setTimeout(() => { if (b.dataset.armado) { delete b.dataset.armado; b.textContent = b.dataset.texto; } }, 4000);
  });
}

$('b-iniciar').addEventListener('click', iniciarConCuenta);
$('estop').addEventListener('click', () => { enCuenta = false; $('cuenta').hidden = true; orden('estop'); });  // sin confirmación: es una parada
for (const b of document.querySelectorAll('[data-orden][data-confirmar]')) conConfirmacion(b, () => orden(b.dataset.orden));
conConfirmacion($('b-declarar'), () => orden('declarar', { subtipo: $('subtipo').value }));

// refresca el panel cada CADA ms y avisa si se pierde el carrito
async function ciclo() {
  try {
    const d = await cargar();
    ultimo = d; recibido = performance.now();
    pintar(d);
  } catch (e) {
    const s = recibido ? ((performance.now() - recibido) / 1000).toFixed(0) : '?';
    aviso(`SIN CONEXIÓN con el carrito (hace ${s} s): lo mostrado puede no ser el estado real. ${e.message}`, 1);
  }
  setTimeout(ciclo, CADA);
}
setInterval(pintarCrono, 100);
ciclo();
