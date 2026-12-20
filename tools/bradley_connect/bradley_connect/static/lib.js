// Shared pieces: the API, a small DOM builder, formatting and units, icons, dialogs, menus, toasts and canvas helpers.
// Data from the server only ever reaches the page as text (textContent), never as HTML.

// ---- API ------------------------------------------------------------------------------------------------------------
export class ApiError extends Error {
  constructor(message, status) { super(message); this.status = status; }
}

export async function api(path, { method = 'GET', body, signal } = {}) {
  const opts = { method, headers: {}, credentials: 'same-origin', signal };
  if (method !== 'GET' && method !== 'HEAD') opts.headers['X-Requested-With'] = 'bradley-connect';
  if (body !== undefined) {
    opts.headers['Content-Type'] = 'application/json';
    opts.body = JSON.stringify(body);
  }
  const res = await fetch(path, opts);
  if (res.status === 401) {
    // the session cookie comes with the page; reload once to get it (never in a loop)
    let last = 0;
    try { last = Number(sessionStorage.getItem('bc.reauth') || 0); } catch { /* storage off */ }
    if (Date.now() - last > 30000) {
      try { sessionStorage.setItem('bc.reauth', String(Date.now())); } catch { /* storage off */ }
      location.reload();
    }
    throw new ApiError('Signing in again…', 401);
  }
  let data = null;
  try { data = await res.json(); } catch { /* empty or not JSON */ }
  if (!res.ok) throw new ApiError((data && data.error) || `${res.status} ${res.statusText}`, res.status);
  return data;
}

export function qs(params) {
  const out = new URLSearchParams();
  for (const [k, v] of Object.entries(params)) {
    if (v !== undefined && v !== null && v !== false && v !== '') out.set(k, v === true ? '1' : String(v));
  }
  const s = out.toString();
  return s ? `?${s}` : '';
}

// ---- DOM --------------------------------------------------------------------------------------------------------------
const SVG_NS = 'http://www.w3.org/2000/svg';
const SVG_TAGS = new Set(['svg', 'path', 'circle', 'rect', 'line', 'polyline', 'g', 'defs', 'linearGradient', 'stop', 'text']);

export function h(tag, attrs, ...children) {
  const el = SVG_TAGS.has(tag) ? document.createElementNS(SVG_NS, tag) : document.createElement(tag);
  if (attrs) {
    for (const [k, v] of Object.entries(attrs)) {
      if (v === undefined || v === null || v === false) continue;
      if (k === 'class') el.setAttribute('class', Array.isArray(v) ? v.filter(Boolean).join(' ') : v);
      else if (k === 'style' && typeof v === 'object') {
        for (const [p, x] of Object.entries(v)) {
          if (p.startsWith('--')) el.style.setProperty(p, x); else el.style[p] = x;  // custom properties need setProperty
        }
      }
      else if (k === 'icon') el.append(icon(v));
      else if (k === 'text') el.textContent = v;
      else if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2).toLowerCase(), v);
      else if (k === 'value' && 'value' in el) el.value = v;
      else el.setAttribute(k, v === true ? '' : v);
    }
  }
  append(el, children);
  return el;
}

function append(el, children) {
  for (const c of children) {
    if (c === undefined || c === null || c === false) continue;
    if (Array.isArray(c)) append(el, c);
    else el.append(c instanceof Node ? c : document.createTextNode(String(c)));
  }
}

export const $ = (sel, root = document) => root.querySelector(sel);
export const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];

// ---- icons (fixed strings, 24x24, stroke) ---------------------------------------------------------------------------------
const ICONS = {
  play: '<path d="M7 4.6v14.8a.8.8 0 0 0 1.2.7l11.6-7.4a.8.8 0 0 0 0-1.4L8.2 3.9A.8.8 0 0 0 7 4.6z" fill="currentColor" stroke="none"/>',
  pause: '<rect x="6" y="4.5" width="4" height="15" rx="1.2" fill="currentColor" stroke="none"/><rect x="14" y="4.5" width="4" height="15" rx="1.2" fill="currentColor" stroke="none"/>',
  back: '<path d="M3.5 12a8.5 8.5 0 1 0 2.6-6.1L3.5 8.5"/><path d="M3.5 3.5v5h5"/><path d="M10 10v5M13 10.5c0-.3.3-.5.6-.5h.8c.3 0 .6.2.6.5v4c0 .3-.3.5-.6.5h-.8c-.3 0-.6-.2-.6-.5z" stroke-width="1.6"/>',
  fwd: '<path d="M20.5 12a8.5 8.5 0 1 1-2.6-6.1l2.6 2.6"/><path d="M20.5 3.5v5h-5"/><path d="M9 10v5M12 10.5c0-.3.3-.5.6-.5h.8c.3 0 .6.2.6.5v4c0 .3-.3.5-.6.5h-.8c-.3 0-.6-.2-.6-.5z" stroke-width="1.6"/>',
  expand: '<path d="M8 3H5a2 2 0 0 0-2 2v3M21 8V5a2 2 0 0 0-2-2h-3M3 16v3a2 2 0 0 0 2 2h3M16 21h3a2 2 0 0 0 2-2v-3"/>',
  shrink: '<path d="M8 3v3a2 2 0 0 1-2 2H3M21 8h-3a2 2 0 0 1-2-2V3M3 16h3a2 2 0 0 1 2 2v3M16 21v-3a2 2 0 0 1 2-2h3"/>',
  star: '<path d="M12 3.6l2.5 5.2 5.7.8-4.1 4 1 5.6L12 16.5l-5.1 2.7 1-5.6-4.1-4 5.7-.8z"/>',
  starFill: '<path d="M12 3.6l2.5 5.2 5.7.8-4.1 4 1 5.6L12 16.5l-5.1 2.7 1-5.6-4.1-4 5.7-.8z" fill="currentColor"/>',
  download: '<path d="M12 4v11M7 10.5l5 5 5-5M5 20h14"/>',
  more: '<circle cx="5.5" cy="12" r="1.7" fill="currentColor" stroke="none"/><circle cx="12" cy="12" r="1.7" fill="currentColor" stroke="none"/><circle cx="18.5" cy="12" r="1.7" fill="currentColor" stroke="none"/>',
  trash: '<path d="M4 7h16M10 11v6M14 11v6M6 7l1 12a2 2 0 0 0 2 2h6a2 2 0 0 0 2-2l1-12M9 7V4.5h6V7"/>',
  left: '<path d="M15 18l-6-6 6-6"/>',
  right: '<path d="M9 18l6-6-6-6"/>',
  arrowLeft: '<path d="M19 12H5M11 18l-6-6 6-6"/>',
  check: '<path d="M5 12.5l4.5 4.5L19 7.5"/>',
  x: '<path d="M6 6l12 12M18 6L6 18"/>',
  copy: '<rect x="8.5" y="8.5" width="12" height="12" rx="2.5"/><path d="M15.5 5.5v-.5a2 2 0 0 0-2-2H5a2 2 0 0 0-2 2v8.5a2 2 0 0 0 2 2h.5"/>',
  plus: '<path d="M12 5v14M5 12h14"/>',
  videoOff: '<path d="M10.7 5H14a2 2 0 0 1 2 2v3.3l1 1L22 8v8M16 16v1a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2V7a2 2 0 0 1 2-2h1M2 2l20 20"/>',
  video: '<rect x="2.5" y="6" width="13.5" height="12" rx="2.5"/><path d="M16 10.5l5.5-3.5v10L16 13.5"/>',
  late: '<circle cx="12" cy="12" r="8.5"/><path d="M12 7.5V12l3 2"/>',
  overshoot: '<path d="M3 12h18" stroke-dasharray="1.5 3"/><path d="M3 17c3.5 0 4.5-11 8.5-11s4.5 9 7 9c1.2 0 2-1 2.5-2"/>',
  sharp: '<path d="M13 2.5L4.5 13.5H11l-1 8 8.5-11H12z"/>',
  override: '<path d="M8 13V5.5a1.5 1.5 0 0 1 3 0V11M11 10.5v-7a1.5 1.5 0 0 1 3 0v7M14 10.5v-5a1.5 1.5 0 0 1 3 0v6M17 11.5a1.5 1.5 0 0 1 3 0V15a7 7 0 0 1-7 7h-1.3a6 6 0 0 1-4.6-2.1L4 16.2a1.6 1.6 0 0 1 2.4-2.1L8 15.6"/>',
  bookmark: '<path d="M6.5 3.5h11v17l-5.5-3.8-5.5 3.8z"/>',
  alert: '<path d="M10.3 4.2L2.6 17.5A2 2 0 0 0 4.3 20.5h15.4a2 2 0 0 0 1.7-3L13.7 4.2a2 2 0 0 0-3.4 0z"/><path d="M12 9.5v4M12 17h.01"/>',
  device: '<rect x="2" y="6.5" width="20" height="11" rx="3.5"/><circle cx="8" cy="12" r="2.6"/><path d="M14 10.5h4.5M14 13.5h3"/>',
  wifi: '<path d="M2 8.8a15 15 0 0 1 20 0M5 12.6a10 10 0 0 1 14 0M8.5 16.4a5 5 0 0 1 7 0"/><circle cx="12" cy="20" r="1.1" fill="currentColor" stroke="none"/>',
  ghost: '<path d="M5 21V10.5a7 7 0 0 1 14 0V21l-2.4-1.8-2.3 1.8-2.3-1.8-2.3 1.8-2.3-1.8z"/><circle cx="9.5" cy="10.5" r="1.1" fill="currentColor" stroke="none"/><circle cx="14.5" cy="10.5" r="1.1" fill="currentColor" stroke="none"/>',
  key: '<circle cx="7.5" cy="15.5" r="4.5"/><path d="M10.7 12.3L20 3M16.5 6.5l3 3M14 9l2 2"/>',
  server: '<rect x="3" y="3.5" width="18" height="7.5" rx="2"/><rect x="3" y="13" width="18" height="7.5" rx="2"/><path d="M7 7.25h.01M7 16.75h.01"/>',
  sliders: '<path d="M4 6h9M17 6h3M4 12h3M11 12h9M4 18h11M19 18h1"/><circle cx="15" cy="6" r="2"/><circle cx="9" cy="12" r="2"/><circle cx="17" cy="18" r="2"/>',
  pin: '<path d="M12 21s-7-6.2-7-11.5a7 7 0 0 1 14 0C19 14.8 12 21 12 21z"/><circle cx="12" cy="9.5" r="2.5"/>',
  select: '<rect x="3.5" y="3.5" width="17" height="17" rx="4.5"/><path d="M8 12.2l2.8 2.8L16.2 9.5"/>',
  pencil: '<path d="M4 20h4L19 9a2.8 2.8 0 0 0-4-4L4 16z"/><path d="M13.5 6.5l4 4"/>',
  info: '<circle cx="12" cy="12" r="9"/><path d="M12 11v5.5M12 7.8h.01"/>',
  keyboard: '<rect x="2" y="6" width="20" height="12" rx="2.5"/><path d="M6 10h.01M10 10h.01M14 10h.01M18 10h.01M7.5 14h9"/>',
  spark: '<path d="M12 3v3.5M12 17.5V21M3 12h3.5M17.5 12H21M5.6 5.6l2.5 2.5M15.9 15.9l2.5 2.5M5.6 18.4l2.5-2.5M15.9 8.1l2.5-2.5"/>',
  layers: '<path d="M12 3l9 5-9 5-9-5z"/><path d="M3 13l9 5 9-5"/>',
  archive: '<rect x="3" y="3.5" width="18" height="5" rx="1.5"/><path d="M4.5 8.5V19a1.5 1.5 0 0 0 1.5 1.5h12a1.5 1.5 0 0 0 1.5-1.5V8.5M10 12.5h4"/>',
  refresh: '<path d="M20 11a8 8 0 0 0-14.9-4L4 8.5M4 4v4.5h4.5M4 13a8 8 0 0 0 14.9 4l1.1-1.5M20 20v-4.5h-4.5"/>',
  route: '<circle cx="6" cy="18.5" r="2.2"/><circle cx="18" cy="5.5" r="2.2"/><path d="M8.2 18.5H16a3.5 3.5 0 0 0 0-7H8a3.5 3.5 0 0 1 0-7h7.8"/>',
  gauge: '<path d="M12 14.5l4-4.5"/><path d="M3.5 18a9.5 9.5 0 1 1 17 0"/>',
  link: '<path d="M14 4h6v6M20 4l-9 9M18 14v5a1 1 0 0 1-1 1H5a1 1 0 0 1-1-1V7a1 1 0 0 1 1-1h5"/>',
  hd: '<rect x="2.5" y="5" width="19" height="14" rx="3"/><path d="M7 9v6M7 12h4M11 9v6M14.5 9v6h1.5a3 3 0 0 0 0-6z"/>',
  clock: '<circle cx="12" cy="12" r="8.5"/><path d="M12 7.5V12l3 2"/>',
  curve: '<path d="M4 20c0-8 4-12 16-16"/><circle cx="4" cy="20" r="1.5" fill="currentColor" stroke="none"/>',
  shield: '<path d="M12 3l7.5 3v5.5c0 4.6-3.2 8.3-7.5 9.5-4.3-1.2-7.5-4.9-7.5-9.5V6z"/><path d="M9 12l2.2 2.2L15.5 10"/>',
  terminal: '<rect x="2.5" y="4" width="19" height="16" rx="2.5"/><path d="M7 9.5l3 2.5-3 2.5M12.5 15h4.5"/>',
};

export function icon(name, cls) {
  const svg = document.createElementNS(SVG_NS, 'svg');
  svg.setAttribute('viewBox', '0 0 24 24');
  svg.setAttribute('fill', 'none');
  svg.setAttribute('stroke', 'currentColor');
  svg.setAttribute('stroke-width', '1.9');
  svg.setAttribute('stroke-linecap', 'round');
  svg.setAttribute('stroke-linejoin', 'round');
  svg.setAttribute('aria-hidden', 'true');
  if (cls) svg.setAttribute('class', cls);
  svg.innerHTML = ICONS[name] || ICONS.info;  // fixed strings above, never data
  return svg;
}

// ---- tunes, steering-watch kinds ---------------------------------------------------------------------------------------
export const PROFILES = ['27jwong', 'moretore', 'frogpilot', 'advanced_frogpilot', 'claude', 'openpilot10', 'scarab'];
export const PROFILE_LABELS = { '27jwong': '27jwong', moretore: 'MoreTore', frogpilot: 'FrogPilot',
  advanced_frogpilot: 'Adv. FP', claude: 'Claude', openpilot10: 'OP 1.0', scarab: 'Scarab' };
export const profileLabel = (p) => PROFILE_LABELS[p] || p || 'Unknown tune';
export const profileVar = (p) => (PROFILES.includes(p) ? `var(--p-${p})` : 'var(--p-none)');
export const profileColor = (p) => cssVar(PROFILES.includes(p) ? `--p-${p}` : '--p-none');

export function profileChip(p, extra) {
  return h('span', { class: 'chip profile', style: { '--pc': profileVar(p) } }, h('span', { class: 'sw' }),
    profileLabel(p), extra);
}

export const KINDS = ['late', 'overshoot', 'sharp', 'override'];
export const KIND_INFO = {
  late: { label: 'Late', long: 'Late into a curve', icon: 'late',
    help: 'The car lagged the requested lateral acceleration by 0.3 m/s² or more for at least 0.3 s.' },
  overshoot: { label: 'Overshoot', long: 'Overshot the line', icon: 'overshoot',
    help: 'The car went past the request by 0.2 m/s² or more for at least 0.2 s: a correction that went too far.' },
  sharp: { label: 'Sharp', long: 'Sharp correction', icon: 'sharp',
    help: 'Steering jerk above 1.5 m/s³ that the request did not ask for: a sudden catch-up.' },
  override: { label: 'Takeover', long: 'You took over', icon: 'override',
    help: 'You turned the wheel against openpilot while it was steering.' },
};

export function correctionIcons(counts, { showZero = false } = {}) {
  const wrap = h('span', { class: 'corr' });
  for (const k of KINDS) {
    const n = (counts && counts[k]) || 0;
    if (!n && !showZero) continue;
    wrap.append(h('span', { class: [`k-${k}`, !n && 'zero'], title: `${KIND_INFO[k].long}: ${n}` },
      icon(KIND_INFO[k].icon), String(n)));
  }
  if (!wrap.childElementCount) wrap.append(h('span', { class: 'zero', title: 'No corrections counted' }, icon('check'), 'Clean'));
  return wrap;
}

// ---- units and formatting -----------------------------------------------------------------------------------------------
const store = {
  get(k, d) { try { const v = localStorage.getItem(k); return v === null ? d : v; } catch { return d; } },
  set(k, v) { try { localStorage.setItem(k, v); } catch { /* storage off */ } },
};
export { store };

export const units = () => (store.get('bc.units', 'imperial') === 'metric' ? 'metric' : 'imperial');
export const setUnits = (u) => { store.set('bc.units', u); window.dispatchEvent(new Event('bc:units')); };

export function speedValue(mps) { return units() === 'metric' ? mps * 3.6 : mps * 2.236936; }
export const speedUnit = () => (units() === 'metric' ? 'km/h' : 'mph');
export function fmtSpeed(mps, digits = 0) {
  if (mps === null || mps === undefined || !isFinite(mps)) return '—';
  return `${speedValue(mps).toFixed(digits)} ${speedUnit()}`;
}

export function distValue(m) { return units() === 'metric' ? m / 1000 : m / 1609.344; }
export const distUnit = () => (units() === 'metric' ? 'km' : 'mi');
export function fmtDist(m, { unit = true } = {}) {
  if (m === null || m === undefined || !isFinite(m)) return '—';
  const v = distValue(m);
  const s = v >= 100 ? Math.round(v).toLocaleString() : v.toFixed(1);
  return unit ? `${s} ${distUnit()}` : s;
}

export function fmtClock(s) {  // YouTube style: 4:05, 1:02:03
  if (s === null || s === undefined || !isFinite(s)) return '0:00';
  s = Math.max(0, Math.floor(s));
  const hh = Math.floor(s / 3600), mm = Math.floor((s % 3600) / 60), ss = s % 60;
  return hh ? `${hh}:${String(mm).padStart(2, '0')}:${String(ss).padStart(2, '0')}` : `${mm}:${String(ss).padStart(2, '0')}`;
}

export function fmtDuration(s) {  // 42 min, 1 h 05 min
  if (!s || !isFinite(s)) return '0 min';
  const m = Math.round(s / 60);
  if (m < 1) return `${Math.round(s)} s`;
  if (m < 60) return `${m} min`;
  return `${Math.floor(m / 60)} h ${String(m % 60).padStart(2, '0')} min`;
}

export function fmtHours(s) {
  if (!s) return '0 h';
  const hrs = s / 3600;
  return hrs < 1 ? `${Math.round(s / 60)} min` : `${hrs < 10 ? hrs.toFixed(1) : Math.round(hrs)} h`;
}

export function fmtBytes(n) {
  if (n === null || n === undefined || !isFinite(n)) return '—';
  if (n < 1024) return `${n} B`;
  const u = ['KB', 'MB', 'GB', 'TB'];
  let i = -1;
  do { n /= 1024; i++; } while (n >= 1024 && i < u.length - 1);
  return `${n >= 100 ? Math.round(n) : n.toFixed(1)} ${u[i]}`;
}

export function fmtPct(v, digits = 0) {
  return v === null || v === undefined || !isFinite(v) ? '—' : `${Number(v).toFixed(digits)}%`;
}

export const fmtNum = (v, digits = 2) => (v === null || v === undefined || !isFinite(v) ? '—' : Number(v).toFixed(digits));

const timeFmt = new Intl.DateTimeFormat(undefined, { hour: 'numeric', minute: '2-digit' });
const dayFmt = new Intl.DateTimeFormat(undefined, { weekday: 'long', month: 'short', day: 'numeric' });
const dayYearFmt = new Intl.DateTimeFormat(undefined, { weekday: 'short', month: 'short', day: 'numeric', year: 'numeric' });
const shortFmt = new Intl.DateTimeFormat(undefined, { month: 'short', day: 'numeric' });
const fullFmt = new Intl.DateTimeFormat(undefined, { weekday: 'long', month: 'long', day: 'numeric', year: 'numeric',
  hour: 'numeric', minute: '2-digit' });

export const fmtTime = (t) => (t ? timeFmt.format(new Date(t * 1000)) : '');
export const fmtShortDate = (t) => (t ? shortFmt.format(new Date(t * 1000)) : '');
export const fmtFull = (t) => (t ? fullFmt.format(new Date(t * 1000)) : 'Unknown time');

export function dayKey(t) {
  const d = new Date(t * 1000);
  return `${d.getFullYear()}-${d.getMonth()}-${d.getDate()}`;
}

export function fmtDay(t) {
  if (!t) return 'Unknown date';
  const d = new Date(t * 1000), now = new Date();
  const start = (x) => new Date(x.getFullYear(), x.getMonth(), x.getDate()).getTime();
  const diff = Math.round((start(now) - start(d)) / 86400000);
  if (diff === 0) return 'Today';
  if (diff === 1) return 'Yesterday';
  return d.getFullYear() === now.getFullYear() ? dayFmt.format(d) : dayYearFmt.format(d);
}

export function fmtAgo(t) {
  if (!t) return 'never';
  const s = Date.now() / 1000 - t;
  if (s < 45) return 'just now';
  if (s < 3600) return `${Math.round(s / 60)} min ago`;
  if (s < 86400) return `${Math.round(s / 3600)} h ago`;
  if (s < 86400 * 2) return 'yesterday';
  if (s < 86400 * 7) return `${Math.round(s / 86400)} days ago`;
  return fmtShortDate(t);
}

export function partOfDay(t) {
  const hr = new Date(t * 1000).getHours();
  if (hr < 5) return 'Night drive';
  if (hr < 12) return 'Morning drive';
  if (hr < 17) return 'Afternoon drive';
  if (hr < 21) return 'Evening drive';
  return 'Night drive';
}

export function driveTitle(d) {
  if (d.title) return d.title;
  const t = d.start || d.created;
  return t ? `${partOfDay(t)} · ${fmtTime(t)}` : d.name;
}

// ---- feedback: toasts, dialogs, menus ----------------------------------------------------------------------------------
export function toast(message, { bad = false, ms = 3800 } = {}) {
  const root = document.getElementById('toasts');
  const el = h('div', { class: ['toast', bad && 'bad'], role: 'status' }, message);
  root.append(el);
  setTimeout(() => { el.style.transition = 'opacity .3s'; el.style.opacity = '0'; setTimeout(() => el.remove(), 320); }, ms);
}

export function errorToast(e) {
  if (e && e.name === 'AbortError') return;
  toast(e && e.message ? e.message : String(e), { bad: true });
}

const openDialogs = [];

export function openDialog({ title, body, actions = [], onClose, wide = false, label }) {
  const root = document.getElementById('overlay-root');
  const prevFocus = document.activeElement;
  const footer = h('footer');
  const close = () => {
    if (!scrim.isConnected) return;
    scrim.remove();
    openDialogs.splice(openDialogs.indexOf(api), 1);
    document.removeEventListener('keydown', onKey, true);
    if (prevFocus && prevFocus.focus) prevFocus.focus();
    if (onClose) onClose();
  };
  const dialog = h('div', { class: 'dialog', role: 'dialog', 'aria-modal': 'true', 'aria-label': label || title,
    style: wide ? { width: 'min(720px, 100%)' } : null },
  h('header', null, h('h2', null, title),
    h('button', { class: 'btn ghost icon', 'aria-label': 'Close', onclick: close }, icon('x'))),
  h('div', { class: 'body' }, body), footer);
  const scrim = h('div', { class: 'scrim', onmousedown: (e) => { if (e.target === scrim) close(); } }, dialog);
  const setActions = (list) => {
    footer.replaceChildren(...list.map((a) => h('button', {
      class: ['btn', a.primary && 'primary', a.danger && 'danger', a.danger && a.primary && 'solid'],
      disabled: a.disabled, onclick: () => (a.onClick ? a.onClick(api) : close()),
    }, a.icon ? icon(a.icon) : null, a.label)));
    footer.classList.toggle('hidden', !list.length);
  };
  const onKey = (e) => {
    if (openDialogs[openDialogs.length - 1] !== api) return;
    if (e.key === 'Escape') { e.stopPropagation(); close(); }
    if (e.key === 'Tab') {  // keep focus inside the dialog
      const items = [...dialog.querySelectorAll('button, [href], input, select, textarea, [tabindex]:not([tabindex="-1"])')]
        .filter((x) => !x.disabled && x.offsetParent !== null);
      if (!items.length) return;
      const first = items[0], last = items[items.length - 1];
      if (e.shiftKey && document.activeElement === first) { last.focus(); e.preventDefault(); }
      else if (!e.shiftKey && document.activeElement === last) { first.focus(); e.preventDefault(); }
    }
  };
  const api = { close, el: dialog, footer, setActions, setBody: (n) => dialog.querySelector('.body').replaceChildren(n),
    setTitle: (t) => { dialog.querySelector('header h2').textContent = t; } };
  setActions(actions);
  openDialogs.push(api);
  document.addEventListener('keydown', onKey, true);
  root.append(scrim);
  requestAnimationFrame(() => {
    const target = dialog.querySelector('[autofocus]') || footer.querySelector('.btn.primary') || dialog.querySelector('button');
    if (target) target.focus();
  });
  return api;
}

export function confirmDialog({ title, text, confirm = 'OK', danger = false }) {
  return new Promise((resolve) => {
    let done = false;
    const d = openDialog({
      title, body: h('p', { class: 'muted', style: { margin: '4px 0 8px' } }, text),
      actions: [
        { label: 'Cancel', onClick: () => d.close() },
        { label: confirm, primary: true, danger, onClick: () => { done = true; d.close(); } },
      ],
      onClose: () => resolve(done),
    });
  });
}

let openMenuEl = null;
export function closeMenu() { if (openMenuEl) { openMenuEl.remove(); openMenuEl = null; } }

export function openMenu(anchor, items) {
  closeMenu();
  const menu = h('div', { class: 'menu', role: 'menu' });
  for (const it of items) {
    if (it === '-') { menu.append(h('hr')); continue; }
    if (!it) continue;
    menu.append(h('button', { role: 'menuitem', class: it.danger ? 'danger' : null, disabled: it.disabled,
      style: it.danger ? { color: 'var(--danger)' } : null,
      onclick: (e) => { e.stopPropagation(); closeMenu(); it.onClick(); } },
    it.icon ? icon(it.icon) : null, it.label, it.hint ? h('small', null, it.hint) : null));
  }
  document.body.append(menu);
  const r = anchor.getBoundingClientRect();
  const mw = Math.max(menu.offsetWidth, 220);
  let left = r.right - mw + window.scrollX;
  if (left < 8) left = r.left + window.scrollX;
  left = Math.min(left, window.scrollX + document.documentElement.clientWidth - mw - 8);
  let top = r.bottom + 6 + window.scrollY;
  if (r.bottom + menu.offsetHeight + 12 > window.innerHeight && r.top > menu.offsetHeight + 12) {
    top = r.top - menu.offsetHeight - 6 + window.scrollY;
  }
  menu.style.left = `${Math.max(8, left)}px`;
  menu.style.top = `${top}px`;
  openMenuEl = menu;
  const first = menu.querySelector('button:not([disabled])');
  if (first) first.focus();
  setTimeout(() => {
    const off = (e) => {
      if (openMenuEl === menu && !menu.contains(e.target)) closeMenu();
      if (openMenuEl !== menu) { document.removeEventListener('mousedown', off, true); document.removeEventListener('keydown', key, true); }
    };
    const key = (e) => {
      if (openMenuEl !== menu) return;
      const btns = [...menu.querySelectorAll('button:not([disabled])')];
      const i = btns.indexOf(document.activeElement);
      if (e.key === 'Escape') { e.stopPropagation(); closeMenu(); anchor.focus(); }
      else if (e.key === 'ArrowDown') { btns[(i + 1) % btns.length].focus(); e.preventDefault(); }
      else if (e.key === 'ArrowUp') { btns[(i - 1 + btns.length) % btns.length].focus(); e.preventDefault(); }
    };
    document.addEventListener('mousedown', off, true);
    document.addEventListener('keydown', key, true);
  });
  return menu;
}

export async function copyText(text, what = 'Copied') {
  try {
    await navigator.clipboard.writeText(text);
  } catch {
    const ta = h('textarea', { style: { position: 'fixed', opacity: '0' } });
    ta.value = text;
    document.body.append(ta);
    ta.select();
    try { document.execCommand('copy'); } catch { /* nothing more to try */ }
    ta.remove();
  }
  toast(what);
}

export function startDownload(url) {
  const a = h('a', { href: url, download: '', style: { display: 'none' } });
  document.body.append(a);
  a.click();
  setTimeout(() => a.remove(), 1000);
}

// ---- canvas -----------------------------------------------------------------------------------------------------------------
export function cssVar(name, el = document.documentElement) {
  return getComputedStyle(el).getPropertyValue(name).trim() || '#888';
}

export function withAlpha(color, alpha) {
  const c = color.trim();
  if (c.startsWith('#')) {
    let hex = c.slice(1);
    if (hex.length === 3) hex = [...hex].map((x) => x + x).join('');
    const n = parseInt(hex.slice(0, 6), 16);
    return `rgba(${(n >> 16) & 255}, ${(n >> 8) & 255}, ${n & 255}, ${alpha})`;
  }
  const m = c.match(/rgba?\(([^)]+)\)/);
  if (m) {
    const [r, g, b] = m[1].split(',').map((x) => parseFloat(x));
    return `rgba(${r}, ${g}, ${b}, ${alpha})`;
  }
  return c;
}

export function fitCanvas(canvas) {
  const rect = canvas.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.max(1, Math.round(rect.width)), hgt = Math.max(1, Math.round(rect.height));
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(hgt * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(hgt * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, hgt);
  return { ctx, w, h: hgt };
}

export function roundRect(ctx, x, y, w, hh, r) {
  r = Math.min(r, w / 2, hh / 2);
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + hh, r);
  ctx.arcTo(x + w, y + hh, x, y + hh, r);
  ctx.arcTo(x, y + hh, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

// a column with a 4 px rounded data end and a square foot on the baseline
export function columnPath(ctx, x, yTop, w, yBase) {
  const r = Math.min(4, w / 2, Math.abs(yBase - yTop));
  ctx.beginPath();
  ctx.moveTo(x, yBase);
  ctx.lineTo(x, yTop + r);
  ctx.arcTo(x, yTop, x + r, yTop, r);
  ctx.lineTo(x + w - r, yTop);
  ctx.arcTo(x + w, yTop, x + w, yTop + r, r);
  ctx.lineTo(x + w, yBase);
  ctx.closePath();
}

export function niceTicks(min, max, count = 4) {
  if (!isFinite(min) || !isFinite(max)) return [];
  if (min === max) { min -= 1; max += 1; }
  const span = max - min;
  const raw = span / count;
  const mag = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => span / s <= count + 0.5) || mag * 10;
  const out = [];
  for (let v = Math.ceil(min / step) * step; v <= max + step * 1e-6; v += step) out.push(Math.round(v / step) * step);
  return out;
}

export function lowerBound(arr, x) {  // first index with arr[i] >= x
  let lo = 0, hi = arr.length;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (arr[mid] < x) lo = mid + 1; else hi = mid; }
  return lo;
}

export function valueAt(ts, vs, t) {
  if (!ts || !ts.length) return null;
  let i = lowerBound(ts, t);
  if (i >= ts.length) i = ts.length - 1;
  if (i > 0 && Math.abs(ts[i - 1] - t) < Math.abs(ts[i] - t)) i -= 1;
  return Math.abs(ts[i] - t) <= 2 ? vs[i] : null;
}

export function inSpans(spans, t) {
  if (!spans) return false;
  for (const [s, e] of spans) if (t >= s && t <= e) return true;
  return false;
}

// a sparkline in the de-emphasis ink, the latest point in the accent
export function sparkline(canvas, values) {
  const pts = values.filter((v) => v !== null && v !== undefined && isFinite(v));
  const { ctx, w, h: hh } = fitCanvas(canvas);
  if (pts.length < 2) return;
  const min = Math.min(...pts), max = Math.max(...pts);
  const pad = 4;
  const x = (i) => pad + (i / (pts.length - 1)) * (w - pad * 2);
  const y = (v) => (max === min ? hh / 2 : pad + (1 - (v - min) / (max - min)) * (hh - pad * 2));
  ctx.strokeStyle = cssVar('--text-3');
  ctx.lineWidth = 1.6;
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';
  ctx.beginPath();
  pts.forEach((v, i) => (i ? ctx.lineTo(x(i), y(v)) : ctx.moveTo(x(i), y(v))));
  ctx.stroke();
  ctx.fillStyle = cssVar('--accent');
  ctx.strokeStyle = cssVar('--surface');
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(x(pts.length - 1), y(pts[pts.length - 1]), 3.5, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();
}

export function onResize(el, fn) {
  let frame = 0;
  const ro = new ResizeObserver(() => { cancelAnimationFrame(frame); frame = requestAnimationFrame(fn); });
  ro.observe(el);
  return () => { ro.disconnect(); cancelAnimationFrame(frame); };
}

export function onThemeChange(fn) {
  const mq = window.matchMedia('(prefers-color-scheme: light)');
  mq.addEventListener('change', fn);
  return () => mq.removeEventListener('change', fn);
}

export function engagedRing(pct) {
  const r = 7, c = 2 * Math.PI * r;
  const svg = h('svg', { class: 'ring', viewBox: '0 0 18 18', 'aria-hidden': 'true' },
    h('circle', { class: 'bg', cx: 9, cy: 9, r }),
    h('circle', { class: 'fg', cx: 9, cy: 9, r, 'stroke-dasharray': c.toFixed(2),
      'stroke-dashoffset': (c * (1 - Math.max(0, Math.min(100, pct || 0)) / 100)).toFixed(2) }));
  return svg;
}

export function spinner() {
  return h('span', { class: 'spin', 'aria-hidden': 'true' });
}

export function debounce(fn, ms) {
  let t = 0;
  return (...args) => { clearTimeout(t); t = setTimeout(() => fn(...args), ms); };
}
