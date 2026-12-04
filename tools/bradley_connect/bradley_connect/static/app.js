// The shell: routing between views, the device chip in the top bar, and the status poll every view can read.
import { api, h, icon, fmtAgo, $, $$, closeMenu } from './lib.js';

const VIEWS = [
  { re: /^\/(?:drives)?\/?$/, tab: 'drives', load: () => import('./drives.js') },
  { re: /^\/drive\/([^/]+)\/?$/, tab: 'drives', load: () => import('./drive.js') },
  { re: /^\/tune\/?$/, tab: 'tune', load: () => import('./tune.js') },
  { re: /^\/devices\/?$/, tab: 'devices', load: () => import('./devices.js') },
  { re: /^\/settings\/?$/, tab: 'settings', load: () => import('./settings.js') },
];

const main = document.getElementById('app');
const shell = {
  status: null,
  listeners: new Set(),
  navigate,
  refreshStatus,
  onStatus(fn) { this.listeners.add(fn); if (this.status) fn(this.status); return () => this.listeners.delete(fn); },
};
let cleanup = null;
let renderToken = 0;

function match(path) {
  for (const v of VIEWS) {
    const m = path.match(v.re);
    if (m) return { view: v, params: m.slice(1).map(decodeURIComponent) };
  }
  return null;
}

export function navigate(path, { replace = false } = {}) {
  if (path === location.pathname + location.search && !replace) return;
  try { history.replaceState({ ...(history.state || {}), scroll: window.scrollY }, ''); } catch { /* fine */ }
  if (replace) history.replaceState({ scroll: 0 }, '', path);
  else history.pushState({ scroll: 0 }, '', path);
  render(0);
}

async function render(scroll) {
  const token = ++renderToken;
  closeMenu();
  if (cleanup) { try { cleanup(); } catch (e) { console.error(e); } cleanup = null; }
  const found = match(location.pathname);
  for (const a of $$('.tabs a')) a.classList.toggle('active', !!found && a.dataset.tab === found.view.tab);
  if (!found) {
    main.replaceChildren(notFound());
    return;
  }
  let mod;
  try {
    mod = await found.view.load();
  } catch (e) {
    main.replaceChildren(h('div', { class: 'empty' }, h('h2', null, 'This page failed to load'),
      h('p', null, String(e && e.message || e))));
    return;
  }
  if (token !== renderToken) return;
  try {
    const result = await mod.render(main, found.params, shell, new URLSearchParams(location.search));
    if (token !== renderToken) { if (typeof result === 'function') result(); return; }
    cleanup = typeof result === 'function' ? result : null;
  } catch (e) {
    console.error(e);
    if (token === renderToken) {
      main.replaceChildren(h('div', { class: 'empty' }, icon('alert', 'art'), h('h2', null, 'Something went wrong'),
        h('p', null, String(e && e.message || e)), h('a', { class: 'btn', href: '/', 'data-link': '' }, 'Back to drives')));
    }
  }
  if (token === renderToken) requestAnimationFrame(() => window.scrollTo(0, scroll || 0));
}

function notFound() {
  return h('div', { class: 'empty' }, h('h2', null, 'Nothing here'),
    h('p', null, 'That page does not exist.'), h('a', { class: 'btn primary', href: '/', 'data-link': '' }, 'Go to drives'));
}

// links: same-origin anchors marked data-link stay in the app
document.addEventListener('click', (e) => {
  if (e.defaultPrevented || e.button !== 0 || e.metaKey || e.ctrlKey || e.shiftKey || e.altKey) return;
  const a = e.target.closest('a[data-link]');
  if (!a || a.target === '_blank') return;
  const url = new URL(a.href, location.href);
  if (url.origin !== location.origin) return;
  e.preventDefault();
  navigate(url.pathname + url.search);
});

window.addEventListener('popstate', (e) => render((e.state && e.state.scroll) || 0));
if ('scrollRestoration' in history) history.scrollRestoration = 'manual';

// ---- status: the device chip, and anything else that wants it --------------------------------------------------------
let statusTimer = 0;
async function refreshStatus() {
  clearTimeout(statusTimer);
  try {
    shell.status = await api('/api/v1/status');
    renderChip(shell.status);
    for (const fn of shell.listeners) { try { fn(shell.status); } catch (e) { console.error(e); } }
  } catch (e) {
    if (e.status !== 401) renderChip(null, e);
  }
  statusTimer = setTimeout(refreshStatus, document.hidden ? 60000 : 15000);
}
document.addEventListener('visibilitychange', () => { if (!document.hidden) refreshStatus(); });

function renderChip(status, error) {
  const root = document.getElementById('device-chip');
  if (!status) {
    root.replaceChildren(h('span', { class: 'device-chip', title: String(error && error.message || '') },
      h('span', { class: 'dot' }), h('span', { class: 'sub' }, 'Server unreachable')));
    return;
  }
  const devices = status.devices || [];
  const busy = (status.jobs && ((status.jobs.queued || 0) + (status.jobs.running || 0))) || 0;
  let chip;
  if (!devices.length) {
    chip = h('a', { class: 'device-chip', href: '/devices', 'data-link': '' }, icon('plus'), h('b', null, 'Add device'));
  } else {
    const online = devices.filter((d) => d.online);
    const d = online[0] || devices.slice().sort((a, b) => (b.last_seen || 0) - (a.last_seen || 0))[0];
    const syncing = online.length && busy;
    const label = online.length ? (syncing ? `Processing ${busy}` : 'Online') : `Seen ${fmtAgo(d.last_seen)}`;
    chip = h('a', { class: 'device-chip', href: '/devices', 'data-link': '', title: `${d.name} · ${label}` },
      h('span', { class: ['dot', online.length && 'on', syncing && 'sync'] }),
      h('b', null, devices.length > 1 ? `${devices.length} devices` : d.name),
      h('span', { class: 'sub' }, label));
  }
  const parts = [chip];
  if (status.user_pic && /^https:\/\//.test(status.user_pic)) {
    parts.push(h('img', { class: 'avatar', src: status.user_pic, alt: status.user || 'You', title: status.user || '',
      referrerpolicy: 'no-referrer' }));
  }
  root.replaceChildren(...parts);
}

// ---- keyboard: "/" jumps to drives, "g d/t/v/s" switches tabs ------------------------------------------------------------
let lastG = 0;
document.addEventListener('keydown', (e) => {
  if (e.target.closest('input, textarea, select, [contenteditable]') || e.metaKey || e.ctrlKey || e.altKey) return;
  if (document.querySelector('.scrim')) return;
  if (e.key === 'g') { lastG = Date.now(); return; }
  if (Date.now() - lastG < 900) {
    const to = { d: '/', t: '/tune', v: '/devices', s: '/settings' }[e.key];
    if (to) { e.preventDefault(); lastG = 0; navigate(to); }
  }
});

render((history.state && history.state.scroll) || 0);
refreshStatus();
$('#app').focus({ preventScroll: true });
