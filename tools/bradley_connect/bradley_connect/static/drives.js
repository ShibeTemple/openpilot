// Drives: a grid of drive cards grouped by day, with hover-scrub thumbnails, filters, selection and downloads.
import {
  api, h, icon, qs, fmtClock, fmtDist, distUnit, fmtHours, fmtDay, dayKey, driveTitle, fmtBytes, fmtPct, profileChip,
  profileLabel, profileVar, PROFILES, correctionIcons, engagedRing, sparkline, openMenu, errorToast, fmtAgo,
} from './lib.js';
import { openDownload } from './download.js';

const PAGE = 60;
const memo = { key: null, drives: [], next: null, t: 0 };  // the list survives a visit to a drive

export async function render(main, params, shell, query) {
  const state = {
    profile: PROFILES.includes(query.get('profile')) ? query.get('profile') : '',
    starred: query.get('starred') === '1',
    selecting: false, selected: new Set(), anchor: null,
    drives: [], next: null, loading: false, alive: true, cards: new Map(),
  };
  const filterKey = () => `${state.profile}|${state.starred}`;

  const lede = h('p', { class: 'lede' }, ' ');
  const selectBtn = h('button', { class: 'btn', onclick: () => setSelecting(!state.selecting) }, icon('select'), 'Select');
  const downloadBtn = h('button', { class: 'btn primary', onclick: (e) => downloadMenu(e.currentTarget) },
    icon('download'), 'Download');
  const filters = h('div', { class: 'filters', role: 'toolbar', 'aria-label': 'Filter drives' });
  const tiles = h('div', { class: 'tiles' });
  const days = h('div', { class: 'days', 'aria-live': 'polite' });
  const sentinel = h('div', { class: 'more' });
  const selCount = h('span', { class: 'count' });
  const selSize = h('span', { class: 'size' });
  const selBar = h('div', { class: 'selection-bar', role: 'region', 'aria-label': 'Selected drives' },
    selCount, selSize,
    h('button', { class: 'btn primary small', onclick: () => {
      if (!state.selected.size) return;
      openDownload({ routes: [...state.selected] }, { title: `Download ${state.selected.size} drive${state.selected.size === 1 ? '' : 's'}` });
    } }, icon('download'), 'Download'),
    h('button', { class: 'btn small ghost', onclick: () => setSelecting(false), 'aria-label': 'Clear selection' }, icon('x')));

  main.replaceChildren(
    h('div', { class: 'page-head' }, h('div', null, h('h1', null, 'Drives'), lede),
      h('div', { class: 'toolbar right', style: { display: 'flex', gap: '8px' } }, selectBtn, downloadBtn)),
    h('div', { class: 'toolbar' }, filters), tiles, days, sentinel, selBar);

  function downloadMenu(anchor) {
    openMenu(anchor, [
      { label: 'Last 24 hours', icon: 'clock', onClick: () => openDownload({ recent: '24h' }, { title: 'Download the last 24 hours' }) },
      { label: 'Last 7 days', icon: 'clock', onClick: () => openDownload({ recent: '7d' }, { title: 'Download the last 7 days' }) },
      { label: 'Last 30 days', icon: 'clock', onClick: () => openDownload({ recent: '30d' }, { title: 'Download the last 30 days' }) },
      { label: 'Every drive', icon: 'archive', onClick: () => openDownload({ all: true }, { title: 'Download every drive' }) },
      '-',
      { label: 'Pick drives…', icon: 'select', onClick: () => setSelecting(true) },
    ]);
  }

  // ---- filters ------------------------------------------------------------------------------------------------------
  function renderFilters(present) {
    const btn = (label, on, onclick, sw) => h('button', { class: ['filter', on && 'on'], 'aria-pressed': String(!!on), onclick },
      sw ? h('span', { class: 'sw', style: { background: sw } }) : null, label);
    const items = [btn('All drives', !state.profile && !state.starred, () => setFilter('', false)),
      btn('Starred', state.starred, () => setFilter(state.profile, !state.starred))];
    for (const p of PROFILES) {
      if (!present.has(p) && state.profile !== p) continue;
      items.push(btn(profileLabel(p), state.profile === p, () => setFilter(state.profile === p ? '' : p, state.starred),
        profileVar(p)));
    }
    filters.replaceChildren(...items);
  }
  const seenProfiles = new Set();

  function setFilter(profile, starred) {
    state.profile = profile;
    state.starred = starred;
    const url = location.pathname + qs({ profile, starred });
    history.replaceState({ ...(history.state || {}), scroll: 0 }, '', url);
    state.drives = [];
    state.next = null;
    renderFilters(seenProfiles);
    load(true);
  }

  // ---- loading --------------------------------------------------------------------------------------------------------
  async function load(first) {
    if (state.loading) return;
    state.loading = true;
    if (first) days.replaceChildren(skeleton());
    try {
      const data = await api(`/api/v1/drives${qs({ limit: PAGE, before: first ? null : state.next, profile: state.profile,
        starred: state.starred })}`);
      if (!state.alive) return;
      state.drives = first ? data.drives : state.drives.concat(data.drives);
      state.next = data.next_before;
      remember();
      for (const d of data.drives) if (d.profile) seenProfiles.add(d.profile);
      renderFilters(seenProfiles);
      renderAll();
    } catch (e) {
      if (first) days.replaceChildren(h('div', { class: 'empty' }, h('h2', null, 'Could not load drives'), h('p', null, e.message),
        h('button', { class: 'btn', onclick: () => load(true) }, icon('refresh'), 'Try again')));
      else errorToast(e);
    } finally {
      state.loading = false;
    }
  }

  function remember() {
    memo.key = filterKey();
    memo.drives = state.drives;
    memo.next = state.next;
    memo.t = Date.now();
  }

  // ---- rendering --------------------------------------------------------------------------------------------------------
  function renderAll() {
    renderTiles();
    renderGrid();
    sentinel.replaceChildren(state.next ? h('button', { class: 'btn', onclick: () => load(false) }, 'Show older drives') : []);
  }

  function renderGrid() {
    if (!state.drives.length) {
      days.replaceChildren(emptyState());
      return;
    }
    const groups = [];
    for (const d of state.drives) {
      const t = d.start || d.created;
      const key = dayKey(t);
      if (!groups.length || groups[groups.length - 1].key !== key) groups.push({ key, t, drives: [] });
      groups[groups.length - 1].drives.push(d);
    }
    const seen = new Set();
    days.replaceChildren(...groups.map((g) => {
      const dist = g.drives.reduce((a, d) => a + (d.distance || 0), 0);
      const dur = g.drives.reduce((a, d) => a + (d.duration || 0), 0);
      return h('section', { class: 'day' },
        h('div', { class: 'day-head' }, h('h2', null, fmtDay(g.t)),
          h('span', { class: 'meta' }, `${g.drives.length} drive${g.drives.length === 1 ? '' : 's'} · ${fmtHours(dur)} · ${fmtDist(dist)}`)),
        h('div', { class: 'grid' }, g.drives.map((d) => { seen.add(d.id); return cardFor(d); })));
    }));
    for (const id of [...state.cards.keys()]) if (!seen.has(id)) state.cards.delete(id);
    syncSelection();
  }

  function cardFor(d) {
    const sig = JSON.stringify(d);
    const cached = state.cards.get(d.id);
    if (cached && cached.sig === sig) return cached.el;
    const el = card(d);
    state.cards.set(d.id, { sig, el });
    return el;
  }

  function card(d) {
    const href = `/drive/${d.id}`;
    const f = d.files || {};
    const thumb = h('a', { class: 'thumb', href, 'data-link': '', 'aria-label': `${driveTitle(d)}, ${fmtClock(d.duration)}` });
    if (d.poster) {
      thumb.append(h('img', { src: d.poster, alt: '', loading: 'lazy', decoding: 'async' }));
    } else {
      const waiting = d.processing || (f.qcamera_on_device > f.qcamera);
      thumb.classList.toggle('shimmer', !!waiting);
      thumb.append(h('div', { class: 'placeholder' }, h('div', null, icon(waiting ? 'video' : 'videoOff'),
        waiting ? 'Video on its way' : f.qcamera_missed ? 'Video missed: deleted on the comma before it synced'
          : 'No video for this drive')));
    }
    if (d.sprite && d.sprite.frames > 1) {
      const scrub = h('div', { class: 'scrub' });
      const line = h('i');
      thumb.append(scrub, h('div', { class: 'scrub-line' }, line));
      let loaded = false;
      thumb.addEventListener('pointermove', (e) => {
        if (e.pointerType === 'touch') return;
        if (!loaded) {
          scrub.style.backgroundImage = `url("${d.sprite.url}")`;
          scrub.style.backgroundSize = `${d.sprite.frames * 100}% 100%`;
          loaded = true;
        }
        const r = thumb.getBoundingClientRect();
        const x = Math.min(0.999, Math.max(0, (e.clientX - r.left) / r.width));
        const n = d.sprite.frames;
        const i = Math.floor(x * n);
        scrub.style.backgroundPosition = `${(i / (n - 1)) * 100}% 0`;
        line.style.width = `${x * 100}%`;
        thumb.classList.add('scrubbing');
      });
      thumb.addEventListener('pointerleave', () => thumb.classList.remove('scrubbing'));
    }
    if (d.engaged_pct !== null && d.engaged_pct !== undefined) {
      thumb.append(h('span', { class: 'badge engaged', title: `openpilot engaged for ${fmtPct(d.engaged_pct)} of the time moving` },
        engagedRing(d.engaged_pct), fmtPct(d.engaged_pct)));
    }
    if (d.hd) thumb.append(h('span', { class: 'badge hd', title: 'Full-resolution video on the server' }, 'HD'));
    const status = cardState(d);
    if (status) thumb.append(h('span', { class: 'badge state' }, status));
    thumb.append(h('span', { class: 'badge duration' }, fmtClock(d.duration)));
    const box = h('button', { class: 'select-box', 'aria-label': 'Select drive', tabindex: '-1',
      onclick: (e) => { e.preventDefault(); e.stopPropagation(); if (!state.selecting) setSelecting(true); toggle(d.id, e.shiftKey); } },
    icon('check'));
    thumb.append(box);

    const star = h('button', { class: ['star-btn', d.starred && 'on'], 'aria-label': d.starred ? 'Unstar' : 'Star',
      'aria-pressed': String(!!d.starred), onclick: async (e) => {
        e.preventDefault();
        const on = !d.starred;
        star.classList.toggle('on', on);
        star.replaceChildren(icon(on ? 'starFill' : 'star'));
        try {
          const updated = await api(`/api/v1/drives/${d.id}`, { method: 'PATCH', body: { starred: on } });
          replaceDrive(updated);
        } catch (err) { errorToast(err); star.classList.toggle('on', !on); star.replaceChildren(icon(!on ? 'starFill' : 'star')); }
      } }, icon(d.starred ? 'starFill' : 'star'));

    const sub = h('div', { class: 'sub' }, h('span', null, fmtDist(d.distance)));
    if (d.profile) sub.append(profileChip(d.profile));
    if (d.steer) sub.append(correctionIcons(d.steer.counts));
    const el = h('article', { class: 'card', 'data-id': String(d.id) }, thumb,
      h('div', { class: 'card-meta' },
        h('div', { class: 'row' }, h('a', { class: 'title', href, 'data-link': '' }, driveTitle(d)), star), sub));
    el.addEventListener('click', (e) => {
      if (!state.selecting || e.target.closest('.star-btn')) return;
      e.preventDefault();
      e.stopPropagation();
      toggle(d.id, e.shiftKey);
    }, true);
    return el;
  }

  function cardState(d) {
    const f = d.files || {};
    // Missed sync: the comma deleted segments before they reached the server. What did arrive stays.
    const stillComing = (f.qlog_on_device || 0) > (f.qlog || 0) || (f.qcamera_on_device || 0) > (f.qcamera || 0);
    if (f.segments && f.qlog < f.segments && (stillComing || !f.missed)) return h('span', null, `Uploading ${f.qlog}/${f.segments}`);
    if (f.missed && !stillComing) {
      return h('span', { class: 'missed', title: `${f.missed} of ${f.segments} segments were deleted on the comma before they synced` },
        icon('alert'), 'Missed sync');
    }
    if (d.processing) return h('span', null, 'Processing…');
    if (d.want_hd && !d.hd) return h('span', null, 'HD requested');
    return null;
  }

  function replaceDrive(updated) {
    const i = state.drives.findIndex((x) => x.id === updated.id);
    if (i < 0) return;
    state.drives[i] = updated;
    remember();
    renderGrid();
  }

  // ---- tiles: the last ten drives at a glance -------------------------------------------------------------------------
  function renderTiles() {
    const recent = state.drives.slice(0, 10);
    if (!recent.length) { tiles.replaceChildren(); return; }
    const chrono = state.drives.slice(0, 20).reverse();
    let moving = 0, engaged = 0, steer = 0, corr = 0, takeovers = 0, curves = 0, clean = 0;
    for (const d of recent) {
      if (d.engaged_pct !== null && d.engaged_pct !== undefined) { moving += d.moving_s; engaged += d.moving_s * d.engaged_pct / 100; }
      const s = d.steer;
      if (s && s.steer_s) {
        steer += s.steer_s;
        const c = s.counts || {};
        corr += (c.late || 0) + (c.overshoot || 0) + (c.sharp || 0);
        takeovers += c.override || 0;
        curves += s.curves || 0;
        clean += s.clean_curves || 0;
      }
    }
    const per10 = (n) => (steer >= 60 ? (n * 600) / steer : null);
    const weekAgo = Date.now() / 1000 - 7 * 86400;
    const week = state.drives.filter((d) => (d.start || d.created) >= weekAgo);
    const tile = (label, value, unit, note, series) => {
      const t = h('div', { class: 'tile' }, h('div', { class: 'label' }, label),
        h('div', { class: 'value' }, value, unit ? h('small', null, unit) : null), h('div', { class: 'note' }, note));
      if (series) {
        const c = h('canvas', { class: 'spark', 'aria-hidden': 'true' });
        t.append(c);
        requestAnimationFrame(() => sparkline(c, series));
      }
      return t;
    };
    const rate = (d, kinds) => {
      const s = d.steer;
      if (!s || !s.steer_s || s.steer_s < 60) return null;
      return kinds.reduce((a, k) => a + ((s.counts || {})[k] || 0), 0) * 600 / s.steer_s;
    };
    const c = per10(corr), o = per10(takeovers);
    tiles.replaceChildren(
      tile('Engaged', moving ? Math.round((100 * engaged) / moving) : '—', moving ? '%' : '', 'of time moving, last 10 drives',
        chrono.map((d) => d.engaged_pct)),
      tile('Corrections', c === null ? '—' : c.toFixed(1), c === null ? '' : 'per 10 min',
        curves ? `${clean} of ${curves} curves clean` : 'late, overshoot and sharp, while steering',
        chrono.map((d) => rate(d, ['late', 'overshoot', 'sharp']))),
      tile('Takeovers', o === null ? '—' : o.toFixed(1), o === null ? '' : 'per 10 min', `${takeovers} in the last 10 drives`,
        chrono.map((d) => rate(d, ['override']))),
      tile('This week', fmtDist(week.reduce((a, d) => a + (d.distance || 0), 0), { unit: false }), distUnit(),
        `${week.length} drive${week.length === 1 ? '' : 's'} · ${fmtHours(week.reduce((a, d) => a + (d.duration || 0), 0))}`),
    );
  }

  // ---- empty states -------------------------------------------------------------------------------------------------------
  function emptyState() {
    if (state.profile || state.starred) {
      return h('div', { class: 'empty' }, h('h2', null, 'No drives match'),
        h('p', null, state.starred ? 'Star a drive to keep it here.' : `No drives with the ${profileLabel(state.profile)} tune yet.`),
        h('button', { class: 'btn', onclick: () => setFilter('', false) }, 'Show all drives'));
    }
    const devices = (shell.status && shell.status.devices) || [];
    if (!devices.length) {
      return h('div', { class: 'empty' }, art(),
        h('h2', null, 'Pair your comma'),
        h('p', null, 'Drives show up here once your comma syncs. Pair it once; after that it uploads by itself whenever it is parked on your Wi-Fi.'),
        h('a', { class: 'btn primary', href: '/devices?pair=1', 'data-link': '' }, icon('plus'), 'Add device'));
    }
    const d = devices[0];
    return h('div', { class: 'empty' }, art(), h('h2', null, 'Waiting for the first drive'),
      h('p', null, `${d.name} is paired (seen ${fmtAgo(d.last_seen)}). It sends each drive with the car off and on Wi-Fi: ` +
        'logs and the small road video first, then the full-rate logs.'),
      h('a', { class: 'btn', href: '/devices', 'data-link': '' }, icon('device'), 'Device status'));
  }

  // ---- selection ------------------------------------------------------------------------------------------------------------
  function setSelecting(on) {
    state.selecting = on;
    if (!on) state.selected.clear();
    syncSelection();
  }

  function toggle(id, range) {
    if (range && state.anchor !== null) {
      const ids = state.drives.map((d) => d.id);
      const a = ids.indexOf(state.anchor), b = ids.indexOf(id);
      if (a >= 0 && b >= 0) {
        for (let i = Math.min(a, b); i <= Math.max(a, b); i++) state.selected.add(ids[i]);
      }
    } else if (state.selected.has(id)) {
      state.selected.delete(id);
    } else {
      state.selected.add(id);
    }
    state.anchor = id;
    syncSelection();
  }

  function syncSelection() {
    days.classList.toggle('selecting', state.selecting);
    selectBtn.classList.toggle('on', state.selecting);
    selectBtn.replaceChildren(icon(state.selecting ? 'x' : 'select'), state.selecting ? 'Done' : 'Select');
    for (const el of days.querySelectorAll('.card')) el.classList.toggle('selected', state.selected.has(Number(el.dataset.id)));
    const n = state.selected.size;
    selBar.classList.toggle('show', state.selecting);
    selCount.textContent = n ? `${n} selected` : 'Select drives';
    const bytes = state.drives.filter((d) => state.selected.has(d.id)).reduce((a, d) => a + (d.bytes || 0), 0);
    selSize.textContent = n ? `${fmtBytes(bytes)} on the server` : 'Click or tap drives; shift-click for a range';
  }

  // ---- live updates while drives upload or process ------------------------------------------------------------------------
  let pollTimer = 0;
  async function poll() {
    clearTimeout(pollTimer);
    if (!state.alive) return;
    const active = state.drives.some((d) => d.processing || (d.files && d.files.qlog + (d.files.qlog_missed || 0) < d.files.segments) ||
      (d.want_hd && !d.hd));
    const online = shell.status && (shell.status.devices || []).some((d) => d.online);
    if ((active || online) && !document.hidden && !state.loading) {
      try {
        const n = Math.min(Math.max(state.drives.length, PAGE), 200);
        const data = await api(`/api/v1/drives${qs({ limit: n, profile: state.profile, starred: state.starred })}`);
        if (!state.alive) return;
        const old = state.drives.slice(0, data.drives.length);
        if (JSON.stringify(old) !== JSON.stringify(data.drives)) {
          state.drives = data.drives.concat(state.drives.slice(n));
          if (data.drives.length < n) state.next = data.next_before;
          remember();
          renderAll();
        }
      } catch { /* the next poll tries again */ }
    }
    pollTimer = setTimeout(poll, active ? 6000 : 20000);
  }

  // ---- go -----------------------------------------------------------------------------------------------------------------
  const io = new IntersectionObserver((entries) => {
    if (entries.some((e) => e.isIntersecting) && state.next && !state.loading) load(false);
  }, { rootMargin: '900px 0px' });
  io.observe(sentinel);

  const onKey = (e) => {
    if (e.target.closest('input, textarea') || document.querySelector('.scrim')) return;
    if (e.key === 'Escape' && state.selecting) setSelecting(false);
    if ((e.key === 'a' || e.key === 'A') && (e.metaKey || e.ctrlKey) && state.selecting) {
      e.preventDefault();
      for (const d of state.drives) state.selected.add(d.id);
      syncSelection();
    }
  };
  document.addEventListener('keydown', onKey);
  const offUnits = () => renderAll();
  window.addEventListener('bc:units', offUnits);
  const offStatus = shell.onStatus((s) => {
    const t = s.totals || {};
    lede.textContent = t.drives ? `${t.drives} drive${t.drives === 1 ? '' : 's'} · ${fmtHours(t.duration)} · ${fmtDist(t.distance)}`
      : 'Every drive your comma sends, newest first.';
    if (!state.drives.length && !state.loading) days.replaceChildren(emptyState());
  });

  renderFilters(seenProfiles);
  if (memo.key === filterKey() && memo.drives.length && Date.now() - memo.t < 10 * 60000) {
    state.drives = memo.drives;
    state.next = memo.next;
    for (const d of state.drives) if (d.profile) seenProfiles.add(d.profile);
    renderFilters(seenProfiles);
    renderAll();
    setTimeout(poll, 500);
  } else {
    await load(true);
    pollTimer = setTimeout(poll, 6000);
  }
  if (query.get('select') === '1') setSelecting(true);

  return () => {
    state.alive = false;
    clearTimeout(pollTimer);
    io.disconnect();
    document.removeEventListener('keydown', onKey);
    window.removeEventListener('bc:units', offUnits);
    offStatus();
    selBar.remove();
  };
}

function skeleton() {
  return h('section', { class: 'day' }, h('div', { class: 'day-head' }, h('h2', { class: 'faint' }, 'Loading drives…')),
    h('div', { class: 'grid' }, Array.from({ length: 8 }, () => h('article', { class: 'card' },
      h('div', { class: 'thumb shimmer' }), h('div', { class: 'card-meta' },
        h('div', { class: 'title shimmer', style: { height: '14px', width: '60%', borderRadius: '6px' } }),
        h('div', { class: 'shimmer', style: { height: '12px', width: '40%', borderRadius: '6px', marginTop: '8px' } }))))));
}

function art() {
  // a road curving to the horizon, in the brand gradient
  const svg = h('svg', { class: 'art', viewBox: '0 0 120 120', 'aria-hidden': 'true' },
    h('defs', null, h('linearGradient', { id: 'emptyg', x1: '0', y1: '0', x2: '1', y2: '1' },
      h('stop', { offset: '0', 'stop-color': '#7aa2ff' }), h('stop', { offset: '1', 'stop-color': '#2fd27a' }))),
    h('circle', { cx: 60, cy: 60, r: 54, fill: 'url(#emptyg)', opacity: '.14' }),
    h('path', { d: 'M30 100c6-22 16-36 30-48s22-20 30-32', fill: 'none', stroke: 'url(#emptyg)', 'stroke-width': '10',
      'stroke-linecap': 'round' }),
    h('path', { d: 'M30 100c6-22 16-36 30-48s22-20 30-32', fill: 'none', stroke: 'var(--bg)', 'stroke-width': '1.6',
      'stroke-dasharray': '5 6', 'stroke-linecap': 'round' }),
    h('circle', { cx: 90, cy: 20, r: 6, fill: '#2fd27a' }));
  return svg;
}

// the drive page keeps the remembered list in step, so going back shows its changes at once
export function forgetDrive(id) {
  memo.drives = memo.drives.filter((d) => d.id !== id);
}

export function rememberDrive(updated) {
  const i = memo.drives.findIndex((d) => d.id === updated.id);
  if (i < 0) return;
  const old = memo.drives[i];
  memo.drives[i] = Object.fromEntries(Object.keys(old).map((k) => [k, k in updated ? updated[k] : old[k]]));
}
