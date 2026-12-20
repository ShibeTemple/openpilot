// Tune: how each lateral tune steers (steering-watch rates per 10 minutes of steering), drive by drive, and where the
// learners have moved each tune's values from its baseline.
import {
  api, h, icon, fmtHours, fmtPct, fmtNum, fmtShortDate, fmtFull, speedValue, speedUnit, profileChip, profileLabel, profileVar,
  profileColor, PROFILES, KINDS, KIND_INFO, fitCanvas, cssVar, withAlpha, niceTicks, columnPath, onResize, onThemeChange, store,
} from './lib.js';

const RANGES = [{ label: '30 days', d: 30 }, { label: '90 days', d: 90 }, { label: 'All time', d: 0 }];
const METRICS = [
  { key: 'delay', base: 'delay_base', label: 'Steer delay', unit: 's', digits: 3,
    help: 'How long the car takes to answer a steering request. The model plans this far ahead.' },
  { key: 'friction', base: 'friction_base', label: 'Friction', unit: '', digits: 3,
    help: 'Extra torque to get the rack moving. Too high and small corrections overshoot.' },
  { key: 'laf', base: 'laf_base', label: 'Lat accel factor', unit: '', digits: 3,
    help: 'Torque per m/s² of lateral acceleration: the main gain.' },
  { key: 'steer_ratio', base: 'steer_ratio_base', label: 'Steer ratio', unit: '', digits: 2,
    help: 'Steering-wheel angle per road-wheel angle, learned from driving.' },
];

export async function render(main, params, shell, query) {
  const state = { range: Number(store.get('bc.tune.range', '90')), tune: query.get('tune') || '', hover: null };
  if (!RANGES.some((r) => r.d === state.range)) state.range = 90;
  main.replaceChildren(h('div', { class: 'page-head' }, h('div', null, h('h1', null, 'Tune'),
    h('p', { class: 'lede' }, 'Loading…'))));
  const [trends, learned] = await Promise.all([api('/api/v1/trends'), api('/api/v1/learned')]);
  const cleanups = [];

  const rangeSeg = h('div', { class: 'seg', role: 'group', 'aria-label': 'Time range' });
  const compareBody = h('div');
  const tuneSeg = h('div', { class: 'filters', role: 'group', 'aria-label': 'Tune' });
  const multiples = h('div', { class: 'tune-grid', style: { gridTemplateColumns: 'repeat(2, minmax(0, 1fr))' } });
  const legendRow = h('div', { class: 'timeline-legend', style: { margin: '0 0 12px' } });
  const learnedGrid = h('div', { class: 'tune-grid' });
  const learnedNote = h('p', { class: 'panel-note', style: { margin: '10px 2px 0' } });
  const tooltip = h('div', { class: 'chart-tip', role: 'tooltip' });

  main.replaceChildren(
    h('div', { class: 'page-head' }, h('div', null, h('h1', null, 'Tune'),
      h('p', { class: 'lede' }, 'How each steering tune drives: the corrections it needs per 10 minutes of openpilot steering, and where the learners have moved its values.')),
    rangeSeg),
    h('div', { class: 'section-title' }, h('h2', null, 'Compare tunes'),
      h('span', { class: 'meta' }, 'Per 10 minutes of openpilot steering. Lower is better, except clean curves and engaged.')),
    h('section', { class: 'panel' }, h('div', { class: 'table-wrap' }, compareBody)),
    h('div', { class: 'section-title', style: { flexWrap: 'wrap' } }, h('h2', null, 'Drive by drive'), tuneSeg),
    legendRow, multiples,
    h('div', { class: 'section-title' }, h('h2', null, 'Learned values'),
      h('span', { class: 'meta' }, 'What the comma learned for the tune, against the tune’s own starting point.')),
    learnedGrid, learnedNote, tooltip);

  // ---- data in range ------------------------------------------------------------------------------------------------------
  const since = () => (state.range ? Date.now() / 1000 - state.range * 86400 : 0);
  const drivesInRange = () => trends.drives.filter((d) => (d.start || 0) >= since());

  function renderRange() {
    rangeSeg.replaceChildren(...RANGES.map((r) => h('button', { class: state.range === r.d ? 'on' : null, 'aria-pressed': String(state.range === r.d),
      onclick: () => { state.range = r.d; store.set('bc.tune.range', String(r.d)); renderAll(); } }, r.label)));
  }

  // ---- compare table ------------------------------------------------------------------------------------------------------
  function renderCompare() {
    const drives = drivesInRange();
    const rows = [];
    for (const p of [...PROFILES, null]) {
      const ds = drives.filter((d) => (p === null ? !PROFILES.includes(d.profile) : d.profile === p));
      if (!ds.length) continue;
      const steer = ds.reduce((a, d) => a + (d.steer_s || 0), 0);
      const sum = (k) => ds.reduce((a, d) => a + ((d.counts || {})[k] || 0), 0);
      const curves = ds.reduce((a, d) => a + (d.curves || 0), 0), clean = ds.reduce((a, d) => a + (d.clean_curves || 0), 0);
      const held = ds.filter((d) => d.limited_pct !== null && d.limited_pct !== undefined && d.steer_s);
      const heldS = held.reduce((a, d) => a + d.steer_s, 0);
      const eng = ds.filter((d) => d.engaged_pct !== null && d.engaged_pct !== undefined);
      const engW = eng.reduce((a, d) => a + (d.duration || 0), 0);
      rows.push({
        p, drives: ds.length, steer,
        rates: Object.fromEntries(KINDS.map((k) => [k, steer >= 60 ? (sum(k) * 600) / steer : null])),
        clean: curves ? (100 * clean) / curves : null, curves,
        held: heldS ? held.reduce((a, d) => a + d.limited_pct * d.steer_s, 0) / heldS : null,
        engaged: engW ? eng.reduce((a, d) => a + d.engaged_pct * (d.duration || 0), 0) / engW : null,
      });
    }
    if (!rows.length) {
      compareBody.replaceChildren(h('div', { class: 'panel-body' }, h('p', { class: 'muted', style: { margin: 0 } },
        'No drives with steering counts in this range yet.')));
      return;
    }
    const fair = rows.filter((r) => r.steer >= 600 && r.p);  // ten minutes of steering before a tune can be "best"
    const best = (get, low) => {
      const vals = fair.map(get).filter((v) => v !== null && v !== undefined);
      if (fair.length < 2 || !vals.length) return null;
      return low ? Math.min(...vals) : Math.max(...vals);
    };
    const cols = [
      ...KINDS.map((k) => ({ label: KIND_INFO[k].label, icon: KIND_INFO[k].icon, kind: k, get: (r) => r.rates[k], low: true, fmt: (v) => fmtNum(v, 2) })),
      { label: 'Clean curves', get: (r) => r.clean, low: false, fmt: (v) => fmtPct(v), sub: (r) => (r.curves ? `of ${r.curves}` : '') },
      { label: 'Held back', get: (r) => r.held, low: true, fmt: (v) => fmtPct(v) },
      { label: 'Engaged', get: (r) => r.engaged, low: false, fmt: (v) => fmtPct(v) },
    ];
    const bests = cols.map((c) => best(c.get, c.low));
    compareBody.replaceChildren(h('table', { class: 'compare' },
      h('thead', null, h('tr', null, h('th', null, 'Tune'), h('th', null, 'Drives'), h('th', null, 'Steering'),
        cols.map((c) => h('th', { class: c.kind ? `k-${c.kind}` : null }, c.icon ? icon(c.icon, 'kicon') : null, ` ${c.label}`)))),
      h('tbody', null, rows.map((r) => h('tr', null,
        h('td', null, r.p ? profileChip(r.p) : h('span', { class: 'chip' }, 'Not recorded')),
        h('td', null, String(r.drives)), h('td', null, fmtHours(r.steer)),
        cols.map((c, i) => {
          const v = c.get(r);
          const isBest = v !== null && v !== undefined && bests[i] !== null && Math.abs(v - bests[i]) < 1e-9 && r.steer >= 600 && r.p;
          return h('td', { class: isBest ? 'best' : null, title: isBest ? 'Best of the tunes with 10+ minutes of steering' : null },
            isBest ? icon('check', 'best-icon') : null, v === null || v === undefined ? '—' : c.fmt(v),
            c.sub && c.sub(r) ? h('span', { class: 'faint', style: { fontWeight: 400 } }, ` ${c.sub(r)}`) : null);
        }))))));
  }

  // ---- drive by drive: one small chart per kind, a bar per drive coloured by its tune --------------------------------------
  const charts = [];
  function renderTuneSeg() {
    const present = new Set(drivesInRange().map((d) => d.profile).filter((p) => PROFILES.includes(p)));
    const btn = (p, label) => h('button', { class: ['filter', state.tune === p && 'on'], 'aria-pressed': String(state.tune === p),
      onclick: () => { state.tune = p; history.replaceState(history.state, '', p ? `/tune?tune=${p}` : '/tune'); renderTune(); } },
    p ? h('span', { class: 'sw', style: { background: profileVar(p) } }) : null, label);
    tuneSeg.replaceChildren(btn('', 'All tunes'), ...PROFILES.filter((p) => present.has(p) || state.tune === p).map((p) => btn(p, profileLabel(p))));
    legendRow.replaceChildren(...[...present].map((p) => h('span', null, h('i', { style: { background: profileVar(p) } }), profileLabel(p))),
      h('span', null, h('i', { style: { background: 'var(--text-2)', height: '2px', width: '14px' } }), '5-drive average'));
  }

  function renderMultiples() {
    charts.length = 0;
    const drives = drivesInRange().filter((d) => (!state.tune || d.profile === state.tune) && d.per10);
    if (!drives.length) {
      multiples.replaceChildren(h('div', { class: 'panel', style: { gridColumn: '1 / -1' } }, h('div', { class: 'panel-body' },
        h('p', { class: 'muted', style: { margin: 0 } }, 'No drives with at least a minute of openpilot steering in this range.'))));
      return;
    }
    multiples.replaceChildren(...KINDS.map((k) => {
      const canvas = h('canvas');
      const steer = drives.reduce((a, d) => a + d.steer_s, 0);
      const total = drives.reduce((a, d) => a + ((d.counts || {})[k] || 0), 0);
      const avg = steer ? (total * 600) / steer : 0;
      const card = h('section', { class: `panel metric-card k-${k}` },
        h('div', { class: 'top' }, h('div', { class: 'label' }, icon(KIND_INFO[k].icon, 'kicon'), ` ${KIND_INFO[k].label} per 10 min`),
          h('span', { class: 'faint', style: { fontSize: '12.5px' } }, `${total} in ${drives.length} drive${drives.length === 1 ? '' : 's'}`)),
        h('div', { class: 'now' }, avg.toFixed(2), h('small', null, 'average')),
        h('div', { class: 'layers', style: { height: '150px', marginTop: '6px' } }, canvas));
      const chart = { k, canvas, drives, bars: [] };
      charts.push(chart);
      canvas.addEventListener('pointermove', (e) => hoverBar(chart, e));
      canvas.addEventListener('pointerleave', () => { tooltip.classList.remove('show'); drawMultiple(chart, null); });
      canvas.addEventListener('click', (e) => {
        const bar = barAt(chart, e.offsetX);
        if (bar) shell.navigate(`/drive/${bar.d.id}`);
      });
      return card;
    }));
    requestAnimationFrame(() => charts.forEach((c) => drawMultiple(c, null)));
  }

  function drawMultiple(chart, hot) {
    const { ctx, w, h: hh } = fitCanvas(chart.canvas);
    const pad = { l: 34, r: 6, t: 8, b: 22 };
    const pw = w - pad.l - pad.r, ph = hh - pad.t - pad.b;
    const vals = chart.drives.map((d) => d.per10[chart.k] || 0);
    const top = Math.max(0.5, ...vals) * 1.1;
    const ticks = niceTicks(0, top, 3);
    const yMax = Math.max(top, ticks[ticks.length - 1] || top);
    const Y = (v) => pad.t + (1 - v / yMax) * ph;
    ctx.font = '11px ui-sans-serif, system-ui, sans-serif';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of ticks) {
      ctx.fillStyle = v === 0 ? cssVar('--axis') : cssVar('--grid');
      ctx.fillRect(pad.l, Math.round(Y(v)) - 0.5, pw, 1);
      ctx.fillStyle = cssVar('--text-3');
      ctx.fillText(String(Math.round(v * 10) / 10), pad.l - 7, Y(v));
    }
    const n = chart.drives.length;
    const slot = pw / n;
    const bw = Math.max(1, Math.min(24, slot - 2));
    chart.bars = [];
    chart.drives.forEach((d, i) => {
      const v = d.per10[chart.k] || 0;
      const x = pad.l + i * slot + (slot - bw) / 2;
      chart.bars.push({ d, x0: pad.l + i * slot, x1: pad.l + (i + 1) * slot, v });
      const color = profileColor(d.profile);
      ctx.fillStyle = hot === i ? color : (hot === null ? color : withAlpha(color, 0.45));
      if (v > 0) {
        columnPath(ctx, x, Math.min(Y(v), Y(0) - 1), bw, Y(0));
        ctx.fill();
      } else {
        ctx.fillRect(x, Y(0) - 2, bw, 2);  // a drive with none still shows it was counted
      }
    });
    // five-drive rolling average, weighted by steering time
    if (n >= 3) {
      ctx.strokeStyle = cssVar('--text-2');
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();
      chart.drives.forEach((d, i) => {
        const win = chart.drives.slice(Math.max(0, i - 4), i + 1);
        const s = win.reduce((a, x) => a + x.steer_s, 0);
        const c = win.reduce((a, x) => a + ((x.counts || {})[chart.k] || 0), 0);
        const y = Y(s ? (c * 600) / s : 0);
        const x = pad.l + (i + 0.5) * slot;
        if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y);
      });
      ctx.stroke();
    }
    // first and last dates
    ctx.fillStyle = cssVar('--text-3');
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.fillText(fmtShortDate(chart.drives[0].start), pad.l, hh - 5);
    ctx.textAlign = 'right';
    if (n > 1) ctx.fillText(fmtShortDate(chart.drives[n - 1].start), w - pad.r, hh - 5);
  }

  function barAt(chart, x) {
    return chart.bars.find((b) => x >= b.x0 && x < b.x1) || null;
  }

  function hoverBar(chart, e) {
    const bar = barAt(chart, e.offsetX);
    if (!bar) { tooltip.classList.remove('show'); drawMultiple(chart, null); return; }
    drawMultiple(chart, chart.bars.indexOf(bar));
    const d = bar.d;
    const n = (d.counts || {})[chart.k] || 0;
    tooltip.replaceChildren(
      h('div', { class: 'tip-value' }, h('b', null, bar.v.toFixed(2)), ` ${KIND_INFO[chart.k].label.toLowerCase()} per 10 min`),
      h('div', null, profileChip(d.profile)),
      h('div', { class: 'faint' }, `${n} in ${Math.round(d.steer_s / 60)} min of steering`),
      h('div', { class: 'faint' }, fmtFull(d.start)),
      h('div', { class: 'faint', style: { marginTop: '4px' } }, 'Click to open the drive'));
    tooltip.classList.add('show');
    const r = chart.canvas.getBoundingClientRect();
    const tw = tooltip.offsetWidth, th = tooltip.offsetHeight;
    let left = r.left + window.scrollX + (bar.x0 + bar.x1) / 2 - tw / 2;
    left = Math.max(8, Math.min(left, window.scrollX + document.documentElement.clientWidth - tw - 8));
    tooltip.style.left = `${left}px`;
    tooltip.style.top = `${r.top + window.scrollY - th - 8}px`;
  }

  // ---- learned values ---------------------------------------------------------------------------------------------------------
  const learnedCharts = [];
  function learnedProfile() {
    if (state.tune) return state.tune;
    const recent = [...trends.drives].reverse().find((d) => PROFILES.includes(d.profile));
    if (recent) return recent.profile;
    return Object.keys(learned.profiles)[0] || '';
  }

  function renderLearned() {
    learnedCharts.length = 0;
    const p = learnedProfile();
    const rows = (learned.profiles[p] || []).filter((r) => r.t >= since());
    const latest = (learned.profiles[p] || []).slice(-1)[0];
    if (!p || !latest) {
      learnedGrid.replaceChildren(h('div', { class: 'panel', style: { gridColumn: '1 / -1' } }, h('div', { class: 'panel-body' },
        h('p', { class: 'muted', style: { margin: 0 } }, p ? `Nothing learned for ${profileLabel(p)} yet: values arrive with each sync.`
          : 'Nothing learned yet: values arrive with each sync.'))));
      learnedNote.textContent = '';
      return;
    }
    const cards = METRICS.map((m) => {
      const v = latest[m.key], b = latest[m.base];
      const delta = v !== null && v !== undefined && b ? ((v - b) / Math.abs(b)) * 100 : null;
      const cls = delta === null ? '' : Math.abs(delta) < 5 ? 'g' : Math.abs(delta) < 15 ? 'y' : 'r';
      const canvas = h('canvas');
      learnedCharts.push({ m, canvas, rows });
      return h('section', { class: 'panel metric-card', title: m.help },
        h('div', { class: 'top' }, h('div', { class: 'label' }, m.label),
          delta === null ? null : h('span', { class: `delta ${cls}` }, `${delta >= 0 ? '+' : '−'}${Math.abs(delta).toFixed(1)}%`)),
        h('div', { class: 'now' }, v === null || v === undefined ? '—' : fmtNum(v, m.digits), m.unit ? h('small', null, m.unit) : null,
          b ? h('small', null, `baseline ${fmtNum(b, m.digits)}`) : null),
        h('div', { class: 'layers', style: { height: '130px', marginTop: '8px' } }, canvas));
    });
    const bins = latest.bins || [];
    if (bins.length) {
      const canvas = h('canvas');
      learnedCharts.push({ bins, canvas, base: latest.delay_base });
      cards.push(h('section', { class: 'panel metric-card', style: { gridColumn: 'span 2' } },
        h('div', { class: 'top' }, h('div', { class: 'label' }, 'Steer delay by speed'),
          h('span', { class: 'timeline-legend', style: { margin: 0 } },
            h('span', null, h('i', { style: { background: 'var(--s1)' } }), 'Settled'),
            h('span', null, h('i', { style: { background: 'color-mix(in srgb, var(--s1) 40%, transparent)' } }), 'Still learning'))),
        h('div', { class: 'layers', style: { height: '170px', marginTop: '10px' } }, canvas)));
    }
    learnedGrid.replaceChildren(...cards);
    learnedNote.replaceChildren(profileChip(p), ` ${rows.length} reading${rows.length === 1 ? '' : 's'} in range. The comma sends its learned values each time it syncs; `,
      'the line is their history, the flat line the tune’s baseline (steer delay includes the learner’s +0.2 s).');
    requestAnimationFrame(drawLearned);
  }

  function drawLearned() {
    for (const c of learnedCharts) {
      if (c.bins) drawBins(c);
      else drawHistory(c);
    }
  }

  function drawHistory({ m, canvas, rows }) {
    const { ctx, w, h: hh } = fitCanvas(canvas);
    const pts = rows.filter((r) => r[m.key] !== null && r[m.key] !== undefined).map((r) => ({ t: r.t, v: r[m.key], b: r[m.base] }));
    const pad = { l: 44, r: 10, t: 10, b: 22 };
    const pw = w - pad.l - pad.r, ph = hh - pad.t - pad.b;
    if (!pts.length) {
      ctx.fillStyle = cssVar('--text-3');
      ctx.font = '12px ui-sans-serif, system-ui, sans-serif';
      ctx.fillText('No readings in this range', pad.l, hh / 2);
      return;
    }
    const base = pts[pts.length - 1].b;
    const all = pts.map((p) => p.v).concat(base ? [base] : []);
    let lo = Math.min(...all), hi = Math.max(...all);
    const spread = Math.max(hi - lo, Math.abs(hi) * 0.05, 1e-3);
    lo -= spread * 0.15; hi += spread * 0.15;
    const t0 = pts[0].t, t1 = Math.max(pts[pts.length - 1].t, t0 + 1);
    const X = (t) => pad.l + ((t - t0) / (t1 - t0)) * pw;
    const Y = (v) => pad.t + (1 - (v - lo) / (hi - lo)) * ph;
    ctx.font = '11px ui-sans-serif, system-ui, sans-serif';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of niceTicks(lo, hi, 3)) {
      ctx.fillStyle = cssVar('--grid');
      ctx.fillRect(pad.l, Math.round(Y(v)) - 0.5, pw, 1);
      ctx.fillStyle = cssVar('--text-3');
      ctx.fillText(fmtNum(v, m.digits > 2 ? 2 : 1), pad.l - 7, Y(v));
    }
    if (base) {  // the tune's baseline: a solid hairline, labelled
      ctx.fillStyle = cssVar('--text-3');
      ctx.fillRect(pad.l, Math.round(Y(base)) - 0.5, pw, 1);
      ctx.textAlign = 'left';
      ctx.textBaseline = 'bottom';
      ctx.fillText('baseline', pad.l + 4, Y(base) - 3);
    }
    ctx.strokeStyle = cssVar('--s1');
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    pts.forEach((p, i) => (i ? ctx.lineTo(X(p.t), Y(p.v)) : ctx.moveTo(X(p.t), Y(p.v))));
    ctx.stroke();
    const last = pts[pts.length - 1];
    ctx.beginPath();
    ctx.arc(pts.length > 1 ? X(last.t) : pad.l + pw / 2, Y(last.v), 4, 0, Math.PI * 2);
    ctx.fillStyle = cssVar('--s1');
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = cssVar('--surface');
    ctx.stroke();
    ctx.fillStyle = cssVar('--text-3');
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.fillText(fmtShortDate(t0), pad.l, hh - 5);
    if (pts.length > 1) { ctx.textAlign = 'right'; ctx.fillText(fmtShortDate(t1), w - pad.r, hh - 5); }
  }

  function drawBins({ bins, canvas, base }) {
    const { ctx, w, h: hh } = fitCanvas(canvas);
    const pad = { l: 44, r: 10, t: 12, b: 24 };
    const pw = w - pad.l - pad.r, ph = hh - pad.t - pad.b;
    const vals = bins.map((b) => b[1]).concat(base ? [base] : []);
    const yMax = Math.max(...vals) * 1.15;
    const ticks = niceTicks(0, yMax, 3);
    const top = Math.max(yMax, ticks[ticks.length - 1] || yMax);
    const Y = (v) => pad.t + (1 - v / top) * ph;
    ctx.font = '11px ui-sans-serif, system-ui, sans-serif';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of ticks) {
      ctx.fillStyle = v === 0 ? cssVar('--axis') : cssVar('--grid');
      ctx.fillRect(pad.l, Math.round(Y(v)) - 0.5, pw, 1);
      ctx.fillStyle = cssVar('--text-3');
      ctx.fillText(`${fmtNum(v, 2)} s`, pad.l - 7, Y(v));
    }
    const slot = pw / bins.length;
    const bw = Math.min(24, slot - 2);
    const s1 = cssVar('--s1');
    bins.forEach(([speed, delay, settled], i) => {
      const x = pad.l + i * slot + (slot - bw) / 2;
      ctx.fillStyle = settled ? s1 : withAlpha(s1, 0.4);
      columnPath(ctx, x, Y(delay), bw, Y(0));
      ctx.fill();
      ctx.fillStyle = cssVar('--text-3');
      ctx.textAlign = 'center';
      ctx.textBaseline = 'alphabetic';
      if (slot > 26 || i % 2 === 0) ctx.fillText(String(Math.round(speedValue(speed))), x + bw / 2, hh - 6);
    });
    if (base) {
      ctx.fillStyle = cssVar('--text-2');
      ctx.fillRect(pad.l, Math.round(Y(base)) - 0.5, pw, 1);
      ctx.textAlign = 'right';
      ctx.textBaseline = 'bottom';
      ctx.fillText(`baseline ${fmtNum(base, 2)} s`, w - pad.r, Y(base) - 3);
    }
    ctx.textAlign = 'left';
    ctx.textBaseline = 'alphabetic';
    ctx.fillStyle = cssVar('--text-3');
    ctx.fillText(speedUnit(), 4, hh - 6);
  }

  // ---- everything ---------------------------------------------------------------------------------------------------------------
  function renderTune() {
    renderTuneSeg();
    renderMultiples();
    renderLearned();
  }

  function renderAll() {
    renderRange();
    renderCompare();
    renderTune();
  }

  renderAll();
  const redraw = () => { charts.forEach((c) => drawMultiple(c, null)); drawLearned(); };
  cleanups.push(onResize(main, redraw), onThemeChange(redraw));
  const onUnits = () => renderLearned();
  window.addEventListener('bc:units', onUnits);
  cleanups.push(() => window.removeEventListener('bc:units', onUnits));
  return () => { cleanups.forEach((fn) => fn()); tooltip.remove(); };
}
