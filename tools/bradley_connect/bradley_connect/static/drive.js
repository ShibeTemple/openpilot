// One drive: the road video with a drive-time HUD, a scrubbable timeline of engagement and steering-watch events, charts that
// follow the playhead, the route, and panels for the totals, the steering watch, the tune, the learned values and the files.
import {
  api, h, icon, qs, fmtClock, fmtDist, fmtDuration, fmtFull, fmtSpeed, speedValue, speedUnit, fmtPct, fmtNum, fmtBytes,
  driveTitle, profileChip, KINDS, KIND_INFO, openMenu, openDialog, confirmDialog, toast, errorToast, copyText, startDownload,
  fitCanvas, cssVar, withAlpha, roundRect, niceTicks, lowerBound, valueAt, inSpans, onResize, onThemeChange, store,
} from './lib.js';
import { openDownload } from './download.js';
import { forgetDrive, rememberDrive } from './drives.js';

const ZOOMS = [{ label: 'Whole drive', s: 0 }, { label: '5 min', s: 300 }, { label: '1 min', s: 60 }];
const EVENT_WINDOW = 3.0;  // s an event stays on the HUD after it happens

export async function render(main, [key], shell, query) {
  main.replaceChildren(loading());
  let drive, tl;
  try {
    [drive, tl] = await Promise.all([api(`/api/v1/drives/${encodeURIComponent(key)}`),
      api(`/api/v1/drives/${encodeURIComponent(key)}/timeline`)]);
  } catch (e) {
    if (e.status === 404) {
      main.replaceChildren(h('div', { class: 'empty' }, h('h2', null, 'This drive is gone'),
        h('p', null, 'It was deleted, or the link is wrong.'), h('a', { class: 'btn primary', href: '/', 'data-link': '' }, 'All drives')));
      return null;
    }
    throw e;
  }
  return page(main, drive, tl, shell, query);
}

function loading() {
  return h('div', null,
    h('div', { class: 'shimmer', style: { height: '18px', width: '120px', borderRadius: '8px', marginBottom: '18px' } }),
    h('div', { class: 'shimmer', style: { height: '30px', width: '42%', borderRadius: '10px', marginBottom: '22px' } }),
    h('div', { class: 'drive-layout' },
      h('div', { class: 'drive-main' }, h('div', { class: 'player shimmer' }),
        h('div', { class: 'panel shimmer', style: { height: '120px' } })),
      h('div', { class: 'drive-side' }, h('div', { class: 'panel shimmer', style: { height: '260px' } }),
        h('div', { class: 'panel shimmer', style: { height: '200px' } }))));
}

function page(main, drive, tl, shell, query) {
  const id = drive.id;
  const base = `/api/v1/drives/${id}`;
  const cleanups = [];
  const T = Math.max(tl.duration || 0, drive.duration || 0, 1);
  const S = tl.series || {};
  const series = { t: S.t || [], v: S.v || [], des: S.des || [], act: S.act || [], cmd: S.cmd || [], out: S.out || [] };
  const engaged = tl.engaged || [], lat = tl.lat || [], gps = tl.gps || [], segs = tl.segments || [], thumbs = tl.thumbs || [];
  const events = buildEvents(tl);
  const st = { cur: 0, hoverT: null, zoom: Number(store.get('bc.zoom', '0')) || 0, quality: 'sd', playing: false };
  // state the side panels use while they are built
  let eventFilter = 'all';
  const eventList = h('ul', { class: 'events' });
  let lastMarked = null;
  const routeBase = h('canvas'), routeOver = h('canvas');
  let routeGeo = null;

  // ---- head ------------------------------------------------------------------------------------------------------------------
  const titleEl = h('h1', null, driveTitle(drive));
  const starBtn = h('button', { class: 'btn icon', 'aria-label': drive.starred ? 'Unstar (s)' : 'Star (s)', onclick: () => star() },
    icon(drive.starred ? 'starFill' : 'star'));
  if (drive.starred) starBtn.style.color = 'var(--warn)';
  const sub = h('div', { class: 'sub' }, h('span', null, fmtFull(drive.start || drive.created)), h('span', { class: 'faint' }, '·'),
    h('span', null, fmtDuration(drive.duration)), h('span', { class: 'faint' }, '·'), h('span', null, fmtDist(drive.distance)),
    drive.profile ? profileChip(drive.profile) : null,
    drive.device ? h('span', { class: 'chip' }, icon('device'), drive.device.name) : null);
  const head = h('div', { class: 'drive-head' },
    h('div', { style: { minWidth: 0 } }, titleEl, sub),
    h('div', { class: 'actions' }, starBtn,
      h('button', { class: 'btn', onclick: (e) => downloadMenu(e.currentTarget) }, icon('download'), 'Download'),
      h('button', { class: 'btn icon', 'aria-label': 'More', onclick: (e) => moreMenu(e.currentTarget) }, icon('more'))));
  const crumbs = h('div', { class: 'crumbs' },
    h('a', { href: '/', 'data-link': '', style: { display: 'inline-flex', alignItems: 'center', gap: '6px' } }, icon('arrowLeft'), 'Drives'),
    h('span', { style: { flex: 1 } }),
    h('a', { class: ['btn small ghost', !drive.older && 'hidden'], href: drive.older ? `/drive/${drive.older}` : '#', 'data-link': '',
      title: 'Earlier drive ([)' }, icon('left'), 'Earlier'),
    h('a', { class: ['btn small ghost', !drive.newer && 'hidden'], href: drive.newer ? `/drive/${drive.newer}` : '#', 'data-link': '',
      title: 'Later drive (])' }, 'Later', icon('right')));

  // ---- player ------------------------------------------------------------------------------------------------------------------
  const hasVideo = !!drive.video;
  let vmap = makeMap(drive.video_map);
  // stretches of the drive with no video (segments deleted on the comma before they synced, or never recorded)
  const gaps = hasVideo ? videoGaps(drive.video_map, T) : [];
  const gapAt = (t) => gaps.find(([a, b]) => t >= a && t < b) || null;
  let bust = 0;
  const video = h('video', { playsinline: '', muted: '', preload: 'metadata', poster: drive.poster || undefined });
  video.muted = true;
  const speedEl = h('b', null, '—');
  const speedUnitEl = h('span', null, speedUnit());
  const modeEl = h('span', { class: 'mode' }, h('span', { class: 'dot' }), 'OFF');
  const eventEl = h('span', { class: 'mode event hidden' });
  const hud = h('div', { class: 'hud' }, h('div', { class: 'speed' }, speedEl, speedUnitEl), modeEl, eventEl);
  const playBtn = h('button', { 'aria-label': 'Play (k)', onclick: () => togglePlay() }, icon('play'));
  const timeEl = h('span', { class: 'time' }, `0:00 / ${fmtClock(T)}`);
  const rateBtn = h('button', { class: 'rate', 'aria-label': 'Playback speed', onclick: () => cycleRate() }, '1×');
  const fsBtn = h('button', { 'aria-label': 'Full screen (f)', onclick: () => toggleFullscreen() }, icon('expand'));
  const hdBtn = drive.hd ? h('button', { class: 'pill-btn', 'aria-pressed': 'false', title: 'Full-resolution video (h)',
    onclick: () => toggleHD() }, 'HD') : null;
  const player = h('div', { class: 'player', tabindex: '-1' });
  if (hasVideo) {
    video.src = videoUrl('sd');
    player.append(video, hud, h('div', { class: 'player-top-right' }, hdBtn),
      h('button', { class: 'big-play', 'aria-label': 'Play', onclick: () => togglePlay() }, icon('play')),
      h('div', { class: 'controls' }, playBtn,
        h('button', { 'aria-label': 'Back 10 seconds (j)', onclick: () => seek(st.cur - 10) }, icon('back')),
        h('button', { 'aria-label': 'Forward 10 seconds (l)', onclick: () => seek(st.cur + 10) }, icon('fwd')),
        timeEl, h('span', { class: 'grow' }), rateBtn, fsBtn));
    video.addEventListener('play', () => { st.playing = true; player.classList.add('playing'); playBtn.replaceChildren(icon('pause')); loop(); });
    video.addEventListener('pause', () => { st.playing = false; player.classList.remove('playing'); playBtn.replaceChildren(icon('play')); syncFromVideo(); });
    video.addEventListener('ended', () => { st.playing = false; player.classList.remove('playing'); playBtn.replaceChildren(icon('play')); });
    video.addEventListener('seeked', () => { seekFellShort(); if (!st.playing) syncFromVideo(); });
    video.addEventListener('loadedmetadata', () => checkLength());
    video.addEventListener('click', () => togglePlay());
    video.addEventListener('dblclick', () => toggleFullscreen());
    video.addEventListener('error', () => {
      if (st.quality === 'hd') { toast('The HD video would not play here; back to the small video.', { bad: true }); toggleHD(); return; }
      player.append(noVideo('This browser could not play the video. Download it from the Files panel instead.'));
    });
  } else {
    if (drive.poster) player.append(h('img', { class: 'poster', src: drive.poster, alt: '' }));
    player.append(hud, noVideo(videoMissing(drive)));
  }
  const onFs = () => {
    const on = document.fullscreenElement === player;
    player.classList.toggle('fullscreen', on);
    fsBtn.replaceChildren(icon(on ? 'shrink' : 'expand'));
  };
  document.addEventListener('fullscreenchange', onFs);
  cleanups.push(() => document.removeEventListener('fullscreenchange', onFs));

  // ---- timeline ----------------------------------------------------------------------------------------------------------------
  const tlBase = h('canvas'), tlOver = h('canvas');
  const hoverFrame = h('div', { class: 'frame' });
  const hoverLabel = h('div', { class: 'num' });
  const hoverCard = h('div', { class: 'hover-card' }, hoverFrame, hoverLabel);
  const tlWrap = h('div', { class: 'timeline layers', tabindex: '0', role: 'slider', 'aria-label': 'Drive timeline',
    'aria-valuemin': '0', 'aria-valuemax': String(Math.round(T)) }, tlBase, tlOver, hoverCard);
  const legend = (cls, label, style) => h('span', null, h('i', { class: cls, style }), label);
  const tlPanel = h('section', { class: 'panel' },
    h('div', { class: 'panel-body', style: { paddingTop: '16px' } }, tlWrap,
      h('div', { class: 'timeline-legend' },
        legend(null, 'Steering', { background: 'var(--engaged)' }),
        legend(null, 'Engaged, not steering', { background: 'color-mix(in srgb, var(--engaged) 38%, transparent)' }),
        ...KINDS.map((k) => h('span', { class: `k-${k}` }, icon(KIND_INFO[k].icon, 'kicon'), KIND_INFO[k].label)),
        h('span', null, icon('bookmark', 'kicon'), 'Bookmark'),
        h('span', null, h('i', { style: { background: 'var(--text-3)', borderRadius: '50%', width: '7px', height: '7px' } }), 'Alert'))));

  // ---- charts ------------------------------------------------------------------------------------------------------------------
  const CHARTS = [
    { id: 'speed', name: 'Speed', fmt: (v) => Math.round(v), unit: () => speedUnit(), floor0: true,
      series: [{ key: 'v', label: 'Speed', color: '--s1', map: speedValue }] },
    { id: 'lat', name: 'Lateral acceleration', fmt: (v) => v.toFixed(2), unit: () => 'm/s²', symmetric: 0.5,
      series: [{ key: 'des', label: 'Requested', color: '--s1' }, { key: 'act', label: 'Actual', color: '--s2' }] },
    { id: 'torque', name: 'Steering torque', fmt: (v) => v.toFixed(2), unit: () => 'of max', symmetric: 0.2, limit: true,
      series: [{ key: 'cmd', label: 'Requested', color: '--s1' }, { key: 'out', label: 'Sent to the car', color: '--s2' }] },
  ];
  const zoomSeg = h('div', { class: 'seg', role: 'group', 'aria-label': 'Chart window' },
    ZOOMS.map((z) => h('button', { class: st.zoom === z.s ? 'on' : null, 'aria-pressed': String(st.zoom === z.s),
      onclick: () => setZoom(z.s) }, z.label)));
  const chartEls = CHARTS.map((c, i) => {
    const readouts = c.series.map((s) => {
      const value = h('b', { class: 'num' }, '—');
      return { s, value, el: h('span', null, h('i', { style: { background: `var(${s.color})` } }), value, ' ', s.label) };
    });
    if (c.limit) readouts.push({ el: h('span', null, h('i', { style: { background: 'var(--warn)', height: '8px', opacity: '.5' } }), 'Held back by the rate limit') });
    const baseC = h('canvas'), overC = h('canvas');
    const wrap = h('div', { class: 'layers', style: { height: i === CHARTS.length - 1 ? '142px' : '120px' } }, baseC, overC);
    const unitEl = h('span', { class: 'faint' }, ` · ${c.unit()}`);
    const el = h('div', { class: 'chart' },
      h('div', { class: 'chart-head' }, h('span', { class: 'name' }, c.name, unitEl),
        h('div', { class: 'legend' }, readouts.map((r) => r.el))), wrap);
    return { c, el, wrap, base: baseC, over: overC, readouts, unitEl, geo: null, last: i === CHARTS.length - 1 };
  });
  const hasLatData = series.des.some((v) => v !== null) || series.cmd.some((v) => v !== null);
  const chartsPanel = h('section', { class: 'panel' },
    h('div', { class: 'panel-head' }, h('h3', null, 'Signals'), zoomSeg),
    h('div', { class: 'panel-body' }, h('div', { class: 'charts' }, chartEls.map((x) => x.el)),
      h('div', { class: 'panel-note' }, hasLatData
        ? 'The green wash is where openpilot was steering. Hover for values, click to jump the video there.'
        : 'No steering data in these logs yet.')));

  // ---- side panels --------------------------------------------------------------------------------------------------------------
  let filesEl = filesPanel(drive);
  const side = h('div', { class: 'drive-side' },
    statsPanel(drive), steerPanel(drive), tunePanel(drive), eventsPanel(), routePanel(), filesEl, softwarePanel(drive));

  main.replaceChildren(crumbs, head,
    h('div', { class: 'drive-layout' }, h('div', { class: 'drive-main' }, player, tlPanel, chartsPanel), side));

  // ===================================================================================================================================
  // time
  function clamp(t) { return Math.max(0, Math.min(T, t)); }

  // the build in the URL: the video is rebuilt as segments arrive, and a browser that kept byte ranges of an earlier,
  // shorter build would otherwise seek in that one (landing at its end, in another part of the drive). `bust` forces a
  // fresh copy when the browser still has a wrong one (`bust`, declared with the player).
  function videoUrl(q) {
    const v = q === 'hd' ? drive.hd_v : drive.video_v;
    const params = [v ? `v=${encodeURIComponent(v)}` : null, bust ? `r=${bust}` : null].filter(Boolean);
    return `${base}/${q === 'hd' ? 'hd' : 'video'}.mp4${params.length ? `?${params.join('&')}` : ''}`;
  }
  function expectedLength() {  // seconds of video the server built, from its map
    const map = st.quality === 'hd' ? drive.hd_map : drive.video_map;
    return map && map.length ? map.reduce((sum, row) => sum + (row[2] || 0), 0) : null;
  }
  // a video shorter or longer than the server built is a stale copy: fetch it again once, and go back to where we were
  let reloaded = false;
  function reloadVideo(at) {
    if (reloaded) return false;
    reloaded = true;
    bust = Date.now();
    const wasPlaying = !video.paused;
    video.src = videoUrl(st.quality);
    video.addEventListener('loadedmetadata', () => {
      if (at !== null) { seekWant = Math.max(0, at); video.currentTime = seekWant; }
      if (wasPlaying) video.play().catch(() => {});
    }, { once: true });
    return true;
  }
  function checkLength() {
    const want = expectedLength();
    if (want && Number.isFinite(video.duration) && Math.abs(video.duration - want) > 2) reloadVideo(video.currentTime || null);
  }

  let seekWant = null, seekWarned = false;
  function seek(t) {
    st.cur = clamp(t);
    if (hasVideo) {
      const v = vmap.toVideo(st.cur);
      if (Number.isFinite(v)) { seekWant = Math.max(0, v); video.currentTime = seekWant; }
    }
    update();
  }

  let gapNoted = null;
  function noteGap(t) {  // a click where there's no video: say so, rather than the playhead jumping without a word
    const gap = gapAt(t);
    if (!gap || gap === gapNoted) return;
    gapNoted = gap;
    const after = gap[1] < T - 0.5 ? ` The video picks up at ${fmtClock(gap[1])}.` : '';
    toast(`No video from ${fmtClock(gap[0])} to ${fmtClock(gap[1])}: those segments never reached the server.${after}`);
  }

  function seekFellShort() {  // the browser put the video somewhere else than asked: say so once rather than jump silently
    const want = seekWant;
    seekWant = null;
    if (want === null || seekWarned || Math.abs(video.currentTime - want) < 3) return;
    if (reloadVideo(want)) return;
    seekWarned = true;
    const dur = Number.isFinite(video.duration) ? `${Math.round(video.duration)} s` : 'unknown';
    toast(`The video would not seek to ${Math.round(want)} s (it landed at ${Math.round(video.currentTime)} s, the browser reports ${dur} of video). Reload the page; if it keeps happening, tell Claude which browser this is.`, { bad: true });
  }

  function syncFromVideo() {
    st.cur = clamp(vmap.toDrive(video.currentTime));
    update();
  }

  let raf = 0;
  function loop() {
    cancelAnimationFrame(raf);
    const step = () => {
      if (!st.playing) return;
      st.cur = clamp(vmap.toDrive(video.currentTime));
      update();
      raf = requestAnimationFrame(step);
    };
    raf = requestAnimationFrame(step);
  }
  cleanups.push(() => cancelAnimationFrame(raf));

  function togglePlay() {
    if (!hasVideo) return;
    if (video.paused) video.play().catch(() => {}); else video.pause();
  }

  function cycleRate() {
    const rates = [1, 2, 4, 8];
    const next = rates[(rates.indexOf(video.playbackRate) + 1) % rates.length] || 1;
    video.playbackRate = next;
    rateBtn.textContent = `${next}×`;
  }

  function toggleFullscreen() {
    if (document.fullscreenElement) document.exitFullscreen().catch(() => {});
    else if (player.requestFullscreen) player.requestFullscreen().catch(() => {});
  }

  function toggleHD() {
    if (!drive.hd || !hasVideo) return;
    const wasPlaying = !video.paused;
    const keep = st.cur;
    st.quality = st.quality === 'hd' ? 'sd' : 'hd';
    vmap = makeMap(st.quality === 'hd' ? drive.hd_map : drive.video_map);
    hdBtn.classList.toggle('on', st.quality === 'hd');
    hdBtn.setAttribute('aria-pressed', String(st.quality === 'hd'));
    video.src = videoUrl(st.quality);
    video.addEventListener('loadedmetadata', () => {
      video.currentTime = Math.max(0, vmap.toVideo(keep));
      if (wasPlaying) video.play().catch(() => {});
    }, { once: true });
  }

  // everything that follows the playhead
  function update() {
    const t = st.cur;
    const v = valueAt(series.t, series.v, t);
    speedEl.textContent = v === null ? '—' : String(Math.round(speedValue(v)));
    const on = inSpans(engaged, t), steering = inSpans(lat, t);
    modeEl.className = `mode${on ? ' on' : ''}`;
    modeEl.replaceChildren(h('span', { class: 'dot' }), on ? (steering ? 'ENGAGED' : 'ENGAGED · NOT STEERING') : 'DISENGAGED');
    const ev = recentEvent(t);
    eventEl.classList.toggle('hidden', !ev);
    if (ev) {
      const info = eventInfo(ev);
      eventEl.className = `mode event${ev.kind ? ` k-${ev.kind}` : ''}`;
      eventEl.replaceChildren(icon(info.icon, 'kicon'), info.title);
    }
    timeEl.textContent = `${fmtClock(t)} / ${fmtClock(T)}`;
    tlWrap.setAttribute('aria-valuenow', String(Math.round(t)));
    tlWrap.setAttribute('aria-valuetext', fmtClock(t));
    if (st.zoom) drawCharts(); else drawChartOverlays();
    drawTimelineOver();
    drawRouteOver();
    markEvent(t);
  }

  function recentEvent(t) {
    let best = null;
    for (const e of events) {
      if (e.t > t + 0.05) break;
      if (t - e.t <= EVENT_WINDOW && e.type !== 'bookmark') best = e;
    }
    return best;
  }

  // ===================================================================================================================================
  // timeline drawing
  const TL = { padX: 7, track: [20, 46], ev: [52, 64], top: [4, 15], label: 80 };
  const tx = (t, w) => TL.padX + (t / T) * (w - TL.padX * 2);
  const xt = (x, w) => clamp(((x - TL.padX) / (w - TL.padX * 2)) * T);

  function drawTimeline() {
    const { ctx, w } = fitCanvas(tlBase);
    const [y0, y1] = TL.track;
    ctx.fillStyle = cssVar('--surface-3');
    roundRect(ctx, TL.padX, y0, w - TL.padX * 2, y1 - y0, 8);
    ctx.fill();
    ctx.save();
    roundRect(ctx, TL.padX, y0, w - TL.padX * 2, y1 - y0, 8);
    ctx.clip();
    const green = cssVar('--engaged');
    ctx.fillStyle = withAlpha(green, 0.38);
    for (const [s, e] of engaged) ctx.fillRect(tx(s, w), y0, Math.max(1.5, tx(e, w) - tx(s, w)), y1 - y0);
    ctx.fillStyle = green;
    for (const [s, e] of lat) ctx.fillRect(tx(s, w), y0, Math.max(1.5, tx(e, w) - tx(s, w)), y1 - y0);
    // no video: diagonal hatching over the track
    ctx.strokeStyle = withAlpha(cssVar('--text'), 0.22);
    ctx.lineWidth = 1;
    for (const [a, b] of gaps) {
      const x0 = tx(a, w), x1 = tx(b, w);
      ctx.save();
      ctx.beginPath();
      ctx.rect(x0, y0, Math.max(1, x1 - x0), y1 - y0);
      ctx.clip();
      ctx.fillStyle = withAlpha(cssVar('--surface-3'), 0.7);
      ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
      ctx.beginPath();
      for (let x = x0 - (y1 - y0); x < x1; x += 6) { ctx.moveTo(x, y1); ctx.lineTo(x + (y1 - y0), y0); }
      ctx.stroke();
      ctx.restore();
    }
    ctx.restore();
    // steering-watch events and takeovers: a pin each, coloured and listed in the legend
    for (const e of events) {
      if (!e.kind) continue;
      ctx.fillStyle = cssVar(`--k-${e.kind}`);
      roundRect(ctx, tx(e.t, w) - 2.5, TL.ev[0], 5, TL.ev[1] - TL.ev[0], 2.5);
      ctx.fill();
    }
    // bookmarks and alerts above the track
    for (const e of events) {
      const x = tx(e.t, w);
      if (e.type === 'bookmark') {
        ctx.fillStyle = cssVar('--accent');
        ctx.beginPath();
        ctx.moveTo(x - 4, TL.top[0]);
        ctx.lineTo(x + 4, TL.top[0]);
        ctx.lineTo(x + 4, TL.top[1]);
        ctx.lineTo(x, TL.top[1] - 3);
        ctx.lineTo(x - 4, TL.top[1]);
        ctx.closePath();
        ctx.fill();
      } else if (e.type === 'alert') {
        ctx.fillStyle = cssVar('--text-3');
        ctx.beginPath();
        ctx.arc(x, (TL.top[0] + TL.top[1]) / 2, 2.6, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    // time labels
    ctx.fillStyle = cssVar('--text-3');
    ctx.font = '11px ui-sans-serif, system-ui, sans-serif';
    ctx.textBaseline = 'alphabetic';
    const step = timeStep(T, w, 76);
    for (let t = 0; t <= T + 0.01; t += step) {
      const x = tx(t, w);
      const label = fmtClock(t);
      const tw = ctx.measureText(label).width;
      ctx.textAlign = 'left';
      const left = Math.min(Math.max(x - tw / 2, 0), w - tw);
      ctx.fillText(label, left, TL.label);
    }
    drawTimelineOver();
  }

  function drawTimelineOver() {
    const { ctx, w } = fitCanvas(tlOver);
    if (st.zoom) {  // the charts' window
      const [a, b] = chartWindow();
      ctx.strokeStyle = cssVar('--text-2');
      ctx.lineWidth = 1.5;
      roundRect(ctx, tx(a, w), TL.track[0] - 3, Math.max(4, tx(b, w) - tx(a, w)), TL.track[1] - TL.track[0] + 6, 6);
      ctx.stroke();
    }
    if (st.hoverT !== null) {
      ctx.fillStyle = cssVar('--text-2');
      ctx.fillRect(Math.round(tx(st.hoverT, w)) - 0.5, TL.top[0], 1, TL.ev[1] - TL.top[0]);
    }
    const x = tx(st.cur, w);
    ctx.fillStyle = cssVar('--text');
    roundRect(ctx, x - 1, TL.top[0], 2, TL.ev[1] - TL.top[0] + 2, 1);
    ctx.fill();
    ctx.beginPath();
    ctx.arc(x, (TL.track[0] + TL.track[1]) / 2, 6.5, 0, Math.PI * 2);
    ctx.fillStyle = cssVar('--text');
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = cssVar('--surface');
    ctx.stroke();
  }

  let dragging = false;
  tlWrap.addEventListener('pointerdown', (e) => {
    dragging = true;
    tlWrap.setPointerCapture(e.pointerId);
    const t = xt(e.offsetX, tlWrap.clientWidth);
    seek(t);
    noteGap(t);
  });
  tlWrap.addEventListener('pointermove', (e) => {
    const w = tlWrap.clientWidth;
    st.hoverT = xt(e.offsetX, w);
    if (dragging) seek(st.hoverT);
    showHoverCard(e.offsetX, w);
    drawTimelineOver();
  });
  const endDrag = () => { dragging = false; };
  tlWrap.addEventListener('pointerup', endDrag);
  tlWrap.addEventListener('pointercancel', endDrag);
  tlWrap.addEventListener('pointerleave', () => {
    st.hoverT = null;
    hoverCard.classList.remove('show');
    drawTimelineOver();
  });
  tlWrap.addEventListener('keydown', (e) => {
    if (e.key === 'ArrowLeft') { seek(st.cur - 5); e.preventDefault(); e.stopPropagation(); }
    if (e.key === 'ArrowRight') { seek(st.cur + 5); e.preventDefault(); e.stopPropagation(); }
    if (e.key === 'Home') { seek(0); e.preventDefault(); }
    if (e.key === 'End') { seek(T); e.preventDefault(); }
  });

  function showHoverCard(x, w) {
    const t = st.hoverT;
    const near = events.filter((e) => Math.abs(tx(e.t, w) - x) <= 6);
    const ev = near.length ? near.reduce((a, b) => (Math.abs(a.t - t) < Math.abs(b.t - t) ? a : b)) : null;
    hoverLabel.replaceChildren(h('b', null, fmtClock(t)), ev ? ` · ${eventInfo(ev).title}` : gapAt(t) ? ' · no video' : '');
    const frame = frameAt(t);
    hoverFrame.classList.toggle('hidden', !frame);
    if (frame) {
      hoverFrame.style.backgroundImage = `url("${frame.url}")`;
      hoverFrame.style.backgroundSize = frame.size;
      hoverFrame.style.backgroundPosition = frame.pos;
    }
    const cw = hoverCard.offsetWidth || 180;
    hoverCard.style.left = `${Math.min(Math.max(x, cw / 2), w - cw / 2)}px`;
    hoverCard.classList.add('show');
  }

  function frameAt(t) {
    const seg = segs.find(([, s, e]) => t >= s && t <= e) || segs[Math.min(segs.length - 1, Math.floor(t / 60))];
    if (!seg || !thumbs.length) return null;
    const idx = seg[0];
    let p = thumbs.indexOf(idx);
    if (p < 0) p = Math.max(0, lowerBound(thumbs, idx) - 1);
    if (drive.sprite && drive.sprite.frames > 0) {
      const n = drive.sprite.frames, m = thumbs.length;
      const i = Math.min(n - 1, Math.floor((p * n) / m));
      return { url: drive.sprite.url, size: `${n * 100}% 100%`, pos: n > 1 ? `${(i / (n - 1)) * 100}% 0` : '0 0' };
    }
    return { url: `${base}/thumbs/${thumbs[p]}.jpg`, size: 'cover', pos: 'center' };
  }

  // ===================================================================================================================================
  // charts
  function chartWindow() {
    if (!st.zoom || st.zoom >= T) return [0, T];
    const half = st.zoom / 2;
    let a = st.cur - half, b = st.cur + half;
    if (a < 0) { b -= a; a = 0; }
    if (b > T) { a -= b - T; b = T; }
    return [Math.max(0, a), Math.min(T, b)];
  }

  function setZoom(s) {
    st.zoom = s;
    store.set('bc.zoom', String(s));
    for (const [i, b] of [...zoomSeg.children].entries()) {
      b.classList.toggle('on', ZOOMS[i].s === s);
      b.setAttribute('aria-pressed', String(ZOOMS[i].s === s));
    }
    drawCharts();
    drawTimelineOver();
  }

  function drawCharts() {
    const [a, b] = chartWindow();
    for (const ch of chartEls) drawChart(ch, a, b);
    drawChartOverlays();
  }

  function drawChart(ch, t0, t1) {
    const { c } = ch;
    const { ctx, w, h: hh } = fitCanvas(ch.base);
    const pad = { l: 40, r: 8, t: 8, b: ch.last ? 30 : 8 };
    const pw = w - pad.l - pad.r, ph = hh - pad.t - pad.b;
    const span = Math.max(1e-6, t1 - t0);
    const X = (t) => pad.l + ((t - t0) / span) * pw;
    const ts = series.t;
    const i0 = Math.max(0, lowerBound(ts, t0) - 1), i1 = Math.min(ts.length, lowerBound(ts, t1) + 1);
    // y domain from what is in view
    let lo = Infinity, hi = -Infinity;
    for (const s of c.series) {
      const vs = series[s.key];
      for (let i = i0; i < i1; i++) {
        const v = vs[i];
        if (v === null || v === undefined) continue;
        const y = s.map ? s.map(v) : v;
        if (y < lo) lo = y;
        if (y > hi) hi = y;
      }
    }
    if (!Number.isFinite(lo)) { lo = c.floor0 ? 0 : -1; hi = c.floor0 ? 10 : 1; }
    if (c.symmetric !== undefined) {
      const m = Math.max(Math.abs(lo), Math.abs(hi), c.symmetric) * 1.1;
      lo = -m; hi = m;
    } else {
      if (c.floor0) lo = 0;
      hi = hi + (hi - lo) * 0.08 || 1;
    }
    const Y = (v) => pad.t + (1 - (v - lo) / (hi - lo)) * ph;
    ch.geo = { pad, pw, ph, t0, t1, X, Y, lo, hi, w, hh };

    // steering wash
    ctx.fillStyle = withAlpha(cssVar('--engaged'), 0.08);
    for (const [s, e] of lat) {
      if (e < t0 || s > t1) continue;
      const xa = Math.max(pad.l, X(s)), xb = Math.min(pad.l + pw, X(e));
      ctx.fillRect(xa, pad.t, Math.max(1, xb - xa), ph);
    }
    // grid and y labels
    ctx.font = '11px ui-sans-serif, system-ui, sans-serif';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of niceTicks(lo, hi, 3)) {
      const y = Math.round(Y(v)) + 0.5;
      if (y < pad.t - 1 || y > pad.t + ph + 1) continue;
      ctx.fillStyle = v === 0 && c.symmetric !== undefined ? cssVar('--axis') : cssVar('--grid');
      ctx.fillRect(pad.l, y - 0.5, pw, 1);
      ctx.fillStyle = cssVar('--text-3');
      ctx.fillText(fmtTick(v), pad.l - 8, y);
    }
    // torque the rate limit held back: the gap between requested and sent
    if (c.limit) {
      ctx.fillStyle = withAlpha(cssVar('--warn'), 0.28);
      const A = series.cmd, B = series.out;
      for (let i = i0; i < i1 - 1; i++) {
        const a0 = A[i], b0 = B[i], a1 = A[i + 1], b1 = B[i + 1];
        if (a0 === null || b0 === null || a1 === null || b1 === null) continue;
        if (Math.abs(a0 - b0) <= 0.05 && Math.abs(a1 - b1) <= 0.05) continue;
        ctx.beginPath();
        ctx.moveTo(X(ts[i]), Y(a0));
        ctx.lineTo(X(ts[i + 1]), Y(a1));
        ctx.lineTo(X(ts[i + 1]), Y(b1));
        ctx.lineTo(X(ts[i]), Y(b0));
        ctx.closePath();
        ctx.fill();
      }
    }
    // lines, 2 px, broken where there is no value
    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.l, pad.t - 2, pw, ph + 4);
    ctx.clip();
    for (const s of c.series) {
      const vs = series[s.key];
      ctx.strokeStyle = cssVar(s.color);
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.beginPath();
      let pen = false;
      let lastT = -1e9;
      for (let i = i0; i < i1; i++) {
        const v = vs[i];
        if (v === null || v === undefined || ts[i] - lastT > 3) pen = false;
        if (v === null || v === undefined) continue;
        const x = X(ts[i]), y = Y(s.map ? s.map(v) : v);
        if (pen) ctx.lineTo(x, y); else ctx.moveTo(x, y);
        pen = true;
        lastT = ts[i];
      }
      ctx.stroke();
    }
    ctx.restore();
    // x labels under the last chart
    if (ch.last) {
      ctx.fillStyle = cssVar('--text-3');
      ctx.textBaseline = 'alphabetic';
      const step = timeStep(span, pw, 70);
      for (let t = Math.ceil(t0 / step) * step; t <= t1 + 1e-6; t += step) {
        const label = fmtClock(t);
        const x = X(t);
        const tw = ctx.measureText(label).width;
        ctx.textAlign = 'left';
        ctx.fillText(label, Math.min(Math.max(x - tw / 2, pad.l), w - tw), hh - 8);
      }
    }
  }

  function drawChartOverlays() {
    const t = st.hoverT !== null ? st.hoverT : st.cur;
    for (const ch of chartEls) {
      const { ctx } = fitCanvas(ch.over);
      const g = ch.geo;
      if (!g) continue;
      const inView = (x) => x >= g.pad.l - 1 && x <= g.pad.l + g.pw + 1;
      if (st.hoverT !== null && inView(g.X(st.hoverT))) {
        ctx.fillStyle = cssVar('--text-2');
        ctx.fillRect(Math.round(g.X(st.hoverT)) - 0.5, g.pad.t, 1, g.ph);
      }
      const xp = g.X(st.cur);
      if (inView(xp)) {
        ctx.fillStyle = cssVar('--text');
        ctx.fillRect(Math.round(xp) - 1, g.pad.t, 2, g.ph);
      }
      // a dot where the readout's time meets each line
      const xr = g.X(t);
      for (const r of ch.readouts) {
        if (!r.s) continue;
        const v = valueAt(series.t, series[r.s.key], t);
        r.value.textContent = v === null ? '—' : ch.c.fmt(r.s.map ? r.s.map(v) : v);
        if (v === null || !inView(xr)) continue;
        const y = g.Y(r.s.map ? r.s.map(v) : v);
        ctx.beginPath();
        ctx.arc(xr, y, 4, 0, Math.PI * 2);
        ctx.fillStyle = cssVar(r.s.color);
        ctx.fill();
        ctx.lineWidth = 2;
        ctx.strokeStyle = cssVar('--surface');
        ctx.stroke();
      }
    }
  }

  for (const ch of chartEls) {
    const g = () => ch.geo;
    ch.wrap.addEventListener('pointermove', (e) => {
      const geo = g();
      if (!geo) return;
      const f = (e.offsetX - geo.pad.l) / geo.pw;
      if (f < 0 || f > 1) { st.hoverT = null; drawChartOverlays(); return; }
      st.hoverT = geo.t0 + f * (geo.t1 - geo.t0);
      drawChartOverlays();
      drawTimelineOver();
    });
    ch.wrap.addEventListener('pointerleave', () => { st.hoverT = null; drawChartOverlays(); drawTimelineOver(); });
    ch.wrap.addEventListener('click', (e) => {
      const geo = g();
      if (!geo) return;
      const f = (e.offsetX - geo.pad.l) / geo.pw;
      if (f >= 0 && f <= 1) seek(geo.t0 + f * (geo.t1 - geo.t0));
    });
  }

  // ===================================================================================================================================
  // side panels
  function statsPanel(d) {
    const stat = (k, v, unit, bar) => h('div', { class: 'stat' }, h('div', { class: 'k' }, k),
      h('div', { class: 'v' }, v, unit ? h('small', null, unit) : null),
      bar !== undefined && bar !== null ? h('div', { class: 'bar' }, h('i', { style: { width: `${Math.min(100, bar)}%` } })) : null);
    const [dv, du] = fmtDist(d.distance).split(' ');
    return h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h3', null, 'Drive')),
      h('div', { class: 'panel-body' }, h('div', { class: 'stats' },
        stat('Distance', dv, du),
        stat('Time', fmtClock(d.duration)),
        stat('Engaged', d.engaged_pct === null ? '—' : Math.round(d.engaged_pct), d.engaged_pct === null ? '' : '%', d.engaged_pct),
        stat('openpilot steering', d.steering_pct === null ? '—' : Math.round(d.steering_pct), d.steering_pct === null ? '' : '%', d.steering_pct),
        stat('Average speed', d.speed_avg ? Math.round(speedValue(d.speed_avg)) : '—', speedUnit()),
        stat('Top speed', d.speed_max ? Math.round(speedValue(d.speed_max)) : '—', speedUnit()),
        stat('Takeovers', String(d.overrides || 0)),
        stat('Bookmarks', String(d.bookmarks || 0)))));
  }

  function steerPanel(d) {
    const s = d.steer;
    const panel = h('section', { class: 'panel' });
    const headEl = h('div', { class: 'panel-head' }, h('h3', null, 'Steering watch'));
    if (!s) {
      panel.append(headEl, h('div', { class: 'panel-body' }, h('p', { class: 'muted', style: { margin: 0 } },
        d.processing ? 'Counting while the logs are processed…' : 'No steering counts for this drive yet: they come from the comma or the logs.')));
      return panel;
    }
    const counts = s.counts || {};
    const steerMin = (s.steer_s || 0) / 60;
    const rate = (n) => (s.steer_s >= 60 ? `${((n * 600) / s.steer_s).toFixed(1)} / 10 min` : '');
    const help = h('div', { class: 'panel-note hidden' }, KINDS.map((k) => h('p', { style: { margin: '6px 0' } },
      h('b', null, `${KIND_INFO[k].label}: `), KIND_INFO[k].help)),
    h('p', { style: { margin: '6px 0' } }, h('b', null, 'Held back: '),
      'the share of steering time the car’s torque rate limit kept the sent torque behind the request.'));
    headEl.append(h('button', { class: 'btn ghost small', onclick: () => help.classList.toggle('hidden') }, icon('info'), 'What these mean'));
    const curvesPct = s.curves ? Math.round((100 * (s.clean_curves || 0)) / s.curves) : null;
    const limited = s.steer_s > 1 && s.limited_s !== undefined && s.limited_s !== null ? (100 * s.limited_s) / s.steer_s : null;
    const sourceText = { device: 'Counted live on the comma at 100 Hz.', rlog: 'Counted from the full logs (100 Hz).',
      qlog: 'Counted from the small logs (10 Hz); the full logs give finer counts.' }[d.steer_source] || '';
    panel.append(headEl, h('div', { class: 'panel-body' },
      h('div', { class: 'counts' }, KINDS.map((k) => h('div', { class: `count k-${k}`, title: KIND_INFO[k].help },
        h('div', { class: 'l' }, icon(KIND_INFO[k].icon), KIND_INFO[k].label),
        h('div', { class: 'n' }, String(counts[k] || 0)), h('div', { class: 'r' }, rate(counts[k] || 0) || ' ')))),
      h('div', { class: 'quality' },
        h('div', null, h('div', { class: 'k' }, 'Clean curves'),
          h('div', { class: 'v' }, s.curves ? `${s.clean_curves || 0} of ${s.curves}` : '—'),
          curvesPct !== null ? h('div', { class: 'bar' }, h('i', { style: { width: `${curvesPct}%` } })) : null),
        h('div', null, h('div', { class: 'k' }, 'Held back'), h('div', { class: 'v' }, limited === null ? '—' : fmtPct(limited)),
          limited !== null ? h('div', { class: 'bar' }, h('i', { style: { width: `${Math.min(100, limited)}%`, background: 'var(--warn)' } })) : null),
        h('div', null, h('div', { class: 'k' }, 'Steering'), h('div', { class: 'v' }, steerMin >= 1 ? `${Math.round(steerMin)} min` : `${Math.round(s.steer_s || 0)} s`))),
      h('div', { class: 'panel-note' }, sourceText), help));
    return panel;
  }

  function tunePanel(d) {
    const panel = h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h3', null, 'Tune and learned values')));
    const body = h('div', { class: 'panel-body' });
    panel.append(body);
    const set = d.settings || {};
    const onOff = (v) => (v === undefined || v === null ? '—' : v ? 'On' : 'Off');
    const rows = [['Lateral tune', d.profile ? profileChip(d.profile) : h('span', { class: 'faint' }, 'Not recorded')]];
    if (d.settings) {
      rows.push(['27jwong gen2 long tune', onOff(set.JwongGen2LongTune)], ['MRCC only', onOff(set.MrccOnly)],
        ['MRCC stop and go', onOff(set.MrccStopAndGo)], ['Tire correction', onOff(set.JwongTireCorrection)]);
    }
    body.append(h('dl', { class: 'kv' }, rows.flatMap(([k, v]) => [h('dt', null, k), h('dd', null, v)])));
    const L = d.learned || {};
    const start = L.start || {}, end = L.end || {}, b = L.baseline || null;
    const defs = [
      ['Steer delay', 'delay', b ? b.steer_actuator_delay + 0.2 : null, 3, 's'],
      ['Friction', 'friction', b ? b.friction : null, 3, ''],
      ['Lat accel factor', 'laf', b ? b.lat_accel_factor : null, 3, ''],
      ['Steer ratio', 'steer_ratio', b ? b.steer_ratio : null, 2, ''],
    ].filter(([, k]) => end[k] !== undefined || start[k] !== undefined);
    if (defs.length) {
      const table = h('table', { class: 'learned-table' },
        h('thead', null, h('tr', null, h('th', null, ''), h('th', null, b ? 'Baseline' : ''), h('th', null, 'Start'), h('th', null, 'End'),
          h('th', null, b ? 'vs baseline' : 'Change'))),
        h('tbody', null, defs.map(([label, k, baseV, digits, unit]) => {
          const ref = baseV !== null ? baseV : start[k];
          const e = end[k] !== undefined ? end[k] : start[k];
          let delta = null;
          if (ref && e !== undefined && e !== null) delta = ((e - ref) / Math.abs(ref)) * 100;
          const cls = delta === null ? '' : Math.abs(delta) < 5 ? 'g' : Math.abs(delta) < 15 ? 'y' : 'r';
          return h('tr', null, h('td', null, label, unit ? h('span', { class: 'faint' }, ` ${unit}`) : null),
            h('td', null, baseV !== null ? fmtNum(baseV, digits) : ''), h('td', null, fmtNum(start[k], digits)),
            h('td', null, fmtNum(e, digits)),
            h('td', null, delta === null ? '—' : h('span', { class: `delta ${cls}` }, `${delta >= 0 ? '+' : '−'}${Math.abs(delta).toFixed(1)}%`)));
        })));
      body.append(h('div', { style: { marginTop: '16px' } }, table),
        h('div', { class: 'panel-note' }, b
          ? 'Baseline is the tune’s starting point (steer delay includes the learner’s +0.2 s). Green within 5%, amber within 15%.'
          : 'This drive has no tune baseline (it predates the steering watch); the change is start to end.'));
    } else {
      body.append(h('p', { class: 'panel-note' }, 'No learned values in this drive’s logs.'));
    }
    return panel;
  }

  function eventsPanel() {
    const groups = {
      all: ['All', () => true],
      steer: ['Steering', (e) => e.kind && e.kind !== 'override'],
      override: ['Takeovers', (e) => e.kind === 'override'],
      alert: ['Alerts', (e) => e.type === 'alert'],
      bookmark: ['Bookmarks', (e) => e.type === 'bookmark'],
    };
    const chips = h('div', { class: 'filters', style: { marginBottom: '8px' } });
    const draw = () => {
      chips.replaceChildren(...Object.entries(groups).map(([key, [label, fn]]) => {
        const n = events.filter(fn).length;
        if (!n && key !== 'all') return null;
        return h('button', { class: ['filter', eventFilter === key && 'on'], style: { height: '30px', padding: '0 11px' },
          onclick: () => { eventFilter = key; draw(); } }, label, h('span', { class: 'faint' }, String(n)));
      }).filter(Boolean));
      const fn = groups[eventFilter][1];
      const shown = events.filter(fn);
      eventList.replaceChildren(...(shown.length ? shown.map((e) => {
        const info = eventInfo(e);
        const li = h('li', { tabindex: '0', onclick: () => seek(e.t - 2), onkeydown: (k) => { if (k.key === 'Enter') seek(e.t - 2); } },
          h('span', { class: 't' }, fmtClock(e.t)),
          h('span', { class: `ic${e.kind ? ` k-${e.kind}` : ''}`, style: { background: 'var(--surface-2)' } },
            icon(info.icon, 'kicon')),
          h('span', { class: 'what' }, info.title, info.detail ? h('small', null, info.detail) : null));
        li.dataset.t = String(e.t);
        return li;
      }) : [h('li', { class: 'faint', style: { cursor: 'default' } }, 'Nothing here.')]));
    };
    draw();
    return h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h3', null, 'Events')),
      h('div', { class: 'panel-body' }, chips, eventList));
  }

  function markEvent(t) {
    let found = null;
    for (const li of eventList.children) {
      if (li.dataset.t === undefined) continue;
      if (Number(li.dataset.t) <= t + 0.05) found = li; else break;
    }
    if (found === lastMarked) return;
    if (lastMarked) lastMarked.classList.remove('now');
    if (found) found.classList.add('now');
    lastMarked = found;
  }

  // the route, drawn from the GPS track (no map tiles, nothing leaves the server)
  function routePanel() {
    if (gps.length < 2) return null;
    const wrap = h('div', { class: 'layers route-map' }, routeBase, routeOver);
    wrap.addEventListener('click', (e) => {
      if (!routeGeo) return;
      let best = null, bd = 1e9;
      for (const p of routeGeo.pts) {
        const d = (p.x - e.offsetX) ** 2 + (p.y - e.offsetY) ** 2;
        if (d < bd) { bd = d; best = p; }
      }
      if (best && bd < 900) seek(best.t);
    });
    return h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h3', null, 'Route')),
      h('div', { class: 'panel-body' }, wrap,
        h('div', { class: 'panel-note' }, 'Green where openpilot steered. Click the line to jump there. Drawn from the drive’s GPS; no map service is used.')));
  }

  function drawRoute() {
    if (gps.length < 2) return;
    const { ctx, w, h: hh } = fitCanvas(routeBase);
    const lat0 = gps.reduce((a, p) => a + p[1], 0) / gps.length;
    const k = Math.cos((lat0 * Math.PI) / 180);
    const xs = gps.map((p) => p[2] * k), ys = gps.map((p) => -p[1]);
    const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
    const pad = 14;
    const scale = Math.min((w - pad * 2) / Math.max(maxX - minX, 1e-9), (hh - pad * 2) / Math.max(maxY - minY, 1e-9));
    const ox = (w - (maxX - minX) * scale) / 2, oy = (hh - (maxY - minY) * scale) / 2;
    const pts = gps.map((p, i) => ({ t: p[0], x: ox + (xs[i] - minX) * scale, y: oy + (ys[i] - minY) * scale }));
    routeGeo = { pts };
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.lineWidth = 3;
    const green = cssVar('--engaged'), grey = cssVar('--text-3');
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      if (b.t - a.t > 30) continue;
      ctx.strokeStyle = inSpans(lat, (a.t + b.t) / 2) ? green : grey;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    const dot = (p, fill) => {
      ctx.beginPath();
      ctx.arc(p.x, p.y, 5, 0, Math.PI * 2);
      ctx.fillStyle = fill;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = cssVar('--surface');
      ctx.stroke();
    };
    dot(pts[0], cssVar('--text-2'));
    dot(pts[pts.length - 1], cssVar('--text'));
    drawRouteOver();
  }

  function drawRouteOver() {
    if (!routeGeo) return;
    const { ctx } = fitCanvas(routeOver);
    const pts = routeGeo.pts;
    const t = st.cur;
    let i = 0;
    while (i < pts.length - 1 && pts[i + 1].t <= t) i++;
    const a = pts[i], b = pts[Math.min(i + 1, pts.length - 1)];
    const f = b.t > a.t ? Math.max(0, Math.min(1, (t - a.t) / (b.t - a.t))) : 0;
    const x = a.x + (b.x - a.x) * f, y = a.y + (b.y - a.y) * f;
    ctx.beginPath();
    ctx.arc(x, y, 9, 0, Math.PI * 2);
    ctx.fillStyle = withAlpha(cssVar('--accent'), 0.25);
    ctx.fill();
    ctx.beginPath();
    ctx.arc(x, y, 5, 0, Math.PI * 2);
    ctx.fillStyle = cssVar('--accent');
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = cssVar('--surface');
    ctx.stroke();
  }

  function filesPanel(d) {
    const f = d.files || {};
    const segFiles = d.segment_files || [];
    const map = h('div', { class: 'segmap', role: 'list', 'aria-label': 'Segments' }, segFiles.map((s) => {
      const have = s.have || {}, dev = s.on_device || {};
      const hasQ = ['qlog.zst', 'qlog.bz2', 'qlog'].some((n) => n in have);
      const hasCam = 'qcamera.ts' in have;
      const hasR = ['rlog.zst', 'rlog.bz2', 'rlog'].some((n) => n in have);
      const missed = s.missed || [];
      const cls = hasQ && hasCam ? 'full' : hasQ || hasCam || hasR ? 'part' : Object.keys(dev).length ? 'dev' : missed.length ? 'missed' : '';
      const names = Object.keys(have);
      const waiting = Object.keys(dev).filter((n) => !(n in have));
      const title = `Segment ${s.idx}: ${names.length ? names.join(', ') : 'nothing'}${waiting.length ? `; on the comma: ${waiting.join(', ')}` : ''}` +
        `${missed.length ? `; deleted on the comma before it synced: ${missed.join(', ')}` : ''}`;
      return h('i', { class: [cls, missed.length && cls !== 'missed' && 'lost', 'fcamera.hevc' in have && 'hd'], title, role: 'listitem', 'aria-label': title });
    }));
    const cell = (k, n, total, onDev, missed) => h('div', null, h('span', { class: 'muted' }, k),
      h('b', { class: 'num' }, `${n}/${total}`, onDev > n ? h('span', { class: 'faint' }, ` (+${onDev - n} on comma)`) : null,
        missed ? h('span', { class: 'missed-text' }, ` (${missed} missed)`) : null));
    const total = f.segments || segFiles.length;
    const actions = h('div', { class: 'row-btns' });
    const rlogMissing = (f.rlog_on_device || 0) > (f.rlog || 0);
    if (rlogMissing || d.want_rlog) {
      actions.append(h('button', { class: 'btn small', onclick: () => patch({ want_rlog: !d.want_rlog }, d.want_rlog ? 'Full logs no longer requested' : 'Full logs requested: they upload at the next sync') },
        icon('layers'), d.want_rlog ? 'Cancel full logs' : 'Get full logs'));
    }
    const hdOnDevice = (f.fcamera_on_device || 0) > (f.fcamera || 0);
    if (!d.hd && (hdOnDevice || d.want_hd)) {
      actions.append(h('button', { class: 'btn small', onclick: () => patch({ want_hd: !d.want_hd }, d.want_hd ? 'HD video no longer requested' : 'HD video requested: it uploads at the next sync on Wi-Fi') },
        icon('hd'), d.want_hd ? 'Cancel HD request' : 'Get HD video'));
    }
    const raw = h('details', { style: { marginTop: '12px' } }, h('summary', { class: 'muted', style: { cursor: 'pointer', fontSize: '13px' } }, 'Individual files'),
      h('div', { class: 'stack', style: { marginTop: '8px', maxHeight: '220px', overflow: 'auto' } }, segFiles.map((s) => h('div', { style: { fontSize: '13px' } },
        h('span', { class: 'faint num' }, `${s.idx}  `),
        Object.entries(s.have || {}).map(([name, size]) => h('a', { href: `${base}/raw/${s.idx}/${encodeURIComponent(name)}`, download: '',
          style: { marginRight: '10px', color: 'var(--accent)' }, title: fmtBytes(size) }, name))))));
    return h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h3', null, 'Files'),
      h('span', { class: 'faint', style: { fontSize: '12.5px' } }, fmtBytes(d.bytes))),
    h('div', { class: 'panel-body' }, map,
      h('div', { class: 'timeline-legend' }, h('span', null, h('i', { style: { background: 'var(--engaged)' } }), 'Logs and video'),
        h('span', null, h('i', { style: { background: 'var(--warn)' } }), 'Part'),
        h('span', null, h('i', { style: { boxShadow: 'inset 0 0 0 1.5px var(--text-3)' } }), 'Still on the comma'),
        f.missed ? h('span', null, h('i', { style: { background: 'var(--danger)' } }), 'Missed') : null),
      h('div', { class: 'filegrid' }, cell('Logs', f.qlog || 0, total, f.qlog_on_device || 0, f.qlog_missed),
        cell('Full logs', f.rlog || 0, total, f.rlog_on_device || 0, f.rlog_missed), cell('Video', f.qcamera || 0, total, f.qcamera_on_device || 0, f.qcamera_missed),
        cell('HD video', f.fcamera || 0, total, f.fcamera_on_device || 0)),
      f.missed ? h('p', { class: 'missed-text', style: { fontSize: '13px', margin: '10px 0 0' } },
        `Missed sync: ${f.missed} segment${f.missed === 1 ? ' was' : 's were'} deleted on the comma before ${f.missed === 1 ? 'it' : 'they'} synced. ` +
        'Everything that did arrive is kept.') : null,
      actions, raw));
  }

  function softwarePanel(d) {
    const rows = [
      ['Device', d.device ? d.device.name : '—'],
      ['Route', h('span', { class: 'mono', style: { cursor: 'copy' }, title: 'Copy', onclick: () => copyText(d.name, 'Route name copied') }, d.name)],
      ['Car', d.fingerprint || '—'],
      ['Version', d.version || '—'],
      ['Branch', d.branch || '—'],
      ['Commit', d.commit ? h('span', { class: 'mono' }, d.commit.slice(0, 10)) : '—'],
    ];
    return h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h3', null, 'Software')),
      h('div', { class: 'panel-body' }, h('dl', { class: 'kv' }, rows.flatMap(([k, v]) => [h('dt', null, k), h('dd', null, v)]))));
  }

  // ===================================================================================================================================
  // actions
  async function patch(body, message) {
    try {
      const updated = await api(base, { method: 'PATCH', body });
      Object.assign(drive, updated);
      rememberDrive(updated);
      if (message) toast(message);
      if ('want_hd' in body || 'want_rlog' in body) {
        const fresh = filesPanel(drive);
        filesEl.replaceWith(fresh);
        filesEl = fresh;
        schedulePoll();
      }
      return updated;
    } catch (e) { errorToast(e); return null; }
  }

  async function star() {
    const on = !drive.starred;
    starBtn.replaceChildren(icon(on ? 'starFill' : 'star'));
    starBtn.style.color = on ? 'var(--warn)' : '';
    const updated = await patch({ starred: on });
    if (!updated) { starBtn.replaceChildren(icon(!on ? 'starFill' : 'star')); starBtn.style.color = !on ? 'var(--warn)' : ''; }
  }

  function rename() {
    const input = h('input', { class: 'input', value: drive.title || '', placeholder: driveTitle({ ...drive, title: '' }), maxlength: '120',
      style: { fontSize: '22px', height: '46px', fontWeight: '650' } });
    let finished = false;
    const done = async (save) => {
      if (finished || !input.isConnected) return;
      finished = true;
      if (save && input.value.trim() !== (drive.title || '')) {
        const updated = await patch({ title: input.value.trim() });
        if (updated) titleEl.textContent = driveTitle(updated);
      }
      input.replaceWith(titleEl);
    };
    input.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') done(true);
      if (e.key === 'Escape') { e.stopPropagation(); done(false); }
    });
    input.addEventListener('blur', () => done(true));
    titleEl.replaceWith(input);
    input.focus();
    input.select();
  }

  function downloadMenu(anchor) {
    const pick = (kind) => openDownload({ routes: [id] }, { title: 'Download this drive', kind });
    openMenu(anchor, [
      { label: 'For Claude', icon: 'spark', hint: 'no video, no GPS', onClick: () => pick('claude') },
      { label: 'Logs', icon: 'layers', onClick: () => pick('logs') },
      { label: 'Logs and video', icon: 'video', onClick: () => pick('full') },
      drive.video ? '-' : null,
      drive.video ? { label: 'Road video (MP4)', icon: 'download', onClick: () => startDownload(`${base}/video.mp4`) } : null,
      drive.hd ? { label: 'HD video (MP4)', icon: 'hd', onClick: () => startDownload(`${base}/hd.mp4`) } : null,
    ]);
  }

  function moreMenu(anchor) {
    const f = drive.files || {};
    openMenu(anchor, [
      { label: 'Rename', icon: 'pencil', onClick: rename },
      { label: `Copy link at ${fmtClock(st.cur)}`, icon: 'link', onClick: () => copyText(`${location.origin}/drive/${id}${qs({ t: Math.floor(st.cur) })}`, 'Link copied') },
      { label: 'Keyboard shortcuts', icon: 'keyboard', hint: '?', onClick: shortcuts },
      '-',
      !drive.hd ? { label: drive.want_hd ? 'Cancel HD request' : 'Get HD video', icon: 'hd', disabled: !drive.want_hd && !(f.fcamera_on_device > 0),
        onClick: () => patch({ want_hd: !drive.want_hd }, drive.want_hd ? 'HD video no longer requested' : 'HD video requested: it uploads at the next sync') } : null,
      { label: drive.want_rlog ? 'Cancel full logs' : 'Get full logs', icon: 'layers',
        onClick: () => patch({ want_rlog: !drive.want_rlog }, drive.want_rlog ? 'Full logs no longer requested' : 'Full logs requested') },
      drive.hd || f.fcamera ? { label: 'Delete HD video', icon: 'trash', onClick: deleteHD } : null,
      '-',
      { label: 'Delete drive', icon: 'trash', danger: true, onClick: deleteDrive },
    ]);
  }

  async function deleteHD() {
    if (!await confirmDialog({ title: 'Delete the HD video?', text: 'The full-resolution video is removed from the server. The small video, the logs and the charts stay.', confirm: 'Delete HD video', danger: true })) return;
    try {
      await api(`${base}?only=hd`, { method: 'DELETE' });
      toast('HD video deleted');
      shell.navigate(location.pathname, { replace: true });
    } catch (e) { errorToast(e); }
  }

  async function deleteDrive() {
    if (!await confirmDialog({ title: 'Delete this drive?', text: 'Its logs, video and charts are removed from the server, and the comma will not upload it again. The comma keeps its own copy until it makes room.', confirm: 'Delete drive', danger: true })) return;
    try {
      await api(base, { method: 'DELETE' });
      forgetDrive(id);
      toast('Drive deleted');
      shell.navigate('/');
    } catch (e) { errorToast(e); }
  }

  function shortcuts() {
    const rows = [['Space or K', 'Play or pause'], ['J / L', 'Back or forward 10 s'], ['← / →', 'Back or forward 5 s'],
      [', / .', 'Previous or next event'], ['F', 'Full screen'], ['H', 'HD video'], ['S', 'Star'], ['[ / ]', 'Earlier or later drive'],
      ['G then D, T, V or S', 'Drives, Tune, Devices, Settings']];
    openDialog({ title: 'Keyboard shortcuts', body: h('dl', { class: 'kv', style: { gridTemplateColumns: '1fr auto' } },
      rows.flatMap(([k, v]) => [h('dt', { style: { color: 'var(--text)' } }, v), h('dd', null, h('span', { class: 'kbd' }, k))])),
    actions: [{ label: 'Done', primary: true, onClick: (d) => d.close() }] });
  }

  const onKey = (e) => {
    if (e.target.closest('input, textarea, select, [contenteditable]') || e.metaKey || e.ctrlKey || e.altKey) return;
    if (document.querySelector('.scrim, .menu')) return;
    const k = e.key;
    if (k === ' ' || k === 'k') { e.preventDefault(); togglePlay(); }
    else if (k === 'j') seek(st.cur - 10);
    else if (k === 'l') seek(st.cur + 10);
    else if (k === 'ArrowLeft') { e.preventDefault(); seek(st.cur - 5); }
    else if (k === 'ArrowRight') { e.preventDefault(); seek(st.cur + 5); }
    else if (k === 'f') toggleFullscreen();
    else if (k === 'h') toggleHD();
    else if (k === 's') star();
    else if (k === ',' || k === '.') {
      const list = events.filter((x) => x.type !== 'alert');
      const next = k === '.' ? list.find((x) => x.t > st.cur + 2.5) : [...list].reverse().find((x) => x.t < st.cur - 0.5);
      if (next) seek(next.t - 2);
    } else if (k === '[' && drive.older) shell.navigate(`/drive/${drive.older}`);
    else if (k === ']' && drive.newer) shell.navigate(`/drive/${drive.newer}`);
    else if (k === '?') shortcuts();
  };
  document.addEventListener('keydown', onKey);
  cleanups.push(() => document.removeEventListener('keydown', onKey));

  // ===================================================================================================================================
  // drawing on resize and theme change; refreshing while the drive is still arriving
  const redraw = () => { drawTimeline(); drawCharts(); drawRoute(); };
  cleanups.push(onResize(tlWrap, drawTimeline), onResize(chartsPanel, drawCharts), onResize(routeBase, drawRoute), onThemeChange(redraw));
  const onUnits = () => {
    speedUnitEl.textContent = speedUnit();
    for (const ch of chartEls) ch.unitEl.textContent = ` · ${ch.c.unit()}`;
    drawCharts();
    update();
  };
  window.addEventListener('bc:units', onUnits);
  cleanups.push(() => window.removeEventListener('bc:units', onUnits));

  let pollTimer = 0;
  let alive = true;
  const arriving = () => drive.processing || tl.pending ||
    (drive.files && drive.files.qlog + (drive.files.qlog_missed || 0) < drive.files.segments) || (drive.want_hd && !drive.hd);
  function schedulePoll() {
    clearTimeout(pollTimer);
    if (alive && arriving()) poll();
  }
  function poll() {
    pollTimer = setTimeout(async () => {
      if (!alive) return;
      try {
        const fresh = await api(base);
        const changed = ['processing', 'segments', 'video', 'hd', 'video_v', 'hd_v', 'poster', 'duration'].some((k) => JSON.stringify(fresh[k]) !== JSON.stringify(drive[k])) ||
          JSON.stringify(fresh.files) !== JSON.stringify(drive.files);
        if (changed && (!hasVideo || video.paused) && !document.querySelector('.scrim')) {
          rememberDrive(fresh);
          shell.navigate(`/drive/${id}${qs({ t: st.cur ? Math.floor(st.cur) : null })}`, { replace: true });
          return;
        }
      } catch { /* try again */ }
      if (alive && arriving()) poll();
    }, document.hidden ? 30000 : 6000);
  }
  schedulePoll();
  cleanups.push(() => { alive = false; clearTimeout(pollTimer); });

  redraw();
  const startAt = Number(query.get('t'));
  if (startAt > 0) {
    if (hasVideo) video.addEventListener('loadedmetadata', () => seek(startAt), { once: true });
    seek(startAt);
  } else {
    update();
  }
  if (tl.pending) {
    tlPanel.querySelector('.panel-body').prepend(h('div', { class: 'panel-note', style: { marginTop: 0, marginBottom: '10px' } },
      'This drive is still being processed: the timeline and charts fill in as its logs arrive.'));
  }

  return () => {
    for (const fn of cleanups) { try { fn(); } catch { /* best effort */ } }
    if (hasVideo) { video.pause(); video.removeAttribute('src'); video.load(); }
    if (document.fullscreenElement === player) document.exitFullscreen().catch(() => {});
  };
}

// ---- helpers --------------------------------------------------------------------------------------------------------------------------
function buildEvents(tl) {
  const out = [];
  const steer = tl.steer || [];
  const deviceOverrides = steer.some((e) => e.kind === 'override');
  for (const e of steer) if (KINDS.includes(e.kind)) out.push({ t: e.t, type: e.kind, kind: e.kind, e });
  if (!deviceOverrides) for (const t of tl.overrides || []) out.push({ t, type: 'override', kind: 'override' });
  for (const t of tl.bookmarks || []) out.push({ t, type: 'bookmark' });
  for (const a of tl.alerts || []) out.push({ t: a.t, type: 'alert', a });
  out.sort((a, b) => a.t - b.t);
  return out;
}

function eventInfo(ev) {
  if (ev.type === 'bookmark') return { title: 'Bookmark', detail: '', icon: 'bookmark' };
  if (ev.type === 'alert') return { title: ev.a.text || 'Alert', detail: ev.a.text2 || '', icon: 'alert' };
  const info = KIND_INFO[ev.kind];
  let detail = '';
  const e = ev.e;
  if (e) {
    if (ev.kind === 'late' || ev.kind === 'overshoot') detail = `${Math.abs(e.peak || 0).toFixed(2)} m/s² off`;
    else if (ev.kind === 'sharp') detail = `${Math.abs(e.peak || 0).toFixed(1)} m/s³`;
    if (e.speed) detail += `${detail ? ' · ' : ''}${fmtSpeed(e.speed)}`;
  }
  return { title: info.long, detail, icon: info.icon };
}

// the drive times [start, end] with no video, from the video map's [segment, video start, length, drive offset] rows
function videoGaps(map, T) {
  if (!map || !map.length) return [];
  const rows = map.map(([, , len, doff]) => [doff, doff + len]).sort((a, b) => a[0] - b[0]);
  const out = [];
  let cursor = 0;
  for (const [a, b] of rows) {
    if (a - cursor > 1) out.push([cursor, a]);
    cursor = Math.max(cursor, b);
  }
  if (T - cursor > 1) out.push([cursor, T]);
  return out;
}

// drive time <-> video time, through the gaps where a segment has no video
function makeMap(map) {
  if (!map || !map.length) return { toDrive: (v) => v, toVideo: (t) => t };
  const rows = map.map(([, vs, len, doff]) => ({ vs, len, doff })).sort((a, b) => a.vs - b.vs);
  return {
    toDrive(v) {
      let r = rows[0];
      for (const x of rows) { if (v >= x.vs) r = x; else break; }
      return r.doff + Math.max(0, Math.min(v - r.vs, r.len));
    },
    toVideo(t) {
      for (const x of rows) {
        if (t < x.doff) return x.vs;  // in a gap: the next part that has video
        if (t < x.doff + x.len) return x.vs + (t - x.doff);
      }
      const last = rows[rows.length - 1];
      return last.vs + Math.max(0, last.len - 0.05);
    },
  };
}

function videoMissing(d) {
  const f = d.files || {};
  if (f.qcamera_on_device > (f.qcamera || 0)) return 'The road video is still on the comma. It uploads at the next sync on Wi-Fi.';
  if (f.qcamera) return 'The video is being put together. It shows up here in a minute or two.';
  if (f.qcamera_missed) return 'Missed sync: the comma deleted this road video before it reached the server.';
  return 'No road video for this drive.';
}

function noVideo(text) {
  return h('div', { class: 'novideo' }, h('div', null, icon('videoOff'), h('div', null, text)));
}

function timeStep(span, px, minPx) {
  const steps = [5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600, 7200];
  for (const s of steps) if ((s / span) * px >= minPx) return s;
  return 7200;
}

function fmtTick(v) {
  const a = Math.abs(v);
  if (a >= 100) return String(Math.round(v));
  if (a >= 10 || Number.isInteger(v)) return String(Math.round(v * 10) / 10);
  return v.toFixed(a < 1 ? 2 : 1).replace(/0+$/, '').replace(/\.$/, '');
}

