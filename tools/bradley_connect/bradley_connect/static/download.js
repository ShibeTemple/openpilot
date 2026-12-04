// The download dialog: a Claude bundle, the raw logs, or logs and video, for a selection of drives.
import { api, h, icon, qs, fmtBytes, openDialog, startDownload, toast, debounce } from './lib.js';

const OPTIONS = [
  { kind: 'claude', icon: 'spark', title: 'For Claude', tag: 'Recommended',
    text: 'Steering, tune and learned values as compact arrays, the steering-watch events and a README. No video and no GPS.' },
  { kind: 'logs', icon: 'layers', title: 'Logs',
    text: 'The qlogs and rlogs exactly as the comma recorded them, for replay or PlotJuggler.' },
  { kind: 'full', icon: 'video', title: 'Logs and video',
    text: 'Everything the server has: logs, the small road video and any full-resolution video.' },
];

// selection: {routes: [ids]} | {recent: '7d'} | {all: true}
export function openDownload(selection, { title = 'Download', kind = 'claude' } = {}) {
  const sel = selection.routes ? { routes: selection.routes.join(',') }
    : selection.recent ? { recent: selection.recent } : { all: 1 };
  const state = { kind, light: false };
  const estimate = h('div', { class: 'estimate' }, h('span', null, 'Working out the size…'));
  const lightRow = h('label', { class: 'check' },
    h('input', { type: 'checkbox', onchange: (e) => { state.light = e.target.checked; refresh(); } }),
    h('span', null, 'Light: 10 Hz instead of 100 Hz, about six times smaller. Enough for most questions.'));
  const optionEls = OPTIONS.map((o) => {
    const el = h('div', { class: 'option', role: 'radio', tabindex: '0', 'aria-checked': 'false',
      onclick: () => choose(o.kind), onkeydown: (e) => { if (e.key === ' ' || e.key === 'Enter') { e.preventDefault(); choose(o.kind); } } },
    h('div', { class: 'oi' }, icon(o.icon)),
    h('div', null, h('b', null, o.title, o.tag ? h('span', { class: 'chip info tag' }, o.tag) : null), h('span', null, o.text)));
    el.dataset.kind = o.kind;
    return el;
  });
  const body = h('div', null, h('div', { class: 'options', role: 'radiogroup', 'aria-label': 'What to download' }, optionEls),
    lightRow, estimate);
  let controller = null;
  const refresh = debounce(async () => {
    if (controller) controller.abort();
    controller = new AbortController();
    estimate.replaceChildren(h('span', null, 'Working out the size…'));
    try {
      const e = await api(`/api/v1/download/estimate${qs({ kind: state.kind, light: state.light, ...sel })}`,
        { signal: controller.signal });
      const what = `${e.drives} drive${e.drives === 1 ? '' : 's'} · ${e.segments} segment${e.segments === 1 ? '' : 's'}`;
      estimate.replaceChildren(h('span', null, what), h('b', null, e.bytes ? `≈ ${fmtBytes(e.bytes)}` : 'Nothing yet'));
      dialog.setActions(actions(e.drives > 0));
    } catch (err) {
      if (err.name === 'AbortError') return;
      estimate.replaceChildren(h('span', null, err.message));
      dialog.setActions(actions(false));
    }
  }, 120);
  const actions = (ok) => [
    { label: 'Cancel', onClick: (d) => d.close() },
    { label: 'Download', icon: 'download', primary: true, disabled: !ok, onClick: (d) => {
      startDownload(`/api/v1/download${qs({ kind: state.kind, light: state.kind === 'claude' && state.light, ...sel })}`);
      d.close();
      toast('Your zip is being put together; the download starts in a moment.');
    } },
  ];
  function choose(k) {
    state.kind = k;
    for (const el of optionEls) {
      const on = el.dataset.kind === k;
      el.classList.toggle('on', on);
      el.setAttribute('aria-checked', String(on));
    }
    lightRow.classList.toggle('hidden', k !== 'claude');
    refresh();
  }
  const dialog = openDialog({ title, body, actions: actions(false) });
  choose(state.kind);
  return dialog;
}
