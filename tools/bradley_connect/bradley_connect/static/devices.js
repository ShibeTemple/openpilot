// Devices: what each paired comma last reported, renaming and removing, and adding a device with a pairing code.
import {
  api, h, icon, fmtAgo, fmtBytes, fmtNum, profileChip, profileLabel, openDialog, confirmDialog, toast, errorToast, copyText,
} from './lib.js';

export async function render(main, params, shell, query) {
  const grid = h('div', { class: 'device-grid' });
  main.replaceChildren(
    h('div', { class: 'page-head' }, h('div', null, h('h1', null, 'Devices'),
      h('p', { class: 'lede' }, 'Your comma sends each drive here instead of to comma.ai.')),
    h('button', { class: 'btn primary', onclick: () => pair() }, icon('plus'), 'Add device')),
    grid);

  let devices = [];
  async function load() {
    try {
      devices = (await api('/api/v1/devices')).devices;
      draw();
    } catch (e) { errorToast(e); }
  }

  function draw() {
    if (!devices.length) {
      grid.replaceChildren(h('div', { class: 'empty', style: { gridColumn: '1 / -1' } },
        icon('device', 'art'), h('h2', null, 'No devices yet'),
        h('p', null, 'Add your comma: this page shows a code, and the comma asks for it under Settings › Network › Advanced › Bradley Connect.'),
        h('button', { class: 'btn primary', onclick: () => pair() }, icon('plus'), 'Add device')));
      return;
    }
    grid.replaceChildren(...devices.map(deviceCard));
  }

  function deviceCard(d) {
    const sync = d.sync || {};
    const settings = d.settings || {};
    const tune = settings.LateralProfile;
    const learnedNow = tune && d.learned ? d.learned[tune] : null;
    const nameEl = h('h3', null, d.name);
    const status = d.online ? 'Online' : `Last seen ${fmtAgo(d.last_seen)}`;
    const ghost = d.ghost_mode === true ? h('span', { class: 'chip ok', title: 'The comma talks to no comma.ai server' }, icon('ghost'), 'Ghost mode')
      : d.ghost_mode === false ? h('span', { class: 'chip warn', title: 'The comma may still contact comma.ai' }, icon('ghost'), 'Ghost mode off') : null;
    const disk = d.disk && d.disk.total ? d.disk : null;
    const used = disk ? 100 * (1 - disk.free / disk.total) : null;
    const rows = [
      ['Software', [d.branch || '—', d.commit ? h('span', { class: 'mono faint' }, ` ${d.commit.slice(0, 8)}`) : null]],
      ['Last sync', sync.t ? `${fmtAgo(sync.t)}${sync.queued ? ` · ${sync.queued} file${sync.queued === 1 ? '' : 's'} to send (${fmtBytes(sync.bytes_queued)})` : ' · up to date'}` : 'Not yet'],
      ['Serial', d.serial ? h('span', { class: 'mono' }, d.serial) : '—'],
      ['Address', d.last_ip || '—'],
      ['Paired', d.created ? fmtAgo(d.created) : '—'],
    ];
    const learnedLine = learnedNow ? h('div', { class: 'panel-note', style: { marginTop: '12px' } },
      `${profileLabel(tune)} has learned: delay ${fmtNum(learnedNow.delay, 3)} s (baseline ${fmtNum(learnedNow.delay_base, 3)}), `,
      `friction ${fmtNum(learnedNow.friction, 3)} (${fmtNum(learnedNow.friction_base, 3)}), lat accel factor ${fmtNum(learnedNow.laf, 3)} (${fmtNum(learnedNow.laf_base, 3)}).`) : null;
    return h('section', { class: 'panel device-card' },
      h('div', { class: 'head' }, h('div', { class: 'glyph' }, icon('device')),
        h('div', { style: { minWidth: 0, flex: 1 } }, nameEl,
          h('div', { class: 'status' }, h('span', { class: ['dot', d.online && 'on'] }), status,
            d.device_type ? h('span', { class: 'faint' }, `· ${d.device_type}`) : null)),
        h('button', { class: 'btn ghost icon', 'aria-label': 'Rename', title: 'Rename', onclick: () => rename(d) }, icon('pencil'))),
      h('div', { class: 'badges' }, ghost, tune ? profileChip(tune) : null, d.version ? h('span', { class: 'chip' }, d.version) : null),
      h('dl', { class: 'kv' }, rows.flatMap(([k, v]) => [h('dt', null, k), h('dd', null, v)])),
      disk ? h('div', { style: { marginTop: '14px' } },
        h('div', { style: { display: 'flex', justifyContent: 'space-between', fontSize: '13px' } },
          h('span', { class: 'muted' }, 'Storage on the comma'), h('span', null, `${fmtBytes(disk.free)} free of ${fmtBytes(disk.total)}`)),
        h('div', { class: 'bar' }, h('i', { style: { width: `${used}%`, background: used > 85 ? 'var(--warn)' : 'var(--accent)' } }))) : null,
      learnedLine,
      h('div', { class: 'row-btns' },
        h('button', { class: 'btn small danger', onclick: () => remove(d) }, icon('trash'), 'Remove')));
  }

  async function rename(d) {
    const input = h('input', { class: 'input', value: d.name, maxlength: '60', autofocus: '' });
    const save = async (dialog) => {
      const name = input.value.trim();
      if (!name) return;
      try {
        await api(`/api/v1/devices/${encodeURIComponent(d.id)}`, { method: 'PATCH', body: { name } });
        dialog.close();
        toast('Renamed');
        load();
        shell.refreshStatus();
      } catch (e) { errorToast(e); }
    };
    const dialog = openDialog({ title: 'Rename device', body: h('div', null, input),
      actions: [{ label: 'Cancel', onClick: (x) => x.close() }, { label: 'Save', primary: true, onClick: (x) => save(x) }] });
    input.addEventListener('keydown', (e) => { if (e.key === 'Enter') save(dialog); });
  }

  async function remove(d) {
    if (!await confirmDialog({ title: `Remove ${d.name}?`,
      text: 'It stops syncing until you add it again. Its drives stay on the server.', confirm: 'Remove', danger: true })) return;
    try {
      await api(`/api/v1/devices/${encodeURIComponent(d.id)}`, { method: 'DELETE' });
      toast('Device removed');
      load();
      shell.refreshStatus();
    } catch (e) { errorToast(e); }
  }

  // ---- pairing: a code on this page, typed on the comma ------------------------------------------------------------------
  async function pair() {
    let code;
    try {
      code = await api('/api/v1/devices/pair', { method: 'POST' });
    } catch (e) { errorToast(e); return; }
    let timer = 0, tick = 0;
    const left = h('div', { class: 'countdown' });
    const dialog = openDialog({ title: 'Add a device', body: pairBody(code, left), wide: true,
      actions: [{ label: 'Cancel', onClick: (x) => x.close() }],
      onClose: () => { clearTimeout(timer); clearInterval(tick); } });
    const countdown = () => {
      const s = Math.max(0, Math.round(code.expires - Date.now() / 1000));
      left.textContent = s ? `The code works for ${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')} more.` : 'The code has expired.';
    };
    countdown();
    tick = setInterval(countdown, 1000);
    const check = async () => {
      try {
        const r = await api(`/api/v1/devices/pair/${encodeURIComponent(code.code)}`);
        if (r.state === 'paired') {
          clearInterval(tick);
          const name = r.device ? r.device.name : 'Your comma';
          dialog.setTitle('Paired');
          dialog.setBody(h('div', { class: 'success' }, h('div', { class: 'tick' }, icon('check')),
            h('h2', { style: { margin: '4px 0 6px' } }, `${name} is paired`),
            h('p', { class: 'muted', style: { margin: '0 auto', maxWidth: '420px' } },
              'It syncs by itself whenever the car is off and it is on Wi-Fi that reaches this server. Tap SYNC on the comma to send drives now.')));
          dialog.setActions([{ label: 'Done', primary: true, onClick: (x) => x.close() }]);
          load();
          shell.refreshStatus();
          return;
        }
        if (r.state === 'expired') {
          clearInterval(tick);
          dialog.setBody(h('div', { class: 'success' }, h('h2', null, 'The code expired'),
            h('p', { class: 'muted' }, 'Codes last ten minutes. Get a new one and type it on the comma.')));
          dialog.setActions([{ label: 'Close', onClick: (x) => x.close() },
            { label: 'New code', primary: true, onClick: (x) => { x.close(); pair(); } }]);
          return;
        }
      } catch { /* keep waiting */ }
      timer = setTimeout(check, 2000);
    };
    timer = setTimeout(check, 2000);
  }

  function pairBody(code, left) {
    const chars = [...code.code];
    const boxes = h('div', { class: 'pair-code', 'aria-label': `Pairing code ${chars.join(' ')}` },
      chars.flatMap((c, i) => (i === 3 ? [h('span', { class: 'gap' }), h('span', null, c)] : [h('span', null, c)])));
    const addresses = (code.addresses || []).length ? code.addresses : [location.host];
    return h('div', null,
      boxes, left,
      h('ol', { class: 'steps' },
        h('li', null, h('span', null, 'On the comma, open ', h('b', null, 'Settings › Network › Advanced'), ' and tap ', h('b', null, 'SET UP'),
          ' next to Bradley Connect.')),
        h('li', null, h('div', { style: { minWidth: 0, flex: 1 } }, 'Enter this server’s address:',
          h('div', { class: 'stack', style: { marginTop: '8px' } }, addresses.map((a) => h('div', { class: 'copyline' },
            h('div', { class: 'code' }, a),
            h('button', { class: 'btn small icon', 'aria-label': `Copy ${a}`, onclick: () => copyText(a, 'Address copied') }, icon('copy'))))),
          h('div', { class: 'panel-note' }, 'Use the https name (for example bradley-connect.comma.internal) or the tailnet name when the comma has Tailscale; otherwise the LAN address with the device port.'))),
        h('li', null, h('span', null, 'Type the code above. This page notices by itself when the comma is paired.'))));
  }

  await load();
  // the status poll carries the same device records: redraw from it instead of asking again
  const off = shell.onStatus((s) => {
    if (JSON.stringify(s.devices) === JSON.stringify(devices)) return;
    devices = s.devices || [];
    draw();
  });
  if (query.get('pair') === '1') {
    history.replaceState(history.state, '', '/devices');
    pair();
  }
  return () => off();
}
