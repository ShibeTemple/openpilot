// Settings: what the comma uploads, units, agent tokens (how Claude reads drives), storage and the server's addresses.
import {
  api, h, icon, fmtAgo, fmtBytes, openDialog, confirmDialog, toast, errorToast, copyText, units, setUnits,
} from './lib.js';
import { openDownload } from './download.js';

const RLOGS = [
  { v: 'all', label: 'Every drive', text: 'Full 100 Hz logs for every drive (about 45 MB a minute). Best for tuning work.' },
  { v: 'requested', label: 'When I ask', text: 'Only for drives you pick (Get full logs on the drive page).' },
  { v: 'none', label: 'Never', text: 'Small logs and video only.' },
];

export async function render(main, params, shell) {
  let s = await api('/api/v1/settings');
  const grid = h('div', { class: 'settings-grid' });
  main.replaceChildren(h('div', { class: 'page-head' }, h('div', null, h('h1', null, 'Settings'),
    h('p', { class: 'lede' }, `${s.name} ${s.version}`))), grid);

  const panel = (title, ...body) => h('section', { class: 'panel' }, h('div', { class: 'panel-head' }, h('h3', null, title)),
    h('div', { class: 'panel-body' }, ...body));

  // ---- uploads ---------------------------------------------------------------------------------------------------------------
  const rlogNote = h('p', { class: 'panel-note' });
  const rlogSeg = h('div', { class: 'seg', role: 'group', 'aria-label': 'Full logs' });
  function drawRlogs() {
    rlogSeg.replaceChildren(...RLOGS.map((o) => h('button', { class: s.rlogs === o.v ? 'on' : null, 'aria-pressed': String(s.rlogs === o.v),
      onclick: async () => {
        try {
          s = await api('/api/v1/settings', { method: 'PATCH', body: { rlogs: o.v } });
          drawRlogs();
          toast('Saved. The comma picks it up at its next sync.');
        } catch (e) { errorToast(e); }
      } }, o.label)));
    rlogNote.textContent = (RLOGS.find((o) => o.v === s.rlogs) || RLOGS[0]).text;
  }
  drawRlogs();
  const uploads = panel('Full logs (rlogs)',
    h('p', { class: 'muted', style: { marginTop: 0 } }, 'The small logs and the small road video always upload. Full logs carry every message at 100 Hz: what Claude needs for steering questions.'),
    rlogSeg, rlogNote);

  // ---- units --------------------------------------------------------------------------------------------------------------------
  const unitSeg = h('div', { class: 'seg', role: 'group', 'aria-label': 'Units' });
  const drawUnits = () => unitSeg.replaceChildren(...[['imperial', 'Miles, mph'], ['metric', 'Kilometres, km/h']].map(([v, label]) =>
    h('button', { class: units() === v ? 'on' : null, 'aria-pressed': String(units() === v), onclick: () => { setUnits(v); drawUnits(); } }, label)));
  drawUnits();
  const unitsPanel = panel('Units', unitSeg, h('p', { class: 'panel-note' }, 'Kept in this browser.'));

  // ---- agent access -------------------------------------------------------------------------------------------------------------
  const tokenList = h('div');
  const nameInput = h('input', { class: 'input', placeholder: 'Name, e.g. claude', maxlength: '60' });
  async function loadTokens() {
    try {
      const { tokens } = await api('/api/v1/tokens');
      tokenList.replaceChildren(...(tokens.length ? tokens.map((t) => h('div', { class: 'token-row' },
        h('div', { class: 'glyph', style: { width: '36px', height: '36px', borderRadius: '10px', display: 'grid', placeItems: 'center', background: 'var(--surface-2)' } }, icon('key')),
        h('div', { class: 'grow' }, h('b', null, t.name), h('div', { class: 'faint', style: { fontSize: '13px' } },
          h('span', { class: 'mono' }, `${t.prefix}…`), ` · made ${fmtAgo(t.created)} · ${t.last_used ? `used ${fmtAgo(t.last_used)}` : 'never used'}`)),
        h('button', { class: 'btn small danger', onclick: () => revoke(t) }, 'Revoke')))
        : [h('p', { class: 'faint', style: { margin: '4px 0 0' } }, 'No tokens yet.')]));
    } catch (e) { errorToast(e); }
  }
  async function create() {
    const name = nameInput.value.trim() || 'claude';
    try {
      const { token } = await api('/api/v1/tokens', { method: 'POST', body: { name } });
      nameInput.value = '';
      showToken(token, name);
      loadTokens();
    } catch (e) { errorToast(e); }
  }
  async function revoke(t) {
    if (!await confirmDialog({ title: `Revoke ${t.name}?`, text: 'Anything using this token loses access at once.', confirm: 'Revoke', danger: true })) return;
    try {
      await api(`/api/v1/tokens/${t.id}`, { method: 'DELETE' });
      toast('Token revoked');
      loadTokens();
    } catch (e) { errorToast(e); }
  }
  function showToken(token, name) {
    const origin = (s.addresses || []).length ? `https://${String(s.addresses[0]).replace(/^https?:\/\//, '')}` : location.origin;
    const base = location.protocol === 'https:' ? location.origin : origin;
    const examples = [
      `# the newest drives\ncurl -s -H "Authorization: Bearer ${token}" "${base}/api/v1/drives?limit=5"`,
      `# a zip of the last week, made for Claude (no video, no GPS)\ncurl -H "Authorization: Bearer ${token}" -o drives.zip "${base}/api/v1/download?kind=claude&recent=7d"`,
      `# one drive's details and timeline\ncurl -s -H "Authorization: Bearer ${token}" "${base}/api/v1/drives/<route name>"`,
    ].join('\n\n');
    openDialog({ title: `Token for ${name}`, wide: true, body: h('div', null,
      h('p', { class: 'muted', style: { marginTop: 0 } }, 'Copy it now: it is not shown again. It reads and downloads everything this app shows.'),
      h('div', { class: 'copyline' }, h('div', { class: 'code' }, token),
        h('button', { class: 'btn small', onclick: () => copyText(token, 'Token copied') }, icon('copy'), 'Copy')),
      h('p', { class: 'muted', style: { margin: '18px 0 8px' } }, 'Try it:'),
      h('div', { class: 'code' }, examples),
      h('div', { class: 'row-btns' }, h('button', { class: 'btn small', onclick: () => copyText(examples, 'Examples copied') }, icon('copy'), 'Copy examples'))),
    actions: [{ label: 'Done', primary: true, onClick: (d) => d.close() }] });
  }
  nameInput.addEventListener('keydown', (e) => { if (e.key === 'Enter') create(); });
  const agents = h('section', { class: 'panel span' }, h('div', { class: 'panel-head' }, h('h3', null, 'Agent access')),
    h('div', { class: 'panel-body' },
      h('p', { class: 'muted', style: { marginTop: 0 } }, 'A token lets Claude, or any script, read drives and download bundles through the same API this page uses: ',
        h('span', { class: 'mono' }, 'Authorization: Bearer bca_…'), '. Tokens cannot change settings on the comma.'),
      h('div', { style: { display: 'flex', gap: '8px', maxWidth: '520px' } }, nameInput,
        h('button', { class: 'btn primary', onclick: create }, icon('plus'), 'New token')),
      h('div', { style: { marginTop: '10px' } }, tokenList)));

  // ---- storage -------------------------------------------------------------------------------------------------------------------
  const st = s.storage || {};
  const disk = st.disk || null;
  const total = disk ? disk.total : (st.raw || 0) + (st.derived || 0);
  const pct = (n) => (total ? `${Math.max(0.5, (100 * n) / total)}%` : '0%');
  const storage = panel('Storage',
    h('div', { class: 'usage' },
      h('div', { class: 'bar' }, h('i', { style: { width: pct(st.raw || 0) } }), h('i', { style: { width: pct(st.derived || 0) } })),
      h('dl', { class: 'kv' },
        h('dt', null, h('span', { class: 'sw-inline', style: { background: 'var(--accent)' } }), 'Logs and video from the comma'), h('dd', null, fmtBytes(st.raw)),
        h('dt', null, h('span', { class: 'sw-inline', style: { background: 'var(--violet)' } }), 'Processed (charts, joined video)'), h('dd', null, fmtBytes(st.derived)),
        disk ? [h('dt', null, 'Free on the volume'), h('dd', null, `${fmtBytes(disk.free)} of ${fmtBytes(disk.total)}`)] : null)),
    h('p', { class: 'panel-note' }, 'Deleting a drive frees its space. Totals refresh every few minutes.'));

  // ---- server -----------------------------------------------------------------------------------------------------------------------
  const ts = s.tailscale || null;
  const tl = s.https || null;
  const certText = !tl ? '' : tl.source === 'issued' ? `Issued, from ${tl.cert_path}`
    : `Self-signed, made by this server (${tl.reason || 'no issued certificate'}). Browsers warn; the comma connects anyway.`;
  const certProblems = tl ? [...(tl.problems || []), ...(tl.pending_error ? [`new file not loaded: ${tl.pending_error}`] : [])] : [];
  const signOut = async () => {
    try { await fetch('/logout', { method: 'POST', credentials: 'same-origin' }); } catch { /* signed out below anyway */ }
    location.href = '/login';
  };
  const server = panel('Server',
    h('dl', { class: 'kv' },
      h('dt', null, 'Version'), h('dd', null, s.version),
      tl ? [h('dt', null, 'Address'), h('dd', null, `https://${tl.hostname}`),
        h('dt', null, 'Certificate'), h('dd', null, certText),
        tl.not_after ? [h('dt', null, 'Valid until'), h('dd', null, new Date(tl.not_after * 1000).toLocaleDateString())] : null,
        certProblems.length ? [h('dt', null, 'Problems'), h('dd', { style: { color: 'var(--warn)' } }, certProblems.join('; '))] : null,
        h('dt', null, 'SHA-256'), h('dd', { class: 'mono', style: { wordBreak: 'break-all', fontSize: '12px' } }, tl.fingerprint || '')] : null,
      h('dt', null, 'Tailscale'), h('dd', null, ts ? `${ts.state || 'unknown'}${ts.name ? ` · ${ts.name}` : ''}` : 'Not used'),
      ts && ts.auth_url && /^https:\/\//.test(ts.auth_url) ? [h('dt', null, 'Sign-in'),
        h('dd', null, h('a', { href: ts.auth_url, target: '_blank', rel: 'noopener noreferrer', style: { color: 'var(--accent)' } }, 'Approve this server on your tailnet'))] : null,
      h('dt', null, 'Device port'), h('dd', null, String(s.device_port)),
      h('dt', null, 'Allowed users'), h('dd', null, s.signed_in ? 'Anyone with the password'
        : (s.allowed_users || []).length ? s.allowed_users.join(', ') : 'Anyone on the tailnet')),
    s.signed_in ? h('div', { class: 'row-btns' }, h('button', { class: 'btn', onclick: signOut }, 'Sign out')) : null,
    h('div', { style: { marginTop: '14px' } }, h('div', { class: 'muted', style: { fontSize: '13px', marginBottom: '6px' } }, 'Addresses the comma can use'),
      h('div', { class: 'stack' }, (s.addresses || []).length ? s.addresses.map((a) => h('div', { class: 'copyline' }, h('div', { class: 'code' }, a),
        h('button', { class: 'btn small icon', 'aria-label': `Copy ${a}`, onclick: () => copyText(a, 'Address copied') }, icon('copy'))))
        : h('p', { class: 'faint', style: { margin: 0 } }, 'Set BC_ADDRESSES on the server to list them here.'))));

  // ---- export -------------------------------------------------------------------------------------------------------------------------
  const exportPanel = panel('Download',
    h('p', { class: 'muted', style: { marginTop: 0 } }, 'Bundles for a chat with Claude: steering arrays, the steering watch and learned values, with a README. No video and no GPS.'),
    h('div', { class: 'row-btns', style: { marginTop: 0 } },
      h('button', { class: 'btn', onclick: () => openDownload({ recent: '7d' }, { title: 'Download the last 7 days' }) }, icon('spark'), 'Last 7 days'),
      h('button', { class: 'btn', onclick: () => openDownload({ recent: '30d' }, { title: 'Download the last 30 days' }) }, icon('spark'), 'Last 30 days'),
      h('button', { class: 'btn', onclick: () => openDownload({ all: true }, { title: 'Download every drive' }) }, icon('archive'), 'Everything')));

  grid.replaceChildren(uploads, unitsPanel, agents, storage, server, exportPanel);
  await loadTokens();
  return null;
}
