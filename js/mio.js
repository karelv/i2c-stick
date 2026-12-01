// mio.js: the shell of every /mio page (docs/mio-site-plan.md §4.2).
//   - fills <header data-mio-bar> with the Royal Blue navbar: wordmark, board, firmware, status dot, Connect;
//   - soft navigation: a click on a link to another /mio page fetches it and swaps in its <main data-mio-page>
//     (and <title>, new stylesheets), without reloading the document, so the serial port stays open;
//   - mounts the page: import(<data-mio-page>) and mount({root, link}), whose return value runs on leave;
//   - wires <button data-mio-ping> (Check communication) and registers <mio-scpi-console>.
// Any failure (fetch, no data-mio-page) falls back to a normal navigation; mio.link then reopens the board.
import { link } from './mio-link.js';
import './mio-console.js';

const ROOT = new URL('../', import.meta.url);
const SECURE_SITE = location.protocol === 'https:' || location.hostname === 'localhost';

// ---------------------------------------------------------------------------------------------------------------
// Navbar (outside <main>: survives soft navigation)
// ---------------------------------------------------------------------------------------------------------------
const WORDS = { idle: 'Not connected', connecting: 'Connecting…', ready: 'Connected', lost: 'Connection lost' };
function buildBar() {
  const bar = document.querySelector('header[data-mio-bar]');
  if (!bar) return null;
  bar.classList.add('mio-bar');
  bar.innerHTML = `
    <a class="mio-bar__home" href="${ROOT.pathname}"><img src="${new URL('img/wordmark-white.svg', ROOT).pathname}" alt="Melexis IO: all products" width="112" height="32"></a>
    <div class="mio-bar__status" role="status">
      <span class="mio-bar__board"></span>
      <span class="mio-dot" aria-hidden="true"></span><span class="mio-bar__word"></span>
    </div>
    <button type="button" class="mio-btn mio-btn--primary mio-bar__connect">Connect</button>`;
  const notice = document.createElement('div');
  notice.className = 'mio-notice';
  notice.setAttribute('role', 'alert');
  notice.hidden = true;
  notice.innerHTML = '<p class="mio-notice__text"></p><button type="button" class="mio-btn mio-btn--small">Dismiss</button>';
  notice.querySelector('button').onclick = () => { notice.hidden = true; };
  bar.after(notice);
  const btn = bar.querySelector('.mio-bar__connect');
  btn.onclick = () => (link.state === 'ready' || link.state === 'connecting' ? link.close() : link.connect());
  if (link.transport === 'ws') btn.hidden = true;  // board page: the WebSocket connects by itself
  const render = () => {
    const s = link.state, id = link.identity;
    bar.querySelector('.mio-dot').dataset.state = s;
    bar.querySelector('.mio-bar__word').textContent = WORDS[s] || s;
    bar.querySelector('.mio-bar__board').textContent = s === 'ready' && id
      ? [id.boardName || id.board || id.model, id.version].filter(Boolean).join(' · ') : '';
    btn.textContent = s === 'ready' || s === 'connecting' ? 'Disconnect' : 'Connect';
    btn.classList.toggle('mio-btn--primary', !(s === 'ready' || s === 'connecting'));
    notice.querySelector('p').textContent = link.error;
    notice.hidden = !link.error;
  };
  link.on('state', render);
  render();
  return bar;
}

// ---------------------------------------------------------------------------------------------------------------
// Check communication: *IDN? and :SYSTem:BOARD?, identity and round-trip time
// ---------------------------------------------------------------------------------------------------------------
function wirePing(root) {
  const offs = [];
  for (const btn of root.querySelectorAll('button[data-mio-ping]')) {
    let out = btn.nextElementSibling;
    if (!out || !out.matches('[data-mio-ping-out]')) {
      out = document.createElement('div');
      out.setAttribute('data-mio-ping-out', '');
      btn.after(out);
    }
    out.classList.add('mio-ping');
    out.setAttribute('aria-live', 'polite');
    const state = () => { btn.disabled = link.state !== 'ready'; };
    btn.onclick = async () => {
      btn.disabled = true;
      out.dataset.result = 'busy';
      out.textContent = 'Asking the board…';
      try {
        const a = await link.scpi('*IDN?');
        const b = await link.scpi(':SYSTem:BOARD?');
        const id = b.status === 'OK' ? b.text.trim().split(',')[0] : '';
        const ok = a.status === 'OK';
        out.dataset.result = ok ? 'ok' : 'err';
        out.replaceChildren(dl([
          ['Result', ok ? 'The board answers.' : `*IDN? answered (${a.status})`],
          ['Identity', a.text.trim() || '—'],
          ['Board', id ? `${id}${link.boardName(id) && link.boardName(id) !== id ? ' (' + link.boardName(id) + ')' : ''}` : `(${b.status}) ${b.text.trim()}`],
          ['Round trip', `*IDN? ${a.ms.toFixed(1)} ms · :SYSTem:BOARD? ${b.ms.toFixed(1)} ms`],
        ]));
      } catch (e) {
        out.dataset.result = 'err';
        out.textContent = e.message === 'not connected' ? 'Not connected: click Connect first.' : `No answer (${e.message}).`;
      } finally { state(); }
    };
    offs.push(link.on('state', state));
    state();
  }
  return () => offs.forEach((off) => off());
}
function dl(rows) {
  const d = document.createElement('dl');
  for (const [k, v] of rows) {
    const dt = document.createElement('dt'); dt.textContent = k;
    const dd = document.createElement('dd'); dd.textContent = v;
    if (k === 'Identity' || k === 'Round trip') dd.className = 'mio-mono';
    d.append(dt, dd);
  }
  return d;
}

// ---------------------------------------------------------------------------------------------------------------
// Page mount and soft navigation
// ---------------------------------------------------------------------------------------------------------------
let current = null;  // cleanups of the mounted page
async function mountPage(main, url) {
  const cleanups = [wirePing(main)];
  current = cleanups;
  const src = main.getAttribute('data-mio-page');
  if (!src) return;
  try {
    const mod = await import(new URL(src, url).href);  // loaded once, mounted on every visit
    if (current !== cleanups) return;  // left already
    const off = typeof mod.mount === 'function' ? mod.mount({ root: main, link }) : null;
    if (typeof off === 'function') cleanups.push(off);
  } catch (e) { console.error('mio: mount of', src, 'failed', e); }
}
function unmountPage() {
  const c = current; current = null;
  if (c) for (const f of c) { try { f(); } catch (e) { console.error(e); } }
}

let navSeq = 0;
let shownPath = location.pathname;
async function navigate(url, push, y) {
  const seq = ++navSeq;
  let doc;
  try {
    const r = await fetch(url.href);
    if (!r.ok) throw new Error('HTTP ' + r.status);
    doc = new DOMParser().parseFromString(await r.text(), 'text/html');
  } catch { doc = null; }
  if (seq !== navSeq) return;
  const next = doc && doc.querySelector('main[data-mio-page]');
  const cur = document.querySelector('main[data-mio-page]');
  if (!next || !cur) { if (push) location.assign(url.href); else location.reload(); return; }
  if (push) {
    history.replaceState({ mio: 1, y: scrollY }, '');
    history.pushState({ mio: 1, y: 0 }, '', url.href);  // before the swap: relative URLs resolve against it
  }
  shownPath = url.pathname;
  unmountPage();
  for (const l of doc.querySelectorAll('head link[rel~="stylesheet"][href]')) {
    const href = new URL(l.getAttribute('href'), url).href;
    if (![...document.querySelectorAll('link[rel~="stylesheet"]')].some((x) => x.href === href)) {
      const n = document.createElement('link'); n.rel = 'stylesheet'; n.href = href; document.head.append(n);
    }
  }
  document.title = doc.title;
  const main = document.importNode(next, true);
  cur.replaceWith(main);
  scrollTo(0, y || 0);
  const h1 = main.querySelector('h1');
  if (h1) { h1.tabIndex = -1; h1.focus({ preventScroll: true }); }
  mountPage(main, url);
}

function softLink(e) {
  if (e.defaultPrevented || e.button !== 0 || e.metaKey || e.ctrlKey || e.shiftKey || e.altKey) return;
  const a = e.target.closest && e.target.closest('a[href]');
  if (!a || (a.target && a.target !== '_self') || a.hasAttribute('download') || a.hasAttribute('data-mio-full')) return;
  const url = new URL(a.href, location.href);
  if (url.origin !== location.origin || !url.pathname.startsWith(ROOT.pathname) || !/(\/|\.html)$/.test(url.pathname)) return;
  if (url.pathname === location.pathname && url.search === location.search) { if (url.hash) return; e.preventDefault(); return; }
  e.preventDefault();
  navigate(url, true, 0);
}

// ---------------------------------------------------------------------------------------------------------------
// Start (module scripts run after parsing)
// ---------------------------------------------------------------------------------------------------------------
buildBar();
const first = document.querySelector('main[data-mio-page]');
if (first) {
  // The <head> stays while the URL changes: pin its relative hrefs (icons, stylesheets), or they would resolve
  // against the next page's URL after pushState.
  for (const l of document.head.querySelectorAll('link[href]')) l.setAttribute('href', l.href);
  history.scrollRestoration = 'manual';
  history.replaceState({ mio: 1, y: (history.state && history.state.y) || 0 }, '');
  document.addEventListener('click', softLink);
  addEventListener('popstate', (e) => {
    if (location.pathname === shownPath) return;  // a hash change on the same page
    navigate(new URL(location.href), false, e.state && e.state.y);
  });
  mountPage(first, new URL(location.href));
}
if (SECURE_SITE) {
  const m = document.createElement('link');
  m.rel = 'manifest'; m.href = new URL('manifest.webmanifest', ROOT).href;
  document.head.append(m);
  if ('serviceWorker' in navigator) {
    navigator.serviceWorker.register(new URL('sw.js', ROOT).href, { scope: ROOT.pathname })
      .catch((e) => console.warn('mio: service worker', e.message));
  }
}
