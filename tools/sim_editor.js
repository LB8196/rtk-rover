// Textbearbeitung im Simulator (nur über http://localhost:8080/?bearbeiten).
// Text anklicken -> ändern -> „Speichern“ schreibt die Änderung direkt in web/index.html.
// Gesucht wird nur ganzer Text zwischen Tags bzw. Anführungszeichen, nie Teile von Code.
(() => {
  const css = `#tbBar{position:fixed;left:0;right:0;bottom:0;z-index:99;background:#2b2140;color:#fff;font:14px system-ui;padding:8px 10px;display:flex;gap:8px;align-items:center;flex-wrap:wrap;box-shadow:0 -2px 10px #0008}
#tbBar button{min-height:34px;padding:6px 10px;border-radius:7px;border:1px solid #8a7bb0;background:#3d3159;color:#fff;font:inherit;cursor:pointer}
#tbBar button.on{background:#c9b6ff;color:#211a33;border-color:#c9b6ff}#tbBar span{flex:1;min-width:160px;font-size:13px}
body.tbOn *{cursor:text!important}body.tbOn .tbHit{outline:2px dashed #c9b6ff;outline-offset:2px}
#tbDlg{position:fixed;inset:0;z-index:100;background:#000a;display:flex;align-items:center;justify-content:center;padding:14px}
#tbDlg>div{background:#1d2622;color:#e9f2ec;border:1px solid #8a7bb0;border-radius:12px;padding:16px;max-width:560px;width:100%;font:14px system-ui}
#tbDlg textarea{width:100%;min-height:110px;font:14px system-ui;background:#111b16;color:#e9f2ec;border:1px solid #42554a;border-radius:8px;padding:8px;box-sizing:border-box}
#tbDlg .tbOld{color:#a1b4a9;font-size:12px;margin:6px 0 10px;white-space:pre-wrap}#tbDlg .tbErr{color:#ff9b94;font-size:13px;min-height:18px;margin-top:6px}
#tbDlg .tbBtns{display:flex;gap:8px;margin-top:10px}#tbDlg button{flex:1;min-height:38px;border-radius:8px;border:1px solid #42554a;background:#293a30;color:#e9f2ec;font:inherit;cursor:pointer}
#tbDlg button.p{background:#c9b6ff;color:#211a33;border-color:#c9b6ff}`;
  const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);
  const bar = document.createElement('div'); bar.id = 'tbBar';
  bar.innerHTML = '<button id="tbToggle">Bearbeiten: aus</button><span id="tbInfo">Bearbeiten einschalten, dann Text anklicken. Zum Bedienen (Reiter wechseln, aufklappen) wieder ausschalten.</span><button id="tbSave" disabled>Speichern</button><button id="tbDrop" disabled>Verwerfen</button>';
  document.body.appendChild(bar);
  document.querySelector('main').style.paddingBottom = '120px';
  const T = id => document.getElementById(id);
  let on = sessionStorage.getItem('tbOn') === '1', changes = [];

  const info = t => { T('tbInfo').textContent = t; };
  const refresh = () => {
    T('tbToggle').textContent = 'Bearbeiten: ' + (on ? 'an' : 'aus'); T('tbToggle').classList.toggle('on', on);
    document.body.classList.toggle('tbOn', on);
    T('tbSave').disabled = T('tbDrop').disabled = !changes.length;
    if (changes.length) info(changes.length + ' Änderung(en) noch nicht gespeichert.');
  };
  T('tbToggle').onclick = () => { on = !on; sessionStorage.setItem('tbOn', on ? '1' : '0'); if (on) document.querySelectorAll('details').forEach(d => d.open = true); refresh(); };
  T('tbDrop').onclick = () => { if (confirm('Alle ungespeicherten Änderungen verwerfen?')) location.reload(); };

  // Unter dem Mauszeiger liegenden Textknoten bzw. Platzhalter finden
  function hitAt(x, y, target) {
    if ((target.tagName === 'INPUT' || target.tagName === 'TEXTAREA') && target.placeholder) return { el: target, attr: 'placeholder', old: target.placeholder };
    let node = null;
    if (document.caretPositionFromPoint) { const p = document.caretPositionFromPoint(x, y); node = p && p.offsetNode; }
    else if (document.caretRangeFromPoint) { const r = document.caretRangeFromPoint(x, y); node = r && r.startContainer; }
    if (!node || node.nodeType !== 3 || !node.nodeValue.trim() || bar.contains(node)) {
      // Fallback: einziger Textknoten des Elements
      const tn = [...target.childNodes].filter(n => n.nodeType === 3 && n.nodeValue.trim());
      node = tn.length === 1 ? tn[0] : null;
    }
    if (!node || bar.contains(node)) return null;
    return { node, old: node.nodeValue.trim() };
  }

  function dialog(old) {
    return new Promise(res => {
      const d = document.createElement('div'); d.id = 'tbDlg';
      d.innerHTML = '<div><b>Text ändern</b><div class="tbOld"></div><textarea></textarea><div class="tbErr"></div><div class="tbBtns"><button class="p">Übernehmen</button><button>Abbrechen</button></div></div>';
      document.body.appendChild(d);
      d.querySelector('.tbOld').textContent = 'Bisher: ' + old;
      const ta = d.querySelector('textarea'); ta.value = old; ta.focus(); ta.select();
      const [ok, no] = d.querySelectorAll('button');
      const close = v => { d.remove(); res(v); };
      no.onclick = () => close(null);
      ok.onclick = () => {
        const v = ta.value.replace(/\s*\n\s*/g, ' ').trim();
        const bad = v.match(/['"`<>\\{}$]/);
        if (!v) return d.querySelector('.tbErr').textContent = 'Der Text darf nicht leer sein.';
        if (bad) return d.querySelector('.tbErr').textContent = 'Das Zeichen ' + bad[0] + ' geht hier nicht. Für Anführungszeichen bitte „ und “ verwenden.';
        close(v);
      };
    });
  }

  document.addEventListener('mouseover', e => { if (on && !bar.contains(e.target) && !e.target.closest('#tbDlg')) e.target.classList.add('tbHit'); }, true);
  document.addEventListener('mouseout', e => e.target.classList && e.target.classList.remove('tbHit'), true);
  for (const ev of ['mousedown', 'mouseup', 'change', 'input', 'submit']) document.addEventListener(ev, e => { if (on && !bar.contains(e.target) && !e.target.closest('#tbDlg')) { e.preventDefault(); e.stopPropagation(); } }, true);
  document.addEventListener('click', async e => {
    if (!on || bar.contains(e.target) || e.target.closest('#tbDlg')) return;
    e.preventDefault(); e.stopPropagation();
    const h = hitAt(e.clientX, e.clientY, e.target);
    if (!h) return info('Hier ist kein einzelner Text. Etwas genauer auf das Wort klicken.');
    const v = await dialog(h.old);
    if (v == null || v === h.old) return;
    if (h.attr) h.el.setAttribute(h.attr, v); else h.node.nodeValue = h.node.nodeValue.replace(h.old, v);
    const prev = changes.find(c => c.neu === h.old);
    if (prev) prev.neu = v; else changes.push({ alt: h.old, neu: v });
    refresh();
  }, true);

  T('tbSave').onclick = async () => {
    const send = async (list) => (await fetch('/sim/texte', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(list) })).json();
    let r = await send(changes.map(c => ({ ...c, alle: false })));
    const multi = r.ergebnis.filter(x => x.status === 'mehrfach');
    if (multi.length) {
      const again = multi.filter(x => confirm('„' + x.alt + '“ kommt an ' + x.anzahl + ' Stellen vor. Alle ' + x.anzahl + ' Stellen ändern?\n\n(Abbrechen = diese Änderung auslassen)'));
      if (again.length) { const r2 = await send(again.map(x => ({ alt: x.alt, neu: x.neu, alle: true }))); r.ergebnis = r.ergebnis.filter(x => x.status !== 'mehrfach').concat(r2.ergebnis); }
    }
    const ok = r.ergebnis.filter(x => x.status === 'ok').length;
    const miss = r.ergebnis.filter(x => x.status === 'fehlt').map(x => '„' + x.alt + '“');
    const skip = r.ergebnis.filter(x => x.status === 'mehrfach').map(x => '„' + x.alt + '“');
    let t = ok + ' Änderung(en) gespeichert.';
    if (miss.length) t += '\n\nNicht gefunden (diese Texte setzt die Seite erst zur Laufzeit zusammen oder sie kommen vom Rover selbst, bitte Claude Bescheid geben):\n' + miss.join('\n');
    if (skip.length) t += '\n\nAusgelassen: ' + skip.join(', ');
    alert(t);
    changes = [];
    location.reload();
  };
  if (on) setTimeout(() => document.querySelectorAll('details').forEach(d => d.open = true), 300);
  refresh();
})();
