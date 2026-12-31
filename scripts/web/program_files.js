/* New, Open, Save and Download of a program page. Served at
   /ui/program_files.js by scripts/webui.py; needs /ui/api.js and buttons with
   the ids new, open, save and download. The app answers programs,
   programs/<name>, programs/save, programs/delete, import and export.

   const files = RcnProgramFiles.mount({ suffix, body, unsaved, opened, fresh, code })
     suffix        of the files, such as '.blocks.json'
     body()        what save and export post
     unsaved()     whether leaving the program loses work
     opened(res, title)   use an opened program; fresh() start an empty one
     saved()       the program was stored
     locked()      whether a run holds the program; may be left out
     code()        {text, message} of the Python shown, null for the program itself
     files.name    the program's name, '' for none; files.stored: it is on the car */
(function () {
  'use strict';
  const { $, esc, icon, setHtml, toast } = RcnUi;
  const { postJson, LOST } = RcnApi;

  function mount({ suffix, body, unsaved, opened, fresh, saved, code = async () => null, locked = () => false }) {
    document.body.insertAdjacentHTML('beforeend', `<dialog class="rcn-sheet" id="openSheet">
      <h2>Open Program</h2>
      <ul id="files"></ul>
      <div class="rcn-tools"><button class="rcn-btn quiet small" id="openCancel">Cancel</button><button class="rcn-btn small" id="openFile">Open a file</button></div>
      <input type="file" id="file" accept=".json" hidden>
    </dialog>
    <dialog class="rcn-sheet" id="saveSheet">
      <form method="dialog">
        <h2>Save Program</h2>
        <label>Name <input class="rcn-input" id="saveName" type="text" maxlength="40" autocomplete="off" required></label>
        <div class="rcn-caption error" id="saveError" role="alert"></div>
        <div class="rcn-tools"><button type="button" class="rcn-btn quiet small" id="saveCancel">Cancel</button><button class="rcn-btn primary small" id="saveOk">Save</button></div>
      </form>
    </dialog>`);
    const files = { name: '', stored: false };
    const leave = () => !locked() && (!unsaved() || confirm('Discard the unsaved program?'));
    $('new').onclick = () => { if (leave()) { files.name = ''; files.stored = false; fresh(); } };

    async function list() {
      const found = await fetch('programs').then((r) => r.json()).catch(() => null);
      if (!found) { toast(LOST); return; }
      setHtml('files', found.map((f) => `<li><button class="pick" data-open="${esc(f.name)}">${esc(f.name)}</button>${f.shipped ? '' : `<button class="rcn-btn quiet small" data-delete="${esc(f.name)}" aria-label="Delete ${esc(f.name)}">${icon('trash')}</button>`}</li>`).join(''));
    }
    function took(res, title, stored) {
      if (!res.ok) { toast(res.message); return; }
      if (locked()) return;
      $('openSheet').close();
      files.name = title; files.stored = stored;
      opened(res);
    }
    $('open').onclick = async () => { await list(); $('openSheet').showModal(); };
    $('openCancel').onclick = () => $('openSheet').close();
    $('files').onclick = async (e) => {
      const b = e.target.closest('button');
      if (!b) return;
      if (b.dataset.delete) {
        if (!confirm(`Delete ${b.dataset.delete}?`)) return;
        const res = await postJson('programs/delete', { name: b.dataset.delete });
        if (!res.ok) toast(res.message);
        list();
        return;
      }
      if (!leave()) return;
      const title = b.dataset.open;
      took(await fetch(`programs/${encodeURIComponent(title)}`).then((r) => r.json()).catch(() => ({ message: LOST })), title, true);
    };
    $('openFile').onclick = () => $('file').click();
    $('file').onchange = async (e) => {
      const file = e.target.files[0];
      e.target.value = '';
      if (!file || !leave()) return;
      const kind = suffix.replace(/\.json$/, '');
      took(await postJson('import', { text: await file.text() }), file.name.replace(/\.json$/, '').replace(new RegExp(`\\${kind}$`), ''), false);
    };
    $('save').onclick = () => { $('saveName').value = files.name; $('saveError').textContent = ''; $('saveSheet').showModal(); $('saveName').select(); };
    $('saveCancel').onclick = () => $('saveSheet').close();
    $('saveSheet').querySelector('form').onsubmit = async (e) => {
      e.preventDefault();
      const title = $('saveName').value.trim();
      $('saveOk').disabled = true;
      let res = await postJson('programs/save', { ...body(), name: title, replace: files.stored && title === files.name });
      if (res.message === 'exists') res = confirm(`Replace ${title}?`) ? await postJson('programs/save', { ...body(), name: title, replace: true }) : { ok: false, message: '' };
      $('saveOk').disabled = false;
      if (!res.ok) { $('saveError').textContent = res.message; return; }
      files.name = title; files.stored = true;
      $('saveSheet').close();
      toast('Saved.');
      saved();
    };
    $('download').onclick = async () => {
      const python = await code(), res = python || await postJson('export', body());
      if (res.text === undefined) { toast(res.message); return; }
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([res.text], { type: python ? 'text/x-python' : 'application/json' }));
      a.download = `${files.name || 'program'}${python ? '.py' : suffix}`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1000);
    };
    return files;
  }

  window.RcnProgramFiles = { mount };
})();
