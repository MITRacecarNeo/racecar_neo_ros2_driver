/* The program in Python over the editor of a program page. Served at
   /ui/code_view.js by scripts/webui.py; needs /ui/ui.js, and elements with the
   ids codeView (the button), code (a pre in .stage) and download.

   const code = RcnCode.mount({ file, cover })
     file        what Download saves while the editor shows, for its tip
     cover(on)   the code covers the editor
     code.open   whether the code shows; code.show(text) sets it */
(function () {
  'use strict';
  const { $, esc, setHtml } = RcnUi;

  // Python in color: comments, strings, keywords, numbers, and the names of functions.
  const PYTHON = /(#.*)|("(?:\\.|[^"\\\n])*"|'[^'\n]*')|\b(import|as|def|global|for|in|if|elif|else|pass|return)\b|\b(\d[\d.]*(?:e-?\d+)?)\b|\b([A-Za-z_]\w*)(?=\()/g;
  function python(text) {
    let out = '', at = 0;
    for (const m of text.matchAll(PYTHON)) {
      const kind = ['comment', 'string', 'keyword', 'number', 'call'][m.slice(1).findIndex((g) => g !== undefined)];
      out += `${esc(text.slice(at, m.index))}<span class="py-${kind}">${esc(m[0])}</span>`;
      at = m.index + m[0].length;
    }
    return out + esc(text.slice(at));
  }

  function mount({ file, cover }) {
    const code = {
      open: false,
      show: (text) => setHtml('code', python(text)),
    };
    $('codeView').onclick = () => {
      const on = !code.open;
      code.open = on;
      $('code').hidden = !on;
      $('codeView').setAttribute('aria-pressed', on);
      $('code').parentElement.classList.toggle('coding', on);
      $('download').title = on ? 'Python file (.py)' : file;
      cover(on);
    };
    return code;
  }

  window.RcnCode = { mount };
})();
