/* The block editor for drive steps. Served at /ui/step_blocks.js by
   scripts/webui.py; needs vendor/blockly/ and /ui/ui.js.

   The blocks, their labels and colors follow racecar-neo-modblocks v0.3.0
   (GPL-3.0): "add drive step", "repeat", "define" and "run". Its start,
   update and step-following blocks are not shown; the car adds them to the
   file (racecar_neo_ros2_driver/step_program.py).

   Blocks are stored in opts.palette as small labels. A label dragged onto the
   workspace becomes its full block; one clicked is added to the end.

   const ed = RcnStepBlocks.create(el, { palette, ask, onChange: () => {} });
     ed.program()        {steps, functions}, with the block ids
     ed.open(program)    replace the blocks
     ed.clear()          the start block alone
     ed.save(), ed.restore(state)   the blocks and their places, for a draft
     ed.lock(on)         no changes while the program runs
     ed.highlight(id)    the block being run, or null
     ed.problem(id, text)  mark one block, or none with (null) */
(function () {
  'use strict';
  const START = 'program.start', STEP = 'steps.add', REPEAT = 'logic.repeat', RUN = 'functions.run', DEFINE = 'event.function';
  const INK = '#231F20', PAPER = '#FFFFFF', SLATE = '#505166', MIST = '#E3E3EB', CRIMSON = '#A01936';
  const NONE = '';

  // modblocks' category fills, text colors and icons.
  const KINDS = {
    event: { fill: SLATE, text: PAPER, icon: 'M5 21V4h9l1 2h5v10h-7l-1-2H7v7z' },
    drive: { fill: CRIMSON, text: PAPER, icon: 'M12 2a10 10 0 1 0 0 20 10 10 0 0 0 0-20zm0 3a7 7 0 0 1 6.7 5H5.3A7 7 0 0 1 12 5zm-7 8h4l1.5 5.8A7 7 0 0 1 5 13zm8.5 5.8L15 13h4a7 7 0 0 1-5.5 5.8z' },
    logic: { fill: MIST, text: INK, icon: 'M4 3h6v6H8v2h8V9h-2V3h6v6h-2v4h-5v2h2v6H9v-6h2v-2H6V9H4z' },
  };
  const iconUrl = (k) => `data:image/svg+xml,${encodeURIComponent(`<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path fill="${k.text}" fill-rule="evenodd" d="${k.icon}"/></svg>`)}`;
  const picture = (kind) => ({ type: 'field_image', src: iconUrl(KINDS[kind]), width: 18, height: 18, alt: '' });
  const number = (name, value, min, max, precision) => ({ type: 'field_number', name, value, min, max, precision });

  // On a touch screen a value is changed in the page's own dialog:
  // opts.ask(field name, value, done), done(text) to change it.
  let ask = null;
  function askInDialog() {
    ask(this.name, this.getText(), (text) => {
      this.setValue(this.getValueFromEditorText_(text));
      this.onFinishEditing_(this.value_);
    });
  }

  let defined = false;
  function defineBlocks() {
    if (defined) return;
    defined = true;
    for (const field of [Blockly.FieldNumber, Blockly.FieldTextInput]) field.prototype.showPromptEditor = askInDialog;
    for (const kind of Object.keys(KINDS)) {
      Blockly.Extensions.register(`steps_${kind}`, function () { if (this.addClass) this.addClass(`steps-${kind}`); });
    }
    const block = (type, kind, message, args, more) => ({
      type, message0: `%1 ${message}`, args0: [picture(kind), ...args], inputsInline: true, style: kind, extensions: [`steps_${kind}`], ...more,
    });
    const joined = { previousStatement: null, nextStatement: null };
    Blockly.defineBlocksWithJsonArray([
      block(START, 'event', 'when Play is pressed', [], { nextStatement: null }),
      block(STEP, 'drive', 'add drive step: time %2 speed %3 angle %4',
        [number('time', 1, 0), number('speed', 0.5, -1, 1), number('angle', 0, -1, 1)],
        { ...joined, tooltip: 'Time in seconds. Speed from -1 (backward) to 1. Angle from -1 (left) to 1 (right)' }),
      block(REPEAT, 'logic', 'repeat %2 times', [number('count', 3, 0, 1000, 1)],
        { ...joined, message1: '%1', args1: [{ type: 'input_statement', name: 'do' }] }),
      block(DEFINE, 'event', 'define %2', [{ type: 'field_input', name: 'name', text: 'function_1', spellcheck: false }], { nextStatement: null }),
    ]);
    Blockly.Blocks[RUN] = {
      init() {
        // A name stays in the list while its function is being opened or renamed.
        const names = () => {
          const list = functionNames(this.workspace.targetWorkspace || this.workspace);
          if (this.wanted && !list.includes(this.wanted)) list.push(this.wanted);
          return list.length ? list.map((n) => [n, n]) : [['(empty)', NONE]];
        };
        const icon = picture('logic');
        this.appendDummyInput().appendField(new Blockly.FieldImage(icon.src, 18, 18, '')).appendField('run').appendField(new Blockly.FieldDropdown(names), 'name');
        this.setPreviousStatement(true); this.setNextStatement(true); this.setInputsInline(true); this.setStyle('logic');
        if (this.addClass) this.addClass('steps-logic');
      },
      saveExtraState() { return { name: this.getFieldValue('name') }; },
      loadExtraState(state) {
        this.wanted = state.name;
        this.getField('name').getOptions(false);
        this.setFieldValue(state.name, 'name');
      },
    };
  }

  const functionNames = (ws) => ws.getBlocksByType(DEFINE, true).map((b) => b.getFieldValue('name'));

  function theme() {
    const outline = (fill) => (fill === MIST ? SLATE : MIST);
    return Blockly.Theme.defineTheme('racecar-neo-steps', {
      name: 'racecar-neo-steps',
      base: Blockly.Themes.Zelos,
      startHats: true,
      blockStyles: Object.fromEntries(Object.entries(KINDS).map(([k, v]) => [k, { colourPrimary: v.fill, colourSecondary: PAPER, colourTertiary: outline(v.fill) }])),
      componentStyles: {
        workspaceBackgroundColour: RcnUi.token('--rcn-bg'),
        scrollbarColour: MIST, insertionMarkerColour: PAPER, cursorColour: '#FFB84A', markerColour: '#FFB84A', selectedGlowColour: '#FFB84A',
      },
      fontStyle: { family: 'Barlow, Arial, sans-serif', weight: '600', size: 12 },
    });
  }

  function create(el, opts) {
    defineBlocks();
    ask = opts.ask;
    // Wider than Blockly's own, for fingers.
    Blockly.config.snapRadius = 32; Blockly.config.connectingSnapRadius = 32;
    const ws = Blockly.inject(el, {
      renderer: 'zelos', theme: theme(), media: 'ui/vendor/blockly/media/', sounds: false, trashcan: el.clientWidth > 480, maxInstances: { [START]: 1 },
      zoom: { controls: true, wheel: false, pinch: true, startScale: Math.max(0.6, Math.min(0.8, el.clientWidth / 760)), maxScale: 1.5, minScale: 0.4 },
      move: { scrollbars: true, drag: true, wheel: true },
    });

    // Blockly's arrow for a list is white, as the box is here.
    ws.getRenderer().getConstants().FIELD_DROPDOWN_SVG_ARROW_DATAURI = `data:image/svg+xml,${encodeURIComponent(`<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 12 9"><path d="M1.5 2l4.5 4.5L10.5 2" fill="none" stroke="${INK}" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/></svg>`)}`;

    let corner = [16, 16];

    // ---- the palette ----
    const palette = opts.palette;
    const nextName = () => {
      const names = functionNames(ws);
      let n = 1;
      while (names.includes(`function_${n}`)) n += 1;
      return `function_${n}`;
    };
    const fresh = (type, name) => ({
      type,
      ...(type === RUN && { extraState: { name } }),
      ...(type === DEFINE && { fields: { name: nextName() } }),
    });
    let shown = null;
    function refreshPalette() {
      const names = functionNames(ws);
      if (names.join() === shown) return;
      shown = names.join();
      const label = (type, kind, text, tip) => {
        const b = document.createElement('button');
        b.type = 'button'; b.className = `steps-label ${kind}`; b.title = tip;
        // A long name breaks after an underscore.
        for (const part of text.match(/[^_]*_+|[^_]+/g) || []) b.append(part, document.createElement('wbr'));
        b.dataset.type = type; b.dataset.name = type === RUN ? text : '';
        return b;
      };
      palette.replaceChildren(
        label(STEP, 'drive', 'Instructions', 'A time, a speed and an angle'),
        label(REPEAT, 'logic', 'Repeat', 'Run the blocks inside a number of times'),
        label(DEFINE, 'event', 'Define', 'Make a function'),
        ...names.map((name) => label(RUN, 'logic', name, `Run ${name}`)),
      );
    }
    const inside = (el2, e) => { const r = el2.getBoundingClientRect(); return e.clientX >= r.left && e.clientX <= r.right && e.clientY >= r.top && e.clientY <= r.bottom; };

    // A copy of the label follows the pointer; over the workspace the full block takes its
    // place, and Blockly goes on with the drag.
    let held = null, dragged = false;
    palette.addEventListener('pointerdown', (e) => {
      const label = e.target.closest('.steps-label');
      if (!label || e.button || held) return;
      if (label.hasPointerCapture(e.pointerId)) label.releasePointerCapture(e.pointerId);
      held = { label, id: e.pointerId, x: e.clientX, y: e.clientY };
      dragged = false;
    });
    document.addEventListener('pointermove', (e) => {
      if (!held || e.pointerId !== held.id) return;
      const { label, x, y } = held;
      if (!dragged && Math.hypot(e.clientX - x, e.clientY - y) < 6) return;
      dragged = true;
      if (!inside(el, e)) {
        if (!held.copy) {
          const r = label.getBoundingClientRect();
          held.copy = label.cloneNode(true);
          held.copy.classList.add('held');
          Object.assign(held.copy.style, { left: `${r.left}px`, top: `${r.top}px`, width: `${r.width}px`, height: `${r.height}px` });
          document.body.append(held.copy);
        }
        held.copy.style.transform = `translate(${e.clientX - x}px, ${e.clientY - y}px)`;
        return;
      }
      release();
      takeOut(label, e);
    });
    function release() {
      if (!held) return;
      if (held.copy) held.copy.remove();
      held = null;
    }
    for (const end of ['pointerup', 'pointercancel']) document.addEventListener(end, (e) => { if (held && e.pointerId === held.id) release(); });
    function takeOut(label, e) {
      const under = (ev) => Blockly.utils.svgMath.screenToWsCoordinates(ws, new Blockly.utils.Coordinate(ev.clientX - 16, ev.clientY - 18));
      const at = under(e);
      const block = Blockly.serialization.blocks.append({ ...fresh(label.dataset.type, label.dataset.name), x: at.x, y: at.y }, ws, { recordUndo: true });
      const send = (target, type, dx) => target.dispatchEvent(new PointerEvent(type, {
        bubbles: true, cancelable: true, pointerId: e.pointerId, pointerType: e.pointerType, isPrimary: true, button: type === 'pointerdown' ? 0 : -1, buttons: 1, clientX: last.clientX + dx, clientY: last.clientY,
      }));
      // Blockly takes up a new block's connections one tick after it is made; a
      // drag that starts sooner leaves them out of place.
      let up = false, last = e;
      const follow = (ev) => { if (ev.pointerId === e.pointerId) last = ev; };
      document.addEventListener('pointermove', follow, true);
      const lift = (ev) => { if (ev.pointerId === e.pointerId) up = true; };
      for (const end of ['pointerup', 'pointercancel']) document.addEventListener(end, lift, true);
      setTimeout(() => {
        for (const end of ['pointerup', 'pointercancel']) document.removeEventListener(end, lift, true);
        document.removeEventListener('pointermove', follow, true);
        if (up || block.isDisposed()) return;
        // Beside a joint, Blockly has pushed the loose block away.
        block.moveTo(under(last));
        send(block.pathObject.svgPath, 'pointerdown', 0);
        send(document, 'pointermove', 12);
        send(document, 'pointermove', 0);
      }, 10);
    }
    palette.addEventListener('click', (e) => {
      const label = e.target.closest('.steps-label');
      if (!label || dragged) { dragged = false; return; }
      const type = label.dataset.type, box = ws.getBlocksBoundingBox();
      const block = Blockly.serialization.blocks.append({ ...fresh(type, label.dataset.name), x: box.left, y: box.bottom + 32 }, ws, { recordUndo: true });
      if (type !== DEFINE) ws.getBlocksByType(START)[0].lastConnectionInStack(true).connect(block.previousConnection);
      Blockly.common.setSelected(block);
      ws.scrollBoundsIntoView(block.getBoundingRectangleWithoutChildren(), 20);
    });

    // A block dropped on the palette is deleted.
    class PaletteArea extends Blockly.DeleteArea {
      constructor() { super(); this.id = 'steps-palette'; }
      getClientRect() { const r = palette.getBoundingClientRect(); return new Blockly.utils.Rect(r.top, r.bottom, r.left, r.right); }
    }
    ws.getComponentManager().addComponent({
      component: new PaletteArea(), weight: 1, capabilities: [Blockly.ComponentManager.Capability.DELETE_AREA, Blockly.ComponentManager.Capability.DRAG_TARGET],
    });

    // A loose block does nothing, so it is gray.
    ws.addChangeListener(Blockly.Events.disableOrphans);

    function quietly(work) {
      Blockly.Events.disable();
      try { work(); } finally { Blockly.Events.enable(); }
    }
    ws.addChangeListener((e) => {
      if (e.isUiEvent) return;
      if (e.type === Blockly.Events.BLOCK_CHANGE && e.element === 'field' && e.name === 'name') {
        const block = ws.getBlockById(e.blockId);
        if (block && block.type === DEFINE) renamed(block, e.oldValue);
      }
      if (ws.isDragging()) return;
      refreshPalette();
      settle();
      opts.onChange();
    });
    function renamed(block, old) {
      // Letters, digits and underscores, as Python needs.
      let name = block.getFieldValue('name').trim().replace(/[^A-Za-z0-9_]+/g, '_').slice(0, 36) || 'function_1';
      if (/^\d/.test(name)) name = `_${name}`;
      const others = ws.getBlocksByType(DEFINE).filter((b) => b !== block).map((b) => b.getFieldValue('name'));
      const base = name;
      for (let n = 2; others.includes(name); n += 1) name = `${base}_${n}`;
      quietly(() => {
        if (name !== block.getFieldValue('name')) block.setFieldValue(name, 'name');
        for (const run of ws.getBlocksByType(RUN)) {
          if (run.getFieldValue('name') === old) run.loadExtraState({ name });
        }
      });
    }

    function stack(block) {
      const out = [];
      for (let b = block; b; b = b.getNextBlock()) {
        const item = { block: b.type, id: b.id, inputs: {} };
        if (b.type === STEP) for (const k of ['time', 'speed', 'angle']) item.inputs[k] = Number(b.getFieldValue(k));
        if (b.type === REPEAT) { item.inputs.count = Number(b.getFieldValue('count')); item.bodies = { do: stack(b.getInputTargetBlock('do')) }; }
        if (b.type === RUN) item.inputs.name = b.getFieldValue('name');
        out.push(item);
      }
      return out;
    }
    function program() {
      const start = ws.getBlocksByType(START)[0];
      return {
        steps: start ? stack(start.getNextBlock()) : [],
        functions: ws.getBlocksByType(DEFINE, true).map((b) => ({ id: b.id, name: b.getFieldValue('name'), body: stack(b.getNextBlock()) })),
      };
    }

    // A stack as Blockly's saved state, each block holding the next one.
    function state(items) {
      return items.reduceRight((next, item) => {
        const s = { type: item.block };
        if (item.block === RUN) s.extraState = { name: item.inputs.name };
        else s.fields = { ...item.inputs };
        if (item.block === REPEAT) {
          const body = state(item.bodies.do);
          if (body) s.inputs = { do: { block: body } };
        }
        if (next) s.next = { block: next };
        return s;
      }, null);
    }
    function load(blocks) {
      Blockly.serialization.workspaces.load({ blocks: { languageVersion: 0, blocks } }, ws);
      for (const b of ws.getBlocksByType(START)) b.setDeletable(false);
      refreshPalette();
    }
    function open(p) {
      const top = (type, fields, items) => { const s = { type, fields }, next = state(items); if (next) s.next = { block: next }; return s; };
      load([top(START, {}, p.steps), ...p.functions.map((f) => top(DEFINE, { name: f.name }, f.body))]);
      ws.cleanUp();
      home();
    }
    // The top left block in the top left corner.
    function home() {
      const box = ws.getBlocksBoundingBox();
      corner = [16 - box.left * ws.scale, 16 - box.top * ws.scale];
      ws.scroll(...corner);
    }
    // Blockly's scrollbars round, and creep a little each time the blocks grow.
    function settle() {
      const off = Math.max(Math.abs(ws.scrollX - corner[0]), Math.abs(ws.scrollY - corner[1]));
      if (off > 1 && off < 48) ws.scroll(...corner);
    }
    ws.scrollCenter = home;  // the button beside the zoom

    let marked = null, running = null;
    const ed = {
      program, open,
      clear: () => open({ steps: [], functions: [] }),
      save: () => Blockly.serialization.workspaces.save(ws),
      restore(saved) {
        load(saved.blocks.blocks);
        if (ws.getBlocksByType(START).length !== 1) throw new Error('no start block');
        home();
      },
      lock(on) { ws.setIsReadOnly(on); el.classList.toggle('locked', on); palette.inert = on; if (on) release(); },
      highlight(id) {
        if (running && running.id === id) return;
        if (running) running.getSvgRoot().classList.remove('steps-now');
        running = id ? ws.getBlockById(id) : null;
        if (running) { running.getSvgRoot().classList.add('steps-now'); ws.scrollBoundsIntoView(running.getBoundingRectangleWithoutChildren(), 20); }
      },
      problem(id, text) {
        quietly(() => {
          if (marked && !marked.isDisposed()) marked.setWarningText(null);
          marked = id ? ws.getBlockById(id) : null;
          if (marked) marked.setWarningText(text);
        });
      },
      resize: () => Blockly.svgResize(ws),
      workspace: ws,
    };
    new ResizeObserver(ed.resize).observe(el);
    return ed;
  }

  window.RcnStepBlocks = { create };
})();
