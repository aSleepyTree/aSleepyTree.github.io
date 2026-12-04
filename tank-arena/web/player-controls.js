import { localText } from './locale.js?v=3';

const actions = [
  ['forward', '前进', 'Forward'],
  ['backward', '后退', 'Reverse'],
  ['left', '左转', 'Turn left'],
  ['right', '右转', 'Turn right'],
  ['shoot', '开火', 'Fire'],
];
const sideNames = {
  red: ['红方', 'Red'], green: ['绿方', 'Green'],
  blue: ['蓝方', 'Blue'], purple: ['紫方', 'Purple'],
};
const defaults = {
  red: ['KeyW', 'KeyS', 'KeyA', 'KeyD', 'Space'],
  green: ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', 'Enter'],
  blue: ['KeyI', 'KeyK', 'KeyJ', 'KeyL', 'KeyU'],
  purple: ['Numpad8', 'Numpad5', 'Numpad4', 'Numpad6', 'Numpad0'],
};
const allowedKey = /^(Key[A-Z]|Digit[0-9]|Numpad[0-9]|Arrow(Up|Down|Left|Right)|Space|Enter|Shift(Left|Right)|Comma|Period|Slash|Semicolon|Quote|Bracket(Left|Right)|Backslash|Minus|Equal)$/;
const storageKey = 'tank-arena.player-controls';
const sideName = side => localText(...sideNames[side]);

function readSettings() {
  try {
    const { bindings, mouseSide } = JSON.parse(localStorage.getItem(storageKey));
    const codes = Object.keys(defaults).flatMap(side => bindings?.[side] ?? []);
    if (codes.length === 20 && new Set(codes).size === 20 &&
        codes.every(code => allowedKey.test(code)) &&
        Object.keys(defaults).every(side => Array.isArray(bindings[side]) && bindings[side].length === 5)) {
      return { bindings, mouseSide: Object.hasOwn(defaults, mouseSide) ? mouseSide : null };
    }
  } catch {
    // Controls still work with blocked storage.
  }
  return { bindings: structuredClone(defaults), mouseSide: null };
}

function keyLabel(code) {
  const labels = {
    ArrowUp: '↑', ArrowDown: '↓', ArrowLeft: '←', ArrowRight: '→',
    Space: localText('空格', 'Space'), Enter: localText('回车', 'Enter'),
    ShiftLeft: localText('左 Shift', 'Left Shift'), ShiftRight: localText('右 Shift', 'Right Shift'),
    Comma: ',', Period: '.', Slash: '/', Semicolon: ';', Quote: "'",
    BracketLeft: '[', BracketRight: ']', Backslash: '\\', Minus: '-', Equal: '=',
  };
  if (code.startsWith('Numpad')) return localText('小键盘 ', 'Num ') + code.slice(-1);
  return labels[code] ?? code.slice(-1);
}

export function setupPlayerControls(canvas) {
  const dialog = document.getElementById('control-dialog');
  const open = document.getElementById('open-controls');
  const hint = document.getElementById('control-hint');
  const touch = document.getElementById('touch-controls');
  const sideInput = document.getElementById('control-side');
  const method = document.getElementById('control-method');
  const bindingsList = document.getElementById('key-bindings');
  const status = document.getElementById('binding-status');
  const reset = document.getElementById('reset-controls');
  let { bindings, mouseSide } = readSettings();
  let sides = [];
  let bindingIndex = null;
  let mouse = null;
  const queuedFire = new Set();
  const held = new Set();
  const touchPointers = new Map();

  function clear() {
    held.clear();
    touchPointers.clear();
    mouse = null;
    queuedFire.clear();
    for (const button of touch.querySelectorAll('[data-pressed]')) delete button.dataset.pressed;
  }

  function refreshHint() {
    touch.hidden = sides.length !== 1 || sides[0] === mouseSide;
    open.hidden = !sides.length;
    hint.replaceChildren(...sides.map(side => {
      const name = sideName(side);
      const line = document.createElement('span');
      if (side === mouseSide) {
        line.textContent = localText(`${name}：跟随鼠标，左键开火`, `${name}: follow cursor, left click to fire`);
      } else {
        const [forward, back, left, right, fire] = bindings[side].map(keyLabel);
        const keys = [forward, left, back, right].join(' / ');
        line.textContent = localText(`${name}：${keys} 移动，${fire} 开火`, `${name}: move with ${keys}, fire with ${fire}`);
      }
      return line;
    }));
    hint.hidden = !sides.length;
    canvas.classList.toggle('mouse-drive', sides.includes(mouseSide));
  }

  function save() {
    try { localStorage.setItem(storageKey, JSON.stringify({ bindings, mouseSide })); } catch {}
    refreshHint();
  }

  function setPlayers(players) {
    sides = players;
    clear();
    refreshHint();
  }

  function keyMatches(side, index, code) {
    if (bindings[side][index] === code) return true;
    if (sides.length !== 1 || bindings[side][index] !== defaults[side][index]) return false;
    if (side === 'red') return (index === 4 ? 'KeyJ' : defaults.green[index]) === code;
    return side === 'green' && defaults.red[index] === code;
  }

  function command(side, tank) {
    const fire = queuedFire.delete(side);
    if (side === mouseSide) {
      if (!mouse) return { shoot: fire };
      const dx = mouse.x - tank.x, dy = mouse.y - tank.y;
      if (Math.hypot(dx, dy) < 12) return { shoot: fire };
      const angle = Math.atan2(dy, dx) - tank.angle;
      const delta = Math.atan2(Math.sin(angle), Math.cos(angle));
      return {
        forward: Math.abs(delta) < 0.4,
        turn: Math.max(-1, Math.min(1, delta * 16)),
        shoot: fire,
      };
    }
    const down = index => [...held].some(code => keyMatches(side, index, code)) ||
      (sides[0] === side && [...touchPointers.values()].some(button => button.dataset.drive === actions[index][0]));
    const turnLeft = down(2), turnRight = down(3);
    return { forward: down(0), backward: down(1), turnLeft, turnRight, shoot: fire || down(4) };
  }

  function pointTo(event) {
    if (event.pointerType !== 'mouse' || !sides.includes(mouseSide)) return;
    const rect = canvas.getBoundingClientRect();
    mouse = { x: (event.clientX - rect.left) * canvas.width / rect.width, y: (event.clientY - rect.top) * canvas.height / rect.height };
  }

  canvas.addEventListener('pointermove', pointTo);
  canvas.addEventListener('pointerleave', () => { mouse = null; });
  canvas.addEventListener('pointerdown', event => {
    if (event.button !== 0 || event.pointerType !== 'mouse' || !sides.includes(mouseSide)) return;
    event.preventDefault();
    canvas.focus({ preventScroll: true });
    pointTo(event);
    queuedFire.add(mouseSide);
  });

  window.addEventListener('keydown', event => {
    if (dialog.open || event.ctrlKey || event.altKey || event.metaKey) return;
    if (event.target.closest?.('button, input, select, textarea, a, [contenteditable]')) return;
    if (!sides.some(side => side !== mouseSide && actions.some((_, i) => keyMatches(side, i, event.code)))) return;
    event.preventDefault();
    held.add(event.code);
    if (!event.repeat) {
      for (const side of sides) {
        if (side !== mouseSide && keyMatches(side, 4, event.code)) queuedFire.add(side);
      }
    }
  });
  window.addEventListener('keyup', event => held.delete(event.code));
  window.addEventListener('blur', clear);
  document.addEventListener('visibilitychange', () => { if (document.hidden) clear(); });

  for (const button of touch.querySelectorAll('[data-drive]')) {
    button.addEventListener('pointerdown', event => {
      if (event.button !== 0) return;
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
      touchPointers.set(event.pointerId, button);
      button.dataset.pressed = 'true';
      if (button.dataset.drive === 'shoot') queuedFire.add(sides[0]);
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      button.addEventListener(type, event => {
        touchPointers.delete(event.pointerId);
        if (![...touchPointers.values()].includes(button)) delete button.dataset.pressed;
      });
    }
  }

  function renderBindings(focusIndex = null) {
    const side = sideInput.value;
    method.value = side === mouseSide ? 'mouse' : 'keyboard';
    method.options[1].disabled = sides.includes(mouseSide) && side !== mouseSide;
    bindingsList.hidden = reset.hidden = method.value === 'mouse';
    bindingsList.replaceChildren(...actions.map(([action, chinese, english], index) => {
      const row = document.createElement('div');
      const button = document.createElement('button');
      const name = localText(chinese, english);
      button.type = 'button';
      button.textContent = bindingIndex === index ? localText('按一个键…', 'Press a key…') : keyLabel(bindings[side][index]);
      button.setAttribute('aria-label', `${name} · ${button.textContent}`);
      button.dataset.action = action;
      button.addEventListener('click', () => {
        bindingIndex = index;
        status.textContent = localText('按下新按键，Esc 取消。', 'Press the new key. Esc cancels.');
        renderBindings(index);
      });
      row.append(name, button);
      return row;
    }));
    if (focusIndex !== null) bindingsList.children[focusIndex].lastElementChild.focus();
  }

  open.addEventListener('click', () => {
    clear();
    sideInput.replaceChildren(...sides.map(side => new Option(sideName(side), side)));
    status.textContent = '';
    renderBindings();
    dialog.showModal();
    sideInput.focus();
  });
  function finishConfiguration() {
    bindingIndex = null;
    clear();
    if (sides.length) canvas.focus({ preventScroll: true });
  }
  document.getElementById('close-controls').addEventListener('click', () => {
    dialog.close();
    finishConfiguration();
  });
  dialog.addEventListener('close', () => {
    if (dialog.contains(document.activeElement) || document.activeElement === open) finishConfiguration();
  });
  sideInput.addEventListener('change', () => {
    bindingIndex = null;
    status.textContent = '';
    renderBindings();
  });
  method.addEventListener('change', () => {
    const side = sideInput.value;
    mouseSide = method.value === 'mouse' ? side : mouseSide === side ? null : mouseSide;
    bindingIndex = null;
    status.textContent = mouseSide === side ? localText('坦克朝鼠标移动，左键开火。', 'Steer with the cursor and fire with the left button.') : '';
    save();
    renderBindings();
  });
  reset.addEventListener('click', () => {
    ({ bindings, mouseSide } = { bindings: structuredClone(defaults), mouseSide: null });
    bindingIndex = null;
    status.textContent = localText('已恢复默认键位。', 'Default controls restored.');
    save();
    renderBindings();
  });

  dialog.addEventListener('keydown', event => {
    if (bindingIndex === null || !event.target.matches('[data-action]')) return;
    const index = bindingIndex;
    if (event.code === 'Tab') {
      bindingIndex = null;
      status.textContent = '';
      renderBindings(index);
      return;
    }
    event.preventDefault();
    const side = sideInput.value;
    if (event.code === 'Escape') {
      bindingIndex = null;
      status.textContent = '';
      renderBindings(index);
      return;
    }
    const code = event.code;
    if (event.repeat || event.ctrlKey || event.altKey || event.metaKey || !allowedKey.test(code)) return;
    const used = Object.entries(bindings).find(([owner, keys]) =>
      keys.some((key, i) => key === code && (owner !== side || i !== index)));
    if (used) {
      status.textContent = localText(`这个键已分配给${sideName(used[0])}。`, `That key is already assigned to ${sideName(used[0])}.`);
      return;
    }
    bindings[side][index] = code;
    bindingIndex = null;
    status.textContent = localText('键位已保存。', 'Key binding saved.');
    save();
    renderBindings(index);
  });

  return { clear, command, setPlayers, get configuring() { return dialog.open; } };
}
