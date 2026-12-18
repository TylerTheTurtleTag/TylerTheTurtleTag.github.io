// TurtleTag in the browser: draws game/sim.js from above, reads the keyboard (or the
// on-screen keys), prints game_node's terminal output, and starts a match whenever the
// game scrolls into view.
import {
  Sim, BINDINGS, SPRITES, ARENA_WIDTH, ARENA_HEIGHT, ROOM_MARGIN, TIMING, START,
  odomToArena, mmss,
} from './sim.js';

const root = document.getElementById('tt');
if (root) init(root);

function init(root) {
  const $ = (id) => root.querySelector('#' + id);
  const stage = root.querySelector('.tt-stage');
  const canvas = $('tt-canvas'), ctx = canvas.getContext('2d');
  const ui = {
    clock: $('tt-clock'), paused: $('tt-paused'), state: $('tt-state'),
    nameA: $('tt-na'), roleA: $('tt-ra'), nameB: $('tt-nb'), roleB: $('tt-rb'), score: $('tt-sc'),
    big: $('tt-big'), bigSub: $('tt-bigsub'), hint: $('tt-hint'), live: $('tt-live'),
    status: $('tt-status'), term: $('tt-term'), keys: root.querySelector('.tt-keys'),
    name: $('tt-name'), view: $('tt-view'), sound: $('tt-sound'), legend: $('tt-legend'),
  };
  const VIEW = ARENA_WIDTH + 2 * ROOM_MARGIN;
  const sprites = {};
  for (const k of ['tyler', 'human']) {
    sprites[k] = new Image();
    sprites[k].src = SPRITES[k].src;
    sprites[k].onload = () => { if (!running) draw(); };
  }

  let sim = null, running = false, inView = false, raf = 0, lastFrame = 0, acc = 0;
  let scale = 1, bg = null, showView = false, soundOn = true, audio = null;
  let heldKey = null, tagFlash = null, lastBig = '', lastLive = '';

  // ---------------------------------------------------------------- launch / stop
  function playerName() {
    const v = (ui.name.value || '').trim().replace(/\s+/g, ' ').slice(0, 16);
    return v || 'Human';
  }
  function launch() {
    sim = new Sim({ playerName: playerName(), seed: (Math.random() * 2 ** 32) >>> 0 });
    sim.on('print', (text) => termPrint(text));
    sim.on('log', (l) => termLog(l));
    sim.on('tag', (e) => { tagFlash = { ...e, t: sim.t }; });
    sim.on('sound', (value) => buzz(value));
    tagFlash = null;
    termClear();
    termRaw(`$ ros2 launch tag_game tag_test.launch.py player:=${playerName()}`, 'd');
    sim.flushPending();
    sim.setHumanKey(heldKey);
  }
  function update() {
    const want = inView && !document.hidden;
    if (want && !running) {
      launch();
      running = true; lastFrame = performance.now(); acc = 0;
      raf = requestAnimationFrame(frame);
    } else if (!want && running) {
      running = false;
      cancelAnimationFrame(raf);
      press(null);
      sim.command('stop');
      draw(); hud();
    }
  }
  new IntersectionObserver(([en]) => {
    inView = en.isIntersecting && en.intersectionRatio >= 0.5;
    update();
  }, { threshold: [0, 0.5, 1] }).observe(stage);
  document.addEventListener('visibilitychange', update);

  function frame(now) {
    raf = requestAnimationFrame(frame);
    acc += Math.min(0.1, Math.max(0, (now - lastFrame) / 1000));
    lastFrame = now;
    while (acc >= sim.dt) { sim.tick(); acc -= sim.dt; }
    draw(); hud();
  }

  // ---------------------------------------------------------------- input
  function press(key) {
    heldKey = key;
    if (sim) sim.setHumanKey(key);
    for (const g of ui.keys.querySelectorAll('[data-key]')) g.classList.toggle('on', g.dataset.key === key);
  }
  const editable = (el) => el && (el.isContentEditable || /^(INPUT|TEXTAREA|SELECT)$/.test(el.tagName));
  window.addEventListener('keydown', (e) => {
    if (!running || e.ctrlKey || e.altKey || e.metaKey || editable(e.target)) return;
    const k = e.key === ' ' ? ' ' : (e.key || '').toLowerCase();
    if (k === ' ') e.preventDefault();             // keep Space from scrolling the page
    if (BINDINGS[k]) { press(k); unlockAudio(); } // the last key pressed drives
    else if (k === ' ' || k === 's') { press(null); unlockAudio(); }
  });
  window.addEventListener('keyup', (e) => {
    if (e.key === ' ' && running && !editable(e.target)) e.preventDefault();
    if ((e.key || '').toLowerCase() === heldKey) press(null);
  });
  window.addEventListener('blur', () => press(null));
  // on-screen keys: press and hold
  ui.keys.addEventListener('pointerdown', (e) => {
    const g = e.target.closest('[data-key]');
    if (!g) return;
    e.preventDefault();
    unlockAudio();
    try { ui.keys.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    press(BINDINGS[g.dataset.key] ? g.dataset.key : null);
  });
  const release = () => { if (heldKey) press(null); };
  ui.keys.addEventListener('pointerup', release);
  ui.keys.addEventListener('pointercancel', release);
  ui.keys.addEventListener('lostpointercapture', release);

  // buttons: the same commands as `ros2 topic pub /game/command ...`
  root.querySelector('[data-cmd=start]').addEventListener('click', () => {
    unlockAudio();
    if (sim && ['IDLE', 'GAME_OVER', 'ERROR'].includes(sim.state)) sim.setName(playerName());
    command('start');
  });
  root.querySelector('[data-cmd=stop]').addEventListener('click', () => command('stop'));
  root.querySelector('[data-cmd=reset]').addEventListener('click', () => command('reset'));
  function command(c) {
    if (!sim) return;
    sim.command(c);
    if (!running) { draw(); hud(); }
  }
  ui.name.addEventListener('change', () => {
    if (sim && ['IDLE', 'GAME_OVER', 'ERROR', 'RESETTING'].includes(sim.state)) { sim.setName(playerName()); if (!running) { draw(); hud(); } }
  });
  ui.view.addEventListener('click', () => {
    showView = !showView;
    ui.view.setAttribute('aria-pressed', String(showView));
    ui.legend.hidden = !showView;
    if (!running) draw();
  });
  ui.sound.addEventListener('click', () => {
    soundOn = !soundOn;
    ui.sound.setAttribute('aria-pressed', String(soundOn));
    ui.sound.textContent = soundOn ? 'Sound on' : 'Sound off';
    if (soundOn) unlockAudio();
  });

  // ---------------------------------------------------------------- sound (TurtleBot3 buzzer)
  function unlockAudio() {
    if (!soundOn) return;
    try {
      if (!audio) audio = new (window.AudioContext || window.webkitAudioContext)();
      if (audio.state === 'suspended') audio.resume();
    } catch (err) { audio = null; }
  }
  function buzz(value) {             // Sound service: 1 = ON melody (rising), 0 = OFF (falling)
    if (!soundOn || !audio || audio.state !== 'running') return;
    const up = [523.25, 659.25, 783.99, 1046.5];
    const notes = value === 1 ? up : up.slice().reverse();
    const t0 = audio.currentTime + 0.02;
    notes.forEach((f, i) => {
      const o = audio.createOscillator(), g = audio.createGain();
      o.type = 'square'; o.frequency.value = f;
      const s = t0 + i * 0.1;
      g.gain.setValueAtTime(0.0001, s);
      g.gain.exponentialRampToValueAtTime(0.05, s + 0.01);
      g.gain.exponentialRampToValueAtTime(0.0001, s + 0.09);
      o.connect(g).connect(audio.destination);
      o.start(s); o.stop(s + 0.1);
    });
  }

  // ---------------------------------------------------------------- terminal
  const MAX_LINES = 300;
  function termClear() { ui.term.textContent = ''; }
  function termAppend(block) {
    const t = ui.term;
    const stick = t.scrollTop + t.clientHeight >= t.scrollHeight - 6;
    t.appendChild(block);
    while (t.childNodes.length > MAX_LINES) t.removeChild(t.firstChild);
    if (stick) t.scrollTop = t.scrollHeight;
  }
  function termRaw(text, cls) {
    const s = document.createElement('span');
    if (cls) s.className = cls;
    s.textContent = text + '\n';
    termAppend(s);
  }
  function termPrint(text) {        // game_node print(): ANSI bold / red / green / yellow
    const block = document.createElement('span');
    let bold = false, color = '', last = 0;
    const push = (str) => {
      if (!str) return;
      const s = document.createElement('span');
      const cls = [bold ? 'b' : '', color].filter(Boolean).join(' ');
      if (cls) s.className = cls;
      s.textContent = str;
      block.appendChild(s);
    };
    for (const m of text.matchAll(/\x1b\[(\d+)m/g)) {
      push(text.slice(last, m.index));
      const code = m[1];
      if (code === '0') { bold = false; color = ''; }
      else if (code === '1') bold = true;
      else color = { 91: 'r', 92: 'g', 93: 'y' }[code] || '';
      last = m.index + m[0].length;
    }
    push(text.slice(last) + '\n');
    termAppend(block);
  }
  function termLog(l) {             // rclpy logger lines
    termRaw(`[${l.level}] [${sim.t.toFixed(3)}] [game_node]: ${l.text}`, l.level === 'WARN' ? 'y' : 'd');
  }

  // ---------------------------------------------------------------- drawing
  function rng(seed) {
    let a = seed >>> 0;
    return () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  }
  const px = (x, y) => [(x + ROOM_MARGIN) * scale, (ARENA_HEIGHT + ROOM_MARGIN - y) * scale];
  function resize() {
    const w = stage.clientWidth;
    if (!w) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const n = Math.round(w * dpr);
    if (canvas.width === n && bg) return;
    canvas.width = n; canvas.height = n;
    scale = n / VIEW;
    bg = background(n);
    if (!running) draw();
  }
  new ResizeObserver(resize).observe(stage);

  function background(n) {          // striped carpet tiles and the blue tape square
    const c = document.createElement('canvas');
    c.width = n; c.height = n;
    const g = c.getContext('2d'), r = rng(206);
    const tile = 0.5 * scale;
    for (let ty = 0; ty * tile < n; ty++) {
      for (let tx = 0; tx * tile < n; tx++) {
        const x0 = tx * tile, y0 = ty * tile, base = 64 + r() * 22;
        g.fillStyle = `rgb(${base + 6},${base},${base - 12})`;
        g.fillRect(x0, y0, tile + 1, tile + 1);
        const along = (tx + ty) % 2 === 0;         // quarter-turned tiles
        const step = Math.max(1.5, scale * 0.004);
        for (let s = 0; s < tile; s += step) {
          const l = base + (r() - 0.45) * 60;
          g.fillStyle = `rgba(${l + 14},${l + 6},${l - 10},${0.35 + r() * 0.4})`;
          if (along) g.fillRect(x0 + s, y0, step * (0.4 + r() * 0.8), tile);
          else g.fillRect(x0, y0 + s, tile, step * (0.4 + r() * 0.8));
        }
        g.fillStyle = 'rgba(0,0,0,.18)';
        g.fillRect(x0, y0, tile, Math.max(1, scale * 0.002));
        g.fillRect(x0, y0, Math.max(1, scale * 0.002), tile);
      }
    }
    // tape just outside the 2 m square, so the inside is exactly the arena
    const w = 0.048;
    const [ax, ay] = px(-w / 2, ARENA_HEIGHT + w / 2);
    g.strokeStyle = '#4ea6ea';
    g.lineWidth = w * scale;
    g.globalAlpha = 0.95;
    g.strokeRect(ax, ay, (ARENA_WIDTH + w) * scale, (ARENA_HEIGHT + w) * scale);
    g.globalAlpha = 1;
    // room walls
    g.strokeStyle = 'rgba(0,0,0,.55)';
    g.lineWidth = Math.max(2, scale * 0.012);
    g.strokeRect(0, 0, n, n);
    return c;
  }

  function drawRobot(R, key) {
    const img = sprites[key], meta = SPRITES[key];
    if (!img.complete || !img.naturalWidth) return;
    const [x, y] = px(R.x, R.y), k = scale / meta.pxPerM;
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(-R.yaw);
    ctx.shadowColor = 'rgba(0,0,0,.5)';
    ctx.shadowBlur = 0.025 * scale;
    ctx.shadowOffsetY = 0.008 * scale;
    ctx.drawImage(img, -meta.anchor[0] * k, -meta.anchor[1] * k, img.naturalWidth * k, img.naturalHeight * k);
    ctx.restore();
  }
  function label(R, text, role) {
    const [x, y] = px(R.x, R.y);
    const fs = Math.max(11, 0.05 * scale);
    ctx.font = `600 ${fs}px Inter, system-ui, sans-serif`;
    const w = ctx.measureText(text).width + fs, h = fs * 1.5;
    const ly = y - 0.17 * scale;
    ctx.fillStyle = role === 'pursuer' ? 'rgba(178,40,32,.88)' : role === 'evader' ? 'rgba(32,110,52,.88)' : 'rgba(10,14,10,.7)';
    roundRect(x - w / 2, ly - h / 2, w, h, h / 2);
    ctx.fill();
    ctx.fillStyle = '#fff';
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(text, x, ly + fs * 0.04);
  }
  function roundRect(x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y); ctx.arcTo(x + w, y, x + w, y + h, r); ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r); ctx.arcTo(x, y, x + w, y, r); ctx.closePath();
  }
  function dot(x, y, r, fill) { const [X, Y] = px(x, y); ctx.beginPath(); ctx.arc(X, Y, r, 0, 2 * Math.PI); ctx.fillStyle = fill; ctx.fill(); }

  function drawTylerView() {
    const T = sim.tyler, unit = Math.max(1, scale * 0.003);
    // evasion grid (only while Tyler evades)
    const grid = sim.evasionGrid();
    if (grid) {
      const scores = grid.cells.map((c) => c[2]).filter((v) => v !== null);
      const lo = Math.min(...scores), hi = Math.max(...scores), half = grid.spacing / 2;
      for (const [cx, cy, sc] of grid.cells) {
        if (sc === null) continue;
        const f = hi > lo ? (sc - lo) / (hi - lo) : 1;
        const [X, Y] = px(cx - half, cy + half);
        ctx.fillStyle = `rgba(${Math.round(255 - 200 * f)},${Math.round(120 + 110 * f)},90,${0.12 + 0.3 * f})`;
        ctx.fillRect(X, Y, grid.spacing * scale - 1, grid.spacing * scale - 1);
      }
      if (grid.best) {
        const [X, Y] = px(grid.best[0] - half, grid.best[1] + half);
        ctx.strokeStyle = '#fff'; ctx.lineWidth = 2 * unit;
        ctx.strokeRect(X, Y, grid.spacing * scale, grid.spacing * scale);
      }
    }
    // LiDAR rays, then the points Tyler keeps (inside the tape) and rejects
    const sd = sim.scanDebug, [ox, oy] = px(sd.origin[0], sd.origin[1]);
    ctx.strokeStyle = 'rgba(255,90,80,.16)'; ctx.lineWidth = unit;
    ctx.beginPath();
    for (const [hx, hy] of sd.hits) { const [X, Y] = px(hx, hy); ctx.moveTo(ox, oy); ctx.lineTo(X, Y); }
    ctx.stroke();
    const dbg = sim.detector.debug;
    if (dbg) {
      for (const [x, y] of dbg.rejected) dot(x, y, 2 * unit, 'rgba(200,200,200,.75)');
      for (const [x, y] of dbg.kept) dot(x, y, 2.6 * unit, '#5df07a');
      if (dbg.median) {
        const [X, Y] = px(dbg.median[0], dbg.median[1]), s = 0.04 * scale;
        ctx.strokeStyle = '#ffd94a'; ctx.lineWidth = 2.5 * unit;
        ctx.beginPath(); ctx.moveTo(X - s, Y); ctx.lineTo(X + s, Y); ctx.moveTo(X, Y - s); ctx.lineTo(X, Y + s); ctx.stroke();
        ctx.beginPath(); ctx.arc(X, Y, s * 0.6, 0, 2 * Math.PI); ctx.stroke();
      }
    }
    // tag radius (and the release distance while separating) around Tyler
    const [tx, ty] = px(T.x, T.y);
    ctx.setLineDash([6 * unit, 5 * unit]);
    ctx.strokeStyle = 'rgba(255,255,255,.8)'; ctx.lineWidth = 1.5 * unit;
    ctx.beginPath(); ctx.arc(tx, ty, TIMING.TAG_RADIUS * scale, 0, 2 * Math.PI); ctx.stroke();
    if (sim.state === 'SEPARATING') {
      ctx.strokeStyle = 'rgba(255,217,74,.8)';
      ctx.beginPath(); ctx.arc(tx, ty, TIMING.SEPARATION_FACTOR * TIMING.TAG_RADIUS * scale, 0, 2 * Math.PI); ctx.stroke();
    }
    ctx.setLineDash([]);
    // the plan Tyler is tracking (its poses are the controlled point, 8 cm ahead)
    const plan = sim.actuation.plan;
    if (plan && plan.poses.length) {
      ctx.strokeStyle = '#ff9f1c'; ctx.lineWidth = 3 * unit;
      if (sim.planner.debug.kind === 'pivot') ctx.setLineDash([5 * unit, 4 * unit]);
      ctx.beginPath();
      plan.poses.forEach((p, i) => {
        const a = odomToArena(p.x, p.y, START.x, START.y, START.yaw), [X, Y] = px(a[0], a[1]);
        if (i) ctx.lineTo(X, Y); else ctx.moveTo(X, Y);
      });
      ctx.stroke(); ctx.setLineDash([]);
      const e = plan.poses[plan.poses.length - 1], a = odomToArena(e.x, e.y, START.x, START.y, START.yaw);
      dot(a[0], a[1], 4 * unit, '#ff9f1c');
    }
  }

  function draw() {
    if (!bg) resize();
    if (!bg || !sim) return;
    ctx.drawImage(bg, 0, 0);
    if (showView) drawTylerView();
    drawRobot(sim.human, 'human');
    drawRobot(sim.tyler, 'tyler');
    label(sim.tyler, sim.referee.names.tyler, sim.roles.tyler);
    label(sim.human, sim.referee.names.tb2, sim.roles.tb2);
  }

  // ---------------------------------------------------------------- HUD
  function setText(el, text) { if (el.textContent !== text) el.textContent = text; }
  function hud() {
    if (!sim) return;
    const R = sim.referee, s = sim.state, names = R.names, me = names.tb2;
    setText(ui.clock, mmss(R.timeLeft));
    const inGame = ['HOLD', 'PLAYING', 'TAG', 'SEPARATING'].includes(s);
    setText(ui.paused, inGame && !R.clockRunning() ? 'paused' : '');
    setText(ui.state, s.replace('_', ' '));
    setText(ui.nameA, names.tyler); setText(ui.nameB, me);
    setText(ui.roleA, sim.roles.tyler); setText(ui.roleB, sim.roles.tb2);
    ui.roleA.dataset.role = sim.roles.tyler; ui.roleB.dataset.role = sim.roles.tb2;
    setText(ui.score, `${R.score.tyler} – ${R.score.tb2}`);

    let big = '', sub = '', hint = '';
    const left = (sec) => Math.max(0, sec - R.elapsed()).toFixed(1);
    const range = R.latestRange;
    const meRole = sim.roles.tb2;
    if (s === 'COUNTDOWN') {
      big = String(Math.max(1, Math.ceil(TIMING.COUNTDOWN_SEC - R.elapsed())));
      hint = `${names[R.pursuer]} chases first. Get ready!`;
    } else if (tagFlash && sim.t - tagFlash.t < 1.6) {
      big = 'TAG!';
      sub = `${names[tagFlash.tagger]} caught ${names[tagFlash.tagged]}`;
    } else if (s === 'HOLD' && !R.afterTag && R.elapsed() < 1.0) {
      big = 'GO!';
    } else if (s === 'GAME_OVER') {
      big = 'GAME OVER';
      const a = R.score.tyler, b = R.score.tb2;
      sub = a === b ? `Draw, ${a}–${b}` : `${a > b ? names.tyler : me} wins, ${Math.max(a, b)}–${Math.min(a, b)}`;
    } else if (s === 'ERROR') {
      big = 'ERROR';
      sub = R.reason;
    } else if (s === 'IDLE') {
      big = running ? 'STOPPED' : '';
      sub = running ? '' : '';
    }
    if (s === 'HOLD') {
      const wait = R.afterTag ? TIMING.TAG_HOLD_SEC : TIMING.HOLD_SEC;
      hint = meRole === 'evader' ? `Head start: run! ${names.tyler} waits ${left(wait)} s` : `${names.tyler}'s head start: you wait ${left(wait)} s`;
    } else if (s === 'PLAYING') {
      hint = meRole === 'evader' ? `You're the evader: stay over ${TIMING.TAG_RADIUS.toFixed(2)} m from ${names.tyler}` : `You're it: get within ${TIMING.TAG_RADIUS.toFixed(2)} m of ${names.tyler}`;
    } else if (s === 'TAG' || s === 'SEPARATING') {
      const need = (TIMING.SEPARATION_FACTOR * TIMING.TAG_RADIUS).toFixed(2);
      const now = range === null ? '' : `  (${range.toFixed(2)} m)`;
      hint = meRole === 'evader' ? `Back away to ${need} m${now}` : `Wait while ${names.tyler} backs away to ${need} m${now}`;
    } else if (s === 'GAME_OVER') hint = sim.t - R.stateSince < 6.3 ? 'Victory spin…' : 'Press Start to play again';
    else if (s === 'IDLE') hint = running ? 'Press Start for a new match' : 'Scroll here to play';
    else if (s === 'ERROR') hint = 'Press Start to clear it and play again';
    else if (s === 'RESETTING') hint = `${names.tyler} is driving back to his start mark`;
    setText(ui.big, big); setText(ui.bigSub, sub); setText(ui.hint, hint);
    ui.hint.hidden = !hint;
    ui.big.dataset.kind = big === 'TAG!' ? 'tag' : big === 'GO!' ? 'go' : '';
    if (big !== lastBig) {
      lastBig = big;
      const say = big === 'TAG!' || big === 'GAME OVER' || big === 'ERROR' ? `${big} ${sub}` : '';
      if (say && say !== lastLive) { lastLive = say; ui.live.textContent = say; }
    }
    setText(ui.status, sim.teleop.status);
    ui.keys.classList.toggle('wait', sim.teleop.waiting);
  }

  // first frame: both robots on their marks, before any match
  sim = new Sim({ playerName: playerName() });
  sim.teleop.step(0);
  resize();
  draw(); hud();
}
