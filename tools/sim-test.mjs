// Headless checks for game/sim.js. Run: node tools/sim-test.mjs
// game/sim.js is an ES module without a package.json, so load it through a data URL.
import { readFileSync } from 'node:fs';
const src = readFileSync(new URL('../game/sim.js', import.meta.url), 'utf8');
const S = await import('data:text/javascript;base64,' + Buffer.from(src).toString('base64'));

let failures = 0;
function check(name, ok, extra = '') { console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${extra ? '  ' + extra : ''}`); if (!ok) failures++; }
const strip = (s) => s.replace(/\x1b\[[0-9;]*m/g, '');

function launch(opts) {
  const sim = new S.Sim(opts);
  const out = [], logs = [], states = [];
  sim.on('print', (t) => out.push(strip(t)));
  sim.on('log', (l) => { logs.push(`[${l.level}] [game_node]: ${l.text}`); const m = l.text.match(/^(\w+) -> (\w+)/); if (m) states.push([sim.t, m[2]]); });
  sim.flushPending();
  return { sim, out, logs, states };
}
const at = (states, s) => (states.find((x) => x[1] === s) || [NaN])[0];

// 1. countdown -> HOLD -> PLAYING
{
  const { sim, out, states } = launch();
  sim.advance(9);
  check('auto start enters COUNTDOWN on the first referee tick', at(states, 'COUNTDOWN') <= 0.05);
  check('COUNTDOWN lasts 5 s', Math.abs(at(states, 'HOLD') - 5.0) < 0.06, `HOLD at ${at(states, 'HOLD')}`);
  check('first HOLD lasts 3 s', Math.abs(at(states, 'PLAYING') - at(states, 'HOLD') - 3.0) < 0.06);
  check('banner printed', out.some((l) => l.includes('MATCH: Tyler  vs  Human   (1:15)') && l.includes('Tyler chases first')));
  check('countdown 5..1 printed', [5, 4, 3, 2, 1].every((n) => out.some((l) => l.includes(`Starting in ${n}...`))));
  check('GO! printed', out.some((l) => l.trim() === 'GO!'));
  check('clock paused in first HOLD when Tyler chases', out.some((l) => l.includes('HOLD (clock paused)')));
}

// 2. Tyler tags a parked human, roles swap, separation, short hold
{
  const { sim, out, states, logs } = launch({ seed: 7 });
  sim.advance(60);
  const tTag = at(states, 'TAG');
  check('Tyler reaches and tags the parked human', Number.isFinite(tTag), `TAG at ${tTag}`);
  check('score 1-0 after the first tag', out.some((l) => l.includes('Score: Tyler 1 - 0 Human')));
  check('TAG banner text', out.some((l) => l.includes('TAG!!!  Tyler caught Human!') && l.includes('Roles swap: Human now chases Tyler')));
  const tSep = at(states, 'SEPARATING');
  check('TAG -> SEPARATING on the next tick', Math.abs(tSep - tTag - 0.05) < 0.011);
  const holdAfter = states.find((x) => x[1] === 'HOLD' && x[0] > tTag);
  check('Tyler (now evader) separates and HOLD follows', !!holdAfter, holdAfter ? `at ${holdAfter[0]}` : '');
  const playAfter = holdAfter && states.find((x) => x[1] === 'PLAYING' && x[0] > holdAfter[0]);
  check('after-tag HOLD lasts 1 s', playAfter && Math.abs(playAfter[0] - holdAfter[0] - 1.0) < 0.06);
  check('role swap: Tyler is evader', sim.roles.tyler === 'evader' && sim.roles.tb2 === 'pursuer');
  check('Tyler stays inside the tape while evading', sim.tyler.x > -0.05 && sim.tyler.x < 2.05 && sim.tyler.y > -0.05 && sim.tyler.y < 2.05, `(${sim.tyler.x.toFixed(2)}, ${sim.tyler.y.toFixed(2)})`);
  console.log(logs.filter((l) => l.includes('->') || l.includes('TAG!')).slice(0, 12).join('\n'));
}

// 3. human leaves the arena -> ERROR after 10 s of stale range
{
  const { sim, states } = launch();
  sim.advance(8.5);
  sim.human.x = 1.0; sim.human.y = 2.25; sim.human.yaw = 0;
  sim.advance(13);
  const tErr = at(states, 'ERROR');
  check('leaving the tape -> ERROR (lost sensing) about 10 s later', tErr > 18 && tErr < 19.5, `ERROR at ${tErr}`);
}

// 4. clock runs out -> GAME_OVER, summary, 2-turn spin
{
  const { sim, out, states } = launch({ seed: 3 });
  let maxSpin = 0, spinTime = 0, tOver = NaN;
  for (let i = 0; i < 100 * 120; i++) {
    sim.tick();
    if (sim.state === 'GAME_OVER') {
      if (Number.isNaN(tOver)) tOver = sim.t;
      if (Math.abs(sim.tyler.w - 2.0) < 1e-6) spinTime += 0.01;
      maxSpin = Math.max(maxSpin, sim.tyler.w);
    }
  }
  check('GAME_OVER after 75 s of game clock', Number.isFinite(tOver), `at t=${tOver}`);
  check('summary printed', out.some((l) => l.includes('GAME OVER  (time up)') && l.includes('Played: 1:15')));
  check('Tyler spins at 2 rad/s for about 2 turns', Math.abs(spinTime - S.SPIN_SEC) < 0.3, `spin ${spinTime.toFixed(2)} s`);
  console.log(out.slice(-1)[0]);
}

// 5. drive_limits matrix (human_teleop.py)
{
  const N = [0.2, 1.5], P = [0.16, 1.0];
  const rows = [
    ['IDLE', 'idle', N], ['COUNTDOWN', 'evader', null], ['COUNTDOWN', 'pursuer', null],
    ['HOLD', 'evader', N], ['HOLD', 'pursuer', null], ['PLAYING', 'evader', N], ['PLAYING', 'pursuer', P],
    ['TAG', 'evader', null], ['TAG', 'pursuer', null], ['SEPARATING', 'evader', N], ['SEPARATING', 'pursuer', null],
    ['GAME_OVER', 'idle', N], ['ERROR', 'idle', N], ['RESETTING', 'idle', N],
  ];
  const ok = rows.every(([s, r, want]) => JSON.stringify(S.driveLimits(s, r, true, N, P)) === JSON.stringify(want));
  check('drive_limits matrix', ok);
}

// 6. teleop: keys frozen in COUNTDOWN, drive in HOLD as evader
{
  const { sim } = launch();
  sim.setHumanKey('w'); sim.advance(1);
  check('frozen during COUNTDOWN', Math.hypot(sim.human.x - 1.6, sim.human.y - 1.6) < 1e-9 && sim.teleop.status.includes('WAIT - stay still'));
  sim.advance(5);
  check('human (evader) drives at 0.20 m/s in HOLD', Math.abs(sim.human.v - 0.2) < 1e-9, sim.teleop.status);
}

// 7. stop and reset
{
  const { sim, out, states } = launch();
  sim.advance(20);
  sim.command('stop');
  check('stop -> IDLE, quiet', sim.state === 'IDLE' && out.some((l) => l.includes("Match stopped. Send 'start' for a new one.")));
  sim.command('reset');
  sim.advance(60);
  const r = states.filter((x) => x[1] === 'IDLE').pop();
  check('reset drives Tyler home and returns to IDLE', sim.state === 'IDLE' && r[0] > 20.1, `state ${sim.state}, tyler (${sim.tyler.x.toFixed(3)}, ${sim.tyler.y.toFixed(3)}, ${sim.tyler.yaw.toFixed(3)})`);
  sim.command('start');
  check('start from IDLE begins a new countdown', sim.state === 'COUNTDOWN');
}

console.log(failures ? `\n${failures} check(s) failed` : '\nall checks passed');
process.exit(failures ? 1 : 0);
