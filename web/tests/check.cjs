// Compares the simulation in pendubot.js with the MATLAB results of github.com/honwesley/pendubot.
//   node check.cjs [path to pendubot.js]          about 1 s
//   node check.cjs [path to pendubot.js] --all    also the runs from many starts, about a minute
const path = require('path'), args = process.argv.slice(2), full = args.includes('--all');
const C = require(path.resolve(args.find((a) => a !== '--all') || path.join(__dirname, '..', 'pendubot.js')));
// Official MATLAB results from 2026-12-29.
const SOURCE = 'MATLAB';
const rad = Math.PI / 180, kinds = ['lqr', 'pid', 'fuzzy', 'nmpc'];
function run(kind, x0, T, d2, tip, swing) {          // run_case.m and run_metrics.m
  const x = Float64Array.from(x0), pt = C.plant(tip), N = Math.round(T / C.H);
  const s = { mode: swing ? 'swing' : 'balance', mem: C.newMem() };
  let fell = false, last = -1, pk1 = 0, pk2 = 0, pt1 = 0;
  const look = (k) => { const a = Math.abs(C.wrap(x[0])), b = Math.abs(C.wrap(x[1])); pk1 = Math.max(pk1, a); pk2 = Math.max(pk2, b); if (Math.max(a, b) > 2 * rad) last = k; };
  look(0);
  for (let k = 0; k < N; k++) {
    if (!swing && Math.cos(x[0]) < 0) fell = true;
    const u = fell ? 0 : C.control(kind, x, s, { lose: swing ? 120 : Infinity });
    pt1 = Math.max(pt1, Math.abs(u));
    C.rk4(x, u, C.H, pt, 0, k >= 1000 && k < 1100 ? d2 : 0);
    look(k + 1);
  }
  const settle = last < 0 ? 0 : last === N ? NaN : (last + 1) * C.H;
  return { settle, pk1: pk1 / rad, pk2: pk2 / rad, tau: pt1 };
}
let bad = 0;
const row = (name, got, want, tol) => { const ok = got.every((g, i) => Math.abs(g - want[i]) <= (tol[i] ?? tol)); if (!ok) bad++;
  console.log((ok ? 'PASS  ' : 'DIFF  ') + name.padEnd(34) + got.map((g) => String(+g.toFixed(3)).padStart(8)).join('') + '   ' + SOURCE + want.map((g) => String(g).padStart(8)).join('')); };
console.log('Order: ' + kinds.join(', '));
const all = (f) => kinds.map(f);
let r = all((k) => run(k, [5 * rad, 0, 0, 0], 5, 0, 0, false));
row('5 deg start, time [s]', r.map((m) => m.settle), [0.881, 2.466, 0.923, 0.881], 0.0011);
row('5 deg start, peak q2 [deg]', r.map((m) => m.pk2), [12.962, 13.303, 12.748, 12.982], 0.006);
r = all((k) => run(k, [0, 0, 0, 0], 5, 0.05, 0, false));
row('Push, time after it [s]', r.map((m) => m.settle - 1.1), [0.763, 2.036, 0.786, 0.768], 0.0011);
row('Push, peak q2 [deg]', r.map((m) => m.pk2), [10.566, 10.908, 10.433, 10.583], 0.006);
r = all((k) => run(k, [Math.PI, 0, 0, 0], 10, 0, 0, true));
row('Swing-up, time [s]', r.map((m) => m.settle), [2.271, 5.32, 1.876, 1.412], 0.0011);
const g = 1.1673039782614187, start = (k, range, c) => range.map((w, i) => w * (2 * ((0.5 + g ** -(i + 1) * k) % 1) - 1) + c[i]);
const near = [30 * rad, 30 * rad, 1, 1], hang = [0.3, 0.3, 1, 1];
const count = (n, range, c, T, tip, swing) => all((kind) => { let ok = 0; for (let k = 1; k <= n; k++) if (run(kind, start(k, range, c), T, 0, tip, swing).settle <= T - 0.5) ok++; return ok; });
if (full) {
  // A few starts sit right on the edge: a change of 1e-13 rad flips them. So NMPC may be off by one.
  row('Starts near upright, of 100', count(100, near, [0, 0, 0, 0], 5, 0, false), [67, 70, 68, 76], [0, 0, 0, 1]);
  row('Swing-ups, of 50', count(50, hang, [Math.PI, 0, 0, 0], 10, 0, true), [50, 50, 50, 50], 0);
  [[0.05, [28, 31, 28, 32]], [0.1, [26, 29, 26, 31]], [0.2, [22, 26, 22, 23]]].forEach(([m, want]) => row(`Tip mass ${m} kg, of 50`, count(50, near, [0, 0, 0, 0], 5, m, false), want, [0, 0, 0, 1]));
}
r = all((k) => run(k, [30 * rad, 0, 0, 0], 2.5, 0, 0, false).settle);
row('30 deg lean, time [s], 0 = falls', r.map((t) => t || 0), [0, 0, 0, 0.964], 0.0011);
console.log(bad ? `${bad} rows differ from ${SOURCE}.` : `Everything matches ${SOURCE}.`);
process.exitCode = bad ? 1 : 0;
