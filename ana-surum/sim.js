/* BIOGLOW match engine. Pure logic, no DOM. Units: mm, seconds, degrees (counterclockwise from +x). */
(function (root) {
'use strict';
const D = Math.PI / 180, MATCH = 150, TOKENS = [0, 10, 15, 25, 35, 50, 50];
const TABLE = { x0: -181, x1: 2181, y0: 0, y1: 1143 }, LAUNCH_R = 485;
const LINES = [
  [[470, 815], [517, 889]], [[517, 889], [758, 889]],
  [[1342, 965], [1438, 874]], [[1438, 874], [1682, 874]],
  [[943, 412], [1007, 303]]];
const DOCKS = {
  farm: { x: 1003, y: 627, w: 80, h: 136, r: 0 },
  city: { x: 1282, y: 93, w: 80, h: 136, r: 0 },
  mine: { x: 1886, y: 1031, w: 80, h: 140, r: -45 } };
/* Solid model footprints, measured on the mat wireframe. */
const SOLIDS = [
  { id: 'm01r', x: 600, y: 55, w: 50, h: 42, r: 0 }, { id: 'm01p', x: 1152, y: 55, w: 66, h: 66, r: 0 },
  { id: 'm01s', x: 1042, y: 250, w: 84, h: 30, r: 28 },
  { id: 'm02', x: 636, y: 538, w: 62, h: 62, r: -45 }, { id: 'm03', x: 84, y: 657, w: 132, h: 70, r: 0 },
  { id: 'm04', x: 100, y: 1037, w: 46, h: 48, r: 45 }, { id: 'm04l', x: 80, y: 976, w: 50, h: 46, r: 0 }, { id: 'm04r', x: 163, y: 1059, w: 46, h: 50, r: 0 }, { id: 'm05', x: 406, y: 1090, w: 42, h: 88, r: 0 },
  { id: 'm06', x: 1528, y: 1065, w: 76, h: 112, r: -45 }, { id: 'm07', x: 1596, y: 1062, w: 48, h: 60, r: 0 },
  { id: 'm08', x: 573, y: 1064, w: 130, h: 100, r: 0 },
  { id: 'm10a', x: 752, y: 1045, w: 45, h: 48, r: 32, frag: 'snail', foot: { x: 733, y: 1033, w: 98, h: 44, r: 32 } },
  { id: 'm10b', x: 1062, y: 745, w: 100, h: 26, r: 45, frag: 'spider' },
  { id: 'm11', x: 1411, y: 584, w: 92, h: 92, r: 45 },
  { id: 'm12', x: 1944, y: 752, w: 62, h: 62, r: 0 }, { id: 'post', x: 1937, y: 546, w: 26, h: 56, r: 0 }];
const P = (x, y, h) => ({ x, y, h });
const PUSH = ['push', 'lift', 'hook', 'ell', 'stick', 'combo', 'probe', 'rootarm', 'rootchute', 'mapstick'], LIFT = ['lift'], HOOK = ['hook'], DROP = ['drop'];
/* The root arm sits at the left side of the robot, 60 mm from its middle, so the robot stops that far to the right of the lever. */
const ROOT = P(466, 1044, 90), ROOT2 = P(448, 996, 45); /* ROOT2: the arm of the M5 + M14 tool goes under the red handles from the south-west, as in the team's video */
/* L arm in front: the long leg pushes the red marker, the short leg on the right carries it round when the robot turns left.
   The marker sits in the middle of the long leg, 60 mm right of centre. Solves the end of the straight and the turn angle. */
const ELL = { y: 150, off: 95 };
function ellPlan(ext) { const w = ACTS.m01b.swing, u = ext + 24, k = Math.hypot(u, ELL.off), h = Math.asin(clamp((w.y - ELL.y) / k, -1, 1)) / D + Math.atan2(ELL.off, u) / D; return { x: w.x - u * Math.cos(h * D) - ELL.off * Math.sin(h * D), h }; }
/* The team's M1 tool: the purple frame at the right pushes the red marker, the black panel keeps it from slipping off, the stick on the left motor turns the map over.
   The robot turns in two parts and drives on in between, so its rear corner stays off the wall.
   y: its line along the wall, off: marker right of its middle, a: first turn, f: the way in between, h: final heading. x and d: where the straight ends and the last bit forward. */
const MAPS = { y: 137, off: 82, a: 22, f: 40, h: 60 };
function mapPlan(ext) { const w = ACTS.m01b.swing, m = MAPS, c = Math.cos(m.h * D), n = Math.sin(m.h * D), k = (w.y - m.y - m.f * Math.sin(m.a * D) + m.off * c) / n; return { x: w.x - k * c - m.off * n - m.f * Math.cos(m.a * D), h: m.h, y: m.y, d: k - ext - 24, via: m }; }
const RS = { m03a: 45, m02: -122 }; // the team's M3 + M2 tool: white stick at the left, scoop box beyond the right side
const DIP = { m11s: -44, m02: 44 }; // run 4: seed box on the right stick, three-pronged fork on the left stick
/* Run 5 at the tree. The ramp in front has no motor: its wheels stop against the model and the robot rolls on, so the ramp has to stand up.
   d = mm rolled since the wheels stopped. Returns the angle of the ramp and how far the platform is up (0..1): it rides on the ramp, first with its red bar, then with its floor. */
const RAMP = 93, rampAt = d => {
  const u = Math.max(0, Math.min(RAMP, d)) * .97, z = 166.5 - u, q = Math.acos(1 - u / 114), top = 16 + 114 * Math.sin(q); let h = 0;
  for (; h < 1.12; h += .01) { const y = 58 * h - 4, D2 = Math.hypot(58, y), A = (71.2 * 71.2 - 53.9 * 53.9 + D2 * D2) / (2 * D2), n = Math.sqrt(71.2 * 71.2 - A * A), bz = 2 + (58 * A + y * n) / D2, by = 78 + (y * A - 58 * n) / D2; if ((by - 16) * Math.cos(q) - (z - bz) * Math.sin(q) >= 6 && 74 + 58 * h >= top + 4) break; }
  return [q, h]; };
/* Right motor of the same tool: setting of the long arm that keeps it y mm high where it crosses the vine. */
const armAt = (d, y) => { let lo = .3, hi = 2; const D1 = 247 - d; for (let i = 0; i < 24; i++) { const m = (lo + hi) / 2, q = .78 * (1 - m), c = Math.cos(q), s = Math.sin(q), bx = 23 + 10 * c - 98 * s, b = 115 + 10 * s + 98 * c; if (b + (D1 - bx) * Math.tan(q - .277) > y) lo = m; else hi = m; } return lo; };
const MIDMAT = 2.1, REST = .3; // run 2, right motor: angle at which the middle stick lies on the mat (the right stick is then up), and the driving position
const SIDE = { sicklestick: 70, stick: 40, press: -70, ringfork: -106, ringscoop: -49 };
/* M15 tool: a long sickle in the middle that reaches over the roof, and a stick parallel to it, 60 mm to the left and 78 mm shorter, for the red handles. */
const ROOF = { side: 60, short: 78 };
const backs = k => k === 'ringfork' || k === 'ringscoop'; // tools mounted off the robot's centre line, mm to the left
/* One entry per scorable robot action. at: contact points with the travel heading. */
const ACTS = {
  /* The robot pushes the red scan marker east; the rods fold and lift the drone. */
  m01a: { m: 1, tr: "Kırmızı parçayı it, drone'u havalandır", en: 'Push the red marker, launch the drone', pts: 20, tools: PUSH, at: [P(576, 100, 0)], dur: 0.3, lat: 40, ang: 10, push: 300 },
  /* Same marker, pushed on and swung left into the survey area; it tips the map backwards. */
  m01b: { m: 1, tr: 'Kırmızı parçayı sola döndürüp alana sok, haritayı çevir', en: 'Swing the red marker left into the area, flip the map', pts: 10, tools: PUSH, at: [P(876, 100, 0)], dur: 0.7, lat: 40, ang: 10, needs: 'm01a', swing: { x: 1059, y: 217, h: 28 } },
  /* A scoop slides under the middle seed and lifts it out (a hook pulls it off), and the two side seeds spring out; a pusher only knocks seeds loose. */
  m02: { m: 2, tr: 'Ortadaki tohumu tut, kopar, al gel', en: 'Grab the middle seed, pull it off, bring it back', pts: 30, tools: ['dipper', 'rockscoop', 'scoop', 'hook', 'push', 'lift'], at: [P(614, 516, 45), P(614, 516, 155)], dur: 1.6, lat: 18, ang: 9, units: 3 },
  /* A stick pushes the red part in the gap, left of centre: the flag drops out at the back and the rock never moves. Other tools flip the rock. */
  m03a: { m: 3, tr: 'Aradaki kırmızıyı it, bayrağı indir', en: 'Push the red part, flag down', pts: 20, tools: ['stick', 'rockscoop', 'push', 'lift', 'hook', 'ell'], at: [P(84, 622, 90)], dur: 1.3, lat: 30, ang: 10, slot: { x: 50, y: 636, h: 90, deep: 45, lat: 14 } },
  m03b: { m: 3, tr: 'Kayayı yerine koy', en: 'Return the rock', pts: 10, tools: PUSH, at: [P(84, 622, 90)], dur: 1.5, lat: 24, ang: 8, needs: 'm03a' },
  /* Pressing a leaf's outer end from behind tips it like a seesaw and shows what is under it. Two looks are enough to know where the katydid is. */
  m04p1: { m: 4, tr: 'Sol yaprağa arkadan bas, altına bak', en: 'Press the left leaf from behind, look under it', pts: 0, tools: ['press'], at: [P(4, 976, 90)], dur: 1.4, lat: 16, ang: 8, look: 0 },
  m04p2: { m: 4, tr: 'Köşedeki yaprağa arkadan bas, altına bak', en: 'Press the corner leaf from behind, look under it', pts: 0, tools: ['press'], at: [P(42, 1092, 90)], dur: 1.4, lat: 16, ang: 8, look: 1 },
  /* One straight approach for every case: the wide fork has three slots, and the prong in front of the katydid's leaf folds up when the robot sees it. */
  m04f: { m: 4, tr: 'İki yaprağı aynı anda çatalla al', en: 'Fork up both leaves at once', pts: 30, tools: ['fork', 'combo', 'rodramp'], at: [P(124, 1013, 135)], dur: 1.3, lat: 18, ang: 9 },
  m04a: { m: 4, tr: 'Sol yaprağı al', en: 'Take the left leaf', pts: 10, tools: ['fork', 'hook'], at: [P(99, 976, 135)], dur: 1.3, lat: 18, ang: 9 },
  m04b: { m: 4, tr: 'Orta yaprağı al', en: 'Take the middle leaf', pts: 10, tools: ['fork', 'hook'], at: [P(114, 1023, 135)], dur: 1.3, lat: 18, ang: 9 },
  m04c: { m: 4, tr: 'Sağ yaprağı al', en: 'Take the right leaf', pts: 10, tools: ['fork', 'hook'], at: [P(163, 1040, 135)], dur: 1.3, lat: 18, ang: 9 },
  m05: { m: 5, tr: 'Kökü uzat', en: 'Extend the root', pts: 20, tools: PUSH, at: [P(406, 1044, 90)], dur: 1.2, lat: 18, ang: 8, partial: true },
  m06: { m: 6, tr: 'Karıncayı yuvaya it', en: 'Push the ant to the nest', pts: 40, tools: PUSH, at: [P(1436, 973, 45)], dur: 0.3, shove: 68, lat: 22, ang: 9, units: 4 },
  m07: { m: 7, tr: 'Miselyumu uzat', en: 'Extend the mycelium', pts: 20, tools: PUSH, at: [P(1596, 986, 90)], dur: 0.3, shove: 21, lat: 26, ang: 10 },
  m08: { m: 8, tr: 'Sarmaşığı mata indir', en: 'Drop the vine to the mat', pts: 30, tools: HOOK.concat(LIFT), at: [P(622, 1012, 90)], dur: 1.6, lat: 20, ang: 9 },
  m09a: { m: 9, tr: 'Platformu yükselt', en: 'Raise the platform', pts: 10, tools: LIFT, at: [P(573, 1012, 90)], dur: 1.6, lat: 30, ang: 9 },
  /* Three parts in one: the lift goes under the platform; the rising platform bends the left branch, whose seed drops into the frame
     left of the lift; then the separate stick on the right rises and tips the vine off the tree. Scored as M09 platform, M09 seed and M08 vine. */
  m09x: { m: 9, also: 8, tr: 'Lift: platformu kaldır (kamera kapanı da düşer), tohumu çerçeveye al, sarmaşığı indir', en: 'Lift: raise the platform (the camera trap drops too), catch the seed, drop the vine', pts: 60, tools: ['combo', 'rodramp'], at: [P(573, 1012, 90)], dur: 0, lat: 18, ang: 8, combo: true },
  m09b: { m: 9, tr: 'Kamera kapanını kur', en: 'Deploy the camera trap', pts: 10, tools: PUSH, at: [P(534, 1012, 90)], dur: 1, lat: 18, ang: 9 },
  m09c: { m: 9, tr: 'Ağaçtan tohumu al', en: 'Take the tree seed', pts: 10, tools: HOOK, at: [P(512, 1012, 90)], dur: 1.2, lat: 17, ang: 8, seed: 1 },
  m11: { m: 11, tr: 'Kök kapağını indir', en: 'Lower the root cover', pts: 20, tools: PUSH, at: [P(1444, 551, 135)], dur: 1.1, lat: 32, ang: 12 },
  m11s: { m: 11, tr: 'M11 tohumunu al', en: 'Take the M11 seed', pts: 0, tools: ['dipper', 'hook'], at: [P(1360, 598, 0), P(1378, 551, 45), P(1341, 503, 90), P(1335, 508, 145)], dur: 1.2, lat: 18, ang: 9, seed: 1 },
  m12a: { m: 12, tr: 'Yerdeki bastonu kaldırıp ağaca daya', en: 'Raise the cane against the tree', pts: 20, tools: LIFT, at: [P(1928, 850, 0), P(1950, 895, 270)], dur: 1.5, lat: 22, ang: 9 },
  /* The ring fork slides into the hole from the blue home side, lifts the ring, backs up over the post and lays it down flat.
     With a hook the robot turns on the spot from the ring to the post instead. */
  m12b: { m: 12, tr: 'Kırmızı halkayı alıp direğe geçir', en: 'Take the red ring and loop it over the post', pts: 10, tools: ['ringfork', 'hook'], at: [P(1940, 726, 90)], dur: 0.2, lat: 16, ang: 8, loop: { from: [1936, 700], to: [1937, 546] } },
  /* Ring fork on the right and shovel in the middle, both in front: one straight drive reaches the ring and the seed together. */
  m12x: { m: 12, tr: 'Halkayı direğe koy, tohumu küreğe al', en: 'Lay the ring on the post, scoop up the seed', pts: 10, tools: ['ringscoop'], at: [P(1940, 726, 90)], dur: 0.2, lat: 16, ang: 8, loop: { from: [1936, 700], to: [1937, 546] } },
  m12s: { m: 12, tr: 'Ağacın solundaki tohumu al', en: 'Take the seed left of the tree', pts: 0, tools: ['shovel', 'hook'], at: [P(1862, 748, 0), P(1858, 742, 45)], dur: 1.2, lat: 18, ang: 9, seed: 1 },
  /* One pass with the sickle (front left, with a bumper) and the long stick (front right). side: tool offset to the left of the robot's centre, long: how much further it reaches. */
  /* Run 2, right motor: angle of the right stick in radians, 0 = its tip on the mat. The middle stick sits on the other end of the same gear and turns the opposite way: at MIDMAT it lies on the mat. */
  m12k: { m: 12, as: 'm12a', tr: 'Ortadaki çubuğu yere indir, dalın altına gir, dalı kaldırıp ağaca daya', en: 'Lower the middle stick to the mat, slide it under the branch and lift the branch against the tree', pts: 20, tools: ['sicklestick'], at: [P(1938, 841, 10)], lat: 22, ang: 9, strike: { side: 0, long: 73, run: 80, shove: 18, arm: MIDMAT, lift: 1.55 } },
  m06k: { m: 6, also: 7, as: 'm06', tr: 'Karıncayı yuvaya it; çubuk kırmızı ile zincirin arasına girip 7’yi kaldırsın', en: 'Push the ant home; the stick goes between the red bar and the chain and lifts M07 over', pts: 60, tools: ['sicklestick'], at: [P(1436, 973, 45)], lat: 22, ang: 9, strike: { side: 35, long: 0, run: 80, shove: 68, back: 45, second: 'm07', after: 30, arm: .215, lift: .69 } },
  m11r: { m: 11, as: 'm11s', tr: 'Sağ kol yukarıda, sol kürekle M11 tohumunu al', en: 'Right arm up, take the M11 seed with the shovel at the left', pts: 0, tools: ['ringscoop'], at: [P(1356.6, 487.4, 135)], dur: .1, lat: 16, ang: 8, dig: 1 },
  m11k: { m: 11, as: 'm11', tr: 'Dönüşte kırmızı uca çarp, kapağı devir', en: 'Clip the red end on the way home and tip the cover', pts: 20, tools: ['sicklestick'], at: [P(1488, 604, -49)], lat: 20, ang: 9, strike: { side: -74, long: 100, run: 25, shove: 270, arm: .394 } },
  m13: { m: 13, tr: 'Kilit türü teslim et', en: 'Deliver the keystone species', pts: 30, tools: ['sickle', 'sicklestick', 'drop'], dock: 1, ends: 1, dur: 1.8, lat: 24, ang: 9 },
  /* Seeds that are only dropped usually stay on the swinging bars (5 each); shaking the station or prying the bars apart lets them fall to the mat (5 more each). */
  m14: { m: 14, tr: 'Tohumları üstten bırak (çubukların üstünde kalır)', en: 'Drop the seeds in (they stay on the bars)', pts: 20, tools: DROP, dock: 1, dur: 1.6, lat: 26, ang: 10, units: 4 },
  m14s: { m: 14, tr: 'Düzeneği salla, tohumlar mata düşsün', en: 'Shake the station so the seeds fall to the mat', pts: 20, tools: PUSH, dock: 1, dur: 1.4, lat: 26, ang: 10 },
  m14t: { m: 14, tr: 'Tohumları içine dök, mata düşür', en: 'Tip the seeds in, down to the mat', pts: 40, tools: ['tipper', 'chute', 'rootchute'], dock: 1, ends: 1, out: -26, endOut: -50, dur: 0.05, lat: 20, ang: 9, units: 4, seeder: 2 },
  m14x: { m: 14, tr: 'Tohumları bırak, çatalla çubukların arasını aç', en: 'Drop the seeds, then pry the bars apart with the fork', pts: 40, tools: ['seeder'], dock: 1, ends: 1, out: -26, endOut: -50, dur: 0.05, lat: 20, ang: 9, units: 4, seeder: 1 },
  /* M15 seen from above in the city dock: skylight sticks out to the west, both red handles are on the east side.
     Canopy: lift until the L piece under it stands up, then let go. Skylight: hook it over the roof and pull it in, or push it from the west.
     Hatch: pull the red end down through a 90 degree arc until it touches the mat. sideOnly: 0 = west face, 1 = east face. */
  m15a: { m: 15, tr: 'Siyah çatıyı kaldır, L ile kilitlensin', en: 'Lift the canopy until the L piece locks it', pts: 10, tools: ['lift', 'roof'], dock: 1, off: -36, sideOnly: 1, arm: 1, dur: 1.4, lat: 17, ang: 9 },
  m15x: { m: 15, tr: 'Girerken sarı eğik parça çatıyı kaldırsın; sonra kanca çerçeveyi, kırmızı çubuk alttaki ucu çeksin', en: 'Going in, the slanted yellow beam lifts the canopy; coming back, the hook pulls the skylight and the red stick the lower red end', pts: 30, tools: ['roof'], dock: 1, off: 10, out: -84, sideOnly: 1, dur: 0.05, lat: 14, ang: 8, trio: 38, in: 40 },
  m15h: { m: 15, as: 'm15b', tr: 'Kırmızı çerçeveyi üstten kancayla içeri çek', en: 'Hook the red skylight over the roof and pull it in', pts: 10, tools: ['roof', 'hook'], dock: 1, off: 24, out: -78, sideOnly: 1, dur: 0.5, lat: 14, ang: 8, pull: 38 },
  m15b: { m: 15, tr: 'Kırmızı çerçeveyi dışarıdan it', en: 'Push the red skylight in from outside', pts: 10, tools: PUSH, dock: 1, off: 24, out: 38, sideOnly: 0, dur: 0.3, shove: 38, lat: 17, ang: 9 },
  m15c: { m: 15, tr: 'Alttaki kırmızı ucu aşağı çek, kapak yere değsin', en: 'Pull the lower red end down to the mat', pts: 10, tools: ['roof', 'hook'], dock: 1, off: -36, sideOnly: 1, arm: -1, dur: 1, lat: 17, ang: 9 } };
const NAMES = { 0: 'Equipment inspection', 1: 'Drone Survey', 2: 'Exploding Seeds', 3: 'Flip the Rock', 4: 'Lucky Leaves', 5: 'Reaching Roots', 6: 'Leafcutter Frenzy', 7: 'Humongous Fungus', 8: 'Tangled', 9: 'Research Platform', 10: 'Fragile Microhabitats', 11: 'Window to the Past', 12: 'Forest Elder', 13: 'Keystone Species', 14: 'Seeds of Renewal', 15: 'Biocentric Architecture', 16: 'Precision tokens' };
const MAX = { 0: 20, 1: 30, 2: 30, 3: 30, 4: 30, 5: 20, 6: 40, 7: 40, 8: 30, 9: 30, 10: 20, 11: 20, 12: 30, 13: 30, 14: 40, 15: 40, 16: 50 };
/* Missions printed with the "no equipment" symbol. */
const NOEQ = [1, 4, 5, 7, 9, 10, 12, 15];

const norm = a => { a = (a + 180) % 360; if (a < 0) a += 360; return a - 180; };
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
function rng(seed) {
  let s = seed >>> 0;
  const u = () => { s = (s + 0x6D2B79F5) | 0; let t = Math.imul(s ^ (s >>> 15), 1 | s); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  return { u, n: () => Math.sqrt(-2 * Math.log(1 - u())) * Math.cos(6.283185307 * u()) };
}
const corners = b => { const c = Math.cos(b.r * D), s = Math.sin(b.r * D); return [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([i, j]) => { const u = i * b.w / 2, v = j * b.h / 2; return [b.x + u * c - v * s, b.y + u * s + v * c]; }); };
function overlap(A, B) {
  for (const Q of [A, B]) for (let i = 0; i < 2; i++) {
    const nx = Q[i + 1][1] - Q[i][1], ny = Q[i][0] - Q[i + 1][0];
    let a0 = 1e9, a1 = -1e9, b0 = 1e9, b1 = -1e9;
    for (const p of A) { const d = p[0] * nx + p[1] * ny; if (d < a0) a0 = d; if (d > a1) a1 = d; }
    for (const p of B) { const d = p[0] * nx + p[1] * ny; if (d < b0) b0 = d; if (d > b1) b1 = d; }
    if (a1 <= b0 || b1 <= a0) return false;
  }
  return true;
}
/* Robot outline; the pose is the midpoint between the drive wheels. ext lengthens it front/back. */
const outline = (r, p, f = 0, b = 0) => {
  const c = Math.cos(p.h * D), s = Math.sin(p.h * D), x0 = -r.axle - b, x1 = r.len - r.axle + f, w = r.wid / 2;
  return [[x0, -w], [x1, -w], [x1, w], [x0, w]].map(([u, v]) => [p.x + u * c - v * s, p.y + u * s + v * c]);
};
const inLaunch = (q, side) => Math.hypot(q[0] - (side === 'L' ? 0 : 2000), q[1]) <= LAUNCH_R + 1 && (side === 'L' ? q[0] >= -1 : q[0] <= 2001) && q[1] >= -1;
const inHome = (q, side) => (side === 'L' ? q[0] <= 0 : q[0] >= 2000) || inLaunch(q, side);
/* The two long arms of the team's M12 tool: shovel and fork corners, mm from the wheel axle (forward, left). They have to be inside the launch area too. */
const armsIn = (r, q) => q.front !== 'ringscoop' || [[329, 58], [307, 89], [307, 27], [241, 97], [273, -30], [273, -70]].every(([u, v]) => { const c = Math.cos(q.start.h * D), s = Math.sin(q.start.h * D), f = u + r.len - r.axle - 48 + q.reach - 100; return inLaunch([q.start.x + f * c - v * s, q.start.y + f * s + v * c], q.side); });
const dockOf = (plan, m) => Object.keys(plan.match.docks).find(k => plan.match.docks[k] === m);
function targets(plan, id) {
  const a = ACTS[id]; if (!a.dock) return a.at;
  const d = DOCKS[dockOf(plan, a.m)], c = Math.cos(d.r * D), s = Math.sin(d.r * D), o = a.off || 0;
  const e = d.w / 2 + (a.out || 0), long = (a.sideOnly == null ? [-1, 1] : [[-1, 1][a.sideOnly]]).map(k => ({ x: d.x + k * e * c - o * s, y: d.y + k * e * s + o * c, h: norm(d.r + (k < 0 ? 0 : 180)) }));
  return a.ends ? long.concat([-1, 1].map(k => ({ x: d.x - k * (68 + (a.endOut || 0)) * s, y: d.y + k * (68 + (a.endOut || 0)) * c, h: norm(d.r - k * 90) }))) : long; // M13 can also be reached over its short ends
}
const solidsOf = plan => SOLIDS.concat(Object.keys(DOCKS).map(k => Object.assign({ id: 'm' + plan.match.docks[k] }, DOCKS[k]))).map(s => Object.assign({ poly: corners(s.foot || s) }, s));

const freshState = () => ({ m02: 0, m06: 0, leaves: 0, kat: false, m05: 0, m14: 0, m14m: 0, snail: true, spider: true });
/* Official scoresheet arithmetic. */
function score(s, match, bio, tokens, blocked) {
  const p = {}, no = blocked || [];
  p[0] = match.inspection ? 20 : 0;
  p[1] = s.m01a ? 20 + (s.m01b ? 10 : 0) : 0;
  p[2] = 10 * clamp(s.m02, 0, 3);
  p[3] = s.m03a ? 20 + (s.m03b ? 10 : 0) : 0;
  p[4] = s.kat ? 0 : s.leaves >= 2 ? 30 : s.leaves === 1 ? 10 : 0;
  p[5] = [0, 10, 20][s.m05];
  p[6] = 10 * clamp(s.m06, 0, 4);
  p[7] = s.m07 ? 20 + (match.oppRoot ? 10 : 0) + (match.oppMyc && s.m05 === 2 ? 10 : 0) : 0;
  p[8] = s.m08 ? 30 : 0;
  p[9] = 10 * (!!s.m09a + !!s.m09b + !!s.m09c);
  p[10] = 10 * (!!s.snail + !!s.spider);
  p[11] = s.m11 ? 20 : 0;
  p[12] = (s.m12a ? 20 : 0) + (s.m12b ? 10 : 0);
  p[13] = s.m13 ? 30 : 0;
  p[14] = 5 * clamp(s.m14, 0, 4) + 5 * Math.min(s.m14, s.m14m);
  p[15] = 10 * (!!s.m15a + !!s.m15b + !!s.m15c) + ({ mine: s.m15a, city: s.m15b, farm: s.m15c }[bio] ? 10 : 0);
  p[16] = TOKENS[clamp(tokens, 0, 6)];
  for (const m of no) p[m] = 0;
  return { parts: p, total: Object.values(p).reduce((a, b) => a + b, 0) };
}

function simulate(plan, opt) {
  opt = opt || {};
  const noise = !!opt.noise, R = rng(opt.seed || 1), G = noise ? R.n : () => 0, r = plan.robot, DT = 0.02;
  const solids = solidsOf(plan), st = freshState(), frames = [], ev = [], runs = [], acts = [], prims = [], fx = [];
  let t = 0, tokens = 6, over = false, tool = 0, tool2 = 0, mnt = 1, runI = 0, tick = 0, bumpAt = -9, lostAt = null;
  const home = { L: 0, R: 0 }, leafHome = { L: 0, R: 0 }; let cargo = 0, floor = 0, dug = false, boxed = 0, leafOn = [], picks = null, known = null, key = false, side = null, anywhere = true, rise = null;
  const kat = noise ? Math.floor(R.u() * 3) : (plan.match.kat | 0);
  /* Red scan marker of M01: it travels with the tool while the robot pushes it. */
  const red = solids.find(q => q.id === 'm01r'); let grip = null, zero = 0, yaw0 = 0; const rezero = () => { zero = t; yaw0 = gErr; }; // the program resets the gyro at a launch, at a wall and on a line: drift counts from there, and the heading error of that moment stays
  const ring = [1944, 717, 0, 0]; let hold = null; // M12 ring: x, y, lift, flat
  const follow = () => { if (hold) { const a = (tr.h + (hold.sg < 0 ? 180 : 0)) * D; ring[0] = tr.x + Math.cos(a) * hold.ext + hold.dx; ring[1] = tr.y + Math.sin(a) * hold.ext + hold.dy; } if (!grip) return; const a = (tr.h + (grip.sg < 0 ? 180 : 0)) * D, k = grip.ext + 24; red.x = tr.x + Math.cos(a) * k + Math.sin(a) * grip.off; red.y = tr.y + Math.sin(a) * k - Math.cos(a) * grip.off; red.r = norm(a / D); red.poly = corners(red); };
  let tr = { x: 0, y: 0, h: 0 }, be = { x: 0, y: 0, h: 0 }, gErr = 0, drift = 0, scale = 0, stepI = -1, parked = true;
  const log = (type, d) => ev.push(Object.assign({ t, type, run: runI, step: stepI }, opt.frames ? { sc: score(st, plan.match, dockOf(plan, 15), tokens) } : null, d));
  const frame = f => { if (rise) tool = rise(); follow(); if (opt.frames && (f || tick % 3 === 0)) frames.push({ t, x: tr.x, y: tr.y, h: tr.h, bx: be.x, by: be.y, tool, tool2, mnt, run: runI, step: stepI, parked, cargo, boxed, key, rs, dug, store: [home.L - (side === 'L' ? floor : 0), home.R - (side === 'R' ? floor : 0)], leaf: leafOn.slice(), leaves: [leafHome.L, leafHome.R], red: [red.x, red.y, red.r], ring: ring.slice() }); tick++; };
  let rs = 1, rg = 1, rv = 2.6; // long stick of run 2: angle, goal, speed; it moves while the robot drives
  const arm2 = (a, v) => { if (Math.abs(a - rg) > .01) prims.push({ run: runI, k: 'arm', a: plan.runs[runI].front === 'combo' ? a * Math.PI / 2 : plan.runs[runI].front === 'rodramp' ? a * Math.PI / 2 : a, left: plan.runs[runI].front === 'dipper' ? 1 : plan.runs[runI].front === 'combo' || plan.runs[runI].front === 'rodramp' ? 2 : 0 }); rg = a; rv = v || 2.6; };
  const adv = dt => { rs += clamp(rg - rs, -rv * dt, rv * dt); t += dt; if (t >= MATCH) { t = MATCH; over = true; } };
  const pause = d => { const e = t + d; while (t < e - 1e-9 && !over) { adv(Math.min(DT, e - t)); frame(); } };
  /* Contact check at a pose: null, 'wall' or a solid. Fragile habitats fall instead of blocking. */
  const hit = p => {
    const o = outline(r, p), c = Math.cos(p.h * D), n = Math.sin(p.h * D);
    const stick = plan.runs[runI] && plan.runs[runI].front === 'combo' && !parked ? [[-60, 50], [70, 50], [70, 63], [-60, 63]].map(([u, w]) => [u + r.len - r.axle, w]).map(([u, w]) => [p.x + u * c + w * n, p.y + u * n - w * c]) : null; // outer stick, right of the robot
    for (const q of o) if (q[0] < TABLE.x0 || q[0] > TABLE.x1 || q[1] < TABLE.y0 || q[1] > TABLE.y1) return 'wall';
    for (const s of solids) {
      if (Math.abs(s.x - p.x) > 420 || Math.abs(s.y - p.y) > 420) continue;
      if (s.frag && !st[s.frag]) continue;
      if (overlap(o, s.poly) || (s.frag && stick && overlap(stick, s.poly))) { if (s.frag) { st[s.frag] = false; fx.push({ t, id: s.frag }); log('fragile', { what: s.frag }); continue; } return s; }
    }
    return null;
  };
  const bump = (h, quiet) => { if (!quiet && t - bumpAt > 1) log('bump', { what: h === 'wall' ? 'wall' : h.id, x: tr.x, y: tr.y }); bumpAt = t; };
  function turnTo(h, v) {
    const d = norm(h - be.h); if (Math.abs(d) < 0.3) return;
    prims.push({ run: runI, k: 'turn', d, h: norm(h) });
    const wm = r.turn * (v || 100) / 100, al = wm * 4, goal = norm(h);
    const err = r.gyro ? yaw0 + drift * (t - zero) / 60 + G() * r.sTurn : gErr + G() * (r.sTurn + 0.035 * Math.abs(d));
    const dTrue = norm(goal + err - tr.h) + (Math.abs(norm(goal + err - tr.h) - d) > 180 ? Math.sign(d) * 360 : 0);
    let done = 0, w = 0; const L = Math.abs(d);
    while (done < L - 1e-6 && !over) {
      w = Math.min(wm, w + al * DT, Math.sqrt(2 * al * (L - done)) + 2); const s = Math.min(w * DT, L - done); done += s;
      const q = { x: tr.x, y: tr.y, h: tr.h + dTrue * s / L }, c = hit(q);
      if (c) bump(c); else tr = q;
      be.h = norm(be.h + Math.sign(d) * s); adv(DT); frame();
    }
    if (!over) { be.h = goal; gErr = norm(tr.h - be.h); }
  }
  /* Straight move. mode: '', 'line' (stop at a black line) or 'wall' (push until square). Returns how it ended. */
  function drive(d, v, mode, quiet, each) {
    if (Math.abs(d) < 1) return '';
    const sg = Math.sign(d), L = Math.abs(d), vm = r.speed * clamp(v || 70, 5, 100) / 100, ac = r.accel;
    const k = (1 + scale + G() * r.sDist / 200), wob = G() * 0.006;
    prims.push({ run: runI, k: mode || 'drive', d, v: v || 70 });
    let done = 0, sp = 0;
    while (done < L - 1e-6 && !over) {
      sp = Math.min(vm, sp + ac * DT, Math.sqrt(2 * ac * (L - done)) + 4); const s = Math.min(sp * DT, L - done); done += s;
      const c = Math.cos(tr.h * D), sn = Math.sin(tr.h * D), a = sg * s * k, q = { x: tr.x + a * c - s * wob * sn, y: tr.y + a * sn + s * wob * c, h: tr.h };
      const was = tr, h = hit(q);
      if (h) {
        if (mode === 'wall' && h === 'wall') {
          adv(0.4); frame(); square(sg); prims[prims.length - 1].real = sg * done; return 'wall';
        }
        bump(h, quiet); if (quiet) { be.x += sg * s * Math.cos(be.h * D); be.y += sg * s * Math.sin(be.h * D); adv(DT); frame(); if (L - done > 40) done = L - 40; continue; }
      } else tr = q;
      be.x += sg * s * Math.cos(be.h * D); be.y += sg * s * Math.sin(be.h * D);
      if (each) each(done); adv(DT); frame();
      if (mode === 'line' && !h) {
        const f = p => [p.x + r.sensor * Math.cos(p.h * D), p.y + r.sensor * Math.sin(p.h * D)], A = f(was), B = f(tr);
        for (const l of LINES) if (cross(A, B, l[0], l[1])) {
          const b0 = f(be), u = [Math.cos(be.h * D), Math.sin(be.h * D)], w = meet(b0, u, l[0], l[1]);
          if (w !== null && Math.abs(w) < 150) { be.x += u[0] * w; be.y += u[1] * w; }
          prims[prims.length - 1].real = sg * done; log('line'); pause(0.15); return 'line';
        }
      }
    }
    if (mode && !over) log(mode === 'line' ? 'noline' : 'nowall');
    return '';
  }
  function square(sg) {
    const a = norm(Math.round((tr.h + (sg < 0 ? 180 : 0)) / 90) * 90), h = norm(a + (sg < 0 ? 180 : 0));
    if (Math.abs(norm(tr.h - h)) > 25) { log('bump', { what: 'wall', x: tr.x, y: tr.y }); return; }
    tr = { x: tr.x, y: tr.y, h: h + G() * 0.25 }; be.h = h; gErr = norm(tr.h - h); rezero();
    const o = outline(r, tr), xs = o.map(q => q[0]), ys = o.map(q => q[1]);
    if (a === 0) { tr.x += TABLE.x1 - Math.max(...xs) - .1; be.x = tr.x; } else if (Math.abs(a) === 180) { tr.x += TABLE.x0 - Math.min(...xs) + .1; be.x = tr.x; }
    else if (a === 90) { tr.y += TABLE.y1 - Math.max(...ys) - .1; be.y = tr.y; } else { tr.y += TABLE.y0 - Math.min(...ys) + .1; be.y = tr.y; }
    log('square');
  }
  function go(x, y, rev, v) {
    const dx = x - be.x, dy = y - be.y, L = Math.hypot(dx, dy); if (L < 3) return;
    const a = Math.atan2(dy, dx) / D, back = rev === 'b' || (rev !== 'f' && Math.abs(norm(a - be.h)) > 100);
    turnTo(back ? a + 180 : a); drive(back ? -L : L, v);
  }
  /* Look under the three leaves of M04 with the sensor on the probe; the answer is remembered for the run that takes the leaves. */
  function scan() {
    const X = 262, Y = 874; go(X, Y, 'f', 80); if (over) return; fx.push({ t, id: 'see' }); let hit3 = null;
    [[80, 976], [100, 1037], [163, 1059]].forEach(([x, y], n) => { if (over) return; turnTo(Math.atan2(y - be.y, x - be.x) / D); pause(0.35); const wrong = noise && R.u() < 0.03, k = (n === kat) !== wrong; log('look', { n, kat: k }); if (k) hit3 = n; });
    known = hit3 == null ? kat : hit3;
  }
  /* Follow the lower edge of a horizontal black line, forwards or backwards, up to mat position x. Steering on the line removes sideways and heading errors. */
  function track(x, v) {
    const l = LINES.filter(q => q[0][1] === q[1][1]).sort((a, b) => Math.abs(a[0][1] - be.y) + Math.abs(a[0][0] - be.x) - Math.abs(b[0][1] - be.y) - Math.abs(b[0][0] - be.x))[0], y = l[0][1] - 11, h = Math.abs(be.h) < 90 ? 0 : 180; let seen = false;
    turnTo(h); const sg = (x - be.x) * (h ? -1 : 1), wob = [G() * 1.5, G() * 0.4]; prims.push({ run: runI, k: 'note', x });
    drive(sg, v, '', false, () => { if (Math.abs(tr.y - y) > 40) return; seen = true; const q = { x: tr.x, y: tr.y + clamp(y + wob[0] - tr.y, -1.2, 1.2), h: tr.h + clamp(norm(h + wob[1] - tr.h), -0.5, 0.5) }; if (!hit(q)) tr = q; });
    if (over) return; if (!seen) return log('noline'); be.y = y; be.h = h; gErr = norm(tr.h - h); rezero(); log('track');
  }
  /* Hit a model without stopping: run up, touch, and carry on for shove mm. */
  function strike(s, run, a, rec) {
    const o = a.strike, g = a.at[0], h = g.h, ext = run.reach + r.len - r.axle + o.long, ux = Math.cos(h * D), uy = Math.sin(h * D), cx = g.x - ux * ext + uy * o.side, cy = g.y - uy * ext - ux * o.side, v = s.v || 40;
    const al = (be.x - cx) * ux + (be.y - cy) * uy, la = Math.abs(-(be.x - cx) * uy + (be.y - cy) * ux); if (!(la < 12 && al < -8 && al > -200)) go(cx - ux * o.run, cy - uy * o.run, '', s.tv || 75);
    if (opt.dbg) console.log(s.a, al, la, 'side', (be.x - cx) * uy - (be.y - cy) * ux); arm2(o.arm); turnTo(h); // the stick moves while the robot turns to the model
    if (Math.abs(rg - rs) > .3) pause(Math.abs(rg - rs) / rv); prims.push({ run: runI, k: 'act', a: s.a, mount: 'f', v, pushed: true }); if (over) { rec.why = 'time'; return; }
    const run0 = Math.max(0, (cx - be.x) * ux + (cy - be.y) * uy), luck = id => !noise || R.u() < (plan.rel && plan.rel[id] != null ? plan.rel[id] : 0.9), mine = [];
    const touch = (id, q, at, far) => {
      const A = ACTS[id] || a, side = id === s.a ? o.side : -74, e = id === s.a ? ext - (o.lift && !o.second ? o.shove : 0) : ext + 85 - (o.shove - o.after), c = Math.cos(tr.h * D), n = Math.sin(tr.h * D), dx = tr.x + c * e - n * side - at.x, dy = tr.y + n * e + c * side - at.y;
      q.lat = Math.abs(-dx * uy + dy * ux); q.ang = Math.abs(norm(tr.h - h)); q.along = dx * ux + dy * uy; q.t = t; const near = q.lat <= a.lat && q.ang <= a.ang && Math.abs(q.along) < 45;
      if (near) apply(A.as || id, A, q, v, () => luck(A.as || id)); else q.why = 'aim'; if (near && !q.ok && !q.why) q.why = 'mech';
      if (q.ok || q.why === 'fast') { const f = fx[fx.length - 1]; f.at = [tr.x, tr.y]; f.d = 1e9; if (id === 'm06k') f.mm = 68; else f.mm = 1; if (far) { f.up = true; f.lead = .25; } else if (o.lift && !o.second) f.lead = .25; mine.push([q, f, A.as || id]); }
      log(q.ok ? 'ok' : 'miss', { a: id, why: q.why, pts: q.pts || 0 });
    };
    let one = false, two = !o.second; const q2 = two ? null : { id: o.second, run: runI, step: stepI, ok: false, t }; if (q2) acts.push(q2);
    drive(run0 + o.shove, v, '', true, d => { if (!one && (o.second || !o.lift) && d >= run0) { one = true; touch(s.a, rec, g); } });
    if (o.lift && !over) { arm2(o.lift, o.second ? 1.1 : 1.7); pause(.25); if (over) { rec.why = rec.why || (one ? undefined : 'time'); } else if (o.second) { two = true; touch(o.second, q2, { x: 1594.7, y: 976.3 }, true); pause(.1); } else { one = true; touch(s.a, rec, g); pause(.15); } if (!o.second) drive(-45, 90, '', true); }
    for (const [q, f, id] of mine) if (over && f.mm > 1) { q.ok = false; q.pts = 0; q.why = 'time'; st[id] = id === 'm06' ? 0 : false; } else f.d = t - f.t;
    if (q2 && !two) q2.why = 'time'; if (o.back && !over) drive(-o.back, 60, '', true); if (!o.second) arm2(s.a === 'm11k' ? 1 : REST); // after the last hit the stick goes up, so it passes over the wall at home
  }
  function doAct(s, run) {
    const a = ACTS[s.a]; if (!a) return;
    const T = s.a === 'm05' && run.front === 'rootchute' ? [ROOT2] : s.a === 'm05' && (run.front === 'probe' || run.front === 'rootarm') ? [ROOT] : targets(plan, s.a), mount = a.tools.includes(run.front) ? 'f' : a.tools.includes(run.back) ? 'b' : null;
    const rec = { id: s.a, run: runI, step: stepI, ok: false, t, tool: mount === 'f' ? run.front : run.back }; acts.push(rec);
    if (mount) mnt = mount === 'f' ? 1 : -1;
    if (!mount) { log('notool', { a: s.a }); rec.why = 'tool'; return; }
    if (a.strike) return strike(s, run, a, rec);
    const fork = rec.tool === 'dipper' && s.a === 'm02'; if (fork) arm2(0, 1.6); // the long left fork rides upright and comes down on the way to M02
    const rig = rec.tool === 'rodramp'; /* the team's own tool for M4, M9 and M8 */ const elbow = (rec.tool === 'combo' || rig) && s.a === 'm04f'; // run 8: fork and cage share one root on the left stick, 90 degrees apart
    const under = rec.tool === 'rockscoop' && s.a === 'm02'; // its scoop box comes down in front of the plant, goes in under the middle seed and lifts it
    const both = rec.tool === 'rootchute'; // arm for M5 on the left, V and chute for M14 on the right; the V is shorter than the arm
    const roof = rec.tool === 'roof', arm = roof && a.arm, ext = run.reach - (both && a.seeder ? 31 : 0) + (mount === 'f' ? r.len - r.axle : r.axle) - (arm ? ROOF.short : 0) + (fork ? 65 : 0) + (elbow ? rig ? 60 : 104 : 0) + (rec.tool === 'ringscoop' ? 118 : 0) - (under ? run.reach - 70 : 0);
    let g = null, best = 1e9;
    T.forEach((q, i) => {
      if (s.from != null && s.from !== '' && +s.from !== i) return;
      const px = q.x - Math.cos(q.h * D) * (ext + 45), py = q.y - Math.sin(q.h * D) * (ext + 45);
      const c = Math.hypot(px - be.x, py - be.y); if (c < best) { best = c; g = q; }
    });
    g = g || T[0];
    const ell = rec.tool === 'ell' && mount === 'f' && (a.push || a.swing) ? ellPlan(ext) : rec.tool === 'mapstick' ? mapPlan(ext) : null; if (ell) g = { x: a.push ? g.x : ell.x + ext, y: ell.y || ELL.y, h: 0 };
    if (rig && a.combo) g = { x: 562, y: 1012, h: 76 }; /* at an angle, from the left */
    const slot = (rec.tool === 'stick' || rec.tool === 'rockscoop') && a.slot; if (slot) g = slot;
    const off = rec.tool === 'dipper' ? DIP[s.a] : rec.tool === 'rockscoop' ? RS[s.a] : elbow ? rig ? 64 : 96 : both ? (a.seeder ? -62 : 0) : a.dig ? 42 : SIDE[rec.tool]; if (off) g = { x: g.x + Math.sin(g.h * D) * off, y: g.y - Math.cos(g.h * D) * off, h: g.h };
    if (arm) g = { x: g.x + Math.sin(g.h * D) * ROOF.side, y: g.y - Math.cos(g.h * D) * ROOF.side, h: g.h };
    let turnBy = 0;
    if (a.loop && !backs(rec.tool)) { // stand where ring and post are equally far, so that one turn takes the ring from one to the other
      const [A, Q] = [a.loop.from, a.loop.to], half = Math.hypot(A[0] - Q[0], A[1] - Q[1]) / 2, d = Math.sqrt(Math.max(1, ext * ext - half * half)), nx = -(A[1] - Q[1]) / half / 2, ny = (A[0] - Q[0]) / half / 2, ox = (A[0] + Q[0]) / 2 + nx * d, oy = (A[1] + Q[1]) / 2 + ny * d, h = Math.atan2(A[1] - oy, A[0] - ox) / D;
      g = { x: A[0], y: A[1], h }; turnBy = norm(Math.atan2(Q[1] - oy, Q[0] - ox) / D - h);
    }
    const ux = Math.cos(g.h * D), uy = Math.sin(g.h * D), hd = mount === 'f' ? g.h : norm(g.h + 180), sg = mount === 'f' ? 1 : -1, v = s.v || 40;
    const cx = g.x - ux * ext, cy = g.y - uy * ext, al = (be.x - cx) * ux + (be.y - cy) * uy, la = Math.abs(-(be.x - cx) * uy + (be.y - cy) * ux);
    if (a.dig && !over) { shed(); const z = tool; move(.8, k => { tool = z + (.82 - z) * k; tool2 = Math.max(tool2, k); }); } // the fork goes up so that it passes over the model, the shovel rides below the seed
    if (!(la < 6 && al < 2 && al > -160 && (a.seeder || Math.abs(norm(be.h - hd)) < 3))) go(cx - ux * 45, cy - uy * 45, '', s.tv || 75);
    if (elbow) arm2(0, 1.1); if (rec.tool === 'sicklestick') arm2(MIDMAT); turnTo(hd); if ((fork || elbow) && Math.abs(rg - rs) > .02) pause(Math.abs(rg - rs) / rv);
    if (s.a === 'm04f' && s.skip != null) { if (!over) picks = [0, 1, 2].filter(i => i !== s.skip); } /* a guess: right one time in three */ else if (s.a === 'm04f' && known != null) picks = [0, 1, 2].filter(i => i !== known); else if (s.a === 'm04f' && !over) { picks = [0, 1, 2].filter(i => i !== kat); fx.push({ t, id: 'see' }); log('look', { n: kat, kat: true }); pause(0.6); } // close enough to see the katydid: leave that leaf alone
    if (under && !over) { const z = tool; move(z > .9 ? .2 : .6, k => { tool = z + (1 - z) * k; }); }
    drive(sg * Math.max(0, (cx - be.x) * ux + (cy - be.y) * uy), v, '', true);
    prims.push({ run: runI, k: 'act', a: s.a, mount, v, pushed: !!(a.push || a.swing || a.shove || slot) });
    if (a.look != null) fx.push({ t, id: 'look' + a.look });
    const lever = (rec.tool === 'rootarm' || both) && s.a === 'm05', dur = slot ? 0.2 : under || lever ? 0.1 : elbow ? 0.8 : rec.tool.startsWith('sickle') ? 0.8 : arm ? 0.15 : rec.tool === 'dipper' ? 0.05 : a.dur, e = t + dur; if (elbow) arm2(.13, .16); while (t < e && !over) { tool = a.dig ? tool : under || (both && a.seeder) ? 1 : lever || rec.tool === 'mapstick' || arm || a.trio || a.seeder || elbow || rec.tool === 'dipper' ? 0 : roof ? clamp(1.15 - (e - t) / dur, 0, 1) : clamp(['scoop', 'shovel', 'sickle', 'sicklestick'].includes(rec.tool) || rec.tool === 'fork' ? 1.15 - (e - t) / dur : 1 - Math.abs((e - t) / dur * 2 - 1), 0, 1); adv(DT); frame(); } if (!a.dig && !['scoop', 'shovel', 'sickle', 'sicklestick'].includes(rec.tool) && !(roof && !arm) && !under && !(both && a.seeder)) tool = 0;
    if (over) { rec.why = 'time'; return; }
    const tx = tr.x + sg * Math.cos(tr.h * D) * ext, ty = tr.y + sg * Math.sin(tr.h * D) * ext;
    const along = (tx - g.x) * ux + (ty - g.y) * uy, lat = Math.abs(-(tx - g.x) * uy + (ty - g.y) * ux), ang = Math.abs(norm(tr.h - hd));
    rec.lat = lat; rec.ang = ang; rec.along = along; rec.t = t;
    const near = lat <= (slot ? slot.lat : a.lat) && ang <= a.ang && along > -30 && along < 45, p = (plan.rel && plan.rel[s.a] != null) ? plan.rel[s.a] : 0.9;
    const luck = () => !noise || R.u() < p;
    if (a.loop) { const wasBack = backs(rec.tool); if (s.a === 'm12x') rec.id = 'm12b'; loop(a, rec, near, luck, { sg, ext, h: hd + turnBy, back: backs(rec.tool) }); if (!wasBack || !rec.ok) drive(-sg * 60, 60, '', true); return; }
    if (a.dig) return dig(a, rec, near, luck, sg);
    if (under) return boxing(a, rec, near, sg, v);
    if (a.trio) return trio(a, rec, near, sg, v);
    if (rec.tool === 'dipper') return dipping(s.a, a, rec, near, sg, v);
    if (a.seeder) return seeding(a, rec, near, sg, v);
    if (a.combo && rig) return ramp(rec, near, sg);
    if (a.combo) { combo(rec, near); drive(-sg * 130, 60, '', true); return; /* far enough back that the outer stick clears the snail (M10) in the turn home */ }
    rec.from = Math.max(T.indexOf(g), T.findIndex(q => Math.abs(norm(q.h - g.h)) < 1)); // g can be a shifted copy when the tool sits off centre
    if (near) apply(s.a, a, rec, v, luck);
    else { rec.why = 'aim'; if (a.partial && lat <= a.lat * 2 && ang <= a.ang * 1.6 && along > -45 && luck() && !st.m05) { st.m05 = 1; rec.pts = 10; fx.push({ t, id: 'm05', v: 1 }); } }
    if (near && !rec.ok && !rec.why) rec.why = 'mech';
    if (near && !over && a.push && rec.ok) {
      grip = { sg, ext, off: clamp(tr.y - red.y, -80, 80) }; drive(ell ? ell.x - be.x : sg * a.push, v); follow(); grip = null;
      if (Math.hypot(red.x - 1152, red.y - 55) > 520) { st.m01a = false; rec.ok = false; rec.pts = 0; rec.why = 'time'; }
    }
    if (near && !over && a.swing && rec.ok) swing(a, rec, { sg, ext, v, ell });
    if (near && !over && a.pull && rec.ok) { // the hook drags the part along while the robot backs away
      const f = fx[fx.length - 1]; f.at = [tr.x, tr.y]; f.mm = a.pull; f.d = 1e9; drive(-sg * a.pull, v, '', true);
      if (over) { rec.ok = false; rec.pts = 0; rec.why = 'time'; st[a.as || s.a] = false; } else f.d = t - f.t;
    }
    if (arm && !over) { move(0.5, k => { tool2 = arm * k; }); move(0.3, k => { tool2 = arm * (1 - k); }); }
    if (lever && both) { if (!over) move(.9, k => { tool = k; }); if (!over) drive(-sg * 40, 45, '', true); log(rec.ok ? 'ok' : 'miss', { a: s.a, why: rec.why, pts: rec.pts || 0 }); return; } // the arm swings right up with the root and stays up for the rest of the run
    if (lever && !over) { const t0 = t; rise = () => clamp((t - t0) / .55, 0, 1); drive(-sg * 95, 45, '', true); rise = null; if (!over) move(.4, k => { tool = 1 - k; }); } // the arm goes up while the robot backs away, so its tip slides out from under the root
    if (roof && !arm && !over) move(0.3, k => { tool = 1 - k; });
    if (near && !over && a.shove && (rec.ok || rec.why === 'fast')) { // keep pushing until the ant touches the nest, or the red bar is down
      const f = fx[fx.length - 1]; f.at = [tr.x, tr.y]; f.mm = a.shove; f.d = 1e9; drive(sg * a.shove, v, '', true);
      if (over) { rec.ok = false; rec.pts = 0; rec.why = 'time'; st[s.a] = s.a === 'm06' ? 0 : false; } else f.d = t - f.t;
    }
    if (slot && !over) drive(sg * slot.deep, v, '', true);
    if (over && !rec.ok) return;
    log(rec.ok ? 'ok' : 'miss', { a: s.a, why: rec.why, pts: rec.pts || 0 });
    if (s.a === 'm09a' && rec.ok) trap(rec.run, rec.step, true);
    if (rec.tool.startsWith('sickle') && rec.ok && !over) { move(0.5, k => { tool2 = k; }); pause(0.2); } // press the platform down with the arm still inside
    if (['scoop', 'shovel', 'sickle', 'sicklestick'].includes(rec.tool)) { const z = t + 0.4; while (t < z && !over) { tool = clamp((z - t) / 0.4, 0, 1); tool2 = Math.min(tool2, tool); adv(DT); frame(); } tool = 0; } // lower the scoop with the seed in it
    const nx = run.steps[stepI + 1]; if (a.push && rec.ok && nx && nx.t === 'do' && nx.a === 'm01b') return; // keep hold of the marker
    if (ell && a.swing) { if (ell.via) { drive(-ell.d, 60, '', true); turnTo(ell.via.a, 60); drive(-ell.via.f, 60, '', true); } return turnTo(0, 60); } // swing the arm clear, ready to back out
    if (a.look != null && rec.ok) log('look', { n: a.look, kat: a.look === kat });
    if (elbow && rig) { const t1 = t; rise = () => { tool2 = clamp((t - t1 - .3) / .8, 0, 1); return 0; }; } // the long arm comes down from the back on the way to the tree
    if (elbow) arm2(1, 1.1); // the fork stands up with the leaves while the robot backs away; that brings the cage level
    if (!(roof && !arm && rec.ok)) drive(-sg * ((roof ? 10 : 45) + (slot ? slot.deep : 0) + (rec.tool === 'fork' ? 85 : 0)), 60, '', true);
  }
  const move = (d, f) => { const e = t + d; while (t < e - 1e-9 && !over) { adv(Math.min(DT, e - t)); f(1 - Math.max(0, e - t) / d); frame(); } };
  function loop(a, rec, near, luck, o) {
    if (rec.tool === 'ringscoop' && !st.m12s) { const q = { id: 'm12s', run: rec.run, step: rec.step, ok: false, t, pts: 0 }; acts.push(q); if (!near) q.why = 'aim'; else if (noise && R.u() >= (plan.rel && plan.rel.m12s != null ? plan.rel.m12s : 0.9)) q.why = 'mech'; else { q.ok = st.m12s = true; fx.push({ t, id: 'm12s', v: true }); cargo++; } log(q.ok ? 'ok' : 'miss', { a: 'm12s', why: q.why, pts: 0 }); }
    const Q = a.loop.to, done = () => log(rec.ok ? 'ok' : 'miss', { a: rec.id, why: rec.why, pts: rec.pts || 0 });
    rec.why = st.m12b ? 'done' : !near ? 'aim' : luck() ? undefined : 'mech'; if (rec.why) return done();
    const ha = (tr.h + (o.sg < 0 ? 180 : 0)) * D, gx = ring[0] - tr.x - Math.cos(ha) * o.ext, gy = ring[1] - tr.y - Math.sin(ha) * o.ext;
    if (rec.tool === 'ringscoop') return hang(a, rec, o, ha, gx, gy, done);
    hold = Object.assign({ dx: gx, dy: gy }, o); move(0.8, k => { tool = k; ring[2] = k * (o.back ? 1.35 : 1); ring[3] = k; if (!o.back) { hold.dx = gx * (1 - k); hold.dy = gy * (1 - k); } }); const top = ring[2];
    if (!over) { if (o.back) drive(-o.sg * (717 - Q[1]), 45); else turnTo(o.h, 45); } follow(); hold = null; if (over) { rec.why = 'time'; return; }
    const x = ring[0], y = ring[1], hit = Math.hypot(x - Q[0], y - Q[1]) < 16;
    move(0.7, k => { tool = o.back ? 1 - 2 * k : 1 - k; ring[2] = top * (1 - k); if (hit) { ring[0] = x + (Q[0] - x) * k; ring[1] = y + (Q[1] - y) * k; } }); if (over) { rec.why = 'time'; return; }
    if (hit) { st.m12b = true; rec.ok = true; rec.pts = a.pts; } else rec.why = 'aim'; done();
    if (o.back) { drive(-o.sg * 75, 50, '', true); tool = 0; }
  }
  /* The team's own fork: the prongs go in through the ring and lift it by its far edge, so the prong tips show past that edge. The lower edge swings back
     towards the robot while the chain stays slack. Over the post the robot keeps backing: the prongs slip out, the ring drops over the post, then both arms go down to the mat. */
  function hang(a, rec, o, ha, gx, gy, done) {
    const Q = a.loop.to, set = s => { const f = .714 * s, p = f * Math.PI / 2, z = 89 + 20 * s - 37 * Math.cos(p); ring[3] = f; ring[2] = (z - 52 * (1 - f) - 6 * f) / 46; return 3 * s - 37 * Math.sin(p); };
    hold = Object.assign({ dx: gx, dy: gy }, o); let m = 0;
    move(0.9, k => { tool = k; m = set(clamp((k - .49) / .51, 0, 1)); hold.dx = gx + Math.cos(ha) * m; hold.dy = gy + Math.sin(ha) * m; }); if (over) { rec.why = 'time'; return; }
    drive(-o.sg * (717 + m - Q[1]), 45); follow(); hold = null; if (over) { rec.why = 'time'; return; }
    const x = ring[0], y = ring[1], up = ring[2], f0 = ring[3], hit = Math.hypot(x - Q[0], y - Q[1]) < 16; let told = false;
    const tell = () => { told = true; if (hit) { st.m12b = true; rec.ok = true; rec.pts = a.pts; } else rec.why = 'aim'; done(); };
    drive(-o.sg * 155, 50, '', true, d => {
      const s = clamp((d - 14) / 32, 0, 1), q = s * s; ring[2] = up * (1 - q); ring[3] = f0 + (1 - f0) * q; if (hit) { ring[0] = x + (Q[0] - x) * s; ring[1] = y + (Q[1] - y) * s; }
      tool = d < 40 ? 1 - .15 * Math.min(1, d / 14) : d < 95 ? .85 * (95 - d) / 55 : -Math.min(1, (d - 95) / 50); // above the post, past the ring, then on the mat
      if (s >= 1 && !told) tell();
    }); if (!told) rec.why = 'time';
  }
  /* Back at home between two missions: the shovel goes up steeply, the seed slides off and lies in home; the robot is not touched and drives on. The team picks the seed up after the run. */
  function shed() {
    const S = ['L', 'R'].find(z => outline(r, tr).every(c => inHome(c, z))), c = Math.cos(tr.h * D), s = Math.sin(tr.h * D), at = (f, l) => [tr.x + f * c - l * s, tr.y + f * s + l * c], P0 = at(227, 58), P1 = at(152, 62), P2 = at(185, 75);
    if (!cargo || !S || !inHome(at(185, 105), S)) return;
    const z = tool; move(1, k => { tool = z + (5.8 - z) * k; tool2 = k; }); if (over) return; const n = cargo; fx.push({ t, id: 'fell', v: [P0, P1, P2] }); cargo = 0; floor = n; home[S] += n; move(.7, () => {}); if (!over) log('shed', { side: S });
  }
  /* Run 1 on the way home: the shovel is under the hanging M11 seed and lifts it off its stalk. */
  function dig(a, rec, near, luck, sg) {
    rec.id = a.as; rec.why = st.m11s ? 'done' : !near ? 'aim' : luck() ? undefined : 'mech'; if (!rec.why) fx.push({ t, id: 'm11s', v: 'lift' });
    const z = tool; move(.7, k => { tool = z + (1.5 - z) * k; }); if (over) rec.why = 'time'; else if (!rec.why) { st.m11s = rec.ok = true; rec.pts = 0; cargo++; dug = true; }
    log(rec.ok ? 'ok' : 'miss', { a: rec.id, why: rec.why, pts: 0 }); if (!over) drive(-sg * 60, 60, '', true);
  }
  /* The camera trap drops by itself when the platform goes up. */
  function trap(run, step, up) { if (st.m09b) return; const q = { id: 'm09b', run, step, ok: !!up, t, pts: up ? 10 : 0 }; acts.push(q); if (!up) { q.why = 'needs'; return; } st.m09b = true; fx.push({ t, id: 'm09b', v: true }); log('ok', { a: 'm09b', pts: 10 }); }
  function parts(rec, near) {
    const start = (id, need, more) => { const q = { id, run: rec.run, step: rec.step, ok: false, t }; acts.push(q); if (st[id]) q.why = 'done'; else if (!near) q.why = 'aim'; else if (!need) q.why = 'needs'; else if (!noise || R.u() < (plan.rel && plan.rel[id] != null ? plan.rel[id] : 0.9)) { q.go = true; fx.push({ t, id, v: 'combo', ...more }); } else q.why = 'mech'; return q; };
    const end = q => { if (over) { if (!q.go) return; q.why = 'time'; return; } if (q.go) { st[q.id] = true; q.ok = true; q.pts = ACTS[q.id].pts; } log(q.ok ? 'ok' : 'miss', { a: q.id, why: q.why, pts: q.pts || 0 }); };
    return { start, end };
  }
  /* The team's tool at the tree, as the coach described it. The robot comes in at an angle from the left. The ramp in front has no motor: its wheels stop against the model,
     the robot rolls on until its front is close to the tree, and so the ramp stands up, almost parallel to the front of the robot, and carries the platform up.
     The long arm at the right goes into the bend of the vine, then up; the robot backs off a little, turns to the right and lets the vine go, so it falls.
     The scoop stands square to the fork: with the fork up it lies level, and at the end of the push it is right under the seed. */
  function ramp(rec, near, sg) {
    acts.pop(); const { start, end } = parts(rec, near), t0 = t, p0 = tr, c = Math.cos(tr.h * D), s = Math.sin(tr.h * D), gone = () => Math.max(0, (tr.x - p0.x) * c + (tr.y - p0.y) * s);
    const plat = start('m09a', true, { v: 'push', at: [tr.x, tr.y], mm: RAMP }), f = plat.go ? fx[fx.length - 1] : null; rise = () => { tool2 = armAt(gone(), 150); return rampAt(gone())[0]; }; drive(sg * RAMP, 10, '', true); if (f) f.d = t - t0; end(plat); if (over) return; trap(rec.run, rec.step, plat.ok);
    const vine = start('m08', true, { v: 'hook' }), seed = start('m09c', plat.ok, { v: 'tray' }); move(.5, k => { tool2 = armAt(gone(), 150 + 22 * k); }); if (seed.go && !over) cargo++; end(seed); if (over) return;
    rise = () => { tool2 = armAt(gone(), 172); return rampAt(gone())[0]; }; drive(-sg * 30, 30, '', true); turnTo(norm(be.h - 12)); if (!over) move(.1, () => {}); end(vine); if (over) return;
    const t1 = t, a0 = tool2; rise = () => { tool2 = a0 * (1 - clamp((t - t1) / .6, 0, 1)); return rampAt(gone())[0]; }; drive(-sg * 192, 60, '', true); rise = null; tool = tool2 = 0;
  }
  function combo(rec, near) {
    acts.pop(); const { start, end } = parts(rec, near);
    /* The right motor raises the lift and the outer stick together, so the platform goes up while the vine is tipped; the bending branch lays its seed in the cage. */
    const plat = start('m09a', true), vine = start('m08', true); move(1.5, k => { tool = Math.min(1, k * 1.07); tool2 = Math.min(1, k * 1.7); }); end(plat); end(vine); if (over) return; trap(rec.run, rec.step, plat.ok);
    const seed = start('m09c', plat.ok); if (seed.go) move(0.3, () => {}); if (seed.go && !over) cargo++; end(seed); if (over) return;
    move(0.5, k => { tool = tool2 = 1 - k; });
  }
  /* Front scoop: it comes up under the seed, lifts it off and keeps it; there is room for two. */
  function dipping(id, a, rec, near, sg, v) {
    if (near) apply(id, a, rec, v, () => !noise || R.u() < (plan.rel && plan.rel[id] != null ? plan.rel[id] : 0.9)); else rec.why = 'aim'; if (near && !rec.ok && !rec.why) rec.why = 'mech';
    const set = v => { if (id !== 'm02') tool = v; }; if (id === 'm02') arm2(rec.ok ? .22 : .1, .37); // left motor lifts the fork (it stays up with the seed on it), right motor lifts the box
    const top = rec.ok ? 1 : 0.45; move(0.6, k => { set(k * top); }); if (over) return; log(rec.ok ? 'ok' : 'miss', { a: id, why: rec.why, pts: rec.pts || 0 });
    if (rec.ok && Math.abs(be.h) > 120) { /* coming from behind: no backing up, the robot drives on and pulls the seed off over the front end of its stalk */ }
    else if (rec.ok) { drive(-sg * (id === 'm02' ? 45 : 12), 45, '', true); if (!over) move(0.4, k => { set(id === 'm02' ? 1 : 1 - k); }); } else { move(0.3, k => { set(top * (1 - k)); }); drive(-sg * 45, 45, '', true); }
  }
  /* The box is under the middle seed: it rises until the seed lies in it, backs off so that the seed slides from its stalk, then rises further. */
  function boxing(a, rec, near, sg, v) {
    move(.4, k => { tool = 1 - .16 * k; }); if (over) { rec.why = 'time'; return; }
    if (near) apply('m02', a, rec, v, () => !noise || R.u() < (plan.rel && plan.rel.m02 != null ? plan.rel.m02 : 0.9)); else rec.why = 'aim'; if (near && !rec.ok && !rec.why) rec.why = 'mech';
    log(rec.ok ? 'ok' : 'miss', { a: 'm02', why: rec.why, pts: rec.pts || 0 }); drive(-sg * 60, 45, '', true); if (!over) move(.5, k => { tool = .84 - .26 * k; });
  }
  /* M14: tip the seed box over the station, then lower the fork between the bars, spread them and lift out. */
  function seeding(a, rec, near, sg, v) {
    const both = rec.tool === 'rootchute', vee = rec.tool === 'chute' || both; if (vee && near) { fx.push({ t, id: 'm14v', v: [1], lead: .3 }); move(.3, () => {}); if (over) { rec.why = 'time'; return; } } // the white V goes in first and holds the bars apart; only then the chute pours
    const luck = id => !noise || R.u() < (plan.rel && plan.rel[id] != null ? plan.rel[id] : 0.9);
    move(0.6, k => { if (both) tool2 = k; else tool = k; }); if (over) { rec.why = 'time'; return; }
    if (near) apply(a.seeder === 2 ? 'm14t' : 'm14x', a, rec, v, () => luck('m14')); else rec.why = 'aim'; if (near && !rec.ok && !rec.why) rec.why = 'mech'; log(rec.ok ? 'ok' : 'miss', { a: a.seeder === 2 ? 'm14t' : 'm14x', why: rec.why, pts: rec.pts || 0 }); const shake = a.seeder === 2;
    if (shake) move(vee ? .15 : 0.35, () => {});
    if (!shake) move(0.4, k => { tool = 1 - k; tool2 = k; }); if (over) return;
    if (rec.ok && st.m14 > st.m14m) { const q = { id: 'm14s', run: runI, step: stepI, ok: false, t, pts: 0 }; acts.push(q); apply('m14s', ACTS.m14s, q, vee ? 'vee' : shake ? 'shake' : v, () => true); if (!q.ok && !q.why) q.why = 'mech'; log(q.ok ? 'ok' : 'miss', { a: 'm14s', why: q.why, pts: q.pts || 0 }); }
    if (vee) { if (!over) move(.8, () => {}); if (near) fx.push({ t, id: 'm14v', v: [0] }); if (!over) drive(-sg * 60, 60, '', true); return; } // the seeds fall through the gap; then the robot backs off with the chute still tipped
    if (shake) { for (let i = 0; i < 3 && !over; i++) { drive(sg * 9, 60, '', true); drive(-sg * 9, 60, '', true); } move(0.3, k => { tool = 1 - k; }); } else { move(0.6, () => {}); move(0.3, k => { tool2 = 1 - k; }); } if (!over) drive(-sg * 20, 60, '', true);
  }
  /* M15 in one visit: canopy up on the way in, then skylight and hatch together while the robot backs out. */
  function trio(a, rec, near, sg, v) {
    const one = (id, q) => { q.id = id; q.t = t; if (near) apply(id, ACTS[id], q, v, () => !noise || R.u() < (plan.rel && plan.rel[id] != null ? plan.rel[id] : 0.9)); else q.why = 'aim'; if (!q.ok && !q.why) q.why = 'mech'; log(q.ok ? 'ok' : 'miss', { a: id, why: q.why, pts: q.pts || 0 }); return q; };
const hold = (q, mm) => { const f = q.ok ? fx[fx.length - 1] : null; if (f) { f.at = [tr.x, tr.y]; f.mm = mm; f.d = 1e9; } return f; }, lost = (q, id) => { q.ok = false; q.pts = 0; q.why = 'time'; st[id] = false; };
    one('m15a', rec); const top = hold(rec, a.in); if (top) top.v = -1;
    drive(sg * a.in, v, '', true); if (over) { if (top) lost(rec, 'm15a'); return; } if (top) top.d = t - top.t;
    move(0.7, k => { tool = k; tool2 = k; }); if (over) return; // the hook comes down over the roof, the red stick swings in behind the lower handle
    const both = ['m15b', 'm15c'].map(id => { const q = { run: runI, step: stepI, ok: false, pts: 0 }; acts.push(q); one(id, q); return [q, hold(q, a.trio), id]; });
    drive(-sg * a.trio, 40, '', true); if (top) top.v = t - top.t;
    for (const [q, f, id] of both) if (f) { if (over) lost(q, id); else f.d = t - f.t; }
    if (!over) move(0.4, k => { tool = tool2 = 1 - k; });
  }
  /* Drive on at a shallow angle, then turn the marker into the survey area. */
  function swing(a, rec, o) {
    st.m01b = false; rec.ok = false; const pts = rec.pts; rec.pts = 0; fx.pop();
    const w = a.swing, off = clamp(tr.y - red.y, -80, 80), c = Math.cos(w.h * D), n = Math.sin(w.h * D), ax = w.x - c * (o.ext + 24) - n * 45, ay = w.y - n * (o.ext + 24) + c * 45, k = o.sg < 0 ? 180 : 0;
    if (o.ell && o.ell.via) { fx.push({ t, id: 'm01f' }); move(.8, k => { tool = k; }); if (over) { rec.why = 'time'; return; } } // the stick lies under the edge of the map: up it goes, and the map falls over backwards
    grip = { sg: o.sg, ext: o.ext, off };
    if (o.ell && o.ell.via) { turnTo(o.ell.via.a, 60); drive(o.ell.via.f, 60); turnTo(o.ell.h, 60); drive(o.ell.d, 45); } else if (o.ell) turnTo(o.ell.h, 45); else { const dx = ax - be.x, dy = ay - be.y; turnTo(Math.atan2(dy, dx) / D + k, 50); drive(o.sg * Math.hypot(dx, dy), o.v); turnTo(w.h + k, 50); } follow(); grip = null;
    if (over) { rec.why = 'time'; return; }
    if (Math.hypot(red.x - w.x, red.y - w.y) < 34) { st.m01b = true; rec.ok = true; rec.pts = pts; fx.push({ t, id: 'm01b' }); pause(a.dur); } else rec.why = 'aim';
  }
  function apply(id, a, rec, v, luck) {
    id = a.as || id;
    const win = pts => { rec.ok = true; rec.pts = pts; fx.push({ t, id, v: st[id] }); };
    if (st[id] === true || (id === 'm05' && st.m05 === 2)) { rec.why = 'done'; return; }
    if (a.needs && !st[a.needs]) { rec.why = 'needs'; return; }
    if (id === 'm02') {
      const grab = rec.tool === 'hook' || ['dipper', 'rockscoop', 'scoop', 'shovel', 'sickle', 'sicklestick'].includes(rec.tool); if (st.m02 === 3) { rec.why = 'done'; return; }
      if (grab) { if (st.m02 || !luck()) return; cargo++; let n = 1; for (let i = 0; i < 2; i++) if (!noise || R.u() < 0.95) n++; st.m02 = n; win(10 * n); fx[fx.length - 1].v = 'grab'; return; }
      let n = 0; for (let i = st.m02; i < 3; i++) if (luck()) n++; if (n) { st.m02 += n; win(10 * n); } return;
    }
    if (id === 'm06') { if (st.m06 || !luck()) return; const keep = clamp(1.32 - v * 0.011, 0.15, 0.98); let n = 0; for (let i = 0; i < 4; i++) if (noise ? R.u() < keep : keep > 0.6) n++; st.m06 = n || -1; if (n) win(10 * n); else { rec.why = 'fast'; fx.push({ t, id, v: 0 }); } return; } // -1: every fragment has popped out
    if (id === 'm05') { if (luck()) { const o = st.m05; st.m05 = 2; win(20 - 10 * o); } return; }
    if (id === 'm14' || id === 'm14x' || id === 'm14t') { if (!cargo) { rec.why = 'empty'; return; } const n0 = st.m14, m0 = st.m14m; let n = 0, k = 0; for (let i = 0; i < cargo && st.m14 + n < 4; i++) if (luck()) { n++; if (noise && R.u() < 0.2) k++; } cargo = 0; st.m14 += n; st.m14m += k; fx.push({ t, id: 'm14', v: [n0, st.m14] }); if (k) fx.push({ t, id: 'm14f', v: [m0, st.m14m] }); if (n) win(5 * n + 5 * k); return; }
    if (id === 'm14s') { const m0 = st.m14m; if (st.m14 <= m0) { rec.why = 'empty'; return; } for (let i = m0; i < st.m14; i++) if (!noise || R.u() < 0.85) st.m14m++; fx.push({ t, id: 'm14f', v: [m0, st.m14m, v === 'vee' ? 'vee' : v === 'shake'] }); if (st.m14m > m0) win(5 * (st.m14m - m0)); return; }
    if (id.startsWith('m04')) {
      if (id === 'm04f') {
        let pts = 0; for (const i of picks) { const n = 'm04' + 'abc'[i]; if (st[n] || !luck()) continue; st[n] = true; leafOn.push(i); if (i === kat) { st.kat = true; rec.why = 'katydid'; } else { st.leaves++; pts += st.leaves === 1 ? 10 : 20; } fx.push({ t, id: n, v: true }); }
        if (pts && !st.kat) { rec.ok = true; rec.pts = pts; } return;
      }
      if (id[3] === 'p') { if (luck()) { st[id] = true; win(0); } return; }
      if (st[id] || !luck()) return; st[id] = true; leafOn.push('abc'.indexOf(id[3]));
      if ('abc'.indexOf(id[3]) === kat) { st.kat = true; rec.why = 'katydid'; fx.push({ t, id, v: 'kat' }); return; }
      st.leaves++; win(st.leaves === 1 ? 10 : st.leaves === 2 ? 20 : 0); return;
    }
    if (!luck() && !(id === 'm01b' && rec.tool === 'mapstick' && luck())) return; // the map gets two chances: the stick and the marker
    if (id === 'm03a' && (rec.tool === 'stick' || rec.tool === 'rockscoop')) { st.m03a = st.m03b = true; win(30); fx[fx.length - 1].v = rec.tool === 'stick' ? 'stick' : 'hold'; return; } // the rock is still in place
    st[id] = true; if (a.seed) cargo += a.seed;
    const bio = { mine: 'm15a', city: 'm15b', farm: 'm15c' }[dockOf(plan, 15)] === id;
    win(a.pts + (bio ? 10 : 0)); if (id === 'm13') { key = false; fx[fx.length - 1].v = 'WESN'[rec.from] + (rec.tool.startsWith('sickle') ? 's' : ''); }
  }
  const FLOOR = 1.06; // scoop box resting on the mat; 1 = a finger above it, to pass over the foot of the plant
  /* The robot is home: a hand moves it to a new place with the same attachment and starts it again. Seeds it brought stay at home. */
  function place(k, q) {
    const S = ['L', 'R'].find(z => outline(r, tr).every(c => inHome(c, z))); if (!S) { log('launch'); return; }
    side = S; anywhere = false; home[S] += cargo; cargo = boxed = 0; leafHome[S] += leafOn.length; leafOn = []; log('home', { side: S });
    prims.push({ run: runI, k: 'place', x: k.x, y: k.y, h: k.h, low: !!k.low });
    const a = { ...tr }, n = { x: +k.x + G() * r.sPos, y: +k.y + G() * r.sPos, h: +k.h + G() * r.sHead }, turn = norm(n.h - a.h), t0 = tool, e = t + Math.max(.1, +k.s || 0), d = e - t, low = k.low && q.front === 'rockscoop' ? FLOOR : 0;
    while (t < e - 1e-9 && !over) { adv(Math.min(DT, e - t)); const w = clamp(1 - Math.max(0, e - t) / d, 0, 1), z = w * w * (3 - 2 * w); tr = { x: a.x + (n.x - a.x) * z, y: a.y + (n.y - a.y) * z, h: norm(a.h + turn * z) }; tool = t0 + (low - t0) * z; frame(); }
    if (over) return; be = { x: +k.x, y: +k.y, h: norm(+k.h) }; gErr = norm(tr.h - be.h); rezero(); drift = G() * r.drift; scale = G() * r.sDist / 100;
    if (!outline(r, be, q.front && q.front !== 'none' ? q.front === 'roof' ? Math.min(63, q.reach) : q.reach : 0, q.back && q.back !== 'none' ? q.reach : 0).every(c => inLaunch(c, side))) log('launch'); log('start');
  }
  const run = () => plan.runs[runI], lastRun = plan.runs.reduce((n, q, i) => q.idea ? n : i, -1); let prev = null;
  for (runI = 0; runI < plan.runs.length && !over; runI++) {
    const q = run(); stepI = -1;
    if (q.idea) { runs.push({ t0: t, t1: t, skipped: true, idea: true }); continue; }
    if (prev) { parked = true; pause(Math.max(0, +q.swap || 0)); if (over) break; }
    if (!anywhere && q.side !== side) { log('wrongside'); runs.push({ t0: t, t1: t, skipped: true }); continue; }
    const s = q.start; side = q.side; tool = tool2 = 0; dug = false; if (q.front === 'sicklestick') rg = rs = REST; else if (prev && prev.front === 'sicklestick') rg = rs = 1; prev = q; cargo = 0; leafOn = []; parked = false;
    tr = { x: s.x + G() * r.sPos, y: s.y + G() * r.sPos, h: s.h + G() * r.sHead }; be = { x: s.x, y: s.y, h: norm(s.h) };
    if (hit(tr) === 'wall') { const o = outline(r, tr), lo = Math.min(...o.map(k => k[1])); if (lo < 0) tr.y -= lo - .1; }
    gErr = norm(tr.h - be.h); rezero(); drift = G() * r.drift; scale = G() * r.sDist / 100;
    const fF = q.front === 'roof' ? Math.min(63, q.reach) /* its long arm stands upright */ : q.front && q.front !== 'none' ? q.reach : 0, fB = q.back && q.back !== 'none' ? q.reach : 0;
    if (!outline(r, s, fF, fB).every(c => inLaunch(c, side)) || !armsIn(r, q)) log('launch');
    key = !st.m13 && q.steps.some(k => k.t === 'do' && k.a === 'm13'); // the team's keystone species rides on the tray
    if (q.steps.some(k => k.t === 'do' && (k.a === 'm14' || k.a === 'm14x' || k.a === 'm14t'))) { cargo = home[side]; home[side] = 0; }
    boxed = 0; if (q.load || q.back === 'box' || q.front === 'box' || q.front === 'dipper') { cargo = boxed = home[side]; home[side] = 0; } // seeds already in this home ride in the box
    rise = null; if (q.front === 'rodramp') rg = rs = 0; /* its fork leaves home level */ const rr = { t0: t }; runs.push(rr); log('start'); frame(true);
    if (r.gyro === false) gErr = norm(tr.h - be.h);
    if (q.steps.some(k => k.a === 'm04f' && k.skip != null)) fx.push({ t, id: 'see' }); // the prong of the leaf to leave alone is folded up by hand before the launch
    for (stepI = 0; stepI < q.steps.length && !over; stepI++) {
      const k = q.steps[stepI]; if (!stepI && (q.front === 'combo' || q.front === 'rodramp') && q.steps.some(z => z.a === 'm04f')) arm2(0, 1.1);
      if (k.t === 'go') go(+k.x, +k.y, k.rev, k.v); else if (k.t === 'turn') turnTo(+k.h); else if (k.t === 'drive') drive(+k.d, k.v);
      else if (k.t === 'line') drive(+k.d || 400, k.v || 35, 'line'); else if (k.t === 'wall') drive(+k.d || -400, k.v || 40, 'wall'); else if (k.t === 'scan') scan(); else if (k.t === 'track') track(+k.x, k.v || 40);
      else if (k.t === 'wait') pause(Math.max(0, +k.s || 0)); else if (k.t === 'place') place(k, q); else if (k.t === 'do') doAct(k, q);
      else if (k.t === 'home') { const S = k.side || side, straight = q.front === 'ringscoop' && S === q.side && Math.abs(norm(be.h - 90)) < 10 && Math.abs(be.x - q.start.x) < 40; /* long arms: back straight to the wall, no turn */ if (straight) drive(-Math.max(0, be.y - 122), k.v || 90, '', true); else go(S === 'L' ? 150 : 1850, Math.abs(be.y - 155) < 80 ? be.y : 155, '', k.v || 90); }
    }
    if (q.front !== 'dipper' && q.front !== 'sicklestick') rg = rs = 1; frame(true); rr.t1 = t; if (floor) { floor = 0; fx.push({ t, id: 'fell', v: 'gone' }); } const o = outline(r, tr), hs = ['L', 'R'].find(z => o.every(c => inHome(c, z)));
    if (over) { rr.cut = stepI < q.steps.length || t >= MATCH; break; }
    if (hs) { side = hs; anywhere = false; home[hs] += cargo; cargo = boxed = 0; leafHome[hs] += leafOn.length; leafOn = []; rr.end = hs; rg = rs = q.front === 'sicklestick' ? REST : 1; if (q.front === 'dipper') tool = 0; log('home', { side: hs }); frame(true); }
    else if (runI < lastRun) {
      tokens = Math.max(0, tokens - 1); const kept = Math.min(boxed, cargo); cargo = boxed = 0; leafOn = []; /* what was on the robot at launch stays with the team, what it took on the field does not */ const part = ['L', 'R'].find(z => o.some(c => inHome(c, z)));
      anywhere = !part; if (part) side = part; rr.end = 'X'; home[part || plan.runs.slice(runI + 1).find(z => !z.idea).side] += kept; log('token', { left: tokens });
    } else { rr.end = 'stay'; log('stay'); }
  }
  runI = Math.min(runI, lastRun); if (over) log('time');
  /* No-equipment rule: a robot still touching a marked model voids that mission. */
  const blocked = [], last = runs[runs.length - 1], q = run();
  if (last && q && (last.end === 'stay' || over) && !parked) {
    const o = outline(r, tr, q.front !== 'none' ? q.reach + 6 : 0, q.back !== 'none' ? q.reach + 6 : 0);
    for (const s of solids) { const m = { post: 12, m08: 9, m01r: 1, m01p: 1, m01s: 1 }[s.id] || parseInt(s.id.slice(1), 10); if (NOEQ.includes(m) && !blocked.includes(m) && !(s.frag && !st[s.frag]) && overlap(o, s.poly)) blocked.push(m); }
    blocked.forEach(m => log('touch', { m }));
  }
  const sc = score(st, plan.match, dockOf(plan, 15), tokens, blocked);
  return { score: sc.total, parts: sc.parts, state: st, frames, events: ev, fx, runs, acts, prims, tokens, endT: t, kat, picks };
}
const side3 = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
const cross = (a, b, c, d) => side3(a, b, c) * side3(a, b, d) <= 0 && side3(c, d, a) * side3(c, d, b) < 0;
const meet = (o, u, c, d) => { const e = [d[0] - c[0], d[1] - c[1]], k = u[0] * e[1] - u[1] * e[0]; return Math.abs(k) < 1e-9 ? null : ((c[0] - o[0]) * e[1] - (c[1] - o[1]) * e[0]) / k; };

function monte(plan, n, from) {
  const out = []; for (let i = 0; i < n; i++) out.push(simulate(plan, { noise: true, seed: 7919 * ((from || 0) + i + 1) })); return out;
}
/* Turn/drive listing and Python drafts, taken from the noise-free run. */
function code(plan, kind, lang) {
  const res = simulate(plan, {}), T = (a, b) => lang === 'en' ? b : a, r = plan.robot, circ = Math.PI * r.wheel, L = [], f = n => Math.round(n), one = n => (Math.round(n * 10) / 10);
  const of = i => res.prims.filter(p => p.run === i), nm = a => ACTS[a][lang === 'en' ? 'en' : 'tr'], asc = s => s.normalize('NFD').replace(/[\u0300-\u036f]/g, '').replace(/ı/g, 'i').replace(/İ/g, 'I');
  if (kind === 'list') {
    plan.runs.forEach((q, i) => {
      L.push(`${q.name}  (${T('başlangıç', 'start')}: x ${f(q.start.x)}, y ${f(q.start.y)} mm, ${f(q.start.h)}°)`); let n = 1;
      for (const p of of(i)) {
        if (p.k === 'turn') L.push(`${n++}. ${p.d > 0 ? T('Sola dön', 'Turn left') : T('Sağa dön', 'Turn right')} ${f(Math.abs(p.d))}°`);
        else if (p.k === 'note') L.push(`   ${T('Siyah çizgiyi takip ederek', 'Following the black line')}:`);
        else if (p.k === 'arm') L.push(`${n++}. ${p.left ? T('Sol motor: çatal', 'Left motor: fork to')  : T('Sağ motor: uzun çubuk', 'Right motor: long stick to')} ${Math.round(p.a * 57.3)}° ${p.left ? p.left > 1 ? T('(0° = çatal yatay, 90° = kafes yatay)', '(0° = fork level, 90° = cage level)') : T('(0° = tohumun altında)', '(0° = under the seed)') : T('(0° = yerde; ortadaki çubuk ters yöne döner)', '(0° = on the mat; the middle stick turns the opposite way)')}`);
        else if (p.k === 'place') L.push(`${n++}. ${T('Evde robotu elle yeni yerine koy', 'At home, move the robot by hand to')}: x ${f(p.x)}, y ${f(p.y)} mm, ${f(p.h)}°${p.low ? T(', kepçe yerde', ', scoop on the mat') : ''}. ${T('Yeniden başlat', 'Start it again')}.`);
        else if (p.k === 'act' && p.pushed) L.push(`   ${T('Bundan sonrası iterek', 'Next moves push')}: M${String(ACTS[p.a].m).padStart(2, '0')} ${nm(p.a)}`);
        else if (p.k === 'act') L.push(`${n++}. ${T('Eklenti', 'Attachment')} (${p.mount === 'f' ? T('ön', 'front') : T('arka', 'rear')}): M${String(ACTS[p.a].m).padStart(2, '0')} ${nm(p.a)}`);
        else { const c = one(Math.abs(p.d) / 10), w = p.d > 0 ? T('İleri', 'Forward') : T('Geri', 'Backward'); L.push(`${n++}. ${w} ${p.k === 'line' ? T('siyah çizgiyi görene kadar, en çok ', 'until the black line, at most ') : p.k === 'wall' ? T('duvara yaslanana kadar, en çok ', 'until square on the wall, at most ') : ''}${c} cm  (${one(Math.abs(p.d) / circ)} ${T('tur', 'rotations')}, %${p.v})`); }
      }
      L.push('');
    });
    return L.join('\n');
  }
  if (kind === 'pybricks') {
    L.push('# ' + T('Pybricks taslagi. Portlari ve yonleri kendi robotunuza gore duzeltin.', 'Pybricks draft. Adjust ports and directions to your robot.'),
      'from pybricks.hubs import PrimeHub', 'from pybricks.parameters import Color, Direction, Port, Stop', 'from pybricks.pupdevices import ColorSensor, Motor', 'from pybricks.robotics import DriveBase', 'from pybricks.tools import hub_menu, wait', '',
      'hub = PrimeHub()', 'left = Motor(Port.A, Direction.COUNTERCLOCKWISE)', 'right = Motor(Port.B)', 'front = Motor(Port.C)', 'rear = Motor(Port.D)', 'line = ColorSensor(Port.E)',
      `robot = DriveBase(left, right, wheel_diameter=${r.wheel}, axle_track=${r.track})`, `robot.use_gyro(${r.gyro ? 'True' : 'False'})`, '', '',
      'def drive(mm, percent):', `    robot.settings(straight_speed=${f(r.speed)} * percent // 100, straight_acceleration=${f(r.accel)})`, '    robot.straight(mm)', '', '',
      'def to_line(sign, percent):', `    robot.drive(sign * ${f(r.speed)} * percent // 100, 0)`, '    while line.reflection() > 20:', '        wait(5)', '    robot.stop()', '', '',
      'def to_wall(sign):', '    robot.stop()', '    left.dc(sign * 40)', '    right.dc(sign * 40)', '    wait(1500)', '    left.stop()', '    right.stop()', '    robot.reset()', '', '',
      'def attach(motor):', '    # ' + T('Eklenti acisini gercek masada ayarlayin.', 'Tune this angle on the real table.'), '    motor.run_angle(500, 180)', '    motor.run_angle(500, -180)', '');
    plan.runs.forEach((q, i) => { L.push('', `def run_${i + 1}():  # ${asc(q.name)}`); const b = of(i); if (!b.length) L.push('    pass'); for (const p of b) L.push('    ' + (p.k === 'place' ? `# TODO wait for a button press: the robot is moved by hand to x ${f(p.x)}, y ${f(p.y)}, heading ${f(p.h)}${p.low ? ', scoop on the mat' : ''}` : p.k === 'arm' ? `# ${p.left ? 'Left motor: fork' : 'Right motor: long stick'} to ${Math.round(p.a * 57.3)} deg (0 = ${p.left ? p.left > 1 ? 'fork level, 90 = cage level' : 'under the seed' : 'on the mat, the middle stick turns the opposite way'})` : p.k === 'note' ? '# TODO follow the edge of the black line during the next move' : p.k === 'turn' ? `robot.turn(${f(-p.d)})` : p.k === 'act' && p.pushed ? `# M${String(ACTS[p.a].m).padStart(2, '0')} ${asc(nm(p.a))}` : p.k === 'act' ? `attach(${p.mount === 'f' ? 'front' : 'rear'})  # M${String(ACTS[p.a].m).padStart(2, '0')} ${asc(nm(p.a))}` : p.k === 'line' ? `to_line(${Math.sign(p.d)}, ${p.v})` : p.k === 'wall' ? `to_wall(${Math.sign(p.d)})` : `drive(${f(p.d)}, ${p.v})`)); L.push(''); });
    if (plan.runs.length) { const k = plan.runs.map((_, i) => `"${i + 1}"`).join(', '); L.push('', `choice = hub_menu(${k})`, `{${plan.runs.map((_, i) => `"${i + 1}": run_${i + 1}`).join(', ')}}[choice]()`); }
    return L.join('\n');
  }
  L.push('# ' + T('SPIKE App 3 Python taslagi. Portlari ve yonleri kendi robotunuza gore duzeltin.', 'SPIKE App 3 Python draft. Adjust ports and directions to your robot.'),
    'import color_sensor', 'import motor', 'import motor_pair', 'import runloop', 'from hub import motion_sensor, port', '', `CIRC = ${circ.toFixed(1)}  # mm`, `TOP = ${f(r.speed / circ * 360)}  # ${T('derece/saniye', 'degrees/second')}`, `TURN = ${f(r.turn * r.track / r.wheel * 0.5)}  # ${T('donus hizi', 'turn speed')}`, '', '',
    'async def drive(mm, percent):', '    deg = int(abs(mm) / CIRC * 360)', '    vel = int(TOP * percent / 100) * (1 if mm > 0 else -1)', '    await motor_pair.move_for_degrees(motor_pair.PAIR_1, deg, 0, velocity=vel)', '', '',
    'async def turn(deg):', '    # ' + T('Arti sola, eksi saga. Gyro 0.1 derece verir.', 'Plus is left, minus is right. The gyro reads tenths of a degree.'), '    motion_sensor.reset_yaw(0)', '    await runloop.sleep_ms(100)', '    s = -100 if deg > 0 else 100', '    motor_pair.move(motor_pair.PAIR_1, s, velocity=TURN)', '    while abs(motion_sensor.tilt_angles()[0]) < abs(deg) * 10 - 20:', '        await runloop.sleep_ms(5)', '    motor_pair.stop(motor_pair.PAIR_1)', '    await runloop.sleep_ms(100)', '', '',
    'async def to_line(sign, percent):', '    motor_pair.move(motor_pair.PAIR_1, 0, velocity=sign * int(TOP * percent / 100))', '    while color_sensor.reflection(port.E) > 20:', '        await runloop.sleep_ms(5)', '    motor_pair.stop(motor_pair.PAIR_1)', '', '',
    'async def to_wall(sign):', '    motor_pair.move(motor_pair.PAIR_1, 0, velocity=sign * int(TOP * 0.4))', '    await runloop.sleep_ms(1500)', '    motor_pair.stop(motor_pair.PAIR_1)', '', '',
    'async def attach(p):', '    # ' + T('Eklenti acisini gercek masada ayarlayin.', 'Tune this angle on the real table.'), '    await motor.run_for_degrees(p, 180, 500)', '    await motor.run_for_degrees(p, -180, 500)', '');
  plan.runs.forEach((q, i) => { L.push('', `async def run_${i + 1}():  # ${asc(q.name)}`); const b = of(i); if (!b.length) L.push('    pass'); for (const p of b) L.push('    ' + (p.k === 'place' ? `# TODO wait for a button press: the robot is moved by hand to x ${f(p.x)}, y ${f(p.y)}, heading ${f(p.h)}${p.low ? ', scoop on the mat' : ''}` : p.k === 'arm' ? `# ${p.left ? 'Left motor: fork' : 'Right motor: long stick'} to ${Math.round(p.a * 57.3)} deg (0 = ${p.left ? p.left > 1 ? 'fork level, 90 = cage level' : 'under the seed' : 'on the mat, the middle stick turns the opposite way'})` : p.k === 'note' ? '# TODO follow the edge of the black line during the next move' : p.k === 'turn' ? `await turn(${f(p.d)})` : p.k === 'act' && p.pushed ? `# M${String(ACTS[p.a].m).padStart(2, '0')} ${asc(nm(p.a))}` : p.k === 'act' ? `await attach(port.${p.mount === 'f' ? 'C' : 'D'})  # M${String(ACTS[p.a].m).padStart(2, '0')} ${asc(nm(p.a))}` : p.k === 'line' ? `await to_line(${Math.sign(p.d)}, ${p.v})` : p.k === 'wall' ? `await to_wall(${Math.sign(p.d)})` : `await drive(${f(p.d)}, ${p.v})`)); L.push(''); });
  L.push('', 'async def main():', '    motor_pair.pair(motor_pair.PAIR_1, port.A, port.B)', '    await run_1()  # ' + T('Calistirmak istediginiz cikisi yazin.', 'Put the run you want here.'), '', '', 'runloop.run(main())');
  return L.join('\n');
}
const ROBOT = { len: 168, wid: 168, hei: 130, axle: 120, wheel: 56, track: 112, sensor: 27, speed: 420, accel: 500, turn: 200, gyro: true, sPos: 2.5, sHead: 0.6, sTurn: 0.9, sDist: 0.7, drift: 1 };
const DO = (a, v, from) => ({ t: 'do', a, v: v || 40, from: from == null ? '' : from }), GO = (x, y, rev) => ({ t: 'go', x, y, rev: rev || '', v: 80 }), HOME = side => ({ t: 'home', side });
/* The robot game shown to the judges: three runs from the blue home, the third ends on the field, then four from the red home (the second goes out twice with the same attachment). full() below is the earlier nine-run plan, kept for the tests. */
const example = () => Object.assign(full(), { match: Object.assign(full().match, { oppRoot: true, oppMyc: true }), runs: [
    {"name": "Yaşlı ağaç + 11 tohumu / Forest elder + M11 seed", "side": "R", "swap": 0, "front": "ringscoop", "back": "none", "reach": 100, "start": {"x": 1891, "y": 120, "h": 90}, "steps": [{"t": "do", "a": "m12x", "v": 40, "from": ""}, {"t": "do", "a": "m11r", "v": 40, "from": ""}, {"t": "home", "side": "R"}]},
    {"name": "Görev 15 / Mission 15", "side": "R", "swap": 6, "front": "roof", "back": "none", "reach": 163, "start": {"x": 1680, "y": 103, "h": 180}, "steps": [{"t": "go", "x": 1530, "y": 103, "rev": "", "v": 95}, {"t": "do", "a": "m15x", "v": 50, "from": ""}, {"t": "home", "side": "R"}]},
    {"name": "Beşi bir arada / Five in one", "side": "R", "swap": 6, "load": true, "front": "sicklestick", "back": "none", "reach": 40, "start": {"x": 1827, "y": 120, "h": 90}, "steps": [{"t": "go", "x": 1827, "y": 175, "rev": "", "v": 60}, {"t": "do", "a": "m13", "v": 40, "from": 2}, {"t": "do", "a": "m12k", "v": 60, "from": ""}, {"t": "track", "x": 1530, "v": 45}, {"t": "do", "a": "m06k", "v": 35, "from": ""}, {"t": "do", "a": "m11k", "v": 60, "from": ""}]}, // carries the seed of run 1 on top; stops right after M11: the red-home team picks the robot up there and gives one precision token
    {"name": "Tohumlar / Seeds", "side": "R", "idea": true, "swap": 6, "front": "dipper", "back": "none", "reach": 70, "start": {"x": 1729, "y": 155, "h": 142}, "steps": [{"t": "do", "a": "m11s", "v": 55, "from": 3}, {"t": "go", "x": 1011, "y": 441, "rev": "f", "v": 80}, {"t": "do", "a": "m02", "v": 50, "from": 1}, {"t": "home", "side": "L"}]}, // idea stage: shown pale, not run and not scored
    {"name": "Yapraklar + büyük ağaç / Leaves + tree", "side": "L", "swap": 6, "front": "rodramp", "back": "none", "reach": 140, "start": {"x": 190, "y": 170, "h": 67}, "steps": [{"t": "go", "x": 437, "y": 790, "rev": "f", "v": 90}, {"t": "do", "a": "m04f", "v": 40, "from": "", "skip": 2}, {"t": "go", "x": 500, "y": 742, "rev": "b", "v": 80}, {"t": "do", "a": "m09x", "v": 40, "from": ""}, {"t": "home", "side": "L"}]}, // skip: nobody knows where the katydid is, so this leaf is left alone by guess; the team's fork has no rod in its right slot
    {"name": "Kaya + tohum podu / Rock + seed pod", "side": "L", "swap": 6, "front": "rockscoop", "back": "none", "reach": 110, "start": {"x": 95, "y": 200, "h": 90}, "steps": [{"t": "do", "a": "m03a", "v": 40, "from": ""}, {"t": "home", "side": "L"}, {"t": "place", "x": 160, "y": 234, "h": 45, "s": 3, "low": true}, {"t": "do", "a": "m02", "v": 40, "from": 0}, {"t": "home", "side": "L"}]}, // same attachment: at home the robot is only moved to a new place, with the scoop on the mat
    {"name": "Drone", "side": "L", "swap": 6, "front": "mapstick", "back": "none", "reach": 20, "start": {"x": 200, "y": 137, "h": 0}, "steps": [{"t": "do", "a": "m01a", "v": 50, "from": ""}, {"t": "do", "a": "m01b", "v": 45, "from": ""}, {"t": "home", "side": "L"}]},
    {"name": "Kök + tohumlar 14'e / Root + seeds to M14", "side": "L", "swap": 6, "front": "rootchute", "back": "none", "reach": 90, "start": {"x": 199, "y": 190, "h": 80}, "steps": [{"t": "go", "x": 318, "y": 866, "rev": "", "v": 95}, {"t": "do", "a": "m05", "v": 40, "from": ""}, {"t": "go", "x": 837, "y": 691, "rev": "f", "v": 100}, {"t": "do", "a": "m14t", "v": 50, "from": 0}]}] });
const full = () => ({ v: 1, robot: Object.assign({}, ROBOT), rel: {}, match: { inspection: true, oppRoot: false, oppMyc: false, kat: 2, docks: { farm: 14, city: 15, mine: 13 } },
  runs: [
    {"name": "Drone", "side": "L", "swap": 0, "front": "ell", "back": "none", "reach": 60, "start": {"x": 200, "y": 150, "h": 0}, "steps": [{"t": "do", "a": "m01a", "v": 50, "from": ""}, {"t": "do", "a": "m01b", "v": 45, "from": ""}, {"t": "home", "side": "L"}]},
    {"name": "Kaya / Rock", "side": "L", "swap": 7, "front": "stick", "back": "none", "reach": 110, "start": {"x": 90, "y": 200, "h": 90}, "steps": [{"t": "do", "a": "m03a", "v": 40, "from": ""}, {"t": "home", "side": "L"}]},
    {"name": "Büyük ağaç / Big tree", "side": "L", "swap": 9, "front": "combo", "back": "none", "reach": 60, "start": {"x": 231, "y": 265, "h": 70}, "steps": [{"t": "go", "x": 404, "y": 760, "rev": "", "v": 80}, {"t": "do", "a": "m05", "v": 40, "from": ""}, {"t": "do", "a": "m09x", "v": 40, "from": ""}, {"t": "go", "x": 550, "y": 740, "rev": "", "v": 80}, {"t": "home", "side": "L"}]},
    {"name": "Tohum podu / Seed pod", "side": "L", "swap": 8, "front": "scoop", "back": "none", "reach": 60, "start": {"x": 290, "y": 213, "h": 42}, "steps": [{"t": "do", "a": "m02", "v": 40, "from": ""}, {"t": "home", "side": "L"}]},
    {"name": "Yaprak al / Leaf pick", "side": "L", "swap": 8, "front": "fork", "back": "none", "reach": 60, "start": {"x": 186, "y": 277, "h": 78}, "steps": [{"t": "go", "x": 296, "y": 831, "rev": "", "v": 80}, {"t": "do", "a": "m04f", "v": 40, "from": ""}, {"t": "go", "x": 264, "y": 705, "rev": "", "v": 80}, {"t": "home", "side": "L"}]},
    {"name": "Tohumlar + mavi eve / Seeds + crossing", "side": "L", "swap": 5, "front": "seeder", "back": "none", "reach": 70, "start": {"x": 286, "y": 191, "h": 19}, "steps": [{"t": "go", "x": 999, "y": 436, "rev": "", "v": 100}, {"t": "do", "a": "m14x", "v": 50, "from": 2}, {"t": "drive", "d": -30, "v": 80}, {"t": "home", "side": "R"}]},
    {"name": "Beşi bir arada / Five in one", "side": "R", "swap": 8, "front": "sicklestick", "back": "none", "reach": 40, "start": {"x": 1827, "y": 120, "h": 90}, "steps": [{"t": "go", "x": 1827, "y": 175, "rev": "", "v": 60}, {"t": "do", "a": "m13", "v": 40, "from": 2}, {"t": "do", "a": "m12k", "v": 60, "from": ""}, {"t": "track", "x": 1530, "v": 45}, {"t": "do", "a": "m06k", "v": 35, "from": ""}, {"t": "do", "a": "m11k", "v": 60, "from": ""}, {"t": "home", "side": "R"}]},
    {"name": "Yaşlı ağaç / Forest elder", "side": "R", "swap": 8, "front": "ringscoop", "back": "none", "reach": 100, "start": {"x": 1891, "y": 120, "h": 90}, "steps": [{"t": "do", "a": "m12x", "v": 40, "from": ""}, {"t": "home", "side": "R"}]},
    {"name": "Şehir / City", "side": "R", "swap": 7, "front": "roof", "back": "none", "reach": 163, "start": {"x": 1680, "y": 103, "h": 180}, "steps": [{"t": "go", "x": 1530, "y": 103, "rev": "", "v": 95}, {"t": "do", "a": "m15x", "v": 50, "from": ""}, {"t": "home", "side": "R"}]}
  ] });
/* Accepts a pasted or stored plan; throws on anything that is not one. */
function check(p) {
  if (!p || typeof p !== 'object' || !Array.isArray(p.runs) || p.runs.length > 20) throw new Error('plan');
  const e = example(), num = (v, d, a, b) => Number.isFinite(+v) && v !== '' && v !== null ? clamp(+v, a, b) : d, o = { v: 1, robot: {}, rel: {}, match: Object.assign({}, e.match), runs: [] };
  const lim = { len: [80, 400], wid: [80, 350], hei: [50, 305], axle: [10, 350], wheel: [20, 120], track: [50, 300], sensor: [-200, 300], speed: [50, 1000], accel: [50, 3000], turn: [20, 600], sPos: [0, 30], sHead: [0, 10], sTurn: [0, 10], sDist: [0, 10], drift: [0, 20] };
  for (const k in ROBOT) o.robot[k] = k === 'gyro' ? !(p.robot && p.robot.gyro === false) : num(p.robot && p.robot[k], ROBOT[k], lim[k][0], lim[k][1]);
  o.robot.axle = Math.min(o.robot.axle, o.robot.len - 5);
  for (const k in p.rel || {}) if (ACTS[k]) o.rel[k] = num(p.rel[k], 0.9, 0, 1);
  const m = p.match || {}; for (const k of ['inspection', 'oppRoot', 'oppMyc']) if (k in m) o.match[k] = !!m[k]; o.match.kat = num(m.kat, 1, 0, 2) | 0;
  if (m.docks && [m.docks.farm, m.docks.city, m.docks.mine].map(Number).sort().join() === '13,14,15') o.match.docks = { farm: +m.docks.farm, city: +m.docks.city, mine: +m.docks.mine };
  const TL = ['none', 'push', 'lift', 'hook', 'drop', 'ell', 'scoop', 'stick', 'press', 'fork', 'combo', 'ringfork', 'shovel', 'ringscoop', 'sickle', 'sicklestick', 'roof', 'rockscoop', 'seeder', 'dipper', 'box', 'probe', 'rootarm', 'rodramp', 'mapstick', 'tipper', 'chute', 'rootchute'];
  for (const q of p.runs) { const s = q.start || {}, S = q.side === 'R' ? 'R' : 'L';
    o.runs.push({ ...(q.idea ? { idea: true } : null), ...(q.load ? { load: true } : null), name: String(q.name || '').slice(0, 40), side: S, swap: num(q.swap, 8, 0, 60), front: TL.includes(q.front) ? q.front : 'none', back: TL.includes(q.back) && q.back !== 'ell' && q.back !== 'mapstick' && q.back !== 'chute' && q.back !== 'rootchute' && q.back !== 'stick' && q.back !== 'press' && q.back !== 'combo' && q.back !== 'ringfork' && q.back !== 'ringscoop' && q.back !== 'sicklestick' && q.back !== 'roof' && q.back !== 'rootarm' && q.back !== 'rodramp' && q.back !== 'rockscoop' && q.back !== 'seeder' && q.back !== 'dipper' && q.back !== 'tipper' ? q.back : 'none', reach: num(q.reach, 60, 0, 200), start: { x: num(s.x, S === 'L' ? 90 : 1910, -181, 2181), y: num(s.y, 90, 0, 1143), h: num(s.h, S === 'L' ? 0 : 180, -720, 720) },
      steps: (Array.isArray(q.steps) ? q.steps : []).slice(0, 80).map(k => k && ({ go: () => ({ t: 'go', x: num(k.x, 0, -181, 2181), y: num(k.y, 0, 0, 1143), rev: ['f', 'b'].includes(k.rev) ? k.rev : '', v: num(k.v, 80, 5, 100) }), turn: () => ({ t: 'turn', h: num(k.h, 0, -720, 720) }), drive: () => ({ t: 'drive', d: num(k.d, 100, -2500, 2500), v: num(k.v, 70, 5, 100) }), scan: () => ({ t: 'scan' }), track: () => ({ t: 'track', x: num(k.x, 1530, 0, 2000), v: num(k.v, 40, 5, 100) }), line: () => ({ t: 'line', d: num(k.d, 400, -2500, 2500), v: num(k.v, 35, 5, 100) }), wall: () => ({ t: 'wall', d: num(k.d, -400, -2500, 2500), v: num(k.v, 40, 5, 100) }), wait: () => ({ t: 'wait', s: num(k.s, 1, 0, 60) }), place: () => ({ t: 'place', x: num(k.x, 150, -181, 2181), y: num(k.y, 155, 0, 1143), h: num(k.h, 90, -720, 720), s: num(k.s, 3, 0, 60), ...(k.low ? { low: true } : null) }), home: () => ({ t: 'home', side: k.side === 'R' ? 'R' : 'L' }), do: () => ACTS[k.a] && ({ t: 'do', a: k.a, ...(k.a === 'm04f' && k.skip != null && k.skip !== '' ? { skip: num(k.skip, 1, 0, 2) | 0 } : null), v: num(k.v, 40, 5, 100), from: k.from === '' || k.from == null ? '' : num(k.from, 0, 0, 3) | 0 }) }[k.t] || (() => null))()).filter(Boolean) }); }
  return o;
}
root.BG = { simulate, score, monte, code, example, full, check, targets, solidsOf, outline, inLaunch, inHome, armsIn, rampAt, MIDMAT, REST, dockOf, freshState, norm, ACTS, NAMES, MAX, SOLIDS, DOCKS, LINES, TABLE, LAUNCH_R, MATCH, TOKENS, ROBOT, DO, GO, HOME };
if (typeof module !== 'undefined') module.exports = root.BG;
})(typeof window !== 'undefined' ? window : globalThis);
