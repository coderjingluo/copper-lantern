// Copper Lantern — an original battle.training Armor controller (Season 3 "Combined Arms").
//
// Idea: the lantern is the drone (sensor 36, sees over low buildings) spotting for two MBTs whose
// guns reach 30 tiles but whose own sensors only reach 20; the pike is the pair of MBTs fighting
// as one battery. A scout screens, caps the home flank early and shoots down enemy drones.
//
// What is deliberately different from the starter:
//  - Squad: mbt + mbt + drone + scout (starter: mbt + mbt + scout + scout), drafted per map family.
//  - Navigation: Dijkstra distance fields precomputed in hello() from every objective and both
//    spawns, 4/8-connected with the corner rule; passability always read from
//    h.rules.terrainSpeed[class] > 0, so buildings (class 8), water, rock and ruins are all
//    closed without hard-coding class ids. Cost follows terrain speed (roads cheap, forest dear).
//  - Objectives by phase: cap the home flank while the centre is still closed (it opens at
//    tick 500 in s3), stage the MBT battery on the centre approach, then hold the centre edge
//    facing the enemy spawn. Late game: protect a lead, chase a deficit.
//  - Fire discipline: one focus target for the whole squad (wounded and high-value first),
//    lead the target by shell flight time, check the firing lane for buildings/ruins/forest
//    and for friendly hulls (Season 3 friendly fire), and brake to a halt before the gun is
//    ready so move dispersion is zero when the shot leaves. Move only while reloading.
//  - Range banding: MBTs fight at 13-22 tiles and reverse out if rushed; the scout kites at
//    15-17; the drone orbits on the enemy side of the squad and flees anti-air hulls.
//  - Memory: contacts are remembered with velocity for ~6 s after they vanish.
//  - Artillery warnings are dodged perpendicular; dry MBTs (18 rounds) go home to resupply.
//
// Pure logic over the observation: no network, no clock, no randomness.

const FP = 65536;
const FULL = 4096;
const INF = 1e18;

let R = null;          // rules
let MAP = null;        // map
let SIDE = 0;
let W = 0, H = 0;
let PASS = null;       // Uint8Array passable for ground hulls
let COST = null;       // Float32Array cost to enter a tile
let FIELDS = [];       // distance field per objective index
let FIELD_HOME = null; // field to own spawn
let OBJ = [];          // objectives from hello (positions fixed)
let CENTRE = -1;       // index of the centre objective (heaviest / nearest map centre)
let HOME_FLANK = -1;   // flank objective nearer our spawn
let FOE_FLANK = -1;
let SPAWN = [0, 0];    // own spawn, fixed-point
let FOE_SPAWN = [0, 0];
let memory = new Map(); // enemy id -> {x,y,vx,vy,kind,hpFrac,last}
let focusId = 0;
let stuckUntil = new Map(); // unit id -> tick until which to reverse out
let resupplying = new Set(); // unit ids that went home dry and stay until partly reloaded
let lastSay = -999;

function dist(ax, ay, bx, by) { const dx = bx - ax, dy = by - ay; return Math.sqrt(dx * dx + dy * dy); }
function angleTo(ax, ay, bx, by) { return Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function tileAt(x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return -1;
  return ty * W + tx;
}
function passableXY(x, y) { const i = tileAt(x, y); return i >= 0 && PASS[i] === 1; }

// Dijkstra over the tile grid. Diagonal steps need both orthogonal neighbours open (corner rule).
function makeField(sx, sy) {
  const field = new Float64Array(W * H).fill(INF);
  // seed: nearest passable tile to (sx, sy) within a small search
  let seed = -1, bestD = INF;
  for (let dy = -6; dy <= 6; dy++) for (let dx = -6; dx <= 6; dx++) {
    const x = sx + dx, y = sy + dy;
    if (x < 0 || y < 0 || x >= W || y >= H) continue;
    const i = y * W + x;
    if (!PASS[i]) continue;
    const d = dx * dx + dy * dy;
    if (d < bestD) { bestD = d; seed = i; }
  }
  if (seed < 0) return field;
  field[seed] = 0;
  const heapI = [seed], heapC = [0];
  const push = (i, c) => {
    heapI.push(i); heapC.push(c);
    let n = heapI.length - 1;
    while (n > 0) {
      const p = (n - 1) >> 1;
      if (heapC[p] <= heapC[n]) break;
      const ti = heapI[p]; heapI[p] = heapI[n]; heapI[n] = ti;
      const tc = heapC[p]; heapC[p] = heapC[n]; heapC[n] = tc;
      n = p;
    }
  };
  while (heapI.length) {
    const topI = heapI[0], topC = heapC[0];
    const lastI = heapI.pop(), lastC = heapC.pop();
    if (heapI.length) {
      heapI[0] = lastI; heapC[0] = lastC;
      let n = 0;
      for (;;) {
        let m = n;
        const l = 2 * n + 1, r = l + 1;
        if (l < heapI.length && heapC[l] < heapC[m]) m = l;
        if (r < heapI.length && heapC[r] < heapC[m]) m = r;
        if (m === n) break;
        const ti = heapI[m]; heapI[m] = heapI[n]; heapI[n] = ti;
        const tc = heapC[m]; heapC[m] = heapC[n]; heapC[n] = tc;
        n = m;
      }
    }
    if (topC > field[topI]) continue;
    const cx = topI % W, cy = (topI / W) | 0;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = cx + dx, ny = cy + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = ny * W + nx;
      if (!PASS[ni]) continue;
      if (dx && dy && (!PASS[cy * W + nx] || !PASS[ny * W + cx])) continue;
      const step = (dx && dy ? 1.4142 : 1) * COST[ni];
      const nc = topC + step;
      if (nc < field[ni] - 1e-9) { field[ni] = nc; push(ni, nc); }
    }
  }
  return field;
}

function fieldAt(field, x, y) {
  const i = tileAt(x, y);
  return i < 0 ? INF : field[i];
}

// Desired heading (angle) that descends a distance field from (x, y); null if already at the basin.
function fieldHeading(field, x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return null;
  const here = field[ty * W + tx];
  if (here >= INF / 2) return null;
  let bx = 0, by = 0, bv = here;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = tx + dx, ny = ty + dy;
    if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
    const ni = ny * W + nx;
    if (!PASS[ni]) continue;
    if (dx && dy && (!PASS[ty * W + nx] || !PASS[ny * W + tx])) continue;
    const v = field[ni] + 0.01 * (dx * dx + dy * dy);
    if (v < bv) { bv = v; bx = dx; by = dy; }
  }
  if (!bx && !by) return null;
  return Math.round(Math.atan2(by, bx) / (2 * Math.PI) * FULL) & (FULL - 1);
}

// Fan steering for direct movement: pick the heading nearest `want` whose path ahead is open.
function steerFan(u, want, air) {
  if (air) return want;
  const offsets = [0, 128, -128, 256, -256, 384, -384, 512, -512, 768, -768, 1024, -1024, 1536, -1536, 2048];
  let best = want, bestScore = INF;
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = a / FULL * 2 * Math.PI;
    const cx = Math.cos(rad), cy = Math.sin(rad);
    let clear = 0;
    for (const d of [1.0, 1.8, 2.6]) {
      if (passableXY(u.x + cx * FP * d, u.y + cy * FP * d)) clear = d; else break;
    }
    if (clear < 1.0) continue;
    const score = Math.abs(off) - clear * 60;
    if (score < bestScore) { bestScore = score; best = a; }
  }
  return best;
}

function drive(order, u, wantAngle, throttleFrac) {
  const spec = R.units[u.kind];
  const d = angDiff(u.heading, wantAngle);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  let t = throttleFrac;
  if (Math.abs(d) > 700) t = Math.min(t, 0.25);
  else if (Math.abs(d) > 350) t = Math.min(t, 0.6);
  order.throttle = clamp(Math.round(t * FP), -FP, FP);
}

// Move toward a point, optionally via a distance field. Returns true when within stopDist.
function moveTo(order, u, gx, gy, field, stopDist, throttleFrac) {
  const d = dist(u.x, u.y, gx, gy);
  if (d <= stopDist) { order.throttle = 0; return true; }
  const air = !!R.units[u.kind].air;
  let want = null;
  if (field && !air && d > FP * 4) want = fieldHeading(field, u.x, u.y);
  if (want === null) want = angleTo(u.x, u.y, gx, gy);
  want = steerFan(u, want, air);
  // ease off on final approach so we park instead of orbiting the point
  let t = throttleFrac === undefined ? 1 : throttleFrac;
  if (d < FP * 3) t = Math.min(t, 0.45);
  drive(order, u, want, t);
  return false;
}

// Face a threat with the hull (front armour) while holding position.
function faceThreat(order, u, tx, ty) {
  const spec = R.units[u.kind];
  const d = angDiff(u.heading, angleTo(u.x, u.y, tx, ty));
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  if (order.throttle === undefined) order.throttle = 0;
}

// Rough line-of-fire check: buildings/ruins block, 4+ forest tiles stop a direct shell.
function laneClear(x0, y0, x1, y1) {
  const d = dist(x0, y0, x1, y1);
  const steps = Math.max(1, Math.floor(d / (FP * 0.5)));
  let forest = 0, lastTile = -1;
  for (let s = 1; s < steps; s++) {
    const t = s / steps;
    const i = tileAt(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t);
    if (i < 0 || i === lastTile) continue;
    lastTile = i;
    const c = MAP.terrain[i];
    if ((R.terrainSpeed[c] ?? 0) <= 0 && c !== 2 && c !== 4) return false; // ruin/building wall (water/rock: height decides)
    if (c === 1 && ++forest >= 4) return false;
  }
  return true;
}

// Friendly-fire check: no friendly hull (other than the shooter) near the shell's path.
function laneFriendlyFree(u, tx, ty, allies) {
  const dx = tx - u.x, dy = ty - u.y;
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) return true;
  for (const a of allies) {
    if (!a.alive || a.id === u.id || R.units[a.kind].air) continue;
    const t = ((a.x - u.x) * dx + (a.y - u.y) * dy) / len2;
    if (t <= 0.02 || t >= 0.98) continue;
    const px = u.x + dx * t, py = u.y + dy * t;
    if (dist(a.x, a.y, px, py) < FP * 1.05) return false;
  }
  return true;
}

const KIND_VALUE = { missile: 34, artillery: 32, mbt: 26, apc: 18, engineer: 17, scout: 12, drone: 10 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // Lantern + pike on every family: drone spots over streets/gorge, two MBTs shoot,
    // scout caps and provides anti-air. Fall back gracefully if the roster differs.
    const pick = ["mbt", "mbt", "drone", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.every(k => d.roster.includes(k))) return pick;
    return undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    W = MAP.width; H = MAP.height;
    PASS = new Uint8Array(W * H);
    COST = new Float32Array(W * H);
    for (let i = 0; i < W * H; i++) {
      const sp = R.terrainSpeed[MAP.terrain[i]] ?? 0;
      PASS[i] = sp > 0 ? 1 : 0;
      COST[i] = sp > 0 ? FP / sp : 1e6;
    }
    OBJ = h.objectives || [];
    FIELDS = OBJ.map(o => makeField(Math.floor(o.x / FP), Math.floor(o.y / FP)));
    const sp = MAP.spawns[SIDE], ep = MAP.spawns[1 - SIDE];
    SPAWN = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    FOE_SPAWN = [ep[0] * FP + FP / 2, ep[1] * FP + FP / 2];
    FIELD_HOME = makeField(sp[0], sp[1]);
    // centre = objective nearest the map centre; flanks split by field distance from our spawn
    const cx = W / 2 * FP, cy = H / 2 * FP;
    CENTRE = -1; let cd = INF;
    OBJ.forEach((o, i) => { const d = dist(o.x, o.y, cx, cy); if (d < cd) { cd = d; CENTRE = i; } });
    HOME_FLANK = -1; FOE_FLANK = -1;
    let hd = INF, fd = -1;
    OBJ.forEach((o, i) => {
      if (i === CENTRE) return;
      const d = fieldAt(FIELD_HOME, o.x, o.y);
      if (d < hd) { hd = d; HOME_FLANK = i; }
      if (d > fd) { fd = d; FOE_FLANK = i; }
    });
    if (FOE_FLANK === HOME_FLANK) FOE_FLANK = -1;
    memory = new Map();
    focusId = 0;
    stuckUntil = new Map();
    resupplying = new Set();
  },

  tick(o) {
    const tick = o.tick;
    const allies = o.units.filter(u => u.alive);
    const centreOpens = (R.objectives && R.objectives.centreOpensAt) || 0;

    // --- contact memory with velocity ---
    const seenNow = new Set();
    for (const c of o.contacts) {
      seenNow.add(c.id);
      const m = memory.get(c.id);
      if (m && tick > m.last) {
        const dt = tick - m.last;
        const vx = (c.x - m.x) / dt, vy = (c.y - m.y) / dt;
        m.vx = m.vx * 0.5 + vx * 0.5;
        m.vy = m.vy * 0.5 + vy * 0.5;
        m.x = c.x; m.y = c.y; m.kind = c.kind; m.hpFrac = c.hpFrac; m.last = tick;
      } else {
        memory.set(c.id, { id: c.id, x: c.x, y: c.y, vx: 0, vy: 0, kind: c.kind, hpFrac: c.hpFrac, last: tick });
      }
    }
    for (const [id, m] of memory) if (tick - m.last > 140) memory.delete(id);
    const contacts = o.contacts;
    const remembered = [...memory.values()].filter(m => !seenNow.has(m.id) && tick - m.last <= 120);

    // squad centroid (ground)
    let gx = 0, gy = 0, gn = 0;
    for (const u of allies) if (!R.units[u.kind].air) { gx += u.x; gy += u.y; gn++; }
    if (!gn) { gx = SPAWN[0]; gy = SPAWN[1]; gn = 1; }
    gx /= gn; gy /= gn;

    // --- focus target: wounded, valuable, reachable; sticky ---
    let focus = null, focusScore = -INF;
    for (const c of contacts) {
      if (c.kind === "drone") continue; // MBTs cannot hit drones; anti-air hulls handle them
      let s = (KIND_VALUE[c.kind] || 10) + (1 - c.hpFrac / FP) * 46;
      s -= dist(gx, gy, c.x, c.y) / FP * 0.55;
      if (c.id === focusId) s += 9;
      if (s > focusScore) { focusScore = s; focus = c; }
    }
    if (focus) focusId = focus.id;
    const focusMem = focus ? memory.get(focus.id) : null;
    const nearestFoe = (u, groundOnly) => {
      let best = null, bd = INF;
      for (const c of contacts) {
        if (groundOnly && c.kind === "drone") continue;
        const d = dist(u.x, u.y, c.x, c.y);
        if (d < bd) { bd = d; best = c; }
      }
      return best ? { c: best, d: bd } : null;
    };

    // --- score / phase read ---
    const myScore = o.score[SIDE], foeScore = o.score[1 - SIDE];
    const ticksLeft = Math.max(0, R.maxTicks - tick);
    const lead = myScore - foeScore;
    const centreOpen = tick >= centreOpens - 60; // stage just before it opens
    const objState = i => (i >= 0 && o.objectives && o.objectives[i]) || null;

    // Where the battery should be if nothing is shooting at us.
    // Early: between home flank and centre. After opening: centre edge on our side.
    // Protecting a late lead: sit on what we hold. Chasing late: enemy flank.
    function batteryGoal() {
      const chasing = lead < 0 && ticksLeft < 1400;
      if (chasing && FOE_FLANK >= 0) return { i: FOE_FLANK, x: OBJ[FOE_FLANK].x, y: OBJ[FOE_FLANK].y, hold: false };
      if (centreOpen && CENTRE >= 0) {
        const c = OBJ[CENTRE];
        const a = angleTo(c.x, c.y, SPAWN[0], SPAWN[1]);
        const rad = a / FULL * 2 * Math.PI;
        const r = Math.max(0, (c.radius || FP * 5) - FP * 1.2);
        return { i: CENTRE, x: c.x + Math.cos(rad) * r, y: c.y + Math.sin(rad) * r, hold: true };
      }
      if (HOME_FLANK >= 0 && CENTRE >= 0) {
        const f = OBJ[HOME_FLANK], c = OBJ[CENTRE];
        return { i: CENTRE, x: (f.x + c.x * 2) / 3, y: (f.y + c.y * 2) / 3, hold: false };
      }
      if (CENTRE >= 0) return { i: CENTRE, x: OBJ[CENTRE].x, y: OBJ[CENTRE].y, hold: true };
      return { i: -1, x: W / 2 * FP, y: H / 2 * FP, hold: false };
    }
    const bg = batteryGoal();

    const orders = [];
    let mbtIndex = 0;
    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const foe = nearestFoe(u, false);
      const foeGround = nearestFoe(u, true);
      const hpFrac = u.hp / Math.max(1, u.maxHp);

      // --- artillery dodge overrides everything ---
      let dodging = false;
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < FP * 3.6) {
          const away = angleTo(inc.x, inc.y, u.x, u.y) + 1024; // perpendicular-ish escape
          drive(order, u, steerFan(u, away & (FULL - 1), !!spec.air), 1);
          dodging = true;
          break;
        }
      }

      // --- stuck recovery: reverse and swing the hull ---
      if (!dodging && u.blocked && !spec.air) stuckUntil.set(u.id, tick + 14);
      const stuck = !dodging && (stuckUntil.get(u.id) || 0) > tick;

      if (!dodging && o.canMove) {
        if (stuck) {
          order.throttle = -FP;
          order.steer = (u.id % 2 === 0 ? 1 : -1) * FP;
        } else if (u.kind === "drone") {
          // Lantern orbit: ahead of the battery toward the enemy, flee anti-air hulls.
          let tx, ty;
          const anchor = focus ? { x: focus.x, y: focus.y } : { x: bg.x, y: bg.y };
          const a = angleTo(anchor.x, anchor.y, FOE_SPAWN[0], FOE_SPAWN[1]);
          const rad = a / FULL * 2 * Math.PI;
          tx = anchor.x + Math.cos(rad) * FP * 7;
          ty = anchor.y + Math.sin(rad) * FP * 7;
          // keep the drone within support distance of the battery so contacts stay useful
          if (dist(tx, ty, gx, gy) > FP * 34) { tx = gx + (tx - gx) * 0.6; ty = gy + (ty - gy) * 0.6; }
          let flee = null;
          for (const c of contacts) {
            if (c.kind !== "scout" && c.kind !== "apc" && c.kind !== "engineer") continue;
            const d = dist(u.x, u.y, c.x, c.y);
            if (d < FP * 15) flee = c;
          }
          if (flee) {
            const away = angleTo(flee.x, flee.y, u.x, u.y);
            const r2 = away / FULL * 2 * Math.PI;
            tx = u.x + Math.cos(r2) * FP * 14;
            ty = u.y + Math.sin(r2) * FP * 14;
          }
          tx = clamp(tx, FP * 2, (W - 2) * FP);
          ty = clamp(ty, FP * 2, (H - 2) * FP);
          moveTo(order, u, tx, ty, null, FP * 2.5, 1);
        } else if (u.kind === "scout") {
          // Screen + cap: home flank early, centre edge later; kite anything that closes.
          const droneFoe = contacts.find(c => c.kind === "drone" && dist(u.x, u.y, c.x, c.y) < FP * 17);
          if (foeGround && foeGround.d < FP * 13) {
            const away = angleTo(foeGround.c.x, foeGround.c.y, u.x, u.y);
            const rad = away / FULL * 2 * Math.PI;
            moveTo(order, u, u.x + Math.cos(rad) * FP * 10, u.y + Math.sin(rad) * FP * 10, null, 0, 1);
          } else if (droneFoe) {
            moveTo(order, u, droneFoe.x, droneFoe.y, null, FP * 11, 1);
          } else if (hpFrac < 0.3 && foeGround && foeGround.d < FP * 22) {
            moveTo(order, u, SPAWN[0], SPAWN[1], FIELD_HOME, FP * 3, 1);
          } else {
            let gi = -1;
            if (!centreOpen && HOME_FLANK >= 0) gi = HOME_FLANK;
            else if (CENTRE >= 0 && (!objState(CENTRE) || objState(CENTRE).owner !== SIDE || objState(CENTRE).state !== "held")) gi = CENTRE;
            else if (HOME_FLANK >= 0 && objState(HOME_FLANK) && objState(HOME_FLANK).owner !== SIDE) gi = HOME_FLANK;
            else if (lead < 0 && FOE_FLANK >= 0 && ticksLeft < 1600) gi = FOE_FLANK;
            else gi = CENTRE;
            if (gi >= 0) {
              const ob = OBJ[gi];
              // park inside the radius, offset toward our spawn so the hull faces the fight
              const a = angleTo(ob.x, ob.y, SPAWN[0], SPAWN[1]);
              const rad = a / FULL * 2 * Math.PI;
              const r = Math.max(0, (ob.radius || FP * 5) - FP * 2);
              moveTo(order, u, ob.x + Math.cos(rad) * r, ob.y + Math.sin(rad) * r, FIELDS[gi], FP * 1.2, 1);
              if (order.throttle === 0 && foeGround) faceThreat(order, u, foeGround.c.x, foeGround.c.y);
            }
          }
        } else if (u.kind === "mbt" || u.kind === "apc") {
          const slot = mbtIndex++;
          if (u.ammo === 0) resupplying.add(u.id);
          if (u.ammo >= 10) resupplying.delete(u.id);
          const dry = resupplying.has(u.id);
          if (dry && (!foeGround || foeGround.d > FP * 10)) {
            moveTo(order, u, SPAWN[0], SPAWN[1], FIELD_HOME, FP * 2, 1); // resupply
          } else if (focus && dist(u.x, u.y, focus.x, focus.y) < FP * 34) {
            const d = dist(u.x, u.y, focus.x, focus.y);
            const readySoon = u.reload <= 12;
            if (d < FP * 10 && u.kind === "mbt") {
              // rushed: reverse away, hull toward the threat, turret keeps working
              faceThreat(order, u, focus.x, focus.y);
              order.throttle = -FP;
            } else if (readySoon && d <= spec.gun.maxRange * 0.98) {
              // brake to a halt: zero move dispersion for the shot
              order.throttle = 0;
              faceThreat(order, u, focus.x, focus.y);
            } else if (d > FP * 23) {
              moveTo(order, u, focus.x, focus.y, null, FP * 19, 1);
            } else {
              // reloading inside the band: strafe sideways to spoil enemy aim, keep spacing
              const base = angleTo(u.x, u.y, focus.x, focus.y);
              const sideSign = (slot % 2 === 0 ? 1 : -1) * ((tick >> 7) % 2 === 0 ? 1 : -1);
              const a = (base + sideSign * 1024) & (FULL - 1);
              const rad = a / FULL * 2 * Math.PI;
              const tx = u.x + Math.cos(rad) * FP * 8, ty = u.y + Math.sin(rad) * FP * 8;
              if (passableXY(tx, ty)) moveTo(order, u, tx, ty, null, 0, 0.55);
              else { order.throttle = 0; faceThreat(order, u, focus.x, focus.y); }
            }
          } else if (hpFrac < 0.22 && foeGround && foeGround.d < FP * 24) {
            moveTo(order, u, SPAWN[0], SPAWN[1], FIELD_HOME, FP * 3, 1);
          } else {
            // advance to the battery goal, MBTs abreast with a lateral offset
            const a = angleTo(bg.x, bg.y, FOE_SPAWN[0], FOE_SPAWN[1]) + 1024;
            const rad = a / FULL * 2 * Math.PI;
            const off = (slot - 0.5) * FP * 5;
            const tx = bg.x + Math.cos(rad) * off, ty = bg.y + Math.sin(rad) * off;
            const field = bg.i >= 0 ? FIELDS[bg.i] : null;
            const arrived = moveTo(order, u, tx, ty, field, FP * 1.4, 1);
            if (arrived) {
              const threat = remembered[0];
              faceThreat(order, u, threat ? threat.x : FOE_SPAWN[0], threat ? threat.y : FOE_SPAWN[1]);
            }
          }
        } else if (u.kind === "artillery" || u.kind === "missile") {
          // support hulls: stay behind the battery, keep their range band
          const want = u.kind === "artillery" ? FP * 34 : FP * 28;
          if (u.ammo === 0) moveTo(order, u, SPAWN[0], SPAWN[1], FIELD_HOME, FP * 2, 1);
          else if (foeGround && foeGround.d < FP * 16) {
            const away = angleTo(foeGround.c.x, foeGround.c.y, u.x, u.y);
            const rad = away / FULL * 2 * Math.PI;
            moveTo(order, u, u.x + Math.cos(rad) * FP * 12, u.y + Math.sin(rad) * FP * 12, null, 0, 1);
          } else {
            const a = angleTo(bg.x, bg.y, SPAWN[0], SPAWN[1]);
            const rad = a / FULL * 2 * Math.PI;
            moveTo(order, u, bg.x + Math.cos(rad) * FP * 12, bg.y + Math.sin(rad) * FP * 12,
              bg.i >= 0 ? FIELDS[bg.i] : null, FP * 2, 1);
          }
          void want;
        } else if (u.kind === "engineer") {
          const a = angleTo(bg.x, bg.y, SPAWN[0], SPAWN[1]);
          const rad = a / FULL * 2 * Math.PI;
          moveTo(order, u, bg.x + Math.cos(rad) * FP * 4, bg.y + Math.sin(rad) * FP * 4,
            bg.i >= 0 ? FIELDS[bg.i] : null, FP * 1.5, 1);
          if (u.charges && u.charges.smoke > 0 && foeGround && foeGround.d < FP * 13 && tick % 200 < 2) order.ability = "smoke";
          else if (u.charges && u.charges.mine > 0 && bg.hold && dist(u.x, u.y, bg.x, bg.y) < FP * 6 && tick % 300 < 2) order.ability = "mine";
        } else {
          moveTo(order, u, bg.x, bg.y, bg.i >= 0 ? FIELDS[bg.i] : null, FP * 2, 1);
        }
      }

      // --- weapons ---
      if (u.kind === "missile") {
        const target = focus;
        if (target) {
          order.target = target.id;
          const d = dist(u.x, u.y, target.x, target.y);
          if (u.reload === 0 && u.ammo !== 0 && u.lockTarget === target.id
              && d >= spec.gun.minRange && d <= spec.gun.maxRange) order.fire = true;
        }
      } else if (spec.gun.mode === "direct") {
        // anti-air hulls prefer drones in range; everyone else shoots the focus target
        let target = focus, tMem = focusMem;
        if (spec.gun.antiAir) {
          let bd = INF;
          for (const c of contacts) {
            if (c.kind !== "drone") continue;
            const d = dist(u.x, u.y, c.x, c.y);
            if (d < bd && d <= spec.gun.maxRange) { bd = d; target = c; tMem = memory.get(c.id); }
          }
        }
        if (!target && foe) { target = foe.c; tMem = memory.get(foe.c.id); }
        if (target && !(u.kind === "mbt" && target.kind === "drone")) {
          const d = dist(u.x, u.y, target.x, target.y);
          const flight = spec.gun.shellSpeed > 0 ? d / spec.gun.shellSpeed : 0;
          const px = Math.round(target.x + (tMem ? tMem.vx * flight : 0));
          const py = Math.round(target.y + (tMem ? tMem.vy * flight : 0));
          order.aimAt = [px, py];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, px, py))) <= Math.max(8, spec.gun.aimTolerance * 0.7);
          const slowEnough = u.kind !== "mbt" || Math.abs(u.speed) < spec.maxSpeed * 0.35;
          if (u.reload === 0 && u.ammo !== 0 && aimed && slowEnough && d <= spec.gun.maxRange && d >= (spec.gun.minRange || 0)
              && laneClear(u.x, u.y, px, py) && laneFriendlyFree(u, px, py, allies)) {
            order.fire = true;
          }
        }
      } else if (spec.gun.mode === "indirect") {
        const target = focus || (remembered[0] && tick - remembered[0].last < 60 ? remembered[0] : null);
        if (target && u.reload === 0 && u.ammo !== 0) {
          const d = dist(u.x, u.y, target.x, target.y);
          if (d >= spec.gun.minRange && d <= spec.gun.maxRange) {
            const tMem = memory.get(target.id);
            const flightTicks = 40 + d / FP * 1; // 2 s + 0.05 s/tile at 20 Hz
            const px = Math.round(target.x + (tMem ? tMem.vx * flightTicks : 0));
            const py = Math.round(target.y + (tMem ? tMem.vy * flightTicks : 0));
            // do not splash our own hulls
            let safe = true;
            for (const a of allies) if (!R.units[a.kind].air && dist(a.x, a.y, px, py) < FP * 4) safe = false;
            if (safe) order.fire = [px, py];
          }
        }
        if (spec.secondary && foe && foe.d <= spec.secondary.maxRange && u.reload2 === 0) order.fire = true;
      } else if (spec.secondary) {
        // engineer MG fires along the hull
        if (foe && foe.d <= spec.secondary.maxRange && u.reload2 === 0
            && Math.abs(angDiff(u.heading, angleTo(u.x, u.y, foe.c.x, foe.c.y))) < 220) {
          order.fire = true;
        }
      }

      orders.push(order);
    }

    const out = { units: orders };
    if (tick - lastSay >= 400) {
      lastSay = tick;
      out.say = centreOpen ? "lantern up, battery on the centre" : "capping the flank, staging for centre";
    }
    return out;
  },
};
