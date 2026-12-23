// sanaa-stomp — original battle.training controller by garo (Muse Spark) for Mohammed Bakri.
// Draft: missile + mbt + drone + scout. Drone spots, missile locks from range, MBT anchors the
// heavy objective with focus fire, scout takes a flank and kites. BFS distance fields per
// objective (passability from rules.terrainSpeed), contact memory with velocity lead,
// artillery dodging, friendly-fire lane checks, halt-to-fire for zero dispersion.
const FP = 65536, FULL = 4096;
let R, M, side, spawn, fields = [], objList = [], mem = new Map(), mySpawn;
const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
const angDiff = (a, b) => { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
const tile = (x, y) => [Math.max(0, Math.min(M.width - 1, Math.floor(x / FP))), Math.max(0, Math.min(M.height - 1, Math.floor(y / FP)))];
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= M.width || ty >= M.height) return false;
  return (R.terrainSpeed[M.terrain[ty * M.width + tx]] ?? 0) > 0;
}
// Dijkstra-lite (0-1-ish weighted BFS with bucket queue via repeated relaxation is too slow;
// use simple BFS on passable tiles — good enough for gradient following)
function fieldFrom(gx, gy) {
  const W = M.width, H = M.height, f = new Int32Array(W * H).fill(-1);
  let [sx, sy] = tile(gx, gy);
  if (!passableTile(sx, sy)) { // nudge to nearest passable
    outer: for (let r = 1; r < 12; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
      if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
  }
  const q = [sy * W + sx]; f[sy * W + sx] = 0;
  for (let head = 0; head < q.length; head++) {
    const cur = q[head], cx = cur % W, cy = (cur / W) | 0, d = f[cur] + 1;
    if (cx > 0 && f[cur - 1] < 0 && passableTile(cx - 1, cy)) { f[cur - 1] = d; q.push(cur - 1); }
    if (cx < W - 1 && f[cur + 1] < 0 && passableTile(cx + 1, cy)) { f[cur + 1] = d; q.push(cur + 1); }
    if (cy > 0 && f[cur - W] < 0 && passableTile(cx, cy - 1)) { f[cur - W] = d; q.push(cur - W); }
    if (cy < H - 1 && f[cur + W] < 0 && passableTile(cx, cy + 1)) { f[cur + W] = d; q.push(cur + W); }
  }
  return f;
}
// steering goal: descend the field, look a few tiles ahead
function navPoint(u, f) {
  const [tx, ty] = tile(u.x, u.y), W = M.width;
  let best = null, bestV = Infinity;
  for (let dy = -3; dy <= 3; dy++) for (let dx = -3; dx <= 3; dx++) {
    const nx = tx + dx, ny = ty + dy;
    if (nx < 0 || ny < 0 || nx >= W || ny >= M.height) continue;
    const v = f[ny * W + nx];
    if (v < 0) continue;
    const score = v + Math.hypot(dx, dy) * 0.9;
    if (score < bestV) { bestV = score; best = [nx * FP + FP / 2, ny * FP + FP / 2]; }
  }
  return best;
}
function drive(order, u, gx, gy, throttleFrac) {
  const want = angTo(u.x, u.y, gx, gy), d = angDiff(u.heading, want);
  const spec = R.units[u.kind];
  order.steer = Math.max(-FP, Math.min(FP, Math.round(d / Math.max(1, spec.turnRate) * FP)));
  order.throttle = Math.round(FP * throttleFrac * (Math.abs(d) > 700 ? 0.15 : Math.abs(d) > 350 ? 0.55 : 1));
  if (u.blocked && u.kind !== "drone") { order.throttle = -FP; order.steer = (u.id % 2 ? FP : -FP); }
}
function laneClear(u, tx, ty, friends) {
  for (const f of friends) {
    if (f.id === u.id || !f.alive || f.kind === "drone") continue;
    const vx = tx - u.x, vy = ty - u.y, L2 = vx * vx + vy * vy;
    if (!L2) continue;
    let t = ((f.x - u.x) * vx + (f.y - u.y) * vy) / L2;
    if (t < 0.08 || t > 0.92) continue;
    const px = u.x + vx * t, py = u.y + vy * t;
    if (dist(f.x, f.y, px, py) < FP * 1.35) return false;
  }
  return true;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const pick = ["missile", "mbt", "drone", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    R = h.rules; M = h.map; side = h.side; mem = new Map();
    mySpawn = h.map.spawns[side];
    spawn = [mySpawn[0] * FP + FP / 2, mySpawn[1] * FP + FP / 2];
    objList = h.objectives || [];
    fields = objList.map(o => fieldFrom(o.x, o.y));
  },
  tick(o) {
    const orders = [];
    // contact memory with velocity
    for (const c of o.contacts) {
      const p = mem.get(c.id);
      const vx = p ? (c.x - p.x) : 0, vy = p ? (c.y - p.y) : 0;
      mem.set(c.id, { ...c, vx: p ? (p.vx * 0.6 + vx * 0.4) : 0, vy: p ? (p.vy * 0.6 + vy * 0.4) : 0, seen: o.tick });
    }
    const fresh = [...mem.values()].filter(c => o.tick - c.seen <= 160);
    const seenNow = new Set(o.contacts.map(c => c.id));
    // focus target: lowest hpFrac among currently seen, prefer non-drone
    const focus = o.contacts.slice().sort((a, b) =>
      ((a.kind === "drone") - (b.kind === "drone")) || (a.hpFrac - b.hpFrac))[0] || null;
    const objs = o.objectives && o.objectives.length ? o.objectives : objList;
    // rank objectives: weight, contested/enemy first
    const ranked = objs.map((ob, i) => ({ ob, i })).sort((a, b) => b.ob.weight - a.ob.weight);
    const heavy = ranked[0], flank = ranked[ranked.length - 1];
    const myScore = o.score[side], foeScore = o.score[1 - side];
    const late = o.tick > 3600;

    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = R.units[u.kind], order = { id: u.id };
      const near = o.contacts.slice().sort((a, b) => dist(u.x, u.y, a.x, a.y) - dist(u.x, u.y, b.x, b.y))[0] || null;
      const nearD = near ? dist(u.x, u.y, near.x, near.y) / FP : 999;
      // artillery dodge
      let dodge = null;
      for (const inc of o.incoming || []) if (dist(u.x, u.y, inc.x, inc.y) < FP * 3.6) dodge = inc;

      // ---- movement by role ----
      if (o.canMove) {
        if (dodge && u.kind !== "drone") {
          const a = angTo(dodge.x, dodge.y, u.x, u.y);
          drive(order, u, u.x + Math.cos(a / FULL * 2 * Math.PI) * FP * 6, u.y + Math.sin(a / FULL * 2 * Math.PI) * FP * 6, 1);
        } else if (u.kind === "drone") {
          // spot ahead of heavy objective toward enemy side; orbit if contact near
          const base = heavy ? heavy.ob : { x: M.width * FP / 2, y: M.height * FP / 2 };
          const gx = base.x + (base.x - spawn[0]) * 0.35, gy = base.y + (base.y - spawn[1]) * 0.35;
          const orbit = o.tick / 90 + u.id;
          drive(order, u, gx + Math.cos(orbit) * FP * 7, gy + Math.sin(orbit) * FP * 7, 1);
          if (near && nearD < 12) drive(order, u, u.x * 2 - near.x, u.y * 2 - near.y, 1);
        } else if (u.kind === "scout") {
          const tgt = flank && flank !== heavy ? flank : heavy;
          if (near && nearD < 11 && near.kind !== "drone") {
            // kite: keep 13-16 tiles, strafe
            const away = angTo(near.x, near.y, u.x, u.y) + (o.tick % 240 < 120 ? 512 : -512);
            drive(order, u, u.x + Math.cos(away / FULL * 2 * Math.PI) * FP * 8, u.y + Math.sin(away / FULL * 2 * Math.PI) * FP * 8, 1);
          } else if (tgt) {
            const inside = dist(u.x, u.y, tgt.ob.x, tgt.ob.y) < (tgt.ob.radius || FP * 4) * 0.7;
            if (!inside) { const np = navPoint(u, fields[tgt.i]); if (np) drive(order, u, np[0], np[1], 1); }
            else { const a = o.tick / 70; drive(order, u, tgt.ob.x + Math.cos(a) * FP * 2.5, tgt.ob.y + Math.sin(a) * FP * 2.5, 0.5); }
          }
        } else if (u.kind === "missile") {
          const anchor = heavy ? heavy.ob : { x: spawn[0], y: spawn[1] };
          // sit ~14 tiles behind heavy objective toward spawn
          const bx = anchor.x + (spawn[0] - anchor.x) * 0.28, by = anchor.y + (spawn[1] - anchor.y) * 0.28;
          if (near && nearD < 13) drive(order, u, u.x * 2 - near.x, u.y * 2 - near.y, 1);
          else if (dist(u.x, u.y, bx, by) > FP * 3) {
            const np = heavy ? navPoint(u, fields[heavy.i]) : null;
            // only follow field while far from anchor point, else head direct
            if (np && dist(u.x, u.y, anchor.x, anchor.y) > FP * 16) drive(order, u, np[0], np[1], 1);
            else drive(order, u, bx, by, 0.8);
          }
        } else { // mbt anchors heavy objective
          const tgt = heavy;
          if (tgt) {
            const dObj = dist(u.x, u.y, tgt.ob.x, tgt.ob.y);
            const inside = dObj < (tgt.ob.radius || FP * 4) * 0.75;
            const foeNear = near && nearD < 26;
            if (!inside) { const np = navPoint(u, fields[tgt.i]); if (np) drive(order, u, np[0], np[1], 1); }
            else if (foeNear && u.reload === 0) { /* halt to fire accurately */ order.throttle = 0; }
            else { const a = o.tick / 160 + 2; drive(order, u, tgt.ob.x + Math.cos(a) * FP * 2, tgt.ob.y + Math.sin(a) * FP * 2, 0.35); }
            // push late if behind and heavy held: move to flank
            if (late && myScore < foeScore && tgt.ob.owner === side && flank && flank !== heavy) {
              const np = navPoint(u, fields[flank.i]); if (np) drive(order, u, np[0], np[1], 1);
            }
          }
        }
      }

      // ---- weapons ----
      const tgtC = focus && seenNow.has(focus.id) ? focus : near;
      if (u.kind === "missile") {
        const cand = fresh.filter(c => seenNow.has(c.id) && c.kind !== "drone")
          .sort((a, b) => a.hpFrac - b.hpFrac)[0];
        if (cand && u.ammo !== 0) {
          order.target = cand.id;
          const d = dist(u.x, u.y, cand.x, cand.y);
          if (u.reload === 0 && u.lockTarget === cand.id && (u.lockTicks || 0) >= (spec.gun.lockTicks || 50)
              && d >= spec.gun.minRange && d <= spec.gun.maxRange) order.fire = true;
        }
      } else if (tgtC && spec.gun && spec.gun.mode === "direct") {
        const m = mem.get(tgtC.id);
        const d = dist(u.x, u.y, tgtC.x, tgtC.y);
        const flight = spec.gun.shellSpeed ? d / spec.gun.shellSpeed : 0;
        const lx = Math.round(tgtC.x + (m ? m.vx * flight : 0));
        const ly = Math.round(tgtC.y + (m ? m.vy * flight : 0));
        order.aimAt = [lx, ly];
        const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, lx, ly))) <= spec.gun.aimTolerance;
        const halted = Math.abs(u.speed || 0) < FP * 0.02;
        if (u.reload === 0 && aimed && d <= spec.gun.maxRange * 0.98 && laneClear(u, lx, ly, o.units)
            && (u.kind !== "mbt" || halted || nearD < 9)) order.fire = [lx, ly];
      }
      orders.push(order);
    }
    if (o.tick % 400 === 0) return { units: orders, say: "sanaa-stomp: drone spots, missile locks, MBT holds the heavy point" };
    return { units: orders };
  },
};
