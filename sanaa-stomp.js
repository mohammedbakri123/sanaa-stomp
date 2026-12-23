// sanaa-stomp-v2 — battle.training Armor controller (Season 3 s3.0.1 + urban).
// Weighted Dial's BFS navigation with supercover corner-safe lookahead, dynamic objective
// assignment with centre-open timing & contest response, focus fire with velocity lead,
// building/ruin/friendly-fire lane checks, halt-to-fire accuracy, and artillery dodge.

const FP = 65536, FULL = 4096;
const DRAFT_PICK = ["mbt", "mbt", "mbt"];

let R, M, side, spawn, fields = [], objList = [], mem = new Map();
let blockTimer = new Map(), blockDir = new Map();
let unitObj = new Map(); // unitId -> objective index (hysteresis)
let centreIdx = -1;

const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
const angTo = (ax, ay, bx, by) => Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1);
const angDiff = (a, b) => { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
const clamp = (v, lo, hi) => v < lo ? lo : v > hi ? hi : v;
const tileOf = (x, y) => [
  clamp(Math.floor(x / FP), 0, M.width - 1),
  clamp(Math.floor(y / FP), 0, M.height - 1)
];

function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= M.width || ty >= M.height) return false;
  return (R.terrainSpeed[M.terrain[ty * M.width + tx]] ?? 0) > 0;
}

function tileCost(tx, ty) {
  const sp = R.terrainSpeed[M.terrain[ty * M.width + tx]] ?? 0;
  if (sp <= 0) return 999;
  if (sp >= FP * 1.4) return 1; // road
  if (sp >= FP * 0.9) return 2; // plain / bridge
  if (sp >= FP * 0.55) return 3; // ford
  return 4; // forest
}

// Dial's algorithm (bucketed BFS) for weighted shortest-time distance field
function fieldFrom(gx, gy) {
  const W = M.width, H = M.height, N = W * H;
  const f = new Int32Array(N).fill(-1);
  let [sx, sy] = tileOf(gx, gy);
  if (!passableTile(sx, sy)) {
    outer: for (let r = 1; r < 14; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
        }
      }
    }
  }
  const B = 5;
  const buckets = [[], [], [], [], []];
  const start = sy * W + sx;
  f[start] = 0;
  buckets[0].push(start);
  let remaining = 1, curDist = 0;
  while (remaining > 0) {
    const b = buckets[curDist % B];
    while (b.length > 0) {
      const cur = b.pop();
      remaining--;
      if (f[cur] < curDist) continue;
      const cx = cur % W, cy = (cur / W) | 0;
      if (cx > 0) {
        const nxt = cur - 1, c = tileCost(cx - 1, cy);
        if (c < 999) { const nd = curDist + c; if (f[nxt] < 0 || nd < f[nxt]) { f[nxt] = nd; buckets[nd % B].push(nxt); remaining++; } }
      }
      if (cx < W - 1) {
        const nxt = cur + 1, c = tileCost(cx + 1, cy);
        if (c < 999) { const nd = curDist + c; if (f[nxt] < 0 || nd < f[nxt]) { f[nxt] = nd; buckets[nd % B].push(nxt); remaining++; } }
      }
      if (cy > 0) {
        const nxt = cur - W, c = tileCost(cx, cy - 1);
        if (c < 999) { const nd = curDist + c; if (f[nxt] < 0 || nd < f[nxt]) { f[nxt] = nd; buckets[nd % B].push(nxt); remaining++; } }
      }
      if (cy < H - 1) {
        const nxt = cur + W, c = tileCost(cx, cy + 1);
        if (c < 999) { const nd = curDist + c; if (f[nxt] < 0 || nd < f[nxt]) { f[nxt] = nd; buckets[nd % B].push(nxt); remaining++; } }
      }
    }
    curDist++;
  }
  return f;
}

// Supercover line walk to ensure straight driving won't clip a building or corner
function walkableLine(x0, y0, x1, y1) {
  let dx = Math.abs(x1 - x0), dy = Math.abs(y1 - y0);
  let sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  let x = x0, y = y0;
  let err = dx - dy;
  while (x !== x1 || y !== y1) {
    const e2 = 2 * err;
    const stepX = e2 > -dy, stepY = e2 < dx;
    if (stepX && stepY) {
      // Diagonal step: both cardinal neighbors must be passable to avoid corner pinch
      if (!passableTile(x + sx, y) || !passableTile(x, y + sy)) return false;
      err -= dy;
      err += dx;
      x += sx;
      y += sy;
    } else if (stepX) {
      err -= dy;
      x += sx;
    } else if (stepY) {
      err += dx;
      y += sy;
    }
    if (!passableTile(x, y)) return false;
  }
  return true;
}

function navPoint(u, f, gx, gy) {
  if (!f) return [gx, gy];
  const [tx, ty] = tileOf(u.x, u.y), W = M.width, H = M.height;
  // If direct line to goal is short and walkable, go straight
  const [gtx, gty] = tileOf(gx, gy);
  if (Math.hypot(gtx - tx, gty - ty) <= 6 && walkableLine(tx, ty, gtx, gty)) {
    return [gx, gy];
  }
  let best = null, bestV = Infinity;
  for (let dy = -4; dy <= 4; dy++) {
    for (let dx = -4; dx <= 4; dx++) {
      if (dx === 0 && dy === 0) continue;
      const nx = tx + dx, ny = ty + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const v = f[ny * W + nx];
      if (v < 0) continue;
      const d = Math.hypot(dx, dy);
      const score = v + d * 1.6;
      if (score < bestV && walkableLine(tx, ty, nx, ny)) {
        bestV = score;
        best = [nx * FP + FP / 2, ny * FP + FP / 2];
      }
    }
  }
  return best || [gx, gy];
}

function drive(order, u, gx, gy, throttleFrac, friends) {
  if (u.kind !== "drone") {
    if (u.blocked) {
      const prev = blockTimer.get(u.id) || 0;
      if (prev <= 0) {
        blockTimer.set(u.id, 10);
        blockDir.set(u.id, -(blockDir.get(u.id) || (u.id % 2 ? 1 : -1)));
      }
    }
    const bt = blockTimer.get(u.id) || 0;
    if (bt > 0) {
      blockTimer.set(u.id, bt - 1);
      const dir = blockDir.get(u.id) || 1;
      if (bt > 4) {
        order.throttle = -FP;
        order.steer = dir * FP;
      } else {
        order.throttle = Math.round(FP * 0.75);
        order.steer = dir * FP;
      }
      return;
    }

    // Friendly ground unit separation to prevent spawn/choke deadlocks
    let rx = 0, ry = 0;
    for (let i = 0; i < friends.length; i++) {
      const f = friends[i];
      if (f.id === u.id || !f.alive || f.kind === "drone") continue;
      const dx = u.x - f.x, dy = u.y - f.y;
      const d = Math.hypot(dx, dy);
      if (d > 0 && d < FP * 2.4) {
        const w = (FP * 2.4 - d) / (FP * 2.4);
        rx += (dx / d) * w * FP * 3.5;
        ry += (dy / d) * w * FP * 3.5;
      }
    }
    gx += rx;
    gy += ry;
  }

  const want = angTo(u.x, u.y, gx, gy), d = angDiff(u.heading, want);
  const spec = R.units[u.kind];
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  const turnSlow = Math.abs(d) > 800 ? 0.15 : Math.abs(d) > 400 ? 0.55 : 1;
  order.throttle = Math.round(FP * throttleFrac * turnSlow);
}

function laneClear(u, tx, ty, friends) {
  for (let i = 0; i < friends.length; i++) {
    const f = friends[i];
    if (f.id === u.id || !f.alive || f.kind === "drone") continue;
    const vx = tx - u.x, vy = ty - u.y, L2 = vx * vx + vy * vy;
    if (!L2) continue;
    const t = ((f.x - u.x) * vx + (f.y - u.y) * vy) / L2;
    if (t < 0.05 || t > 0.95) continue;
    const px = u.x + vx * t, py = u.y + vy * t;
    if (dist(f.x, f.y, px, py) < FP * 1.35) return false;
  }
  return true;
}

// Fast tile raycast for direct-fire obstruction (ruins, buildings, steep rock)
function shotClear(u, tx, ty) {
  const [x0, y0] = tileOf(u.x, u.y);
  const [x1, y1] = tileOf(tx, ty);
  const steps = Math.max(Math.abs(x1 - x0), Math.abs(y1 - y0));
  if (steps <= 1) return true;
  const W = M.width, H = M.height;
  const h0 = M.heights[y0 * W + x0] + (R.units[u.kind].eyeHeight || 5);
  const h1 = M.heights[y1 * W + x1] + 3;
  for (let s = 1; s < steps; s++) {
    const t = s / steps;
    const cx = Math.round(x0 + (x1 - x0) * t);
    const cy = Math.round(y0 + (y1 - y0) * t);
    if (cx < 0 || cy < 0 || cx >= W || cy >= H) return false;
    const idx = cy * W + cx;
    const ter = M.terrain[idx];
    if (ter === 6 || ter === 8) return false; // ruin or building
    const hLine = h0 + (h1 - h0) * t;
    if (M.heights[idx] > hLine + 3) return false;
  }
  return true;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const cost = DRAFT_PICK.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT_PICK.every(k => d.roster.includes(k)) ? DRAFT_PICK : undefined;
  },

  hello(h) {
    R = h.rules; M = h.map; side = h.side;
    mem = new Map();
    blockTimer = new Map();
    blockDir = new Map();
    unitObj = new Map();
    const sp = h.map.spawns[side];
    spawn = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    objList = h.objectives || [];
    fields = objList.map(o => fieldFrom(o.x, o.y));

    // Identify centre objective (closest to map centre)
    const cx = M.width * FP / 2, cy = M.height * FP / 2;
    let bestD = Infinity;
    centreIdx = -1;
    for (let i = 0; i < objList.length; i++) {
      const d = dist(objList[i].x, objList[i].y, cx, cy);
      if (d < bestD) { bestD = d; centreIdx = i; }
    }
  },

  tick(o) {
    const orders = [];
    const tick = o.tick;
    const centreOpens = (R.objectives && R.objectives.centreOpensAt) || 0;

    // Update contact memory
    for (let i = 0; i < o.contacts.length; i++) {
      const c = o.contacts[i];
      const p = mem.get(c.id);
      const vx = p && tick > p.seen ? (c.x - p.x) / (tick - p.seen) : 0;
      const vy = p && tick > p.seen ? (c.y - p.y) / (tick - p.seen) : 0;
      mem.set(c.id, {
        ...c,
        vx: p ? (p.vx * 0.65 + vx * 0.35) : 0,
        vy: p ? (p.vy * 0.65 + vy * 0.35) : 0,
        seen: tick
      });
    }
    const seenNow = new Set(o.contacts.map(c => c.id));
    const objs = o.objectives && o.objectives.length ? o.objectives : objList;

    // Rank objectives by current/upcoming value & need
    const objScore = objs.map((ob, i) => {
      const isCentre = i === centreIdx && centreOpens > 0;
      const openNow = !isCentre || tick >= centreOpens - 90;
      const activeWeight = openNow ? ob.weight : 0.25;
      const need = ob.owner !== side ? 2.2 : ob.state === "contested" ? 1.8 : 0.5;
      return { i, ob, priority: activeWeight * need, isCentre };
    });

    // Assign units to objectives
    const aliveUnits = o.units.filter(u => u.alive);
    const scouts = aliveUnits.filter(u => u.kind === "scout");
    const heavies = aliveUnits.filter(u => u.kind === "mbt" || u.kind === "apc" || u.kind === "engineer");

    // Flank indices (non-centre)
    const flanks = objScore.filter(x => !x.isCentre || objs.length <= 2)
      .sort((a, b) => dist(spawn[0], spawn[1], a.ob.x, a.ob.y) - dist(spawn[0], spawn[1], b.ob.x, b.ob.y));

    if (scouts.length > 0 && flanks.length > 0) {
      for (let k = 0; k < scouts.length; k++) {
        const u = scouts[k];
        // Early game or if flanks need holding: split scouts across flanks
        let targetIdx = flanks[k % flanks.length].i;
        // If our assigned flank is safely held and centre is contested/lost after opening, help if needed
        const curOb = objs[targetIdx];
        if (tick >= centreOpens && centreIdx >= 0 && curOb.owner === side && curOb.state === "held"
            && objs[centreIdx].owner !== side && scouts.length > 1 && k === 1) {
          targetIdx = centreIdx;
        }
        unitObj.set(u.id, targetIdx);
      }
    }

    // Heavies (MBTs / APCs): focus heaviest needed objective (usually centre once open/opening)
    const sortedForHeavy = objScore.slice().sort((a, b) => b.priority - a.priority);
    const prim = sortedForHeavy[0];
    if (prim) {
      heavies.sort((a, b) => dist(a.x, a.y, prim.ob.x, prim.ob.y) - dist(b.x, b.y, prim.ob.x, prim.ob.y));
    }
    for (let k = 0; k < heavies.length; k++) {
      const u = heavies[k];
      let targetIdx = prim ? prim.i : 0;
      // Before centre opens: if we have 3 heavies, send 1 to nearest flank, 2 to centre
      if (centreOpens > 0 && tick < centreOpens - 110) {
        if (heavies.length >= 3 && k === heavies.length - 1 && flanks.length > 0) {
          targetIdx = flanks[0].i;
        } else if (centreIdx >= 0) {
          targetIdx = centreIdx;
        }
      } else if (sortedForHeavy.length > 1) {
        // If primary objective is solidly held by us with closest heavy covering it, cover 2nd priority
        if (prim.ob.owner === side && prim.ob.state === "held" && k > 0) {
          targetIdx = sortedForHeavy[1].i;
        }
      }
      unitObj.set(u.id, targetIdx);
    }

    for (let ui = 0; ui < aliveUnits.length; ui++) {
      const u = aliveUnits[ui];
      const spec = R.units[u.kind];
      const order = { id: u.id };

      // Find nearest contact
      let near = null, nearD = 999;
      for (let i = 0; i < o.contacts.length; i++) {
        const c = o.contacts[i];
        const d = dist(u.x, u.y, c.x, c.y) / FP;
        if (d < nearD) { nearD = d; near = c; }
      }

      // Artillery dodge check
      let dodge = null;
      if (o.incoming && u.kind !== "drone") {
        for (let i = 0; i < o.incoming.length; i++) {
          const inc = o.incoming[i];
          if (dist(u.x, u.y, inc.x, inc.y) < FP * 3.8) { dodge = inc; break; }
        }
      }

      const tgtIdx = unitObj.get(u.id) ?? 0;
      const tgtOb = objs[tgtIdx];
      const objRadius = (tgtOb && tgtOb.radius) || FP * 4;
      const dObj = tgtOb ? dist(u.x, u.y, tgtOb.x, tgtOb.y) : 0;
      const insideObj = dObj < objRadius * 0.72;

      // ---- movement ----
      if (o.canMove) {
        if (dodge) {
          const a = angTo(dodge.x, dodge.y, u.x, u.y);
          const gx = u.x + Math.cos(a / FULL * 2 * Math.PI) * FP * 6;
          const gy = u.y + Math.sin(a / FULL * 2 * Math.PI) * FP * 6;
          drive(order, u, gx, gy, 1, aliveUnits);
        } else if (tgtOb) {
          if (!insideObj) {
            const np = navPoint(u, fields[tgtIdx], tgtOb.x, tgtOb.y);
            drive(order, u, np[0], np[1], 1, aliveUnits);
          } else {
            // Inside objective: halt to fire accurately if gun ready and enemy in sight, else orbit/face armor
            const wantHalt = near && nearD <= (spec.gun?.maxRange || 0) / FP * 0.98 && u.reload <= 10
              && (spec.gun?.antiAir || near.kind !== "drone");
            if (wantHalt) {
              order.throttle = 0;
              order.steer = 0;
            } else if (u.kind === "mbt" && near && near.kind !== "drone" && nearD < 26 && u.reload > 10) {
              // Face front armor (20) toward enemy while reloading, or gently orbit if far
              const want = angTo(u.x, u.y, near.x, near.y), dAng = angDiff(u.heading, want);
              if (Math.abs(dAng) > 350) {
                order.throttle = 0;
                order.steer = clamp(Math.round(dAng / Math.max(1, spec.turnRate) * FP), -FP, FP);
              } else {
                const orbitAng = tick / 150 + u.id * 1.7;
                const gx = tgtOb.x + Math.cos(orbitAng) * (objRadius * 0.48);
                const gy = tgtOb.y + Math.sin(orbitAng) * (objRadius * 0.48);
                drive(order, u, gx, gy, 0.4, aliveUnits);
              }
            } else {
              // Orbit inside radius; if scout vs close heavy, bias to far edge of objective
              let orbitAng = tick / (u.kind === "scout" ? 55 : 140) + u.id * 1.7;
              let orbitR = objRadius * 0.55;
              if (u.kind === "scout" && near && near.kind !== "drone" && nearD < 10) {
                orbitAng = angTo(near.x, near.y, tgtOb.x, tgtOb.y) / FULL * 2 * Math.PI;
                orbitR = objRadius * 0.78;
              }
              const gx = tgtOb.x + Math.cos(orbitAng) * orbitR;
              const gy = tgtOb.y + Math.sin(orbitAng) * orbitR;
              drive(order, u, gx, gy, u.kind === "scout" ? 0.75 : 0.45, aliveUnits);
            }
          }
        }
      }

      // ---- weapons ----
      const gun = spec.gun && spec.gun.mode === "direct" ? spec.gun : spec.secondary;
      if (gun && gun.mode === "direct" && u.ammo !== 0) {
        const maxR = gun.maxRange;
        // Pick best target: prefer ground over drone, in range, lowest hpFrac, closest
        let bestC = null, bestScore = Infinity;
        for (let i = 0; i < o.contacts.length; i++) {
          const c = o.contacts[i];
          if (c.kind === "drone" && !gun.antiAir) continue; // never waste MBT ammo on drones
          const d = dist(u.x, u.y, c.x, c.y);
          const inRange = d <= maxR * 0.98;
          const sc = (inRange ? 0 : 100000)
            + (c.kind === "drone" ? 50000 : 0)
            + (c.hpFrac / 65536) * 200
            + (d / FP) * 2;
          if (sc < bestScore) { bestScore = sc; bestC = c; }
        }

        if (bestC) {
          const m = mem.get(bestC.id);
          const d = dist(u.x, u.y, bestC.x, bestC.y);
          const flight = gun.shellSpeed ? d / gun.shellSpeed : 0;
          const lx = clamp(Math.round(bestC.x + (m ? m.vx * flight : 0)), 0, M.width * FP - 1);
          const ly = clamp(Math.round(bestC.y + (m ? m.vy * flight : 0)), 0, M.height * FP - 1);
          order.aimAt = [lx, ly];

          const curReload = spec.gun && spec.gun.mode === "direct" ? u.reload : u.reload2;
          const aimed = Math.abs(angDiff(u.turret, angTo(u.x, u.y, lx, ly))) <= gun.aimTolerance;
          const halted = Math.abs(u.speed || 0) < FP * 0.03;
          const clear = laneClear(u, lx, ly, o.units) && shotClear(u, lx, ly);

          if (curReload === 0 && aimed && d <= maxR * 0.98 && clear) {
            if (u.kind !== "mbt" || halted || d < FP * 10) {
              order.fire = [lx, ly];
            }
          }
        }
      }

      orders.push(order);
    }

    if (tick % 400 === 0) return { units: orders, say: "sanaa-stomp v2: contested points & focus fire" };
    return { units: orders };
  }
};
