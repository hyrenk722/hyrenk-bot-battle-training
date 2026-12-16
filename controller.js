// hyrenk-bot v1 for battle.training Armor (Season 3)
// Squad: MBT + artillery + scout + drone (12 pts).
// Ideas: contact memory with velocity tracking, squad focus fire on the weakest
// visible enemy, range-keeping per kind, BFS pathfinding around impassable
// terrain, artillery led shots + incoming-shell dodging, objective splitting
// (drone/scout capture, MBT/artillery support), splash separation.

const FP = 65536;
const FULL = 4096;

let rules, map, side, hill, spawn, W, H;
let passGrid; // Uint8Array W*H
const memory = new Map(); // contact id -> {x,y,vx,vy,kind,hpFrac,last}
const paths = new Map(); // unit id -> {cells:[], i, gx, gy, at}
let tickNow = 0;

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function tileOf(x, y) { return [Math.floor(x / FP), Math.floor(y / FP)]; }
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passGrid[ty * W + tx] === 1;
}
function nearestPassable(tx, ty) {
  if (passableTile(tx, ty)) return [tx, ty];
  for (let r = 1; r < 12; r++) {
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
      if (passableTile(tx + dx, ty + dy)) return [tx + dx, ty + dy];
    }
  }
  return [tx, ty];
}

// A* over tiles (buffers allocated once in hello, reused). Returns waypoints.
let aPrev, aG, aSeen, aHeap, aHeapF, aStamp = 0;
function astar(sx, sy, gx, gy) {
  [gx, gy] = nearestPassable(gx, gy);
  if (sx === gx && sy === gy) return [];
  aStamp++;
  const s = sy * W + sx, g = gy * W + gx;
  let hn = 0;
  const push = (idx, f) => {
    let i = hn++;
    aHeap[i] = idx; aHeapF[i] = f;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (aHeapF[p] <= aHeapF[i]) break;
      [aHeap[p], aHeap[i]] = [aHeap[i], aHeap[p]];
      [aHeapF[p], aHeapF[i]] = [aHeapF[i], aHeapF[p]];
      i = p;
    }
  };
  const pop = () => {
    const top = aHeap[0];
    hn--;
    if (hn > 0) {
      aHeap[0] = aHeap[hn]; aHeapF[0] = aHeapF[hn];
      let i = 0;
      for (;;) {
        const l = i * 2 + 1, r = l + 1;
        let m = i;
        if (l < hn && aHeapF[l] < aHeapF[m]) m = l;
        if (r < hn && aHeapF[r] < aHeapF[m]) m = r;
        if (m === i) break;
        [aHeap[m], aHeap[i]] = [aHeap[i], aHeap[m]];
        [aHeapF[m], aHeapF[i]] = [aHeapF[i], aHeapF[m]];
        i = m;
      }
    }
    return top;
  };
  const heur = (x, y) => Math.abs(x - gx) + Math.abs(y - gy);
  aSeen[s] = aStamp; aPrev[s] = -1; aG[s] = 0;
  push(s, heur(sx, sy));
  const DIRS = [[1,0],[-1,0],[0,1],[0,-1],[1,1],[1,-1],[-1,1],[-1,-1]];
  let found = false, guard = 0;
  while (hn > 0 && guard++ < 6000) {
    const cur = pop();
    if (cur === g) { found = true; break; }
    const cx = cur % W, cy = (cur / W) | 0;
    for (let k = 0; k < 8; k++) {
      const dx = DIRS[k][0], dy = DIRS[k][1];
      const nx = cx + dx, ny = cy + dy;
      if (!passableTile(nx, ny)) continue;
      if (dx !== 0 && dy !== 0 && (!passableTile(cx + dx, cy) || !passableTile(cx, cy + dy))) continue;
      const n = ny * W + nx;
      const ng = aG[cur] + (dx !== 0 && dy !== 0 ? 3 : 2);
      if (aSeen[n] === aStamp && aG[n] <= ng) continue;
      aSeen[n] = aStamp; aG[n] = ng; aPrev[n] = cur;
      push(n, ng + heur(nx, ny) * 2);
    }
  }
  if (!found) return null;
  const cells = [];
  let cur = g;
  while (cur !== -1) { cells.push([cur % W, (cur / W) | 0]); cur = aPrev[cur]; }
  cells.reverse();
  const out = [];
  for (let i = 2; i < cells.length; i += 3) out.push(cells[i]);
  out.push(cells[cells.length - 1]);
  return out;
}

let pathSlot = 0;
function pathTo(u, gx, gy, slot) {
  const [stx, sty] = tileOf(u.x, u.y);
  const [gtx, gty] = tileOf(gx, gy);
  let p = paths.get(u.id);
  const stale = !p || tickNow - p.at > 40 || Math.abs(p.gx - gtx) + Math.abs(p.gy - gty) > 5 || p.i >= p.cells.length;
  // at most one A* per tick, round-robin across units
  if (stale && (tickNow % 4) === (slot % 4)) {
    const cells = astar(stx, sty, gtx, gty);
    p = { cells: cells || [], i: 0, gx: gtx, gy: gty, at: tickNow };
    paths.set(u.id, p);
  }
  if (!p || p.cells.length === 0) return [gx, gy];
  while (p.i < p.cells.length) {
    const [cx, cy] = p.cells[p.i];
    if (dist(u.x, u.y, cx * FP + FP / 2, cy * FP + FP / 2) < FP * 1.2) p.i++;
    else break;
  }
  if (p.i >= p.cells.length) return [gx, gy];
  const [cx, cy] = p.cells[p.i];
  return [cx * FP + FP / 2, cy * FP + FP / 2];
}

function steerToward(u, spec, tx, ty, order, speedFrac) {
  const want = angleTo(u.x, u.y, tx, ty);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  order.throttle = Math.round(FP * (speedFrac ?? 1) * (Math.abs(d) > 700 ? 0.25 : 1));
  if (u.blocked) { order.throttle = -FP; order.steer = FP; }
}

function predict(c, ticksAhead) {
  return [c.x + (c.vx || 0) * ticksAhead, c.y + (c.vy || 0) * ticksAhead];
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "artillery", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    W = map.width; H = map.height;
    hill = [Math.floor(W / 2) * FP + FP / 2, Math.floor(H / 2) * FP + FP / 2];
    passGrid = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) passGrid[i] = (rules.terrainSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
    aPrev = new Int32Array(W * H); aG = new Int32Array(W * H); aSeen = new Int32Array(W * H);
    aHeap = new Int32Array(W * H); aHeapF = new Int32Array(W * H); aStamp = 0;
    spawn = null; // set on first tick from unit centroid
  },

  tick(o) {
    tickNow = o.tick;
    const units = o.units.filter(u => u.alive);
    if (!spawn && units.length) {
      spawn = [units.reduce((s, u) => s + u.x, 0) / units.length, units.reduce((s, u) => s + u.y, 0) / units.length];
    }

    // --- contact memory ---
    const seenNow = new Set();
    for (const c of o.contacts) {
      seenNow.add(c.id);
      const m = memory.get(c.id);
      if (m) {
        const dt = Math.max(1, tickNow - m.last);
        m.vx = (c.x - m.x) / dt; m.vy = (c.y - m.y) / dt;
        m.x = c.x; m.y = c.y; m.hpFrac = c.hpFrac; m.kind = c.kind; m.last = tickNow;
      } else {
        memory.set(c.id, { x: c.x, y: c.y, vx: 0, vy: 0, kind: c.kind, hpFrac: c.hpFrac, last: tickNow });
      }
    }
    for (const [id, m] of memory) if (tickNow - m.last > 400) memory.delete(id);

    // squad centroid
    const cx = units.reduce((s, u) => s + u.x, 0) / Math.max(1, units.length);
    const cy = units.reduce((s, u) => s + u.y, 0) / Math.max(1, units.length);

    // focus target: weakest visible enemy, tie-break nearest to squad
    let focus = null, focusScore = Infinity;
    for (const c of o.contacts) {
      const s = (c.hpFrac / FP) * 2 + dist(cx, cy, c.x, c.y) / (80 * FP);
      if (s < focusScore) { focusScore = s; focus = c; }
    }
    // freshest remembered enemy when nothing visible
    let ghost = null, ghostAge = Infinity;
    if (!focus) {
      for (const m of memory.values()) {
        const age = tickNow - m.last;
        if (age < ghostAge) { ghostAge = age; ghost = m; }
      }
      if (ghostAge > 200) ghost = null;
    }
    const hunt = focus || ghost;

    // objectives sorted by weight desc
    const objs = [...(o.objectives || [])].sort((a, b) => b.weight - a.weight);
    const notHeld = objs.filter(ob => !(ob.owner === side && ob.state === "held"));

    const orders = [];
    let slot = 0;
    for (const u of units) {
      slot++;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const hpFrac = u.hp / u.maxHp;

      // nearest visible contact to this unit
      let near = null, nearD = Infinity;
      for (const c of o.contacts) {
        const d = dist(u.x, u.y, c.x, c.y);
        if (d < nearD) { nearD = d; near = c; }
      }
      const tgt = focus || near;

      // --- movement goal by kind ---
      let goal = null, speedFrac = 1;
      const desiredRange = { mbt: 22, scout: 15, artillery: 38, drone: 20, missile: 30, apc: 12, engineer: 10 }[u.kind] ?? 18;

      // objective pressure: when behind on points, contesting points beats chasing kills
      const myScore = o.score ? o.score[side] : 0;
      const foeScore = o.score ? o.score[1 - side] : 0;
      const behind = foeScore - myScore > 300;
      const enemyHeld = objs.filter(ob => ob.owner === 1 - side);
      const insideObj = objs.find(ob => dist(u.x, u.y, ob.x, ob.y) <= ob.radius);
      const huntFar = hunt && dist(u.x, u.y, hunt.x, hunt.y) > FP * 34;
      const goObjectives = behind && (huntFar || !focus);

      if (insideObj && insideObj.owner !== side && u.kind !== "artillery") {
        goal = null; // stay and contest/capture this point
      } else if (u.kind === "drone") {
        if (goObjectives && enemyHeld.length) {
          goal = [enemyHeld[enemyHeld.length - 1].x, enemyHeld[enemyHeld.length - 1].y]; // contest lightest enemy point
        } else if (hunt && !behind) {
          // hover at spotting distance, orbit slowly
          const a = angleTo(hunt.x, hunt.y, u.x, u.y);
          const rad = ((a + 300) / FULL) * 2 * Math.PI;
          goal = [hunt.x + Math.cos(rad) * FP * 20, hunt.y + Math.sin(rad) * FP * 20];
        } else if (notHeld.length) {
          goal = [notHeld[notHeld.length - 1].x, notHeld[notHeld.length - 1].y]; // lightest point, fast capture
        } else goal = hill;
      } else if (goObjectives && u.kind !== "artillery") {
        const target = (u.kind === "scout" ? notHeld[notHeld.length - 1] : notHeld[0]) || objs[0];
        goal = target ? [target.x, target.y] : hill;
        // fight on the way if an enemy is already in weapon range
        if (near && nearD < spec.gun.maxRange * 0.9 && u.kind === "mbt") goal = null;
      } else if (hunt) {
        const d = dist(u.x, u.y, hunt.x, hunt.y) / FP;
        if (u.kind === "artillery") {
          if (d < 16) goal = [u.x * 2 - hunt.x, u.y * 2 - hunt.y]; // back away
          else if (d > 48) goal = [hunt.x, hunt.y];
          else goal = null; // in band: hold and shoot
        } else if (d > desiredRange + 3) goal = [hunt.x, hunt.y];
        else if (d < desiredRange - 6 && u.kind !== "mbt") goal = [u.x * 2 - hunt.x, u.y * 2 - hunt.y];
        else if (u.kind === "scout") {
          // strafe around target at range
          const a = angleTo(hunt.x, hunt.y, u.x, u.y);
          const rad = ((a + 512) / FULL) * 2 * Math.PI;
          goal = [hunt.x + Math.cos(rad) * FP * desiredRange, hunt.y + Math.sin(rad) * FP * desiredRange];
        } else goal = null;
        if (hpFrac < 0.3 && u.kind !== "mbt") goal = spawn; // pull back when hurt
      } else {
        // no enemy known: take objectives
        if (u.kind === "scout" && notHeld.length) goal = [notHeld[0].x, notHeld[0].y];
        else if (u.kind === "artillery") goal = objs.length ? [objs[0].x, objs[0].y] : hill;
        else if (notHeld.length) goal = [notHeld[0].x, notHeld[0].y];
        else goal = hill;
        // already inside a held objective and we are the holder: stay
        for (const ob of objs) {
          if (ob.owner === side && dist(u.x, u.y, ob.x, ob.y) <= ob.radius) {
            const holders = units.filter(v => dist(v.x, v.y, ob.x, ob.y) <= ob.radius);
            if (holders.length <= 1 && u.kind !== "artillery") goal = null;
          }
        }
      }

      // dodge incoming artillery
      let dodging = false;
      for (const inc of o.incoming || []) {
        if (inc.ticks <= 30 && dist(u.x, u.y, inc.x, inc.y) < FP * 5) {
          const a = angleTo(inc.x, inc.y, u.x, u.y);
          const rad = ((a + 1024) / FULL) * 2 * Math.PI;
          goal = [u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6];
          dodging = true;
          break;
        }
      }

      // separation from allies (splash)
      if (goal && !dodging) {
        for (const v of units) {
          if (v.id === u.id || v.kind === "drone" || u.kind === "drone") continue;
          const d = dist(u.x, u.y, v.x, v.y);
          if (d < FP * 2.2 && d > 0) {
            goal = [goal[0] + ((u.x - v.x) / d) * FP * 2, goal[1] + ((u.y - v.y) / d) * FP * 2];
          }
        }
      }

      if (goal && o.canMove) {
        if (u.kind === "drone") {
          steerToward(u, spec, goal[0], goal[1], order, 1);
        } else {
          const wp = pathTo(u, goal[0], goal[1], slot);
          steerToward(u, spec, wp[0], wp[1], order, speedFrac);
        }
      }

      // --- weapons ---
      if (tgt && u.kind !== "drone") {
        const m = memory.get(tgt.id);
        const dTiles = dist(u.x, u.y, tgt.x, tgt.y) / FP;
        if (spec.gun.mode === "direct") {
          const shellTicks = spec.gun.shellSpeed ? dist(u.x, u.y, tgt.x, tgt.y) / spec.gun.shellSpeed : 0;
          const [px, py] = m ? predict(m, shellTicks) : [tgt.x, tgt.y];
          order.aimAt = [Math.round(px), Math.round(py)];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, px, py))) <= spec.gun.aimTolerance;
          const ownLos = (tgt.seenBy || []).includes(u.id);
          if (u.reload === 0 && aimed && ownLos && dist(u.x, u.y, tgt.x, tgt.y) <= spec.gun.maxRange * 0.99) order.fire = true;
        } else if (spec.gun.mode === "indirect") {
          const flightTicks = 40 + dTiles * 1; // 2s + 0.05s/tile at 20 ticks/s
          const [px, py] = m ? predict(m, flightTicks) : [tgt.x, tgt.y];
          if (u.reload === 0 && u.ammo !== 0 && dist(u.x, u.y, px, py) >= spec.gun.minRange && dist(u.x, u.y, px, py) <= spec.gun.maxRange) {
            order.fire = [Math.round(px), Math.round(py)];
          } else if (u.reload2 === 0 && near && nearD <= (spec.secondary?.maxRange ?? 0)) {
            order.fire = true;
          }
        } else if (spec.gun.mode === "lock") {
          order.target = tgt.id;
          if (u.lockTarget === tgt.id && u.reload === 0 && u.ammo !== 0) order.fire = true;
        } else if (spec.secondary && u.reload2 === 0 && near && nearD <= spec.secondary.maxRange) {
          order.fire = true;
        }
      }

      orders.push(order);
    }
    return { units: orders };
  },
};
