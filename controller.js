// Bright Coyote Armor controller: grid navigation, stand-off gunnery and objective control.
const FP = 65536, FP_SHIFT = 16, FULL = 4096;
const fx = n => Math.round(n * FP);
const fxClamp = (a, lo, hi) => a < lo ? lo : a > hi ? hi : a;
const angNorm = a => a & (FULL - 1);
const angDiff = (a, b) => { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; };
function isqrt(n) { if (n <= 0) return 0; let x = Math.floor(Math.sqrt(n)); while (x*x > n) x--; while ((x+1)*(x+1) <= n) x++; return x; }
const fxLen = (x, y) => { x = Math.abs(x); y = Math.abs(y); if (!x && !y) return 0; const m = Math.max(x,y); const s = m > 1<<20 ? 8 : 0; const sx=x>>s, sy=y>>s; return isqrt(sx*sx+sy*sy)<<s; };
function fxAtan2(y, x) {
  if (!x && !y) return 0;
  const ax = Math.abs(x), ay = Math.abs(y);
  const swap = ay > ax;
  const r = Math.round((swap ? ax/ay : ay/ax) * 256) | 0;
  const idx = r < 0 ? 0 : r > 256 ? 256 : r;
  let a = Math.round(Math.atan(idx/256)/(Math.PI*2)*FULL);
  if (swap) a = FULL/4 - a;
  if (x < 0) a = FULL/2 - a;
  if (y < 0) a = -a;
  return angNorm(a);
}
const centre = t => (t << FP_SHIFT) + FP/2;
const tileOf = v => v >> FP_SHIFT;
const fxMulSafe = (speed, ticks, dir) => Math.round(speed / FP * (ticks / FP) * dir * FP);

let rules, map, side, hill, hillOwner = null;
let navs, lastContacts = [], lastSeenTick = -1, memory = new Map(), quietSince = 0;
let backoff = new Map(), forestIdle = new Map(), lastSmoke = -1000, planGate = -1, flows = new Map();

function passableClass(cls) { return (rules.terrainSpeed[cls] ?? 0) > 0; }
function passTile(t) { return passableClass(t); }
function driveTowards(u, turnRate, tx, ty, slow, mp) {
  let want = fxAtan2(ty - u.y, tx - u.x);
  const clear = ang => {
    for (const ahead of [fx(0.8), fx(1.6)]) {
      const px = u.x + Math.round(ahead * Math.cos(ang / FULL * Math.PI * 2));
      const py = u.y + Math.round(ahead * Math.sin(ang / FULL * Math.PI * 2));
      const txl = px >> FP_SHIFT, tyl = py >> FP_SHIFT;
      if (txl < 0 || tyl < 0 || txl >= mp.width || tyl >= mp.height) return false;
      if (!passTile(mp.terrain[tyl * mp.width + txl])) return false;
    }
    return true;
  };
  if (!clear(want)) {
    for (const off of [341, 683, 1024, 1365]) {
      if (clear((want + off) & 4095)) { want = (want + off) & 4095; break; }
      if (clear((want - off) & 4095)) { want = (want - off) & 4095; break; }
    }
  }
  const d = angDiff(u.heading, want);
  const steer = fxClamp(Math.round(d * FP / Math.max(1, turnRate)), -FP, FP);
  const ad = Math.abs(d);
  const throttle = ad > 512 ? fx(0.15) : ad > 256 ? fx(0.5) : slow ? fx(0.6) : FP;
  return { steer, throttle };
}
function gridPath(a, b, mp) {
  const w = mp.width, h = mp.height, start = a[1]*w+a[0], goal = b[1]*w+b[0];
  if (start === goal) return [];
  const gScore = new Float32Array(w*h).fill(1e9);
  const fScore = new Float32Array(w*h).fill(1e9);
  const came = new Int32Array(w*h).fill(-1);
  const closed = new Uint8Array(w*h);
  const heap = new Int32Array(w*h + 1);
  let hn = 0;
  const push = (node) => {
    let i = ++hn; heap[i] = node;
    while (i > 1) {
      const p = i >> 1;
      if (fScore[heap[p]] <= fScore[heap[i]]) break;
      const t = heap[p]; heap[p] = heap[i]; heap[i] = t; i = p;
    }
  };
  const pop = () => {
    const top = heap[1]; heap[1] = heap[hn--];
    let i = 1;
    for (;;) {
      const l = i << 1, r = l + 1; let m = i;
      if (l <= hn && fScore[heap[l]] < fScore[heap[m]]) m = l;
      if (r <= hn && fScore[heap[r]] < fScore[heap[m]]) m = r;
      if (m === i) break;
      const t = heap[m]; heap[m] = heap[i]; heap[i] = t; i = m;
    }
    return top;
  };
  const gx = goal % w, gy = (goal - gx) / w;
  const heur = (i) => { const x = i % w, y = (i - x) / w; const dx = Math.abs(x-gx), dy = Math.abs(y-gy); return Math.max(dx,dy) + 0.4142 * Math.min(dx,dy); };
  gScore[start] = 0; fScore[start] = heur(start); push(start);
  while (hn > 0) {
    const i = pop();
    if (closed[i]) continue;
    if (i === goal) break;
    closed[i] = 1;
    const x = i % w, y = (i - x) / w;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const j = ny*w+nx;
      if (closed[j] || !passTile(mp.terrain[j])) continue;
      if (dx && dy && (!passTile(mp.terrain[y*w+nx]) || !passTile(mp.terrain[ny*w+x]))) continue;
      const cost = (dx && dy) ? 1.4142 : 1;
      const tentative = gScore[i] + cost;
      if (tentative < gScore[j]) {
        came[j] = i; gScore[j] = tentative; fScore[j] = tentative + heur(j); push(j);
      }
    }
  }
  if (came[goal] === -1 && goal !== start) return [];
  const path = [];
  for (let i = goal; i !== start && i !== -1; i = came[i]) path.push([i % w, (i - i % w) / w]);
  return path.reverse();
}
function buildFlow(gt, mp) {
  const w = mp.width, h = mp.height, n = w*h;
  const dist = new Float32Array(n).fill(1e9);
  const next = new Int32Array(n).fill(-1);
  const heap = new Int32Array(n + 1); let hn = 0;
  const push = (node) => { let i = ++hn; heap[i] = node; while (i > 1) { const p = i >> 1; if (dist[heap[p]] <= dist[heap[i]]) break; const t = heap[p]; heap[p] = heap[i]; heap[i] = t; i = p; } };
  const pop = () => { const top = heap[1]; heap[1] = heap[hn--]; let i = 1; for (;;) { const l = i<<1, r = l+1; let m = i; if (l <= hn && dist[heap[l]] < dist[heap[m]]) m = l; if (r <= hn && dist[heap[r]] < dist[heap[m]]) m = r; if (m === i) break; const t = heap[m]; heap[m] = heap[i]; heap[i] = t; i = m; } return top; };
  const start = gt[1]*w + gt[0];
  if (start < 0 || start >= n || !passTile(mp.terrain[start])) return null;
  dist[start] = 0; push(start);
  while (hn > 0) {
    const i = pop();
    const x = i % w, y = (i - x) / w;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = x + dx, ny = y + dy;
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) continue;
      const j = ny*w+nx;
      if (!passTile(mp.terrain[j])) continue;
      if (dx && dy && (!passTile(mp.terrain[y*w+nx]) || !passTile(mp.terrain[ny*w+x]))) continue;
      const nd = dist[i] + ((dx && dy) ? 1.4142 : 1);
      if (nd < dist[j]) { dist[j] = nd; next[j] = i; push(j); }
    }
  }
  return next;
}
function nearestPassableTile(mp, x, y) {
  for (let r = 0; r < Math.max(mp.width, mp.height); r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
    if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
    const nx = x + dx, ny = y + dy;
    if (nx < 0 || ny < 0 || nx >= mp.width || ny >= mp.height) continue;
    if (passTile(mp.terrain[ny*mp.width+nx])) return [nx, ny];
  }
  return [x, y];
}
class Navigator {
  constructor(mp, id) { this.mp = mp; this.id = id || 0; this.path = []; this.goal = null; this.age = 0; this.sinceReplan = 0; this.stuck = 0; this.nextPlan = (id || 0) % 4; }
  next(u, gx, gy, nudge, tick) {
    const g = nearestPassableTile(this.mp, tileOf(gx), tileOf(gy));
    const here = [tileOf(u.x), tileOf(u.y)];
    this.age++; this.sinceReplan++;
    this.stuck = u.blocked ? this.stuck + 1 : 0;
    const flow = flows.get(g[1] * this.mp.width + g[0]);
    if (flow) {
      this.goal = g; this.path = []; this.age = 0; this.sinceReplan = 0;
      const idx = here[1] * this.mp.width + here[0];
      const ni = (idx >= 0 && idx < flow.length) ? flow[idx] : -1;
      if (ni >= 0 && ni !== idx) {
        const wx = ni % this.mp.width, wy = (ni - wx) / this.mp.width;
        return { wp: [centre(wx), centre(wy)], stuck: this.stuck };
      }
      return { wp: [centre(g[0]), centre(g[1])], stuck: this.stuck };
    }
    const goalChanged = !this.goal || Math.max(Math.abs(this.goal[0]-g[0]), Math.abs(this.goal[1]-g[1])) >= 3;
    if ((goalChanged || this.age > 45 + nudge % 9 || (u.blocked && this.sinceReplan > 8)) && tick >= planGate) {
      this.goal = g; this.age = 0; this.sinceReplan = 0;
      this.path = gridPath(here, g, this.mp);
      planGate = tick + 2;
    } else if (goalChanged) {
      this.path = [];
    }
    while (this.path.length && this.path[0][0] === here[0] && this.path[0][1] === here[1]) this.path.shift();
    const wp = this.path[0] ?? g;
    return { wp: [centre(wp[0]), centre(wp[1])], stuck: this.stuck };
  }
}
function navFor(id) { let n = navs.get(id); if (!n) { n = new Navigator(map, id); navs.set(id, n); } return n; }
function nearestOf(u, cs) { let best = null, bd = Infinity; for (const c of cs) { const d = fxLen(c.x-u.x, c.y-u.y); if (d < bd) { bd = d; best = c; } } return best; }
function predict(c, ticks) { return [c.x + fxMulSafe(c.speed, ticks * FP, Math.cos(c.heading / FULL * Math.PI * 2)), c.y + fxMulSafe(c.speed, ticks * FP, Math.sin(c.heading / FULL * Math.PI * 2))]; }
function clampGoal(g) { return [fxClamp(g[0], FP, (map.width << FP_SHIFT) - FP), fxClamp(g[1], FP, (map.height << FP_SHIFT) - FP)]; }
function away(u, from, tiles) {
  const ang = fxAtan2(u.y - from[1], u.x - from[0]);
  return clampGoal([u.x + Math.round(Math.cos(ang / FULL * Math.PI * 2) * tiles * FP), u.y + Math.round(Math.sin(ang / FULL * Math.PI * 2) * tiles * FP)]);
}
function applyBackoff(u, stuck, tick, order) {
  const b = backoff.get(u.id);
  if (b && tick < b.until) { order.throttle = -fx(0.7); order.steer = b.steer; return; }
  if (stuck > 2 && (!b || tick >= b.until + 10)) {
    const steer = ((u.id + (tick >> 4)) & 1) ? FP : -FP;
    backoff.set(u.id, { until: tick + 14, steer });
    order.throttle = -fx(0.7); order.steer = steer;
  }
}
function pickObjective(o) {
  hillOwner = o.hillOwner;
  if (!o.objectives || o.objectives.length <= 1) return;
  const spawn = map.spawns[side];
  const hx = centre(spawn[0]), hy = centre(spawn[1]);
  let best = null, score = -1;
  for (const ob of o.objectives) {
    if (ob.owner === side && ob.state === "held") continue;
    const sc = ob.weight / (1 + fxLen(ob.x - hx, ob.y - hy) / FP);
    if (sc > score) { score = sc; best = ob; }
  }
  if (best) { hill = [best.x, best.y]; hillOwner = best.owner; }
}
function engineerAbilities(u, s, order, threat, dist, tick) {
  if (!s.abilities) return;
  if (threat && dist < fx(16) && u.charges.smoke > 0 && tick - lastSmoke > 200) { order.ability = "smoke"; lastSmoke = tick; return; }
  if (u.charges.mine > 0 && fxLen(u.x - hill[0], u.y - hill[1]) < fx(9) && tick % 30 === 0) order.ability = "mine";
}
function lockFire(u, s, order, live, dist) {
  if (!s.gun.lockTicks) return false;
  if (live && dist <= s.gun.maxRange && dist >= s.gun.minRange) {
    order.target = live.id; order.aimAt = [live.x, live.y];
    if (u.lockTicks >= s.gun.lockTicks && u.reload === 0 && u.ammo !== 0) order.fire = true;
  }
  return true;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const pick = ["missile", "mbt", "drone", "scout"];
    const cost = pick.reduce((c,k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },
  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    hill = [Math.floor(map.width/2)*FP + FP/2, Math.floor(map.height/2)*FP + FP/2];
    navs = new Map(); for (const u of h.units) navs.set(u.id, new Navigator(map, u.id));
    flows = new Map();
    const goalTiles = [];
    goalTiles.push([tileOf(hill[0]), tileOf(hill[1])]);
    for (const ob of h.objectives || []) goalTiles.push([tileOf(ob.x), tileOf(ob.y)]);
    const esp = map.spawns[side === 0 ? 1 : 0];
    goalTiles.push([esp[0], esp[1]]);
    for (const gt of goalTiles) {
      const key = gt[1] * map.width + gt[0];
      if (flows.has(key)) continue;
      const nt = nearestPassableTile(map, gt[0], gt[1]);
      const flow = buildFlow(nt, map);
      if (flow) flows.set(nt[1] * map.width + nt[0], flow);
    }
  },
  tick(o) {
    pickObjective(o);
    if (o.contacts.length) { lastContacts = o.contacts; lastSeenTick = o.tick; }
    const fresh = o.tick - lastSeenTick < 80 ? lastContacts : [];
    if (o.contacts.length) { lastContacts = o.contacts; lastSeenTick = o.tick; }
    for (const c of o.contacts) memory.set(c.id, { c, tick: o.tick });
    for (const [id, m] of memory) if (o.tick - m.tick > 400) memory.delete(id);
    const rememberedList = [...memory.values()].map(m => m.c);
    const units = [];
    for (const u of o.units) {
      if (!u.alive) continue;
      const s = rules.units[u.kind];
      const order = { id: u.id };
      if (o.contacts.length) quietSince = o.tick;
      const live = nearestOf(u, o.contacts);
      const remembered = nearestOf(u, rememberedList);
      const target = live ?? remembered;
      const dist = target ? fxLen(target.x - u.x, target.y - u.y) : Infinity;
      const enemySpawn = map.spawns[side === 0 ? 1 : 0];
      const enemyHome = [centre(enemySpawn[0]), centre(enemySpawn[1])];
      let goal = null;
      for (const inc of o.incoming) {
        const d = fxLen(inc.x - u.x, inc.y - u.y);
        if (d < fx(4.5) && inc.ticks < 45) { goal = away(u, [inc.x, inc.y], 6); break; }
      }
      const idleKey = u.id;
      if (u.inForest && !live && Math.abs(u.speed) < fx(0.05)) forestIdle.set(idleKey, (forestIdle.get(idleKey) ?? 0) + 1);
      else forestIdle.set(idleKey, 0);
      if (!goal && (forestIdle.get(idleKey) ?? 0) > 40) {
        const tx = u.x >> FP_SHIFT, ty = u.y >> FP_SHIFT;
        let best = null, bd = 1e9;
        for (let dy = -6; dy <= 6; dy++) for (let dx = -6; dx <= 6; dx++) {
          const x = tx + dx, y = ty + dy;
          if (x < 0 || y < 0 || x >= map.width || y >= map.height) continue;
          if (map.terrain[y*map.width+x] !== 0) continue;
          const d = dx*dx + dy*dy;
          if (d < bd) { bd = d; best = [x,y]; }
        }
        if (best) goal = [centre(best[0]), centre(best[1])];
      }
      if (!goal) {
        if (u.kind === "mbt" || u.kind === "apc" || u.kind === "missile") {
          if (live) {
            const want = Math.round(s.gun.maxRange * 0.7);
            goal = dist > want ? [live.x, live.y] : dist < fx(8) ? away(u, [live.x, live.y], 4) : [u.x, u.y];
          } else if (remembered) goal = [remembered.x, remembered.y];
          else goal = o.tick - quietSince > 300 && hillOwner === side ? enemyHome : hill;
        } else if (u.kind === "scout" || u.kind === "drone") {
          if (live) {
            const standoff = Math.round(s.sensorRange * 0.7);
            goal = dist < standoff - fx(4) ? away(u, [live.x, live.y], 8) : dist > standoff + fx(4) ? [live.x, live.y] : [u.x, u.y];
          } else if (remembered) goal = [remembered.x, remembered.y];
          else goal = o.tick - quietSince > 200 ? enemyHome : [hill[0], hill[1] + (side === 0 ? -fx(10) : fx(10))];
        } else {
          const spawn = map.spawns[side];
          const post = [centre(spawn[0]) + (hill[0] - centre(spawn[0])) * 2 / 5 | 0, hill[1] + (side === 0 ? fx(6) : -fx(6))];
          goal = target && dist < s.gun.minRange + fx(6) ? away(u, [target.x, target.y], 8) : post;
        }
      }
      if (o.canMove && goal && !(goal[0] === u.x && goal[1] === u.y)) {
        const g = clampGoal(goal);
        const nav = navFor(u.id).next(u, g[0], g[1], u.id, o.tick);
        Object.assign(order, driveTowards(u, s.turnRate, nav.wp[0], nav.wp[1], u.kind === "mbt" && dist < fx(14), map));
        applyBackoff(u, nav.stuck, o.tick, order);
        if (u.kind === "mbt" && live && goal[0] === u.x && goal[1] === u.y) {
          const d = angDiff(u.heading, fxAtan2(live.y - u.y, live.x - u.x));
          order.steer = fxClamp(Math.round(d * FP / Math.max(1, s.turnRate)), -FP, FP);
          order.throttle = 0;
        }
      }
      engineerAbilities(u, s, order, live ?? target, dist, o.tick);
      if (lockFire(u, s, order, live, dist)) {}
      else if (s.gun.mode === "direct") {
        if (live && dist <= s.gun.maxRange) {
          const flight = Math.max(1, Math.round(dist / Math.max(1, s.gun.shellSpeed)));
          const [tx, ty] = predict(live, flight);
          order.aimAt = [tx, ty];
          if (u.reload === 0 && u.ammo !== 0 && Math.abs(angDiff(u.turret, fxAtan2(ty - u.y, tx - u.x))) <= s.gun.aimTolerance) order.fire = true;
        } else if (target) order.aimAt = [target.x, target.y];
      } else if (live && s.secondary && dist <= s.secondary.maxRange && u.reload2 === 0) {
        const want = fxAtan2(live.y - u.y, live.x - u.x);
        const d = angDiff(u.heading, want);
        if (Math.abs(d) <= s.secondary.aimTolerance) order.fire = true;
        else { order.steer = fxClamp(Math.round(d * FP / Math.max(1, s.turnRate)), -FP, FP); order.throttle = 0; }
      } else if (s.gun.mode === "indirect" && u.reload === 0 && u.ammo !== 0) {
        const shootAt = live ?? (remembered && o.tick - (memory.get(remembered.id)?.tick ?? 0) < 40 ? remembered : null);
        if (shootAt) {
          const d = fxLen(shootAt.x - u.x, shootAt.y - u.y);
          if (d >= s.gun.minRange && d <= s.gun.maxRange) {
            const flight = Math.round(2 * rules.tickHz + d / FP * (rules.tickHz * 0.05));
            const [px, py] = live ? predict(shootAt, flight) : [shootAt.x, shootAt.y];
            order.fire = clampGoal([px, py]);
          }
        }
      }
      units.push(order);
    }
    return { tick: o.tick, units };
  },
};
