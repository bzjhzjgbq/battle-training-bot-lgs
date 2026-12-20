// ============================================================================
// Little Code Sauce — a deterministic combined-arms controller for battle.training
// Season 3 ("Combined Arms", rule s3.0.x).
//
// Design
//   * Draft two missile carriers and two reconnaissance drones (12 pts).
//   * Missile carriers capture objectives. Drones scout, but never capture.
//   * Datalink: a drone spots; both carriers share target reservations so two
//     70-damage homing missiles do not overkill a 70-HP artillery piece.
//   * Carriers kite at stand-off range and break line of fire when an ally is
//     in front of the gun. Movement follows precomputed tile distance fields.
//
// Everything here is original controller code built against the public API and
// the locally shipped simulator. No network, filesystem, clock or randomness.
// ============================================================================
const FP = 65536, FULL = 4096, MASK = 4095, INF = 0x7fffffff;
let R, M, W, H, SIDE, SPAWN, ENEMY_SPAWN, nav, fields, objectivesAtHello;

function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }
function angleOf(dx, dy) { return Math.round(Math.atan2(dy, dx) * FULL / (2 * Math.PI)) & MASK; }
function angleDiff(a, b) { let d = (b - a) & MASK; return d > 2048 ? d - 4096 : d; }
function idx(x, y) { return y * W + x; }
function tileOpen(x, y) {
  if (x < 0 || y < 0 || x >= W || y >= H) return false;
  return (R.terrainSpeed[M.terrain[idx(x, y)]] ?? 0) > 0;
}
function tileOfPx(v) { return Math.floor(v / FP); }
function clampedTile(v) { return [clamp(tileOfPx(v), 0, W - 1), clamp(Math.floor(v / FP), 0, H - 1)]; }
function centreOfTile(x, y) { return [x * FP + 32768, y * FP + 32768]; }

/** Nearest passable tile (BFS in a small box). Start tile is expected passable. */
function nearestOpen(x, y, maxR) {
  if (tileOpen(x, y)) return [x, y];
  maxR = maxR || 8;
  let best = null, bd = INF;
  for (let r = 1; r <= maxR && best === null; r++) {
    for (let yy = y - r; yy <= y + r; yy++) for (let xx = x - r; xx <= x + r; xx++) {
      if (Math.max(Math.abs(xx - x), Math.abs(yy - y)) !== r || !tileOpen(xx, yy)) continue;
      const d = (xx - x) * (xx - x) + (yy - y) * (yy - y);
      if (d < bd) { bd = d; best = [xx, yy]; }
    }
  }
  return best || [x, y];
}

/** Weighted distance field from one tile to every passable tile (Dijkstra, 8-way). */
function makeField(seedTile) {
  const n = W * H;
  const dist = new Int32Array(n); dist.fill(INF);
  const heapK = new Int32Array(n * 4), heapV = new Int32Array(n * 4);
  let size = 0;
  function push(k, v) {
    if (v >= dist[k]) return;
    dist[k] = v;
    let i = size++;
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (heapV[p] <= v) break;
      heapK[i] = heapK[p]; heapV[i] = heapV[p]; i = p;
    }
    heapK[i] = k; heapV[i] = v;
  }
  const s = nearestOpen(seedTile[0], seedTile[1]);
  push(idx(s[0], s[1]), 0);
  while (size > 0) {
    const d = heapV[0], k = heapK[0]; size--;
    if (size > 0) {
      const lk = heapK[size], lv = heapV[size]; let i = 0;
      while (true) {
        let c = i * 2 + 1; if (c >= size) break;
        if (c + 1 < size && heapV[c + 1] < heapV[c]) c++;
        if (heapV[c] >= lv) break;
        heapK[i] = heapK[c]; heapV[i] = heapV[c]; i = c;
      }
      heapK[i] = lk; heapV[i] = lv;
    }
    if (d > dist[k]) continue;
    const x = k % W, y = (k - x) / W;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = x + dx, ny = y + dy;
      if (!tileOpen(nx, ny)) continue;
      // Don't cut diagonally between two walls.
      if (dx && dy && (!tileOpen(x + dx, y) || !tileOpen(x, y + dy))) continue;
      const step = (dx && dy) ? 14 : 10;
      const extra = M.terrain[idx(nx, ny)] === 1 ? 3 : 0; // a little forest cost, not impassable
      push(idx(nx, ny), d + step + extra);
    }
  }
  return dist;
}

/** Choose next tile along the field; prefer keeping momentum and avoiding corners. */
function nextTile(u, role, field, goalTile) {
  const ux = tileOfPx(u.x), uy = tileOfPx(u.y), here = idx(ux, uy);
  if (here === idx(goalTile[0], goalTile[1])) return [ux, uy];
  const cur = field[here] ?? INF;
  let best = -1, bestScore = INF;
  const prev = role.prev || -1;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = ux + dx, ny = uy + dy;
    if (!tileOpen(nx, ny)) continue;
    if (dx && dy && (!tileOpen(ux + dx, uy) || !tileOpen(ux, uy + dy))) continue;
    const j = idx(nx, ny), dj = field[j];
    if (dj === undefined || dj >= INF) continue;
    if (dj >= cur && j !== idx(goalTile[0], goalTile[1])) continue;
    // Prefer tiles with open neighbours (room for hull radius).
    let walls = 0;
    for (let k = 0; k < 4; k++) if (!tileOpen(nx + [1, -1, 0, 0][k], ny + [0, 0, 1, -1][k])) walls++;
    let score = dj * 3 + (walls > 2 ? 8 : walls > 1 ? 2 : 0) - (j === prev ? 3 : 0);
    // Keep heading: reward tiles close to current velocity direction.
    const a = angleOf(nx * FP - u.x, ny * FP - u.y);
    score += Math.abs(angleDiff(u.heading, a)) / 400;
    if (score < bestScore) { bestScore = score; best = j; }
  }
  if (best < 0) return null;
  return [best % W, Math.floor(best / W)];
}

const controller = {
  draft(h) {
    const d = h.draft; if (!d) return undefined;
    const pick = ["missile", "missile", "drone", "drone"];
    const cost = pick.reduce((s, k) => s + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.length >= d.min && pick.length <= d.max && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; M = h.map; W = M.width; H = M.height; SIDE = h.side;
    SPAWN = M.spawns[SIDE]; ENEMY_SPAWN = M.spawns[1 - SIDE];
    objectivesAtHello = h.objectives || [];
    fields = [];
    for (const ob of objectivesAtHello) {
      fields.push({ ob, field: makeField([tileOfPx(ob.x), tileOfPx(ob.y)]) });
    }
    const homeField = makeField(SPAWN);
    nav = { carriers: new Map(), drones: new Map(), pending: [], seen: new Map(), epoch: 0 };
    for (const key of ['drones','carriers']) for (const r of nav[key].values()) r.phase = 0;
  },

  tick(o) { try { return decide(o); } catch (e) { return { units: [] }; } }
};
globalThis.controller = controller;

function decide(o) {
  if (!R || !o || !o.units) return { units: [] };
  const tick = o.tick, units = o.units.filter(u => u.alive), contacts = o.contacts || [];
  // --------------------------- bookkeeping ---------------------------
  // Refresh memory of contacts and remove reservations whose missile has clearly landed.
  for (const [cid, seen] of nav.seen) if (tick - seen.last > 110) nav.seen.delete(cid);
  for (const c of contacts) {
    const cs = R.units[c.kind]; if (!cs) continue;
    const hpNow = c.hpFrac / FP * cs.hp;
    const mem = nav.seen.get(c.id);
    if (!mem) nav.seen.set(c.id, { hp: hpNow, kind: c.kind, last: tick });
    else { mem.hp = Math.min(mem.hp, hpNow); mem.last = tick; }
  }
  for (let i = nav.pending.length - 1; i >= 0; i--) {
    const p = nav.pending[i], mem = nav.seen.get(p.target);
    let landed = false;
    const moved = mem && mem.last > p.at + 8;
    if (moved && mem.hp <= p.hpAtLaunch - p.damage * 0.42) landed = true;
    if (tick - p.at > 110) landed = true;
    if (landed) nav.pending.splice(i, 1);
  }
  const pendingDamage = (targetId) => nav.pending.reduce((s, p) => s + (p.target === targetId ? p.damage : 0), 0);
  const orders = [];
  const groundOwn = units.filter(u => u.kind !== 'drone');
  const carrierIds = groundOwn.map(u => u.id).sort((a, b) => a - b);
  const primaryId = carrierIds[0];
  const carrierPositions = groundOwn.map(u => ({ x: u.x, y: u.y }));

  // --------------------------- objective selection ---------------------------
  // Central objective is identified by weight, then by proximity to map centre.
  let centreIndex = -1, centreScore = -1;
  for (let i = 0; i < fields.length; i++) {
    const ob = fields[i].ob;
    const centrality = -Math.hypot(ob.x - W * FP / 2, ob.y - H * FP / 2) / FP;
    const sc = ob.weight * 100 + centrality;
    if (sc > centreScore) { centreScore = sc; centreIndex = i; }
  }
  const centreField = fields[centreIndex];
  const centreOpenTick = R.objectives && R.objectives.centreOpensAt || 0;

  // --------------------------- carriers ---------------------------
  for (const u of groundOwn) {
    const spec = R.units[u.kind], gun = spec.gun;
    let role = nav.carriers.get(u.id);
    if (!role) { role = { prev: -1, stuck: 0, obj: -1, lastObj: -1, switchTick: 0, targetId: 0 }; nav.carriers.set(u.id, role); }
    const order = { id: u.id };
    const isPrimary = u.id === primaryId;

    // ---- target selection with shared damage reservations ----
    let chosen = null;
    const candidates = [];
    for (const c of contacts) {
      const cs = R.units[c.kind]; if (!cs || c.kind === u.kind && false) continue;
      const dd = Math.hypot(c.x - u.x, c.y - u.y);
      if (dd < gun.minRange || dd > gun.maxRange * 0.985) continue;
      const rawHp = c.hpFrac / FP * cs.hp;
      const reserved = pendingDamage(c.id);
      const remaining = rawHp - reserved;
      if (remaining <= cs.hp * 0.02) continue;
      const shots = Math.ceil(remaining / (gun.damage - 8));
      // Threat ordering. Prefer removing an enemy in one hit; among equals, remove its best weapon.
      let threat;
      if (c.kind === 'missile') threat = 14.0;
      else if (c.kind === 'scout') threat = 12.0;
      else if (c.kind === 'artillery') threat = 11.5;
      else if (c.kind === 'mbt') threat = 10.5;
      else if (c.kind === 'apc') threat = 7.0;
      else if (c.kind === 'drone') threat = 7.0;
      else if (c.kind === 'engineer') threat = 4.0;
      else threat = 1;
      // Lower score is better: shots to neutralise weighted by threat.
      let score = shots * 2.6 - threat * 0.16 + (dd / gun.maxRange) * 0.48 + (1 - rawHp / cs.hp) * 0.6;
      if (c.id === u.lockTarget) score -= 0.42;
      if (c.id === role.targetId) score -= 0.28;
      candidates.push({ c, score, dd, shots });
    }
    candidates.sort((a, b) => a.score - b.score);
    if (candidates.length) chosen = candidates[0].c;
    role.targetId = chosen ? chosen.id : 0;
    if (chosen) {
      const dd = Math.hypot(chosen.x - u.x, chosen.y - u.y);
      order.target = chosen.id;
      if (u.lockTicks >= gun.lockTicks && u.reload === 0 && u.ammo !== 0 && dd >= gun.minRange && dd <= gun.maxRange) {
        order.fire = true;
        const cs = R.units[chosen.kind];
        const rawHp = chosen.hpFrac / FP * cs.hp;
        nav.pending.push({ shooter: u.id, target: chosen.id, at: tick, damage: gun.damage, hpAtLaunch: rawHp - pendingDamage(chosen.id), kind: chosen.kind });
      }
    }

    // ---- which objective should this carrier service? ----
    // The primary carrier anchors the centre. The second takes a flank early, then joins the centre.
    const tickOpen = tick >= centreOpenTick;
    if (isPrimary) role.obj = centreIndex;
    else {
      // pick a flank not yet held by us if one exists and centre is being covered by primary.
      let flank = -1, bscore = -1e9;
      for (let i = 0; i < fields.length; i++) {
        if (i === centreIndex) continue;
        const ob = fields[i].ob;
        const owned = ob.owner === SIDE && ob.state === 'held';
        if (owned) continue;
        const dd = fields[i].field[idx(clamp(tileOfPx(u.x), 0, W - 1), clamp(tileOfPx(u.y), 0, H - 1))];
        const sc = ob.weight * 100 - dd / 20;
        if (sc > bscore) { bscore = sc; flank = i; }
      }
      if (flank >= 0 && tick < 1500) role.obj = flank; else role.obj = centreIndex;
    }
    let F = fields[role.obj] || centreField, ob = F.ob;
    // If our assigned point has been secured, rotate: secondary goes centre; primary stays home as anchor.
    const held = ob.owner === SIDE && ob.state === 'held';
    if (held && !isPrimary && role.obj !== centreIndex) { role.obj = centreIndex; F = centreField; ob = F.ob; }
    if (held && isPrimary && role.obj !== centreIndex) { role.obj = centreIndex; F = centreField; ob = F.ob; }

    // ---- movement ----
    const ux = tileOfPx(u.x), uy = tileOfPx(u.y), tileHere = idx(clamp(ux, 0, W - 1), clamp(uy, 0, H - 1));
    const obx = tileOfPx(ob.x), oby = tileOfPx(ob.y);
    const dToOb = Math.hypot(u.x - ob.x, u.y - ob.y) / FP;
    const captureRadius = (ob.radius || 5 * FP) / FP;
    // Identify nearest real ground threat (drones have no gun and should not make a carrier retreat).
    let nearest = null, nd = 1e12, nearestGroundThreat = null, ngd = 1e12;
    for (const c of contacts) {
      const dd = Math.hypot(c.x - u.x, c.y - u.y);
      if (dd < nd) { nd = dd; nearest = c; }
      if (c.kind !== 'drone' && dd < ngd) { ngd = dd; nearestGroundThreat = c; }
    }
    let goal = null; // pixel point
    let mode = 'travel';
    // The unheld centre opens at tick 500: arrive at edge and wait, do not stand idle far away.
    const wantsCapture = !held;
    if (wantsCapture) {
      // travel path to objective tile unless we are already inside capture area
      if (dToOb > captureRadius * 0.62) {
        const nt = nextTile(u, role, F.field, [obx, oby]);
        if (nt) { role.prev = idx(ux, uy); goal = centreOfTile(nt[0], nt[1]); mode = 'objective'; }
      } else {
        // Inside the circle. Hold near its friendly-side edge, so distant enemies need to come closer.
        const a = angleOf(SPAWN[0] * FP - ob.x, SPAWN[1] * FP - ob.y);
        const r = Math.max(0, captureRadius * 0.38);
        goal = [Math.round(ob.x + Math.cos(a / FULL * 2 * Math.PI) * r * FP), Math.round(ob.y + Math.sin(a / FULL * 2 * Math.PI) * r * FP)];
        mode = 'capture';
      }
    } else {
      // Owned: centre anchor sits on friendly-side inner ring; secondary join with wider arc.
      const a = angleOf(SPAWN[0] * FP - ob.x, SPAWN[1] * FP - ob.y) + (isPrimary ? 0 : 420);
      const r = Math.max(0, captureRadius * 0.42);
      goal = [Math.round(ob.x + Math.cos(a / FULL * 2 * Math.PI) * r * FP), Math.round(ob.y + Math.sin(a / FULL * 2 * Math.PI) * r * FP)];
      mode = 'hold';
    }
    // Threat-aware positioning. A carrier must kite especially while its rack reloads; otherwise it holds
    // only if an enemy can actually kill it in the next cycle. It keeps the target within missile reach.
    const moveThreats = [];
    for (const c of contacts) { if (c.kind === 'drone') continue; const d = Math.hypot(c.x - u.x, c.y - u.y) / FP; if (d < 32) moveThreats.push({ c, d }); }
    let avoid = null, ad = 1e9;
    for (const th of moveThreats) {
      const c = th.c;
      const danger = (c.kind === 'mbt' || c.kind === 'missile' || c.kind === 'artillery' || c.kind === 'scout' || c.kind === 'apc') ? 1 : 0.7;
      const reach = Math.max(u.reload > 0 ? 28 : 20, u.hp < 32 ? 35 : 0);
      if (th.d < reach && th.d * danger < ad) { ad = th.d * danger; avoid = c; }
    }
    if (avoid && o.canMove) {
      // If the whole rack is empty, replenish only if our carriers cannot stay alive on the line.
      const homeDist = Math.hypot(u.x - SPAWN[0] * FP, u.y - SPAWN[1] * FP) / FP;
      let safeStart = true; let retreat = false;
      const avgHp = groundOwn.reduce((sum, g) => sum + g.hp, 0) / groundOwn.length;
      if ((u.ammo === 0 || (avgHp < 28 && u.hp < 36)) && tick > 600) {
        // Re-arm at spawn, then return. Other carrier covers the point while we are away.
        const need = u.hp < 36 && avgHp < 35;
        retreat = (u.ammo === 0 || need);
        if (retreat) {
          role.rearm = true;
          if (homeDist < 3.2 && u.reload === 0 && u.ammo < 6) { goal = [SPAWN[0] * FP + 32768, SPAWN[1] * FP + 32768]; mode = 'rearm'; }
          else {
            const route = homeField;
            // While retreating for HP we can stop when out of danger; while re-arming, go all the way to the rack.
            const atHome = homeDist < 3.2;
            if (!atHome) { const nt = nextTile(u, role, route, SPAWN); if (nt) { role.prev = idx(clampedTile(u.x)[0], clampedTile(u.y)[1]); goal = centreOfTile(nt[0], nt[1]); mode = 'home'; } }
          }
        }
      }
      if (!retreat) {
        role.rearm = false;
        // vector away from the closest shooter plus a tangential component avoids running straight to the wall
        let fx = 0, fy = 0;
        for (const th of moveThreats) { const rr = Math.max(th.d - 7, 3); const w = 1 / rr; const ddx = u.x - th.c.x, ddy = u.y - th.c.y; fx += ddx / (Math.hypot(ddx, ddy) || 1) / rr; fy += ddy / (Math.hypot(ddx, ddy) || 1) / rr; }
        const vl = Math.hypot(fx, fy) || 1; fx /= vl; fy /= vl;
        const ang = angleOf(fx, fy);
        // precompute favorable kite run: pick tangent sign that stays closer to the contested point and away from the map edge
        const want = (isPrimary && tick > 520) ? ob : goal;
        const toWant = want ? [want[0] - u.x, want[1] - u.y] : [0, 0];
        const t1 = [ -fy, fx ], t2 = [ fy, -fx ];
        const dot1 = toWant[0] * t1[0] + toWant[1] * t1[1], dot2 = toWant[0] * t2[0] + toWant[1] * t2[1];
        const tang = dot1 >= dot2 ? t1 : t2;
        const mixX = fx * 0.64 + tang[0] * 0.36, mixY = fy * 0.64 + tang[1] * 0.36;
        const r = (ad < 14 ? 9 : 6) * FP;
        const px = u.x + mixX / (Math.hypot(mixX, mixY) || 1) * r, py = u.y + mixY / (Math.hypot(mixX, mixY) || 1) * r;
        const pxT = clamp(tileOfPx(px), 1, W - 2), pyT = clamp(tileOfPx(py), 1, H - 2);
        if (tileOpen(pxT, pyT)) goal = [px, py]; else {
          // Wall behind us: arc sideways toward open space (choose the tangent direction, checking nearby tiles).
          let picked = null;
          for (const sgn of [-1, 1]) { const a = (ang + sgn * 205) & MASK; const gx = u.x + Math.cos(a / FULL * 2 * Math.PI) * 5 * FP, gy = u.y + Math.sin(a / FULL * 2 * Math.PI) * 5 * FP; if (tileOpen(tileOfPx(gx), tileOfPx(gy))) { picked = [gx, gy]; break; } }
          if (picked) goal = picked; else { const nt = nextTile(u, role, F.field, [obx, oby]); if (nt) goal = centreOfTile(nt[0], nt[1]); }
        }
        mode = 'kite';
      }
    } else { role.rearm = false; }
    // After rearming, go back immediately even if the path passed through an enemy's close range.
    if (role.rearm && u.ammo > 2 && u.hp > 40) role.rearm = false;

    // ---- drive to goal ----
    if (goal && o.canMove) {
      let dx = goal[0] - u.x, dy = goal[1] - u.y, gd = Math.hypot(dx, dy);
      // Deadband to stop jitter when on station.
      if (gd > FP * 0.55) {
        const want = angleOf(dx, dy), dh = angleDiff(u.heading, want);
        // If nearly facing target, go. Rotating in place with minimal throttle makes tight turns faster.
        let throttle = Math.abs(dh) > 900 ? Math.round(FP * 0.22) : Math.abs(dh) > 220 ? Math.round(FP * 0.55) : FP;
        // Approach a station gently; look ahead for blocked tiles to avoid ping-pong.
        if (gd < FP * 1.5) throttle = Math.min(throttle, Math.max(900, Math.round(gd / (FP * 1.5) * FP * 0.8)));
        const aheadAng = u.heading;
        // Probe a short distance in the facing direction; if blocked, turn toward the goal at low speed.
        const c = Math.cos(aheadAng / FULL * 2 * Math.PI), sn = Math.sin(aheadAng / FULL * 2 * Math.PI);
        const px = tileOfPx(u.x + c * FP * 1.25), py = tileOfPx(u.y + sn * FP * 1.25);
        const room = tileOpen(px, py);
        // Wheels on a wall or ally: back off, steer opposite, try again.
        role.stuck = u.blocked ? role.stuck + 1 : Math.max(0, role.stuck - 1);
        if (!room && role.stuck >= 2) {
          const right = tileOpen(tileOfPx(u.x + Math.cos((u.heading + 300) / FULL * 2 * Math.PI) * FP * 1.3), tileOfPx(u.y + Math.sin((u.heading + 300) / FULL * 2 * Math.PI) * FP * 1.3));
          const turn = right ? 1 : -1;
          if (!room) { order.steer = turn * Math.round(FP * 0.9); order.throttle = Math.round(FP * 0.36); role.stuck = 0; }
          else { order.throttle = -Math.round(FP * 0.55); order.steer = Math.round(clamp(dh * FP / Math.max(1, spec.turnRate), -FP, FP)); role.stuck = Math.min(role.stuck, 3); }
        } else {
          order.steer = clamp(Math.round(dh * FP / Math.max(1, spec.turnRate)), -FP, FP);
          // Turn radius assist: if we need to go back the other way, slow down.
          if (Math.abs(dh) > 700) throttle = Math.round(FP * 0.18);
          order.throttle = throttle;
        }
      } else if (u.speed && Math.abs(u.speed) > 500) {
        // brake by opposing throttle when already on station
        order.throttle = u.speed > 0 ? -Math.round(FP * 0.4) : Math.round(FP * 0.4);
        order.steer = 0;
      }
    } else if (o.canMove) { order.throttle = 0; }

    orders.push(order);
  }

  // --------------------------- drones ---------------------------
  let droneCounter = 0;
  for (const u of units) {
    if (u.kind !== 'drone') continue;
    const order = { id: u.id };
    let role = nav.drones.get(u.id);
    if (!role) { role = { phase: droneCounter++, prevTarget: 0 }; nav.drones.set(u.id, role); }
    // nearest enemy ground threat and nearest enemy generally
    let nearest = null, nd = 1e12;
    for (const c of contacts) {
      const dd = Math.hypot(c.x - u.x, c.y - u.y);
      // Prefer avoiding units that can actually shoot drones.
      const cs = R.units[c.kind];
      const antiAir = cs && ((cs.gun && cs.gun.antiAir) || (cs.secondary && cs.secondary.antiAir));
      let w = antiAir ? 1.0 : 1.3; // non-AA targets are a little less urgent to avoid
      if (c.kind === 'mbt' && !(cs.secondary && cs.secondary.antiAir)) w = 1.5;
      if (dd * w < nd) { nd = dd * w; nearest = c; }
    }
    let gx = u.x, gy = u.y, throttle = 0, wantHeading = u.heading;
    if (!nearest) {
      // Search along the route to the enemy side. Aim midway between the centre and enemy spawn.
      let lead = groundOwn.length ? groundOwn.reduce((a, g) => [a[0] + g.x, a[1] + g.y], [0, 0]).map(v => v / groundOwn.length) : [u.x, u.y];
      // Drone flies toward centre initially, then toward enemy spawn as the advance proceeds.
      const objective = fields[centreIndex] ? fields[centreIndex].ob : null;
      let tx = objective ? objective.x : (W * FP / 2), ty = objective ? objective.y : (H * FP / 2);
      // do not outrun the squad too far before first contact; circle when nearby
      if (tick < 300) { tx = (lead[0] + tx) / 2; ty = (lead[1] + ty) / 2; }
      else if (Math.hypot(u.x - tx, u.y - ty) < 14 * FP) {
        const a = tick * 0.012 + role.phase * Math.PI;
        tx = lead[0] + Math.cos(a) * 16 * FP; ty = lead[1] + Math.sin(a) * 16 * FP;
      }
      gx = tx; gy = ty; throttle = FP;
    } else {
      const dd = Math.hypot(nearest.x - u.x, nearest.y - u.y);
      const R_ORBIT = (nearest.kind === 'scout' || nearest.kind === 'apc') ? 25 : 27;
      const inner = R_ORBIT - 2, outer = R_ORBIT + 4;
      const base = angleOf(u.x - nearest.x, u.y - nearest.y);
      if (dd < inner * FP) {
        // flee radially; add a little tangential swing so we don't oscillate against a wall
        const diffAng = angleDiff(u.heading, base);
        wantHeading = base;
        // If currently moving toward them, reverse turn quickly; throttle strong unless nearly opposite.
        throttle = dd < (inner - 5) * FP ? FP : Math.round(FP * 0.85);
        order.steer = clamp(Math.round(diffAng * FP / Math.max(1, R.units.drone.turnRate)), -FP, FP);
      } else if (dd > outer * FP) {
        // approach to orbit
        const a = angleOf(nearest.x - u.x, nearest.y - u.y);
        wantHeading = a;
        order.steer = clamp(Math.round(angleDiff(u.heading, a) * FP / Math.max(1, R.units.drone.turnRate)), -FP, FP);
        throttle = Math.round(FP * 0.85);
      } else {
        // Orbit tangentially around the target. Alternate direction only if blocked by map edge.
        const sign = role.phase % 2 === 0 ? 1 : -1;
        const tan = (base + sign * 1024) & MASK;
        const radialError = dd / FP - R_ORBIT;
        const a = angleOf(Math.cos(tan / FULL * 2 * Math.PI) - Math.cos(base / FULL * 2 * Math.PI) * radialError * 0.14, Math.sin(tan / FULL * 2 * Math.PI) - Math.sin(base / FULL * 2 * Math.PI) * radialError * 0.14);
        wantHeading = a;
        order.steer = clamp(Math.round(angleDiff(u.heading, a) * FP / Math.max(1, R.units.drone.turnRate)), -FP, FP);
        throttle = Math.round(FP * 0.48);
      }
    }
    if (throttle === 0 && (!nearest)) { /* unreachable, handled above */ }
    if (!nearest) {
      const a = angleOf(gx - u.x, gy - u.y);
      order.steer = clamp(Math.round(angleDiff(u.heading, a) * FP / Math.max(1, R.units.drone.turnRate)), -FP, FP);
      const dist = Math.hypot(gx - u.x, gy - u.y);
      order.throttle = dist > 2 * FP ? throttle : 0;
    } else {
      // For approach, order.throttle was not yet set (we set only steer). Set it.
      if (throttle === 0) throttle = Math.round(FP * 0.85);
      order.throttle = throttle;
    }
    if (o.canMove) orders.push(order);
  }
  return { units: orders };
}
