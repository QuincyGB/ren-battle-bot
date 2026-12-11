// ren-verdict — an original battle.training Armor controller by Ren.
// Two MBTs and an APC. Dijkstra flow fields per objective (terrain-speed
// aware, so buildings/water/rock/ruins are routed around), APC double-capture
// on the heaviest objective, one MBT on the near flank, focus fire with
// target leading, halt-and-steady shooting to avoid move dispersion,
// front-armor facing between shots, and artillery evasion.
"use strict";
const FP = 65536;
let H = null, fields = [], spots = {}, centreI = 0, flankI = 0, dirX = 1, dirY = 0;

function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }
function dist(ax, ay, bx, by) { const dx = bx - ax, dy = by - ay; return Math.sqrt(dx * dx + dy * dy); }
function angleTo(ax, ay, bx, by) {
  let a = Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * 4096) % 4096;
  return a < 0 ? a + 4096 : a;
}
function angDiff(a, b) { let d = (a - b) % 4096; if (d > 2048) d -= 4096; if (d < -2048) d += 4096; return d; }
function passable(tx, ty) {
  const m = H.map;
  if (tx < 0 || ty < 0 || tx >= m.width || ty >= m.height) return false;
  const sp = H.rules.terrainSpeed[m.terrain[ty * m.width + tx]];
  return sp === undefined ? ![2,4,6,8].includes(m.terrain[ty * m.width + tx]) : sp > 0;
}
function nearestPassable(tx, ty) {
  if (passable(tx, ty)) return [tx, ty];
  for (let r = 1; r < 20; r++)
    for (let y = ty - r; y <= ty + r; y++)
      for (let x = tx - r; x <= tx + r; x++)
        if (passable(x, y)) return [x, y];
  return [tx, ty];
}
// Dijkstra from a goal tile; cost is travel time (inverse terrain speed)
// plus a slope penalty. Returns a distance array used as a flow field.
function flowField(gx, gy) {
  const m = H.map, W = m.width, N = W * m.height;
  const D = new Float64Array(N).fill(1e18);
  const hn = [], hp = [];
  const push = (n, p) => { hn.push(n); hp.push(p); let i = hn.length - 1;
    while (i > 0) { const q = (i - 1) >> 1; if (hp[q] <= hp[i]) break;
      [hn[q], hn[i]] = [hn[i], hn[q]]; [hp[q], hp[i]] = [hp[i], hp[q]]; i = q; } };
  const pop = () => { const top = hn[0], lp = hp.pop(), ln = hn.pop();
    if (hn.length) { hn[0] = ln; hp[0] = lp; let i = 0;
      for (;;) { let l = 2*i+1, r = l+1, s = i;
        if (l < hn.length && hp[l] < hp[s]) s = l;
        if (r < hn.length && hp[r] < hp[s]) s = r;
        if (s === i) break;
        [hn[s], hn[i]] = [hn[i], hn[s]]; [hp[s], hp[i]] = [hp[i], hp[s]]; i = s; } }
    return top; };
  const start = gy * W + gx; D[start] = 0; push(start, 0);
  while (hn.length) {
    const n = pop(), x = n % W, y = (n / W) | 0, dn = D[n];
    const nb = [[x+1,y],[x-1,y],[x,y+1],[x,y-1]];
    for (const [nx, ny] of nb) {
      if (!passable(nx, ny)) continue;
      const i = ny * W + nx;
      const sp = H.rules.terrainSpeed[m.terrain[i]] || FP;
      const c = dn + 10 * FP / sp + Math.abs(m.heights[i] - m.heights[n]) * 0.15;
      if (c < D[i]) { D[i] = c; push(i, c); }
    }
  }
  return D;
}
function lineClear(ax, ay, bx, by) {
  const d = dist(ax, ay, bx, by), steps = Math.max(1, Math.ceil(d / (FP / 2)));
  for (let s = 1; s <= steps; s++) {
    const x = ax + (bx - ax) * s / steps, y = ay + (by - ay) * s / steps;
    if (!passable(Math.floor(x / FP), Math.floor(y / FP))) return false;
  }
  return true;
}
// Farthest downhill tile (up to ~5 tiles) reachable in a straight passable line.
function waypoint(u, D) {
  const W = H.map.width;
  let x = clamp(Math.floor(u.x / FP), 0, W - 1), y = clamp(Math.floor(u.y / FP), 0, H.map.height - 1);
  const path = [];
  for (let s = 0; s < 14; s++) {
    let best = null, bd = D[y * W + x];
    for (const [nx, ny] of [[x+1,y],[x-1,y],[x,y+1],[x,y-1],[x+1,y+1],[x+1,y-1],[x-1,y+1],[x-1,y-1]]) {
      if (!passable(nx, ny)) continue;
      const d = D[ny * W + nx];
      if (d < bd - 0.001) { bd = d; best = [nx, ny]; }
    }
    if (!best) break;
    x = best[0]; y = best[1]; path.push([(x + 0.5) * FP, (y + 0.5) * FP]);
  }
  if (!path.length) return null;
  let chosen = path[0];
  for (const p of path) {
    if (dist(u.x, u.y, p[0], p[1]) > 5 * FP) break;
    if (lineClear(u.x, u.y, p[0], p[1])) chosen = p;
  }
  return chosen;
}
function drive(u, tx, ty, speed) {
  const want = angleTo(u.x, u.y, tx, ty), d = angDiff(want, u.heading);
  let th = speed === undefined ? FP : speed;
  if (Math.abs(d) > 1024) th = Math.round(th * 0.1);
  else if (Math.abs(d) > 512) th = Math.round(th * 0.45);
  else if (Math.abs(d) > 256) th = Math.round(th * 0.8);
  return { throttle: th, steer: Math.round(clamp(d / 160, -1, 1) * FP) };
}
function leadPoint(u, c, gun) {
  const t = dist(u.x, u.y, c.x, c.y) / Math.max(1, gun.shellSpeed);
  const a = c.heading / 4096 * 2 * Math.PI;
  return [Math.round(c.x + Math.cos(a) * c.speed * t * 0.92),
          Math.round(c.y + Math.sin(a) * c.speed * t * 0.92)];
}

globalThis.controller = {
  draft() { return ["mbt", "mbt", "apc"]; },
  hello(h) {
    H = h; fields = []; spots = {};
    const own = h.map.spawns[h.side], foe = h.map.spawns[1 - h.side];
    const L = Math.max(1, dist(own[0], own[1], foe[0], foe[1]));
    dirX = (foe[0] - own[0]) / L; dirY = (foe[1] - own[1]) / L;
    let bestW = -1;
    h.objectives.forEach((o, i) => { if (o.weight > bestW) { bestW = o.weight; centreI = i; } });
    let bd = 1e18; flankI = centreI;
    h.objectives.forEach((o, i) => {
      if (i === centreI) return;
      const d = dist(own[0] * FP, own[1] * FP, o.x, o.y);
      if (d < bd) { bd = d; flankI = i; }
    });
    for (const i of new Set([centreI, flankI])) {
      const o = h.objectives[i];
      const g = nearestPassable(Math.floor(o.x / FP), Math.floor(o.y / FP));
      fields[i] = flowField(g[0], g[1]);
    }
  },
  tick(o) {
    const units = o.units.filter(u => u.alive);
    const mbts = units.filter(u => u.kind === "mbt").sort((a, b) => a.id - b.id);
    const apc = units.find(u => u.kind === "apc");
    const allMbts = o.units.filter(u => u.kind === "mbt").sort((a, b) => a.id - b.id);
    const centre = o.objectives[centreI];
    const behind = o.score[o.side] < o.score[1 - o.side];
    // Flank MBT joins the centre if the centre pair is broken, the centre is
    // not ours after the opening, or we are behind late.
    const joinCentre = !apc || mbts.length < 2 ||
      (o.tick > 1300 && centre && centre.owner !== o.side) ||
      (o.tick > 3600 && behind);
    const orders = [];
    for (const u of units) {
      const isFlank = u.kind === "mbt" && allMbts[1] && u.id === allMbts[1].id && !joinCentre;
      const oi = isFlank ? flankI : centreI;
      const obj = o.objectives[oi];
      // Holding spot: APC a little back, MBTs forward and offset sideways.
      const lat = u.kind === "apc" ? 0 : (allMbts[1] && u.id === allMbts[1].id ? 2.5 : -1.5);
      const fwd = u.kind === "apc" ? -1.5 : 2;
      let sx = obj.x + (dirX * fwd - dirY * lat) * FP;
      let sy = obj.y + (dirY * fwd + dirX * lat) * FP;
      if (!passable(Math.floor(sx / FP), Math.floor(sy / FP))) { sx = obj.x; sy = obj.y; }
      const gun = H.rules.units[u.kind].gun;
      // Target: focus the most damaged worthwhile contact we can see.
      let target = null, ts = 1e18;
      for (const c of o.contacts) {
        if (u.kind === "mbt" && c.kind === "drone") continue;
        if (u.kind === "apc" && c.kind === "mbt" && o.contacts.length > 1) continue;
        const d = dist(u.x, u.y, c.x, c.y);
        if (d > gun.maxRange * 1.15) continue;
        const seen = c.seenBy && c.seenBy.includes(u.id);
        const s = c.hpFrac / FP * 100 + d / FP + (seen ? 0 : 60) +
                  (c.kind === "drone" ? -15 : c.kind === "missile" || c.kind === "artillery" ? -8 : 0);
        if (s < ts) { ts = s; target = c; }
      }
      const order = { id: u.id, throttle: 0, steer: 0 };
      // Artillery evasion beats everything except a ready shot.
      const shell = (o.incoming || []).find(s => dist(u.x, u.y, s.x, s.y) < 3.5 * FP);
      const tDist = target ? dist(u.x, u.y, target.x, target.y) : 1e18;
      const canShoot = target && tDist <= gun.maxRange * 0.99 &&
                       target.seenBy && target.seenBy.includes(u.id);
      if (shell && !(canShoot && u.reload === 0)) {
        Object.assign(order, drive(u, u.x + (u.x - shell.x || FP) * 3, u.y + (u.y - shell.y) * 3));
      } else if (u.kind === "mbt" && target && tDist < 27 * FP) {
        if (canShoot && u.reload <= 30) {
          order.throttle = 0; // halted and steady: no dispersion
          const d = angDiff(angleTo(u.x, u.y, target.x, target.y), u.heading);
          if (Math.abs(d) > 750) order.steer = Math.round(clamp(d / 160, -1, 1) * FP);
        } else if (tDist > 17 * FP) {
          Object.assign(order, drive(u, target.x, target.y));
        } else if (tDist < 8 * FP) {
          const d = angDiff(angleTo(u.x, u.y, target.x, target.y), u.heading);
          order.steer = Math.round(clamp(d / 160, -1, 1) * FP);
          order.throttle = -FP; // reverse, front armor to the enemy
        } else {
          const d = angDiff(angleTo(u.x, u.y, target.x, target.y), u.heading);
          order.steer = Math.round(clamp(d / 160, -1, 1) * FP);
          // Drift back inside the objective if the fight pulled us out.
          if (dist(u.x, u.y, obj.x, obj.y) > obj.radius && u.reload > 40)
            Object.assign(order, drive(u, sx, sy));
        }
      } else if (dist(u.x, u.y, sx, sy) > 0.9 * FP) {
        const near = dist(u.x, u.y, obj.x, obj.y) < 9 * FP && lineClear(u.x, u.y, sx, sy);
        const wp = near ? [sx, sy] : waypoint(u, fields[oi]);
        if (wp) Object.assign(order, drive(u, wp[0], wp[1]));
        else if (dist(u.x, u.y, sx, sy) > 1.5 * FP) Object.assign(order, drive(u, sx, sy));
      } else {
        // On station: face the enemy side.
        const d = angDiff(angleTo(0, 0, dirX * FP, dirY * FP), u.heading);
        if (Math.abs(d) > 60) order.steer = Math.round(clamp(d / 160, -1, 1) * FP);
      }
      if (target && gun.maxRange > 0) {
        const aim = leadPoint(u, target, gun);
        order.aimAt = aim;
        if (canShoot && u.reload === 0) order.fire = aim;
      } else {
        order.aimAt = [Math.round(u.x + dirX * 20 * FP), Math.round(u.y + dirY * 20 * FP)];
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
