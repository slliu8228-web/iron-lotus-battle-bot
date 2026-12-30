// iron-lotus.js — Original Season 3 ("Combined Arms") tactical controller for battle.training
// Strategy: Precomputed multi-objective BFS flow fields in hello() + zero-friendly-fire tile LOS
// + velocity-leading ballistics + halt-to-fire dispersion control + drone-spotted focus fire.

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;
const ANG_TO_RAD = TWO_PI / FULL;

let rules, map, side, W, H;
let passGrid;          // Uint8Array: 1 if ground-passable
let terrainCost;       // Uint8Array: movement weight for pathing
let objFields = [];    // Int16Array per objective (BFS distance in tiles)
let spawnField = null; // Int16Array to own spawn (for resupply)
let ownSpawn = [0, 0];
let enemySpawn = [0, 0];
let mapCenter = [0, 0];
let objectivesMeta = [];
let centreIdx = -1;
let memory = new Map(); // id -> { id, kind, x, y, vx, vy, hpFrac, lastTick }
let stuckTicks = new Map();
let lastPos = new Map();

function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / TWO_PI) * FULL) & (FULL - 1);
}
function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > 2048 ? d - FULL : d;
}

function tileIdx(tx, ty) { return ty * W + tx; }
function inBounds(tx, ty) { return tx >= 0 && ty >= 0 && tx < W && ty < H; }
function isPassTile(tx, ty) { return inBounds(tx, ty) && passGrid[ty * W + tx] === 1; }

function computeBFS(goalTx, goalTy) {
  const N = W * H;
  const distArr = new Int16Array(N);
  distArr.fill(30000);
  const queue = new Int32Array(N);
  let head = 0, tail = 0;

  // Seed nearest passable tile(s) around goal
  let seeded = false;
  for (let r = 0; r <= 4 && !seeded; r++) {
    for (let dy = -r; dy <= r; dy++) {
      for (let dx = -r; dx <= r; dx++) {
        const nx = goalTx + dx, ny = goalTy + dy;
        if (isPassTile(nx, ny)) {
          const idx = ny * W + nx;
          if (distArr[idx] === 30000) {
            distArr[idx] = 0;
            queue[tail++] = idx;
            seeded = true;
          }
        }
      }
    }
  }

  const dxs = [1, -1, 0, 0];
  const dys = [0, 0, 1, -1];
  while (head < tail) {
    const cur = queue[head++];
    const cx = cur % W;
    const cy = (cur - cx) / W;
    const cd = distArr[cur];
    for (let k = 0; k < 4; k++) {
      const nx = cx + dxs[k], ny = cy + dys[k];
      if (!inBounds(nx, ny)) continue;
      const nidx = ny * W + nx;
      if (passGrid[nidx] === 0) continue;
      const nd = cd + terrainCost[nidx];
      if (nd < distArr[nidx]) {
        distArr[nidx] = nd;
        queue[tail++] = nidx;
      }
    }
  }
  return distArr;
}

// Tile-exact direct-fire check: returns true if a direct shell can reach (tx, ty) without hitting
// buildings (8), ruins (6), >=4 forest tiles (1), or terrain ridges significantly above the sight line.
function hasDirectLine(ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const dTiles = Math.hypot(dx, dy) / FP;
  const steps = Math.max(2, Math.ceil(dTiles * 1.5));
  const atx = clamp(Math.floor(ax / FP), 0, W - 1);
  const aty = clamp(Math.floor(ay / FP), 0, H - 1);
  const btx = clamp(Math.floor(bx / FP), 0, W - 1);
  const bty = clamp(Math.floor(by / FP), 0, H - 1);
  const h0 = (map.heights[aty * W + atx] || 0) + 12;
  const h1 = (map.heights[bty * W + btx] || 0) + 10;

  let forestCount = 0;
  let lastTile = -1;
  for (let i = 1; i < steps; i++) {
    const frac = i / steps;
    const px = ax + dx * frac;
    const py = ay + dy * frac;
    const tx = Math.floor(px / FP);
    const ty = Math.floor(py / FP);
    if (!inBounds(tx, ty)) return false;
    const idx = ty * W + tx;
    if (idx === lastTile) continue;
    lastTile = idx;
    const terr = map.terrain[idx];
    if (terr === 6 || terr === 8) return false; // ruin or building
    if (terr === 1) {
      forestCount++;
      if (forestCount >= (rules.forestStopsShellsAfter || 4)) return false;
    }
    const lineH = h0 + (h1 - h0) * frac;
    if ((map.heights[idx] || 0) > lineH + 14) return false;
  }
  return true;
}

// Prevent Season 3 friendly fire: ensure no alive friendly ground unit is close to the line segment
function clearOfFriendlies(shooter, tx, ty, allUnits) {
  const vx = tx - shooter.x, vy = ty - shooter.y;
  const lenSq = vx * vx + vy * vy;
  if (lenSq < 1) return true;
  const safeR = FP * 1.35;
  const safeRSq = safeR * safeR;
  for (const f of allUnits) {
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const wx = f.x - shooter.x, wy = f.y - shooter.y;
    const proj = (wx * vx + wy * vy) / lenSq;
    if (proj <= 0.02 || proj >= 0.98) continue;
    const cx = shooter.x + vx * proj - f.x;
    const cy = shooter.y + vy * proj - f.y;
    if (cx * cx + cy * cy < safeRSq) return false;
  }
  return true;
}

function leadTarget(shooter, target, spec) {
  const shellSpeed = (spec.gun && spec.gun.shellSpeed) || (FP * 2.5);
  const d = dist(shooter.x, shooter.y, target.x, target.y);
  const tFlight = Math.min(25, d / Math.max(1, shellSpeed));
  const rad = target.heading * ANG_TO_RAD;
  const vx = Math.cos(rad) * target.speed;
  const vy = Math.sin(rad) * target.speed;
  const lx = clamp(Math.round(target.x + vx * tFlight * 0.82), FP, (W - 1) * FP);
  const ly = clamp(Math.round(target.y + vy * tFlight * 0.82), FP, (H - 1) * FP);
  return [lx, ly];
}

// Follow precomputed BFS flow field with corner-safe 8-neighbor lookup
function steerByField(u, field, fallbackGoal) {
  const tx = clamp(Math.floor(u.x / FP), 0, W - 1);
  const ty = clamp(Math.floor(u.y / FP), 0, H - 1);

  if (field) {
    let bestScore = field[ty * W + tx];
    let bestX = null, bestY = null;
    // Look 1 and 2 tiles ahead for smoother, corner-safe waypoints
    for (let r = 1; r <= 2; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (Math.abs(dx) !== r && Math.abs(dy) !== r) continue;
          const nx = tx + dx, ny = ty + dy;
          if (!isPassTile(nx, ny)) continue;
          // Prevent diagonal corner-clipping through buildings/walls
          if (dx !== 0 && dy !== 0) {
            const sx = tx + Math.sign(dx), sy = ty + Math.sign(dy);
            if (!isPassTile(sx, ty) || !isPassTile(tx, sy)) continue;
          }
          if (r === 2) {
            const mx = tx + Math.round(dx / 2), my = ty + Math.round(dy / 2);
            if (!isPassTile(mx, my)) continue;
          }
          const sc = field[ny * W + nx];
          if (sc < bestScore) {
            bestScore = sc;
            bestX = (nx + 0.5) * FP;
            bestY = (ny + 0.5) * FP;
          }
        }
      }
      if (bestX !== null) break;
    }
    if (bestX !== null) return angleTo(u.x, u.y, bestX, bestY);
  }
  return angleTo(u.x, u.y, fallbackGoal[0], fallbackGoal[1]);
}

function applyDrive(order, u, spec, wantAngle, fullSpeed, allUnits) {
  // Subtle separation from nearby friendly ground units to avoid spawn/bridge deadlocks
  let repX = 0, repY = 0;
  for (const f of allUnits) {
    if (!f.alive || f.id === u.id || f.kind === "drone") continue;
    const dx = u.x - f.x, dy = u.y - f.y;
    const d = Math.hypot(dx, dy);
    if (d > 1 && d < FP * 2.1) {
      const push = (FP * 2.1 - d) / (FP * 2.1);
      repX += (dx / d) * push;
      repY += (dy / d) * push;
    }
  }
  if (repX !== 0 || repY !== 0) {
    const wx = Math.cos(wantAngle * ANG_TO_RAD) + repX * 0.75;
    const wy = Math.sin(wantAngle * ANG_TO_RAD) + repY * 0.75;
    wantAngle = angleTo(0, 0, wx * 1000, wy * 1000);
  }

  // Unstick recovery if blocked or not moving
  const st = stuckTicks.get(u.id) || 0;
  if (u.blocked || st >= 8) {
    order.throttle = -Math.round(FP * 0.7);
    order.steer = ((u.id % 2 === 0) ? 1 : -1) * FP;
    return;
  }

  const diff = angDiff(u.heading, wantAngle);
  const tr = Math.max(1, spec.turnRate || 64);
  order.steer = clamp(Math.round((diff / tr) * FP), -FP, FP);
  if (Math.abs(diff) > 1024) {
    order.throttle = 0;
  } else if (Math.abs(diff) > 450) {
    order.throttle = Math.round(FP * 0.35);
  } else {
    order.throttle = fullSpeed ? FP : Math.round(FP * 0.75);
  }
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // Season 3 Combined Arms: MBT + APC + APC + Drone (4+3+3+2 = 12 pts)
    // Double APC = 2x capture weight + anti-air + tough front; MBT = 45 dmg anchor; Drone = 36-tile flying vision
    const preferred = [
      ["mbt", "apc", "apc", "drone"],
      ["mbt", "mbt", "drone", "scout"],
      ["mbt", "mbt", "scout", "scout"],
    ];
    for (const pick of preferred) {
      if (pick.length < d.min || pick.length > d.max) continue;
      if (!pick.every(k => d.roster.includes(k))) continue;
      const cost = pick.reduce((sum, k) => sum + (d.costs[k] ?? 99), 0);
      if (cost <= d.budget) return pick;
    }
    return undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    W = map.width;
    H = map.height;
    memory.clear();
    stuckTicks.clear();
    lastPos.clear();

    const N = W * H;
    passGrid = new Uint8Array(N);
    terrainCost = new Uint8Array(N);
    for (let i = 0; i < N; i++) {
      const sp = rules.terrainSpeed[map.terrain[i]] ?? 0;
      if (sp > 0) {
        passGrid[i] = 1;
        // Prefer roads (cost 1) and plains (cost 2) over forest/ford (cost 3)
        terrainCost[i] = sp >= 1.4 ? 1 : sp >= 0.9 ? 2 : 3;
      } else {
        passGrid[i] = 0;
        terrainCost[i] = 255;
      }
    }

    ownSpawn = [map.spawns[side][0] * FP + FP / 2, map.spawns[side][1] * FP + FP / 2];
    enemySpawn = [map.spawns[1 - side][0] * FP + FP / 2, map.spawns[1 - side][1] * FP + FP / 2];
    mapCenter = [Math.floor(W / 2) * FP + FP / 2, Math.floor(H / 2) * FP + FP / 2];

    spawnField = computeBFS(map.spawns[side][0], map.spawns[side][1]);
    objectivesMeta = (h.objectives || []).map(o => ({ x: o.x, y: o.y, weight: o.weight, radius: o.radius }));
    objFields = objectivesMeta.map(o => computeBFS(clamp(Math.floor(o.x / FP), 0, W - 1), clamp(Math.floor(o.y / FP), 0, H - 1)));

    // Identify center objective (closest to map center)
    centreIdx = -1;
    let bestC = Infinity;
    for (let i = 0; i < objectivesMeta.length; i++) {
      const d = dist(objectivesMeta[i].x, objectivesMeta[i].y, mapCenter[0], mapCenter[1]);
      if (d < bestC && d < FP * 14) { bestC = d; centreIdx = i; }
    }
  },

  tick(o) {
    const tick = o.tick;
    const centreOpenTick = (rules.hill && rules.hill.centreOpensAt) || (rules.urban && rules.urban.centreOpensAt) || 500;
    const isS3 = rules.season === "s3";

    // Update contact memory
    for (const c of o.contacts) {
      const rad = c.heading * ANG_TO_RAD;
      memory.set(c.id, {
        id: c.id,
        kind: c.kind,
        x: c.x,
        y: c.y,
        heading: c.heading,
        speed: c.speed,
        vx: Math.cos(rad) * c.speed,
        vy: Math.sin(rad) * c.speed,
        hpFrac: c.hpFrac,
        lastTick: tick,
        live: true,
      });
    }
    for (const [id, m] of memory.entries()) {
      if (m.lastTick !== tick) m.live = false;
      if (tick - m.lastTick > 180) memory.delete(id);
    }

    // Track stuck counters
    for (const u of o.units) {
      if (!u.alive || u.kind === "drone") continue;
      const lp = lastPos.get(u.id);
      if (lp && o.canMove) {
        const moved = dist(u.x, u.y, lp[0], lp[1]);
        if (moved < FP * 0.015 && u.blocked) {
          stuckTicks.set(u.id, (stuckTicks.get(u.id) || 0) + 1);
        } else {
          stuckTicks.set(u.id, 0);
        }
      }
      lastPos.set(u.id, [u.x, u.y]);
    }

    // Rank objectives for ground units
    const objs = o.objectives || [];
    const activeObjs = [];
    for (let i = 0; i < objs.length; i++) {
      const ob = objs[i];
      // Before centre unlocks in S3, prioritize flanks unless within 120 ticks of unlock
      const lockedCentre = isS3 && i === centreIdx && tick < centreOpenTick - 140;
      const needsCap = !(ob.owner === side && ob.state === "held");
      const priority = (ob.weight || 1) * (needsCap ? 2.4 : 0.75) * (lockedCentre ? 0.35 : 1.0);
      activeObjs.push({ idx: i, ob, priority });
    }
    activeObjs.sort((a, b) => b.priority - a.priority);

    // Assign ground units to objectives (split APCs across top 2 objectives when >1 exist)
    const groundUnits = o.units.filter(u => u.alive && u.kind !== "drone");
    const orders = [];

    for (let ui = 0; ui < o.units.length; ui++) {
      const u = o.units[ui];
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      // 1. Incoming artillery dodge (highest movement priority for ground units)
      let dodgeGoal = null;
      if (u.kind !== "drone" && o.incoming && o.incoming.length > 0) {
        for (const inc of o.incoming) {
          const dInc = dist(u.x, u.y, inc.x, inc.y);
          if (dInc < FP * 4.5) {
            const away = angleTo(inc.x, inc.y, u.x, u.y);
            dodgeGoal = [
              clamp(u.x + Math.cos(away * ANG_TO_RAD) * FP * 8, FP, (W - 1) * FP),
              clamp(u.y + Math.sin(away * ANG_TO_RAD) * FP * 8, FP, (H - 1) * FP),
            ];
            break;
          }
        }
      }

      // 2. DRONE BEHAVIOR: fast high-vision scout orbiting ahead of squad, dodging AA threats
      if (u.kind === "drone") {
        if (o.canMove) {
          // Find nearest AA threat (scout, apc, missile)
          let threat = null, threatD = Infinity;
          for (const c of o.contacts) {
            if (c.kind === "scout" || c.kind === "apc" || c.kind === "missile") {
              const d = dist(u.x, u.y, c.x, c.y);
              if (d < threatD) { threatD = d; threat = c; }
            }
          }
          let dGoal;
          if (threat && threatD < FP * 17) {
            // Kite away while staying inside 34-tile sensor range
            const away = angleTo(threat.x, threat.y, u.x, u.y);
            dGoal = [
              clamp(u.x + Math.cos(away * ANG_TO_RAD) * FP * 10, FP * 4, (W - 4) * FP),
              clamp(u.y + Math.sin(away * ANG_TO_RAD) * FP * 10, FP * 4, (H - 4) * FP),
            ];
          } else {
            // Orbit around center/primary objective toward enemy half
            const anchor = activeObjs.length > 0 ? [activeObjs[0].ob.x, activeObjs[0].ob.y] : mapCenter;
            const orbitAng = ((tick * 12) & (FULL - 1)) * ANG_TO_RAD;
            dGoal = [
              clamp(anchor[0] + Math.cos(orbitAng) * FP * 12, FP * 6, (W - 6) * FP),
              clamp(anchor[1] + Math.sin(orbitAng) * FP * 12, FP * 6, (H - 6) * FP),
            ];
          }
          const want = angleTo(u.x, u.y, dGoal[0], dGoal[1]);
          const diff = angDiff(u.heading, want);
          order.steer = clamp(Math.round((diff / Math.max(1, spec.turnRate)) * FP), -FP, FP);
          order.throttle = Math.abs(diff) > 1024 ? Math.round(FP * 0.3) : FP;
        }
        orders.push(order);
        continue;
      }

      // 3. TARGET SELECTION for armed ground units
      const gun = spec.gun || { mode: "none" };
      const canHitAir = !!(gun.antiAir);
      let bestTarget = null, bestScore = -1e9, bestDist = Infinity;

      for (const c of o.contacts) {
        if (c.kind === "drone" && !canHitAir) continue;
        const d = dist(u.x, u.y, c.x, c.y);
        if (gun.mode === "direct" && d > gun.maxRange * 1.25) continue;
        const los = gun.mode === "direct" ? hasDirectLine(u.x, u.y, c.x, c.y) : true;
        // Focus fire: strongly reward low-HP targets, enemy APCs/MBTs, and clear LOS
        let sc = 1000 - (d / FP) * 14;
        sc += (65536 - c.hpFrac) / 220; // finish wounded enemies!
        if (c.kind === "drone" && canHitAir) sc += 220;
        if (c.kind === "apc" || c.kind === "missile" || c.kind === "artillery") sc += 120;
        if (c.kind === "mbt") sc += 90;
        if (!los) sc -= 600;
        if (sc > bestScore) { bestScore = sc; bestTarget = c; bestDist = d; }
      }

      // Fallback to remembered contact for pre-aiming turret
      let aimMemory = null;
      if (!bestTarget) {
        let bestMemD = Infinity;
        for (const m of memory.values()) {
          if (m.kind === "drone" && !canHitAir) continue;
          const d = dist(u.x, u.y, m.x, m.y);
          if (d < bestMemD) { bestMemD = d; aimMemory = m; }
        }
      }

      // 4. OBJECTIVE ASSIGNMENT & MOVEMENT
      const hasAmmo = u.ammo === -1 || u.ammo > 0;
      let targetObjIdx = activeObjs.length > 0 ? activeObjs[0].idx : -1;
      if (activeObjs.length >= 2) {
        // Split units smartly: 1st APC takes top obj, 2nd APC/scout takes 2nd obj if not held
        const gRank = groundUnits.findIndex(g => g.id === u.id);
        if (gRank === 1 && activeObjs[1].priority > 1.2) {
          targetObjIdx = activeObjs[1].idx;
        }
      }

      let wantToHoldAndShoot = false;
      if (bestTarget && gun.mode === "direct" && hasAmmo) {
        const effRange = gun.maxRange;
        const los = hasDirectLine(u.x, u.y, bestTarget.x, bestTarget.y);
        const clearFF = clearOfFriendlies(u, bestTarget.x, bestTarget.y, o.units);
        // Halt to fire with 0° dispersion when MBT/APC has a clean shot in range
        if (los && clearFF && bestDist <= effRange * 0.94 && u.reload <= 8) {
          wantToHoldAndShoot = true;
        }
      }

      if (o.canMove) {
        if (dodgeGoal) {
          const want = angleTo(u.x, u.y, dodgeGoal[0], dodgeGoal[1]);
          applyDrive(order, u, spec, want, true, o.units);
        } else if (!hasAmmo && u.kind === "mbt") {
          // Resupply MBT at spawn when empty
          const want = steerByField(u, spawnField, ownSpawn);
          applyDrive(order, u, spec, want, true, o.units);
        } else if (wantToHoldAndShoot) {
          // Stop & angle hull front armor toward target!
          order.throttle = 0;
          const faceDiff = angDiff(u.heading, angleTo(u.x, u.y, bestTarget.x, bestTarget.y));
          if (Math.abs(faceDiff) > 256) {
            order.steer = clamp(Math.round((faceDiff / Math.max(1, spec.turnRate)) * FP), -FP, FP);
          }
        } else if (targetObjIdx >= 0) {
          const ob = objs[targetObjIdx];
          const dObj = dist(u.x, u.y, ob.x, ob.y);
          if (dObj < (ob.radius || FP * 3) * 0.65) {
            // Inside objective: hold position and face nearest threat or enemy spawn
            order.throttle = 0;
            const facePt = bestTarget || aimMemory || { x: enemySpawn[0], y: enemySpawn[1] };
            const faceDiff = angDiff(u.heading, angleTo(u.x, u.y, facePt.x, facePt.y));
            if (Math.abs(faceDiff) > 200) {
              order.steer = clamp(Math.round((faceDiff / Math.max(1, spec.turnRate)) * FP), -FP, FP);
            }
          } else {
            const want = steerByField(u, objFields[targetObjIdx], [ob.x, ob.y]);
            applyDrive(order, u, spec, want, true, o.units);
          }
        } else {
          const want = angleTo(u.x, u.y, mapCenter[0], mapCenter[1]);
          applyDrive(order, u, spec, want, true, o.units);
        }
      }

      // 5. WEAPONS & AIMING
      if (gun.mode === "direct" && hasAmmo) {
        if (bestTarget) {
          const lead = leadTarget(u, bestTarget, spec);
          order.aimAt = lead;
          const leadDist = dist(u.x, u.y, lead[0], lead[1]);
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lead[0], lead[1]))) <= (gun.aimTolerance || 64);
          if (
            u.reload === 0 &&
            aimed &&
            leadDist <= gun.maxRange &&
            hasDirectLine(u.x, u.y, lead[0], lead[1]) &&
            clearOfFriendlies(u, lead[0], lead[1], o.units)
          ) {
            order.fire = true;
          }
        } else if (aimMemory) {
          order.aimAt = [Math.round(aimMemory.x), Math.round(aimMemory.y)];
        } else {
          order.aimAt = [Math.round(enemySpawn[0]), Math.round(enemySpawn[1])];
        }
      } else if (gun.mode === "indirect" && bestTarget && hasAmmo) {
        const d = dist(u.x, u.y, bestTarget.x, bestTarget.y);
        if (u.reload === 0 && d >= gun.minRange && d <= gun.maxRange) {
          order.fire = [Math.round(bestTarget.x), Math.round(bestTarget.y)];
        }
      }

      orders.push(order);
    }

    return { units: orders };
  },
};
