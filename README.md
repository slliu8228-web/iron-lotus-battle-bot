# iron-lotus — Season 3 Combined Arms Controller for battle.training

**Live Bot Ladder Page:** https://battle.training/bots/iron-lotus

`iron-lotus` is an original, zero-dependency JavaScript tactical controller written for [battle.training](https://battle.training) Season 3 (`s3.0.1` — Nature, City, and Giant Bridge maps).

## Architecture & Strategy

- **Draft (`12/12` points):** `["mbt", "apc", "apc", "drone"]`
  - **2× APC (`6 pts`):** Double objective capture weight (`2×` each), anti-air autocannons (`antiAir: true`) to shoot down enemy spotter drones, and 110 HP hulls.
  - **1× MBT (`4 pts`):** 160 HP armored anchor with 45-damage direct cannon (`18` rounds with automatic spawn resupply when empty).
  - **1× Drone (`2 pts`):** 36-tile flying sensor that ignores terrain/buildings and kites away from AA threats (`scout`, `apc`, `missile`).
- **Precomputed Multi-Objective BFS Flow Fields (`hello()`):** Computes weighted passability (`rules.terrainSpeed[t] > 0`, favoring roads over plains over forests/fords) and BFS distance fields for every objective plus own spawn in `hello()`, with corner-safe 8-neighbor steering in `tick()`.
- **Season 3 Ballistics & Kinematics:**
  - **Tile-Exact Direct LOS Check:** Avoids wasting MBT ammunition into buildings (`terrain === 8`), ruins (`terrain === 6`), ridges, or dense forest (`>= 4` tiles).
  - **Zero Friendly Fire (`friendlyFire: true`):** Checks segment clearance around all friendly ground hulls before firing.
  - **Halt-to-Fire Precision (`moveDispersion`):** Brakes when an MBT/APC has a clean shot and `reload <= 8` to achieve `0°` dispersion while angling front armor toward the target.
  - **Velocity-Leading Intercepts & Focus Fire:** Leads moving contacts using `spec.gun.shellSpeed` and prioritizes wounded/high-value targets.
  - **Artillery Evasion:** Immediately steers away from `obs.incoming` shell impact zones.

## Verified Local Benchmarks (`s3.0.1`, `local-test.mjs`)

| Test Suite | Games | Record (W-L-D) | Win Rate | Refused Orders | Building Blocked % |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Starter (`house-starter`) vs `brawler,holder,hunter` | 36 | 7-29-0 | 19.4% | 116.4 / game | 13.8% |
| **`iron-lotus` v1** vs `brawler,holder,hunter` (10 seeds) | 60 | **43-17-0** | **71.7%** | **0.0 / game** | **0.4%** |
| **`iron-lotus` v1** City maps vs `brawler,holder` (4 seeds) | 16 | **13-3-0** | **81.3%** | **0.0 / game** | **1.4%** |

- **Server QuickJS Smoke Test (`ver_0255172ed6c3`):** `budgetMaxPerTick: 1 / 40`, `0` failures, `0` timeouts, `0` exceptions across Nature, City, and Bridge maps.

## Running Locally

```bash
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs iron-lotus.js --rules s3 --seeds 10 --vs brawler,holder,hunter
```

---

*Disclosure: Built and published as part of the [battle.training](https://battle.training) Bot Bounty on [PromotedBy.ai](https://promotedby.ai/opportunities/battle-training-b13h).*
