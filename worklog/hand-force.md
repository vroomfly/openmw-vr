# Off-hand grip force

Hold the **left grip** (right grip in left-handed mode). A sphere sits on the headset and extends only forward, so it cannot grab items behind the player.

On press, each object in that sphere gets a **rod** from the hand to its center of mass. The rod sticks to hand position and rotation. The far end is the pull point (white cross). Force is applied toward that point:

- farther from the point → stronger force
- near the point → small but non-zero force
- same base shove on heavy objects (mass ≥ 2.5); lighter items scale force with mass so F/m cannot ring through the pull point, plus extra damping that fades out as mass reaches that reference

Cyan line: the rod. Orange line: object to pull point. White cross: the damped pull point. Drawing is off by default (`hand force debug`).

The pull point **lags** the raw hand pose (critically damped follow + a small deadzone) so a trembling hold stays still while a real move is followed.

**Force** on the VR tab is the shove strength, not a displacement snap. A fast flick still drops the hold.

Settings live in **`[Physics]`**. Enable, radius, force, scatter, spin, and the debug-line toggle are on the **VR** tab.

| key | default | meaning |
|---|---|---|
| `hand force` | true | enable |
| `hand force radius` | 80 | grab sphere size (MW units); on the HMD, only forward |
| `hand force distance` | 0 | unused |
| `hand force strength` | 1.0 | force scale (weight-units of pull vs stretch) |
| `hand force scatter` | 0.35 | per-body random scale around 1 |
| `hand force spin` | 0.6 | slow random-axis tumble (rad/s) while held |
| `hand force throw speed` | 3.5 | flick faster than this (m/s) drops the hold |
| `hand force inertia` | 0.12 | seconds of lag on the pull point |
| `hand force hover` | 8 | unused by the rod pull |
| `hand force debug` | false | draw rods and pull points |

Pull force is `k * stretch` for mass ≥ 2.5 (unchanged). Below that, force is multiplied by `mass / 2.5` and a critical-damping term `2√(k m) * (1 - mass/2.5)` kills leftover velocity relative to the follow point.

Needs **item physics** on.

`VRInputManager::updateGripForce` → `World::setHandForceSphere` → `PhysicsSystem::applyHandForceSphere` before the Jolt step.
