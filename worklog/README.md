# OpenMW-VR 0.50 → 0.51 merge worklog

Notes from the cherry-pick of official OpenMW `openmw-0.50.0` → `openmw-0.51.0` onto OpenMW-VR, done on **2026-08-18**.

| Item | Value |
|---|---|
| Experiment branch | `experiment/vr-050-to-051` |
| Untouched original | `openmw-vr` at `0f520f65c3` (“Support Wayland”) |
| Method | 291 first-parent commits, `git cherry-pick -m 1` for merges |
| Result | All 291 applied. CMake version is **0.51.0**. HEAD `42f938ee92` |
| Build | Not compiled. Next check is building `openmw_vr`. |

OpenMW 0.51 is not a git ancestor of this branch: cherry-pick replays patches onto the VR tree, it does not fast-forward.

## Documents

- [vr-architecture.md](vr-architecture.md) — how VR is layered, what it changes in the game, and where it still pokes stock OpenMW.
- [jolt-item-physics.md](jolt-item-physics.md) — VR hand / item / shelf Jolt physics: settings, layers, spawn path, frame order, file map, pitfalls.
- [hand-force.md](hand-force.md) — left-grip sphere that shoves dynamic items with the hand.
- [physics-impacts.md](physics-impacts.md) — Lua `onPhysicsCollision`, impact sounds, breakable bottles.
- [sword-slice-furniture.md](sword-slice-furniture.md) — VR sword/axe mesh split, debris, re-slice.
- [merge-conflicts-050-to-051.md](merge-conflicts-050-to-051.md) — every manual conflict stop, what collided, and how it was resolved.

## Policy used during the cherry-pick

- Tests, docs, CI, changelog, and `files/data/l10n/*`: take 0.51 (`--theirs`) when those were the only conflicts.
- Files that VR patches (`## VR_PATCH` / `MWVR::` / `VR::getVR()`): keep VR behaviour, take 0.51 API and warning fixes.
- Do not blindly take 0.51 on stereo, 3D GUI, world aim, Lua UI, camera, or player animation.
- Prefer moving VR hooks into VR-owned files or optional callbacks so the next official merge hits fewer stock files.
