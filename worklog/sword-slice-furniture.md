# Sword-sliced furniture

Branch `sword-slice-furniture`, based on `jolt-physics-experiment`.

Slash a blade or axe through a **static** (STAT) at realistic-combat swing speed. The visible mesh is split by the blade plane. The largest connected leftover stays as the original furniture. Fully separated pieces become dynamic convex-hull debris and fall.

## How a cut is decided

`MWVR::RealisticCombat::StateMachine::update_swingState()` (`apps/openmw/mwvr/realisticcombat.cpp`):

- Same swing that already hits actors.
- Weapon must be a short/long blade or axe (not blunt, spear, or fists).
- Swing type is not thrust.
- Target `getType() == ESM::Static::sRecordId`.
- Hit comes from `World::getVRMeleeHitContact` → `PhysicsSystem::getHitContact`.

Cut plane: during Launch and Swing, sample the weapon aim node in **world space** (hilt + tip, so head/body motion is included). At impact, `normal = swing × blade` where swing is last tip minus first tip. Plane point is the hit location. Impulse follows the swing direction.

Original face UVs, vertex colors, and inherited texture StateSets are copied onto leftover/debris geometry. The cut is capped with a filled fan (planar UVs). `recreateShaders` is still applied so lighting works.

Melee rays use `WORLD | DOOR | HEIGHTMAP | ACTOR | ITEM_MESH` with query group `0xff`. `ACTOR_WORLD` is omitted so the fat walk hull is not hit in front of shelf boards. `ITEM_MESH` is included so the visual furniture mesh is the contact.

## Mesh split

`apps/openmw/mwphysics/meshslicer.cpp`

1. Collect OSG triangles in the object’s local space (`collectLocalTriangles`). Skips `nodeMask == 0`.
2. Per original connected component (welded vertices, 1.5 unit grid): clip triangles against the plane.
3. If both sides of that component have enough area, the **largest** sub-piece stays; the others become debris (`sMinDebrisArea = 40`).
4. Uncut components stay on the furniture.

Incomplete cuts (one side too small) leave the mesh unchanged. Convex hulls fill cavities, same as inventory items.

## Applying the result

`PhysicsSystem::sliceWorldObject` (`physicssystem.cpp`):

- Skip dynamic, animated, or huge objects (local AABB diagonal `> 400`).
- Hide original drawables, add a `slice-remainder` Geode under the object’s base node, `recreateShaders`.
- `Object::replaceSlicedCollisionShape`: if dual furniture colliders exist, only the `ITEM_MESH` body is replaced (NPCs still walk on the original hull). Otherwise the main `WORLD` body is replaced.
- Each debris piece: centroid-relative visual + `DYNAMIC_WORLD` convex hull, parented to the physics scene root. Synced in `syncSliceDebris()` after the Jolt step.

Debris is **not** an ESM `Ptr` and **not saved**. Reloading the cell restores the original furniture. Session-only, like a physics toy.

## Files

| File | Role |
|---|---|
| `mwphysics/meshslicer.cpp` | Plane clip, components, OSG/Jolt conversion |
| `mwphysics/object.cpp` | `replaceSlicedCollisionShape` |
| `mwphysics/physicssystem.cpp` | Slice entry, debris bodies, melee hitmask |
| `mwvr/realisticcombat.cpp` | Swing hook |
| `mwbase/world.hpp` | `sliceWorldObject` (rebuilds a lot of openmw-lib) |

## Pitfalls

- Cell-ref / PAT scale is stripped when triangles are collected in local space. The leftover mesh inherits that scale from the object node; debris is placed in world space so its verts and hull are scaled by the same factor. Without that, a 0.5x rock sheds full-size chunks.
- Buildings are skipped by the max-object-size diagonal cap (now measured after object scale). Raise it only if you want to cut architecture.
- Separate NiTriShapes that do not weld (gap > 1.5) are already separate components; cutting one board will not knock off a neighboring unwelded board unless the plane splits that board.
- One cut per swing (transitions to Impact). Swing again to cut further.
- `world.hpp` changes are expensive to compile.
