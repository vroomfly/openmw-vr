# Sword-sliced furniture

Branch `sword-slice-furniture`, based on `jolt-physics-experiment`.

Slash a blade or axe through a **static** (STAT) at realistic-combat swing speed. The visible mesh is split by the blade plane. If the object is planted in terrain (trees), the piece with more ground contact stays as the stump; the rest becomes debris. Otherwise the largest leftover stays. Fully separated pieces become dynamic convex-hull debris and fall. Debris can be sliced again.

## How a cut is decided

`MWVR::RealisticCombat::StateMachine::update_swingState()` (`apps/openmw/mwvr/realisticcombat.cpp`):

- Same committed swing that already hits actors: `canSwing()` (combat min velocity + valid swing type) and Launch→Swing after 0.25 m travel.
- No extra slice min-speed / min-distance settings. Those were a parallel gate and are gone.
- Weapon must be a short/long blade or axe (not blunt, spear, or fists). Thrust does not slice.
- `World::getVRMeleeHitContact` → `PhysicsSystem::getHitContact` is the primary contact (same ray+cylinder as combat).
- Actor: `evaluateHit` → Impact → `hit()`, as before.
- Sliceable furniture/items: slice on that contact with the blade plane, then **stay in Swing** so one slash can cut more objects. Impact only for actor attacks (or a miss when velocity drops).
- A blade-path sweep (`getVRMeleeSliceHits`) still catches extra objects and debris along that same committed swing. It is not a second speed/distance system.
- Hits behind the player body (actor yaw) are skipped. Combat melee rays omit `HAND`.

Cut plane: during Launch and Swing, sample the weapon aim node in **world space** (hilt + tip, so head/body motion is included). At impact, `normal = swing × blade` where swing is last tip minus first tip. Plane point is the hit location. Impulse follows the swing direction.

Original face UVs, vertex colors, and inherited texture StateSets are copied onto leftover/debris geometry. The cut is capped with a filled fan (planar UVs). A ShaderVisitor that is allowed to mutate the unique slice StateSets copies UV channels and builds tangents so the original diffuse map still lights.

Melee rays use `WORLD | DOOR | HEIGHTMAP | ACTOR | ITEM_MESH` with query group `0xff`. `ACTOR_WORLD` is omitted so the fat walk hull is not hit in front of shelf boards. `ITEM_MESH` is included so the visual furniture mesh is the contact.

## Mesh split

`apps/openmw/mwphysics/meshslicer.cpp`

1. Collect OSG triangles in the object’s local space (`collectLocalTriangles`). Skips `nodeMask == 0`.
2. Per original connected component (welded vertices, 1.5 unit grid): clip triangles against the plane.
3. If both sides of that component have enough area, the leftover is the piece with the most terrain contact when the object is grounded (tree chopping); otherwise the **largest** sub-piece stays. The others become debris (`sMinDebrisArea = 40`).
4. Uncut components stay on the furniture.

Incomplete cuts (one side too small) leave the mesh unchanged. Convex hulls fill cavities, same as inventory items.

## Applying the result

`PhysicsSystem::sliceWorldObject` (`physicssystem.cpp`):

- Skip dynamic, animated, or huge objects (mesh diagonal vs max slice size; `0` uses sword slice range, not unlimited).
- Hide original drawables, add a `slice-remainder` Geode under the object’s base node, `recreateShaders`.
- `Object::replaceSlicedCollisionShape`: if dual furniture colliders exist, only the `ITEM_MESH` body is replaced (NPCs still walk on the original hull). Otherwise the main `WORLD` body is replaced.
- Each debris piece: centroid-relative visual + `DYNAMIC_WORLD` convex hull with **object scale baked into verts and hull**, parented under the sliced object so NIF textures inherit. `inverse(anchorWorld)` undoes parent scale so size is not applied twice. Synced in `syncSliceDebris()` after the Jolt step. A later swing that hits the hull or whose plane crosses the debris AABB splits that chunk. Failed re-slices restore the original. Re-slice collects triangles in the debris node’s local space (same convention as the first cut).

Debris is **not** an ESM `Ptr` and **not saved**. Reloading the cell restores the original furniture. Session-only, like a physics toy.

Sword slice range `0` uses the current blade length from hilt to tip, so the minimum setting is a sword-sized slash rather than an infinite plane. Max object size `0` is 400 (furniture). A slow wiggle does not cut because combat never enters Swing (`canSwing()` + 0.25 m launch travel).

**Slice delay** (`sword slice delay`, 0–5 s, default 0): when the game registers a swing, that swing’s cut plane is stored (position and blade sweep). Hits are not stored. The first queued plane starts the timer. When it expires, each plane is replayed in order with the existing slice logic against whatever is in the world after the previous plane. A swing that hit nothing still queues its plane. 0 is the old immediate cut.

A successful cut fires Lua `onPhysicsSlice` (same builtin impact script as bounce sounds).

## Files

| File | Role |
|---|---|
| `mwphysics/meshslicer.cpp` | Plane clip, components, OSG/Jolt conversion |
| `mwphysics/object.cpp` | `replaceSlicedCollisionShape` |
| `mwphysics/physicssystem.cpp` | Slice entry, debris bodies, melee hitmask |
| `mwvr/realisticcombat.cpp` | Swing hook |
| `mwbase/world.hpp` | `sliceWorldObject` (rebuilds a lot of openmw-lib) |

## Pitfalls

- Cell-ref / PAT scale is baked into debris verts and the convex hull. Leftover furniture still inherits scale from the object node. Re-slice keeps the baked size (`objectScale` 1). `collectLocalTriangles` inverts only the start node’s matrix, not the full world transform; otherwise a second cut on parented debris is scaled by `inverse(objectWorld)` again.
- Buildings are skipped by the max-object-size diagonal cap (now measured after object scale). `0` means 400, not slice range.
- Interiors have no heightmap, so leftover selection falls back to largest piece (no stump heuristic).
- Separate NiTriShapes that do not weld (gap > 1.5) are already separate components; cutting one board will not knock off a neighboring unwelded board unless the plane splits that board.
- Furniture slices stay in Swing so one slash can cut several objects. Actor hits still end the swing (Impact).
- Slice delay is global from the first queued swing. 0 is immediate. Each registered swing stores one plane; when the timer expires those planes run one after another with the same live slice rules. At most 32 planes.
- Hole-fill is skipped on flat sheets (signs, boards). Those pieces get a back-face copy so the plane is visible from both sides.
- `world.hpp` changes are expensive to compile.
- Cut-face UVs used a fixed 0.02 per world unit, which tiled a building wall many times. Caps now copy UV density from the sliced faces.
- `world.hpp` changes are expensive to compile.
