# Physics impacts (sounds + bottles)

Jolt already simulates items. LuaPhysics / Impact Effects are not used as physics engines. This layer only tells Lua **when** a dynamic item hit something, then a builtin global script plays a sound and can break bottles.

Do not enable `LuaPhysicsEngine.omwscripts`. That Lua simulator fights Jolt. Impact Effects weapon VFX is unrelated and not required.

## Engine handler

Global and local:

```lua
engineHandlers = {
    onPhysicsCollision = function(data)
        -- data.object      colliding dynamic item
        -- data.other       other game object, or nil (world / terrain / water)
        -- data.position    util.vector3 contact point
        -- data.normal      util.vector3, pointing toward the other body
        -- data.speed       relative speed, Morrowind units / second
        -- data.speedMeters same value in meters / second
        -- data.hitWater    true if the other body is the water collider
    end,
    onPhysicsSlice = function(data)
        -- data.object      furniture/item that was cut (source object for debris re-slices)
        -- data.other       actor who swung (usually the player)
        -- data.position    util.vector3 cut plane point
        -- data.normal      util.vector3 cut plane normal
        -- data.speed       swing impulse length, Morrowind units
        -- data.speedMeters same value in meters
    end,
}
```

Wired from `Object::onContactAdded` (Jolt job thread, queued) → drain after `PhysicsSystem::Update` → `LuaManager::physicsCollision` → `onPhysicsCollision`.

A successful sword/axe mesh split calls `LuaManager::physicsSlice` → `onPhysicsSlice`. Debris re-slices use the original furniture as `object`.

Skipped: VR hands (`HAND`), sensors, resting contacts below ~30 units/s, more than one event per object per step, reports closer than 120ms. Furniture static bodies do not emit; the moving item does.

## Builtin script

`files/data/scripts/omw/physics/impacts.lua` (listed in `builtin.omwscripts`).

- Collision sound if speed ≥ 0.45 m/s.
- Cut sound on `onPhysicsSlice` (same material files; prefers `*_cut` / `*_slice` / `*_crash` when present).
- Prefers `sounds/physics/*.wav` (Lua Physics naming: `Glass__01.wav` → `glass`).
- Water: `sound/Fx/impact/Water` from Impact Effects, else vanilla `DefaultLandWater`.
- If those files are missing, vanilla sound IDs (`Item Potion Down`, `Body Fall Small`, …).
- Breaks potions and corked `misc_com_bottle_*` (not empty 02/06/09/11): 5 hits at ≥ 2 m/s, or one hit at ≥ 5 m/s. Plays `glass_crash` + `liquid_spill` then `object:remove()`.

## Files

| File | Role |
|---|---|
| `apps/openmw/mwphysics/object.cpp` | Contact queue |
| `apps/openmw/mwphysics/physicssystem.cpp` | Drain after Jolt step |
| `apps/openmw/mwbase/luamanager.hpp` | `physicsCollision(...)` |
| `apps/openmw/mwlua/engineevents.*` | `OnPhysicsCollision` |
| `apps/openmw/mwlua/globalscripts.hpp` | Global handler |
| `apps/openmw/mwlua/localscripts.*` | Local handler |
| `files/data/scripts/omw/physics/impacts.lua` | Sounds + bottles |

Sound wavs live under `files/data/sounds/physics` and `files/data/sound/Fx/impact/Water` when bundled from those mods. The script also works if the mods are on the VFS data path without their `.omwscripts` enabled.
