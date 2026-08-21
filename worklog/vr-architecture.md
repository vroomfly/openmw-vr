# OpenMW-VR architecture and functionality

OpenMW-VR is stock OpenMW plus an overlay. Against tag `openmw-0.50.0` the overlay deleted **no** source files: it added dedicated VR/XR/stereo trees and patched existing files, usually between `## VR_PATCH` markers.

The game can still run without a headset (`VR::getVR()`). The VR binary is `openmw_vr` (`BUILD_OPENMW_VR`). Settings override `files/settings-overrides-vr.cfg` forces shaders; exclusive OpenGL FFP is gone in 0.51 anyway.

## Layering

```
apps/openmw/mwvr/          game-side VR (GUI, input, animation, aim, combat)
apps/openmw/mwlua/         Lua `openmw.vr` bindings (vrbindings.cpp)
files/data/scripts/omw/vr  builtin Lua for VR UI, spaces, bindings
components/vr/             runtime-agnostic VR session, frames, swapchains, tracking
components/xr/             OpenXR instance, session, actions, interaction profiles
components/stereo/         stereo / multiview cameras, frustum, shader defines
```

`components/vr` must not depend on `apps/openmw`. `components/xr` implements OpenXR for `components/vr`. `components/stereo` is shared: vanilla OpenMW already has stereo display support; VR always uses it.

`VR::getVR()` / `Stereo::getStereo()` are the two global gates. Most stock-file patches are `if (VR::getVR())` around a call into `MWVR::`.

## Runtime and frame loop

1. `Engine` creates an `XR::Instance` and `XR::Session` (`configureVRInputProfiles`, `configureVRPreScene`).
2. `VR::Viewer` wraps `osgViewer::Viewer` and drives predicted display time.
3. `VR::Session` owns the XR session, swapchains, and per-frame begin/end.
4. Stereo `Manager` sets up two eyes (or `GL_OVR_multiview`: `useOVR_multiview=1`, `numViews=2`).
5. After `World::init` / `RenderingManager` exist, `configureVRScene()` detaches the loading-screen multiview framebuffer from the main camera and lets post-processor FBOs take over. `VRGUIManager::initScene()` hooks 3D GUI into the scene graph.

The player `MWRender::Camera` is created **before** `World::init` in VR so head tracking still updates during the company logo and loading screen. `World::init` now takes an optional `std::unique_ptr<MWRender::Camera>`; if it is empty (non-VR), World creates the camera itself.

## Tracking, avatar, and camera

- OpenXR spaces: View / Local / Stage. Recenter is XY and Z separately (`VR::recenterXY/Z`).
- Left-handed mode swaps which controller is “primary” (`VR::setLeftHandedMode`, `MWVR::Util::pickByHandedness`).
- `MWVR::VRAnimation` subclasses `NpcAnimation`. Player hands follow controller aim poses; `enablePointers(left, right)` shows the laser/crosshair. World no longer asks `RenderingManager` to enable the VR pointer; it downcasts the player animation.
- Player locomotion must not follow animation root motion (`CharacterController::isMovementAnimationControlled` returns false for the VR player). Animation-driven movement causes simulator sickness.

## Aim, activation, combat

Stock OpenMW aims with the camera. VR aims with a controller ray.

- `MWVR::Util::getPointerTarget()` / `getTouchTarget()` / `getWeaponTarget()` are the VR substitutes for camera focus.
- `World::getFocusObject()` returns the pointer target first when VR is on, then the 0.51 camera/telekinesis path (`iMaxInfoDist` in GUI).
- `World::getActivationDistancePlusTelekinesis()` was deleted in 0.51 (inlined into `getFocusObject`). VR still needs the virtual on `MWBase::World` because `mwvr/vrutil.cpp` uses it, so a thin override remains on `World`.
- Melee: `evaluateHit` on the VR path returns a `MeleeHit` struct, not the 0.51 `bool` + out-params. `realisticcombat.cpp` is swing detection from controller motion.
- Thrown-weapon audio (0.51 “swish”) was merged on top of that VR hit path.

## Input

`MWVR::VRInputManager` subclasses `MWInput::InputManager`.

- OpenXR action sets (`openxrinput.cpp`, `openxrinteractionprofiles.xml`) map controllers.
- Builtin Lua under `omw/vr/inputs/` supplies default left/right-handed bindings.
- GUI click: if a 3D GUI layer has focus, `VRGUIManager::injectMouseClick()` consumes the click instead of the 2D mouse path.
- `MouseManager` keeps the 0.51 `injectMouseMove(float, float, int)` signature. VR adds `setVROwnsCursor(bool)` (no-op mouse move while VR owns the cursor), `injectMouseWheel`, `setMousePosition`. `VRInputManager` ctor calls `setVROwnsCursor(true)`.
- Thumbstick auto-run is a VR setting on `ControllerManager` (`setThumbstickAutoRun`). 0.51 gamepad trigger-as-button hysteresis (`mLeftTriggerGuiPressed` / `mRightTriggerGuiPressed`) lives beside it.
- Keyboard/mouse mode can still be active in VR (`VR::getKBMouseModeActive()`).

## 3D GUI (MyGUI in world space)

Menus are not a 2D overlay. Each MyGUI layer that should appear in VR becomes a `VRGUILayer`: an RTT camera draws that layer to a texture, then a world-space quad shows it (`LayerConfig`: pose space, meters vs auto size, pixel resolution).

`components/myguiplatform/myguirendermanager.cpp` is heavily patched:

- Extra `GUICamera` / per-layer `Drawable` with a layer name filter.
- Drawables may have no `RenderManager` parent (only a VR RTT camera).
- Textures may be `Texture2DArray` (multiview).
- Stereo uses 4 draw buffers, not 2.
- 0.51 flipped GUI texture origin to top-left. VR’s old Y-flip on `mGuiStateSet` was **removed** so it matches 0.51. Do not restore that flip.

Lua UI (`openmw.ui`) also has to appear on those quads. Originally `mwlua/uibindings.cpp` called `VRGUIManager::registerLuaElement` / `deregisterLuaElement` around create/update/destroy. That is now a pair of optional function pointers on `LuaUi::Element` (`sAfterCreate`, `sBeforeUpdate`, `sAfterUpdate`, `sBeforeDestroy`), installed from `VRGUIManager`’s ctor and cleared in its dtor. Stock `uibindings.cpp` can track 0.51 again.

`omw/vr/ui/` Lua plus `vrbindings.cpp` expose layer pose / config (`_setGuiPose`, `_setLayerPose`, `_isLayerRendering`).

HUD/spell icons: VR keeps magic-effect icons in reverse order and does not reposition the parent widget (it sits on a 3D quad).

## Rendering / lighting / shaders

- Stereo always on in VR. `Stereo::Manager` ctor matches 0.51 `(viewer, enableStereo, near, far)`. MSAA is `setSamples(int)` after construction from `engine.cpp`.
- Shader defaults (`Shader::getDefaultDefines`) include `useOVR_multiview=0` and `numViews=1`. Stereo overwrites them when multiview is on. Do not duplicate those defines in `renderingmanager.cpp`.
- `LightManager` is view-dependent: one UBO / light index map **per `CullVisitor`**, because each eye is a separate cull. Vanilla 0.51 uses a single UBO on the manager. FFP lighting (`StateSetGeneratorFFP`, `initFFP`) was deleted with 0.51; do not bring it back. Keep `getViewDependentData()`.
- OpenCS `scenewidget.cpp` uses `SDLUtil::GraphicsWindowSDL2::findContext` because the GL context may live on a slave camera, not the main camera. Same idea as stereo.

## Startup sequence that VR cares about (after 0.51 `loadlua`)

0.51 runs Lua **load context** (`initPreLoad`) **before** ESM `loadData`, so scripts can mutate the store. Then `World::init`, `setupPlayer`, `initUI`, `initPostLoad`.

VR inserts:

- `configureVRPreScene` instead of constructing stock `InputManager` (creates `VR::Viewer`, `VRInputManager`, `VRGUIManager`, attaches multiview FB to the main camera).
- Early `Camera` (VR only).
- `configureVRScene` after `World::init` (rendering exists) and before/around `initUI`.

Taking 0.51’s `engine.cpp` load block wholesale drops those calls. The load sequence itself should stay 0.51; only the VR wrappers stay patched.

## Lua

- `onVRFrame()` on the Lua manager (kept through `luascriptid` / `initConfiguration(bool reload)`).
- Package `openmw.vr`.
- Builtin scripts under `files/data/scripts/omw/vr/`.
- 0.51 **Load context** (`openmw.content`, `initPreLoad` / `initPostLoad`) is new relative to 0.50 VR. Untested in VR.

## Jolt item / furniture / hand physics (this experiment)

Not part of stock 0.51. Sleeping dynamic inventory items, dual furniture colliders, and kinematic VR hand capsules. Settings live under `[Physics]`. Full map of files, layers, frame order, and pitfalls: [jolt-item-physics.md](jolt-item-physics.md).

## Isolation already done on this branch (to cheapen later merges)

| Stock file | What moved out |
|---|---|
| `mwlua/uibindings.cpp` | Lua UI register/deregister → `LuaUi::Element` hooks, wired in `mwvr/vrgui.cpp` |
| `mwworld/worldimp.cpp` | `enableVRPointer` no longer on `RenderingManager`; World talks to `VRAnimation` |
| `mwinput/mousemanager.cpp` | VR cursor ownership is extra methods, not a changed `injectMouseMove` signature |
| `components/stereo` | MSAA not in stereo ctor |
| `CMakeLists.txt` | `CPACK_PACKAGE_NAME` is `OpenMW-VR` only if `BUILD_OPENMW_VR` |

## What still couples VR into stock files

These will keep conflicting on every official bump:

- `apps/openmw/engine.cpp` / `engine.hpp` — XR + VR object lifetime and load-order hooks
- `apps/openmw/mwworld/worldimp.cpp` — focus/aim, camera pass-through, VRAnimation, activation distance
- `apps/openmw/mwrender/renderingmanager.cpp` — player `VRAnimation`, stereo projection
- `apps/openmw/mwmechanics/character.cpp` — hit evaluation, no anim-root-motion
- `apps/openmw/mwinput/*` — controller / mouse / bindings
- `components/myguiplatform/myguirendermanager.cpp` — 3D GUI cameras
- `components/sceneutil/lightmanager.cpp` — per-eye UBOs
- `apps/openmw/mwgui/*` — layout visibility, spell icons, settings, window manager Lua clear
- `apps/opencs/view/render/scenewidget.cpp` — slave-camera GL context (stereo, not VR-only)

Further isolation that was not done: a pointer/activation service so `worldimp.cpp` does not name `MWVR::`; extracting MyGUI `GUICamera` completely; a `*_vr.layout` split.

## 0.51 behaviour that is not VR-specific but matters

- Save format changed: 0.51 saves will not load in 0.50 / pre-merge VR.
- Lua Load context can mutate the ESM store during load.
- Exclusive FFP mode is gone; shaders only.
- `iMaxInfoDist` is menu activation distance (`giantmenuarms`).
- GUI texture origin is top-left.
- Clustered forward rendering is **0.52**, not 0.51. The next bump after this experiment will rewrite lighting/rendering again, on top of the per-eye UBO patch.
