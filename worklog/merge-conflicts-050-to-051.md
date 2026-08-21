# Merge conflicts: OpenMW 0.50.0 → 0.51.0 onto OpenMW-VR

Cherry-pick of **291** first-parent commits (`openmw-0.50.0..openmw-0.51.0`) onto `experiment/vr-050-to-051`.

Two classes of conflict:

1. **Auto-theirs** — tests, docs, CI, `CHANGELOG.md`, `files/data/l10n/*`. Taken as 0.51 without inspection. Not listed below unless they arrived together with an unsafe file.
2. **Manual** — any other path. Loop stopped, conflict resolved by hand, cherry-pick continued.

Empty cherry-picks were skipped. No compile was run after the series.

---

## Manual stops (in order)

### 7/291 — `afe4edc3c3` `fix_bsatool_afl_findings`

- **Files:** `apps/components_tests/bsa/testbsafile.cpp`
- **0.51:** BSA test hardening.
- **VR:** none (test file).
- **Resolution:** take 0.51. After this, tests/docs/CI/changelog/l10n were auto-theirs for the rest of the run.

### 9/291 — `c75aed5175` `solidlyrooted`

- **Files:** `apps/openmw/mwlua/uibindings.cpp`
- **0.51:** Lua UI element `mState = New` / rooted-element fix.
- **VR:** create/update/destroy lambdas registered elements with `VRGUIManager`.
- **Resolution:** keep VR register/deregister. (`mState = New` was already in VR’s `element.cpp`.) Later isolated (see 185/291).

### 11/291 — `6e8322c466` `focus_unify`

- **Files:** `apps/openmw/mwworld/worldimp.cpp`
- **0.51:** rename faced object → focus object.
- **VR:** pointer/touch aim; `MWRender::RayResult` moved out of class for VR rays.
- **Resolution:** take the rename; keep VR pointer/touch aim and the free `RayResult` type.

### 49/291 — `b49b048f72` `warn-baby-warn-warning-inferno`

Largest stop (~11 files). 0.51 warning cleanup vs VR API extensions.

| File | Collision | Resolution |
|---|---|---|
| `mwclass/npc.cpp` | warning fixes vs VR hooks | keep both |
| `mwgui/dialogue.cpp` | same | keep both |
| `mwgui/loadingscreen.cpp` | same | keep both |
| `mwinput/mousemanager.cpp` | 0.51 `injectMouseMove(float, float, int)` vs VR `allowedForVR` | restore 0.51 signature; add `setVROwnsCursor` / `injectMouseWheel` |
| `mwrender/postprocessor.cpp` | warnings vs VR | keep both |
| `mwrender/renderingmanager.cpp` | `enableVRPointer` on RenderingManager; stereo samples in ctor | drop `enableVRPointer` (World → `VRAnimation`); stereo ctor matches 0.51, MSAA via `setSamples` |
| `mwrender/screenshotmanager.cpp` | warnings vs VR | keep both |
| `myguirendermanager.cpp` | warning fixes vs 3D GUI | keep VR cameras/filters |
| `lightmanager.cpp` | warnings vs per-view UBOs | keep view-dependent lights |
| `stereomanager.cpp/.hpp` | `Manager(..., samples)` vs 0.51 `(viewer, enable, near, far)` with `float` near/far | match 0.51 ctor; `int mSamples = 0`; `setSamples` |

### 77/291 — `cd4901245e` `vfs_normalized_path_25`

- **Files:** `apps/openmw/mwrender/util.hpp`
- **0.51:** `NormalizedView` / VFS path helpers.
- **VR:** extra includes / VR helpers in the same header.
- **Resolution:** keep both includes and VR hooks.

### 80/291 — `d5c7a6c6db` `tovfsornottovfs`

- **Files:** `apps/openmw/mwgui/windowmanagerimp.cpp`
- **0.51:** more VFS path normalization.
- **VR:** `VRGUIManager::registerMyGUIFactories`, `clearLua`, video-layer force-visible.
- **Resolution:** take 0.51 VFS changes; keep VR GUI hooks.

### 146/291 — `3ac4a744a8` `throwingweaponswish`

- **Files:** `apps/openmw/mwmechanics/character.cpp`
- **0.51:** swish sound for thrown weapons.
- **VR:** `evaluateHit` returns `MeleeHit`, not 0.51 bool + out-params.
- **Resolution:** add thrown-weapon swish; keep VR `MeleeHit` API.

### 157/291 — `b6f633e866` `reorderofreorderedeffects`

- **Files:** `apps/openmw/mwgui/spellicons.cpp`
- **0.51:** rewrite of effect-icon layout.
- **VR:** reverse icon order; do not move the parent (3D quad).
- **Resolution:** take 0.51 rewrite; re-apply reverse order and skip parent reposition in VR.

### 159/291 — `aecb07e159` `luascriptid`

- **Files:** `apps/openmw/mwlua/luamanagerimp.cpp`
- **0.51:** `initConfiguration(bool reload)`.
- **VR:** `onVRFrame()`.
- **Resolution:** keep both.

### 169/291 — `ebb4ccdd95` `sciencecompelsustoflipthesun`

- **Files:** `components/myguiplatform/myguirendermanager.cpp`
- **0.51:** GUI texture origin top-left.
- **VR:** Y-flip on `mGuiStateSet` for old origin.
- **Resolution:** **remove** the VR Y-flip so GUI matches 0.51. Restoring it will invert 3D menus.

### 170/291 — `81962b8989` `giantmenuarms`

- **Files:** `apps/openmw/mwworld/worldimp.cpp`, `worldimp.hpp`
- **0.51:** `iMaxInfoDist` as menu activation distance; telekinesis inlined into `getFocusObject`; `getActivationDistancePlusTelekinesis()` deleted.
- **VR:** `getFocusObject` early-return via `MWVR::Util::getPointerTarget()`; `vrutil.cpp` still calls `getActivationDistancePlusTelekinesis()`.
- **Resolution:** VR early-return, then 0.51 body. Restore a thin `getActivationDistancePlusTelekinesis()` override (activation distance + telekinesis in feet).

### 185/291 — `62802bb5fe` `actionablestate`

- **Files:** `apps/openmw/mwlua/uibindings.cpp`
- **0.51:** set `mState` only **after** `addAction` succeeds.
- **VR:** register/deregister still in those lambdas (would drop 0.51 order if we kept ours).
- **Resolution / isolation:**
  - Take 0.51 lambdas verbatim (no VR in `uibindings.cpp`).
  - Add `LuaUi::Element` lifecycle hooks; `VRGUIManager` installs them.
  - Strip `#include "../mwvr/vrgui.hpp"` from `uibindings.cpp`.

### 189/291 — `00d3989b24` `loadlua`

- **Files:** `apps/openmw/engine.cpp` (other loadlua files applied cleanly)
- **0.51:** Lua `initPreLoad` before ESM `loadData`; `initUI` / `initPostLoad` after `World::init`. Incoming side **moved** the load block; VR still had the old copy plus `configureVRScene`.
- **VR:** early camera; `configureVRPreScene` / `configureVRScene`; `World::init(..., camera)`.
- **Resolution:** keep 0.51 load order. Pass optional early camera into `World::init` (default `{}`; World creates one if missing). Create the camera in `engine.cpp` only if `VR::getVR()`. Call `configureVRScene()` after `World::init`.

### 213/291 — `ab779287d5` `sorry_ffp_you_smell`

Remove exclusive FFP. Expected pain point.

| File | Collision | Resolution |
|---|---|---|
| `renderingmanager.cpp` | extra globalDefines (`useOVR_multiview`, …) already in `getDefaultDefines()` | drop duplicates; take 0.51 |
| `myguirendermanager.cpp` | VR `if (mParent)` FrameUpdate vs 0.51 always-on FrameUpdate + new StateSet blend/depth/tex | keep parent check; apply 0.51 StateSet modes; reuse passed stateset if non-null |
| `lightmanager.cpp` | 0.51 deletes FFP **and** (in the same hunk) `getViewDependentData` | delete `StateSetGeneratorFFP` / `initFFP`; **keep** per-CV `getViewDependentData` |
| `opencs/.../scenewidget.cpp` | 0.51 `stateupdater` / `removedalphafunc` includes vs VR `sdlgraphicswindow.hpp` | keep all three includes |

### 219/291 — `0029ee779b` `deathaccumulation`

- **Files:** `apps/openmw/mwmechanics/character.cpp`
- **0.51:** `isMovementAnimationControlled` is true during death as well as hit.
- **VR:** VR player always returns false (sickness).
- **Resolution:** VR early-out, then `mHitState \|\| mDeathState`.

### 270/291 — `42b186f1ab` `cpack-name-reorg`

- **Files:** `CMakeLists.txt`
- **0.51:** shared “Core CPACK Setup”; NSIS `CPACK_PACKAGE_EXECUTABLES "openmw;OpenMW"`. Version/name moved out of the NSIS block.
- **VR:** `CPACK_PACKAGE_NAME "OpenMW-VR"`, executable `openmw_vr`.
- **Resolution:** if `BUILD_OPENMW_VR` then package name `OpenMW-VR`; NSIS executable `openmw_vr;OpenMW VR`. Leave 0.51 core version fields in one place.

### 289/291 — `e0efd3b114` gamepad trigger-as-button

- **Files:** `apps/openmw/mwinput/controllermanager.cpp`, `.hpp`
- **0.51:** trigger press/release hysteresis (`mLeftTriggerGuiPressed`, `mRightTriggerGuiPressed`). Logic applied; only ctor/members conflicted.
- **VR:** `mThumbstickAutoRun` / `setThumbstickAutoRun`.
- **Resolution:** keep both member sets.

### 290–291/291

- `9393790919` changelog finalize, `f4bec41444` Swedish l10n. Applied clean (or auto-theirs). Series complete.

---

## Files that collided more than once

These are the expensive ones for the next bump (0.51 → 0.52 or clustered lighting):

| File | Stops |
|---|---|
| `mwlua/uibindings.cpp` | 9, 185 (now isolated; should stay quiet) |
| `mwworld/worldimp.cpp` | 11, 170 |
| `mwmechanics/character.cpp` | 146, 219 |
| `myguirendermanager.cpp` | 49, 169, 213 |
| `mwrender/renderingmanager.cpp` | 49, 213 |
| `lightmanager.cpp` | 49, 213 |
| `engine.cpp` | 189 |

## Recurring conflict pattern

Official OpenMW edits a function VR already wrapped. Git sees one hunk: 0.51’s new lines versus VR’s extra call. Taking either side whole is wrong.

Reliable recipe:

1. Take 0.51’s new control flow / types / argument lists.
2. Re-insert the smallest `VR::getVR()` / `MWVR::` call, marked `## VR_PATCH`.
3. If the same hook has conflicted twice, move it to a VR file or a callback (Lua UI, stereo samples, mouse signature, optional World camera).

## Isolation still worth doing before 0.52

- Pointer/activation service so `worldimp.cpp` does not include `mwvr/`.
- Character hit / no-root-motion behind a VR query object.
- Finish pulling `GUICamera` out of `myguirendermanager.cpp`.
- Expect another lighting rewrite (clustered forward on master 0.52) to hit `lightmanager.cpp` / `renderingmanager.cpp` again; keep per-eye UBOs in a clearly marked patch or a stereo-owned helper.
