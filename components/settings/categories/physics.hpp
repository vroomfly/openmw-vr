#ifndef OPENMW_COMPONENTS_SETTINGS_CATEGORIES_PHYSICS_H
#define OPENMW_COMPONENTS_SETTINGS_CATEGORIES_PHYSICS_H

#include <components/settings/sanitizerimpl.hpp>
#include <components/settings/settingvalue.hpp>

#include <osg/Math>
#include <osg/Vec2f>
#include <osg/Vec3f>

#include <cstdint>
#include <string>
#include <string_view>

namespace Settings
{
    struct PhysicsCategory : WithIndex
    {
        using WithIndex::WithIndex;

        SettingValue<int> mAsyncNumThreads{ mIndex, "Physics", "async num threads", makeMaxSanitizerInt(0) };
        SettingValue<int> mLineofsightKeepInactiveCache{ mIndex, "Physics", "lineofsight keep inactive cache",
            makeMaxSanitizerInt(-1) };
        SettingValue<bool> mItemPhysics{ mIndex, "Physics", "item physics" };
        SettingValue<bool> mComplexFurnitureColliders{ mIndex, "Physics", "complex furniture colliders" };
        SettingValue<bool> mComplexItemColliders{ mIndex, "Physics", "complex item colliders" };
        SettingValue<bool> mSwordSlice{ mIndex, "Physics", "sword slice" };
        SettingValue<bool> mSwordSliceFurniture{ mIndex, "Physics", "sword slice furniture" };
        SettingValue<bool> mSwordSliceItems{ mIndex, "Physics", "sword slice items" };
        SettingValue<bool> mSwordSliceActivators{ mIndex, "Physics", "sword slice activators" };
        SettingValue<bool> mSwordSliceContainers{ mIndex, "Physics", "sword slice containers" };
        SettingValue<bool> mSwordSliceDoors{ mIndex, "Physics", "sword slice doors" };
        SettingValue<float> mSwordSliceRange{ mIndex, "Physics", "sword slice range", makeMaxSanitizerFloat(0) };
        SettingValue<float> mSwordSliceMaxObjectSize{ mIndex, "Physics", "sword slice max object size",
            makeMaxSanitizerFloat(0) };
        SettingValue<float> mSwordSliceDelay{ mIndex, "Physics", "sword slice delay",
            makeClampSanitizerFloat(0, 5) };
        SettingValue<bool> mHandForce{ mIndex, "Physics", "hand force" };
        SettingValue<float> mHandForceRadius{ mIndex, "Physics", "hand force radius", makeMaxSanitizerFloat(1) };
        SettingValue<float> mHandForceDistance{ mIndex, "Physics", "hand force distance", makeMaxSanitizerFloat(0) };
        SettingValue<float> mHandForceStrength{ mIndex, "Physics", "hand force strength", makeMaxSanitizerFloat(0.1f) };
        SettingValue<float> mHandForceScatter{ mIndex, "Physics", "hand force scatter", makeClampSanitizerFloat(0, 1) };
        SettingValue<float> mHandForceSpin{ mIndex, "Physics", "hand force spin", makeMaxSanitizerFloat(0) };
        SettingValue<float> mHandForceThrowSpeed{ mIndex, "Physics", "hand force throw speed",
            makeMaxSanitizerFloat(0) };
        SettingValue<float> mHandForceInertia{ mIndex, "Physics", "hand force inertia", makeMaxSanitizerFloat(0.05f) };
        SettingValue<float> mHandForceHover{ mIndex, "Physics", "hand force hover", makeMaxSanitizerFloat(0) };
        SettingValue<bool> mHandForceDebug{ mIndex, "Physics", "hand force debug" };
    };
}

#endif
