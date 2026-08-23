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
    };
}

#endif
