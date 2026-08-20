#ifndef OPENMW_MWPHYSICS_VRHANDPHYSICS_H
#define OPENMW_MWPHYSICS_VRHANDPHYSICS_H

#include <osg/Vec3f>

namespace MWPhysics
{
    /// One kinematic capsule: palm or a single finger bone.
    struct VRHandBonePhysics
    {
        osg::Vec3f mPosition;
        osg::Vec3f mDirection{ 0.f, 1.f, 0.f };
        float mHalfLength = 1.f;
        float mRadius = 1.f;
    };
}

#endif
