#ifndef OPENMW_MWPHYSICS_OBJECT_H
#define OPENMW_MWPHYSICS_OBJECT_H

#include "ptrholder.hpp"

#include <osg/Node>
#include <osg/Quat>
#include <osg/Vec3f>

#include <chrono>
#include <map>
#include <mutex>
#include <vector>

namespace Resource
{
    class PhysicsShapeInstance;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;

    enum ScriptedCollisionType : char
    {
        ScriptedCollisionType_None = 0,
        ScriptedCollisionType_Actor = 1,
        // Note that this isn't 3, colliding with a player doesn't count as colliding with an actor
        ScriptedCollisionType_Player = 2
    };

    class Object final : public PtrHolder
    {
    public:
        Object(const MWWorld::Ptr& ptr, osg::ref_ptr<Resource::PhysicsShapeInstance> shapeInstance, osg::Quat rotation,
            int collisionType, PhysicsTaskScheduler* scheduler);
        ~Object() override;

        const Resource::PhysicsShapeInstance* getShapeInstance() const;
        void setScale(float scale);
        void setRotation(osg::Quat quat);
        void updatePosition();
        void commitPositionChange();
        osg::Matrixd getTransform() const;
        /// Return solid flag. Not used by the object itself, true by default.
        bool isSolid() const;
        void setSolid(bool solid);
        bool isAnimated() const;
        /// @brief update object shape
        /// @return true if shape changed
        bool animateCollisionShapes();
        bool collidedWith(ScriptedCollisionType type) const;
        void addCollision(ScriptedCollisionType type);
        void resetCollisions();
        static std::vector<const MWWorld::LiveCellRefBase*> consumeCollidedObjects();

        struct PhysicsCollisionEvent
        {
            const MWWorld::LiveCellRefBase* mObject = nullptr;
            const MWWorld::LiveCellRefBase* mOther = nullptr;
            osg::Vec3f mPosition;
            osg::Vec3f mNormal;
            float mSpeed = 0.f;
            bool mHitWater = false;
        };
        void onContactAdded(const JPH::Body& withBody, const JPH::ContactManifold& inManifold,
            JPH::ContactSettings& ioSettings) override;
        static std::vector<PhysicsCollisionEvent> consumePhysicsCollisions();

        bool isScaleIdentity() const { return mScale == osg::Vec3f(1.0f, 1.0f, 1.0f); }

        bool isDynamic() const { return mDynamic; }
        /// Replace the item-mesh body, or the main body if this object has no dual collider.
        void replaceSlicedCollisionShape(JPH::Ref<JPH::Shape> shape);
        bool shouldAffectNavMesh() const;
        void applySimulationTransform(const osg::Vec3f& position, const osg::Quat& rotation);
        bool tryReadActiveTransform(osg::Vec3f& position, osg::Quat& rotation) const;

    private:
        osg::ref_ptr<Resource::PhysicsShapeInstance> mShapeInstance;
        JPH::Ref<JPH::Shape> mBasePhysicsShape;
        std::map<int, osg::NodePath> mRecIndexToNodePath;
        bool mSolid;
        osg::Vec3f mScale;
        osg::Vec3f mPosition;
        osg::Quat mRotation;
        bool mUsesScaledShape = false;
        bool mScaleUpdatePending = false;
        bool mTransformUpdatePending = false;
        bool mDynamic = false;
        JPH::Ref<JPH::Shape> mBaseItemShape;
        JPH::Body* mItemPhysicsBody = nullptr;
        mutable std::mutex mPositionMutex;
        PhysicsTaskScheduler* mTaskScheduler;
        char mCollidedWith;
        std::chrono::steady_clock::time_point mLastPhysicsCollisionReport{};
    };
}

#endif
