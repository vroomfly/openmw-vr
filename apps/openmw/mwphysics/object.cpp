#include "object.hpp"
#include "joltlayers.hpp"
#include "mtphysics.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <mutex>
#include <vector>

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>
#include <components/nifosg/nifloader.hpp>
#include <components/nifosg/particle.hpp>
#include <components/physicshelpers/collisionobject.hpp>
#include <components/resource/physicsshape.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include <osg/Matrixd>
#include <osg/Quat>

#include "../mwworld/class.hpp"

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

namespace MWPhysics
{
    namespace
    {
        std::mutex sCollidedObjectsMutex;
        std::vector<const MWWorld::LiveCellRefBase*> sCollidedObjects;
        std::mutex sPhysicsCollisionsMutex;
        std::vector<Object::PhysicsCollisionEvent> sPhysicsCollisions;

        constexpr float sMinDynamicHalfExtent = 2.f;
        constexpr float sMinCollisionReportSpeed = 30.f;
        constexpr auto sCollisionReportCooldown = std::chrono::milliseconds(120);

        JPH::Ref<JPH::Shape> makeBoxItemShape(osg::Vec3f halfExtents, osg::Vec3f center)
        {
            halfExtents.x() = std::max(halfExtents.x(), sMinDynamicHalfExtent);
            halfExtents.y() = std::max(halfExtents.y(), sMinDynamicHalfExtent);
            halfExtents.z() = std::max(halfExtents.z(), sMinDynamicHalfExtent);

            JPH::Ref<JPH::Shape> box = new JPH::BoxShape(Misc::Convert::toJolt<JPH::Vec3>(halfExtents));
            if (center.length2() > 0.01f)
                return new JPH::RotatedTranslatedShape(
                    Misc::Convert::toJolt<JPH::Vec3>(center), JPH::Quat::sIdentity(), box.GetPtr());
            return box;
        }

        osg::Matrixd subShapeOriginTransform(const JPH::CompoundShape::SubShape& subShape)
        {
            const JPH::Quat rot = subShape.GetRotation();
            const JPH::Vec3 origin = subShape.GetPositionCOM() - rot * subShape.mShape->GetCenterOfMass();
            osg::Matrixd trans;
            trans.makeRotate(osg::Quat(rot.GetX(), rot.GetY(), rot.GetZ(), rot.GetW()));
            trans.setTrans(osg::Vec3f(origin.GetX(), origin.GetY(), origin.GetZ()));
            return trans;
        }

        void collectShapePoints(const JPH::Shape& shape, JPH::Array<JPH::Vec3>& points, const osg::Matrixd& transform)
        {
            if (shape.GetType() == JPH::EShapeType::Compound)
            {
                const auto& compound = static_cast<const JPH::CompoundShape&>(shape);
                for (JPH::uint i = 0; i < compound.GetNumSubShapes(); ++i)
                {
                    const auto& sub = compound.GetSubShape(i);
                    collectShapePoints(*sub.mShape, points, subShapeOriginTransform(sub) * transform);
                }
                return;
            }

            if (const auto* scaled = dynamic_cast<const JPH::ScaledShape*>(&shape))
            {
                collectShapePoints(*scaled->GetInnerShape(), points,
                    osg::Matrixd::scale(Misc::Convert::toOsg(scaled->GetScale())) * transform);
                return;
            }

            if (const auto* rotated = dynamic_cast<const JPH::RotatedTranslatedShape*>(&shape))
            {
                const JPH::Quat rot = rotated->GetRotation();
                osg::Matrixd child;
                child.makeRotate(osg::Quat(rot.GetX(), rot.GetY(), rot.GetZ(), rot.GetW()));
                child.setTrans(Misc::Convert::toOsg(rotated->GetPosition()));
                collectShapePoints(*rotated->GetInnerShape(), points, child * transform);
                return;
            }

            if (const auto* decorated = dynamic_cast<const JPH::DecoratedShape*>(&shape))
            {
                collectShapePoints(*decorated->GetInnerShape(), points, transform);
                return;
            }

            JPH::AABox bounds = shape.GetLocalBounds();
            bounds.ExpandBy(JPH::Vec3::sReplicate(1.f));
            JPH::Shape::GetTrianglesContext context;
            shape.GetTrianglesStart(
                context, bounds, JPH::Vec3::sZero(), JPH::Quat::sIdentity(), JPH::Vec3::sOne());

            constexpr int batch = 256;
            JPH::Float3 vertices[3 * batch];
            for (;;)
            {
                const int count = shape.GetTrianglesNext(context, batch, vertices);
                if (count <= 0)
                    break;
                points.reserve(points.size() + static_cast<size_t>(count) * 3);
                for (int i = 0; i < count * 3; ++i)
                {
                    const osg::Vec3d world
                        = osg::Vec3d(vertices[i].x, vertices[i].y, vertices[i].z) * transform;
                    points.emplace_back(
                        static_cast<float>(world.x()), static_cast<float>(world.y()), static_cast<float>(world.z()));
                }
            }
        }

        JPH::Ref<JPH::Shape> makeConvexHullFromPoints(JPH::Array<JPH::Vec3> points)
        {
            if (points.size() < 4)
                return nullptr;

            auto tryCreate = [&](float tolerance) -> JPH::Ref<JPH::Shape> {
                JPH::ConvexHullShapeSettings settings(points, 0.05f);
                settings.mHullTolerance = tolerance;
                auto created = settings.Create();
                if (created.HasError())
                    return nullptr;
                return created.Get();
            };

            if (auto hull = tryCreate(1.0e-3f))
                return hull;
            if (auto hull = tryCreate(0.05f))
                return hull;
            Log(Debug::Warning) << "Failed to create item convex hull from " << points.size() << " points";
            return nullptr;
        }

        JPH::Ref<JPH::Shape> tryMakeConvexHull(const JPH::Shape* shape)
        {
            if (!shape)
                return nullptr;
            JPH::Array<JPH::Vec3> points;
            collectShapePoints(*shape, points, osg::Matrixd());
            return makeConvexHullFromPoints(std::move(points));
        }

        JPH::Ref<JPH::Shape> makeDynamicItemShape(const Resource::PhysicsShapeInstance* shapeInstance)
        {
            if (shapeInstance && Settings::physics().mComplexItemColliders)
            {
                if (auto hull = tryMakeConvexHull(shapeInstance->mItemCollisionShape.GetPtr()))
                    return hull;
                if (auto hull = tryMakeConvexHull(shapeInstance->mCollisionShape.GetPtr()))
                    return hull;
            }

            osg::Vec3f halfExtents(sMinDynamicHalfExtent, sMinDynamicHalfExtent, sMinDynamicHalfExtent);
            osg::Vec3f center(0.f, 0.f, 0.f);
            if (shapeInstance)
            {
                if (shapeInstance->mCollisionBox.mExtents.length2() > 0.f)
                {
                    halfExtents = shapeInstance->mCollisionBox.mExtents;
                    center = shapeInstance->mCollisionBox.mCenter;
                }
                else if (shapeInstance->mCollisionShape)
                {
                    const JPH::AABox bounds = shapeInstance->mCollisionShape->GetLocalBounds();
                    const osg::Vec3f min(
                        bounds.mMin.GetX(), bounds.mMin.GetY(), bounds.mMin.GetZ());
                    const osg::Vec3f max(
                        bounds.mMax.GetX(), bounds.mMax.GetY(), bounds.mMax.GetZ());
                    halfExtents = (max - min) * 0.5f;
                    center = (max + min) * 0.5f;
                }
            }
            return makeBoxItemShape(halfExtents, center);
        }
    }

    Object::Object(const MWWorld::Ptr& ptr, osg::ref_ptr<Resource::PhysicsShapeInstance> shapeInstance,
        osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler)
        : PtrHolder(ptr, osg::Vec3f())
        , mShapeInstance(std::move(shapeInstance))
        , mSolid(true)
        , mScale(ptr.getCellRef().getScale(), ptr.getCellRef().getScale(), ptr.getCellRef().getScale())
        , mPosition(ptr.getRefData().getPosition().asVec3())
        , mRotation(rotation)
        , mDynamic(collisionType == Layers::DYNAMIC_WORLD)
        , mTaskScheduler(scheduler)
        , mCollidedWith(ScriptedCollisionType_None)
    {
        if (mDynamic)
            mBasePhysicsShape = makeDynamicItemShape(mShapeInstance.get());
        else
            mBasePhysicsShape = mShapeInstance->mCollisionShape.GetPtr();

        mUsesScaledShape = !isScaleIdentity();

        JPH::Shape* finalShape = mUsesScaledShape
            ? new JPH::ScaledShape(mBasePhysicsShape.GetPtr(), Misc::Convert::toJolt<JPH::Vec3>(mScale))
            : mBasePhysicsShape.GetPtr();

        const bool hasItemMesh = Settings::physics().mComplexFurnitureColliders && !mDynamic && mShapeInstance
            && mShapeInstance->mItemCollisionShape && collisionType == Layers::WORLD;
        const JPH::ObjectLayer mainLayer
            = hasItemMesh ? Layers::ACTOR_WORLD : static_cast<JPH::ObjectLayer>(collisionType);

        const JPH::EMotionType motionType = mDynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static;
        JPH::BodyCreationSettings bodyCreationSettings = PhysicsSystemHelpers::makePhysicsBodySettings(
            finalShape, mPosition, rotation, mainLayer, motionType);

        if (mDynamic)
        {
            float mass = 1.f;
            try
            {
                mass = std::max(ptr.getClass().getWeight(ptr), 0.1f);
            }
            catch (const std::exception&)
            {
            }

            bodyCreationSettings.mAllowSleeping = true;
            bodyCreationSettings.mFriction = 0.6f;
            bodyCreationSettings.mRestitution = 0.15f;
            bodyCreationSettings.mLinearDamping = 0.05f;
            bodyCreationSettings.mAngularDamping = 0.15f;
            bodyCreationSettings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
            bodyCreationSettings.mMassPropertiesOverride.mMass = mass;
            bodyCreationSettings.mGravityFactor = 1.0f;
            bodyCreationSettings.mMotionQuality = JPH::EMotionQuality::LinearCast;
        }

        mPhysicsBody = mTaskScheduler->createPhysicsBody(bodyCreationSettings);
        mPhysicsBody->SetUserData(reinterpret_cast<uintptr_t>(this));
        mTaskScheduler->addCollisionObject(mPhysicsBody, false);

        if (hasItemMesh)
        {
            mBaseItemShape = mShapeInstance->mItemCollisionShape.GetPtr();
            JPH::Shape* itemShape = mUsesScaledShape
                ? new JPH::ScaledShape(mBaseItemShape.GetPtr(), Misc::Convert::toJolt<JPH::Vec3>(mScale))
                : mBaseItemShape.GetPtr();
            JPH::BodyCreationSettings itemSettings = PhysicsSystemHelpers::makePhysicsBodySettings(
                itemShape, mPosition, rotation, Layers::ITEM_MESH, JPH::EMotionType::Static);
            itemSettings.mFriction = 0.6f;
            mItemPhysicsBody = mTaskScheduler->createPhysicsBody(itemSettings);
            mItemPhysicsBody->SetUserData(reinterpret_cast<uintptr_t>(this));
            mTaskScheduler->addCollisionObject(mItemPhysicsBody, false);
        }
    }

    Object::~Object()
    {
        if (mItemPhysicsBody)
        {
            mTaskScheduler->removeCollisionObject(mItemPhysicsBody);
            mTaskScheduler->destroyCollisionObject(mItemPhysicsBody);
        }
        mTaskScheduler->removeCollisionObject(mPhysicsBody);
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
    }

    const Resource::PhysicsShapeInstance* Object::getShapeInstance() const
    {
        return mShapeInstance.get();
    }

    void Object::setScale(float scale)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        osg::Vec3f newScale = { scale, scale, scale };
        if (mScale != newScale)
        {
            mScale = { scale, scale, scale };
            mScaleUpdatePending = true;
        }
    }

    void Object::setRotation(osg::Quat quat)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mRotation = quat;
        mTransformUpdatePending = true;
    }

    void Object::updatePosition()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mPosition = mPtr.getRefData().getPosition().asVec3();
        mTransformUpdatePending = true;
    }

    void Object::commitPositionChange()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        if (mScaleUpdatePending)
        {
            JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
            JPH::ScaledShape* newShape;
            JPH::ShapeRefC shapeRef;
            shapeRef = mPhysicsBody->GetShape();
            if (!mUsesScaledShape) // Was not originally a scaled shape
            {
                newShape = new JPH::ScaledShape(shapeRef.GetPtr(), Misc::Convert::toJolt<JPH::Vec3>(mScale));
            }
            else
            {
                const JPH::ScaledShape* bodyShape = reinterpret_cast<const JPH::ScaledShape*>(shapeRef.GetPtr());
                const JPH::Shape* innerShape = bodyShape->GetInnerShape();
                newShape = new JPH::ScaledShape(innerShape, Misc::Convert::toJolt<JPH::Vec3>(mScale));
            }

            mUsesScaledShape = true;

            // NOTE: SetShape will destroy the original shape if required, no need to do it after
            bodyInterface.SetShape(getPhysicsBody(), newShape, false, JPH::EActivation::DontActivate);
            if (mItemPhysicsBody && mBaseItemShape)
            {
                JPH::ScaledShape* itemShape
                    = new JPH::ScaledShape(mBaseItemShape.GetPtr(), Misc::Convert::toJolt<JPH::Vec3>(mScale));
                bodyInterface.SetShape(
                    mItemPhysicsBody->GetID(), itemShape, false, JPH::EActivation::DontActivate);
            }
            mScaleUpdatePending = false;
        }

        if (mTransformUpdatePending)
        {
            JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
            if (mDynamic && bodyInterface.IsActive(getPhysicsBody()))
            {
                // Simulating items keep the Jolt pose until they sleep again.
                mTransformUpdatePending = false;
            }
            else
            {
                const JPH::EActivation activation
                    = mDynamic ? JPH::EActivation::DontActivate : JPH::EActivation::Activate;
                bodyInterface.SetPositionAndRotation(getPhysicsBody(), Misc::Convert::toJolt<JPH::RVec3>(mPosition),
                    Misc::Convert::toJolt(mRotation), activation);
                if (mItemPhysicsBody)
                {
                    bodyInterface.SetPositionAndRotation(mItemPhysicsBody->GetID(),
                        Misc::Convert::toJolt<JPH::RVec3>(mPosition), Misc::Convert::toJolt(mRotation),
                        JPH::EActivation::DontActivate);
                }
                mTransformUpdatePending = false;
            }
        }
    }

    osg::Matrixd Object::getTransform() const
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        osg::Matrixd trans;
        trans.makeRotate(mRotation);
        trans.setTrans(mPosition);
        return osg::Matrixd::scale(mScale) * trans;
    }

    bool Object::isSolid() const
    {
        return mSolid;
    }

    void Object::setSolid(bool solid)
    {
        mSolid = solid;
    }

    bool Object::isAnimated() const
    {
        return mShapeInstance && mShapeInstance->isAnimated();
    }

    bool Object::shouldAffectNavMesh() const
    {
        return !mDynamic && mShapeInstance && mShapeInstance->mCollisionShape
            && mShapeInstance->mVisualCollisionType == Resource::VisualCollisionType::None;
    }

    void Object::replaceSlicedCollisionShape(JPH::Ref<JPH::Shape> shape)
    {
        if (!shape || !mTaskScheduler)
            return;

        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        JPH::Shape* finalShape = mUsesScaledShape
            ? new JPH::ScaledShape(shape.GetPtr(), Misc::Convert::toJolt<JPH::Vec3>(mScale))
            : shape.GetPtr();

        if (mItemPhysicsBody)
        {
            mBaseItemShape = shape;
            bodyInterface.SetShape(mItemPhysicsBody->GetID(), finalShape, false, JPH::EActivation::DontActivate);
            return;
        }

        mBasePhysicsShape = shape;
        const JPH::EActivation activation
            = mDynamic ? JPH::EActivation::Activate : JPH::EActivation::DontActivate;
        bodyInterface.SetShape(getPhysicsBody(), finalShape, mDynamic, activation);
    }

    void Object::applySimulationTransform(const osg::Vec3f& position, const osg::Quat& rotation)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mPosition = position;
        mRotation = rotation;
    }

    bool Object::tryReadActiveTransform(osg::Vec3f& position, osg::Quat& rotation) const
    {
        JPH::BodyLockRead lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
        if (!lock.Succeeded())
            return false;

        const JPH::Body& body = lock.GetBody();
        if (!body.IsActive())
            return false;

        position = Misc::Convert::toOsg(body.GetPosition());
        const JPH::Quat quat = body.GetRotation();
        rotation = osg::Quat(quat.GetX(), quat.GetY(), quat.GetZ(), quat.GetW());
        return true;
    }

    bool Object::animateCollisionShapes()
    {
        if (mDynamic)
            return false;

        if (!mShapeInstance || mShapeInstance->mAnimatedShapes.empty())
            return false;

        if (!mPtr.getRefData().getBaseNode())
            return false;

        JPH::BodyLockWrite lock(mTaskScheduler->getBodyLockInterface(), getPhysicsBody());
        assert(lock.Succeeded());
        if (!lock.Succeeded())
            return false;

        JPH::MutableCompoundShape* compound = static_cast<JPH::MutableCompoundShape*>(mBasePhysicsShape.GetPtr());

        const auto getNodePathByRecordIndex = [this](int recordIndex) -> osg::NodePath* {
            auto nodePathFound = mRecIndexToNodePath.find(recordIndex);
            if (nodePathFound == mRecIndexToNodePath.end())
            {
                NifOsg::FindGroupByRecordIndex visitor(static_cast<unsigned int>(recordIndex));
                mPtr.getRefData().getBaseNode()->accept(visitor);
                if (!visitor.mFound)
                    return nullptr;

                osg::NodePath nodePath = visitor.mFoundPath;
                nodePath.erase(nodePath.begin());
                nodePathFound = mRecIndexToNodePath.emplace(recordIndex, std::move(nodePath)).first;
            }

            return &nodePathFound->second;
        };

        bool result = false;
        for (const auto& [recordIndex, shapeIndex] : mShapeInstance->mAnimatedShapes)
        {
            osg::NodePath* nodePath = getNodePathByRecordIndex(recordIndex);
            if (!nodePath)
            {
                Log(Debug::Warning) << "Warning: animateCollisionShapes can't find node " << recordIndex << " for "
                                    << mPtr.getCellRef().getRefId();

                // Remove nonexistent nodes from animated shapes map and early out
                mShapeInstance->mAnimatedShapes.erase(recordIndex);
                return false;
            }

            assert(static_cast<int>(compound->GetNumSubShapes()) > shapeIndex);

            const JPH::uint shapeIndexUnsigned = static_cast<JPH::uint>(shapeIndex);
            const JPH::CompoundShape::SubShape& subShape = compound->GetSubShape(shapeIndexUnsigned);
            JPH::RefConst<JPH::Shape> childShape = subShape.mShape;
            auto subShapePosition = subShape.GetPositionCOM();
            auto subShapeRotation = subShape.GetRotation();

            if (const auto collisionSwitch = mShapeInstance->mCollisionSwitches.find(recordIndex);
                collisionSwitch != mShapeInstance->mCollisionSwitches.end())
            {
                osg::NodePath* switchNodePath = getNodePathByRecordIndex(collisionSwitch->second);
                if (switchNodePath && !switchNodePath->empty()
                    && switchNodePath->back()->getNodeMask() == NifOsg::Loader::getIntersectionDisabledNodeMask())
                {
                    static const JPH::Vec3 disabledPosition(1.0e8f, 1.0e8f, 1.0e8f);
                    static const JPH::Quat disabledRotation = JPH::Quat::sIdentity();
                    if (subShapePosition != disabledPosition || subShapeRotation != disabledRotation)
                    {
                        compound->ModifyShape(shapeIndexUnsigned, disabledPosition, disabledRotation);
                        result = true;
                    }
                    continue;
                }
            }

            osg::Matrixf matrix = osg::computeLocalToWorld(*nodePath);
            osg::Vec3f scale = matrix.getScale();
            matrix.orthoNormalize(matrix);

            auto origin = Misc::Convert::toJolt<JPH::Vec3>(matrix.getTrans());
            auto rotation = Misc::Convert::toJolt(matrix.getRotate());

            const JPH::ScaledShape* scaledPtr = dynamic_cast<const JPH::ScaledShape*>(subShape.mShape.GetPtr());
            const bool isScaledSubshape = scaledPtr != nullptr;
            const JPH::Vec3 currentScale = isScaledSubshape ? scaledPtr->GetScale() : JPH::Vec3(1.0f, 1.0f, 1.0f);
            const JPH::Vec3 newScale = Misc::Convert::toJolt<JPH::Vec3>(scale);

            // In Jolt to change the scale requires creating a new ScaledShape and replacing
            // any position/origin change is also applied at the same time
            if (currentScale != newScale)
            {
                const JPH::Shape* baseSubshape = isScaledSubshape ? scaledPtr->GetInnerShape() : childShape.GetPtr();
                JPH::ScaledShape* newShape = new JPH::ScaledShape(baseSubshape, newScale);
                compound->ModifyShape(shapeIndexUnsigned, origin, rotation, newShape);
                result = true;
            }
            else if (subShapeRotation != rotation || origin != subShapePosition)
            {
                compound->ModifyShape(shapeIndexUnsigned, origin, rotation);
                result = true;
            }
        }
        return result;
    }

    bool Object::collidedWith(ScriptedCollisionType type) const
    {
        return mCollidedWith & type;
    }

    void Object::addCollision(ScriptedCollisionType type)
    {
        bool firstCollisionForThisFrame = false;
        {
            std::unique_lock<std::mutex> lock(mPositionMutex);
            firstCollisionForThisFrame = mCollidedWith == ScriptedCollisionType_None;
            mCollidedWith |= type;
        }

        if (firstCollisionForThisFrame)
        {
            std::unique_lock<std::mutex> lock(sCollidedObjectsMutex);
            sCollidedObjects.push_back(mPtr.mRef);
        }
    }

    void Object::resetCollisions()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mCollidedWith = ScriptedCollisionType_None;
    }

    std::vector<const MWWorld::LiveCellRefBase*> Object::consumeCollidedObjects()
    {
        std::unique_lock<std::mutex> lock(sCollidedObjectsMutex);
        auto result = std::move(sCollidedObjects);
        sCollidedObjects.clear();
        return result;
    }

    void Object::onContactAdded(
        const JPH::Body& withBody, const JPH::ContactManifold& inManifold, JPH::ContactSettings&)
    {
        if (!mDynamic || mPhysicsBody == nullptr)
            return;

        const JPH::ObjectLayer otherLayer = withBody.GetObjectLayer();
        if (otherLayer == Layers::HAND || otherLayer == Layers::SENSOR)
            return;

        const JPH::Vec3 vThis = mPhysicsBody->GetLinearVelocity();
        const JPH::Vec3 vOther = withBody.GetLinearVelocity();
        const JPH::Vec3 rel = vThis - vOther;
        const float speed = rel.Length();
        if (speed < sMinCollisionReportSpeed)
            return;

        JPH::Vec3 normal = inManifold.mWorldSpaceNormal;
        const osg::Vec3f toOther = Misc::Convert::toOsg(withBody.GetCenterOfMassPosition())
            - Misc::Convert::toOsg(mPhysicsBody->GetCenterOfMassPosition());
        osg::Vec3f osgNormal = Misc::Convert::toOsg(normal);
        if ((osgNormal * toOther) < 0.f)
            osgNormal = -osgNormal;

        const auto now = std::chrono::steady_clock::now();
        if (now - mLastPhysicsCollisionReport < sCollisionReportCooldown)
            return;
        mLastPhysicsCollisionReport = now;

        PhysicsCollisionEvent event;
        event.mObject = mPtr.mRef;
        if (PtrHolder* otherHolder = Misc::Convert::toPointerFromUserData<PtrHolder>(withBody.GetUserData()))
        {
            const MWWorld::Ptr otherPtr = otherHolder->getPtr();
            if (!otherPtr.isEmpty())
                event.mOther = otherPtr.mRef;
        }
        event.mPosition = Misc::Convert::toOsg(inManifold.mBaseOffset);
        event.mNormal = osgNormal;
        event.mSpeed = speed;
        event.mHitWater = otherLayer == Layers::WATER;

        std::unique_lock<std::mutex> lock(sPhysicsCollisionsMutex);
        for (PhysicsCollisionEvent& queued : sPhysicsCollisions)
        {
            if (queued.mObject == event.mObject)
            {
                if (event.mSpeed > queued.mSpeed)
                    queued = event;
                return;
            }
        }
        if (sPhysicsCollisions.size() < 128)
            sPhysicsCollisions.push_back(event);
    }

    std::vector<Object::PhysicsCollisionEvent> Object::consumePhysicsCollisions()
    {
        std::unique_lock<std::mutex> lock(sPhysicsCollisionsMutex);
        auto result = std::move(sPhysicsCollisions);
        sPhysicsCollisions.clear();
        return result;
    }
}
