#include "physicssystem.hpp"
#include "meshslicer.hpp"
#include "joltlayers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <utility>
#include <vector>

#include <osg/Depth>
#include <osg/Fog>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Material>
#include <osg/Math>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/PrimitiveSet>
#include <osg/Quat>
#include <osg/StateSet>
#include <osg/Stats>
#include <osg/Timer>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/MotionProperties.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/TaperedCylinderShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <Jolt/Physics/Collision/SimShapeFilter.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadacti.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loaddoor.hpp>
#include <components/esm3/loadgmst.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>
#include <components/physicshelpers/collisionobject.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/strings/conversion.hpp>
#include <components/resource/imagemanager.hpp>
#include <components/resource/physicsshapemanager.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/shader/shadervisitor.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/shadow.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/movement.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/player.hpp"

#include "../mwrender/joltdebugdraw.hpp"
#include "../mwrender/renderbin.hpp"
#include "../mwrender/vismask.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/refdata.hpp"

#include "actor.hpp"
#include "joltlayers.hpp"
#include "heightfield.hpp"
#include "movementsolver.hpp"
#include "mtphysics.hpp"
#include "object.hpp"
#include "projectile.hpp"
#include "water.hpp"

#include "joltcallbacks.hpp"
#include "joltfilters.hpp"
#include "joltlisteners.hpp"

using namespace JPH;

// Callback for traces
static void TraceImpl(const char* inFMT, ...)
{
    // Format the message
    va_list list;
    va_start(list, inFMT);
    char buffer[1024];
    vsnprintf(buffer, sizeof(buffer), inFMT, list);
    va_end(list);

    Log(Debug::Info) << "Jolt Trace: " << buffer;
}

#ifdef JPH_ENABLE_ASSERTS

// Callback for Jolt asserts
static bool AssertFailedImpl(const char* inExpression, const char* inMessage, const char* inFile, uint inLine)
{
    Log(Debug::Error) << "Jolt Assert: " << inFile << ":" << inLine << ": (" << inExpression << ") "
                      << (inMessage != nullptr ? inMessage : "");

    // Prevent breakpoint, better to log than exit/crash in debug mode usually
    // Jolt has a tendancy to complain about alot of things even if they work fine
    return true;
}

#endif

namespace
{
    class AlwaysCollideSimShapeFilter final : public JPH::SimShapeFilter
    {
    public:
        bool ShouldCollide(const JPH::Body&, const JPH::Shape*, const JPH::SubShapeID&, const JPH::Body&,
            const JPH::Shape*, const JPH::SubShapeID&) const override
        {
            return true;
        }
    };

    AlwaysCollideSimShapeFilter sSimShapeFilter;

    bool canSwordSliceObject(const MWWorld::ConstPtr& ptr)
    {
        if (ptr.isEmpty() || !Settings::physics().mSwordSlice)
            return false;
        if (ptr.getClass().isItem(ptr))
            return Settings::physics().mSwordSliceItems;
        const int type = ptr.getType();
        if (type == ESM::Static::sRecordId)
            return Settings::physics().mSwordSliceFurniture;
        if (type == ESM::Activator::sRecordId)
            return Settings::physics().mSwordSliceActivators;
        if (type == ESM::Container::sRecordId)
            return Settings::physics().mSwordSliceContainers;
        if (type == ESM::Door::sRecordId)
            return Settings::physics().mSwordSliceDoors;
        return false;
    }

    osg::Vec3f getVisualObjectScale(const osg::Node* baseNode, const MWWorld::ConstPtr& ptr)
    {
        if (const auto* pat = dynamic_cast<const SceneUtil::PositionAttitudeTransform*>(baseNode))
        {
            const osg::Vec3f& scale = pat->getScale();
            if (scale.x() != 0.f && scale.y() != 0.f && scale.z() != 0.f)
                return scale;
        }
        const float scale = ptr.isEmpty() ? 1.f : ptr.getCellRef().getScale();
        return osg::Vec3f(scale, scale, scale);
    }

    void applySliceShaders(Resource::ResourceSystem* resources, osg::Node* node)
    {
        if (!resources || !node || !resources->getSceneManager() || !resources->getImageManager())
            return;
        // recreateShaders() forbids mutating StateSets so it will not copy UV0 onto
        // extra units or build tangents. Slice geometry is unique, so allow it.
        osg::ref_ptr<Shader::ShaderVisitor> visitor
            = new Shader::ShaderVisitor(resources->getSceneManager()->getShaderManager(),
                *resources->getImageManager(), "objects");
        node->accept(*visitor);
    }

    void applyMeshPieceScale(MWPhysics::MeshPiece& piece, const osg::Vec3f& scale)
    {
        if (scale == osg::Vec3f(1.f, 1.f, 1.f))
            return;
        for (MWPhysics::SliceTriangle& tri : piece.mTriangles)
        {
            for (int i = 0; i < 3; ++i)
            {
                tri.v[i] = osg::componentMultiply(tri.v[i], scale);
                osg::Vec3f normal = osg::componentDivide(tri.n[i], scale);
                if (normal.normalize() > 0.f)
                    tri.n[i] = normal;
            }
        }
        piece.mCentroid = osg::componentMultiply(piece.mCentroid, scale);
        piece.mArea *= std::abs(scale.x() * scale.y());
    }

    float effectiveSwordSliceRange(const std::vector<osg::Vec3f>& hilts, const std::vector<osg::Vec3f>& tips)
    {
        float blade = 80.f;
        if (!hilts.empty() && hilts.size() == tips.size())
            blade = std::max(20.f, (tips.back() - hilts.back()).length());
        const float range = Settings::physics().mSwordSliceRange;
        return range <= 0.f ? blade : range;
    }

    float effectiveMaxSliceSize()
    {
        const float maxSize = Settings::physics().mSwordSliceMaxObjectSize;
        // 0 used to mean "follow slice range", which with range 0 is ~80 and skips
        // almost all furniture. Treat 0 as the furniture default instead.
        return maxSize > 0.f ? maxSize : 400.f;
    }

    osg::Vec3f sliceAimForward(const MWWorld::ConstPtr& actor, const osg::Vec3f&, const osg::Vec3f&)
    {
        const float yaw = actor.getRefData().getPosition().rot[2];
        osg::Vec3f forward = osg::Quat(yaw, osg::Vec3f(0.f, 0.f, -1.f)) * osg::Vec3f(0.f, 1.f, 0.f);
        forward.z() = 0.f;
        if (forward.normalize() < 1.0e-4f)
            forward = osg::Vec3f(0.f, 1.f, 0.f);
        return forward;
    }

    bool isInFrontOfPlayer(const osg::Vec3f& playerPos, const osg::Vec3f& forward, const osg::Vec3f& point)
    {
        osg::Vec3f delta = point - playerPos;
        delta.z() = 0.f;
        return delta * forward >= -8.f;
    }

    osg::Vec3f smoothDamp(const osg::Vec3f& current, const osg::Vec3f& target, osg::Vec3f& velocity, float smoothTime,
        float dt)
    {
        smoothTime = std::max(0.0001f, smoothTime);
        const float omega = 2.f / smoothTime;
        const float x = omega * dt;
        const float exp = 1.f / (1.f + x + 0.48f * x * x + 0.235f * x * x * x);
        const osg::Vec3f change = current - target;
        const osg::Vec3f temp = (velocity + change * omega) * dt;
        velocity = (velocity - temp * omega) * exp;
        return target + (change + temp) * exp;
    }

    float bodyHash01(JPH::BodyID id, std::uint32_t salt)
    {
        std::uint32_t h = id.GetIndexAndSequenceNumber() ^ salt;
        h *= 747796405u;
        h ^= h >> 16;
        h *= 277803737u;
        h ^= h >> 16;
        return static_cast<float>(h & 0xffffu) / 65535.f;
    }

    bool objectTouchesTerrain(const MWWorld::Ptr& object, const std::vector<MWPhysics::SliceTriangle>& triangles,
        const osg::Matrixd& localToWorld)
    {
        if (object.isEmpty() || !object.isInCell())
            return false;
        const MWWorld::CellStore* cell = object.getCell();
        if (!cell || !cell->isExterior() || !cell->getCell())
            return false;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        if (!world)
            return false;
        const ESM::RefId worldspace = cell->getCell()->getWorldSpace();
        constexpr float slop = 48.f;
        int hits = 0;
        for (const MWPhysics::SliceTriangle& tri : triangles)
        {
            for (int i = 0; i < 3; ++i)
            {
                const osg::Vec3f worldP = tri.v[i] * localToWorld;
                if (worldP.z() <= world->getTerrainHeightAt(worldP, worldspace) + slop)
                {
                    if (++hits >= 3)
                        return true;
                }
            }
        }
        return false;
    }

    std::function<float(const std::vector<MWPhysics::SliceTriangle>&)> makeTerrainRemainScore(
        const MWWorld::Ptr& object, const osg::Matrixd& localToWorld)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        if (!world || object.isEmpty() || !object.isInCell() || !object.getCell() || !object.getCell()->getCell())
            return {};
        const ESM::RefId worldspace = object.getCell()->getCell()->getWorldSpace();
        return [world, localToWorld, worldspace](const std::vector<MWPhysics::SliceTriangle>& tris) {
            float n = 0.f;
            for (const MWPhysics::SliceTriangle& tri : tris)
            {
                for (int i = 0; i < 3; ++i)
                {
                    const osg::Vec3f worldP = tri.v[i] * localToWorld;
                    if (worldP.z() <= world->getTerrainHeightAt(worldP, worldspace) + 48.f)
                        n += 1.f;
                }
            }
            return n;
        };
    }

    void simCollideBodyVsBody(const JPH::Body& inBody1, const JPH::Body& inBody2,
        JPH::Mat44Arg inCenterOfMassTransform1, JPH::Mat44Arg inCenterOfMassTransform2,
        JPH::CollideShapeSettings& ioCollideShapeSettings, JPH::CollideShapeCollector& ioCollector,
        const JPH::ShapeFilter& inShapeFilter)
    {
        // Sensors only need overlap information, so a single deepest hit is enough.
        if (inBody1.IsSensor() || inBody2.IsSensor())
        {
            JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> closestHitCollector;
            JPH::PhysicsSystem::sDefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1,
                inCenterOfMassTransform2, ioCollideShapeSettings, closestHitCollector, inShapeFilter);
            if (closestHitCollector.HadHit())
                ioCollector.AddHit(closestHitCollector.mHit);
            return;
        }

        JPH::PhysicsSystem::sDefaultSimCollideBodyVsBody(inBody1, inBody2, inCenterOfMassTransform1,
            inCenterOfMassTransform2, ioCollideShapeSettings, ioCollector, inShapeFilter);
    }

    constexpr std::array<JPH::ObjectLayer, 14> sRaycastObjectLayers = { MWPhysics::Layers::WORLD,
        MWPhysics::Layers::DOOR, MWPhysics::Layers::ACTOR, MWPhysics::Layers::HEIGHTMAP, MWPhysics::Layers::PROJECTILE,
        MWPhysics::Layers::WATER, MWPhysics::Layers::CAMERA_ONLY, MWPhysics::Layers::VISUAL_ONLY,
        MWPhysics::Layers::DYNAMIC_WORLD, MWPhysics::Layers::DEBRIS, MWPhysics::Layers::SENSOR, MWPhysics::Layers::HAND,
        MWPhysics::Layers::ACTOR_WORLD, MWPhysics::Layers::ITEM_MESH };

    int getQueryObjectMask(int mask, int group)
    {
        int result = 0;
        MWPhysics::JoltObjectLayerPairFilter layerPairFilter;

        for (const JPH::ObjectLayer objectLayer : sRaycastObjectLayers)
        {
            if ((mask & static_cast<int>(objectLayer)) == 0)
                continue;

            if (group != 0xff)
            {
                bool groupMatches = false;
                for (const JPH::ObjectLayer queryLayer : sRaycastObjectLayers)
                {
                    if ((group & static_cast<int>(queryLayer)) == 0)
                        continue;
                    if (layerPairFilter.ShouldCollide(queryLayer, objectLayer))
                    {
                        groupMatches = true;
                        break;
                    }
                }

                if (!groupMatches)
                    continue;
            }

            result |= static_cast<int>(objectLayer);
        }

        return result;
    }

    std::uint32_t getQueryBroadPhaseMask(int objectMask, const MWPhysics::JoltBPLayerInterface& bpLayerInterface)
    {
        std::uint32_t result = 0;
        for (const JPH::ObjectLayer objectLayer : sRaycastObjectLayers)
        {
            if ((objectMask & static_cast<int>(objectLayer)) == 0)
                continue;
            const JPH::BroadPhaseLayer broadphaseLayer = bpLayerInterface.GetBroadPhaseLayer(objectLayer);
            const auto broadPhaseLayerIndex = static_cast<std::uint32_t>(broadphaseLayer.GetValue());
            if (broadPhaseLayerIndex < 32)
                result |= 1u << broadPhaseLayerIndex;
        }

        return result;
    }

    void handleJump(const MWWorld::Ptr& ptr)
    {
        if (!ptr.getClass().isActor())
            return;
        if (ptr.getClass().getMovementSettings(ptr).mPosition[2] == 0)
            return;
        const bool isPlayer = (ptr == MWMechanics::getPlayer());
        // Advance acrobatics and set flag for GetPCJumping
        if (isPlayer)
        {
            ptr.getClass().skillUsageSucceeded(ptr, ESM::Skill::Acrobatics, ESM::Skill::Acrobatics_Jump);
            MWBase::Environment::get().getWorld()->getPlayer().setJumping(true);
        }

        // Decrease fatigue
        if (!isPlayer || !MWBase::Environment::get().getWorld()->getGodModeState())
        {
            const MWWorld::Store<ESM::GameSetting>& gmst
                = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
            const float fFatigueJumpBase = gmst.find("fFatigueJumpBase")->mValue.getFloat();
            const float fFatigueJumpMult = gmst.find("fFatigueJumpMult")->mValue.getFloat();
            const float normalizedEncumbrance = std::min(1.f, ptr.getClass().getNormalizedEncumbrance(ptr));
            const float fatigueDecrease = fFatigueJumpBase + normalizedEncumbrance * fFatigueJumpMult;
            MWMechanics::DynamicStat<float> fatigue = ptr.getClass().getCreatureStats(ptr).getFatigue();
            fatigue.setCurrent(fatigue.getCurrent() - fatigueDecrease);
            ptr.getClass().getCreatureStats(ptr).setFatigue(fatigue);
        }
        ptr.getClass().getMovementSettings(ptr).mPosition[2] = 0;
    }

}

namespace MWPhysics
{
    // If you take larger steps than 1 / 60th of a second you need to do multiple collision steps in order to keep the
    // simulation stable. Do 1 collision step per 1 / 60th of a second (round up).
    static const int cCollisionSteps = 1;

    // This is the max amount of rigid bodies that you can add to the physics system
    static const unsigned int cMaxBodies = 65536;

    // This determines how many mutexes to allocate to protect rigid bodies from concurrent access. Set it to 0 for the
    // default settings.
    static const unsigned int cNumBodyMutexes = 0;

    // This is the max amount of body pairs that can be queued at any time (the broad phase will detect overlapping
    // body pairs based on their bounding boxes and will insert them into a queue for the narrowphase). If you make this
    // buffer too small the queue will fill up and the broad phase jobs will start to do narrow phase work. This is
    // slightly less efficient.
    static const unsigned int cMaxBodyPairs = 65536;

    // This is the maximum size of the contact constraint buffer. If more contacts (collisions between bodies) are
    // detected than this number then these contacts will be ignored and bodies will start interpenetrating / fall
    // through the world.
    static const unsigned int cMaxContactConstraints = 10240;

    namespace
    {
        LockingPolicy detectLockingPolicy()
        {
            if (Settings::physics().mAsyncNumThreads < 1)
                return LockingPolicy::NoLocks;

            return LockingPolicy::AllowSharedLocks;
        }

        unsigned getNumThreads(LockingPolicy lockingPolicy)
        {
            switch (lockingPolicy)
            {
                case LockingPolicy::NoLocks:
                    return 0;
                case LockingPolicy::AllowSharedLocks:
                {
                    const int configuredThreads = Settings::physics().mAsyncNumThreads;
                    const unsigned requested = configuredThreads > 0 ? static_cast<unsigned>(configuredThreads) : 0u;
                    return std::min(requested, std::thread::hardware_concurrency());
                }
            }

            throw std::runtime_error("Unsupported LockingPolicy: "
                + std::to_string(static_cast<std::underlying_type_t<LockingPolicy>>(lockingPolicy)));
        }
    }

    PhysicsSystem::PhysicsSystem(Resource::ResourceSystem* resourceSystem, osg::ref_ptr<osg::Group> parentNode)
        : mShapeManager(
            std::make_unique<Resource::PhysicsShapeManager>(resourceSystem->getVFS(), resourceSystem->getSceneManager(),
                resourceSystem->getNifFileManager(), Settings::cells().mCacheExpiryDelay))
        , mResourceSystem(resourceSystem)
        , mDebugDrawEnabled(false)
        , mTimeAccum(0.0f)
        , mProjectileId(0)
        , mWaterHeight(0)
        , mWaterEnabled(false)
        , mParentNode(std::move(parentNode))
        , mPhysicsDt(1.f / 60.f)
    {
        mResourceSystem->addResourceManager(mShapeManager.get());

        // Register allocation hook and callbacks
        JPH::RegisterDefaultAllocator();
        JPH::Trace = TraceImpl;
        JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = AssertFailedImpl;)

        // Create a factory
        JPH::Factory::sInstance = new JPH::Factory();

        // Register all Jolt physics types
        JPH::RegisterTypes();

        // Mark this as main thread for profiling
        JPH_PROFILE_START("Main");

        // Check if a user decided to override a physics system FPS
        if (const char* env = getenv("OPENMW_PHYSICS_FPS"))
        {
            if (const auto physFramerate = Misc::StringUtils::toNumeric<float>(env);
                physFramerate.has_value() && *physFramerate > 0)
            {
                mPhysicsDt = 1.f / *physFramerate;
                Log(Debug::Warning) << "Warning: using custom physics framerate (" << *physFramerate << " FPS).";
            }
        }

        // We need a temp allocator for temporary allocations during the physics update.
        // Pre-allocatings 25 MB to avoid having to do allocations during the physics update.
        mMemoryAllocator = std::make_unique<JPH::TempAllocatorImpl>(25 * 1024 * 1024);

        // Now we can create the actual physics system.
        mPhysicsSystem.Init(cMaxBodies, cNumBodyMutexes, cMaxBodyPairs, cMaxContactConstraints, mBPLayerInterface,
            mObjectVsBPLayerFilter, mObjectVsObjectLayerFilter);
        mPhysicsSystem.SetSimShapeFilter(&sSimShapeFilter);
        mPhysicsSystem.SetSimCollideBodyVsBody(simCollideBodyVsBody);
        mPhysicsSystem.SetContactListener(&mContactListener);
        mPhysicsSystem.SetGravity(JPH::Vec3(0, 0, -Constants::GravityConst * Constants::UnitsPerMeter));

        // Debug helper
        mJoltDebugDrawer = std::make_unique<MWRender::JoltDebugDrawer>(mParentNode, &mPhysicsSystem, mDebugDrawEnabled);

        // Detect number of wanted async threads, if 0 then use single threaded job system
        unsigned numThreads = getNumThreads(detectLockingPolicy());
        if (numThreads > 0)
        {
            mPhysicsJobSystem
                = std::make_unique<JPH::JobSystemThreadPool>(cMaxPhysicsJobs, cMaxPhysicsBarriers, numThreads);
        }
        else
        {
            mPhysicsJobSystem = std::make_unique<JPH::JobSystemSingleThreaded>(cMaxPhysicsJobs);
        }

        // Create a job scheduler responsible for simulating the game world (actors etc)
        mTaskScheduler = std::make_unique<PhysicsTaskScheduler>(
            mPhysicsDt, &mPhysicsSystem, mJoltDebugDrawer.get(), mPhysicsJobSystem.get());
    }

    PhysicsSystem::~PhysicsSystem()
    {
        Log(Debug::Info) << "Destroying physics system...";

        mResourceSystem->removeResourceManager(mShapeManager.get());
        mWaterInstance.reset();
        destroyVRHandBodies();
        destroySliceDebris();
        if (mItemPhysicsDebugRoot && mParentNode)
            mParentNode->removeChild(mItemPhysicsDebugRoot);
        mItemPhysicsDebugGeom = nullptr;
        mItemPhysicsDebugRoot = nullptr;
        if (mHandForceDebugRoot && mParentNode)
            mParentNode->removeChild(mHandForceDebugRoot);
        mHandForceDebugGeom = nullptr;
        mHandForceDebugRoot = nullptr;
        mTaskScheduler->releaseSharedStates();
        mHeightFields.clear();
        mObjects.clear();
        mActors.clear();
        mProjectiles.clear();

        // Pre-emptive end jobs system
        mPhysicsJobSystem.reset();

        // Unregisters all types with the factory and cleans up the defaults
        UnregisterTypes();

        // Destroy the factory
        delete Factory::sInstance;
        Factory::sInstance = nullptr;

        // Signal to end profiling
        JPH_PROFILE_END();
    }

    Resource::PhysicsShapeManager* PhysicsSystem::getShapeManager()
    {
        return mShapeManager.get();
    }

    bool PhysicsSystem::toggleDebugRendering()
    {
        mDebugDrawEnabled = !mDebugDrawEnabled;

        mJoltDebugDrawer->setDebugMode(mDebugDrawEnabled);
        return mDebugDrawEnabled;
    }

    void PhysicsSystem::markAsNonSolid(const MWWorld::ConstPtr& ptr)
    {
        ObjectMap::iterator found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return;

        found->second->setSolid(false);
    }

    bool PhysicsSystem::isOnSolidGround(const MWWorld::Ptr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (!physactor || !physactor->getOnGround() || !physactor->getCollisionMode())
            return false;

        const auto obj = physactor->getStandingOnPtr();
        if (obj.isEmpty())
            return true; // assume standing on terrain (which is a non-object, so not collision tracked)

        ObjectMap::const_iterator foundObj = mObjects.find(obj.mRef);
        if (foundObj == mObjects.end())
            return false;

        if (!foundObj->second->isSolid())
            return false;

        return true;
    }

    // ## VR_PATCH BEGIN
    // VR still needs getHitContact for realistic combat
    std::pair<MWWorld::Ptr, osg::Vec3f> PhysicsSystem::getHitContact(const MWWorld::ConstPtr& actor,
        const osg::Vec3f& origin, const osg::Quat& orient, float queryDistance)
    {
        const int hitmask
            = Layers::WORLD | Layers::DOOR | Layers::HEIGHTMAP | Layers::ACTOR | Layers::ITEM_MESH;
        RayCastingResult result = castRay(origin, origin + (orient * osg::Vec3f(0.0f, queryDistance, 0.0f)), { actor },
            {}, hitmask, 0xff);

        if (result.mHit)
        {
            reportCollision(result.mHitPos, result.mHitNormal);
            return std::make_pair(result.mHitObject, result.mHitPos);
        }

        const MWWorld::Store<ESM::GameSetting>& store
            = MWBase::Environment::get().getWorld()->getStore().get<ESM::GameSetting>();

        const float angleXY = osg::DegreesToRadians(store.find("fCombatAngleXY")->mValue.getFloat() / 2.0f);
        const float angleZ = osg::DegreesToRadians(store.find("fCombatAngleZ")->mValue.getFloat() / 2.0f);
        const float halfHeight = queryDistance * 0.5f;
        const float bottomRadius = std::max(1.f, std::tan(angleXY) * queryDistance);
        JPH::TaperedCylinderShapeSettings cylinderSettings(halfHeight, 0.01f, bottomRadius);
        const JPH::ShapeRefC cylinder = cylinderSettings.Create().Get();
        if (cylinder == nullptr)
            return std::make_pair(MWWorld::Ptr(), osg::Vec3f());

        const float zScale = angleXY > 1e-4f ? (angleZ / angleXY) : 1.f;
        const JPH::Vec3 scale(1.f, 1.f, zScale);
        const osg::Vec3f center = origin + (orient * osg::Vec3f(0.0f, queryDistance * 0.5f, 0.0f));
        const JPH::RMat44 transform = JPH::RMat44::sRotationTranslation(
            Misc::Convert::toJolt(orient), Misc::Convert::toJolt<JPH::RVec3>(center));

        JPH::BodyID me;
        if (const Actor* physactor = getActor(actor))
            me = physactor->getPhysicsBody();

        class ClosestNotMeCollector final : public JPH::CollideShapeCollector
        {
        public:
            ClosestNotMeCollector(const JPH::PhysicsSystem* system, JPH::BodyID self, const osg::Vec3f& queryOrigin)
                : mSystem(system)
                , mMe(self)
                , mOrigin(queryOrigin)
            {
            }

            void AddHit(const JPH::CollideShapeResult& inResult) override
            {
                if (inResult.mBodyID2 == mMe)
                    return;

                const osg::Vec3f point = Misc::Convert::toOsg(inResult.mContactPointOn2);
                const float dist = (point - mOrigin).length2();
                if (dist >= mBestDist)
                    return;

                JPH::BodyLockRead lock(mSystem->GetBodyLockInterfaceNoLock(), inResult.mBodyID2);
                if (!lock.Succeeded())
                    return;

                const JPH::Body& body = lock.GetBody();
                if (body.IsSensor())
                    return;

                PtrHolder* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData());
                if (!holder)
                    return;

                mBestDist = dist;
                mHolder = holder;
                mPoint = point;
                mNormal = Misc::Convert::toOsg(inResult.mPenetrationAxis.Normalized());
            }

            const JPH::PhysicsSystem* mSystem;
            JPH::BodyID mMe;
            osg::Vec3f mOrigin;
            float mBestDist = std::numeric_limits<float>::max();
            PtrHolder* mHolder = nullptr;
            osg::Vec3f mPoint;
            osg::Vec3f mNormal;
        };

        const int queryObjectMask = getQueryObjectMask(hitmask, 0xff);
        if (queryObjectMask == 0)
            return std::make_pair(MWWorld::Ptr(), osg::Vec3f());

        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(queryObjectMask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
            return std::make_pair(MWWorld::Ptr(), osg::Vec3f());

        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);
        ClosestNotMeCollector collector(&mPhysicsSystem, me, origin);

        JPH::CollideShapeSettings settings;
        settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideWithAll;
        settings.mBackFaceMode = JPH::EBackFaceMode::IgnoreBackFaces;
        mPhysicsSystem.GetNarrowPhaseQuery().CollideShape(
            cylinder, scale, transform, settings, JPH::RVec3::sZero(), collector, broadphaseLayerFilter,
            objectLayerFilter);

        if (collector.mHolder)
        {
            reportCollision(collector.mPoint, collector.mNormal);
            return std::make_pair(collector.mHolder->getPtr(), collector.mPoint);
        }
        return std::make_pair(MWWorld::Ptr(), osg::Vec3f());
    }
    // ## VR_PATCH END

    std::vector<std::pair<MWWorld::Ptr, osg::Vec3f>> PhysicsSystem::collectSliceHits(
        const MWWorld::ConstPtr& actor, const std::vector<osg::Vec3f>& hilts, const std::vector<osg::Vec3f>& tips) const
    {
        std::vector<std::pair<MWWorld::Ptr, osg::Vec3f>> hits;
        if (!Settings::physics().mSwordSlice || hilts.empty() || hilts.size() != tips.size())
            return hits;

        const int hitmask = Layers::WORLD | Layers::ITEM_MESH | Layers::DYNAMIC_WORLD;
        const int queryObjectMask = getQueryObjectMask(hitmask, 0xff);
        if (queryObjectMask == 0)
            return hits;
        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(queryObjectMask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
            return hits;

        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);
        JoltTargetBodiesFilter bodyFilter;
        if (const Actor* physactor = getActor(actor))
            bodyFilter.IgnoreBody(physactor->getPhysicsBody());

        JPH::RayCastSettings raySettings;
        raySettings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;

        std::map<const MWWorld::LiveCellRefBase*, std::pair<MWWorld::Ptr, osg::Vec3f>> unique;

        auto castSegment = [&](const osg::Vec3f& from, const osg::Vec3f& to) {
            if ((to - from).length2() < 1.0e-4f)
                return;
            JPH::RRayCast ray(Misc::Convert::toJolt<JPH::RVec3>(from), Misc::Convert::toJolt<JPH::Vec3>(to - from));
            JPH::AllHitCollisionCollector<JPH::CastRayCollector> collector;
            mPhysicsSystem.GetNarrowPhaseQuery().CastRay(
                ray, raySettings, collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
            for (const JPH::RayCastResult& hit : collector.mHits)
            {
                JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), hit.mBodyID);
                if (!lock.Succeeded())
                    continue;
                PtrHolder* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(lock.GetBody().GetUserData());
                if (!holder)
                    continue;
                MWWorld::Ptr ptr = holder->getPtr();
                if (!canSwordSliceObject(ptr))
                    continue;
                const osg::Vec3f point = Misc::Convert::toOsg(ray.GetPointOnRay(hit.mFraction));
                unique.emplace(ptr.mRef, std::make_pair(ptr, point));
            }
        };

        for (size_t i = 0; i < hilts.size(); ++i)
        {
            castSegment(hilts[i], tips[i]);
            if (i > 0)
            {
                castSegment(tips[i - 1], tips[i]);
                castSegment(hilts[i - 1], hilts[i]);
            }
        }

        const float range = effectiveSwordSliceRange(hilts, tips);
        if (hilts.size() >= 2)
        {
            osg::Vec3f blade = tips.back() - hilts.back();
            osg::Vec3f swing = tips.back() - tips.front();
            if (swing.length2() < 25.f)
                swing = hilts.back() - hilts.front();
            osg::Vec3f planeNormal = swing ^ blade;
            if (planeNormal.normalize() < 1.0e-4f)
                planeNormal = blade ^ osg::Vec3f(0.f, 0.f, 1.f);
            if (planeNormal.normalize() >= 1.0e-4f)
            {
                const osg::Vec3f planePoint = hilts.back();
                const osg::Vec3f playerPos = actor.getRefData().getPosition().asVec3();
                const osg::Vec3f aimForward = sliceAimForward(actor, hilts.back(), tips.back());
                const float range2 = range * range;
                const JPH::Vec3 planeN = Misc::Convert::toJolt<JPH::Vec3>(planeNormal);
                const JPH::Vec3 planeP = Misc::Convert::toJolt<JPH::Vec3>(planePoint);

                for (const auto& [ref, object] : mObjects)
                {
                    if (!object || unique.find(ref) != unique.end())
                        continue;
                    MWWorld::Ptr ptr = object->getPtr();
                    if (!canSwordSliceObject(ptr) || object->isAnimated())
                        continue;

                    JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), object->getPhysicsBody());
                    if (!lock.Succeeded())
                        continue;
                    const JPH::AABox box = lock.GetBody().GetWorldSpaceBounds();
                    const JPH::Vec3 playerJ = Misc::Convert::toJolt<JPH::Vec3>(playerPos);
                    const JPH::Vec3 closest(std::clamp(playerJ.GetX(), box.mMin.GetX(), box.mMax.GetX()),
                        std::clamp(playerJ.GetY(), box.mMin.GetY(), box.mMax.GetY()),
                        std::clamp(playerJ.GetZ(), box.mMin.GetZ(), box.mMax.GetZ()));
                    if ((closest - playerJ).LengthSq() > range2)
                        continue;

                    const JPH::Vec3 center = (box.mMin + box.mMax) * 0.5f;
                    const JPH::Vec3 extent = (box.mMax - box.mMin) * 0.5f;
                    const float planeDist = (center - planeP).Dot(planeN);
                    const float projected = extent.Abs().Dot(planeN.Abs());
                    if (std::abs(planeDist) > projected)
                        continue;

                    JPH::Vec3 onPlane = center - planeN * planeDist;
                    onPlane.SetX(std::clamp(onPlane.GetX(), box.mMin.GetX(), box.mMax.GetX()));
                    onPlane.SetY(std::clamp(onPlane.GetY(), box.mMin.GetY(), box.mMax.GetY()));
                    onPlane.SetZ(std::clamp(onPlane.GetZ(), box.mMin.GetZ(), box.mMax.GetZ()));
                    const osg::Vec3f hitPoint = Misc::Convert::toOsg(onPlane);
                    if (!isInFrontOfPlayer(playerPos, aimForward, hitPoint)
                        && !isInFrontOfPlayer(playerPos, aimForward, Misc::Convert::toOsg(center)))
                        continue;
                    unique.emplace(ref, std::make_pair(ptr, hitPoint));
                }
            }
        }

        const osg::Vec3f playerPos = actor.getRefData().getPosition().asVec3();
        const osg::Vec3f aimForward = sliceAimForward(actor, hilts.back(), tips.back());
        hits.reserve(unique.size());
        for (auto& [_, hit] : unique)
        {
            if (!isInFrontOfPlayer(playerPos, aimForward, hit.second))
                continue;
            hits.push_back(std::move(hit));
        }
        return hits;
    }

    RayCastingResult PhysicsSystem::castRay(const osg::Vec3f& from, const osg::Vec3f& to,
        const std::vector<MWWorld::ConstPtr>& ignore, const std::vector<MWWorld::Ptr>& targets, int mask,
        int group) const
    {
        if (from == to)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }

        JoltTargetBodiesFilter bodyFilter;

        for (const auto& ptr : ignore)
        {
            if (!ptr.isEmpty())
            {
                const Actor* actor = getActor(ptr);
                if (actor)
                    bodyFilter.IgnoreBody(actor->getPhysicsBody());
                else
                {
                    const Object* object = getObject(ptr);
                    if (object)
                        bodyFilter.IgnoreBody(object->getPhysicsBody());
                }
            }
        }

        if (!targets.empty())
        {
            for (const MWWorld::Ptr& target : targets)
            {
                const Actor* actor = getActor(target);
                if (actor)
                    bodyFilter.PushTarget(actor->getPhysicsBody());
            }
        }

        JPH::RVec3 rayOrigin = Misc::Convert::toJolt<JPH::RVec3>(from);
        auto diff = to - from;
        JPH::RRayCast ray(rayOrigin, Misc::Convert::toJolt<JPH::Vec3>(diff));

        const int queryObjectMask = getQueryObjectMask(mask, group);
        if (queryObjectMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }

        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(queryObjectMask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }
        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);

        // Cast ray and return closest hit
        JPH::RayCastResult ioHit;
        const bool didRayHit = mPhysicsSystem.GetNarrowPhaseQuery().CastRay(
            ray, ioHit, broadphaseLayerFilter, objectLayerFilter, bodyFilter);

        RayCastingResult result;
        result.mHit = didRayHit;
        if (result.mHit)
        {
            auto outPosition = ray.GetPointOnRay(ioHit.mFraction);
            result.mHitPos = Misc::Convert::toOsg(outPosition);
            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), ioHit.mBodyID);
            if (lock.Succeeded())
            {
                const JPH::Body& hitBody = lock.GetBody();
                result.mHitNormal
                    = Misc::Convert::toOsg(hitBody.GetWorldSpaceSurfaceNormal(ioHit.mSubShapeID2, outPosition));

                PtrHolder* ptrHolder = Misc::Convert::toPointerFromUserData<PtrHolder>(hitBody.GetUserData());
                if (ptrHolder)
                    result.mHitObject = ptrHolder->getPtr();
            }
        }
        return result;
    }

    RayCastingResult PhysicsSystem::castSphere(
        const osg::Vec3f& from, const osg::Vec3f& to, float radius, int mask, int group) const
    {
        JPH::SphereShape sphere(radius);
        sphere.SetEmbedded();

        JPH::RMat44 transFrom = JPH::RMat44::sIdentity();
        transFrom.SetTranslation(Misc::Convert::toJolt<JPH::RVec3>(from));

        JPH::ShapeCastSettings settings;
        settings.mUseShrunkenShapeAndConvexRadius = true;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
        settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;

        JPH::Vec3 scale = JPH::Vec3::sReplicate(1.0f);
        JPH::RShapeCast shapeCast(&sphere, scale, transFrom, Misc::Convert::toJolt<JPH::Vec3>(to - from));

        const int queryObjectMask = getQueryObjectMask(mask, group);
        if (queryObjectMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }

        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(queryObjectMask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
        {
            RayCastingResult result;
            result.mHit = false;
            return result;
        }
        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);

        ClosestConvexResultCallback callback(transFrom.GetTranslation());
        mPhysicsSystem.GetNarrowPhaseQuery().CastShape(
            shapeCast, settings, transFrom.GetTranslation(), callback, broadphaseLayerFilter, objectLayerFilter);

        RayCastingResult result;
        result.mHit = callback.hasHit();
        if (result.mHit)
        {
            result.mHitPos = callback.mHitPointWorld;
            result.mHitNormal = Misc::Convert::toOsg(callback.mHitNormalWorld);
            if (auto* ptrHolder = static_cast<PtrHolder*>(mTaskScheduler->getUserPointer(callback.mHitCollisionObject)))
                result.mHitObject = ptrHolder->getPtr();
        }
        return result;
    }

    bool PhysicsSystem::getLineOfSight(const MWWorld::ConstPtr& actor1, const MWWorld::ConstPtr& actor2) const
    {
        if (actor1 == actor2)
            return true;

        const auto it1 = mActors.find(actor1.mRef);
        const auto it2 = mActors.find(actor2.mRef);
        if (it1 == mActors.end() || it2 == mActors.end())
            return false;

        return mTaskScheduler->getLineOfSight(it1->second, it2->second);
    }

    bool PhysicsSystem::isOnGround(const MWWorld::Ptr& actor)
    {
        Actor* physactor = getActor(actor);
        return physactor && physactor->getOnGround() && physactor->getCollisionMode();
    }

    bool PhysicsSystem::canMoveToWaterSurface(const MWWorld::ConstPtr& actor, const float waterlevel)
    {
        const auto* physactor = getActor(actor);
        return physactor && physactor->canMoveToWaterSurface(waterlevel, &mPhysicsSystem);
    }

    osg::Vec3f PhysicsSystem::getHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::Vec3f PhysicsSystem::getOriginalHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        if (const Actor* physactor = getActor(actor))
            return physactor->getOriginalHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::Vec3f PhysicsSystem::getRenderingHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getRenderingHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::BoundingBox PhysicsSystem::getBoundingBox(const MWWorld::ConstPtr& object) const
    {
        const Object* physobject = getObject(object);
        if (!physobject)
            return osg::BoundingBox();

        JPH::BodyID bodyId = physobject->getPhysicsBody();
        if (bodyId.IsInvalid())
            return osg::BoundingBox();

        JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), bodyId);
        if (!lock.Succeeded())
            return osg::BoundingBox();

        const JPH::Body& body = lock.GetBody();

        // Get body world space translation + shape local space bound
        osg::Vec3f translation = Misc::Convert::toOsg(body.GetCenterOfMassTransform().GetTranslation());
        JPH::AABox bounds = body.GetShape()->GetLocalBounds();

        // Convert local space bounds to world space
        osg::Vec3f min = osg::Vec3f(bounds.mMin.GetX(), bounds.mMin.GetY(), bounds.mMin.GetZ()) + translation;
        osg::Vec3f max = osg::Vec3f(bounds.mMax.GetX(), bounds.mMax.GetY(), bounds.mMax.GetZ()) + translation;

        return osg::BoundingBox(min, max);
    }

    osg::Vec3f PhysicsSystem::getCollisionObjectPosition(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getCollisionObjectPosition();
        else
            return osg::Vec3f();
    }

    std::vector<ContactPoint> PhysicsSystem::getCollisionsPoints(
        const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const
    {
        JPH::BodyID me;

        auto found = mObjects.find(ptr.mRef);
        if (found != mObjects.end())
            me = found->second->getPhysicsBody();
        else
            return {};

        if (me.IsInvalid())
            return {};

        JPH::ShapeRefC shape;
        JPH::RMat44 transform;

        // Scoped lock so we can read then discard
        {
            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), me);
            if (!lock.Succeeded())
                return {};

            const JPH::Body& body = lock.GetBody();
            transform = body.GetCenterOfMassTransform();
            shape = body.GetShape();
        }

        // This sets layer filters to avoid collisions with static geometry in those cases, and allows with
        // actors->actors etc if needed this is important to prevent Jolt comlaining that two triangle mesh shapes
        // cannot collide
        const JPH::ObjectLayer collisionLayer = static_cast<JPH::ObjectLayer>(
            std::clamp(collisionGroup, 0, static_cast<int>(std::numeric_limits<JPH::ObjectLayer>::max())));
        JPH::DefaultBroadPhaseLayerFilter broadphaseLayerFilter
            = mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(collisionLayer);
        MaskedObjectLayerFilter objectLayerFilter(collisionMask);

        JPH::CollideShapeSettings settings;
        settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideWithAll;
        settings.mBackFaceMode = JPH::EBackFaceMode::IgnoreBackFaces;
        settings.mCollectFacesMode = JPH::ECollectFacesMode::NoFaces;

        // WARNING: you cannot collide mesh->mesh shapes in Jolt, so this should filter to avoid that (only collide with
        // actors etc)
        auto scale = JPH::Vec3::sReplicate(1.0f);
        ContactTestResultCallback resultCallback(&mPhysicsSystem, me);
        mPhysicsSystem.GetNarrowPhaseQuery().CollideShape(shape, scale, transform, settings, JPH::RVec3::sZero(),
            resultCallback, broadphaseLayerFilter, objectLayerFilter);
        return resultCallback.mResult;
    }

    std::vector<MWWorld::Ptr> PhysicsSystem::getCollisions(
        const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const
    {
        std::vector<MWWorld::Ptr> actors;
        for (auto& [actor, point, normal] : getCollisionsPoints(ptr, collisionGroup, collisionMask))
            actors.emplace_back(actor);
        return actors;
    }

    osg::Vec3f PhysicsSystem::traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, float maxHeight)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found == mActors.end())
            return ptr.getRefData().getPosition().asVec3();
        return MovementSolver::traceDown(ptr, position, found->second.get(), &mPhysicsSystem, maxHeight);
    }

    void PhysicsSystem::optimize()
    {
        mPhysicsSystem.OptimizeBroadPhase();
    }

    void PhysicsSystem::addHeightField(
        const float* heights, int x, int y, int size, int verts, float minH, float maxH, const osg::Object* holdObject)
    {
        mHeightFields[std::make_pair(x, y)]
            = std::make_unique<HeightField>(heights, x, y, size, verts, minH, maxH, holdObject, mTaskScheduler.get());
    }

    void PhysicsSystem::removeHeightField(int x, int y)
    {
        HeightFieldMap::iterator heightfield = mHeightFields.find(std::make_pair(x, y));
        if (heightfield != mHeightFields.end())
            mHeightFields.erase(heightfield);
    }

    const HeightField* PhysicsSystem::getHeightField(int x, int y) const
    {
        const auto heightField = mHeightFields.find(std::make_pair(x, y));
        if (heightField == mHeightFields.end())
            return nullptr;
        return heightField->second.get();
    }

    void PhysicsSystem::addObject(
        const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation, int collisionType)
    {
        if (ptr.mRef->mData.mPhysicsPostponed)
            return;

        const bool dynamic = collisionType == Layers::DYNAMIC_WORLD;
        osg::ref_ptr<Resource::PhysicsShapeInstance> shapeInstance;
        if (!mesh.empty())
        {
            VFS::Path::Normalized animationMesh(mesh);
            if (ptr.getClass().useAnim())
                animationMesh = Misc::ResourceHelpers::correctActorModelPath(mesh, mResourceSystem->getVFS());
            shapeInstance = mShapeManager->getInstance(animationMesh);
        }
        if (!dynamic && (!shapeInstance || !shapeInstance->mCollisionShape))
        {
            return;
        }

        assert(!getObject(ptr));

        // Override collision type based on shape content. Dynamic inventory items keep their layer.
        if (!dynamic && shapeInstance)
        {
            switch (shapeInstance->mVisualCollisionType)
            {
                case Resource::VisualCollisionType::None:
                    break;
                case Resource::VisualCollisionType::Default:
                    collisionType = Layers::VISUAL_ONLY;
                    break;
                case Resource::VisualCollisionType::Camera:
                    collisionType = Layers::CAMERA_ONLY;
                    break;
            }
        }

        auto obj = std::make_shared<Object>(ptr, shapeInstance, rotation, collisionType, mTaskScheduler.get());
        mObjects.emplace(ptr.mRef, obj);

        if (obj->isAnimated())
            mAnimatedObjects.emplace(obj.get(), false);
    }

    void PhysicsSystem::remove(const MWWorld::Ptr& ptr)
    {
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            mAnimatedObjects.erase(foundObject->second.get());

            mObjects.erase(foundObject);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            mActors.erase(foundActor);
        }
    }

    void PhysicsSystem::removeProjectile(const int projectileId)
    {
        ProjectileMap::iterator foundProjectile = mProjectiles.find(projectileId);
        if (foundProjectile != mProjectiles.end())
            mProjectiles.erase(foundProjectile);
    }

    void PhysicsSystem::updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated)
    {
        if (auto foundObject = mObjects.find(old.mRef); foundObject != mObjects.end())
            foundObject->second->updatePtr(updated);
        else if (auto foundActor = mActors.find(old.mRef); foundActor != mActors.end())
            foundActor->second->updatePtr(updated);

        for (auto& [_, actor] : mActors)
        {
            if (actor->getStandingOnPtr() == old)
                actor->setStandingOnPtr(updated);
        }

        for (auto& [_, projectile] : mProjectiles)
        {
            if (projectile->getCaster() == old)
                projectile->setCaster(updated);
        }
    }

    Actor* PhysicsSystem::getActor(const MWWorld::Ptr& ptr)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            return found->second.get();
        return nullptr;
    }

    const Actor* PhysicsSystem::getActor(const MWWorld::ConstPtr& ptr) const
    {
        ActorMap::const_iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            return found->second.get();
        return nullptr;
    }

    const Object* PhysicsSystem::getObject(const MWWorld::ConstPtr& ptr) const
    {
        ObjectMap::const_iterator found = mObjects.find(ptr.mRef);
        if (found != mObjects.end())
            return found->second.get();
        return nullptr;
    }

    Object* PhysicsSystem::getObject(const MWWorld::Ptr& ptr)
    {
        ObjectMap::iterator found = mObjects.find(ptr.mRef);
        if (found != mObjects.end())
            return found->second.get();
        return nullptr;
    }

    bool PhysicsSystem::sliceWorldObject(const MWWorld::Ptr& object, const osg::Vec3f& planePoint,
        const osg::Vec3f& planeNormal, const osg::Vec3f& impulse)
    {
        if (object.isEmpty() || !mTaskScheduler || !canSwordSliceObject(object))
            return false;
        if (Settings::physics().mSwordSliceDelay > 1.0e-3f)
        {
            enqueueSliceCut(object, planePoint, planeNormal, impulse);
            return true;
        }
        return applySliceWorldObjectCuts(object, { planePoint }, { planeNormal }, impulse);
    }

    void PhysicsSystem::enqueueSliceCut(const MWWorld::Ptr& object, const osg::Vec3f& planePoint,
        const osg::Vec3f& planeNormal, const osg::Vec3f& impulse)
    {
        if (mPendingSliceCuts.size() >= 32)
            return;
        if (mPendingSliceCuts.empty())
            mPendingSliceStart = osg::Timer::instance()->tick();
        PendingSliceCut cut;
        cut.mObject = object;
        cut.mPlanePoint = planePoint;
        cut.mPlaneNormal = planeNormal;
        cut.mImpulse = impulse;
        cut.mQueuedTick = osg::Timer::instance()->tick();
        mPendingSliceCuts.push_back(std::move(cut));
    }

    void PhysicsSystem::enqueueDebrisSliceCut(const JPH::BodyID& body, const osg::Vec3f& planePoint,
        const osg::Vec3f& planeNormal, const osg::Vec3f& impulse)
    {
        if (body.IsInvalid() || mPendingSliceCuts.size() >= 32)
            return;
        const osg::Timer_t now = osg::Timer::instance()->tick();
        for (const PendingSliceCut& existing : mPendingSliceCuts)
        {
            if (existing.mDebrisBody != body)
                continue;
            if (osg::Timer::instance()->delta_s(existing.mQueuedTick, now) < 0.15)
                return;
        }
        if (mPendingSliceCuts.empty())
            mPendingSliceStart = now;
        PendingSliceCut cut;
        cut.mDebrisBody = body;
        cut.mPlanePoint = planePoint;
        cut.mPlaneNormal = planeNormal;
        cut.mImpulse = impulse;
        cut.mQueuedTick = now;
        mPendingSliceCuts.push_back(std::move(cut));
    }

    void PhysicsSystem::flushPendingSlices(bool force)
    {
        if (mPendingSliceCuts.empty())
            return;
        const float delay = Settings::physics().mSwordSliceDelay;
        if (!force && delay > 1.0e-3f
            && osg::Timer::instance()->delta_s(mPendingSliceStart, osg::Timer::instance()->tick()) < delay)
            return;

        std::vector<PendingSliceCut> cuts = std::move(mPendingSliceCuts);
        mPendingSliceCuts.clear();
        mPendingSliceStart = 0;

        struct ObjectBurst
        {
            MWWorld::Ptr mObject;
            std::vector<osg::Vec3f> mPoints;
            std::vector<osg::Vec3f> mNormals;
            osg::Vec3f mImpulse;
        };
        std::vector<ObjectBurst> objects;
        struct DebrisBurst
        {
            JPH::BodyID mBody;
            std::vector<osg::Vec3f> mPoints;
            std::vector<osg::Vec3f> mNormals;
            osg::Vec3f mImpulse;
        };
        std::vector<DebrisBurst> debrisBursts;

        for (PendingSliceCut& cut : cuts)
        {
            if (!cut.mObject.isEmpty())
            {
                ObjectBurst* burst = nullptr;
                for (ObjectBurst& existing : objects)
                {
                    if (existing.mObject.mRef == cut.mObject.mRef)
                    {
                        burst = &existing;
                        break;
                    }
                }
                if (!burst)
                {
                    objects.push_back({ cut.mObject, {}, {}, cut.mImpulse });
                    burst = &objects.back();
                }
                burst->mPoints.push_back(cut.mPlanePoint);
                burst->mNormals.push_back(cut.mPlaneNormal);
                burst->mImpulse = cut.mImpulse;
                continue;
            }
            if (cut.mDebrisBody.IsInvalid())
                continue;
            DebrisBurst* burst = nullptr;
            for (DebrisBurst& existing : debrisBursts)
            {
                if (existing.mBody == cut.mDebrisBody)
                {
                    burst = &existing;
                    break;
                }
            }
            if (!burst)
            {
                debrisBursts.push_back({ cut.mDebrisBody, {}, {}, cut.mImpulse });
                burst = &debrisBursts.back();
            }
            burst->mPoints.push_back(cut.mPlanePoint);
            burst->mNormals.push_back(cut.mPlaneNormal);
            burst->mImpulse = cut.mImpulse;
        }

        for (ObjectBurst& burst : objects)
            applySliceWorldObjectCuts(burst.mObject, burst.mPoints, burst.mNormals, burst.mImpulse);

        for (DebrisBurst& burst : debrisBursts)
        {
            SliceDebris* found = nullptr;
            for (SliceDebris& piece : mSliceDebris)
            {
                if (piece.mBody && piece.mBody->GetID() == burst.mBody)
                {
                    found = &piece;
                    break;
                }
            }
            if (!found)
                continue;
            osg::Vec3f extraVel;
            if (mTaskScheduler)
                extraVel = Misc::Convert::toOsg(
                    mTaskScheduler->getBodyInterface().GetLinearVelocity(found->mBody->GetID()));
            SliceDebris original = std::move(*found);
            const size_t foundIndex = static_cast<size_t>(found - mSliceDebris.data());
            mSliceDebris.erase(mSliceDebris.begin() + static_cast<std::ptrdiff_t>(foundIndex));
            if (!applySliceDebrisCuts(original, burst.mPoints, burst.mNormals, burst.mImpulse, extraVel))
                mSliceDebris.push_back(std::move(original));
        }
    }

    bool PhysicsSystem::applySliceWorldObjectCuts(const MWWorld::Ptr& object,
        const std::vector<osg::Vec3f>& planePoints, const std::vector<osg::Vec3f>& planeNormals,
        const osg::Vec3f& impulse)
    {
        if (object.isEmpty() || !mTaskScheduler || !canSwordSliceObject(object) || planePoints.empty()
            || planePoints.size() != planeNormals.size())
            return false;

        Object* physObject = getObject(object);
        if (!physObject || physObject->isAnimated())
            return false;

        osg::Node* baseNode = object.getRefData().getBaseNode();
        if (!baseNode)
            return false;

        const osg::NodePathList paths = baseNode->getParentalNodePaths();
        if (paths.empty())
            return false;
        const osg::Matrixd localToWorld = osg::computeLocalToWorld(paths.front());
        const osg::Matrixd worldToLocal = osg::Matrixd::inverse(localToWorld);

        std::vector<SliceTriangle> triangles = collectLocalTriangles(*baseNode);
        const bool sliceItem = object.getClass().isItem(object) || physObject->isDynamic();
        if (triangles.size() < (sliceItem ? 1u : 4u))
            return false;

        osg::Vec3f minP(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
            std::numeric_limits<float>::max());
        osg::Vec3f maxP(-minP.x(), -minP.y(), -minP.z());
        for (const SliceTriangle& tri : triangles)
        {
            for (int i = 0; i < 3; ++i)
            {
                minP.x() = std::min(minP.x(), tri.v[i].x());
                minP.y() = std::min(minP.y(), tri.v[i].y());
                minP.z() = std::min(minP.z(), tri.v[i].z());
                maxP.x() = std::max(maxP.x(), tri.v[i].x());
                maxP.y() = std::max(maxP.y(), tri.v[i].y());
                maxP.z() = std::max(maxP.z(), tri.v[i].z());
            }
        }
        const osg::Vec3f objectScale = getVisualObjectScale(baseNode, object);
        const float maxObjectSize = effectiveMaxSliceSize();
        if (osg::componentMultiply(maxP - minP, objectScale).length() > maxObjectSize)
            return false;

        std::vector<osg::Vec3f> localPoints;
        std::vector<osg::Vec3f> localNormals;
        localPoints.reserve(planePoints.size());
        localNormals.reserve(planeNormals.size());
        for (size_t i = 0; i < planePoints.size(); ++i)
        {
            osg::Vec3f localNormal = osg::Matrixd::transform3x3(planeNormals[i], worldToLocal);
            if (localNormal.normalize() < 1.0e-4f)
                continue;
            localPoints.push_back(planePoints[i] * worldToLocal);
            localNormals.push_back(localNormal);
        }
        if (localPoints.empty())
            return false;

        const float minArea = sliceItem ? 2.f : 40.f;
        std::function<float(const std::vector<SliceTriangle>&)> remainScore;
        if (!sliceItem && objectTouchesTerrain(object, triangles, localToWorld))
            remainScore = makeTerrainRemainScore(object, localToWorld);
        SliceResult sliced = sliceMeshPlanes(
            triangles, localPoints, localNormals, minArea, minArea, remainScore);
        if (!sliced.mDidCut || sliced.mRemainder.mTriangles.size() < (sliceItem ? 1u : 4u))
        {
            Log(Debug::Verbose) << "Slice skipped for '" << object.getCellRef().getRefId()
                                << "' cut=" << sliced.mDidCut
                                << " remainderTris=" << sliced.mRemainder.mTriangles.size()
                                << " debris=" << sliced.mDebris.size();
            return false;
        }

        hideOriginalDrawables(*baseNode);
        osg::ref_ptr<osg::Geode> remainderGeode = meshPieceToGeode(sliced.mRemainder);
        remainderGeode->setNodeMask(baseNode->getNodeMask());
        if (osg::Group* group = baseNode->asGroup())
            group->addChild(remainderGeode);
        else
            return false;
        applySliceShaders(mResourceSystem, remainderGeode);

        if (physObject->isDynamic())
        {
            if (JPH::Ref<JPH::Shape> remainderHull = meshPieceToConvexHull(sliced.mRemainder, false))
                physObject->replaceSlicedCollisionShape(remainderHull);
        }
        else if (JPH::Ref<JPH::Shape> remainderShape = meshPieceToMeshShape(sliced.mRemainder))
            physObject->replaceSlicedCollisionShape(remainderShape);

        const osg::Quat worldRot = localToWorld.getRotate();
        const osg::Vec3f origin = sliced.mRemainder.mCentroid * localToWorld;
        const bool burst = localPoints.size() > 1;
        for (MeshPiece& debris : sliced.mDebris)
        {
            osg::Vec3f pieceImpulse = impulse;
            if (burst)
            {
                osg::Vec3f away = debris.mCentroid * localToWorld - origin;
                if (away.normalize() > 1.0e-4f)
                    pieceImpulse = impulse + away * 70.f;
            }
            spawnSliceDebrisPiece(debris, objectScale, localToWorld, worldRot, pieceImpulse, baseNode, osg::Vec3f());
        }

        Log(Debug::Info) << "Sliced '" << object.getCellRef().getRefId() << "' into " << sliced.mDebris.size()
                         << " debris piece(s) from " << localPoints.size() << " cut(s)";
        return true;
    }

    bool PhysicsSystem::spawnSliceDebrisPiece(const MeshPiece& debris, const osg::Vec3f& objectScale,
        const osg::Matrixd& localToWorld, const osg::Quat& worldRot, const osg::Vec3f& impulse, osg::Node* anchor,
        const osg::Vec3f& extraLinearVel)
    {
        osg::Group* parentGroup = nullptr;
        if (anchor)
            parentGroup = anchor->asGroup();
        if (!parentGroup)
            parentGroup = mParentNode.get();
        if (!mTaskScheduler || !parentGroup)
            return false;

        const bool inheritFromObject = anchor && anchor->asGroup();
        // Bake object scale into verts/hull so size matches the original. Parent under the
        // object so NIF textures still inherit; inverse(anchorWorld) undoes parent scale so
        // it is not applied twice.
        MeshPiece physicsPiece = debris;
        applyMeshPieceScale(physicsPiece, objectScale);

        JPH::Ref<JPH::Shape> hull = meshPieceToConvexHull(physicsPiece);
        if (!hull)
            return false;

        MeshPiece visual = physicsPiece;
        for (SliceTriangle& tri : visual.mTriangles)
        {
            for (int i = 0; i < 3; ++i)
                tri.v[i] -= physicsPiece.mCentroid;
        }
        osg::ref_ptr<osg::Geode> geode = meshPieceToGeode(visual);
        osg::ref_ptr<osg::MatrixTransform> node = new osg::MatrixTransform;
        node->setName("slice-debris");
        const unsigned int nodeMask = (anchor && anchor->getNodeMask()) ? anchor->getNodeMask() : MWRender::Mask_Static;
        node->setNodeMask(nodeMask);

        const osg::Vec3f worldCentroid = debris.mCentroid * localToWorld;
        const osg::Matrixd bodyWorld = osg::Matrixd::rotate(worldRot) * osg::Matrixd::translate(worldCentroid);
        osg::Matrixd localMat = bodyWorld;
        if (inheritFromObject && !anchor->getParentalNodePaths().empty())
        {
            const osg::Matrixd anchorWorld
                = osg::computeLocalToWorld(anchor->getParentalNodePaths().front());
            localMat = bodyWorld * osg::Matrixd::inverse(anchorWorld);
        }
        node->setMatrix(localMat);
        node->addChild(geode);
        parentGroup->addChild(node);
        applySliceShaders(mResourceSystem, node);

        JPH::BodyCreationSettings settings = PhysicsSystemHelpers::makePhysicsBodySettings(
            hull.GetPtr(), worldCentroid, worldRot, Layers::DYNAMIC_WORLD, JPH::EMotionType::Dynamic);
        settings.mAllowSleeping = true;
        settings.mFriction = 0.6f;
        settings.mRestitution = 0.12f;
        settings.mLinearDamping = 0.05f;
        settings.mAngularDamping = 0.15f;
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = std::max(0.4f, physicsPiece.mArea * 0.015f);
        settings.mGravityFactor = 1.0f;
        settings.mMotionQuality = JPH::EMotionQuality::LinearCast;

        SliceDebris piece;
        piece.mBody = mTaskScheduler->createPhysicsBody(settings);
        piece.mNode = std::move(node);
        piece.mAnchor = inheritFromObject ? anchor : nullptr;
        piece.mSpawnTick = osg::Timer::instance()->tick();
        if (!piece.mBody)
        {
            parentGroup->removeChild(piece.mNode);
            return false;
        }
        piece.mBody->SetUserData(0);
        mTaskScheduler->addCollisionObject(piece.mBody, true);
        const osg::Vec3f velocity = extraLinearVel + impulse;
        mTaskScheduler->getBodyInterface().SetLinearVelocity(
            piece.mBody->GetID(), Misc::Convert::toJolt<JPH::Vec3>(velocity));
        mSliceDebris.push_back(std::move(piece));
        return true;
    }

    void PhysicsSystem::destroyOneSliceDebris(SliceDebris& debris)
    {
        if (mTaskScheduler && debris.mBody)
        {
            mTaskScheduler->removeCollisionObject(debris.mBody);
            mTaskScheduler->destroyCollisionObject(debris.mBody);
            debris.mBody = nullptr;
        }
        if (debris.mNode)
        {
            if (debris.mAnchor)
            {
                if (osg::Group* group = debris.mAnchor->asGroup())
                    group->removeChild(debris.mNode);
            }
            else if (mParentNode)
                mParentNode->removeChild(debris.mNode);
            debris.mNode = nullptr;
        }
        debris.mAnchor = nullptr;
    }

    void PhysicsSystem::sliceHitDebris(const MWWorld::ConstPtr& actor, const std::vector<osg::Vec3f>& hilts,
        const std::vector<osg::Vec3f>& tips)
    {
        if (!Settings::physics().mSwordSlice || !mTaskScheduler || hilts.empty() || hilts.size() != tips.size()
            || mSliceDebris.empty())
            return;

        osg::Vec3f blade = tips.back() - hilts.back();
        osg::Vec3f swing = tips.back() - tips.front();
        if (swing.length2() < 25.f)
            swing = hilts.back() - hilts.front();
        osg::Vec3f planeNormal = swing ^ blade;
        if (planeNormal.normalize() < 1.0e-4f)
            planeNormal = blade ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (planeNormal.normalize() < 1.0e-4f)
            return;
        osg::Vec3f swingDir = swing;
        if (swingDir.normalize() < 1.0e-4f)
            swingDir = planeNormal;
        const osg::Vec3f impulse = swingDir * 80.f;
        const osg::Vec3f playerPos = actor.getRefData().getPosition().asVec3();
        const osg::Vec3f aimForward = sliceAimForward(actor, hilts.back(), tips.back());

        const int hitmask = Layers::DYNAMIC_WORLD;
        const int queryObjectMask = getQueryObjectMask(hitmask, 0xff);
        if (queryObjectMask == 0)
            return;
        const std::uint32_t queryBroadPhaseMask = getQueryBroadPhaseMask(queryObjectMask, mBPLayerInterface);
        if (queryBroadPhaseMask == 0)
            return;

        MaskedBroadPhaseLayerFilter broadphaseLayerFilter(queryBroadPhaseMask);
        MaskedObjectLayerFilter objectLayerFilter(queryObjectMask);
        JoltTargetBodiesFilter bodyFilter;
        if (const Actor* physactor = getActor(actor))
            bodyFilter.IgnoreBody(physactor->getPhysicsBody());

        JPH::RayCastSettings raySettings;
        raySettings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;

        std::set<JPH::BodyID> hitBodies;
        auto castSegment = [&](const osg::Vec3f& from, const osg::Vec3f& to) {
            if ((to - from).length2() < 1.0e-4f)
                return;
            JPH::RRayCast ray(Misc::Convert::toJolt<JPH::RVec3>(from), Misc::Convert::toJolt<JPH::Vec3>(to - from));
            JPH::AllHitCollisionCollector<JPH::CastRayCollector> collector;
            mPhysicsSystem.GetNarrowPhaseQuery().CastRay(
                ray, raySettings, collector, broadphaseLayerFilter, objectLayerFilter, bodyFilter);
            for (const JPH::RayCastResult& hit : collector.mHits)
                hitBodies.insert(hit.mBodyID);
        };

        for (size_t i = 0; i < hilts.size(); ++i)
        {
            castSegment(hilts[i], tips[i]);
            if (i > 0)
            {
                castSegment(tips[i - 1], tips[i]);
                castSegment(hilts[i - 1], hilts[i]);
            }
        }

        const float range = effectiveSwordSliceRange(hilts, tips);
        const float range2 = range * range;
        const osg::Timer_t now = osg::Timer::instance()->tick();
        const JPH::Vec3 planeN = Misc::Convert::toJolt<JPH::Vec3>(planeNormal);
        const JPH::Vec3 planeP = Misc::Convert::toJolt<JPH::Vec3>(hilts.back());
        const JPH::Vec3 playerJ = Misc::Convert::toJolt<JPH::Vec3>(playerPos);

        std::vector<size_t> toSlice;
        toSlice.reserve(mSliceDebris.size());
        for (size_t i = 0; i < mSliceDebris.size(); ++i)
        {
            SliceDebris& debris = mSliceDebris[i];
            if (!debris.mBody)
                continue;
            if (osg::Timer::instance()->delta_s(debris.mSpawnTick, now) < 0.12)
                continue;

            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), debris.mBody->GetID());
            if (!lock.Succeeded())
                continue;
            const osg::Vec3f pos = Misc::Convert::toOsg(lock.GetBody().GetPosition());
            if (!isInFrontOfPlayer(playerPos, aimForward, pos))
                continue;

            bool hit = hitBodies.count(debris.mBody->GetID()) != 0;
            if (!hit)
            {
                const JPH::AABox box = lock.GetBody().GetWorldSpaceBounds();
                const JPH::Vec3 closest(std::clamp(playerJ.GetX(), box.mMin.GetX(), box.mMax.GetX()),
                    std::clamp(playerJ.GetY(), box.mMin.GetY(), box.mMax.GetY()),
                    std::clamp(playerJ.GetZ(), box.mMin.GetZ(), box.mMax.GetZ()));
                if ((closest - playerJ).LengthSq() > range2)
                    continue;
                const JPH::Vec3 center = (box.mMin + box.mMax) * 0.5f;
                const JPH::Vec3 extent = (box.mMax - box.mMin) * 0.5f;
                const float planeDist = (center - planeP).Dot(planeN);
                const float projected = extent.Abs().Dot(planeN.Abs());
                if (std::abs(planeDist) > projected)
                    continue;
                hit = true;
            }
            if (hit)
                toSlice.push_back(i);
        }
        if (toSlice.empty())
            return;

        const osg::Vec3f planePoint = hilts.back();
        if (Settings::physics().mSwordSliceDelay > 1.0e-3f)
        {
            for (size_t idx : toSlice)
            {
                if (mSliceDebris[idx].mBody)
                    enqueueDebrisSliceCut(mSliceDebris[idx].mBody->GetID(), planePoint, planeNormal, impulse);
            }
            return;
        }

        std::vector<SliceDebris> originals;
        originals.reserve(toSlice.size());
        for (size_t idx : toSlice)
            originals.push_back(std::move(mSliceDebris[idx]));
        for (auto it = toSlice.rbegin(); it != toSlice.rend(); ++it)
            mSliceDebris.erase(mSliceDebris.begin() + static_cast<std::ptrdiff_t>(*it));

        for (SliceDebris& original : originals)
        {
            osg::Vec3f extraVel;
            if (original.mBody)
            {
                extraVel = Misc::Convert::toOsg(
                    mTaskScheduler->getBodyInterface().GetLinearVelocity(original.mBody->GetID()));
            }
            if (!applySliceDebrisCuts(original, { planePoint }, { planeNormal }, impulse, extraVel))
                mSliceDebris.push_back(std::move(original));
        }
    }

    bool PhysicsSystem::applySliceDebrisCuts(SliceDebris& original, const std::vector<osg::Vec3f>& planePoints,
        const std::vector<osg::Vec3f>& planeNormals, const osg::Vec3f& impulse, const osg::Vec3f& extraVel)
    {
        if (!original.mNode || !original.mBody || planePoints.empty()
            || planePoints.size() != planeNormals.size())
            return false;

        osg::NodePathList paths = original.mNode->getParentalNodePaths();
        if (paths.empty())
            return false;
        const osg::Matrixd meshToWorld = osg::computeLocalToWorld(paths.front());
        const osg::Matrixd meshWorldToLocal = osg::Matrixd::inverse(meshToWorld);
        std::vector<SliceTriangle> triangles = collectLocalTriangles(*original.mNode);
        if (triangles.empty())
            return false;

        std::vector<osg::Vec3f> localPoints;
        std::vector<osg::Vec3f> localNormals;
        localPoints.reserve(planePoints.size());
        localNormals.reserve(planeNormals.size());
        for (size_t i = 0; i < planePoints.size(); ++i)
        {
            osg::Vec3f localNormal = osg::Matrixd::transform3x3(planeNormals[i], meshWorldToLocal);
            if (localNormal.normalize() < 1.0e-4f)
                continue;
            localPoints.push_back(planePoints[i] * meshWorldToLocal);
            localNormals.push_back(localNormal);
        }
        if (localPoints.empty())
            return false;

        SliceResult sliced = sliceMeshPlanes(triangles, localPoints, localNormals, 1.f, 1.f);
        if (!sliced.mDidCut)
            return false;

        const osg::Quat worldRot = meshToWorld.getRotate();
        std::vector<MeshPiece> pieces = std::move(sliced.mDebris);
        if (sliced.mRemainder.mTriangles.size() >= 1)
            pieces.push_back(std::move(sliced.mRemainder));

        const osg::Vec3f origin = original.mNode->getBound().center();
        const bool burst = localPoints.size() > 1;
        size_t spawned = 0;
        for (MeshPiece& piece : pieces)
        {
            osg::Vec3f pieceImpulse = impulse;
            if (burst)
            {
                osg::Vec3f away = piece.mCentroid * meshToWorld - origin;
                if (away.normalize() > 1.0e-4f)
                    pieceImpulse = impulse + away * 70.f;
            }
            if (spawnSliceDebrisPiece(piece, osg::Vec3f(1.f, 1.f, 1.f), meshToWorld, worldRot, pieceImpulse,
                    original.mAnchor.get(), extraVel))
                ++spawned;
        }
        if (spawned == 0)
            return false;
        destroyOneSliceDebris(original);
        return true;
    }

    void PhysicsSystem::syncSliceDebris()
    {
        if (!mTaskScheduler)
            return;
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        for (SliceDebris& debris : mSliceDebris)
        {
            if (!debris.mBody || !debris.mNode)
                continue;
            JPH::RVec3 pos;
            JPH::Quat rot;
            bodyInterface.GetPositionAndRotation(debris.mBody->GetID(), pos, rot);
            osg::Matrixd bodyWorld = osg::Matrixd::rotate(osg::Quat(rot.GetX(), rot.GetY(), rot.GetZ(), rot.GetW()))
                * osg::Matrixd::translate(Misc::Convert::toOsg(pos));
            if (debris.mAnchor && !debris.mAnchor->getParentalNodePaths().empty())
            {
                const osg::Matrixd anchorWorld
                    = osg::computeLocalToWorld(debris.mAnchor->getParentalNodePaths().front());
                debris.mNode->setMatrix(bodyWorld * osg::Matrixd::inverse(anchorWorld));
            }
            else
                debris.mNode->setMatrix(bodyWorld);
        }
    }

    void PhysicsSystem::destroySliceDebris()
    {
        if (mTaskScheduler)
        {
            for (SliceDebris& debris : mSliceDebris)
                destroyOneSliceDebris(debris);
        }
        mSliceDebris.clear();
        mPendingSliceCuts.clear();
        mPendingSliceStart = 0;
    }

    Projectile* PhysicsSystem::getProjectile(int projectileId) const
    {
        ProjectileMap::const_iterator found = mProjectiles.find(projectileId);
        if (found != mProjectiles.end())
            return found->second.get();
        return nullptr;
    }

    void PhysicsSystem::updateScale(const MWWorld::Ptr& ptr)
    {
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            float scale = ptr.getCellRef().getScale();
            foundObject->second->setScale(scale);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            foundActor->second->updateScale();
        }
    }

    void PhysicsSystem::updateRotation(const MWWorld::Ptr& ptr, osg::Quat rotate)
    {
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            foundObject->second->setRotation(rotate);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            if (!foundActor->second->isRotationallyInvariant())
            {
                foundActor->second->setRotation(rotate);
            }
        }
    }

    void PhysicsSystem::updatePosition(const MWWorld::Ptr& ptr)
    {
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            foundObject->second->updatePosition();
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            foundActor->second->updatePosition();
        }
    }

    void PhysicsSystem::addActor(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh)
    {
        VFS::Path::Normalized animationMesh
            = Misc::ResourceHelpers::correctActorModelPath(mesh, mResourceSystem->getVFS());
        osg::ref_ptr<const Resource::PhysicsShape> shape = mShapeManager->getShape(animationMesh);

        // Try to get shape from basic model as fallback for creatures
        if (!ptr.getClass().isNpc() && shape && shape->mCollisionBox.mExtents.length2() == 0)
        {
            if (animationMesh != mesh)
            {
                shape = mShapeManager->getShape(mesh);
            }
        }

        if (!shape)
            return;

        // check if Actor should spawn above water
        const MWMechanics::MagicEffects& effects = ptr.getClass().getCreatureStats(ptr).getMagicEffects();
        const bool canWaterWalk = effects.getOrDefault(ESM::MagicEffect::WaterWalking).getMagnitude() > 0;

        auto actor = std::make_shared<Actor>(
            ptr, shape, mTaskScheduler.get(), canWaterWalk, Settings::game().mActorCollisionShapeType);

        mActors.emplace(ptr.mRef, std::move(actor));
    }

    int PhysicsSystem::addProjectile(
        const MWWorld::Ptr& caster, const osg::Vec3f& position, VFS::Path::NormalizedView mesh, bool computeRadius)
    {
        osg::ref_ptr<Resource::PhysicsShapeInstance> shapeInstance = mShapeManager->getInstance(mesh);
        assert(shapeInstance);
        float radius = computeRadius ? shapeInstance->mCollisionBox.mExtents.length() / 2.f : 1.f;

        mProjectileId++;

        auto projectile = std::make_shared<Projectile>(caster, position, radius, mTaskScheduler.get(), this);
        mProjectiles.emplace(mProjectileId, std::move(projectile));

        return mProjectileId;
    }

    void PhysicsSystem::setCaster(int projectileId, const MWWorld::Ptr& caster)
    {
        const auto foundProjectile = mProjectiles.find(projectileId);
        assert(foundProjectile != mProjectiles.end());
        auto* projectile = foundProjectile->second.get();

        projectile->setCaster(caster);
    }

    bool PhysicsSystem::toggleCollisionMode()
    {
        ActorMap::iterator found = mActors.find(MWMechanics::getPlayer().mRef);
        if (found != mActors.end())
        {
            bool cmode = found->second->getCollisionMode();
            cmode = !cmode;
            found->second->enableCollisionMode(cmode);
            // NB: Collision body isn't disabled for vanilla TCL compatibility
            return cmode;
        }

        return false;
    }

    void PhysicsSystem::queueObjectMovement(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            found->second->setVelocity(velocity);
    }

    void PhysicsSystem::updateAnimatedCollisionShape(const MWWorld::Ptr& ptr)
    {
        auto foundObject = mObjects.find(ptr.mRef);
        if (foundObject == mObjects.end())
            return;

        Object* object = foundObject->second.get();
        auto animatedObject = mAnimatedObjects.find(object);
        if (animatedObject == mAnimatedObjects.end())
            return;

        std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
        animatedObject->second = object->animateCollisionShapes();
    }

    void PhysicsSystem::clearQueuedMovement()
    {
        for (const auto& [_, actor] : mActors)
        {
            actor->setVelocity(osg::Vec3f());
            actor->setInertialForce(osg::Vec3f());
        }
    }

    void PhysicsSystem::prepareSimulation(bool willSimulate, std::vector<Simulation>& simulations)
    {
        assert(simulations.empty());
        simulations.reserve(mActors.size() + mProjectiles.size());
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        for (const auto& [ref, physicActor] : mActors)
        {
            if (!physicActor->isActive())
                continue;

            auto ptr = physicActor->getPtr();
            if (!ptr.getClass().isMobile(ptr))
                continue;
            float waterlevel = -std::numeric_limits<float>::max();
            const MWWorld::CellStore* cell = ptr.getCell();
            if (cell->getCell()->hasWater())
                waterlevel = cell->getWaterLevel();

            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            const MWMechanics::MagicEffects& effects = stats.getMagicEffects();

            bool waterCollision = false;
            if (cell->getCell()->hasWater() && effects.getOrDefault(ESM::MagicEffect::WaterWalking).getMagnitude() > 0)
            {
                if (physicActor->getCollisionMode()
                    || !world->isUnderwater(ptr.getCell(), ptr.getRefData().getPosition().asVec3()))
                    waterCollision = true;
            }

            physicActor->setCanWaterWalk(waterCollision);

            // Slow fall reduces fall speed by a factor of (effect magnitude / 200)
            const float slowFall
                = 1.f - std::clamp(effects.getOrDefault(ESM::MagicEffect::SlowFall).getMagnitude() * 0.005f, 0.f, 1.f);
            const bool isPlayer = ptr == world->getPlayerConstPtr();
            const bool godmode = isPlayer && world->getGodModeState();
            const bool inert = stats.isDead()
                || (!godmode && stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Paralyze).getModifier() > 0);

            simulations.emplace_back(ActorSimulation{
                physicActor, ActorFrameData{ *physicActor, inert, waterCollision, slowFall, waterlevel, isPlayer } });

            // if the simulation will run, a jump request will be fulfilled. Update mechanics accordingly.
            if (willSimulate)
                handleJump(ptr);
        }
    }

    void PhysicsSystem::stepSimulation(
        float dt, bool skipSimulation, osg::Timer_t frameStart, unsigned int frameNumber, osg::Stats& stats)
    {
        // We cannot modify shapes at runtime while there is a body query going on (such as actor collision)
        // so we must update all animated objects first when we are guaranteed to not be having any physics queries
        {
            std::scoped_lock lock(mTaskScheduler->getSimulationMutex());
            for (auto& [animatedObject, changed] : mAnimatedObjects)
            {
                if (animatedObject->animateCollisionShapes())
                {
                    assert(mObjects.find(animatedObject->getPtr().mRef) != mObjects.end());
                    changed = true;
                }
                else
                {
                    changed = false;
                }
            }
        }

        for (const MWWorld::LiveCellRefBase* ref : Object::consumeCollidedObjects())
        {
            if (const auto it = mObjects.find(ref); it != mObjects.end())
                it->second->resetCollisions();
        }

        mTimeAccum += dt;
        mTimeAccumJolt += dt;

        if (skipSimulation)
            mTaskScheduler->resetSimulation(mActors);
        else
        {
            std::vector<Simulation>& simulations = mSimulations[mSimulationsCounter++ % mSimulations.size()];
            prepareSimulation(mTimeAccum >= mPhysicsDt, simulations);

            // Runs world simulation for required steps, modifies mTimeAccum
            mTaskScheduler->applyQueuedMovements(mTimeAccum, simulations, frameStart, frameNumber, stats);
        }

        // Synchronize/commit all transform updates for actors and objects
        updatePtrHolders();
        updateVRHandBodies(dt);
        applyHandForceSphere(dt);

        // Run dynamic body sim, broadphase updates etc
        while (mTimeAccumJolt >= mPhysicsDt)
        {
            mTimeAccumJolt -= mPhysicsDt;
            mPhysicsSystem.Update(mPhysicsDt, cCollisionSteps, mMemoryAllocator.get(), mPhysicsJobSystem.get());
        }

        for (const Object::PhysicsCollisionEvent& event : Object::consumePhysicsCollisions())
        {
            if (event.mObject == nullptr)
                continue;
            const auto objectIt = mObjects.find(event.mObject);
            if (objectIt == mObjects.end())
                continue;
            MWWorld::Ptr object = objectIt->second->getPtr();
            MWWorld::Ptr other;
            if (event.mOther != nullptr)
            {
                if (const auto otherObject = mObjects.find(event.mOther); otherObject != mObjects.end())
                    other = otherObject->second->getPtr();
                else if (const auto otherActor = mActors.find(event.mOther); otherActor != mActors.end())
                    other = otherActor->second->getPtr();
            }
            MWBase::Environment::get().getLuaManager()->physicsCollision(
                object, other, event.mPosition, event.mNormal, event.mSpeed, event.mHitWater);
        }

        syncDynamicObjects();
        flushPendingSlices(false);
        syncSliceDebris();

#ifdef JPH_PROFILE_ENABLED
        JPH_PROFILE_NEXTFRAME();
#endif
    }

    void PhysicsSystem::updatePtrHolders()
    {
        for (auto& [_, object] : mObjects)
            object->commitPositionChange();
    }

    namespace
    {
        osg::Vec3f physicsQuatToEsmRot(const osg::Quat& rot)
        {
            const float test = 2.f * (rot.w() * rot.y() + rot.x() * rot.z());
            float x;
            float y;
            float z;
            if (std::abs(test) >= 1.f)
            {
                x = std::atan2(rot.x(), rot.w());
                y = (test > 0.f) ? (osg::PI_2f) : (-osg::PI_2f);
                z = 0.f;
            }
            else
            {
                x = std::atan2(
                    2.f * (rot.w() * rot.x() - rot.y() * rot.z()), 1.f - 2.f * (rot.x() * rot.x() + rot.y() * rot.y()));
                y = std::asin(std::clamp(test, -1.f, 1.f));
                z = std::atan2(
                    2.f * (rot.w() * rot.z() - rot.x() * rot.y()), 1.f - 2.f * (rot.y() * rot.y() + rot.z() * rot.z()));
            }
            return osg::Vec3f(-x, -y, -z);
        }
    }

    void PhysicsSystem::syncDynamicObjects()
    {
        auto world = MWBase::Environment::get().getWorld();

        struct Sync
        {
            std::shared_ptr<Object> mObject;
            osg::Vec3f mPosition;
            osg::Quat mRotation;
        };
        std::vector<Sync> syncs;
        for (const auto& [_, object] : mObjects)
        {
            if (!object->isDynamic())
                continue;

            Sync sync;
            if (!object->tryReadActiveTransform(sync.mPosition, sync.mRotation))
                continue;
            sync.mObject = object;
            syncs.push_back(std::move(sync));
        }

        for (const Sync& sync : syncs)
        {
            MWWorld::Ptr ptr = world->moveObject(sync.mObject->getPtr(), sync.mPosition, false, false);
            ESM::Position esmPos = ptr.getRefData().getPosition();
            const osg::Vec3f euler = physicsQuatToEsmRot(sync.mRotation);
            esmPos.rot[0] = euler.x();
            esmPos.rot[1] = euler.y();
            esmPos.rot[2] = euler.z();
            ptr.getRefData().setPosition(esmPos);
            if (auto* node = ptr.getRefData().getBaseNode())
                node->setAttitude(sync.mRotation);
            sync.mObject->applySimulationTransform(sync.mPosition, sync.mRotation);
        }
    }

    void PhysicsSystem::setVRHandPhysics(
        int handIndex, const std::vector<VRHandBonePhysics>& bones, bool enabled)
    {
        if (handIndex < 0 || handIndex > 1)
            return;
        if (!Settings::physics().mItemPhysics)
            enabled = false;
        VRHandCollider& hand = mVRHands[static_cast<std::size_t>(handIndex)];
        hand.mEnabled = enabled;
        while (hand.mBones.size() > bones.size())
        {
            VRHandBoneBody& bone = hand.mBones.back();
            if (bone.mBody && mTaskScheduler)
            {
                mTaskScheduler->removeCollisionObject(bone.mBody);
                mTaskScheduler->destroyCollisionObject(bone.mBody);
            }
            hand.mBones.pop_back();
        }
        while (hand.mBones.size() < bones.size())
            hand.mBones.emplace_back();
        for (std::size_t i = 0; i < bones.size(); ++i)
            hand.mBones[i].mPart = bones[i];
    }

    namespace
    {
        osg::Quat rotationFromY(const osg::Vec3f& direction)
        {
            osg::Vec3f dir = direction;
            if (dir.normalize() < 1.0e-4f)
                return osg::Quat(0.f, 0.f, 0.f, 1.f);
            osg::Quat rotation;
            rotation.makeRotate(osg::Vec3f(0.f, 1.f, 0.f), dir);
            return rotation;
        }

        JPH::Ref<JPH::Shape> makeVRBoneCapsule(const VRHandBonePhysics& part)
        {
            const float radius = std::clamp(part.mRadius, 0.4f, 4.f);
            const float halfLength = std::clamp(part.mHalfLength, 0.15f, 8.f);
            return new JPH::CapsuleShape(halfLength, radius);
        }
    }

    void PhysicsSystem::ensureVRHandBodies()
    {
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        for (VRHandCollider& hand : mVRHands)
        {
            for (VRHandBoneBody& bone : hand.mBones)
            {
                const float radius = std::clamp(bone.mPart.mRadius, 0.4f, 4.f);
                const float halfLength = std::clamp(bone.mPart.mHalfLength, 0.15f, 8.f);
                const bool shapeDirty = !bone.mBody
                    || std::abs(bone.mFittedRadius - radius) > 0.12f
                    || std::abs(bone.mFittedHalfLength - halfLength) > 0.12f;

                if (!bone.mBody)
                {
                    JPH::BodyCreationSettings settings = PhysicsSystemHelpers::makePhysicsBodySettings(
                        makeVRBoneCapsule(bone.mPart).GetPtr(), osg::Vec3f(0.f, 0.f, -1.0e6f),
                        osg::Quat(0.f, 0.f, 0.f, 1.f), Layers::HAND, JPH::EMotionType::Kinematic);
                    settings.mAllowSleeping = false;
                    settings.mFriction = 0.8f;
                    settings.mRestitution = 0.05f;
                    settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
                    settings.mMassPropertiesOverride.mMass = 40.f;

                    bone.mBody = mTaskScheduler->createPhysicsBody(settings);
                    bone.mBody->SetUserData(0);
                    mTaskScheduler->addCollisionObject(bone.mBody, false);
                    bodyInterface.DeactivateBody(bone.mBody->GetID());
                    bone.mFittedRadius = radius;
                    bone.mFittedHalfLength = halfLength;
                }
                else if (shapeDirty)
                {
                    JPH::Ref<JPH::Shape> shape = makeVRBoneCapsule(bone.mPart);
                    bodyInterface.SetShape(bone.mBody->GetID(), shape.GetPtr(), true, JPH::EActivation::DontActivate);
                    bone.mFittedRadius = radius;
                    bone.mFittedHalfLength = halfLength;
                }
            }
        }
    }

    void PhysicsSystem::updateVRHandBodies(float dt)
    {
        if (!mTaskScheduler)
            return;

        if (!Settings::physics().mItemPhysics)
        {
            for (VRHandCollider& hand : mVRHands)
                hand.mEnabled = false;
        }

        ensureVRHandBodies();
        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();
        const float kinematicDt = std::max(dt, 1.0e-4f);

        for (VRHandCollider& hand : mVRHands)
        {
            for (VRHandBoneBody& bone : hand.mBones)
            {
                if (!bone.mBody)
                    continue;

                if (!hand.mEnabled)
                {
                    if (bone.mInitialized)
                    {
                        bodyInterface.SetPositionAndRotation(bone.mBody->GetID(),
                            JPH::RVec3(0.0, 0.0, -1.0e6), JPH::Quat::sIdentity(), JPH::EActivation::DontActivate);
                        bodyInterface.DeactivateBody(bone.mBody->GetID());
                        bone.mInitialized = false;
                    }
                    continue;
                }

                const JPH::RVec3 pos = Misc::Convert::toJolt<JPH::RVec3>(bone.mPart.mPosition);
                const JPH::Quat rot = Misc::Convert::toJolt(rotationFromY(bone.mPart.mDirection));
                if (!bone.mInitialized)
                {
                    bodyInterface.SetPositionAndRotation(bone.mBody->GetID(), pos, rot, JPH::EActivation::Activate);
                    bone.mInitialized = true;
                }
                else
                {
                    bodyInterface.MoveKinematic(bone.mBody->GetID(), pos, rot, kinematicDt);
                }
            }
        }
    }

    void PhysicsSystem::destroyVRHandBodies()
    {
        if (!mTaskScheduler)
            return;
        for (VRHandCollider& hand : mVRHands)
        {
            for (VRHandBoneBody& bone : hand.mBones)
            {
                if (!bone.mBody)
                    continue;
                mTaskScheduler->removeCollisionObject(bone.mBody);
                mTaskScheduler->destroyCollisionObject(bone.mBody);
                bone.mBody = nullptr;
                bone.mInitialized = false;
            }
            hand.mBones.clear();
            hand.mEnabled = false;
        }
    }

    void PhysicsSystem::setHandForceSphere(const osg::Vec3f& center, float radius, const osg::Vec3f& handPos,
        const osg::Quat& handRot, bool active)
    {
        mHandForce.mCenter = center;
        mHandForce.mRadius = radius;
        mHandForce.mHandPos = handPos;
        mHandForce.mHandRot = handRot;
        mHandForce.mActive = active && radius > 0.f;
    }

    void PhysicsSystem::applyHandForceSphere(float dt)
    {
        if (!mTaskScheduler)
            return;

        JPH::BodyInterface& bodyInterface = mTaskScheduler->getBodyInterface();

        if (!mHandForce.mActive || !Settings::physics().mItemPhysics)
        {
            mHandForceBodies.clear();
            mHandForceDebugLines.clear();
            return;
        }

        const float step = std::clamp(dt, 1.0e-4f, 0.05f);
        const bool showDebug = Settings::physics().mHandForceDebug;
        const float followTime = Settings::physics().mHandForceInertia;

        class ForceCollector final : public JPH::CollideShapeBodyCollector
        {
        public:
            explicit ForceCollector(std::vector<JPH::BodyID>* out)
                : mOut(out)
            {
            }

            void AddHit(const JPH::BodyID& inBodyID) override
            {
                mOut->push_back(inBodyID);
            }

        private:
            std::vector<JPH::BodyID>* mOut;
        };

        std::vector<JPH::BodyID> hits;
        ForceCollector collector(&hits);
        JPH::DefaultBroadPhaseLayerFilter broadphaseLayerFilter
            = mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::DYNAMIC_WORLD);
        mPhysicsSystem.GetBroadPhaseQuery().CollideSphere(Misc::Convert::toJolt<JPH::Vec3>(mHandForce.mCenter),
            mHandForce.mRadius, collector, broadphaseLayerFilter,
            JPH::SpecifiedObjectLayerFilter(Layers::DYNAMIC_WORLD));

        std::sort(hits.begin(), hits.end());
        hits.erase(std::unique(hits.begin(), hits.end()), hits.end());

        const float scatter = Settings::physics().mHandForceScatter;
        const float spinAmt = Settings::physics().mHandForceSpin;
        const float strength = Settings::physics().mHandForceStrength;
        const float weightForce = Constants::GravityConst * Constants::UnitsPerMeter;
        const osg::Quat handInv = mHandForce.mHandRot.inverse();
        const MWWorld::Ptr playerPtr = MWMechanics::getPlayer();
        osg::Vec3f playerPos;
        osg::Vec3f frontDir;
        bool haveFront = false;
        if (!playerPtr.isEmpty())
        {
            playerPos = playerPtr.getRefData().getPosition().asVec3();
            frontDir = mHandForce.mCenter - playerPos;
            frontDir.z() = 0.f;
            haveFront = frontDir.normalize() >= 1.0e-4f;
        }

        struct PendingForce
        {
            JPH::BodyID mId;
            JPH::Vec3 mForce;
            JPH::Vec3 mTorque;
        };
        std::vector<PendingForce> pending;
        std::vector<HandForceBodyState> stillHeld;
        mHandForceDebugLines.clear();
        stillHeld.reserve(mHandForceBodies.size() + hits.size());
        pending.reserve(mHandForceBodies.size() + hits.size());

        auto alreadyHeld = [&](const JPH::BodyID& id) {
            for (const HandForceBodyState& held : stillHeld)
            {
                if (held.mId == id)
                    return true;
            }
            return false;
        };

        auto captureNew = [&](const JPH::BodyID& id, const osg::Vec3f& bodyPos) {
            HandForceBodyState state;
            state.mId = id;
            state.mLocalOffset = handInv * (bodyPos - mHandForce.mHandPos);
            float linearScale = 1.f + scatter * (2.f * bodyHash01(id, 0x9e3779b9u) - 1.f);
            state.mLinearScale = std::clamp(linearScale, 0.35f, 1.8f);
            if (spinAmt > 0.f)
            {
                const float z = 2.f * bodyHash01(id, 1u) - 1.f;
                const float theta = 2.f * osg::PIf * bodyHash01(id, 2u);
                const float r = std::sqrt(std::max(0.f, 1.f - z * z));
                const float rate = spinAmt * (0.45f + 0.7f * bodyHash01(id, 3u));
                state.mSpin = osg::Vec3f(r * std::cos(theta), r * std::sin(theta), z) * rate;
            }
            return state;
        };

        auto applyToBody = [&](const JPH::Body& body, HandForceBodyState& state) {
            const osg::Vec3f bodyPos = Misc::Convert::toOsg(body.GetCenterOfMassPosition());
            const osg::Vec3f rawTarget = mHandForce.mHandPos + mHandForce.mHandRot * state.mLocalOffset;
            if (!state.mFollowInit)
            {
                state.mFollowPos = rawTarget;
                state.mFollowVel = osg::Vec3f();
                state.mFollowInit = true;
            }
            else
            {
                const osg::Vec3f error = rawTarget - state.mFollowPos;
                constexpr float deadzone = 2.f;
                if (error.length2() < deadzone * deadzone)
                    state.mFollowVel *= std::exp(-step / 0.05f);
                else
                    state.mFollowPos = smoothDamp(state.mFollowPos, rawTarget, state.mFollowVel, followTime, step);
            }
            const osg::Vec3f target = state.mFollowPos;
            const osg::Vec3f delta = target - bodyPos;
            const float dist = delta.length();
            const float invMass = body.GetMotionProperties()->GetInverseMass();
            const float mass = invMass > 1.0e-8f ? (1.f / invMass) : 1.f;
            // Same force on every mass makes light items (F/m) ring through the pull point.
            // Cap acceleration at what a ~2.5 weight-unit object gets; heavier bodies keep the old shove.
            constexpr float massRef = 2.5f;
            const float massScale = std::min(1.f, mass / massRef);
            const float light = 1.f - massScale;
            PendingForce applied;
            applied.mId = state.mId;
            applied.mForce = JPH::Vec3::sZero();
            applied.mTorque = JPH::Vec3::sZero();
            if (dist > 1.0e-4f)
            {
                const float distM = dist / Constants::UnitsPerMeter;
                // Strength is force in "item-weight" units at 1 m of stretch, plus a small rest pull.
                const float mag
                    = strength * state.mLinearScale * weightForce * (8.8f * distM + 0.12f) * massScale;
                applied.mForce = Misc::Convert::toJolt<JPH::Vec3>(delta * (mag / dist));
            }
            if (light > 1.0e-4f)
            {
                const osg::Vec3f relVel
                    = Misc::Convert::toOsg(body.GetLinearVelocity()) - state.mFollowVel;
                const float k = strength * state.mLinearScale * weightForce * 8.8f
                    / Constants::UnitsPerMeter * massScale;
                const float damp = 2.f * std::sqrt(std::max(0.f, k * mass)) * light;
                applied.mForce -= Misc::Convert::toJolt<JPH::Vec3>(relVel * damp);
            }
            if (state.mSpin.length2() > 1.0e-8f)
            {
                const JPH::Vec3 targetSpin = Misc::Convert::toJolt<JPH::Vec3>(state.mSpin);
                applied.mTorque = (targetSpin - body.GetAngularVelocity()) * (strength * 12.f);
            }
            if (showDebug)
            {
                HandForceDebugLine line;
                line.mHand = mHandForce.mHandPos;
                line.mTarget = target;
                line.mBody = bodyPos;
                mHandForceDebugLines.push_back(line);
            }
            pending.push_back(applied);
            stillHeld.push_back(state);
        };

        for (const HandForceBodyState& prev : mHandForceBodies)
        {
            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), prev.mId);
            if (!lock.Succeeded())
                continue;
            const JPH::Body& body = lock.GetBody();
            if (!body.IsDynamic() || body.IsSensor())
                continue;
            HandForceBodyState state = prev;
            applyToBody(body, state);
        }

        for (const JPH::BodyID& id : hits)
        {
            if (alreadyHeld(id))
                continue;
            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), id);
            if (!lock.Succeeded())
                continue;
            const JPH::Body& body = lock.GetBody();
            if (!body.IsDynamic() || body.IsSensor())
                continue;
            const osg::Vec3f bodyPos = Misc::Convert::toOsg(body.GetCenterOfMassPosition());
            if (haveFront)
            {
                osg::Vec3f toBody = bodyPos - playerPos;
                toBody.z() = 0.f;
                if (toBody * frontDir < -8.f)
                    continue;
            }
            HandForceBodyState state = captureNew(id, bodyPos);
            applyToBody(body, state);
        }

        for (const PendingForce& force : pending)
        {
            if (force.mForce.LengthSq() <= 1.0e-8f && force.mTorque.LengthSq() <= 1.0e-8f)
                continue;
            bodyInterface.AddForceAndTorque(force.mId, force.mForce, force.mTorque, JPH::EActivation::Activate);
        }

        mHandForceBodies = std::move(stillHeld);
    }

    void PhysicsSystem::moveActors()
    {
        auto* player = getActor(MWMechanics::getPlayer());
        const auto world = MWBase::Environment::get().getWorld();

        // copy new ptr position in temporary vector. player is handled separately as its movement might change active
        // cell.
        mActorsPositions.clear();
        if (!mActors.empty())
            mActorsPositions.reserve(mActors.size() - 1);
        for (const auto& [ptr, physicActor] : mActors)
        {
            if (physicActor.get() == player)
                continue;
            mActorsPositions.emplace_back(physicActor->getPtr(), physicActor->getSimulationPosition());
        }

        for (const auto& [ptr, pos] : mActorsPositions)
            world->moveObject(ptr, pos, false, false);

        if (player != nullptr)
            world->moveObject(player->getPtr(), player->getSimulationPosition(), false, false);
    }

    void PhysicsSystem::updateItemPhysicsDebug()
    {
        if (!mParentNode)
            return;

        if (!Settings::vr().mShowPhysicsColliders)
        {
            if (mItemPhysicsDebugRoot)
                mItemPhysicsDebugRoot->setNodeMask(0);
            return;
        }

        if (!mItemPhysicsDebugRoot)
        {
            mItemPhysicsDebugRoot = new osg::Group;
            mItemPhysicsDebugRoot->setName("ItemPhysicsDebug");
            mItemPhysicsDebugRoot->setNodeMask(MWRender::Mask_Pointer);
            mItemPhysicsDebugRoot->setCullingActive(false);

            osg::StateSet* overlay = mItemPhysicsDebugRoot->getOrCreateStateSet();
            const unsigned int overrideBits = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE;
            osg::ref_ptr<osg::Depth> depth = new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, false);
            overlay->setAttributeAndModes(depth, overrideBits);
            overlay->setMode(GL_DEPTH_TEST, overrideBits);
            overlay->setRenderBinDetails(MWRender::RenderBin_VRPointer, "RenderBin",
                osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);

            mItemPhysicsDebugGeom = new osg::Geometry;
            mItemPhysicsDebugGeom->setName("ItemPhysicsDebugGeometry");
            mItemPhysicsDebugGeom->setUseDisplayList(false);
            mItemPhysicsDebugGeom->setUseVertexBufferObjects(true);
            mItemPhysicsDebugGeom->setDataVariance(osg::Object::DYNAMIC);
            mItemPhysicsDebugGeom->setCullingActive(false);
            mItemPhysicsDebugGeom->setVertexArray(new osg::Vec3Array);
            mItemPhysicsDebugGeom->setColorArray(new osg::Vec4Array, osg::Array::BIND_PER_VERTEX);
            mItemPhysicsDebugGeom->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINES, 0, 0));

            osg::StateSet* stateset = mItemPhysicsDebugGeom->getOrCreateStateSet();
            stateset->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            stateset->setMode(GL_BLEND, osg::StateAttribute::OFF);
            osg::ref_ptr<osg::Fog> fog(new osg::Fog);
            fog->setStart(10000000);
            fog->setEnd(10000000);
            stateset->setAttributeAndModes(fog, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            osg::ref_ptr<osg::Material> material = new osg::Material;
            material->setColorMode(osg::Material::AMBIENT_AND_DIFFUSE);
            stateset->setAttributeAndModes(material, osg::StateAttribute::ON);
            SceneUtil::ShadowManager::instance().disableShadowsForStateSet(*stateset);
            mResourceSystem->getSceneManager()->recreateShaders(mItemPhysicsDebugGeom, "debug");

            mItemPhysicsDebugRoot->addChild(mItemPhysicsDebugGeom);
            mParentNode->addChild(mItemPhysicsDebugRoot);
        }

        mItemPhysicsDebugRoot->setNodeMask(MWRender::Mask_Pointer);

        osg::Vec3Array* verts = static_cast<osg::Vec3Array*>(mItemPhysicsDebugGeom->getVertexArray());
        osg::Vec4Array* colors = static_cast<osg::Vec4Array*>(mItemPhysicsDebugGeom->getColorArray());
        verts->clear();
        colors->clear();

        const osg::Vec4f color(1.f, 0.85f, 0.15f, 1.f);
        auto addLine = [&](const osg::Vec3f& a, const osg::Vec3f& b) {
            verts->push_back(a);
            verts->push_back(b);
            colors->push_back(color);
            colors->push_back(color);
        };

        for (const auto& [_, object] : mObjects)
        {
            if (!object || !object->isDynamic())
                continue;

            const JPH::BodyID bodyId = object->getPhysicsBody();
            if (bodyId.IsInvalid())
                continue;

            JPH::BodyLockRead lock(mPhysicsSystem.GetBodyLockInterface(), bodyId);
            if (!lock.Succeeded())
                continue;

            const JPH::Body& body = lock.GetBody();
            const JPH::Shape* shape = body.GetShape();
            if (!shape)
                continue;

            JPH::Vec3 extraScale = JPH::Vec3::sOne();
            while (shape->GetType() == JPH::EShapeType::Decorated)
            {
                if (const auto* scaled = dynamic_cast<const JPH::ScaledShape*>(shape))
                    extraScale = extraScale * scaled->GetScale();
                const auto* decorated = static_cast<const JPH::DecoratedShape*>(shape);
                shape = decorated->GetInnerShape();
                if (!shape)
                    break;
            }
            if (!shape)
                continue;

            JPH::AABox worldBox = body.GetWorldSpaceBounds();
            worldBox.ExpandBy(JPH::Vec3::sReplicate(1.f));
            const JPH::RVec3 comPos = body.GetCenterOfMassPosition();
            JPH::Shape::GetTrianglesContext context;
            shape->GetTrianglesStart(context, worldBox,
                JPH::Vec3(static_cast<float>(comPos.GetX()), static_cast<float>(comPos.GetY()),
                    static_cast<float>(comPos.GetZ())),
                body.GetRotation(), extraScale);

            constexpr int batch = 64;
            JPH::Float3 triangles[3 * batch];
            for (;;)
            {
                const int count = shape->GetTrianglesNext(context, batch, triangles);
                if (count <= 0)
                    break;
                for (int i = 0; i < count; ++i)
                {
                    const osg::Vec3f a(triangles[i * 3 + 0].x, triangles[i * 3 + 0].y, triangles[i * 3 + 0].z);
                    const osg::Vec3f b(triangles[i * 3 + 1].x, triangles[i * 3 + 1].y, triangles[i * 3 + 1].z);
                    const osg::Vec3f c(triangles[i * 3 + 2].x, triangles[i * 3 + 2].y, triangles[i * 3 + 2].z);
                    addLine(a, b);
                    addLine(b, c);
                    addLine(c, a);
                }
            }
        }

        verts->dirty();
        colors->dirty();
        osg::DrawArrays* draw = static_cast<osg::DrawArrays*>(mItemPhysicsDebugGeom->getPrimitiveSet(0));
        draw->setCount(static_cast<GLsizei>(verts->size()));
        mItemPhysicsDebugGeom->dirtyBound();
        mItemPhysicsDebugGeom->dirtyDisplayList();
    }

    void PhysicsSystem::updateHandForceDebug()
    {
        if (!mParentNode)
            return;

        if (mHandForceDebugLines.empty())
        {
            if (mHandForceDebugRoot)
                mHandForceDebugRoot->setNodeMask(0);
            return;
        }

        if (!mHandForceDebugRoot)
        {
            mHandForceDebugRoot = new osg::Group;
            mHandForceDebugRoot->setName("HandForceDebug");
            mHandForceDebugRoot->setCullingActive(false);

            osg::StateSet* overlay = mHandForceDebugRoot->getOrCreateStateSet();
            const unsigned int overrideBits = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE;
            osg::ref_ptr<osg::Depth> depth = new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, false);
            overlay->setAttributeAndModes(depth, overrideBits);
            overlay->setMode(GL_DEPTH_TEST, overrideBits);
            overlay->setRenderBinDetails(MWRender::RenderBin_VRPointer, "RenderBin",
                osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);

            mHandForceDebugGeom = new osg::Geometry;
            mHandForceDebugGeom->setName("HandForceDebugGeometry");
            mHandForceDebugGeom->setUseDisplayList(false);
            mHandForceDebugGeom->setUseVertexBufferObjects(true);
            mHandForceDebugGeom->setDataVariance(osg::Object::DYNAMIC);
            mHandForceDebugGeom->setCullingActive(false);
            mHandForceDebugGeom->setVertexArray(new osg::Vec3Array);
            mHandForceDebugGeom->setColorArray(new osg::Vec4Array, osg::Array::BIND_PER_VERTEX);
            mHandForceDebugGeom->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINES, 0, 0));

            osg::StateSet* stateset = mHandForceDebugGeom->getOrCreateStateSet();
            stateset->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            stateset->setMode(GL_BLEND, osg::StateAttribute::OFF);
            osg::ref_ptr<osg::Fog> fog(new osg::Fog);
            fog->setStart(10000000);
            fog->setEnd(10000000);
            stateset->setAttributeAndModes(fog, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            osg::ref_ptr<osg::Material> material = new osg::Material;
            material->setColorMode(osg::Material::AMBIENT_AND_DIFFUSE);
            stateset->setAttributeAndModes(material, osg::StateAttribute::ON);
            SceneUtil::ShadowManager::instance().disableShadowsForStateSet(*stateset);
            mResourceSystem->getSceneManager()->recreateShaders(mHandForceDebugGeom, "debug");

            mHandForceDebugRoot->addChild(mHandForceDebugGeom);
            mParentNode->addChild(mHandForceDebugRoot);
        }

        mHandForceDebugRoot->setNodeMask(MWRender::Mask_Pointer);

        osg::Vec3Array* verts = static_cast<osg::Vec3Array*>(mHandForceDebugGeom->getVertexArray());
        osg::Vec4Array* colors = static_cast<osg::Vec4Array*>(mHandForceDebugGeom->getColorArray());
        verts->clear();
        colors->clear();

        const osg::Vec4f rod(0.25f, 0.85f, 1.f, 1.f);
        const osg::Vec4f pull(1.f, 0.55f, 0.15f, 1.f);
        const osg::Vec4f focus(1.f, 1.f, 1.f, 1.f);
        auto addLine = [&](const osg::Vec3f& a, const osg::Vec3f& b, const osg::Vec4f& color) {
            verts->push_back(a);
            verts->push_back(b);
            colors->push_back(color);
            colors->push_back(color);
        };

        for (const HandForceDebugLine& line : mHandForceDebugLines)
        {
            addLine(line.mHand, line.mTarget, rod);
            addLine(line.mBody, line.mTarget, pull);
            addLine(line.mTarget + osg::Vec3f(4.f, 0.f, 0.f), line.mTarget - osg::Vec3f(4.f, 0.f, 0.f), focus);
            addLine(line.mTarget + osg::Vec3f(0.f, 4.f, 0.f), line.mTarget - osg::Vec3f(0.f, 4.f, 0.f), focus);
            addLine(line.mTarget + osg::Vec3f(0.f, 0.f, 4.f), line.mTarget - osg::Vec3f(0.f, 0.f, 4.f), focus);
        }

        verts->dirty();
        colors->dirty();
        osg::DrawArrays* draw = static_cast<osg::DrawArrays*>(mHandForceDebugGeom->getPrimitiveSet(0));
        draw->setCount(static_cast<GLsizei>(verts->size()));
        mHandForceDebugGeom->dirtyBound();
        mHandForceDebugGeom->dirtyDisplayList();
    }

    void PhysicsSystem::debugDraw()
    {
        updateItemPhysicsDebug();
        updateHandForceDebug();
        if (mDebugDrawEnabled)
            mTaskScheduler->debugDraw();
    }

    bool PhysicsSystem::isActorStandingOn(const MWWorld::Ptr& actor, const MWWorld::ConstPtr& object) const
    {
        const auto physActor = mActors.find(actor.mRef);
        if (physActor != mActors.end())
            return physActor->second->getStandingOnPtr() == object;
        return false;
    }

    void PhysicsSystem::getActorsStandingOn(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const
    {
        for (const auto& [_, actor] : mActors)
        {
            if (actor->getStandingOnPtr() == object)
                out.emplace_back(actor->getPtr());
        }
    }

    bool PhysicsSystem::isObjectCollidingWith(const MWWorld::ConstPtr& object, ScriptedCollisionType type) const
    {
        auto found = mObjects.find(object.mRef);
        if (found != mObjects.end())
            return found->second->collidedWith(type);
        return false;
    }

    void PhysicsSystem::getActorsCollidingWith(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const
    {
        std::vector<MWWorld::Ptr> collisions = getCollisions(object, Layers::WORLD, Layers::ACTOR);
        out.insert(out.end(), collisions.begin(), collisions.end());
    }

    void PhysicsSystem::disableWater()
    {
        if (mWaterEnabled)
        {
            mWaterEnabled = false;
            updateWater();
        }
    }

    void PhysicsSystem::enableWater(float height)
    {
        if (!mWaterEnabled || mWaterHeight != height)
        {
            mWaterEnabled = true;
            mWaterHeight = height;
            updateWater();
        }
    }

    void PhysicsSystem::setWaterHeight(float height)
    {
        if (mWaterHeight != height)
        {
            mWaterHeight = height;
            updateWater();
        }
    }

    void PhysicsSystem::updateWater()
    {
        if (!mWaterEnabled)
        {
            mWaterInstance.reset();
            return;
        }

        mWaterInstance = std::make_unique<MWWater>(mTaskScheduler.get(), mWaterHeight);
    }

    bool PhysicsSystem::isAreaOccupiedByOtherActor(const osg::Vec3f& position, const float radius,
        std::span<const MWWorld::ConstPtr> ignore, std::vector<MWWorld::Ptr>* occupyingActors) const
    {
        // Build list of ignored body IDs from theire actor ptrs
        std::vector<JPH::BodyID> ignoredObjects;
        ignoredObjects.reserve(ignore.size());
        for (const auto& v : ignore)
            if (const auto it = mActors.find(v.mRef); it != mActors.end())
                ignoredObjects.push_back(it->second->getPhysicsBody());
        std::sort(ignoredObjects.begin(), ignoredObjects.end());
        ignoredObjects.erase(std::unique(ignoredObjects.begin(), ignoredObjects.end()), ignoredObjects.end());

        // Define a tiny private class here as its not used anywhere else
        class AreaActorCollector : public JPH::CollideShapeBodyCollector
        {
        public:
            AreaActorCollector(const JPH::PhysicsSystem* inSystem, std::vector<JPH::BodyID>* ignoredBodies,
                std::vector<MWWorld::Ptr>* occupiedResult)
                : mSystem(inSystem)
                , mIgnoredBodies(ignoredBodies)
                , mOccupiedResult(occupiedResult)
            {
            }

            virtual void AddHit(const JPH::BodyID& inBodyID) override
            {
                // Check if we should ignore this body
                if (std::binary_search(mIgnoredBodies->begin(), mIgnoredBodies->end(), inBodyID))
                    return;

                // Bool-only callers need to know just if any actor occupies the area.
                if (mOccupiedResult == nullptr)
                {
                    mHasHit = true;
                    ForceEarlyOut();
                    return;
                }

                // If an output array is specified, get body ptrholder
                if (mOccupiedResult)
                {
                    JPH::BodyLockRead lock(mSystem->GetBodyLockInterface(), inBodyID);
                    if (lock.Succeeded())
                    {
                        const JPH::Body& body = lock.GetBody();
                        if (PtrHolder* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData()))
                            mOccupiedResult->push_back(holder->getPtr());
                    }
                }

                mHasHit = true;
            }

            bool hasHit() { return mHasHit; }

        private:
            const JPH::PhysicsSystem* mSystem;
            std::vector<JPH::BodyID>* mIgnoredBodies;
            std::vector<MWWorld::Ptr>* mOccupiedResult;
            bool mHasHit = false;
        };

        // Setup collector and collide body AABBs by the input sphere
        AreaActorCollector collector(&mPhysicsSystem, &ignoredObjects, occupyingActors);
        JPH::DefaultBroadPhaseLayerFilter broadphaseLayerFilter
            = mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers::ACTOR);
        mPhysicsSystem.GetBroadPhaseQuery().CollideSphere(Misc::Convert::toJolt<JPH::Vec3>(position), radius, collector,
            broadphaseLayerFilter, JPH::SpecifiedObjectLayerFilter(Layers::ACTOR));

        return collector.hasHit();
    }

    void PhysicsSystem::reportStats(unsigned int frameNumber, osg::Stats& stats) const
    {
        stats.setAttribute(frameNumber, "Physics Actors", static_cast<double>(mActors.size()));
        stats.setAttribute(frameNumber, "Physics Objects", static_cast<double>(mObjects.size()));
        stats.setAttribute(frameNumber, "Physics Projectiles", static_cast<double>(mProjectiles.size()));
        stats.setAttribute(frameNumber, "Physics HeightFields", static_cast<double>(mHeightFields.size()));
    }

    void PhysicsSystem::reportCollision(const osg::Vec3f& position, const osg::Vec3f& normal)
    {
        if (mDebugDrawEnabled)
            mJoltDebugDrawer->addCollision(position, normal);
    }

    const JPH::BodyLockInterfaceLocking& PhysicsSystem::getBodyLockInterface() const
    {
        return mPhysicsSystem.GetBodyLockInterface();
    }

    const JPH::BodyInterface& PhysicsSystem::getBodyInterface() const
    {
        return mPhysicsSystem.GetBodyInterface();
    }

    ActorFrameData::ActorFrameData(
        Actor& actor, bool inert, bool waterCollision, float slowFall, float waterlevel, bool isPlayer)
        : mPosition()
        , mIsOnGround(actor.getOnGround())
        , mIsOnSlope(actor.getOnSlope())
        , mWalkingOnWater(false)
        , mInert(inert)
        , mPhysicsBody(actor.getPhysicsBody())
        , mSwimLevel(waterlevel
              - (actor.getRenderingHalfExtents().z() * 2
                  * MWBase::Environment::get()
                        .getESMStore()
                        ->get<ESM::GameSetting>()
                        .find("fSwimHeightScale")
                        ->mValue.getFloat()))
        , mSlowFall(slowFall)
        , mRotation()
        , mMovement(actor.velocity())
        , mWaterlevel(waterlevel)
        , mHalfExtentsZ(actor.getHalfExtents().z())
        , mOldHeight(0)
        , mStuckFrames(0)
        , mFlying(MWBase::Environment::get().getWorld()->isFlying(actor.getPtr()))
        , mWasOnGround(actor.getOnGround())
        , mIsAquatic(actor.getPtr().getClass().isPureWaterCreature(actor.getPtr()))
        , mWaterCollision(waterCollision)
        , mSkipCollisionDetection(!actor.getCollisionMode())
        , mIsPlayer(isPlayer)
        , mCollisionMask(actor.getCollisionMask())
    {
    }

    WorldFrameData::WorldFrameData()
        : mIsInStorm(MWBase::Environment::get().getWorld()->isInStorm())
        , mStormDirection(MWBase::Environment::get().getWorld()->getStormDirection())
    {
    }

    LOSRequest::LOSRequest(const std::weak_ptr<Actor>& a1, const std::weak_ptr<Actor>& a2)
        : mResult(false)
        , mStale(false)
        , mAge(0)
    {
        // we use raw actor pointer pair to uniquely identify request
        // sort the pointer value in ascending order to not duplicate equivalent requests, eg. getLOS(A, B) and
        // getLOS(B, A)
        auto* raw1 = a1.lock().get();
        auto* raw2 = a2.lock().get();
        assert(raw1 != raw2);
        if (raw1 < raw2)
        {
            mActors = { a1, a2 };
            mRawActors = { raw1, raw2 };
        }
        else
        {
            mActors = { a2, a1 };
            mRawActors = { raw2, raw1 };
        }
    }

    bool operator==(const LOSRequest& lhs, const LOSRequest& rhs) noexcept
    {
        return lhs.mRawActors == rhs.mRawActors;
    }
}
