#include "openxrinput.hpp"
#include "vranimation.hpp"
#include "vrgui.hpp"
#include "vrpointer.hpp"

#include <osg/BlendFunc>
#include <osg/CullFace>
#include <osg/FrontFace>
#include <osg/Depth>
#include <osg/Drawable>
#include <osg/Fog>
#include <osg/Geometry>
#include <osg/LightModel>
#include <osg/Material>
#include <osg/Math>
#include <osg/MatrixTransform>
#include <osg/Object>
#include <osg/PolygonMode>
#include <osg/PositionAttitudeTransform>
#include <osg/PrimitiveSet>
#include <osg/StateSet>
#include <osg/Uniform>

#include <components/debug/debuglog.hpp>

#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/shadow.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/shader/shadermanager.hpp>

#include <components/settings/settings.hpp>
#include <components/settings/values.hpp>

#include <components/esm3/loadrace.hpp>
#include <components/esm3/loadench.hpp>

#include <components/misc/constants.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/lower.hpp>

#include <components/vr/session.hpp>
#include <components/vr/trackingmanager.hpp>
#include <components/vr/trackingtransform.hpp>
#include <components/vr/vr.hpp>
#include <components/xr/session.hpp>

#include "../mwworld/esmstore.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/weapontype.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwphysics/vrhandphysics.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/vismask.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/player.hpp"

#include <algorithm>
#include <cmath>

namespace MWVR
{
    // Some weapon types, such as spellcast, are classified as melee even though they are not. At least not in the way i
    // want. All the false melee types have negative enum values, but also so does hand to hand. I think this covers all
    // cases
    static bool isMeleeWeapon(int type)
    {
        if (MWMechanics::getWeaponType(type)->mWeaponClass != ESM::WeaponType::Melee)
            return false;
        if (type == ESM::Weapon::HandToHand)
            return true;
        if (type >= 0)
            return true;

        return false;
    }

    bool isFingerBone(std::string_view name, bool leftHand)
    {
        const std::string lower = Misc::StringUtils::lowerCase(name);
        return lower.find(leftHand ? "l finger" : "r finger") != std::string::npos;
    }

    bool isFingerRootBone(std::string_view name, bool leftHand)
    {
        if (!isFingerBone(name, leftHand))
            return false;
        const std::string lower = Misc::StringUtils::lowerCase(name);
        return Misc::StringUtils::ciEndsWith(lower, "finger0") || Misc::StringUtils::ciEndsWith(lower, "finger1")
            || Misc::StringUtils::ciEndsWith(lower, "finger2") || Misc::StringUtils::ciEndsWith(lower, "finger3")
            || Misc::StringUtils::ciEndsWith(lower, "finger4");
    }

    bool worldOrigin(const osg::Node* node, osg::Vec3f& out)
    {
        if (!node)
            return false;
        const auto paths = node->getParentalNodePaths();
        if (paths.empty())
            return false;
        out = osg::computeLocalToWorld(paths.front()).getTrans();
        return true;
    }

    osg::MatrixTransform* findFingerChild(osg::Group* bone, bool leftHand)
    {
        if (!bone)
            return nullptr;
        for (unsigned int i = 0; i < bone->getNumChildren(); ++i)
        {
            osg::Transform* transform = bone->getChild(i)->asTransform();
            osg::MatrixTransform* child = transform ? transform->asMatrixTransform() : nullptr;
            if (child && isFingerBone(child->getName(), leftHand))
                return child;
        }
        return nullptr;
    }

    osg::Vec3f fingerBoneAxisWorld(osg::MatrixTransform* bone)
    {
        const auto paths = bone->getParentalNodePaths();
        if (paths.empty())
            return osg::Vec3f();

        // Use this bone's stable parent-space offset as its local length axis.
        // That sign is fixed (it does not change when the joint curls), so a mirrored
        // right hand keeps the same curl direction as the skinned mesh.
        osg::Vec3d localAxis(bone->getMatrix().getTrans().x(), bone->getMatrix().getTrans().y(),
            bone->getMatrix().getTrans().z());
        if (localAxis.normalize() < 1.0e-4)
            localAxis.set(1.0, 0.0, 0.0);

        const osg::Matrixd world = osg::computeLocalToWorld(paths.front());
        osg::Vec3f axis = osg::Matrixd::transform3x3(localAxis, world);
        if (axis.normalize() < 1.0e-4f)
            return osg::Vec3f();
        return axis;
    }

    void addHandCapsule(
        std::vector<MWPhysics::VRHandBonePhysics>& out, const osg::Vec3f& from, const osg::Vec3f& to, float radius)
    {
        osg::Vec3f dir = to - from;
        const float dist = dir.normalize();
        if (dist < 0.2f)
            return;

        MWPhysics::VRHandBonePhysics part;
        part.mPosition = (from + to) * 0.5f;
        part.mDirection = dir;
        part.mRadius = radius;
        part.mHalfLength = std::max(0.15f, dist * 0.5f - radius);
        out.push_back(part);
    }

    std::vector<MWPhysics::VRHandBonePhysics> collectHandBonePhysics(
        osg::Transform* handNode, const MWRender::Animation::NodeMap& nodeMap, bool leftHand)
    {
        std::vector<MWPhysics::VRHandBonePhysics> parts;
        if (!handNode)
            return parts;

        osg::Vec3f handOrigin;
        if (!worldOrigin(handNode, handOrigin))
            return parts;

        osg::Vec3f knuckleSum;
        int knuckleCount = 0;
        for (const auto& [name, node] : nodeMap)
        {
            if (!node || !isFingerRootBone(name, leftHand))
                continue;
            osg::Vec3f origin;
            if (!worldOrigin(node.get(), origin))
                continue;
            if ((origin - handOrigin).length2() > 40.f * 40.f)
                continue;
            knuckleSum += origin;
            ++knuckleCount;
        }

        constexpr float palmRadius = 2.1f;
        constexpr float fingerRadius = 1.05f;
        if (knuckleCount > 0)
            addHandCapsule(parts, handOrigin, knuckleSum / static_cast<float>(knuckleCount), palmRadius);
        else
        {
            const auto paths = handNode->getParentalNodePaths();
            if (!paths.empty())
            {
                const osg::Vec3f along = osg::computeLocalToWorld(paths.front()).getRotate() * osg::Vec3f(4.f, 0.f, 0.f);
                addHandCapsule(parts, handOrigin, handOrigin + along, palmRadius);
            }
        }

        for (const auto& [name, node] : nodeMap)
        {
            if (!node || node.get() == handNode || !isFingerBone(name, leftHand))
                continue;

            osg::Vec3f from;
            if (!worldOrigin(node.get(), from))
                continue;
            if ((from - handOrigin).length2() > 40.f * 40.f)
                continue;

            osg::Vec3f to;
            if (osg::MatrixTransform* child = findFingerChild(node.get(), leftHand))
            {
                if (!worldOrigin(child, to))
                    continue;
            }
            else
            {
                osg::Vec3f parentOrigin = handOrigin;
                if (node->getNumParents() > 0)
                    worldOrigin(node->getParent(0), parentOrigin);
                osg::Vec3f dir = fingerBoneAxisWorld(node.get());
                if (dir.length2() < 1.0e-6f)
                    continue;
                float len = (from - parentOrigin).length();
                if (len < 0.8f)
                    len = 2.5f;
                to = from + dir * len;
            }
            addHandCapsule(parts, from, to, fingerRadius);
        }

        return parts;
    }

    void appendWireCapsule(osg::Vec3Array& verts, osg::Vec4Array& colors, const MWPhysics::VRHandBonePhysics& part,
        const osg::Vec4f& color)
    {
        osg::Vec3f dir = part.mDirection;
        if (dir.normalize() < 1.0e-4f)
            dir = osg::Vec3f(0.f, 0.f, 1.f);

        osg::Quat rotation;
        rotation.makeRotate(osg::Vec3f(0.f, 0.f, 1.f), dir);
        const osg::Matrixf world = osg::Matrixf::rotate(rotation) * osg::Matrixf::translate(part.mPosition);

        const float radius = std::max(0.2f, part.mRadius);
        const float halfLength = std::max(0.15f, part.mHalfLength);
        constexpr int segments = 12;

        auto addLine = [&](const osg::Vec3f& a, const osg::Vec3f& b) {
            verts.push_back(a * world);
            verts.push_back(b * world);
            colors.push_back(color);
            colors.push_back(color);
        };
        auto ring = [&](float z, float r) {
            for (int i = 0; i < segments; ++i)
            {
                const float a0 = osg::PI * 2.f * static_cast<float>(i) / segments;
                const float a1 = osg::PI * 2.f * static_cast<float>(i + 1) / segments;
                addLine(osg::Vec3f(r * std::cos(a0), r * std::sin(a0), z),
                    osg::Vec3f(r * std::cos(a1), r * std::sin(a1), z));
            }
        };

        ring(halfLength, radius);
        ring(-halfLength, radius);
        ring(halfLength + radius * 0.5f, radius * 0.866f);
        ring(-halfLength - radius * 0.5f, radius * 0.866f);

        const osg::Vec3f top(0.f, 0.f, halfLength + radius);
        const osg::Vec3f bottom(0.f, 0.f, -(halfLength + radius));
        for (int i = 0; i < 4; ++i)
        {
            const float a = osg::PI_2 * static_cast<float>(i);
            const osg::Vec3f spoke(radius * std::cos(a), radius * std::sin(a), 0.f);
            addLine(spoke + osg::Vec3f(0.f, 0.f, halfLength), spoke + osg::Vec3f(0.f, 0.f, -halfLength));
            addLine(spoke + osg::Vec3f(0.f, 0.f, halfLength), top);
            addLine(spoke + osg::Vec3f(0.f, 0.f, -halfLength), bottom);
        }
    }

    osg::ref_ptr<osg::Geometry> createHandPhysicsDebugGeometry()
    {
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        geometry->setName("VRHandPhysicsDebugGeometry");
        geometry->setUseDisplayList(false);
        geometry->setUseVertexBufferObjects(true);
        geometry->setDataVariance(osg::Object::DYNAMIC);
        geometry->setCullingActive(false);
        geometry->setVertexArray(new osg::Vec3Array);
        geometry->setColorArray(new osg::Vec4Array, osg::Array::BIND_PER_VERTEX);
        geometry->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINES, 0, 0));

        osg::StateSet* stateset = geometry->getOrCreateStateSet();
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

        MWBase::Environment::get().getResourceSystem()->getSceneManager()->recreateShaders(geometry, "debug");
        return geometry;
    }

    void updateHandPhysicsDebugGeometry(osg::Geometry* geometry,
        const std::vector<MWPhysics::VRHandBonePhysics>& left, const std::vector<MWPhysics::VRHandBonePhysics>& right)
    {
        osg::Vec3Array* verts = static_cast<osg::Vec3Array*>(geometry->getVertexArray());
        osg::Vec4Array* colors = static_cast<osg::Vec4Array*>(geometry->getColorArray());
        verts->clear();
        colors->clear();

        const osg::Vec4f leftColor(0.1f, 1.f, 1.f, 1.f);
        const osg::Vec4f rightColor(1.f, 0.2f, 1.f, 1.f);
        for (const auto& part : left)
            appendWireCapsule(*verts, *colors, part, leftColor);
        for (const auto& part : right)
            appendWireCapsule(*verts, *colors, part, rightColor);

        verts->dirty();
        colors->dirty();
        osg::DrawArrays* draw = static_cast<osg::DrawArrays*>(geometry->getPrimitiveSet(0));
        draw->setCount(static_cast<GLsizei>(verts->size()));
        geometry->dirtyBound();
        geometry->dirtyDisplayList();
    }

    /// Implements control of a finger by overriding rotation
    class FingerController : public osg::NodeCallback
    {
    public:
        FingerController() {}
        void setEnabled(bool enabled) { mEnabled = enabled; }
        void operator()(osg::Node* node, osg::NodeVisitor* nv);

    private:
        bool mEnabled = true;
    };

    void FingerController::operator()(osg::Node* node, osg::NodeVisitor* nv)
    {
        if (!mEnabled)
        {
            traverse(node, nv);
            return;
        }

        // Since morrowinds assets do not do a particularly good job of imitating natural hands and poses,
        // the best i can do for pointing is to just make it point straight forward. While not
        // totally natural, it works.
        osg::Quat rotate{ 0, 0, 0, 1 };
        auto matrixTransform = node->asTransform()->asMatrixTransform();
        auto matrix = matrixTransform->getMatrix();
        matrix.setRotate(rotate);
        matrixTransform->setMatrix(matrix);

        // Omit nested callbacks to override animations of this node
        osg::ref_ptr<osg::Callback> ncb = getNestedCallback();
        setNestedCallback(nullptr);
        traverse(node, nv);
        setNestedCallback(ncb);
    }

    /// Implements control of a finger by overriding rotation
    class HandController : public osg::NodeCallback
    {
    public:
        HandController() = default;
        void setEnabled(bool enabled) { mEnabled = enabled; }
        void setFingerPointingMode(bool fingerPointingMode) { mFingerPointingMode = fingerPointingMode; }
        void operator()(osg::Node* node, osg::NodeVisitor* nv);

    private:
        bool mEnabled = true;
        bool mFingerPointingMode = false;
    };

    void HandController::operator()(osg::Node* node, osg::NodeVisitor* nv)
    {
        if (!mEnabled)
        {
            traverse(node, nv);
            return;
        }
        float PI_2 = osg::PI_2;
        if (node->getName() == "Bip01 L Hand")
            PI_2 = -PI_2;
        float PI_4 = PI_2 / 2.f;

        osg::Quat rotate{ 0, 0, 0, 1 };
        auto windowManager = MWBase::Environment::get().getWindowManager();
        auto weaponType = MWBase::Environment::get().getWorld()->getActiveWeaponType();
        // Morrowind models do not hold most weapons at a natural angle, so i rotate the hand
        // to more natural angles on weapons to allow more comfortable combat.
        if (!windowManager->isGuiMode() && !mFingerPointingMode)
        {

            switch (weaponType)
            {
                case ESM::Weapon::None:
                case ESM::Weapon::HandToHand:
                case ESM::Weapon::MarksmanThrown:
                case ESM::Weapon::Spell:
                case ESM::Weapon::Arrow:
                case ESM::Weapon::Bolt:
                    // No adjustment
                    break;
                case ESM::Weapon::MarksmanCrossbow:
                    // Crossbow points upwards. Assumedly because i am overriding hand animations.
                    rotate = osg::Quat(PI_4 / 1.05, osg::Vec3{ 0, 1, 0 }) * osg::Quat(0.06, osg::Vec3{ 0, 0, 1 });
                    break;
                case ESM::Weapon::MarksmanBow:
                    // Bow points down by default, rotate it back up a little
                    rotate = osg::Quat(-PI_2 * .10f, osg::Vec3{ 0, 1, 0 });
                    break;
                default:
                    // Melee weapons Need adjustment
                    rotate = osg::Quat(PI_4, osg::Vec3{ 0, 1, 0 });
                    break;
            }
        }

        auto matrixTransform = node->asTransform()->asMatrixTransform();
        auto matrix = matrixTransform->getMatrix();
        matrix.setRotate(rotate);
        matrixTransform->setMatrix(matrix);

        // Omit nested callbacks to override animations of this node
        osg::ref_ptr<osg::Callback> ncb = getNestedCallback();
        setNestedCallback(nullptr);
        traverse(node, nv);
        setNestedCallback(ncb);
    }

    class ConfigureCullVisitor : public osg::NodeVisitor
    {
    public:
        ConfigureCullVisitor(bool enable)
            : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            , mEnable(enable)
        {
        }

        void apply(osg::Drawable& node) override { node.setCullingActive(mEnable); }
        void apply(osg::Geometry& node) override { node.setCullingActive(mEnable); }

        bool mEnable;
    };

    /// Implements control of weapon direction
    class WeaponDirectionController : public osg::NodeCallback
    {
    public:
        WeaponDirectionController() = default;
        void setEnabled(bool enabled) { mEnabled = enabled; }
        void operator()(osg::Node* node, osg::NodeVisitor* nv);

    private:
        bool mEnabled = true;
    };

    void WeaponDirectionController::operator()(osg::Node* node, osg::NodeVisitor* nv)
    {
        if (!mEnabled)
        {
            traverse(node, nv);
            return;
        }

        // Arriving here implies a parent, no need to check
        auto parent = static_cast<osg::MatrixTransform*>(node->getParent(0));

        osg::Quat rotate{ 0, 0, 0, 1 };
        auto weaponType = MWBase::Environment::get().getWorld()->getActiveWeaponType();
        switch (weaponType)
        {
            case ESM::Weapon::MarksmanThrown:
            case ESM::Weapon::Spell:
            case ESM::Weapon::Arrow:
            case ESM::Weapon::Bolt:
            case ESM::Weapon::HandToHand:
            case ESM::Weapon::MarksmanBow:
            case ESM::Weapon::MarksmanCrossbow:
                // Rotate to point straight forward, reverting any rotation of the hand to keep aim consistent.
                rotate = parent->getInverseMatrix().getRotate();
                rotate = osg::Quat(-osg::PI_2, osg::Vec3{ 0, 0, 1 }) * rotate;
                break;
            default:
                // Melee weapons point straight up from the hand
                rotate = osg::Quat(osg::PI_2, osg::Vec3{ 1, 0, 0 });
                break;
        }

        auto matrixTransform = node->asTransform()->asMatrixTransform();
        auto matrix = matrixTransform->getMatrix();
        matrix.setRotate(rotate);
        matrixTransform->setMatrix(matrix);

        traverse(node, nv);
    }

    /// Implements control of the weapon pointer
    class WeaponPointerController : public osg::NodeCallback
    {
    public:
        WeaponPointerController() = default;
        void setEnabled(bool enabled) { mEnabled = enabled; }
        void operator()(osg::Node* node, osg::NodeVisitor* nv);

    private:
        bool mEnabled = true;
    };

    void WeaponPointerController::operator()(osg::Node* node, osg::NodeVisitor* nv)
    {
        if (!mEnabled)
        {
            traverse(node, nv);
            return;
        }

        auto matrixTransform = node->asTransform()->asMatrixTransform();
        auto world = MWBase::Environment::get().getWorld();
        auto weaponType = world->getActiveWeaponType();
        auto windowManager = MWBase::Environment::get().getWindowManager();

        if (!isMeleeWeapon(weaponType) && !windowManager->isGuiMode())
        {
            // Ranged weapons should show a pointer to where they are targeting
            matrixTransform->setMatrix(osg::Matrix::scale(1.f, 64.f, 1.f));
        }
        else
        {
            matrixTransform->setMatrix(osg::Matrix::scale(1.f, 64.f, 1.f));
        }

        // First, update the base of the finger to the overriding orientation

        traverse(node, nv);
    }

    class TrackingController
    {
    public:
        TrackingController(std::shared_ptr<VR::Space> space, osg::Vec3 baseOffset, bool left, bool mirror)
            : mSpace(space)
            , mTransform(nullptr)
            , mBaseOffset(baseOffset)
            , mBaseOrientation(osg::PI_2, osg::Vec3f(0, 0, 1))
            , mLeft(left)
            , mMirror(mirror)
        {
            if (left)
                mBaseOrientation = osg::Quat(osg::PI, osg::Vec3f(1, 0, 0)) * mBaseOrientation;
        }

        void update(osg::MatrixTransform& transform)
        {
            if (!mTransform)
                return;

            auto tp = mSpace->locateInWorld();
            if (!tp.status)
                return;

            auto orientation = mBaseOrientation * tp.pose.orientation;

            // Undo the wrist translate
            // TODO: I'm sure this could bee a lot less hacky
            // But i'll defer that to whenever we get inverse cinematics so i can track the hand directly.
            auto* hand = mTransform->getChild(0);
            auto handMatrix = hand->asTransform()->asMatrixTransform()->getMatrix();
            auto position = tp.pose.position.asMWUnits() - (orientation * handMatrix.getTrans());

            // Center hand mesh on tracking
            // The base offset is an estimate from trial and error.
            position -= orientation * mBaseOffset;
            auto offset = VR::Session::instance().getHandsOffset();
            if (mLeft)
                offset.x() = -offset.x();
            position += tp.pose.orientation * offset;

            osg::Matrix worldToLocal = osg::computeWorldToLocal(mTransform->getParentalNodePaths()[0]);
            osg::Matrix localToWorld = osg::Matrix::identity();
            // New transform based on tracking.
            localToWorld.preMultTranslate(position);
            localToWorld.preMultRotate(orientation);

            // Finally, set transform
            auto scale = osg::Matrix::scale(1.f, mMirror ? -1.f : 1.f, 1.f);
            mTransform->setMatrix(scale * localToWorld * worldToLocal * mTransform->getMatrix());
        }

        void setTransform(osg::MatrixTransform* transform) {
            if (mTransform)
                mTransform->setCullingActive(true);
            mTransform = transform;
            if (mTransform)
                mTransform->setCullingActive(false);
        }

        std::shared_ptr<VR::Space> mSpace;
        osg::ref_ptr<osg::MatrixTransform> mTransform;
        osg::Vec3 mBaseOffset;
        osg::Quat mBaseOrientation;
        bool mLeft;
        bool mMirror;
    };

    VRAnimation::VRAnimation(const MWWorld::Ptr& ptr, osg::ref_ptr<osg::Group> parentNode,
        Resource::ResourceSystem* resourceSystem, bool disableSounds, osg::ref_ptr<osg::Group> sceneRoot)
        // Note that i let it construct as 3rd person and then later update it to VM_VRFirstPerson
        // when the character controller updates
        : MWRender::NpcAnimation(ptr, parentNode, resourceSystem, disableSounds, VM_Normal, 55.f)
        // The player model needs to be pushed back a little to make sure the player's view point is naturally
        // protruding Pushing the camera forward instead would produce an unnatural extra movement when rotating the
        // player model.
        , mModelOffset(new osg::MatrixTransform(osg::Matrix::translate(osg::Vec3(0, -15, 0))))
        , mCrosshairsEnabled(false)
        , mSceneRoot(sceneRoot)
    {
        // mReferenceSpace = XR::Session::instance().getReferenceSpace(XR_REFERENCE_SPACE_TYPE_LOCAL);
        mLeftHandPath = VR::stringToXrPath(VR::Paths::LEFT_HAND);
        mRightHandPath = VR::stringToXrPath(VR::Paths::RIGHT_HAND);

        mWeaponDirectionTransform = new osg::MatrixTransform();
        mWeaponDirectionTransform->setName("Weapon Direction");
        mWeaponDirectionTransform->setUpdateCallback(new WeaponDirectionController);

        mModelOffset->setName("ModelOffset");

        mWeaponPointerTransform = new osg::MatrixTransform();
        mWeaponPointerTransform->setMatrix(osg::Matrix::scale(0.f, 0.f, 0.f));
        mWeaponPointerTransform->setName("Weapon Pointer");
        mWeaponPointerTransform->setUpdateCallback(new WeaponPointerController);
        // mWeaponDirectionTransform->addChild(mWeaponPointerTransform);

        auto& xrInput = OpenXRInput::instance();

        // Morrowind's meshes do not point forward by default and need re-positioning and orientation.
        osg::Vec3 offset{ 15, 0, 0 };

        for (int i = 0; i < 2; i++)
        {
            XrPath path = i == 0 ? mLeftHandPath : mRightHandPath;
            auto& ctx = mVrControllers[path] = {};
            ctx.topLevelPath = path;
            if (VR::getLeftHandedMode())
                ctx.spaceName = i == 1 ? OpenXRInput::LeftHandAim : OpenXRInput::RightHandAim;
            else
                ctx.spaceName = i == 0 ? OpenXRInput::LeftHandAim : OpenXRInput::RightHandAim;
            ctx.forearmBone = i == 0 ? "bip01 l forearm" : "bip01 r forearm";
            ctx.forearmController = std::make_unique<TrackingController>(
                xrInput.getSpace(ctx.spaceName), offset, i == 0, VR::getLeftHandedMode());
            ctx.handBone = i == 0 ? "Bip01 L Hand" : "Bip01 R Hand";
            ctx.handController = new HandController;
            ctx.indexFingerBone[0] = i == 0 ? "bip01 l finger1" : "bip01 r finger1";
            ctx.indexFingerControllers[0] = new FingerController;
            ctx.indexFingerBone[1] = i == 0 ? "bip01 l finger2" : "bip01 r finger2";
            ctx.indexFingerControllers[1] = new FingerController;
        }
    }

    VRAnimation::~VRAnimation()
    {
        auto world = MWBase::Environment::get().getWorld();
        world->setVRHandPhysics(0, {}, false);
        world->setVRHandPhysics(1, {}, false);
        if (mHandPhysicsDebugRoot && mHandPhysicsDebugRoot->getNumParents() > 0)
            mHandPhysicsDebugRoot->getParent(0)->removeChild(mHandPhysicsDebugRoot);
    }

    void VRAnimation::setViewMode(NpcAnimation::ViewMode viewMode)
    {
        if (viewMode != VM_VRFirstPerson && viewMode != VM_VRNormal)
        {
            Log(Debug::Warning)
                << "Attempted to set view mode of VRAnimation to non-vr mode. Defaulted to VM_VRFirstPerson.";
            viewMode = VM_VRFirstPerson;
        }
        NpcAnimation::setViewMode(viewMode);
        return;
    }

    void VRAnimation::updateParts()
    {
        NpcAnimation::updateParts();

        if (mViewMode == VM_VRFirstPerson)
        {
            // Hide everything other than hands
            removeIndividualPart(ESM::PartReferenceType::PRT_Hair);
            removeIndividualPart(ESM::PartReferenceType::PRT_Head);
            removeIndividualPart(ESM::PartReferenceType::PRT_LForearm);
            removeIndividualPart(ESM::PartReferenceType::PRT_LUpperarm);
            removeIndividualPart(ESM::PartReferenceType::PRT_LWrist);
            removeIndividualPart(ESM::PartReferenceType::PRT_RForearm);
            removeIndividualPart(ESM::PartReferenceType::PRT_RUpperarm);
            removeIndividualPart(ESM::PartReferenceType::PRT_RWrist);
            removeIndividualPart(ESM::PartReferenceType::PRT_Cuirass);
            removeIndividualPart(ESM::PartReferenceType::PRT_Groin);
            removeIndividualPart(ESM::PartReferenceType::PRT_Neck);
            removeIndividualPart(ESM::PartReferenceType::PRT_Skirt);
            removeIndividualPart(ESM::PartReferenceType::PRT_Tail);
            removeIndividualPart(ESM::PartReferenceType::PRT_LLeg);
            removeIndividualPart(ESM::PartReferenceType::PRT_RLeg);
            removeIndividualPart(ESM::PartReferenceType::PRT_LAnkle);
            removeIndividualPart(ESM::PartReferenceType::PRT_RAnkle);
            removeIndividualPart(ESM::PartReferenceType::PRT_LKnee);
            removeIndividualPart(ESM::PartReferenceType::PRT_RKnee);
            removeIndividualPart(ESM::PartReferenceType::PRT_LFoot);
            removeIndividualPart(ESM::PartReferenceType::PRT_RFoot);
            removeIndividualPart(ESM::PartReferenceType::PRT_LPauldron);
            removeIndividualPart(ESM::PartReferenceType::PRT_RPauldron);
        }
        else
        {
            removeIndividualPart(ESM::PartReferenceType::PRT_LForearm);
            removeIndividualPart(ESM::PartReferenceType::PRT_LWrist);
            removeIndividualPart(ESM::PartReferenceType::PRT_RForearm);
            removeIndividualPart(ESM::PartReferenceType::PRT_RWrist);
        }

        updateCharHeight();
    }

    void VRAnimation::updateCrosshairs()
    {
        if (!mCrosshairsEnabled)
            return;

        mCrosshairAmmo->hide();
        mCrosshairSpell->hide();
        mCrosshairThrown->hide();

        if (MWBase::Environment::get().getWindowManager()->isGuiMode())
            return;

        if (VR::getKBMouseModeActive())
        {
        }

        if (isArrowAttached())
        {
            if (VR::getKBMouseModeActive())
            {
                mCrosshairAmmo->setParent(mKBMouseCrosshairTransform);
                mCrosshairAmmo->setOffset(100.f);
                mCrosshairAmmo->setStretch(200.f);
            }
            else
            {
                mCrosshairAmmo->setParent(getArrowBone());
                mCrosshairAmmo->setStretch(100.f);
                mCrosshairAmmo->setOffset(15.f);
            }
            mCrosshairAmmo->show();
        }
        else
        {
            mCrosshairAmmo->hide();
            mCrosshairAmmo->setParent(nullptr);
        }

        const MWWorld::Class& cls = mPtr.getClass();
        MWWorld::InventoryStore& inv = cls.getInventoryStore(mPtr);
        MWMechanics::CreatureStats& stats = cls.getCreatureStats(mPtr);

        mCrosshairSpell->hide();
        mCrosshairSpell->setParent(nullptr);
        mCrosshairThrown->hide();
        mCrosshairThrown->setParent(nullptr);

        if (stats.getDrawState() == MWMechanics::DrawState::Spell)
        {
            auto selectedSpell = MWBase::Environment::get().getWindowManager()->getSelectedSpell();
            ;
            auto world = MWBase::Environment::get().getWorld();
            bool isMagicItem = false;

            if (selectedSpell.empty())
            {
                if (inv.getSelectedEnchantItem() != inv.end())
                {
                    const MWWorld::Ptr& enchantItem = *inv.getSelectedEnchantItem();
                    selectedSpell = enchantItem.getClass().getEnchantment(enchantItem);
                    isMagicItem = true;
                }
            }

            const MWWorld::ESMStore& store = world->getStore();
            const ESM::EffectList* effectList = nullptr;
            if (isMagicItem)
            {
                const ESM::Enchantment* enchantment = store.get<ESM::Enchantment>().find(selectedSpell);
                if (enchantment)
                    effectList = &enchantment->mEffects;
            }
            else
            {
                const ESM::Spell* spell = store.get<ESM::Spell>().find(selectedSpell);
                if (spell)
                    effectList = &spell->mEffects;
            }

            int rangeType = ESM::RT_Self;
            if (effectList)
            {
                for (auto& effect : effectList->mList)
                {
                    rangeType = std::max(rangeType, effect.mData.mRange);
                }
            }

            if (rangeType > 0)
            {
                if (VR::getKBMouseModeActive())
                {
                    mCrosshairSpell->setParent(mKBMouseCrosshairTransform);
                    mCrosshairSpell->setOffset(100.f);
                    mCrosshairSpell->setStretch(200.f);
                }
                else
                {
                    mCrosshairSpell->setParent(mWeaponDirectionTransform);
                    if (rangeType == 1)
                        mCrosshairSpell->setStretch(25.f);
                    else if (rangeType == 2)
                        mCrosshairSpell->setStretch(100.f);
                    mCrosshairSpell->setOffset(15.f);
                }
                mCrosshairSpell->show();
            }
        }
        else if (stats.getDrawState() == MWMechanics::DrawState::Weapon)
        {
            // TODO: Should probably create an accessor for Slot_CarriedRight's WeaponType so this verbose code
            // doens't have to be repeated everywhere.
            MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (weapon != inv.end() && weapon->getType() == ESM::Weapon::sRecordId)
            {
                int type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
                ESM::WeaponType::Class weapclass = MWMechanics::getWeaponType(type)->mWeaponClass;
                if (weapclass == ESM::WeaponType::Thrown)
                {
                    if (VR::getKBMouseModeActive())
                    {
                        mCrosshairThrown->setParent(mKBMouseCrosshairTransform);
                        mCrosshairThrown->setOffset(100.f);
                        mCrosshairThrown->setStretch(200.f);
                    }
                    else
                    {
                        mCrosshairThrown->setParent(mWeaponDirectionTransform);
                        mCrosshairThrown->setStretch(100.f);
                        mCrosshairThrown->setOffset(15.f);
                    }
                    mCrosshairThrown->show();
                }
            }
        }
    }

    void VRAnimation::updateCharHeight()
    {
        // Compute an approximate character height (eye level)
        // auto playerPtr = MWMechanics::getPlayer();
        // const MWWorld::LiveCellRef<ESM::NPC>* ref = playerPtr.get<ESM::NPC>();
        // const ESM::Race* race
        //    = MWBase::Environment::get().getWorld()->getStore().get<ESM::Race>().find(ref->mBase->mRace);
        // bool isMale = ref->mBase->isMale();
        // float charHeightFactor = isMale ? race->mData.mMaleHeight : race->mData.mFemaleHeight;
        // auto charHeightBase
        //    = Stereo::Unit::fromMeters(Settings::Manager::getFloat("character base height", "VR Debug"));
        // auto charHeight = charHeightBase * charHeightFactor;
        // VR::Session::instance().setCharHeight(charHeight);
        // Log(Debug::Verbose) << "Calculated character height: " << charHeight.asMeters();

        // Use the actual animation to directly get the character's height
        auto root = mObjectRoot;
        auto head = getNode("Bip01 Head");
        if (root && head)
        {
            // The head geometry needs to exist to find a rough estimate of the eye line.
            // This assumes we're using the 3rd person animation, which should be the case.
            if (mPartPriorities[ESM::PRT_Head] < 1 && !mHeadModel.empty())
                addOrReplaceIndividualPart(ESM::PRT_Head, -1, 1, mHeadModel);
            if (head->computeBound().radius() > 1.f)
            {
                auto path = head->getParentalNodePaths(root)[0];
                auto m = osg::computeLocalToWorld(path);
                mCharHeight = m.getTrans().z() + head->computeBound().radius();
            }
            removeIndividualPart(ESM::PRT_Head);
        }
    }

    void VRAnimation::updateSpace()
    {
        auto localRef = OpenXRInput::instance().getSpace(OpenXRInput::DefaultReferenceSpaceLocal);
        auto viewRef = OpenXRInput::instance().getSpace(OpenXRInput::DefaultReferenceSpaceView);
        auto viewPose = viewRef->locate(*localRef);
        if (!viewPose.status)
            return;
        auto pose = viewPose.pose;
        float newYaw = 0.f;
        float oldYaw = 0.f;
        float pitch = 0.f;
        float roll = 0.f;
        Stereo::getEulerAngles(mHeadPoseInLocalSpace.orientation, oldYaw, pitch, roll);
        Stereo::getEulerAngles(pose.orientation, newYaw, pitch, roll);
        mHeadPoseInLocalSpace = pose;
        float characterYaw = mPtr.getRefData().getPosition().rot[2];
        float characterYawDiff = characterYaw - mCharacterYaw;

        mCharacterYaw = newYaw - oldYaw + characterYaw;
        auto world = MWBase::Environment::get().getWorld();
        world->rotateObject(mPtr, osg::Vec3f(pitch, 0.f, mCharacterYaw), MWBase::RotationFlag_none);

        if (mRecenter)
        {
            Log(Debug::Verbose) << "VRAnimation: Recenter( vertical=" << VR::getShouldRecenterZ() << ", horizontal=" << VR::getShouldRecenterXY() << ")";

            mRecenter = false;
        }
        // else
        {
            // Something else rotated the character. Modify the local space pose accordingly.
            mCharLocalSpacePose.orientation
                = osg::Quat(characterYawDiff, osg::Vec3d(0, 0, -1)) * mCharLocalSpacePose.orientation;
        }
        updateLocalSpaceWorldPose();

        for (auto& it : mVrControllers)
        {
            if (!it.second.enabled)
                continue;

            if (auto* bone = getBoneByName(it.second.forearmBone))
            {
                it.second.forearmController->update(*bone->asTransform()->asMatrixTransform());
            }
        }
        if (mSkeleton)
        {
            mSkeleton->markBoneMatriceDirty();
        }

        osg::Vec2 offset = osg::Vec2(0, 0);
        if (Settings::vr().mHandDirectedMovement && !VR::getKBMouseModeActive())
        {
            // The baseline behavior is view directed movement. To make hand directed movement, simply add
            // the rotation from view to hand.
            // I compute this by locating the hand relative to view and computing yaw/pitch of that, using a direction vector
            // to ignore roll
            auto hand = VR::getLeftHandedMode() ? MWVR::OpenXRInput::RightHandAim : MWVR::OpenXRInput::LeftHandAim;
            if (auto space = MWVR::OpenXRInput::instance().getSpace(hand))
            {
                auto tp = space->locate(*VR::Session::instance().getReferenceSpace(VR::ReferenceSpace::View));
                if (!!tp.status)
                {
                    // Compute the directional vector
                    auto forward = osg::Vec3(0, 1, 0);
                    auto dir = tp.pose.orientation * forward;
                    // Simple trigonometry to compute yaw/pitch
                    offset = osg::Vec2(std::asin(-dir.z()), std::atan2(dir.x(), dir.y()));
                }
            }
        }
        VR::Session::instance().setMovementAngleOffset(offset);

        const bool showPhysicsColliders = Settings::vr().mShowPhysicsColliders;
        if (!showPhysicsColliders)
        {
            if (mHandPhysicsDebugRoot)
                mHandPhysicsDebugRoot->setNodeMask(0);
        }
        else if (!mHandPhysicsDebugRoot && mSceneRoot)
        {
            mHandPhysicsDebugRoot = new osg::Group;
            mHandPhysicsDebugRoot->setName("VRHandPhysicsDebug");
            mHandPhysicsDebugRoot->setNodeMask(MWRender::Mask_Pointer);
            mHandPhysicsDebugRoot->setCullingActive(false);
            applyOverlayPass(*mHandPhysicsDebugRoot->getOrCreateStateSet(), OverlayPass::Pointer);
            mHandPhysicsDebugGeom = createHandPhysicsDebugGeometry();
            mHandPhysicsDebugRoot->addChild(mHandPhysicsDebugGeom);
            mSceneRoot->addChild(mHandPhysicsDebugRoot);
        }
        else if (mHandPhysicsDebugRoot)
            mHandPhysicsDebugRoot->setNodeMask(MWRender::Mask_Pointer);

        std::vector<MWPhysics::VRHandBonePhysics> leftBones;
        std::vector<MWPhysics::VRHandBonePhysics> rightBones;
        for (int i = 0; i < 2; ++i)
        {
            const XrPath path = i == 0 ? mLeftHandPath : mRightHandPath;
            const auto it = mVrControllers.find(path);
            bool enabled = it != mVrControllers.end() && it->second.enabled;
            std::vector<MWPhysics::VRHandBonePhysics> bones;
            if (enabled)
            {
                const auto bone = mNodeMap.find(it->second.handBone);
                if (bone != mNodeMap.end() && bone->second)
                {
                    bones = collectHandBonePhysics(bone->second, mNodeMap, i == 0);
                    if (bones.empty())
                        enabled = false;
                }
                else
                    enabled = false;
            }
            world->setVRHandPhysics(i, bones, enabled);
            if (i == 0)
                leftBones = std::move(bones);
            else
                rightBones = std::move(bones);
        }
        if (showPhysicsColliders && mHandPhysicsDebugGeom)
            updateHandPhysicsDebugGeometry(mHandPhysicsDebugGeom, leftBones, rightBones);
    }

    void VRAnimation::modifyMovement(osg::Vec3& movement) 
    {
    }

    void VRAnimation::addControllers()
    {
        NpcAnimation::addControllers();
        updateTrackingControllers();
        mSkeleton->setIsTracked(true);

        ConfigureCullVisitor configureCullVisitor(false);
        mObjectRoot->accept(configureCullVisitor);

        osg::ref_ptr<osg::StateSet> stateSet = mObjectRoot->getOrCreateStateSet();
        stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    }

    void VRAnimation::setWorldOverlay(bool overlay)
    {
        if (!mObjectRoot)
            return;
        applyOverlayPass(
            *mObjectRoot->getOrCreateStateSet(), overlay ? OverlayPass::Hands : OverlayPass::Inherit);
    }

    void VRAnimation::updateTrackingControllers()
    {
        for (auto& it : mVrControllers)
        {
            disableTracking(it.second.topLevelPath);
            if (VR::getControllerActive(it.second.topLevelPath))
                enableTracking(it.second.topLevelPath);
        }

        auto hand = mNodeMap.find("Bip01 R Hand");
        if (hand != mNodeMap.end())
        {
            hand->second->removeChild(mWeaponDirectionTransform);
            hand->second->addChild(mWeaponDirectionTransform);
        }
    }

    void VRAnimation::enableTracking(XrPath path)
    {
        auto& ctx = mVrControllers[path];

        auto forearm = mNodeMap.find(ctx.forearmBone);
        if (forearm != mNodeMap.end())
        {
            ctx.forearmController->setTransform(forearm->second);
        }

        auto hand = mNodeMap.find(ctx.handBone);
        if (hand != mNodeMap.end())
        {
            auto node = hand->second;
            node->addUpdateCallback(ctx.handController);
        }

        auto finger1 = mNodeMap.find(ctx.indexFingerBone[0]);

        if (finger1 != mNodeMap.end())
        {
            auto& base_joint = finger1->second;
            auto second_joint = base_joint->getChild(0)->asTransform()->asMatrixTransform();

            base_joint->addUpdateCallback(ctx.indexFingerControllers[0]);
            if (second_joint)
                second_joint->addUpdateCallback(ctx.indexFingerControllers[1]);
        }

        ctx.enabled = true;
    }

    void VRAnimation::disableTracking(XrPath path) {
        auto& ctx = mVrControllers[path];
        ctx.forearmController->setTransform(nullptr);
        auto forearm = mNodeMap.find(ctx.forearmBone);
        if (forearm != mNodeMap.end())
        {
            ConfigureCullVisitor configureCullVisitor(true);
            forearm->second->accept(configureCullVisitor);
        }

        auto hand = mNodeMap.find(ctx.handBone);
        if (hand != mNodeMap.end())
        {
            auto node = hand->second;
            node->removeUpdateCallback(ctx.handController);
        }

        auto finger1 = mNodeMap.find(ctx.indexFingerBone[0]);

        if (finger1 != mNodeMap.end())
        {
            auto& base_joint = finger1->second;
            auto second_joint = base_joint->getChild(0)->asTransform()->asMatrixTransform();

            base_joint->removeUpdateCallback(ctx.indexFingerControllers[0]);
            if (second_joint)
                second_joint->removeUpdateCallback(ctx.indexFingerControllers[1]);
        }
        ctx.enabled = false;
    }

    void VRAnimation::enablePointer(XrPath topLevelPath, bool enable) 
    {
        auto& ctx = mVrControllers[topLevelPath];
        ctx.handController->setFingerPointingMode(enable);
        ctx.indexFingerControllers[0]->setEnabled(enable);
        ctx.indexFingerControllers[1]->setEnabled(enable);
    }

    void VRAnimation::enableHeadAnimation(bool)
    {
        NpcAnimation::enableHeadAnimation(false);
    }

    void VRAnimation::setAccurateAiming(bool)
    {
        NpcAnimation::setAccurateAiming(false);
    }

    void VRAnimation::enablePointers(bool left, bool right)
    {
        if (VR::getLeftHandedMode())
            std::swap(left, right);
        enablePointer(mLeftHandPath, left);
        enablePointer(mRightHandPath, right);
    }

    void VRAnimation::setEnableCrosshairs(bool enable)
    {
        if (enable == mCrosshairsEnabled)
            return;

        mCrosshairsEnabled = enable;

        if (enable)
        {
            mCrosshairAmmo = std::make_unique<Crosshair>(nullptr, osg::Vec3f(0.66f, 1.f, 0.66f), 0.1f, 0.40f, false);
            mCrosshairAmmo->setStretch(100.f);
            mCrosshairAmmo->setWidth(0.1f);
            mCrosshairAmmo->setOffset(15.f);
            mCrosshairAmmo->show();
            mCrosshairThrown = std::make_unique<Crosshair>(nullptr, osg::Vec3f(0.66f, 0.66f, 1.f), 0.1f, 0.40f, false);
            mCrosshairThrown->setStretch(100.f);
            mCrosshairThrown->setWidth(0.1f);
            mCrosshairThrown->setOffset(15.f);
            mCrosshairThrown->show();
            mCrosshairSpell = std::make_unique<Crosshair>(nullptr, osg::Vec3f(1.f, 1.f, 1.f), 0.1f, 0.40f, false);
            mCrosshairSpell->setStretch(100.f);
            mCrosshairSpell->setWidth(0.1f);
            mCrosshairSpell->setOffset(15.f);
            mCrosshairSpell->show();

            mKBMouseCrosshairTransform = new VR::SpaceTransform(OpenXRInput::instance().getSpace(OpenXRInput::DefaultReferenceSpaceView));
            //mKBMouseCrosshairTransform->setReferenceFrame(osg::Transform::ABSOLUTE_RF);
            mSceneRoot->addChild(mKBMouseCrosshairTransform);
        }
        else
        {
            mCrosshairAmmo = nullptr;
            mCrosshairThrown = nullptr;
            mCrosshairSpell = nullptr;

            mSceneRoot->removeChild(mKBMouseCrosshairTransform);
            mKBMouseCrosshairTransform = nullptr;
        }
    }

    void VRAnimation::updateLocalSpaceWorldPose()
    {
        auto origin = mObjectRoot->getParent(0);
        auto worldMatrix = osg::computeLocalToWorld(origin->getParentalNodePaths()[0]);
        auto trans = worldMatrix.getTrans();
        trans.z() += mCharHeight;
        Stereo::Pose originPose = { Stereo::Position::fromMWUnits(trans), osg::Quat{ 0, 0, 0, 1 } };
        XR::Session::instance().setReferenceWorldPose(originPose + mCharLocalSpacePose);
    }

    void VRAnimation::recenter()
    {
        mRecenter = true;
    }

    void VRAnimation::onInteractionProfileActiveChanged(XrPath topLevelPath, bool isActive) 
    {
        updateTrackingControllers();
    }

    void VRAnimation::addAnimSource(std::string_view model, const std::string& baseModel) 
    {
        Animation::addAnimSource(model, baseModel);
        updateCharHeight();
    }
}
