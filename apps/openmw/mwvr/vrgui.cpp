#include "vrgui.hpp"
#include "vrinputmanager.hpp"

#include <algorithm>
#include <cmath>

#include "openxrinput.hpp"
#include "vrpointer.hpp"

#include <osg/BlendFunc>
#include <osg/ClipNode>
#include <osg/Depth>
#include <osg/Fog>
#include <osg/FrontFace>
#include <osg/LightModel>
#include <osg/Material>
#include <osg/Matrix>
#include <osg/Texture2D>

#include <osgUtil/RenderBin>
#include <osgViewer/Renderer>
#include <osgViewer/Viewer>

#include <components/misc/constants.hpp>
#include <components/myguiplatform/additivelayer.hpp>
#include <components/myguiplatform/myguirendermanager.hpp>
#include <components/myguiplatform/scalinglayer.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/rtt.hpp>
#include <components/sceneutil/shadow.hpp>
#include <components/sceneutil/visitor.hpp>
#include <components/settings/values.hpp>
#include <components/shader/shadermanager.hpp>
#include <components/vr/rendertoswapchain.hpp>
#include <components/vr/session.hpp>
#include <components/vr/trackingmanager.hpp>
#include <components/vr/viewer.hpp>

#include "../mwrender/camera.hpp"
#include "../mwrender/renderbin.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/util.hpp"
#include "../mwrender/vismask.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwgui/windowbase.hpp"
#include "../mwinput/mousemanager.hpp"

#include <MyGUI_FactoryManager.h>
#include <MyGUI_ILayer.h>
#include <MyGUI_LayerManager.h>
#include <MyGUI_InputManager.h>
#include <MyGUI_OverlappedLayer.h>
#include <MyGUI_SharedLayer.h>
#include <MyGUI_Widget.h>
#include <MyGUI_WidgetManager.h>
#include <MyGUI_Window.h>

namespace MWVR
{
    namespace
    {
        const static std::set<std ::string> resizableWindowLayers = { "InventoryCompanionWindow", "DialogueWindow",
            "InventoryWindow", "StatsWindow", "MapWindow", "SpellWindow" };

        static std::set<std::string> defaultPickableLayers = { "HUD_3D", "InventoryCompanionWindow", "InventoryWindow",
            "SpellWindow", "MapWindow", "StatsWindow", "DialogueWindow", "ServiceWindow", "JournalBooks", "Debug",
            "MainMenuBackground", "MainMenu", "Settings", "Console", "RadialMenu", "LoadingScreenBackground", "LoadingScreen", "Modal",
                  "ListBox", "Popup", "Video", "InputBlocker", "VideoPlayer", "VirtualKeyboard", "Windows" };

        // Compile-time switch for hover tooltips next to the pointer. Also gated by
        // settings.cfg [VR] "tooltip at pointer" so it can be turned off without a rebuild.
        constexpr bool EnableTooltipAtPointer = false;

        // Since the MODE stack cannot always inform us what should be in front, and MyGUI doesn't expose this
        // information, i have to manually re-compute what the actual priorities are
        std::map<std::string, int> autoLayerPriorities(const std::vector<std::string>& layers)
        {
            std::map<std::string, int> res;
            int priority = 0;
            for (auto& layer : layers)
                res[layer] = priority++;
            return res;
        }
        std::map<std::string, int> layerPriorities = autoLayerPriorities({
            "FadeToBlack",
            "HitOverlay",
            "HUD",
            "InventoryCompanionWindow",
            "InventoryWindow",
            "SpellWindow",
            "MapWindow",
            "StatsWindow",
            "DialogueWindow",
            "ServiceWindow",
            "JournalBooks",
            "Windows",
            "Debug",
            "Tooltip",
            "Notification",
            "DragAndDrop",
            "DrowningBar",
            "MainMenuBackground",
            "MainMenu",
            "Settings",
            "Console",
            "RadialMenu",
            "LoadingScreenBackground",
            "LoadingScreen",
            "Modal",
            "ListBox",
            "Popup",
            "Video",
            "InputBlocker",
            "VideoPlayer",
            "VirtualKeyboard",
            "Pointer",
        });

        int getLayerPriority(const std::string& layer)
        {
            auto it = layerPriorities.find(layer);
            if (it == layerPriorities.end())
                return 0;
            return it->second;
        }
    }

    // When making a circle of a given radius of equally wide planes separated by a given angle, what is the width
    // static osg::Vec2 radiusAngleWidth(float radius, float angleRadian)
    // {
    //     const float width = std::fabs(2.f * radius * tanf(angleRadian / 2.f));
    //     return osg::Vec2(width, width);
    // }

    class GUIRTT : public SceneUtil::RTTNode
    {
    public:
        GUIRTT(int width, int height, osg::Vec4 clearColor, osg::ref_ptr<osg::Node> scene)
            : RTTNode(width, height, 1, true, 0, StereoAwareness::Unaware, false)
            , mScene(scene)
            , mClearColor(clearColor)
        {
        }

        void setDefaults(osg::Camera* camera) override
        {
            camera->setCullingActive(false);

            // Make the texture just a little transparent to feel more natural in the game world.
            camera->setClearColor(mClearColor);
            setColorBufferInternalFormat(GL_RGBA8);

            camera->setReferenceFrame(osg::Camera::ABSOLUTE_RF);
            camera->setComputeNearFarMode(osg::CullSettings::DO_NOT_COMPUTE_NEAR_FAR);
            setName("GUICamera");
            camera->setName("GUICamera_");

            camera->setCullMask(MWRender::Mask_GUI);
            camera->setCullMaskLeft(MWRender::Mask_GUI);
            camera->setCullMaskRight(MWRender::Mask_GUI);

            // Although this is strictly speaking a RenderToTexture node, we cannot use the Mask_RenderToTexture mask
            // since it would cull this inappropriately.
            camera->setNodeMask(MWRender::Mask_3DGUI);

            // No need for Update traversal since the scene is already updated as part of the main scene graph
            setUpdateCallback(new MWRender::NoTraverseCallback);

            camera->addChild(mScene);

            auto* stateset = camera->getOrCreateStateSet();
            // Do not want to waste time on shadows when generating the GUI texture
            // TODO: We may be here before the shadow manager has been instantiated
            // SceneUtil::ShadowManager::instance().disableShadowsForStateSet(*stateset);

            // Put rendering as early as possible
            stateset->setRenderBinDetails(-1, "RenderBin");
        }

        osg::ref_ptr<osg::Node> mScene;
        osg::Vec4 mClearColor;
    };

    osg::ref_ptr<osg::Geometry> VRGUILayer::createLayerGeometry(osg::ref_ptr<osg::StateSet> stateset)
    {
        float left = mConfig->center.x() - 0.5;
        float right = left + 1.f;
        float top = 0.5f + mConfig->center.y();
        float bottom = top - 1.f;

        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry();

        // Define the menu quad
        osg::Vec3 topLeft(left, 1, top);
        osg::Vec3 bottomLeft(left, 1, bottom);
        osg::Vec3 bottomRight(right, 1, bottom);
        osg::Vec3 topRight(right, 1, top);

        osg::ref_ptr<osg::Vec3Array> vertices{ new osg::Vec3Array(4) };
        (*vertices)[0] = bottomLeft;
        (*vertices)[1] = topLeft;
        (*vertices)[2] = bottomRight;
        (*vertices)[3] = topRight;
        geometry->setVertexArray(vertices);

        osg::ref_ptr<osg::Vec2Array> texCoords{ new osg::Vec2Array(4) };
        (*texCoords)[0].set(0.0f, 0.0f);
        (*texCoords)[1].set(0.0f, 1.0f);
        (*texCoords)[2].set(1.0f, 0.0f);
        (*texCoords)[3].set(1.0f, 1.0f);
        geometry->setTexCoordArray(0, texCoords);

        osg::ref_ptr<osg::Vec3Array> normals{ new osg::Vec3Array(1) };
        (*normals)[0].set(0.0f, -1.0f, 0.0f);
        geometry->setNormalArray(normals, osg::Array::BIND_OVERALL);

        // TODO: Just use GL_TRIANGLES
        geometry->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLE_STRIP, 0, 4));
        geometry->setDataVariance(osg::Object::STATIC);
        geometry->setSupportsDisplayList(false);
        geometry->setName("VRGUILayer");
        geometry->setStateSet(stateset);

        return geometry;
    }

    /// \brief osg user data used to refer back to VRGUILayer objects when intersecting with the scene graph.
    class VRGUILayerUserData : public osg::Referenced
    {
    public:
        VRGUILayerUserData(VRGUILayer* layer)
            : mLayer(layer)
        {
        }

        VRGUILayer* mLayer;
    };

    osg::Quat makeFacingPlayerQuat(const osg::Vec3f& pos, const osg::Vec3f& eye)
    {
        osg::Vec3f y = pos - eye;
        if (y.length2() < 1e-8f)
            return {};
        y.normalize();
        osg::Vec3f x = y ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (x.length2() < 1e-6f)
            x = y ^ osg::Vec3f(1.f, 0.f, 0.f);
        x.normalize();
        osg::Vec3f z = x ^ y;
        z.normalize();
        osg::Matrixd matrix;
        matrix(0, 0) = x.x();
        matrix(1, 0) = x.y();
        matrix(2, 0) = x.z();
        matrix(0, 1) = y.x();
        matrix(1, 1) = y.y();
        matrix(2, 1) = y.z();
        matrix(0, 2) = z.x();
        matrix(1, 2) = z.y();
        matrix(2, 2) = z.z();
        osg::Quat orientation;
        matrix.get(orientation);
        return orientation;
    }

    bool tryPlaceTooltipAtPointer(VRGUILayer& layer, Stereo::Pose& pose)
    {
        if (layer.mLayerName != "Tooltip" || !EnableTooltipAtPointer || !Settings::vr().mTooltipAtPointer)
            return false;

        auto* pointer = VRInputManager::instance().vrPointer();
        if (!pointer)
            return false;

        const auto& ray = pointer->getPointerRay();
        if (!ray.mHit)
            return false;

        if (auto* userData = dynamic_cast<VRGUILayerUserData*>(ray.mHitNode ? ray.mHitNode->getUserData() : nullptr))
        {
            if (userData->mLayer == &layer)
                return false;
        }

        const Stereo::Pose pointerPose = pointer->getPose();
        const osg::Vec3f origin = pointerPose.position.asMWUnits();
        const osg::Vec3f hit = ray.mHitPointWorld;
        osg::Vec3f towardPointer = origin - hit;
        const float distance = towardPointer.length();
        if (distance < 1.f)
            towardPointer = pointerPose.orientation * osg::Vec3f(0.f, -1.f, 0.f);
        else
            towardPointer /= distance;

        const float pullback = std::min(0.08f * Constants::UnitsPerMeter, std::max(distance * 0.25f, 1.f));
        const float lift = 0.04f * Constants::UnitsPerMeter;
        const osg::Vec3f pos = hit + towardPointer * pullback + osg::Vec3f(0.f, 0.f, lift);

        osg::Vec3f eye = origin;
        if (auto view = OpenXRInput::instance().getSpace(OpenXRInput::DefaultReferenceSpaceView))
        {
            auto tp = view->locateInWorld();
            if (!!tp.status)
                eye = tp.pose.position.asMWUnits();
        }

        pose.position = Stereo::Position::fromMWUnits(pos);
        pose.orientation = makeFacingPlayerQuat(pos, eye);
        return true;
    }

    class CullVRGUILayerCallback
        : public SceneUtil::NodeCallback<CullVRGUILayerCallback, osg::Transform*, osgUtil::CullVisitor*>
    {
    public:
        CullVRGUILayerCallback(VRGUILayer* layer)
            : mLayer(layer)
        {
        }

        void operator()(osg::Transform* node, osgUtil::CullVisitor* cv)
        {
            (void)node;
            mLayer->cull(cv);
        }

        VRGUILayer* mLayer = nullptr;
    };

    VRGUILayer::VRGUILayer(osg::ref_ptr<osg::Group> geometryRoot, osg::ref_ptr<osg::Group> cameraRoot,
        std::string layerName, VRGUIManager* parent)
        : mLayerName(layerName)
        , mGeometryRoot(geometryRoot)
        , mCameraRoot(cameraRoot)
        , mPickable()
        , mVrLayer()
    {
        setPickable(defaultPickableLayers.contains(layerName));
        if (layerName == "DrowningBar")
            applyOverlayPass(*mTransform->getOrCreateStateSet(), OverlayPass::WristForeground);
    }

    void VRGUILayer::setConfig(const LayerConfig& config)
    {
        mDirty = true;
        mConfig = config;
        if (mLayerName == "DrowningBar")
            applyOverlayPass(*mTransform->getOrCreateStateSet(), OverlayPass::WristForeground);
        else if (isWristAttached())
            applyOverlayPass(*mTransform->getOrCreateStateSet(), OverlayPass::Wrist);
        else if (osg::StateSet* stateset = mTransform->getStateSet())
        {
            stateset->removeAttribute(osg::StateAttribute::DEPTH);
            stateset->removeMode(GL_DEPTH_TEST);
            stateset->setRenderBinToInherit();
        }
    }

    bool VRGUILayer::isWristAttached() const
    {
        if (mLayerName == "DrowningBar")
            return true;
        return mConfig && mConfig->space.find("Wrist") != std::string::npos;
    }

    void VRGUILayer::clear()
    {
        removeFromSceneGraph();
    }

    void VRGUILayer::addLuaElement(const LuaUi::Element* element)
    {
        mLuaElements.push_back(element);
    }

    void VRGUILayer::removeLuaElement(const LuaUi::Element* element)
    {
        std::erase_if(mLuaElements, [element](const auto& lhs) { return lhs == element; });
    }

    void VRGUILayer::clearLua()
    {
        mLuaElements.clear();
    }

    void VRGUILayer::setPickable(bool pickable)
    {
        mPickable = pickable;
        if (isWristAttached())
            return;
        if (pickable)
            mTransform->setNodeMask(MWRender::Mask_3DGUI);
        else
            mTransform->setNodeMask(MWRender::Mask_3DGUI_NonIntersectable);
    }

    VRGUILayer::~VRGUILayer()
    {
        clear();
    }

    // void VRGUILayer::setAngle(float angle)
    //{
    //     // mRotation = osg::Quat{ angle, osg::Z_AXIS };
    //     updatePose();
    // }

    osg::Texture2D* VRGUILayer::colorTexture() const
    {
        if (!mGUIRTT)
            return nullptr;
        return static_cast<osg::Texture2D*>(static_cast<GUIRTT*>(mGUIRTT.get())->getColorTexture(nullptr));
    }

    bool VRGUILayer::updateLayer()
    {
        // TODO: Do i actually need to do anything here?
        return mVisible && mVrLayer;
    }

    void VRGUILayer::updateVisibility()
    {
        bool visible = mForceVisible || mWidgets.size() > 0;
        for (const auto* luaWidget : mLuaElements)
        {
            if (luaWidget && luaWidget->mRoot)
                visible = visible || luaWidget->mRoot->isVisible();
        }

        if (visible == mVisible)
            return;

        mVisible = visible;
        if (mVisible)
            addToSceneGraph();
        else
            removeFromSceneGraph();
    }

    void VRGUILayer::blitLayer(osg::RenderInfo& info)
    {
        if (mVrLayer && mConfig)
        {
            auto* state = info.getState();
            auto texture = colorTexture();
            mVrLayer->colorSwapchain->beginFrame(state->getGraphicsContext());
            auto glImage = mVrLayer->colorSwapchain->image()->glImage();

            int width = mConfig->pixelResolution.x();
            int height = mConfig->pixelResolution.y();

            // TODO: Definitely cache fbos when we're done checking that it WORKS
            osg::ref_ptr<osg::FrameBufferObject> targetFbo = new osg::FrameBufferObject();
            auto colorAttachment
                = Stereo::createLayerAttachmentFromHandle(state, glImage, GL_TEXTURE_2D, width, height, 0);
            targetFbo->setAttachment(osg::FrameBufferObject::BufferComponent::COLOR_BUFFER, colorAttachment);
            targetFbo->apply(*state, osg::FrameBufferObject::DRAW_FRAMEBUFFER);

            osg::ref_ptr<osg::FrameBufferObject> sourceFbo = new osg::FrameBufferObject();
            sourceFbo->setAttachment(
                osg::FrameBufferObject::BufferComponent::COLOR_BUFFER, osg::FrameBufferAttachment(texture));
            sourceFbo->apply(*state, osg::FrameBufferObject::READ_FRAMEBUFFER);

            auto* gl = osg::GLExtensions::Get(state->getContextID(), false);
            gl->glBlitFramebuffer(0, 0, width, height, 0, 0, width, height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
            gl->glBindFramebuffer(GL_FRAMEBUFFER_EXT, 0);
            mVrLayer->colorSwapchain->endFrame(state->getGraphicsContext());
        }
    }

    void VRGUILayer::updatePose()
    {
        if (!mConfig)
            return;

        Stereo::Pose pose = mPose;
        const bool tooltipAtPointer = tryPlaceTooltipAtPointer(*this, pose);

        if (!tooltipAtPointer && mSpace)
        {
            auto tp = mSpace->locateInWorld();
            if (!tp.status)
            {
                if (!mSpaceIsLost)
                    Log(Debug::Warning) << "Layer " << mLayerName
                                        << " unable to track space: " << static_cast<int>(tp.status);
                mSpaceIsLost = true;
                if (isWristAttached() && !mVrLayer)
                    mTransform->setNodeMask(0);
                return;
            }
            mSpaceIsLost = false;
            pose = tp.pose + pose;
        }

        if (!tooltipAtPointer)
        {
            if (auto priority = getLayerPriority(mLayerName))
            {
                // Implement priority by moving this UI quad slightly towards the viewer based on priority.
                auto view = OpenXRInput::instance().getSpace(OpenXRInput::DefaultReferenceSpaceView);
                auto diff = view->locateInWorld().pose.position - pose.position;
                diff = diff / 10000.f;
                pose.position = pose.position + diff * priority;
            }
        }

        if (mVrLayer)
        {
            mVrLayer->pose = pose;
        }
        else
        {
            mTransform->setAttitude(pose.orientation);
            mTransform->setPosition(pose.position.asMWUnits());
        }

        if (!tooltipAtPointer && isWristAttached() && mLayerName != "DrowningBar" && !mVrLayer)
        {
            auto view = OpenXRInput::instance().getSpace(OpenXRInput::DefaultReferenceSpaceView);
            auto tp = view->locateInWorld();
            unsigned int visibleMask = mPickable ? MWRender::Mask_3DGUI : MWRender::Mask_3DGUI_NonIntersectable;
            if (!tp.status)
            {
                mTransform->setNodeMask(0);
            }
            else
            {
                // Quad faces local -Y. Show it only when that face points toward the HMD.
                const osg::Vec3f worldNormal = pose.orientation * osg::Vec3f(0.f, -1.f, 0.f);
                osg::Vec3f toEye = tp.pose.position.asMWUnits() - pose.position.asMWUnits();
                toEye.normalize();
                const bool facingPlayer = worldNormal * toEye > 0.2f;
                mTransform->setNodeMask(facingPlayer ? visibleMask : 0);
            }
        }
    }

    void VRGUILayer::updateRect()
    {
        auto viewSize = MyGUI::RenderManager::getInstance().getViewSize();
        mRect.left = viewSize.width;
        mRect.top = viewSize.height;
        mRect.right = 0;
        mRect.bottom = 0;

        for (auto* widget : mWidgets)
        {
            auto rect = widget->mMainWidget->getAbsoluteRect();
            mRect.left = std::min(rect.left, mRect.left);
            mRect.top = std::min(rect.top, mRect.top);
            mRect.right = std::max(rect.right, mRect.right);
            mRect.bottom = std::max(rect.bottom, mRect.bottom);
        }

        for (const auto& element : mLuaElements)
        {
            if (!element || !element->mRoot)
                continue;
            if (!element->mRoot->isVisible())
                continue;
            const auto* widget = element->mRoot->widget();
            if (!widget)
                continue;
            auto rect = widget->getAbsoluteRect();
            mRect.left = std::min(rect.left, mRect.left);
            mRect.top = std::min(rect.top, mRect.top);
            mRect.right = std::max(rect.right, mRect.right);
            mRect.bottom = std::max(rect.bottom, mRect.bottom);
        }

        // Some widgets don't capture the full visual
        if (mLayerName == "JournalBooks")
        {
            mRect.left = 0;
            mRect.top = 0;
            mRect.right = viewSize.width;
            mRect.bottom = viewSize.height;
        }

        if (mLayerName == "Notification")
        {
            // The latest widget for notification is always the top one
            // So i just stretch the rectangle to the bottom.
            mRect.bottom = viewSize.height;
        }

        if (mLayerName == "InputBlocker" || mLayerName == "Video")
        {
            // These don't have widgets, so manually stretch them to the full rectangle
            mRect.left = 0;
            mRect.top = 0;
            mRect.right = viewSize.width;
            mRect.bottom = viewSize.height;
        }

        mRealRect.left = static_cast<float>(mRect.left) / static_cast<float>(viewSize.width);
        mRealRect.top = static_cast<float>(mRect.top) / static_cast<float>(viewSize.height);
        mRealRect.right = static_cast<float>(mRect.right) / static_cast<float>(viewSize.width);
        mRealRect.bottom = static_cast<float>(mRect.bottom) / static_cast<float>(viewSize.height);
    }

    void VRGUILayer::update(osg::NodeVisitor* nv)
    {
        if (!mConfig)
        {
            clear();
            return;
        }

        updateVisibility();

        if (mDirty)
        {
            clear();

            auto extent_units = mConfig->extent * Constants::UnitsPerMeter;

            // Create the camera that will render the menu texture
            std::string filter = mLayerName;
            // Some layers have their own background layer
            filter = filter + ";" + mLayerName + "Background";
            MyGUIPlatform::RenderManager& renderManager
                = static_cast<MyGUIPlatform::RenderManager&>(MyGUI::RenderManager::getInstance());
            mMyGUICamera = renderManager.createGUICamera(osg::Camera::NESTED_RENDER, filter);

            auto* rttNode = new GUIRTT(mConfig->pixelResolution.x(), mConfig->pixelResolution.y(),
                osg::Vec4(0, 0, 0, mConfig->opacity), mMyGUICamera);
            mGUIRTT = rttNode;

            if (!mConfig->space.empty())
                mSpace = OpenXRInput::instance().getSpace(mConfig->space);

            if (mVrLayer)
            {
                mVrLayer->colorSwapchain = VR::Session::instance().createSwapchain(mConfig->pixelResolution.x(),
                    mConfig->pixelResolution.y(), 1, 1, VR::Swapchain::Attachment::Color, mLayerName + "Swapchain");
                mVrLayer->extent = mConfig->extent;
                mVrLayer->space = XR_NULL_HANDLE;
            }
            else
            {
                mStateset = new osg::StateSet;

                Shader::ShaderManager::DefineMap defineMap;
                Stereo::shaderStereoDefines(defineMap);
                auto& shaderManager
                    = MWBase::Environment::get().getResourceSystem()->getSceneManager()->getShaderManager();

                osg::ref_ptr<osg::Shader> vertexShader
                    = shaderManager.getShader("3dgui_vertex.glsl", defineMap, osg::Shader::VERTEX);
                osg::ref_ptr<osg::Shader> fragmentShader
                    = shaderManager.getShader("3dgui_fragment.glsl", defineMap, osg::Shader::FRAGMENT);

                if (vertexShader && fragmentShader)
                {
                    mStateset->setAttributeAndModes(shaderManager.getProgram(vertexShader, fragmentShader));
                }

                auto texture = rttNode->getColorTexture(nullptr);
                texture->setName("diffuseMap");
                mStateset->setTextureAttributeAndModes(0, texture, osg::StateAttribute::ON);

                osg::ref_ptr<osg::Material> mat = new osg::Material;
                mat->setColorMode(osg::Material::AMBIENT_AND_DIFFUSE);
                mStateset->setAttribute(mat);

                mStateset->setMode(GL_ALPHA_TEST, osg::StateAttribute::OFF);

                mGeometries[0] = createLayerGeometry(mStateset);
                mGeometries[0]->setUserData(new VRGUILayerUserData(this));
                mGeometries[1] = createLayerGeometry(mStateset);
                mGeometries[1]->setUserData(mGeometries[0]->getUserData());

                // Position in the game world
                mTransform->setScale(osg::Vec3(extent_units.x(), 1.f, extent_units.y()));
                mTransform->setCullCallback(new CullVRGUILayerCallback(this));
                mTransform->setCullingActive(false);
            }
            mDirty = false;
            if (mVisible)
                addToSceneGraph();
        }

        if (!mVrLayer)
        {
            if (mTransform->getNumChildren() > 0)
                mTransform->removeChild(0, mTransform->getNumChildren());

            auto index = nv->getFrameStamp()->getFrameNumber() % 2;
            auto* geometry = mGeometries[index].get();

            if (mVisible)
                mTransform->addChild(geometry);
        }

        updateRect();

        //// Pixels per unit
        float res = static_cast<float>(mConfig->spatialResolution) / Constants::UnitsPerMeter;
        float w = static_cast<float>(mRect.right - mRect.left);
        float h = static_cast<float>(mRect.bottom - mRect.top);

        if (mConfig->autoSize)
        {
            if (mVrLayer)
                mVrLayer->extent = osg::Vec2f(w / res, h / res) / Constants::UnitsPerMeter;
            else
                mTransform->setScale(osg::Vec3(w / res, 1.f, h / res));
        }
        if (mLayerName == "Notification")
        {
            auto viewSize = MyGUI::RenderManager::getInstance().getViewSize();
            h = (1.f - mRealRect.top) * static_cast<float>(viewSize.height);
            if (mVrLayer)
                mVrLayer->extent = osg::Vec2f(w / res, h / res) / Constants::UnitsPerMeter;
            else
                mTransform->setScale(osg::Vec3(w / res, 1.f, h / res));
        }

        if (mVrLayer)
        {
            VR::SubImage subImage;
            subImage.x = mRect.left;
            subImage.y = mRect.top;
            subImage.index = 0;
            subImage.width = mRect.right - mRect.left;
            subImage.height = mRect.bottom - mRect.top;
            mVrLayer->subImage = subImage;
        }
    }

    void VRGUILayer::insertWidget(MWGui::Layout* widget)
    {
        for (auto* w : mWidgets)
            if (w == widget)
                return;
        mWidgets.push_back(widget);
    }

    void VRGUILayer::removeWidget(MWGui::Layout* widget)
    {
        for (auto it = mWidgets.begin(); it != mWidgets.end(); it++)
        {
            if (*it == widget)
            {
                mWidgets.erase(it);
                return;
            }
        }
    }

    void VRGUILayer::cull(osgUtil::CullVisitor* cv)
    {
        // Nothing to draw
        // Return without traversing
        if (!mVisible)
            return;

        if (!mVrLayer)
        {
            auto index = cv->getFrameStamp()->getFrameNumber() % 2;
            auto* geometry = mGeometries[index].get();

            osg::Vec2Array* texCoords = static_cast<osg::Vec2Array*>(geometry->getTexCoordArray(0));
            (*texCoords)[0].set(mRealRect.left, 1.f - mRealRect.bottom);
            (*texCoords)[1].set(mRealRect.left, 1.f - mRealRect.top);
            (*texCoords)[2].set(mRealRect.right, 1.f - mRealRect.bottom);
            (*texCoords)[3].set(mRealRect.right, 1.f - mRealRect.top);
            texCoords->dirty();

            geometry->accept(*cv);
        }
    }

    void VRGUILayer::removeFromSceneGraph()
    {
        mCameraRoot->removeChild(mGUIRTT);
        if (mVrLayer)
            VR::Viewer::instance().removeLayer(mVrLayer);
        else
            mGeometryRoot->removeChild(mTransform);
    }

    void VRGUILayer::addToSceneGraph()
    {
        mCameraRoot->addChild(mGUIRTT);
        if (mVrLayer)
            VR::Viewer::instance().insertLayer(mVrLayer);
        else
            mGeometryRoot->addChild(mTransform);
    }

    static const LayerConfig createDefaultConfig(bool background = true, bool autoSize = true)
    {
        return LayerConfig{ background ? 0.75f : 0.f, // background
                                                      // Stereo::Position::fromMeters(0.f, 0.66f, -.25f), // offset
            osg::Vec2(0.f, 0.f), // center (model space)
            osg::Vec2(1.f, 1.f), // extent (meters)
            1024, // Spatial resolution (pixels per meter)
            osg::Vec2i(1024, 1024), // Texture resolution
            osg::Vec2(1, 1), autoSize, "" };
    }

    VRGUIManager* sManager = nullptr;
    VRGUIManager& VRGUIManager::instance()
    {
        assert(sManager);
        return *sManager;
    }

    class LayerUpdateCallback : public SceneUtil::NodeCallback<LayerUpdateCallback, osg::Node*>
    {
    public:
        LayerUpdateCallback(VRGUIManager* manager)
            : mManager(manager)
        {
        }

        void operator()(osg::Node* node, osg::NodeVisitor* nv)
        {
            mManager->update(nv);
            traverse(node, nv);
        }

    private:
        VRGUIManager* mManager;
    };

    VRGUIManager::VRGUIManager(osg::Group* rootNode)
        : mRootNode(rootNode)
    {
        if (!sManager)
            sManager = this;
        else
            throw std::logic_error("Duplicated MWVR::VRGUIManager singleton");

        mGeometries->setName("VR GUI Geometry Root");
        mGeometries->setCullCallback(new LayerUpdateCallback(this));
        mGeometries->setNodeMask(MWRender::VisMask::Mask_3DGUI);
        mGeometries->setCullingActive(false);
        mRootNode->addChild(mGeometries);

        mGUICameras->setName("VR GUI Cameras Root");
        mGUICameras->setNodeMask(MWRender::VisMask::Mask_3DGUI);
        mRootNode->addChild(mGUICameras);

        LuaUi::Element::sAfterCreate = [](LuaUi::Element* element) { instance().registerLuaElement(element); };
        LuaUi::Element::sBeforeUpdate = [](LuaUi::Element* element) { instance().deregisterLuaElement(element); };
        LuaUi::Element::sAfterUpdate = [](LuaUi::Element* element) { instance().registerLuaElement(element); };
        LuaUi::Element::sBeforeDestroy = [](LuaUi::Element* element) { instance().deregisterLuaElement(element); };

        readConfig();
    }

    VRGUIManager::~VRGUIManager(void)
    {
        LuaUi::Element::sAfterCreate = nullptr;
        LuaUi::Element::sBeforeUpdate = nullptr;
        LuaUi::Element::sAfterUpdate = nullptr;
        LuaUi::Element::sBeforeDestroy = nullptr;
        sManager = nullptr;
    }

    class VrDepthClearCallback : public osgUtil::RenderBin::DrawCallback
    {
    public:
        VrDepthClearCallback()
            : mDepth(new SceneUtil::AutoDepth)
        {
            mDepth->setWriteMask(true);
        }

        void drawImplementation(
            osgUtil::RenderBin* bin, osg::RenderInfo& renderInfo, osgUtil::RenderLeaf*& previous) override
        {
            osg::State* state = renderInfo.getState();
            state->applyAttribute(mDepth.get());
            glClearDepth(SceneUtil::AutoDepth::isReversed() ? 0.0 : 1.0);
            glClear(GL_DEPTH_BUFFER_BIT);
            bin->drawImplementation(renderInfo, previous);
        }

        osg::ref_ptr<osg::Depth> mDepth;
    };

    static void ensureVrDepthClearBin()
    {
        static const bool added = [] {
            osg::ref_ptr<osgUtil::RenderBin> bin(new osgUtil::RenderBin);
            bin->setDrawCallback(new VrDepthClearCallback);
            osgUtil::RenderBin::addRenderBinPrototype("VRDepthClear", bin);
            return true;
        }();
        (void)added;
    }

    void applyOverlayPass(osg::StateSet& stateset, OverlayPass pass)
    {
        const unsigned int overrideBits = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE;

        if (pass == OverlayPass::Inherit)
        {
            stateset.removeAttribute(osg::StateAttribute::DEPTH);
            stateset.removeMode(GL_DEPTH_TEST);
            stateset.setRenderBinToInherit();
            return;
        }

        if (pass == OverlayPass::Pointer || pass == OverlayPass::Wrist || pass == OverlayPass::WristForeground)
        {
            osg::ref_ptr<osg::Depth> depth = new SceneUtil::AutoDepth(osg::Depth::ALWAYS, 0.0, 1.0, false);
            stateset.setAttributeAndModes(depth, overrideBits);
            stateset.setMode(GL_DEPTH_TEST, overrideBits);
            int bin = MWRender::RenderBin_VRPointer;
            if (pass == OverlayPass::Wrist)
                bin = MWRender::RenderBin_VRWrist;
            else if (pass == OverlayPass::WristForeground)
                bin = MWRender::RenderBin_VRWristForeground;
            stateset.setRenderBinDetails(bin, "RenderBin", osg::StateSet::OVERRIDE_PROTECTED_RENDERBIN_DETAILS);
            return;
        }

        ensureVrDepthClearBin();
        const bool writeDepth = (pass == OverlayPass::Hands);
        osg::ref_ptr<osg::Depth> depth = new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0.0, 1.0, writeDepth);
        stateset.setAttributeAndModes(depth, overrideBits);
        stateset.setMode(GL_DEPTH_TEST, overrideBits);
        // No PROTECTED: wrist children must be able to move to a later bin.
        stateset.setRenderBinDetails(MWRender::RenderBin_3DGUI, "VRDepthClear", osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);
    }

    void VRGUIManager::initScene()
    {
        auto stateset = mGeometries->getOrCreateStateSet();
        stateset->setMode(GL_BLEND, osg::StateAttribute::ON);
        stateset->setAttributeAndModes(new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
        applyOverlayPass(*stateset, OverlayPass::Menu);
        // assign large value to effectively turn off fog
        // shaders don't respect glDisable(GL_FOG)
        osg::ref_ptr<osg::Fog> fog(new osg::Fog);
        fog->setStart(10000000);
        fog->setEnd(10000000);
        stateset->setAttributeAndModes(fog, osg::StateAttribute::OFF);

        osg::ref_ptr<osg::LightModel> lightmodel = new osg::LightModel;
        lightmodel->setAmbientIntensity(osg::Vec4(1.0, 1.0, 1.0, 1.0));
        stateset->setAttributeAndModes(lightmodel, osg::StateAttribute::ON);

        SceneUtil::ShadowManager::instance().disableShadowsForStateSet(*stateset);
        mGeometries->setStateSet(stateset);
    }

    void VRGUIManager::readConfig()
    {
        clear();

        LayerConfig defaultConfig = createDefaultConfig();
        LayerConfig loadingScreenConfig = createDefaultConfig(true, false);
        LayerConfig mainMenuConfig = createDefaultConfig(true, true);
        LayerConfig settingsConfig = createDefaultConfig(true, true);
        LayerConfig defaultWindowsConfig = createDefaultConfig(true);
        LayerConfig videoPlayerConfig = createDefaultConfig(true, false);
        LayerConfig messageBoxConfig = createDefaultConfig(false, true);
        LayerConfig listBoxConfig = createDefaultConfig(true);
        LayerConfig consoleConfig = createDefaultConfig(true);
        mDefaultLayerConfigs = {
            { "DefaultConfig", defaultConfig },
            { "Modal", messageBoxConfig },
            { "Windows", defaultWindowsConfig }, { "ListBox", listBoxConfig }, { "MainMenu", mainMenuConfig },
            { "Settings", settingsConfig },
            { "InputBlocker", videoPlayerConfig }, { "Video", videoPlayerConfig }, { "Console", consoleConfig },
            { "LoadingScreen", loadingScreenConfig },
        };

        Stereo::Pose defaultUiPose = {};
        defaultUiPose.position = Stereo::Position::fromMeters(0.f, 0.66f, -.25f);
       
        for (auto& config : mDefaultLayerConfigs)
        {
            getLayer(config.first)->setConfig(config.second);
            getLayer(config.first)->mPose = defaultUiPose;
        }
    }

    void VRGUIManager::clear()
    {
        mGeometries->removeChildren(0, mGeometries->getNumChildren());
        mGUICameras->removeChildren(0, mGUICameras->getNumChildren());
        setFocusLayer(nullptr);
        mLayers.clear();
    }

    void VRGUIManager::clearLua() {
        for (auto& layer : mLayers)
            layer.second->clearLua();
    }

    static std::set<std::string> layerBlacklist = {
        "Overlay",
        "AdditiveOverlay",
        "FadeToBlack",
        "HitOverlay",
    };

    void VRGUIManager::insertWidget(MWGui::Layout* widget)
    {
        auto* layer = widget->mMainWidget->getLayer();
        getLayer(layer->getName())->insertWidget(widget);
    }

    void VRGUIManager::removeWidget(MWGui::Layout* widget)
    {
        auto* layer = widget->mMainWidget->getLayer();
        auto* vrLayer = getLayer(layer->getName());
        vrLayer->removeWidget(widget);
        if (vrLayer == mFocusLayer)
            setFocusLayer(nullptr);
    }

    void VRGUIManager::setVisible(MWGui::Layout* widget, bool visible)
    {
        auto* layer = widget->mMainWidget->getLayer();
        if (!layer)
            return;
        auto name = layer->getName();

        if (layerBlacklist.find(name) != layerBlacklist.end())
        {
            // Never pick an invisible layer
            setPick(name, false);
            return;
        }

        if (visible)
            insertWidget(widget);
        else
            removeWidget(widget);
    }

    void VRGUIManager::onFrameEnd(osg::RenderInfo& info, VR::Frame& frame)
    {
        std::scoped_lock lock(mMutex);
        for (auto& it : mLayers)
        {
            if (!it.second->visible())
                continue;
            it.second->blitLayer(info);
        }
    }

    void VRGUIManager::setForceLayerVisible(std::string_view layerName, bool visible) {
        getLayer(std::string(layerName))->setForceVisible(visible);
    }

    void VRGUIManager::onFrameUpdate(VR::Frame& frame)
    {
        std::scoped_lock lock(mMutex);
        for (auto& it : mLayers)
        {
            if (!it.second->visible())
                continue;
            if (it.second->updateLayer())
            {
                frame.layers.push_back(it.second->mVrLayer);
            }
        }
    }

    void VRGUIManager::onSpaceUpdate()
    {
        std::scoped_lock lock(mMutex);
        for (auto& it : mLayers)
            it.second->updatePose();

        auto hudIt = mLayers.find("HUD_3D");
        auto drownIt = mLayers.find("DrowningBar");
        if (hudIt == mLayers.end() || drownIt == mLayers.end())
            return;

        auto& hud = *hudIt->second;
        auto& drown = *drownIt->second;
        if (!drown.visible() || drown.mVrLayer)
            return;

        drown.mTransform->setAttitude(hud.mTransform->getAttitude());
        osg::Vec3f position = hud.mTransform->getPosition();
        const osg::Vec3f towardViewer = hud.mTransform->getAttitude() * osg::Vec3f(0.f, -1.f, 0.f);
        position += towardViewer * (0.012f * Constants::UnitsPerMeter);
        drown.mTransform->setPosition(position);
        drown.mTransform->setNodeMask(hud.mTransform->getNodeMask());
    }

    void VRGUIManager::updateFocus(osg::Node* focusNode, osg::Vec3f hitPoint)
    {
        if (focusNode && focusNode->getName() == "VRGUILayer")
        {
            VRGUILayerUserData* userData = static_cast<VRGUILayerUserData*>(focusNode->getUserData());
            setFocusLayer(userData->mLayer);
            computeGuiCursor(hitPoint);
        }
        else
        {
            setFocusLayer(nullptr);
            computeGuiCursor(osg::Vec3(0, 0, 0));
        }
    }

    bool VRGUIManager::hasFocus() const
    {
        return mFocusLayer != nullptr;
    }

    void VRGUIManager::update(osg::NodeVisitor* nv)
    {
        for (auto& layer : mLayers)
            layer.second->update(nv);
    }

    void VRGUIManager::setFocusLayer(osg::ref_ptr<VRGUILayer> layer)
    {
        if (layer == mFocusLayer)
            return;

        if (mFocusLayer)
            setPick(mFocusLayer->mLayerName, false);
        mFocusLayer = layer;
        if (mFocusLayer)
            setPick(mFocusLayer->mLayerName, true);
    }

    void VRGUIManager::setFocusWidget(MyGUI::Widget* widget)
    {
        // TODO: This relies on MyGUI internal functions and may break on any future version.
        if (widget == mFocusWidget)
            return;
        if (mFocusWidget)
            mFocusWidget->_riseMouseLostFocus(widget);
        if (widget)
            widget->_riseMouseSetFocus(mFocusWidget);

        mFocusWidget = widget;
    }

    VRGUILayer* VRGUIManager::getLayer(const std::string& name)
    {
        // TODO: insert return statement here
        auto it = mLayers.find(name);
        if (it != mLayers.end())
            return it->second;

        setPick(name, false);
        auto layer = osg::ref_ptr<VRGUILayer>(new VRGUILayer(mGeometries, mGUICameras, name, this));
        mLayers[name] = layer;
        auto defaultConfig = mDefaultLayerConfigs.find(name);
        if (defaultConfig != mDefaultLayerConfigs.end())
            layer->setConfig(defaultConfig->second);
        return layer;
    }

    bool VRGUIManager::injectMouseClick()
    {
        // TODO: This relies on a MyGUI internal functions and may break un any future version.
        if (hasFocus() && mFocusWidget != nullptr)
        {
            mFocusWidget->_riseMouseButtonClick();
            return true;
        }
        return false;
    }

    void VRGUIManager::processChangedSettings(const std::set<std::pair<std::string, std::string>>& changed)
    {
        bool needsToReconfigure = false;

        for (Settings::CategorySettingVector::const_iterator it = changed.begin(); it != changed.end(); ++it)
        {
            if (it->first == "VR" && it->second.find(std::string("hud")) != std::string::npos)
                needsToReconfigure = true;
            if (it->first == "VR" && it->second.find(std::string("tooltip")) != std::string::npos)
                needsToReconfigure = true;
        }

        if (needsToReconfigure)
        {
            // Make a back up list of visible widgets
            std::vector<MWGui::Layout*> widgets;
            for (auto& layer : mLayers)
            {
                widgets.insert(widgets.end(), layer.second->mWidgets.begin(), layer.second->mWidgets.end());
                layer.second->removeFromSceneGraph();
            }

            readConfig();

            // Re-populate layers
            for (auto widget : widgets)
                setVisible(widget, true);
        }
    }

    class Pickable
    {
    public:
        virtual ~Pickable() {}

        virtual void setPick(bool pick) = 0;
    };

    template <typename L>
    class PickLayer : public L, public Pickable
    {
    public:
        using L::L;

        void setPick(bool pick) override { L::mIsPick = pick; }
    };

    template <typename L>
    class MyFactory
    {
    public:
        using LayerType = L;
        using PickLayerType = PickLayer<LayerType>;
        using Delegate = MyGUI::delegates::Delegate<MyGUI::IObject*&>;
        static typename Delegate::IDelegate* getFactory() { return MyGUI::newDelegate(createFromFactory); }

        static void registerFactory()
        {
            MyGUI::FactoryManager::getInstance().registerFactory("Layer", LayerType::getClassTypeName(), getFactory());
        }

    private:
        static void createFromFactory(MyGUI::IObject*& _instance) { _instance = new PickLayerType(); }
    };

    void VRGUIManager::registerMyGUIFactories()
    {
        MyFactory<MyGUI::OverlappedLayer>::registerFactory();
        MyFactory<MyGUI::SharedLayer>::registerFactory();
        MyFactory<MyGUIPlatform::AdditiveLayer>::registerFactory();
    }


    void VRGUIManager::setPick(const std::string& name, bool pick)
    {
        for (auto& mwLayer : mLayers)
        {
            if (mwLayer.second->mLayerName == name && mwLayer.second->mWidgets.size() > 0)
            {
                auto* layer = mwLayer.second->mWidgets.front()->mMainWidget->getLayer();
                auto* pickable = dynamic_cast<Pickable*>(layer);
                if (pickable)
                    pickable->setPick(pick);
            }
        }

        auto& layerManager = MyGUI::LayerManager::getInstance();
        auto* layer = layerManager.getByName(name, false);
        if (!layer)
            return;
        auto* pickable = dynamic_cast<Pickable*>(layer);
        if (pickable)
            pickable->setPick(pick);
        else
            Log(Debug::Verbose) << "Tried to modify pick on unknown layer type " << layer->getTypeName() << " ("
                                << layer->getClassTypeName() << ")";
    }

    void VRGUIManager::setLayerPose(const std::string& name, const Stereo::Pose& pose)
    {
        std::scoped_lock lock(mMutex);
        getLayer(name)->mPose = pose;
    }

    void VRGUIManager::setLayerConfig(const std::string& name, const LayerConfig& config)
    {
        std::scoped_lock lock(mMutex);
        getLayer(name)->setConfig(config);
    }

    void VRGUIManager::registerLuaElement(const LuaUi::Element* element)
    {
        const auto& layer = element->mLayer;
        if (layer.empty())
        {
            // Don't know what to do with these
            return;
        }

        auto* vrLayer = getLayer(layer);
        vrLayer->addLuaElement(element);
    }

    void VRGUIManager::deregisterLuaElement(const LuaUi::Element* element)
    {
        const auto& layer = element->mLayer;
        if (layer.empty())
        {
            // Don't know what to do with these
            return;
        }

        auto* vrLayer = getLayer(layer);
        vrLayer->removeLuaElement(element);
    }

    bool VRGUIManager::isLayerRendering(const std::string& layer) {
        return getLayer(layer)->visible();
    }

    void VRGUIManager::computeGuiCursor(osg::Vec3 hitPoint)
    {
        float x = 0;
        float y = 0;
        if (mFocusLayer && mFocusLayer->mConfig)
        {
            osg::Vec2 bottomLeft = mFocusLayer->mConfig->center - osg::Vec2(0.5f, 0.5f);
            x = hitPoint.x() - bottomLeft.x();
            y = hitPoint.z() - bottomLeft.y();
            auto rect = mFocusLayer->mRealRect;
            auto viewSize = MyGUI::RenderManager::getInstance().getViewSize();
            float width = static_cast<float>(viewSize.width) * rect.width();
            float height = static_cast<float>(viewSize.height) * rect.height();
            float left = static_cast<float>(viewSize.width) * rect.left;
            float bottom = static_cast<float>(viewSize.height) * rect.bottom;
            x = width * x + left;
            y = bottom - height * y;
        }

        mGuiCursor.x() = (int)x;
        mGuiCursor.y() = (int)y;
        MWBase::Environment::get().getWindowManager()->setCursorActive(true);

        // The virtual keyboard must be interactive regardless of modals
        // This could be generalized with another config entry, but i don't think any other
        // widgets/layers need it so i'm hardcoding it for the VirtualKeyboard for now.
        if (mFocusLayer && mFocusLayer->mLayerName == "VirtualKeyboard")
        {
            auto* widget = MyGUI::LayerManager::getInstance().getWidgetFromPoint((int)x, (int)y);
            setFocusWidget(widget);
        }
        else
            setFocusWidget(nullptr);
    }
}
