#ifndef OPENMW_MWRENDER_RENDERBIN_H
#define OPENMW_MWRENDER_RENDERBIN_H

namespace MWRender
{

    /// Defines the render bin numbers used in the OpenMW scene graph. The bin with the lowest number is rendered first.
    enum RenderBins
    {
        RenderBin_Sky = -1,
        RenderBin_Default = 0, // osg::StateSet::OPAQUE_BIN
        RenderBin_Water = 9,
        RenderBin_DepthSorted = 10, // osg::StateSet::TRANSPARENT_BIN
        RenderBin_OcclusionQuery = 11,
        RenderBin_FirstPerson = 12,
        RenderBin_SunGlare = 13,
        RenderBin_Distortion = 14,
        RenderBin_3DGUI = 100, // VR hands+menus after a depth clear, so they sit on top of the world
        RenderBin_VRWrist = 101, // wrist HUD/tooltip: on top of hands and windows
        RenderBin_VRWristForeground = 102, // drowning bar and other HUD companions
        RenderBin_VRPointer = 103, // laser always on top of menus
    };

}

#endif
