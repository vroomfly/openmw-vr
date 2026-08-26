#ifndef OPENMW_MWPHYSICS_MESHSLICER_H
#define OPENMW_MWPHYSICS_MESHSLICER_H

#include <osg/Array>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/StateSet>
#include <osg/Vec2f>
#include <osg/Vec3f>
#include <osg/Vec4f>
#include <osg/ref_ptr>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

#include <functional>
#include <vector>

namespace osg
{
    class Node;
}

namespace MWPhysics
{
    struct SliceTriangle
    {
        osg::Vec3f v[3];
        osg::Vec3f n[3];
        osg::Vec2f uv[3];
        osg::Vec4f c[3]{ osg::Vec4f(1.f, 1.f, 1.f, 1.f), osg::Vec4f(1.f, 1.f, 1.f, 1.f),
            osg::Vec4f(1.f, 1.f, 1.f, 1.f) };
        osg::ref_ptr<osg::StateSet> mStateSet;
        int mMeshId = 0;
    };

    struct MeshPiece
    {
        std::vector<SliceTriangle> mTriangles;
        osg::Vec3f mCentroid{ 0.f, 0.f, 0.f };
        float mArea = 0.f;
    };

    struct SliceResult
    {
        MeshPiece mRemainder;
        std::vector<MeshPiece> mDebris;
        bool mDidCut = false;
    };

    /// Collect visible triangles in \a root's local space (skips nodeMask 0).
    std::vector<SliceTriangle> collectLocalTriangles(osg::Node& root);

    /// Hide original drawables so sliced remainder geometry can replace them.
    void hideOriginalDrawables(osg::Node& root);

    /// \a remainScore picks the leftover piece (higher wins). Empty uses surface area, so the
    /// largest chunk stays. Pass a ground-contact score to keep a tree stump planted.
    SliceResult sliceMesh(const std::vector<SliceTriangle>& input, const osg::Vec3f& planePoint,
        const osg::Vec3f& planeNormal, float minDebrisArea = 40.f, float minRemainderArea = 40.f,
        const std::function<float(const std::vector<SliceTriangle>&)>& remainScore = {});

    /// Clip \a input by every plane in order. Each fragment is kept (then one remainder is
    /// chosen). One plane is the same as \a sliceMesh.
    SliceResult sliceMeshPlanes(const std::vector<SliceTriangle>& input,
        const std::vector<osg::Vec3f>& planePoints, const std::vector<osg::Vec3f>& planeNormals,
        float minDebrisArea = 40.f, float minRemainderArea = 40.f,
        const std::function<float(const std::vector<SliceTriangle>&)>& remainScore = {});

    osg::ref_ptr<osg::Geode> meshPieceToGeode(const MeshPiece& piece);
    JPH::Ref<JPH::Shape> meshPieceToMeshShape(const MeshPiece& piece);
    JPH::Ref<JPH::Shape> meshPieceToConvexHull(const MeshPiece& piece, bool centered = true);
}

#endif
