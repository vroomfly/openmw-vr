#include "meshslicer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../../../extern/mapbox/earcut.hpp"

#include <osg/CopyOp>
#include <osg/Drawable>
#include <osg/GL>
#include <osg/Geometry>
#include <osg/NodeVisitor>
#include <osg/PrimitiveSet>
#include <osg/StateAttribute>
#include <osg/StateSet>
#include <osg/Transform>
#include <osg/TriangleIndexFunctor>

#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>

namespace MWPhysics
{
    namespace
    {
        constexpr float sPlaneEps = 0.35f;
        constexpr float sWeld = 1.5f;
        // Loop verts this close to a plane belong to the same missing-face patch.
        constexpr float sHolePlaneEps = 1.5f;

        float triangleArea(const SliceTriangle& tri)
        {
            return ((tri.v[1] - tri.v[0]) ^ (tri.v[2] - tri.v[0])).length() * 0.5f;
        }

        // World-space UV density of existing faces so cut caps match the sides instead of
        // a fixed 0.02/unit tile (which over-repeats on buildings).
        float averageUvPerWorld(const std::vector<SliceTriangle>& tris)
        {
            double sum = 0.0;
            double weight = 0.0;
            for (const SliceTriangle& tri : tris)
            {
                for (int e = 0; e < 3; ++e)
                {
                    const osg::Vec3f edge = tri.v[(e + 1) % 3] - tri.v[e];
                    const float world = edge.length();
                    const float uv = (tri.uv[(e + 1) % 3] - tri.uv[e]).length();
                    if (world <= 1.0e-3f || uv <= 1.0e-6f)
                        continue;
                    sum += static_cast<double>(uv);
                    weight += static_cast<double>(world);
                }
            }
            if (weight <= 1.0e-4)
                return 0.02f;
            return std::clamp(static_cast<float>(sum / weight), 0.0005f, 0.08f);
        }

        osg::Vec3f pieceCentroid(const std::vector<SliceTriangle>& tris)
        {
            osg::Vec3f sum(0.f, 0.f, 0.f);
            float areaSum = 0.f;
            for (const SliceTriangle& tri : tris)
            {
                const float area = triangleArea(tri);
                if (area <= 1.0e-6f)
                    continue;
                sum += (tri.v[0] + tri.v[1] + tri.v[2]) * (area / 3.f);
                areaSum += area;
            }
            if (areaSum <= 1.0e-6f)
                return sum;
            return sum / areaSum;
        }

        float pieceArea(const std::vector<SliceTriangle>& tris)
        {
            float area = 0.f;
            for (const SliceTriangle& tri : tris)
                area += triangleArea(tri);
            return area;
        }

        bool isPlanar(const std::vector<SliceTriangle>& tris)
        {
            if (tris.empty())
                return false;
            osg::Vec3f n(0.f, 0.f, 0.f);
            osg::Vec3f origin = tris.front().v[0];
            for (const SliceTriangle& tri : tris)
            {
                osg::Vec3f face = (tri.v[1] - tri.v[0]) ^ (tri.v[2] - tri.v[0]);
                if (face.normalize() >= 1.0e-4f)
                {
                    if (n.length2() < 1.0e-8f)
                        n = face;
                    else if (n * face < 0.f)
                        face = -face;
                    n += face;
                }
            }
            if (n.normalize() < 1.0e-4f)
                return true;
            for (const SliceTriangle& tri : tris)
            {
                for (int i = 0; i < 3; ++i)
                {
                    if (std::abs((tri.v[i] - origin) * n) > sHolePlaneEps)
                        return false;
                }
            }
            return true;
        }

        void addOppositeFaces(std::vector<SliceTriangle>& tris)
        {
            const size_t count = tris.size();
            tris.reserve(count * 2);
            for (size_t i = 0; i < count; ++i)
            {
                SliceTriangle back = tris[i];
                std::swap(back.v[1], back.v[2]);
                std::swap(back.n[1], back.n[2]);
                std::swap(back.uv[1], back.uv[2]);
                std::swap(back.c[1], back.c[2]);
                for (int k = 0; k < 3; ++k)
                    back.n[k] = -back.n[k];
                tris.push_back(back);
            }
        }

        struct CollectTriangleIndices
        {
            void operator()(unsigned int i0, unsigned int i1, unsigned int i2)
            {
                mTriangles.push_back({ i0, i1, i2 });
            }
            std::vector<std::array<unsigned int, 3>> mTriangles;
        };

        osg::ref_ptr<osg::StateSet> mergePathStateSet(const osg::NodePath& path, const osg::Drawable& drawable)
        {
            osg::ref_ptr<osg::StateSet> merged = new osg::StateSet;
            for (osg::Node* node : path)
            {
                if (node && node->getStateSet())
                    merged->merge(*node->getStateSet());
            }
            if (drawable.getStateSet())
                merged->merge(*drawable.getStateSet());
            return merged;
        }

        void collectFromGeometry(const osg::Geometry& geometry, const osg::Matrixd& matrix,
            osg::StateSet* stateSet, int meshId, std::vector<SliceTriangle>& out)
        {
            const auto* verts = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
            if (!verts || verts->empty())
                return;

            const auto* uvs2 = dynamic_cast<const osg::Vec2Array*>(geometry.getTexCoordArray(0));
            const auto* uvs3 = dynamic_cast<const osg::Vec3Array*>(geometry.getTexCoordArray(0));
            const auto* normals = dynamic_cast<const osg::Vec3Array*>(geometry.getNormalArray());
            const auto* colors4 = dynamic_cast<const osg::Vec4Array*>(geometry.getColorArray());
            const auto* colors3 = dynamic_cast<const osg::Vec3Array*>(geometry.getColorArray());

            osg::TriangleIndexFunctor<CollectTriangleIndices> indexFunctor;
            geometry.accept(indexFunctor);
            if (indexFunctor.mTriangles.empty())
                return;

            const osg::Matrixd normalMatrix(matrix);
            auto texAt = [&](unsigned int i) -> osg::Vec2f {
                if (uvs2 && i < uvs2->size())
                    return (*uvs2)[i];
                if (uvs3 && i < uvs3->size())
                    return osg::Vec2f((*uvs3)[i].x(), (*uvs3)[i].y());
                return osg::Vec2f();
            };
            auto nrmAt = [&](unsigned int i, const osg::Vec3f& faceN) -> osg::Vec3f {
                if (!normals || i >= normals->size())
                    return faceN;
                osg::Vec3f n = osg::Matrixd::transform3x3((*normals)[i], normalMatrix);
                if (n.normalize() < 1.0e-5f)
                    return faceN;
                return n;
            };
            auto colAt = [&](unsigned int i) -> osg::Vec4f {
                if (colors4 && !colors4->empty())
                {
                    if (colors4->getBinding() == osg::Array::BIND_OVERALL)
                        return (*colors4)[0];
                    if (i < colors4->size())
                        return (*colors4)[i];
                }
                if (colors3 && !colors3->empty())
                {
                    const osg::Vec3f c = (colors3->getBinding() == osg::Array::BIND_OVERALL) ? (*colors3)[0]
                                                                                            : (i < colors3->size() ? (*colors3)[i] : osg::Vec3f(1, 1, 1));
                    return osg::Vec4f(c.x(), c.y(), c.z(), 1.f);
                }
                return osg::Vec4f(1.f, 1.f, 1.f, 1.f);
            };

            for (const auto& idx : indexFunctor.mTriangles)
            {
                if (idx[0] >= verts->size() || idx[1] >= verts->size() || idx[2] >= verts->size())
                    continue;
                SliceTriangle tri;
                tri.v[0] = (*verts)[idx[0]] * matrix;
                tri.v[1] = (*verts)[idx[1]] * matrix;
                tri.v[2] = (*verts)[idx[2]] * matrix;
                osg::Vec3f faceN = (tri.v[1] - tri.v[0]) ^ (tri.v[2] - tri.v[0]);
                if (faceN.normalize() < 1.0e-5f)
                    continue;
                for (int k = 0; k < 3; ++k)
                {
                    tri.n[k] = nrmAt(idx[static_cast<size_t>(k)], faceN);
                    tri.uv[k] = texAt(idx[static_cast<size_t>(k)]);
                    tri.c[k] = colAt(idx[static_cast<size_t>(k)]);
                }
                tri.mStateSet = stateSet;
                tri.mMeshId = meshId;
                out.push_back(tri);
            }
        }

        class TriangleCollector : public osg::NodeVisitor
        {
        public:
            explicit TriangleCollector(std::vector<SliceTriangle>& out, const osg::Matrixd& worldToLocal)
                : osg::NodeVisitor(TRAVERSE_ACTIVE_CHILDREN)
                , mOut(out)
                , mWorldToLocal(worldToLocal)
            {
            }

            void apply(osg::Drawable& drawable) override
            {
                if (drawable.getNodeMask() == 0)
                    return;
                const osg::NodePath& path = getNodePath();
                // Skip nested debris visuals, but still collect when the walk starts on a debris node.
                for (size_t i = 1; i < path.size(); ++i)
                {
                    if (path[i] && path[i]->getName() == "slice-debris")
                        return;
                }
                osg::Matrixd world = osg::computeLocalToWorld(path);
                osg::ref_ptr<osg::StateSet> stateSet = mergePathStateSet(path, drawable);
                if (const osg::Geometry* geometry = drawable.asGeometry())
                    collectFromGeometry(*geometry, world * mWorldToLocal, stateSet.get(), mMeshId, mOut);
                ++mMeshId;
            }

        private:
            std::vector<SliceTriangle>& mOut;
            osg::Matrixd mWorldToLocal;
            int mMeshId = 1;
        };

        class HideDrawables : public osg::NodeVisitor
        {
        public:
            HideDrawables()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
            }

            void apply(osg::Drawable& drawable) override
            {
                for (osg::Node* node : getNodePath())
                {
                    if (node && node->getName() == "slice-debris")
                        return;
                }
                // SceneManager clones nodes but shares Geometry across identical NIFs.
                // Masking a shared drawable would blank every bottle/cup using that mesh.
                if (drawable.getNumParents() <= 1)
                    drawable.setNodeMask(0);
                else if (getNodePath().size() >= 2)
                    getNodePath()[getNodePath().size() - 2]->setNodeMask(0);
            }
        };

        int64_t packKey(int x, int y, int z)
        {
            return (static_cast<int64_t>(static_cast<uint16_t>(x)) << 32)
                ^ (static_cast<int64_t>(static_cast<uint16_t>(y)) << 16)
                ^ static_cast<int64_t>(static_cast<uint16_t>(z));
        }

        int quantize(float v)
        {
            return static_cast<int>(std::lround(v / sWeld));
        }

        int weldIndex(const osg::Vec3f& v, std::unordered_map<int64_t, int>& map, std::vector<osg::Vec3f>& verts)
        {
            const int64_t key = packKey(quantize(v.x()), quantize(v.y()), quantize(v.z()));
            auto it = map.find(key);
            if (it != map.end())
                return it->second;
            const int index = static_cast<int>(verts.size());
            verts.push_back(v);
            map.emplace(key, index);
            return index;
        }

        struct UnionFind
        {
            explicit UnionFind(int n)
                : mParent(n)
                , mRank(n, 0)
            {
                for (int i = 0; i < n; ++i)
                    mParent[i] = i;
            }

            int find(int i)
            {
                while (mParent[i] != i)
                {
                    mParent[i] = mParent[mParent[i]];
                    i = mParent[i];
                }
                return i;
            }

            void merge(int a, int b)
            {
                a = find(a);
                b = find(b);
                if (a == b)
                    return;
                if (mRank[a] < mRank[b])
                    std::swap(a, b);
                mParent[b] = a;
                if (mRank[a] == mRank[b])
                    ++mRank[a];
            }

            std::vector<int> mParent;
            std::vector<int> mRank;
        };

        struct ClipVert
        {
            osg::Vec3f p;
            osg::Vec3f n;
            osg::Vec2f uv;
            osg::Vec4f c;
        };

        ClipVert lerpClip(const ClipVert& a, const ClipVert& b, float t)
        {
            ClipVert o;
            o.p = a.p + (b.p - a.p) * t;
            o.n = a.n * (1.f - t) + b.n * t;
            if (o.n.normalize() < 1.0e-5f)
                o.n = a.n;
            o.uv = a.uv * (1.f - t) + b.uv * t;
            o.c = a.c * (1.f - t) + b.c * t;
            return o;
        }

        void emitClipTriangle(std::vector<SliceTriangle>& out, const SliceTriangle& src, const ClipVert& a,
            const ClipVert& b, const ClipVert& c)
        {
            SliceTriangle tri = src;
            tri.v[0] = a.p;
            tri.v[1] = b.p;
            tri.v[2] = c.p;
            tri.n[0] = a.n;
            tri.n[1] = b.n;
            tri.n[2] = c.n;
            tri.uv[0] = a.uv;
            tri.uv[1] = b.uv;
            tri.uv[2] = c.uv;
            tri.c[0] = a.c;
            tri.c[1] = b.c;
            tri.c[2] = c.c;
            if (triangleArea(tri) < 1.0e-4f)
                return;
            out.push_back(tri);
        }

        void clipTriangle(const SliceTriangle& tri, const osg::Vec3f& planePoint, const osg::Vec3f& planeNormal,
            std::vector<SliceTriangle>& positive, std::vector<SliceTriangle>& negative)
        {
            ClipVert verts[3];
            float d[3];
            int side[3];
            int posCount = 0;
            int negCount = 0;
            for (int i = 0; i < 3; ++i)
            {
                verts[i].p = tri.v[i];
                verts[i].n = tri.n[i];
                verts[i].uv = tri.uv[i];
                verts[i].c = tri.c[i];
                d[i] = (tri.v[i] - planePoint) * planeNormal;
                if (d[i] > sPlaneEps)
                {
                    side[i] = 1;
                    ++posCount;
                }
                else if (d[i] < -sPlaneEps)
                {
                    side[i] = -1;
                    ++negCount;
                }
                else
                    side[i] = 0;
            }

            if (negCount == 0)
            {
                positive.push_back(tri);
                return;
            }
            if (posCount == 0)
            {
                negative.push_back(tri);
                return;
            }

            ClipVert posPoly[4];
            ClipVert negPoly[4];
            int posNverts = 0;
            int negNverts = 0;

            for (int i = 0; i < 3; ++i)
            {
                const int j = (i + 1) % 3;
                if (side[i] >= 0)
                    posPoly[posNverts++] = verts[i];
                if (side[i] <= 0)
                    negPoly[negNverts++] = verts[i];

                if (side[i] == 0 || side[j] == 0 || side[i] == side[j])
                    continue;

                const float denom = d[i] - d[j];
                const float t = std::abs(denom) < 1.0e-8f ? 0.5f : d[i] / denom;
                const ClipVert p = lerpClip(verts[i], verts[j], std::clamp(t, 0.f, 1.f));
                posPoly[posNverts++] = p;
                negPoly[negNverts++] = p;
            }

            auto fan = [&](ClipVert* poly, int count, std::vector<SliceTriangle>& dest) {
                if (count < 3)
                    return;
                for (int i = 1; i + 1 < count; ++i)
                    emitClipTriangle(dest, tri, poly[0], poly[i], poly[i + 1]);
            };
            fan(posPoly, posNverts, positive);
            fan(negPoly, negNverts, negative);
        }

        std::vector<std::vector<SliceTriangle>> connectedComponents(const std::vector<SliceTriangle>& tris)
        {
            if (tris.empty())
                return {};

            std::unordered_map<int64_t, int> weld;
            std::vector<osg::Vec3f> verts;
            std::vector<std::array<int, 3>> indices(tris.size());
            for (size_t i = 0; i < tris.size(); ++i)
            {
                for (int k = 0; k < 3; ++k)
                    indices[i][static_cast<size_t>(k)] = weldIndex(tris[i].v[k], weld, verts);
            }

            const int nVerts = static_cast<int>(verts.size());
            UnionFind uf(nVerts);
            for (const auto& idx : indices)
            {
                uf.merge(idx[0], idx[1]);
                uf.merge(idx[1], idx[2]);
            }

            std::unordered_map<int, std::vector<SliceTriangle>> groups;
            for (size_t i = 0; i < tris.size(); ++i)
            {
                const int root = uf.find(indices[i][0]);
                groups[root].push_back(tris[i]);
            }

            std::vector<std::vector<SliceTriangle>> out;
            out.reserve(groups.size());
            for (auto& [_, group] : groups)
                out.push_back(std::move(group));
            return out;
        }

        MeshPiece makePiece(std::vector<SliceTriangle> tris)
        {
            MeshPiece piece;
            piece.mTriangles = std::move(tris);
            piece.mArea = pieceArea(piece.mTriangles);
            piece.mCentroid = pieceCentroid(piece.mTriangles);
            return piece;
        }

        struct MeshTopo
        {
            std::vector<osg::Vec3f> verts;
            std::vector<std::array<int, 3>> idx;
            std::map<std::pair<int, int>, int> directed;
        };

        MeshTopo buildTopo(const std::vector<SliceTriangle>& tris)
        {
            MeshTopo topo;
            std::unordered_map<int64_t, int> weld;
            topo.idx.resize(tris.size());
            for (size_t i = 0; i < tris.size(); ++i)
            {
                for (int k = 0; k < 3; ++k)
                    topo.idx[i][static_cast<size_t>(k)] = weldIndex(tris[i].v[k], weld, topo.verts);
                for (int k = 0; k < 3; ++k)
                {
                    const int a = topo.idx[i][static_cast<size_t>(k)];
                    const int b = topo.idx[i][static_cast<size_t>((k + 1) % 3)];
                    if (a != b)
                        ++topo.directed[{ a, b }];
                }
            }
            return topo;
        }

        bool isBoundaryEdge(const MeshTopo& topo, int a, int b)
        {
            const auto fwd = topo.directed.find({ a, b });
            if (fwd == topo.directed.end() || fwd->second == 0)
                return false;
            const auto rev = topo.directed.find({ b, a });
            return rev == topo.directed.end() || rev->second == 0;
        }

        std::vector<std::vector<int>> boundaryLoops(const MeshTopo& topo)
        {
            std::unordered_map<int, std::vector<int>> outAdj;
            for (const auto& [key, count] : topo.directed)
            {
                if (count <= 0 || !isBoundaryEdge(topo, key.first, key.second))
                    continue;
                outAdj[key.first].push_back(key.second);
            }
            if (outAdj.empty())
                return {};

            std::set<std::pair<int, int>> used;
            std::vector<std::vector<int>> loops;
            for (const auto& [start, nexts] : outAdj)
            {
                for (int first : nexts)
                {
                    if (used.count({ start, first }))
                        continue;
                    std::vector<int> loop;
                    int cur = start;
                    int nxt = first;
                    bool closed = false;
                    for (int step = 0; step < static_cast<int>(topo.verts.size()) + 4; ++step)
                    {
                        if (used.count({ cur, nxt }))
                            break;
                        used.insert({ cur, nxt });
                        loop.push_back(cur);
                        cur = nxt;
                        if (cur == start)
                        {
                            closed = true;
                            break;
                        }
                        auto it = outAdj.find(cur);
                        if (it == outAdj.end() || it->second.empty())
                            break;
                        int chosen = -1;
                        for (int cand : it->second)
                        {
                            if (!used.count({ cur, cand }))
                            {
                                chosen = cand;
                                break;
                            }
                        }
                        if (chosen < 0)
                            break;
                        nxt = chosen;
                    }
                    if (closed && loop.size() >= 3)
                        loops.push_back(std::move(loop));
                }
            }
            return loops;
        }

        osg::Vec2f projectToPlane(const osg::Vec3f& p, const osg::Vec3f& tangent, const osg::Vec3f& bitangent)
        {
            return osg::Vec2f(p * tangent, p * bitangent);
        }

        bool pointInTriangle2D(const osg::Vec2f& p, const osg::Vec2f& a, const osg::Vec2f& b, const osg::Vec2f& c)
        {
            const osg::Vec2f v0 = c - a;
            const osg::Vec2f v1 = b - a;
            const osg::Vec2f v2 = p - a;
            const float d00 = v0 * v0;
            const float d01 = v0 * v1;
            const float d11 = v1 * v1;
            const float d20 = v0 * v2;
            const float d21 = v1 * v2;
            const float denom = d00 * d11 - d01 * d01;
            if (std::abs(denom) < 1.0e-12f)
                return false;
            const float v = (d11 * d20 - d01 * d21) / denom;
            const float w = (d00 * d21 - d01 * d20) / denom;
            const float u = 1.f - v - w;
            constexpr float eps = -1.0e-3f;
            return u >= eps && v >= eps && w >= eps;
        }

        osg::Vec3f newellNormal(const std::vector<osg::Vec3f>& pts)
        {
            osg::Vec3f n(0.f, 0.f, 0.f);
            if (pts.size() < 3)
                return n;
            for (size_t i = 0; i < pts.size(); ++i)
            {
                const osg::Vec3f& a = pts[i];
                const osg::Vec3f& b = pts[(i + 1) % pts.size()];
                n.x() += (a.y() - b.y()) * (a.z() + b.z());
                n.y() += (a.z() - b.z()) * (a.x() + b.x());
                n.z() += (a.x() - b.x()) * (a.y() + b.y());
            }
            n.normalize();
            return n;
        }

        float maxPlaneDist(const std::vector<osg::Vec3f>& pts, const osg::Vec3f& planePoint, const osg::Vec3f& n)
        {
            float maxDist = 0.f;
            for (const osg::Vec3f& p : pts)
                maxDist = std::max(maxDist, std::abs((p - planePoint) * n));
            return maxDist;
        }

        void makePlaneBasis(const osg::Vec3f& n, osg::Vec3f& tangent, osg::Vec3f& bitangent)
        {
            tangent = n ^ osg::Vec3f(0.f, 0.f, 1.f);
            if (tangent.length2() < 1.0e-4f)
                tangent = n ^ osg::Vec3f(0.f, 1.f, 0.f);
            tangent.normalize();
            bitangent = n ^ tangent;
        }

        int64_t planeKey(osg::Vec3f n, float d)
        {
            if (n.z() < -1.0e-4f || (std::abs(n.z()) <= 1.0e-4f && n.y() < -1.0e-4f)
                || (std::abs(n.z()) <= 1.0e-4f && std::abs(n.y()) <= 1.0e-4f && n.x() < 0.f))
            {
                n = -n;
                d = -d;
            }
            const auto qn = [](float v) { return static_cast<int>(std::lround(v * 20.f)); };
            const int nx = qn(n.x());
            const int ny = qn(n.y());
            const int nz = qn(n.z());
            const int dd = static_cast<int>(std::lround(d / sHolePlaneEps));
            return (static_cast<int64_t>(static_cast<uint16_t>(nx)) << 48)
                ^ (static_cast<int64_t>(static_cast<uint16_t>(ny)) << 32)
                ^ (static_cast<int64_t>(static_cast<uint16_t>(nz)) << 16)
                ^ static_cast<int64_t>(static_cast<uint16_t>(dd));
        }

        bool existingFaceOccupies(const std::vector<osg::Vec3f>& poly, const osg::Vec3f& n,
            const std::vector<SliceTriangle>& tris)
        {
            if (poly.size() < 3 || n.length2() < 1.0e-8f)
                return false;
            osg::Vec3f centroid(0.f, 0.f, 0.f);
            for (const osg::Vec3f& p : poly)
                centroid += p;
            centroid /= static_cast<float>(poly.size());
            osg::Vec3f tangent;
            osg::Vec3f bitangent;
            makePlaneBasis(n, tangent, bitangent);
            const osg::Vec2f c2 = projectToPlane(centroid, tangent, bitangent);
            const osg::Vec3f planePoint = poly.front();
            for (const SliceTriangle& tri : tris)
            {
                int nearCount = 0;
                for (int k = 0; k < 3; ++k)
                {
                    if (std::abs((tri.v[k] - planePoint) * n) <= sHolePlaneEps)
                        ++nearCount;
                }
                if (nearCount < 3)
                    continue;
                osg::Vec3f fn = (tri.v[1] - tri.v[0]) ^ (tri.v[2] - tri.v[0]);
                if (fn.normalize() < 1.0e-4f)
                    continue;
                if (std::abs(fn * n) < 0.85f)
                    continue;
                osg::Vec2f e0 = projectToPlane(tri.v[0], tangent, bitangent);
                osg::Vec2f e1 = projectToPlane(tri.v[1], tangent, bitangent);
                osg::Vec2f e2 = projectToPlane(tri.v[2], tangent, bitangent);
                if (pointInTriangle2D(c2, e0, e1, e2))
                    return true;
            }
            return false;
        }

        void appendEarcutLoop(std::vector<SliceTriangle>& out, const std::vector<osg::Vec3f>& pts,
            const osg::Vec3f& loopNormal, osg::StateSet* stateSet, int meshId, const osg::Vec4f& color,
            float uvPerWorld)
        {
            if (pts.size() < 3 || loopNormal.length2() < 1.0e-8f)
                return;
            osg::Vec3f n = loopNormal;
            if (n.normalize() < 1.0e-4f)
                return;
            osg::Vec3f tangent;
            osg::Vec3f bitangent;
            makePlaneBasis(n, tangent, bitangent);
            osg::Vec3f origin(0.f, 0.f, 0.f);
            for (const osg::Vec3f& p : pts)
                origin += p;
            origin /= static_cast<float>(pts.size());
            using Point = std::array<float, 2>;
            std::vector<Point> ring;
            ring.reserve(pts.size());
            for (const osg::Vec3f& p : pts)
                ring.push_back({ p * tangent, p * bitangent });
            std::vector<std::vector<Point>> polygon;
            polygon.push_back(std::move(ring));
            const std::vector<uint32_t> indices = mapbox::earcut<uint32_t>(polygon);
            auto uvOf = [&](const osg::Vec3f& p) {
                const osg::Vec3f d = p - origin;
                return osg::Vec2f((d * tangent) * uvPerWorld, (d * bitangent) * uvPerWorld);
            };
            for (size_t i = 0; i + 2 < indices.size(); i += 3)
            {
                SliceTriangle cap;
                cap.v[0] = pts[indices[i]];
                cap.v[1] = pts[indices[i + 1]];
                cap.v[2] = pts[indices[i + 2]];
                if (((cap.v[1] - cap.v[0]) ^ (cap.v[2] - cap.v[0])) * n < 0.f)
                    std::swap(cap.v[1], cap.v[2]);
                if (triangleArea(cap) <= 1.0e-4f)
                    continue;
                cap.n[0] = cap.n[1] = cap.n[2] = n;
                cap.uv[0] = uvOf(cap.v[0]);
                cap.uv[1] = uvOf(cap.v[1]);
                cap.uv[2] = uvOf(cap.v[2]);
                cap.c[0] = cap.c[1] = cap.c[2] = color;
                cap.mStateSet = stateSet;
                cap.mMeshId = meshId;
                out.push_back(cap);
            }
        }

        std::vector<osg::Vec3f> vertsOnPlane(const std::vector<osg::Vec3f>& pts, const osg::Vec3f& planePoint,
            const osg::Vec3f& n)
        {
            std::vector<osg::Vec3f> poly;
            poly.reserve(pts.size());
            for (const osg::Vec3f& p : pts)
            {
                if (std::abs((p - planePoint) * n) > sHolePlaneEps)
                    continue;
                if (!poly.empty() && (poly.back() - p).length2() < sWeld * sWeld * 0.25f)
                    continue;
                poly.push_back(p);
            }
            if (poly.size() >= 2 && (poly.front() - poly.back()).length2() < sWeld * sWeld * 0.25f)
                poly.pop_back();
            return poly;
        }

        void fillHoleLoop(std::vector<SliceTriangle>& tris, const std::vector<osg::Vec3f>& pts,
            osg::StateSet* stateSet, int meshId, const osg::Vec4f& color)
        {
            if (pts.size() < 3)
                return;
            osg::Vec3f n = newellNormal(pts);
            osg::Vec3f origin(0.f, 0.f, 0.f);
            for (const osg::Vec3f& p : pts)
                origin += p;
            origin /= static_cast<float>(pts.size());
            const float warp = (n.length2() > 1.0e-8f) ? maxPlaneDist(pts, origin, n) : sHolePlaneEps * 4.f;

            auto tryFill = [&](const std::vector<osg::Vec3f>& poly, osg::Vec3f pn) {
                if (poly.size() < 3)
                    return;
                if (pn.length2() < 1.0e-8f)
                    pn = newellNormal(poly);
                if (pn.normalize() < 1.0e-4f)
                    return;
                if (existingFaceOccupies(poly, pn, tris))
                    return;
                appendEarcutLoop(tris, poly, pn, stateSet, meshId, color, averageUvPerWorld(tris));
            };

            if (warp <= sHolePlaneEps)
            {
                tryFill(pts, n);
                return;
            }

            // Non-planar hole: split into planar patches (missing top + missing side → two faces
            // meeting at the crease, not one diagonal through the box).
            std::set<int64_t> seen;
            const int count = static_cast<int>(pts.size());
            for (int i = 0; i < count; ++i)
            {
                const osg::Vec3f& a = pts[static_cast<size_t>(i)];
                const osg::Vec3f& b = pts[static_cast<size_t>((i + 1) % count)];
                const osg::Vec3f& c = pts[static_cast<size_t>((i + 2) % count)];
                osg::Vec3f pn = (b - a) ^ (c - a);
                if (pn.normalize() < 1.0e-4f)
                    continue;
                const float d = a * pn;
                const int64_t key = planeKey(pn, d);
                if (!seen.insert(key).second)
                    continue;
                auto poly = vertsOnPlane(pts, a, pn);
                // Three verts are often a crease shortcut (top-left-front corner).
                // Real missing faces of a box have 4+ loop verts on that plane.
                if (poly.size() < 4)
                    continue;
                osg::Vec3f polyN = newellNormal(poly);
                tryFill(poly, polyN.length2() > 1.0e-8f ? polyN : pn);
            }
        }

        void fillOpenHoles(std::vector<SliceTriangle>& tris)
        {
            if (tris.empty() || isPlanar(tris))
                return;
            const MeshTopo topo = buildTopo(tris);
            const auto loops = boundaryLoops(topo);
            if (loops.empty())
                return;
            osg::ref_ptr<osg::StateSet> stateSet;
            if (tris.front().mStateSet)
            {
                stateSet = static_cast<osg::StateSet*>(
                    tris.front().mStateSet->clone(osg::CopyOp::SHALLOW_COPY));
            }
            else
                stateSet = new osg::StateSet;
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            const int meshId = tris.front().mMeshId;
            const osg::Vec4f color = (tris.front().c[0] + tris.front().c[1] + tris.front().c[2]) / 3.f;
            for (const auto& loop : loops)
            {
                std::vector<osg::Vec3f> pts;
                pts.reserve(loop.size());
                for (int id : loop)
                    pts.push_back(topo.verts[static_cast<size_t>(id)]);
                fillHoleLoop(tris, pts, stateSet.get(), meshId, color);
            }
        }

        bool onPlane(const osg::Vec3f& p, const osg::Vec3f& planePoint, const osg::Vec3f& planeNormal)
        {
            return std::abs((p - planePoint) * planeNormal) <= sPlaneEps * 2.f;
        }

        // Cover the cut face: collect on-plane edges from the original clip, then Earcut each loop.
        void addCapFaces(std::vector<SliceTriangle>& tris, const osg::Vec3f& planePoint,
            const osg::Vec3f& planeNormal, osg::Vec3f capNormal)
        {
            if (tris.empty() || capNormal.normalize() < 1.0e-4f)
                return;

            osg::Vec3f tangent = capNormal ^ osg::Vec3f(0.f, 0.f, 1.f);
            if (tangent.length2() < 1.0e-4f)
                tangent = capNormal ^ osg::Vec3f(0.f, 1.f, 0.f);
            tangent.normalize();
            const osg::Vec3f bitangent = capNormal ^ tangent;
            const float uvPerWorld = averageUvPerWorld(tris);

            osg::ref_ptr<osg::StateSet> stateSet;
            if (tris.front().mStateSet)
            {
                stateSet = static_cast<osg::StateSet*>(
                    tris.front().mStateSet->clone(osg::CopyOp::SHALLOW_COPY));
            }
            else
                stateSet = new osg::StateSet;
            stateSet->setMode(GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            const int meshId = tris.front().mMeshId;

            std::unordered_map<int64_t, int> weld;
            std::vector<osg::Vec3f> verts;
            std::set<std::pair<int, int>> uniqueEdges;
            for (const SliceTriangle& tri : tris)
            {
                int idx[3];
                bool on[3];
                int onCount = 0;
                for (int i = 0; i < 3; ++i)
                {
                    on[i] = onPlane(tri.v[i], planePoint, planeNormal);
                    idx[i] = on[i] ? weldIndex(tri.v[i], weld, verts) : -1;
                    if (on[i])
                        ++onCount;
                }
                // Fully on-plane triangles are existing faces, not the slice gap.
                if (onCount != 2)
                    continue;
                for (int i = 0; i < 3; ++i)
                {
                    const int j = (i + 1) % 3;
                    if (on[i] && on[j] && idx[i] != idx[j])
                        uniqueEdges.emplace(std::min(idx[i], idx[j]), std::max(idx[i], idx[j]));
                }
            }
            if (verts.size() < 3 || uniqueEdges.size() < 2)
                return;

            std::vector<std::pair<int, int>> edges(uniqueEdges.begin(), uniqueEdges.end());
            std::vector<std::vector<int>> adj(verts.size());
            std::vector<char> usedEdge(edges.size(), 0);
            for (size_t i = 0; i < edges.size(); ++i)
            {
                adj[static_cast<size_t>(edges[i].first)].push_back(static_cast<int>(i));
                adj[static_cast<size_t>(edges[i].second)].push_back(static_cast<int>(i));
            }
            auto other = [&](size_t edgeId, int v) {
                return edges[edgeId].first == v ? edges[edgeId].second : edges[edgeId].first;
            };
            auto unusedCount = [&](int v) {
                int count = 0;
                for (int e : adj[static_cast<size_t>(v)])
                {
                    if (!usedEdge[static_cast<size_t>(e)])
                        ++count;
                }
                return count;
            };

            auto fillLoop = [&](const std::vector<int>& loop) {
                if (loop.size() < 3)
                    return;
                using Point = std::array<float, 2>;
                std::vector<Point> ring;
                std::vector<osg::Vec3f> pts;
                ring.reserve(loop.size());
                pts.reserve(loop.size());
                for (int id : loop)
                {
                    const osg::Vec3f& p = verts[static_cast<size_t>(id)];
                    if (!pts.empty() && (pts.back() - p).length2() < sWeld * sWeld)
                        continue;
                    const osg::Vec3f d = p - planePoint;
                    ring.push_back({ d * tangent, d * bitangent });
                    pts.push_back(p);
                }
                if (pts.size() >= 2 && (pts.front() - pts.back()).length2() < sWeld * sWeld)
                {
                    ring.pop_back();
                    pts.pop_back();
                }
                if (pts.size() < 3)
                    return;

                std::vector<std::vector<Point>> polygon;
                polygon.push_back(std::move(ring));
                const std::vector<uint32_t> indices = mapbox::earcut<uint32_t>(polygon);
                for (size_t i = 0; i + 2 < indices.size(); i += 3)
                {
                    SliceTriangle cap;
                    cap.v[0] = pts[indices[i]];
                    cap.v[1] = pts[indices[i + 1]];
                    cap.v[2] = pts[indices[i + 2]];
                    if (((cap.v[1] - cap.v[0]) ^ (cap.v[2] - cap.v[0])) * capNormal < 0.f)
                        std::swap(cap.v[1], cap.v[2]);
                    if (triangleArea(cap) <= 1.0e-4f)
                        continue;
                    cap.n[0] = cap.n[1] = cap.n[2] = capNormal;
                    auto uvOf = [&](const osg::Vec3f& p) {
                        const osg::Vec3f d = p - planePoint;
                        return osg::Vec2f((d * tangent) * uvPerWorld, (d * bitangent) * uvPerWorld);
                    };
                    cap.uv[0] = uvOf(cap.v[0]);
                    cap.uv[1] = uvOf(cap.v[1]);
                    cap.uv[2] = uvOf(cap.v[2]);
                    cap.c[0] = cap.c[1] = cap.c[2] = osg::Vec4f(1.f, 1.f, 1.f, 1.f);
                    cap.mStateSet = stateSet;
                    cap.mMeshId = meshId;
                    tris.push_back(cap);
                }
            };

            for (size_t startEdge = 0; startEdge < edges.size(); ++startEdge)
            {
                if (usedEdge[startEdge])
                    continue;
                int cur = edges[startEdge].first;
                if (unusedCount(edges[startEdge].second) == 1)
                    cur = edges[startEdge].second;
                else if (unusedCount(edges[startEdge].first) == 1)
                    cur = edges[startEdge].first;
                std::vector<int> loop;
                size_t edgeId = startEdge;
                while (!usedEdge[edgeId])
                {
                    usedEdge[edgeId] = 1;
                    loop.push_back(cur);
                    cur = other(edgeId, cur);
                    int nextEdge = -1;
                    for (int e : adj[static_cast<size_t>(cur)])
                    {
                        if (!usedEdge[static_cast<size_t>(e)])
                        {
                            nextEdge = e;
                            break;
                        }
                    }
                    if (nextEdge < 0)
                        break;
                    edgeId = static_cast<size_t>(nextEdge);
                    if (loop.size() > verts.size() + 2)
                        break;
                }
                if (loop.size() >= 3)
                    fillLoop(loop);
            }
        }

        osg::ref_ptr<osg::Geometry> trianglesToGeometry(const std::vector<SliceTriangle>& tris)
        {
            osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
            geom->setName("slice-remainder");
            geom->setUseDisplayList(false);
            geom->setUseVertexBufferObjects(true);

            osg::ref_ptr<osg::Vec3Array> verts = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec3Array> normals = new osg::Vec3Array;
            osg::ref_ptr<osg::Vec2Array> uvs = new osg::Vec2Array;
            osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
            verts->reserve(tris.size() * 3);
            normals->reserve(tris.size() * 3);
            uvs->reserve(tris.size() * 3);
            colors->reserve(tris.size() * 3);
            osg::ref_ptr<osg::DrawElementsUInt> elements
                = new osg::DrawElementsUInt(osg::PrimitiveSet::TRIANGLES, 0);
            elements->reserve(tris.size() * 3);

            osg::ref_ptr<osg::StateSet> stateSet;
            for (const SliceTriangle& tri : tris)
            {
                if (!stateSet && tri.mStateSet)
                    stateSet = tri.mStateSet;
                const unsigned int base = static_cast<unsigned int>(verts->size());
                for (int k = 0; k < 3; ++k)
                {
                    verts->push_back(tri.v[k]);
                    normals->push_back(tri.n[k]);
                    uvs->push_back(tri.uv[k]);
                    colors->push_back(tri.c[k]);
                }
                elements->push_back(base);
                elements->push_back(base + 1);
                elements->push_back(base + 2);
            }

            geom->setVertexArray(verts);
            geom->setNormalArray(normals, osg::Array::BIND_PER_VERTEX);
            geom->setTexCoordArray(0, uvs, osg::Array::BIND_PER_VERTEX);
            geom->setColorArray(colors, osg::Array::BIND_PER_VERTEX);
            geom->addPrimitiveSet(elements);
            if (stateSet)
            {
                geom->setStateSet(static_cast<osg::StateSet*>(
                    stateSet->clone(osg::CopyOp::DEEP_COPY_STATESETS)));
            }
            return geom;
        }
    }

    std::vector<SliceTriangle> collectLocalTriangles(osg::Node& root)
    {
        std::vector<SliceTriangle> out;
        // Visitor path is [root, descendants], not the scene path to root. Invert only
        // root's own matrix so verts land in root-local (model space for a PAT). Using
        // inverse(full world) warps debris that is parented under a scaled object.
        osg::NodePath rootPath;
        rootPath.push_back(&root);
        TriangleCollector visitor(out, osg::Matrixd::inverse(osg::computeLocalToWorld(rootPath)));
        root.accept(visitor);
        return out;
    }

    void hideOriginalDrawables(osg::Node& root)
    {
        HideDrawables visitor;
        root.accept(visitor);
    }

    SliceResult sliceMesh(
        const std::vector<SliceTriangle>& input, const osg::Vec3f& planePoint, const osg::Vec3f& planeNormal,
        float minDebrisArea, float minRemainderArea,
        const std::function<float(const std::vector<SliceTriangle>&)>& remainScore)
    {
        SliceResult result;
        osg::Vec3f normal = planeNormal;
        if (normal.normalize() < 1.0e-4f || input.empty())
            return result;
        if (minDebrisArea < 1.f)
            minDebrisArea = 1.f;
        if (minRemainderArea < 1.f)
            minRemainderArea = 1.f;

        auto originalComponents = connectedComponents(input);
        std::vector<SliceTriangle> remainderTris;
        remainderTris.reserve(input.size());

        for (const auto& component : originalComponents)
        {
            std::vector<SliceTriangle> closed = component;
            fillOpenHoles(closed);

            std::vector<SliceTriangle> positive;
            std::vector<SliceTriangle> negative;
            positive.reserve(closed.size());
            negative.reserve(closed.size());
            for (const SliceTriangle& tri : closed)
                clipTriangle(tri, planePoint, normal, positive, negative);

            const float posArea = pieceArea(positive);
            const float negArea = pieceArea(negative);
            const bool cut = posArea > minDebrisArea && negArea > minDebrisArea;
            if (!cut)
            {
                remainderTris.insert(remainderTris.end(), component.begin(), component.end());
                continue;
            }

            result.mDidCut = true;
            auto posPieces = connectedComponents(positive);
            auto negPieces = connectedComponents(negative);
            std::vector<std::vector<SliceTriangle>> pieces;
            pieces.reserve(posPieces.size() + negPieces.size());
            for (auto& p : posPieces)
                pieces.push_back(std::move(p));
            for (auto& p : negPieces)
                pieces.push_back(std::move(p));

            size_t keep = 0;
            float bestScore = -1.f;
            float keepArea = -1.f;
            for (size_t i = 0; i < pieces.size(); ++i)
            {
                const float area = pieceArea(pieces[i]);
                const float score = remainScore ? remainScore(pieces[i]) : area;
                if (score > bestScore || (score == bestScore && area > keepArea))
                {
                    bestScore = score;
                    keepArea = area;
                    keep = i;
                }
            }

            for (size_t i = 0; i < pieces.size(); ++i)
            {
                if (i == keep)
                {
                    remainderTris.insert(remainderTris.end(), pieces[i].begin(), pieces[i].end());
                    continue;
                }
                MeshPiece debris = makePiece(std::move(pieces[i]));
                if (debris.mArea >= minDebrisArea && debris.mTriangles.size() >= 3)
                    result.mDebris.push_back(std::move(debris));
                else
                    remainderTris.insert(remainderTris.end(), debris.mTriangles.begin(), debris.mTriangles.end());
            }
        }

        result.mRemainder = makePiece(std::move(remainderTris));
        if (result.mRemainder.mArea < minRemainderArea)
            result.mDidCut = false;

        auto capPiece = [&](MeshPiece& piece) {
            const float side = (piece.mCentroid - planePoint) * normal;
            addCapFaces(piece.mTriangles, planePoint, normal, side >= 0.f ? -normal : normal);
            piece.mArea = pieceArea(piece.mTriangles);
            piece.mCentroid = pieceCentroid(piece.mTriangles);
        };
        if (result.mDidCut)
        {
            capPiece(result.mRemainder);
            for (MeshPiece& debris : result.mDebris)
                capPiece(debris);
        }
        return result;
    }

    SliceResult sliceMeshPlanes(const std::vector<SliceTriangle>& input,
        const std::vector<osg::Vec3f>& planePoints, const std::vector<osg::Vec3f>& planeNormals,
        float minDebrisArea, float minRemainderArea,
        const std::function<float(const std::vector<SliceTriangle>&)>& remainScore)
    {
        if (planePoints.size() != planeNormals.size() || planePoints.empty())
            return {};
        if (planePoints.size() == 1)
            return sliceMesh(input, planePoints.front(), planeNormals.front(), minDebrisArea, minRemainderArea,
                remainScore);

        SliceResult result;
        if (input.empty())
            return result;
        if (minDebrisArea < 1.f)
            minDebrisArea = 1.f;
        if (minRemainderArea < 1.f)
            minRemainderArea = 1.f;

        std::vector<std::vector<SliceTriangle>> pieces = connectedComponents(input);
        for (size_t p = 0; p < planePoints.size(); ++p)
        {
            osg::Vec3f normal = planeNormals[p];
            if (normal.normalize() < 1.0e-4f)
                continue;
            const osg::Vec3f& planePoint = planePoints[p];
            std::vector<std::vector<SliceTriangle>> next;
            next.reserve(pieces.size() * 2);
            for (auto& piece : pieces)
            {
                std::vector<SliceTriangle> closed = piece;
                fillOpenHoles(closed);
                std::vector<SliceTriangle> positive;
                std::vector<SliceTriangle> negative;
                positive.reserve(closed.size());
                negative.reserve(closed.size());
                for (const SliceTriangle& tri : closed)
                    clipTriangle(tri, planePoint, normal, positive, negative);
                const float posArea = pieceArea(positive);
                const float negArea = pieceArea(negative);
                if (posArea > minDebrisArea && negArea > minDebrisArea)
                {
                    result.mDidCut = true;
                    auto take = [&](std::vector<SliceTriangle>&& side, const osg::Vec3f& capN) {
                        for (auto& component : connectedComponents(side))
                        {
                            addCapFaces(component, planePoint, normal, capN);
                            next.push_back(std::move(component));
                        }
                    };
                    take(std::move(positive), -normal);
                    take(std::move(negative), normal);
                }
                else
                    next.push_back(std::move(piece));
            }
            pieces = std::move(next);
            if (pieces.size() > 64)
                break;
        }

        if (!result.mDidCut)
            return result;

        size_t keep = 0;
        float bestScore = -1.f;
        float keepArea = -1.f;
        for (size_t i = 0; i < pieces.size(); ++i)
        {
            const float area = pieceArea(pieces[i]);
            const float score = remainScore ? remainScore(pieces[i]) : area;
            if (score > bestScore || (score == bestScore && area > keepArea))
            {
                bestScore = score;
                keepArea = area;
                keep = i;
            }
        }
        result.mRemainder = makePiece(std::move(pieces[keep]));
        for (size_t i = 0; i < pieces.size(); ++i)
        {
            if (i == keep)
                continue;
            MeshPiece debris = makePiece(std::move(pieces[i]));
            if (debris.mArea >= minDebrisArea && debris.mTriangles.size() >= 3)
                result.mDebris.push_back(std::move(debris));
            else if (!debris.mTriangles.empty())
            {
                result.mRemainder.mTriangles.insert(result.mRemainder.mTriangles.end(),
                    debris.mTriangles.begin(), debris.mTriangles.end());
            }
        }
        result.mRemainder.mArea = pieceArea(result.mRemainder.mTriangles);
        result.mRemainder.mCentroid = pieceCentroid(result.mRemainder.mTriangles);
        return result;
    }

    osg::ref_ptr<osg::Geode> meshPieceToGeode(const MeshPiece& piece)
    {
        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->setName("slice-remainder");
        geode->getOrCreateStateSet()->setMode(
            GL_CULL_FACE, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

        std::vector<SliceTriangle> visual = piece.mTriangles;
        if (isPlanar(visual))
            addOppositeFaces(visual);

        std::map<osg::StateSet*, std::vector<SliceTriangle>> groups;
        for (const SliceTriangle& tri : visual)
            groups[tri.mStateSet.get()].push_back(tri);

        for (auto& [_, tris] : groups)
        {
            if (tris.empty())
                continue;
            geode->addDrawable(trianglesToGeometry(tris));
        }
        return geode;
    }

    JPH::Ref<JPH::Shape> meshPieceToMeshShape(const MeshPiece& piece)
    {
        if (piece.mTriangles.size() < 1)
            return nullptr;

        JPH::MeshShapeSettings settings;
        settings.mBuildQuality = JPH::MeshShapeSettings::EBuildQuality::FavorRuntimePerformance;
        settings.mTriangleVertices.reserve(piece.mTriangles.size() * 3);
        settings.mIndexedTriangles.reserve(piece.mTriangles.size());
        for (const SliceTriangle& tri : piece.mTriangles)
        {
            const auto base = static_cast<JPH::uint32>(settings.mTriangleVertices.size());
            settings.mTriangleVertices.push_back(Misc::Convert::toJolt<JPH::Float3>(tri.v[0]));
            settings.mTriangleVertices.push_back(Misc::Convert::toJolt<JPH::Float3>(tri.v[1]));
            settings.mTriangleVertices.push_back(Misc::Convert::toJolt<JPH::Float3>(tri.v[2]));
            settings.mIndexedTriangles.emplace_back(base, base + 1, base + 2);
        }
        auto created = settings.Create();
        if (created.HasError())
        {
            Log(Debug::Warning) << "Failed to build sliced mesh shape: " << created.GetError();
            return nullptr;
        }
        return created.Get();
    }

    JPH::Ref<JPH::Shape> meshPieceToConvexHull(const MeshPiece& piece, bool centered)
    {
        JPH::Array<JPH::Vec3> points;
        points.reserve(piece.mTriangles.size() * 3);
        for (const SliceTriangle& tri : piece.mTriangles)
        {
            for (int i = 0; i < 3; ++i)
            {
                const osg::Vec3f p = centered ? (tri.v[i] - piece.mCentroid) : tri.v[i];
                points.emplace_back(p.x(), p.y(), p.z());
            }
        }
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
        Log(Debug::Warning) << "Failed to create slice debris hull from " << points.size() << " points";
        return nullptr;
    }
}
