using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class RegionOperatorBackPropagateTests
    {
        static DMesh3 Grid(int vertsPerSide)
        {
            return new GriddedRectGenerator() {
                Width = vertsPerSide - 1,
                Height = vertsPerSide - 1,
                EdgeVertices = vertsPerSide
            }.Generate().MakeDMesh();
        }

        static DMesh3 Tetrahedron()
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 0, 1));
            // Outward orientation (positive signed volume)
            Assert.True(m.AppendTriangle(v0, v2, v1) >= 0);
            Assert.True(m.AppendTriangle(v0, v1, v3) >= 0);
            Assert.True(m.AppendTriangle(v0, v3, v2) >= 0);
            Assert.True(m.AppendTriangle(v1, v2, v3) >= 0);
            m.CheckValidity(false, FailMode.Throw);
            Assert.True(m.IsClosed());
            return m;
        }

        static double MeshArea(DMesh3 m)
        {
            double area = 0;
            foreach (int t in m.TriangleIndices())
                area += m.GetTriArea(t);
            return area;
        }

        static void AssertAllVerticesFinite(DMesh3 m)
        {
            foreach (int v in m.VertexIndices())
                Assert.True(m.GetVertex(v).IsFinite, $"vertex {v} is not finite");
        }

        static int[] InteriorQuadPair(DMesh3 grid)
        {
            // Two adjacent triangles strictly in the interior so all 4 vertices are in BaseBorderV.
            foreach (int t0 in grid.TriangleIndices()) {
                Index3i tv = grid.GetTriangle(t0);
                if (grid.IsBoundaryVertex(tv.a) || grid.IsBoundaryVertex(tv.b) || grid.IsBoundaryVertex(tv.c))
                    continue;
                Index3i nbrs = grid.GetTriNeighbourTris(t0);
                for (int k = 0; k < 3; ++k) {
                    int t1 = nbrs[k];
                    if (t1 < 0) continue;
                    Index3i tv1 = grid.GetTriangle(t1);
                    if (grid.IsBoundaryVertex(tv1.a) || grid.IsBoundaryVertex(tv1.b) || grid.IsBoundaryVertex(tv1.c))
                        continue;
                    return new[] { t0, t1 };
                }
            }
            throw new InvalidOperationException("No interior triangle pair found");
        }

        static int[] CornerQuadPair(DMesh3 grid)
        {
            int t0 = 0;
            int t1 = grid.GetTriNeighbourTris(0).array.First(t => t >= 0);
            return new[] { t0, t1 };
        }

        static int FindInternalSubmeshEdge(DMesh3 sub)
        {
            foreach (int eid in sub.EdgeIndices()) {
                if (!sub.IsBoundaryEdge(eid))
                    return eid;
            }
            return DMesh3.InvalidID;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RegionOperator_UnmodifiedTwoTriangleRegion_DoesNotSplitOwnChordEdge(bool useInteriorPair)
        {
            DMesh3 mesh = Grid(5);
            int[] region = useInteriorPair ? InteriorQuadPair(mesh) : CornerQuadPair(mesh);
            int nv = mesh.VertexCount, nt = mesh.TriangleCount;
            double areaBefore = MeshArea(mesh);
            var posBefore = mesh.VertexIndices().Select(v => mesh.GetVertex(v)).OrderBy(p => p.x).ThenBy(p => p.y).ThenBy(p => p.z).ToArray();

            var op = new RegionOperator(mesh, region);
            // Direct RepairPossibleNonManifoldEdges() before BackPropropagate() must not split the region's own chord.
            op.RepairPossibleNonManifoldEdges();
            Assert.Equal(4, op.Region.SubMesh.VertexCount);
            Assert.Equal(2, op.Region.SubMesh.TriangleCount);

            Assert.True(op.BackPropropagate());
            mesh.CheckValidity(false, FailMode.Throw);
            AssertAllVerticesFinite(mesh);
            Assert.Equal(nv, mesh.VertexCount);
            Assert.Equal(nt, mesh.TriangleCount);
            Assert.Equal(2, op.CurrentBaseTriangles.Length);
            Assert.Equal(areaBefore, MeshArea(mesh), 12);

            var posAfter = mesh.VertexIndices().Select(v => mesh.GetVertex(v)).OrderBy(p => p.x).ThenBy(p => p.y).ThenBy(p => p.z).ToArray();
            Assert.Equal(posBefore, posAfter);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RegionRemesher_UnmodifiedTwoTriangleRegion_DoesNotSplitOwnChordEdge(bool useInteriorPair)
        {
            DMesh3 mesh = Grid(5);
            int[] region = useInteriorPair ? InteriorQuadPair(mesh) : CornerQuadPair(mesh);
            var snapshotBefore = new DMesh3(mesh);
            int stampBefore = mesh.Timestamp;
            int nv = mesh.VertexCount, nt = mesh.TriangleCount;
            double areaBefore = MeshArea(mesh);

            var rr = new RegionRemesher(mesh, region) { MinTriangleQuality = 0 };
            rr.RepairPossibleNonManifoldEdges();
            Assert.Equal(4, rr.Region.SubMesh.VertexCount);
            Assert.Equal(2, rr.Region.SubMesh.TriangleCount);
            // BaseMesh must remain untouched before BackPropropagate().
            Assert.Equal(stampBefore, mesh.Timestamp);
            Assert.Equal("", Invariance.Difference(snapshotBefore, mesh));

            Assert.True(rr.BackPropropagate());
            mesh.CheckValidity(false, FailMode.Throw);
            AssertAllVerticesFinite(mesh);
            Assert.Equal(nv, mesh.VertexCount);
            Assert.Equal(nt, mesh.TriangleCount);
            Assert.Equal(2, rr.CurrentBaseTriangles.Length);
            Assert.Equal(areaBefore, MeshArea(mesh), 12);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ExternalChordEdge_IsSplitToPreventNonManifold_WhileOwnChordStaysUnsplit(bool useRemesher)
        {
            // Closed tetrahedron: faces 0=(0,2,1) and 1=(0,1,3) share internal chord (0,1).
            // The opposite diagonal (2,3) exists in BaseMesh on exterior faces 2 and 3.
            DMesh3 unchanged = Tetrahedron();
            int[] region = new[] { 0, 1 };
            if (useRemesher) {
                var rr = new RegionRemesher(unchanged, region) { MinTriangleQuality = 0 };
                Assert.True(rr.BackPropropagate());
            } else {
                var op = new RegionOperator(unchanged, region);
                Assert.True(op.BackPropropagate());
            }
            unchanged.CheckValidity(false, FailMode.Throw);
            Assert.True(unchanged.IsClosed());
            Assert.Equal(4, unchanged.VertexCount);
            Assert.Equal(4, unchanged.TriangleCount);

            // Flipping the submesh chord (0,1) -> (2,3) creates an internal chord that exists OUTSIDE the region.
            // RepairPossibleNonManifoldEdges must split (2,3) so reinsertion stays closed & manifold.
            DMesh3 flipped = Tetrahedron();
            if (useRemesher) {
                var rr = new RegionRemesher(flipped, region) { MinTriangleQuality = 0 };
                int internalEdge = FindInternalSubmeshEdge(rr.Region.SubMesh);
                Assert.True(internalEdge != DMesh3.InvalidID);
                Assert.Equal(MeshResult.Ok, rr.Region.SubMesh.FlipEdge(internalEdge, out _));
                Assert.True(rr.BackPropropagate(true));
                Assert.Equal(4, rr.CurrentBaseTriangles.Length);
            } else {
                var op = new RegionOperator(flipped, region);
                int internalEdge = FindInternalSubmeshEdge(op.Region.SubMesh);
                Assert.True(internalEdge != DMesh3.InvalidID);
                Assert.Equal(MeshResult.Ok, op.Region.SubMesh.FlipEdge(internalEdge, out _));
                Assert.True(op.BackPropropagate(true));
                Assert.Equal(4, op.CurrentBaseTriangles.Length);
            }
            flipped.CheckValidity(false, FailMode.Throw);
            AssertAllVerticesFinite(flipped);
            Assert.True(flipped.IsClosed());
            Assert.Equal(5, flipped.VertexCount);
            Assert.Equal(6, flipped.TriangleCount);

            // Sanity contrast: after removing cur_base_tris, exterior edge (2,3) still exists in BaseMesh,
            // so inserting the flipped chord without submesh repair fails in Release (in Debug, ReinsertSubmesh asserts).
            DMesh3 unrepaired = Tetrahedron();
            var opNoRepair = new RegionOperator(unrepaired, region);
            int eid = FindInternalSubmeshEdge(opNoRepair.Region.SubMesh);
            Assert.Equal(MeshResult.Ok, opNoRepair.Region.SubMesh.FlipEdge(eid, out _));
#if !DEBUG
            Assert.False(opNoRepair.BackPropropagate(false));
#else
            new MeshEditor(unrepaired).RemoveTriangles(region, true);
            Assert.True(unrepaired.FindEdge(2, 3) != DMesh3.InvalidID);
#endif
        }

        // a triangle whose edge already has two is a normal false, in a Debug build too (SmoothedHoleFill restores the mesh then)
        [Fact]
        public void ReinsertSubmesh_ATriangleThatDoesNotFit_IsFalse()
        {
            DMesh3 mesh = Tetrahedron();
            var region = new[] { 0 };
            var part = new DSubmesh3(mesh, region);
            part.ComputeBoundaryInfo(region);
            Index3i face = mesh.GetTriangle(0);
            var editor = new MeshEditor(mesh);
            editor.RemoveTriangles(region, false);
            // another triangle takes the face's place on edge (a,b)
            int e = mesh.AppendVertex(new Vector3d(-1, -1, -1));
            Assert.True(mesh.AppendTriangle(face.a, face.b, e) >= 0);
            int[] new_tris = new int[1];
            Assert.False(editor.ReinsertSubmesh(part, ref new_tris, out IndexMap map));
        }

        [Fact]
        public void ExternalBoundaryEdge_AndMixedRegionExteriorEdge_AreSplitInBothTriangleOrders()
        {
            // Case 1: External boundary edge (et.a outside cur_base_tris, et.b == InvalidID).
            // Open tetrahedron missing face (1,2,3): region = {face 0=(0,2,1), face 1=(0,1,3)};
            // exterior face 2=(0,3,2) makes base edge (2,3) a boundary edge (et.b == InvalidID) outside the region.
            DMesh3 openTet = new DMesh3();
            int v0 = openTet.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = openTet.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = openTet.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = openTet.AppendVertex(new Vector3d(0, 0, 1));
            int t0 = openTet.AppendTriangle(v0, v2, v1);
            int t1 = openTet.AppendTriangle(v0, v1, v3);
            int tExt = openTet.AppendTriangle(v0, v3, v2);
            int extBoundaryE = openTet.FindEdge(v2, v3);
            Assert.Equal(new Index2i(tExt, DMesh3.InvalidID), openTet.GetEdgeT(extBoundaryE));

            var opExtBdry = new RegionOperator(openTet, new[] { t0, t1 });
            int subChord = FindInternalSubmeshEdge(opExtBdry.Region.SubMesh);
            Assert.Equal(MeshResult.Ok, opExtBdry.Region.SubMesh.FlipEdge(subChord, out _));
            Assert.True(opExtBdry.BackPropropagate(true));
            openTet.CheckValidity(false, FailMode.Throw);
            Assert.Equal(5, openTet.VertexCount);
            Assert.Equal(5, openTet.TriangleCount);

            // Case 2: Base edge with one triangle inside cur_base_tris and one outside, in BOTH (in, out) and (out, in)
            // orders of BaseMesh.GetEdgeT, made internal in SubMesh by attaching a triangle on the outside of the border edge.
            foreach (bool regionFirst in new[] { true, false }) {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0));
                int b = m.AppendVertex(new Vector3d(1, 0, 0));
                int c = m.AppendVertex(new Vector3d(0, 1, 0));
                int d = m.AppendVertex(new Vector3d(1, 1, 0));
                int tA = regionFirst ? m.AppendTriangle(a, b, c) : m.AppendTriangle(b, d, c);
                int tB = regionFirst ? m.AppendTriangle(b, d, c) : m.AppendTriangle(a, b, c);
                int regT = regionFirst ? tA : tB;
                int extT = regionFirst ? tB : tA;
                int sharedE = m.FindEdge(b, c);
                Index2i et = m.GetEdgeT(sharedE);
                Assert.Equal(regionFirst ? new Index2i(regT, extT) : new Index2i(extT, regT), et);

                var op = new RegionOperator(m, new[] { regT });
                int subB = op.Region.MapVertexToSubmesh(b);
                int subC = op.Region.MapVertexToSubmesh(c);
                int subExtra = op.Region.SubMesh.AppendVertex(new Vector3d(2, 0.5, 0));
                Assert.True(op.Region.SubMesh.AppendTriangle(subB, subExtra, subC) >= 0);
                // Now (subB, subC) is an internal edge in SubMesh whose base edge has one exterior triangle.
                op.RepairPossibleNonManifoldEdges();
                Assert.Equal(5, op.Region.SubMesh.VertexCount);
                Assert.Equal(4, op.Region.SubMesh.TriangleCount);
            }

            // Case 3: Base boundary edge belonging solely to cur_base_tris (et.a in region, et.b == InvalidID)
            // made internal in SubMesh by attaching a triangle on that open boundary: edge WILL be deleted when
            // cur_base_tris is removed, so RepairPossibleNonManifoldEdges must NOT split it.
            {
                var m = new DMesh3();
                int a = m.AppendVertex(new Vector3d(0, 0, 0));
                int b = m.AppendVertex(new Vector3d(1, 0, 0));
                int c = m.AppendVertex(new Vector3d(0, 1, 0));
                int d = m.AppendVertex(new Vector3d(1, 1, 0));
                int e = m.AppendVertex(new Vector3d(-1, 1, 0));
                // Region = {(a,b,c)}; exterior = {(b,d,c), (a,c,e)} -> border vertices include a, b, c,
                // while edge (a,b) is an open boundary edge of BaseMesh belonging solely to regT.
                int regT = m.AppendTriangle(a, b, c);
                Assert.True(m.AppendTriangle(b, d, c) >= 0);
                Assert.True(m.AppendTriangle(a, c, e) >= 0);
                int openRegEdge = m.FindEdge(a, b);
                Assert.Equal(new Index2i(regT, DMesh3.InvalidID), m.GetEdgeT(openRegEdge));

                var op = new RegionOperator(m, new[] { regT });
                Assert.True(op.Region.BaseBorderV[a] && op.Region.BaseBorderV[b]);
                int subA = op.Region.MapVertexToSubmesh(a);
                int subB = op.Region.MapVertexToSubmesh(b);
                int subOut = op.Region.SubMesh.AppendVertex(new Vector3d(0.5, -1, 0));
                Assert.True(op.Region.SubMesh.AppendTriangle(subB, subA, subOut) >= 0);
                // (subA, subB) is internal in SubMesh with both endpoints in BaseBorderV, and et = (regT, InvalidID).
                op.RepairPossibleNonManifoldEdges();
                Assert.Equal(4, op.Region.SubMesh.VertexCount);
                Assert.Equal(2, op.Region.SubMesh.TriangleCount);
                Assert.True(op.BackPropropagate(true));
                m.CheckValidity(false, FailMode.Throw);
                Assert.Equal(6, m.VertexCount);
                Assert.Equal(4, m.TriangleCount);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void MixedOwnAndExternalChords_SplitsOnlyExternalChord(bool useRemesher)
        {
            // Tetrahedron + 1 extra triangle glued onto an open edge? Build a 5-vertex double-tetrahedron
            // (triangular bipyramid: 6 faces, closed manifold):
            // Equator: v0, v1, v2; top apex v3; bottom apex v4.
            // Faces: top (0,1,3), (1,2,3), (2,0,3); bottom (1,0,4), (2,1,4), (0,2,4).
            // Region = {(0,1,3), (1,2,3), (1,0,4)}:
            //   - Internal chord (1,3) between border verts 1,3 belongs solely to the region (must NOT split).
            //   - Internal chord (0,1) between border verts 0,1 belongs solely to the region (must NOT split).
            //   - Flipping (1,3) to (0,2) collides with exterior edge (0,2) of faces (2,0,3)/(0,2,4) (MUST split).
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(-0.5, 0.8660254037844386, 0));
            int v2 = m.AppendVertex(new Vector3d(-0.5, -0.8660254037844386, 0));
            int v3 = m.AppendVertex(new Vector3d(0, 0, 1));
            int v4 = m.AppendVertex(new Vector3d(0, 0, -1));
            int tTop01 = m.AppendTriangle(v0, v1, v3);
            int tTop12 = m.AppendTriangle(v1, v2, v3);
            Assert.True(m.AppendTriangle(v2, v0, v3) >= 0);
            int tBot10 = m.AppendTriangle(v1, v0, v4);
            Assert.True(m.AppendTriangle(v2, v1, v4) >= 0);
            Assert.True(m.AppendTriangle(v0, v2, v4) >= 0);
            m.CheckValidity(false, FailMode.Throw);
            Assert.True(m.IsClosed());

            int[] region = new[] { tTop01, tTop12, tBot10 };
            DMesh3 sub;
            DSubmesh3 dsub;
            Func<bool> backProp;
            if (useRemesher) {
                var rr = new RegionRemesher(m, region) { MinTriangleQuality = 0 };
                dsub = rr.Region;
                sub = dsub.SubMesh;
                backProp = () => rr.BackPropropagate(true);
            } else {
                var op = new RegionOperator(m, region);
                dsub = op.Region;
                sub = dsub.SubMesh;
                backProp = () => op.BackPropropagate(true);
            }

            // Flip only (v1, v3) -> (v0, v2); leave own chord (v0, v1) intact.
            int subE13 = sub.FindEdge(dsub.MapVertexToSubmesh(v1), dsub.MapVertexToSubmesh(v3));
            Assert.True(subE13 != DMesh3.InvalidID);
            Assert.Equal(MeshResult.Ok, sub.FlipEdge(subE13, out _));

            // Only (v0, v2) should be split (+1 vertex, +2 triangles); own chord (v0, v1) must NOT be split.
            Assert.True(backProp());
            m.CheckValidity(false, FailMode.Throw);
            AssertAllVerticesFinite(m);
            Assert.True(m.IsClosed());
            Assert.Equal(6, m.VertexCount);
            Assert.Equal(8, m.TriangleCount);
            Assert.True(m.FindEdge(v0, v1) != DMesh3.InvalidID);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Reuse_BackPropropagateTwice_IsIdempotentAndHandlesDeletedNonBorderAndRefreshedTriIds(bool useRemesher)
        {
            // 1. Deleted non-border vertex ID in SubToBaseV before Call 2:
            //    BaseMesh has exterior tri (b, d, e) and 3 region tris: t0=(a,b,c), t1=(b,d,c), tTail=(a,f,b).
            //    Border vertices are {b, d}; non-border vertices are {a, c, f}.
            //    Before Call 1, remove sub_tTail from SubMesh (leaving 2 tris with internal chord (b, c) where c is
            //    non-border). RemoveTriangles frees c on t1, then a and f on tTail (LIFO top: f, a, c). ReinsertSubmesh
            //    allocates only 2 vertices (popping f, a), leaving original vertex ID c genuinely deleted before Call 2.
            var mDel = new DMesh3();
            int a = mDel.AppendVertex(new Vector3d(0, 0, 0));
            int b = mDel.AppendVertex(new Vector3d(1, 0, 0));
            int c = mDel.AppendVertex(new Vector3d(0, 1, 0));
            int d = mDel.AppendVertex(new Vector3d(1, 1, 0));
            int e = mDel.AppendVertex(new Vector3d(2, 0.5, 0));
            int f = mDel.AppendVertex(new Vector3d(0.5, -1, 0));
            int t0 = mDel.AppendTriangle(a, b, c);
            int t1 = mDel.AppendTriangle(b, d, c);
            int tTail = mDel.AppendTriangle(a, f, b);
            Assert.True(mDel.AppendTriangle(d, b, e) >= 0);
            mDel.CheckValidity(false, FailMode.Throw);

            int[] delRegion = new[] { t0, t1, tTail };
            if (useRemesher) {
                var rr = new RegionRemesher(mDel, delRegion) { MinTriangleQuality = 0 };
                int subTail = rr.Region.SubMesh.FindTriangle(
                    rr.Region.MapVertexToSubmesh(a), rr.Region.MapVertexToSubmesh(f), rr.Region.MapVertexToSubmesh(b));
                Assert.Equal(MeshResult.Ok, rr.Region.SubMesh.RemoveTriangle(subTail, true));
                Assert.True(rr.BackPropropagate());
                Assert.False(mDel.IsVertex(c)); // precondition: SubToBaseV still holds deleted ID c
                Assert.True(rr.BackPropropagate());
                Assert.Equal(5, mDel.VertexCount);
                Assert.Equal(3, mDel.TriangleCount);
            } else {
                var op = new RegionOperator(mDel, delRegion);
                int subTail = op.Region.SubMesh.FindTriangle(
                    op.Region.MapVertexToSubmesh(a), op.Region.MapVertexToSubmesh(f), op.Region.MapVertexToSubmesh(b));
                Assert.Equal(MeshResult.Ok, op.Region.SubMesh.RemoveTriangle(subTail, true));
                Assert.True(op.BackPropropagate());
                Assert.False(mDel.IsVertex(c)); // precondition: SubToBaseV still holds deleted ID c
                Assert.True(op.BackPropropagate());
                Assert.Equal(5, mDel.VertexCount);
                Assert.Equal(3, mDel.TriangleCount);
            }
            mDel.CheckValidity(false, FailMode.Throw);
            AssertAllVerticesFinite(mDel);

            // 2. Interior-chord reuse with refreshed CurrentBaseTriangles IDs (both chord endpoints in BaseBorderV):
            //    Take 3 interior triangles [tPoke, tA, tB] on Grid(6) where tA and tB share an internal chord between
            //    two BaseBorderV vertices. Poking tPoke in SubMesh turns 3 region triangles into 5; on Call 1, tA and tB
            //    receive brand-new base triangle IDs outside the original region array. Call 2 must query the refreshed
            //    cur_base_tris and leave the chord between tA and tB unsplit.
            DMesh3 grid = Grid(6);
            int[] pair = InteriorQuadPair(grid);
            // Pick a 3rd interior triangle (not in pair, not touching pair's chord) to poke.
            int tPoke = grid.TriangleIndices().First(t => {
                if (t == pair[0] || t == pair[1]) return false;
                Index3i tv = grid.GetTriangle(t);
                Index3i nbrs = grid.GetTriNeighbourTris(t);
                return !grid.IsBoundaryVertex(tv.a) && !grid.IsBoundaryVertex(tv.b) && !grid.IsBoundaryVertex(tv.c)
                    && !nbrs.array.Contains(pair[0]) && !nbrs.array.Contains(pair[1]);
            });
            int[] origTris = new[] { tPoke, pair[0], pair[1] };
            var origSet = new HashSet<int>(origTris);
            int nv0 = grid.VertexCount, nt0 = grid.TriangleCount;

            if (useRemesher) {
                var rr = new RegionRemesher(grid, origTris) { MinTriangleQuality = 0 };
                Assert.Equal(MeshResult.Ok, rr.Region.SubMesh.PokeTriangle(0, out _)); // sub tri 0 is tPoke
                Assert.True(rr.BackPropropagate());
                Assert.Equal(nv0 + 1, grid.VertexCount);
                Assert.Equal(nt0 + 2, grid.TriangleCount);
                Assert.Contains(rr.CurrentBaseTriangles, tid => !origSet.Contains(tid));
                Assert.True(rr.BackPropropagate());
                Assert.Equal(nv0 + 1, grid.VertexCount);
                Assert.Equal(nt0 + 2, grid.TriangleCount);
                Assert.Equal(5, rr.CurrentBaseTriangles.Length);
            } else {
                var op = new RegionOperator(grid, origTris);
                Assert.Equal(MeshResult.Ok, op.Region.SubMesh.PokeTriangle(0, out _));
                Assert.True(op.BackPropropagate());
                Assert.Equal(nv0 + 1, grid.VertexCount);
                Assert.Equal(nt0 + 2, grid.TriangleCount);
                Assert.Contains(op.CurrentBaseTriangles, tid => !origSet.Contains(tid));
                Assert.True(op.BackPropropagate());
                Assert.Equal(nv0 + 1, grid.VertexCount);
                Assert.Equal(nt0 + 2, grid.TriangleCount);
                Assert.Equal(5, op.CurrentBaseTriangles.Length);
            }
            grid.CheckValidity(false, FailMode.Throw);
            AssertAllVerticesFinite(grid);

            // 3. Reuse after an external-chord split on a closed tetrahedron is idempotent.
            DMesh3 tet = Tetrahedron();
            int[] tetRegion = new[] { 0, 1 };
            if (useRemesher) {
                var rr = new RegionRemesher(tet, tetRegion) { MinTriangleQuality = 0 };
                int tetEdge = FindInternalSubmeshEdge(rr.Region.SubMesh);
                Assert.Equal(MeshResult.Ok, rr.Region.SubMesh.FlipEdge(tetEdge, out _));
                Assert.True(rr.BackPropropagate());
                Assert.Equal(5, tet.VertexCount);
                Assert.Equal(6, tet.TriangleCount);
                Assert.True(rr.BackPropropagate());
                Assert.Equal(5, tet.VertexCount);
                Assert.Equal(6, tet.TriangleCount);
            } else {
                var op = new RegionOperator(tet, tetRegion);
                int tetEdge = FindInternalSubmeshEdge(op.Region.SubMesh);
                Assert.Equal(MeshResult.Ok, op.Region.SubMesh.FlipEdge(tetEdge, out _));
                Assert.True(op.BackPropropagate());
                Assert.Equal(5, tet.VertexCount);
                Assert.Equal(6, tet.TriangleCount);
                Assert.True(op.BackPropropagate());
                Assert.Equal(5, tet.VertexCount);
                Assert.Equal(6, tet.TriangleCount);
            }
            tet.CheckValidity(false, FailMode.Throw);
            Assert.True(tet.IsClosed());
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void WholeOpenQuadAsRegion_DoesNotSplitDiagonal(bool useRemesher)
        {
            DMesh3 quad = Grid(2);
            Assert.Equal(4, quad.VertexCount);
            Assert.Equal(2, quad.TriangleCount);
            int[] all = quad.TriangleIndices().ToArray();

            if (useRemesher) {
                var rr = new RegionRemesher(quad, all) { MinTriangleQuality = 0 };
                Assert.True(rr.BackPropropagate());
            } else {
                var op = new RegionOperator(quad, all);
                Assert.True(op.BackPropropagate());
            }
            quad.CheckValidity(false, FailMode.Throw);
            AssertAllVerticesFinite(quad);
            Assert.Equal(4, quad.VertexCount);
            Assert.Equal(2, quad.TriangleCount);
        }

        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void NonBorderBowtieEndpoint_InEitherEdgeSlot_DoesNotTriggerSpuriousChordSplit(bool firstEndpointInBorderV)
        {
            // Two region triangles (a,c,d) and (c,b,d) touch exterior triangle (a,b,e) at vertices a and b.
            // Attach one extra exterior triangle onto edge (a,c) when firstEndpointInBorderV==true (making a in
            // BaseBorderV and b non-border), or onto edge (b,c) when false (making b in BaseBorderV and a non-border).
            // Flipping (c,d) -> (a,b) in SubMesh produces an internal edge where exactly ONE endpoint is in BaseBorderV
            // (in edgev.a when firstEndpointInBorderV==true, and in edgev.b when false). ReinsertSubmesh appends a fresh
            // vertex for the non-border endpoint, so (a,b) cannot collide with (a,b,e) and must NOT be split.
            // Kills dropping !borderV[base_a], dropping !borderV[base_b], and mutating || to &&.
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0));
            int b = m.AppendVertex(new Vector3d(2, 0, 0));
            int c = m.AppendVertex(new Vector3d(1, -1, 0));
            int d = m.AppendVertex(new Vector3d(1, 1, 0));
            int e = m.AppendVertex(new Vector3d(1, 0, 1));
            int f = m.AppendVertex(firstEndpointInBorderV ? new Vector3d(-1, -1, 0) : new Vector3d(3, -1, 0));
            int t0 = m.AppendTriangle(a, c, d);
            int t1 = m.AppendTriangle(c, b, d);
            Assert.True(m.AppendTriangle(a, b, e) >= 0);
            if (firstEndpointInBorderV)
                Assert.True(m.AppendTriangle(c, a, f) >= 0); // shares edge (a,c) -> a,c in BaseBorderV, b NOT
            else
                Assert.True(m.AppendTriangle(b, c, f) >= 0); // shares edge (b,c) -> b,c in BaseBorderV, a NOT

            var op = new RegionOperator(m, new[] { t0, t1 });
            int subChord = FindInternalSubmeshEdge(op.Region.SubMesh);
            Assert.Equal(MeshResult.Ok, op.Region.SubMesh.FlipEdge(subChord, out _));

            int flippedEdge = FindInternalSubmeshEdge(op.Region.SubMesh);
            Index2i ev = op.Region.SubMesh.GetEdgeV(flippedEdge);
            int baseA = op.Region.MapVertexToBaseMesh(ev.a);
            int baseB = op.Region.MapVertexToBaseMesh(ev.b);
            Assert.True(baseA != DMesh3.InvalidID && baseB != DMesh3.InvalidID);
            // Verify which slot holds the border vs non-border endpoint (a was appended first in SubMesh -> ev.a == sub_a).
            Assert.Equal(firstEndpointInBorderV, op.Region.BaseBorderV[baseA]);
            Assert.Equal(!firstEndpointInBorderV, op.Region.BaseBorderV[baseB]);

            op.RepairPossibleNonManifoldEdges();
            Assert.Equal(4, op.Region.SubMesh.VertexCount);
            Assert.Equal(2, op.Region.SubMesh.TriangleCount);
            Assert.True(op.BackPropropagate(true));
            m.CheckValidity(true, FailMode.Throw);
            Assert.Equal(4, m.TriangleCount);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SimilarityInvariance_UnmodifiedAndExternalChord_BitExactOnPowerOfTwoScales(string name)
        {
            Similarity s = Similarity.ByName(name);

            foreach (bool useRemesher in new[] { false, true }) {
                // 1. Unmodified two-triangle grid region: no split, bit-exact on 2^k scales.
                DMesh3 baseGrid = Grid(4);
                int[] region = CornerQuadPair(baseGrid);
                DMesh3 refGrid = new DMesh3(baseGrid);
                if (useRemesher) Assert.True(new RegionRemesher(refGrid, region) { MinTriangleQuality = 0 }.BackPropropagate());
                else Assert.True(new RegionOperator(refGrid, region).BackPropropagate());

                DMesh3 xGrid = Invariance.Transformed(baseGrid, s);
                if (useRemesher) Assert.True(new RegionRemesher(xGrid, region) { MinTriangleQuality = 0 }.BackPropropagate());
                else Assert.True(new RegionOperator(xGrid, region).BackPropropagate());

                xGrid.CheckValidity(false, FailMode.Throw);
                AssertAllVerticesFinite(xGrid);
                Assert.Equal(refGrid.VertexCount, xGrid.VertexCount);
                Assert.Equal(refGrid.TriangleCount, xGrid.TriangleCount);
                DMesh3 backGrid = Invariance.MappedBack(xGrid, s);
                if (s.IsExact) {
                    Assert.Equal("", Invariance.Difference(refGrid, backGrid));
                } else {
                    double tol = 32 * s.Resolution(4.0);
                    foreach (int v in refGrid.VertexIndices())
                        Assert.True(refGrid.GetVertex(v).Distance(backGrid.GetVertex(v)) <= tol);
                    Assert.True(Math.Abs(MeshArea(refGrid) - MeshArea(backGrid)) <= Math.Max(1e-8, tol) * MeshArea(refGrid));
                }

                // 2. Flipped-chord tetrahedron: splits external chord, closed & manifold, bit-exact on 2^k scales.
                DMesh3 baseTet = Tetrahedron();
                int[] tetRegion = new[] { 0, 1 };
                DMesh3 refTet = new DMesh3(baseTet);
                if (useRemesher) {
                    var rr = new RegionRemesher(refTet, tetRegion) { MinTriangleQuality = 0 };
                    Assert.Equal(MeshResult.Ok, rr.Region.SubMesh.FlipEdge(FindInternalSubmeshEdge(rr.Region.SubMesh), out _));
                    Assert.True(rr.BackPropropagate());
                } else {
                    var op = new RegionOperator(refTet, tetRegion);
                    Assert.Equal(MeshResult.Ok, op.Region.SubMesh.FlipEdge(FindInternalSubmeshEdge(op.Region.SubMesh), out _));
                    Assert.True(op.BackPropropagate());
                }

                DMesh3 xTet = Invariance.Transformed(baseTet, s);
                if (useRemesher) {
                    var rr = new RegionRemesher(xTet, tetRegion) { MinTriangleQuality = 0 };
                    Assert.Equal(MeshResult.Ok, rr.Region.SubMesh.FlipEdge(FindInternalSubmeshEdge(rr.Region.SubMesh), out _));
                    Assert.True(rr.BackPropropagate());
                } else {
                    var op = new RegionOperator(xTet, tetRegion);
                    Assert.Equal(MeshResult.Ok, op.Region.SubMesh.FlipEdge(FindInternalSubmeshEdge(op.Region.SubMesh), out _));
                    Assert.True(op.BackPropropagate());
                }

                xTet.CheckValidity(false, FailMode.Throw);
                AssertAllVerticesFinite(xTet);
                Assert.True(xTet.IsClosed());
                Assert.Equal(5, xTet.VertexCount);
                Assert.Equal(6, xTet.TriangleCount);
                DMesh3 backTet = Invariance.MappedBack(xTet, s);
                if (s.IsExact) {
                    Assert.Equal("", Invariance.Difference(refTet, backTet));
                } else {
                    double tol = 32 * s.Resolution(2.0);
                    foreach (int v in refTet.VertexIndices())
                        Assert.True(refTet.GetVertex(v).Distance(backTet.GetVertex(v)) <= tol);
                    Assert.True(Math.Abs(MeshArea(refTet) - MeshArea(backTet)) <= Math.Max(1e-8, tol) * MeshArea(refTet));
                }
            }
        }
    }
}
