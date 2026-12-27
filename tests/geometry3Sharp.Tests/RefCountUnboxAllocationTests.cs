// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#if NET      // AllocationProbe is for .NET only
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression tests for eliminating boxed Int32 allocations from non-generic RefCountVector.GetEnumerator()
    /// in DMesh3.BoundaryEdgeIndices, DMesh3.GetBounds, DMesh3.WindingNumber, DMesh3.CompactCopy,
    /// NTMesh3.BoundaryEdgeIndices, NTMesh3.GetBounds, and Reducer.Precompute (#4351 item 3).
    /// </summary>
    public class RefCountUnboxAllocationTests
    {
        static DMesh3 MakeSphere(int edgeVerts)
        {
            return new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
        }

        static DMesh3 MakeSparseOpenMesh(int edgeVerts)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = edgeVerts }.Generate().MakeDMesh();
            m.EnableVertexNormals(Vector3f.AxisY);
            m.EnableVertexColors(Vector3f.One);
            m.EnableVertexUVs(Vector2f.Zero);
            m.EnableTriangleGroups(0);
            int k = 0;
            var toRemove = new List<int>();
            foreach (int vid in m.VertexIndices()) {
                m.SetVertexColor(vid, new Vector3f((vid % 7) * 0.1f, 0.5f, 0.25f));
                m.SetVertexUV(vid, new Vector2f(vid * 0.001f, (vid % 11) * 0.05f));
                // Remove leading vertices too so the first live vertex id is > 0.
                if (vid < 10 || (k % 6) == 0)
                    toRemove.Add(vid);
                ++k;
            }
            foreach (int tid in m.TriangleIndices())
                m.SetTriangleGroup(tid, (tid % 5) + 1);
            foreach (int vid in toRemove) {
                if (m.IsVertex(vid))
                    m.RemoveVertex(vid, bRemoveAllTriangles: true, bPreserveManifold: true);
            }
            Assert.True(m.VertexCount > 100);
            Assert.True(m.VertexCount < m.MaxVertexID);
            Assert.True(m.TriangleCount < m.MaxTriangleID);
            Assert.False(m.IsVertex(0));
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            return m;
        }

        static NTMesh3 MakeSparseNTMesh(DMesh3 src)
        {
            var nt = new NTMesh3();
            var map = new Dictionary<int, int>();
            foreach (int vid in src.VertexIndices())
                map[vid] = nt.AppendVertex(src.GetVertex(vid));
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                nt.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }
            // Remove all triangles touching leading vertices < 10 so first live vertex id > 0 and gaps exist.
            var trisToRemove = new List<int>();
            foreach (int tid in nt.TriangleIndices()) {
                Index3i t = nt.GetTriangle(tid);
                if (t.a < 10 || t.b < 10 || t.c < 10)
                    trisToRemove.Add(tid);
            }
            foreach (int tid in trisToRemove)
                nt.RemoveTriangle(tid, bRemoveIsolatedVertices: true);
            Assert.True(nt.VertexCount > 100);
            Assert.False(nt.IsVertex(0));
            return nt;
        }

        static ulong HashMesh(DMesh3 m)
        {
            ulong h = 1469598103934665603UL;
            Action<long> mix = (x) => { h = (h ^ (ulong)x) * 1099511628211UL; };
            mix(m.VertexCount);
            mix(m.TriangleCount);
            mix(m.EdgeCount);
            foreach (int vid in m.VertexIndices()) {
                mix(vid);
                Vector3d p = m.GetVertex(vid);
                mix(BitConverter.DoubleToInt64Bits(p.x));
                mix(BitConverter.DoubleToInt64Bits(p.y));
                mix(BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int tid in m.TriangleIndices()) {
                mix(tid);
                Index3i t = m.GetTriangle(tid);
                mix(t.a); mix(t.b); mix(t.c);
            }
            return h;
        }

        [Fact]
        public void DMesh3_GetBounds_WindingNumber_BoundaryEdgeIndices_AvoidBoxedInt32Allocations()
        {
            // ~2,400 verts, ~7,200 edges, ~4,800 tris: on base (boxing 24 B per index),
            // GetBounds allocates ~58 KB, WindingNumber ~115 KB, and BoundaryEdgeIndices ~173 KB per call.
            DMesh3 mesh = MakeSparseOpenMesh(22);

            // Warm up JIT / tiered compilation
            double sink = 0;
            for (int w = 0; w < 16; ++w) {
                sink += mesh.GetBounds().Volume;
                sink += mesh.WindingNumber(new Vector3d(0.1, 0.2, 0.3));
                foreach (int eid in mesh.BoundaryEdgeIndices())
                    sink += eid;
            }

            long boundsBytes = AllocationProbe.Measure(() => { sink += mesh.GetBounds().Volume; }, 4, 10).Min;
            long windingBytes = AllocationProbe.Measure(() => { sink += mesh.WindingNumber(new Vector3d(0.1, 0.2, 0.3)); }, 4, 10).Min;
            long bdryBytes = AllocationProbe.Measure(() => {
                long s = 0;
                foreach (int eid in mesh.BoundaryEdgeIndices()) s += eid;
                sink += s;
            }, 4, 10).Min;

            Assert.True(double.IsFinite(sink));
#if !NETFRAMEWORK
            Assert.Equal(0L, boundsBytes);
            Assert.Equal(0L, windingBytes);
            // BoundaryEdgeIndices allocates only the single iterator state machine (<= 256 B), not O(MaxEdgeID) boxed Int32s.
            Assert.True(bdryBytes <= 256, $"Expected <= 256 B for BoundaryEdgeIndices iterator, got {bdryBytes} B");
#else
            Assert.True(boundsBytes <= 16 * 1024);
            Assert.True(windingBytes <= 16 * 1024);
            Assert.True(bdryBytes <= 16 * 1024);
#endif
        }

        [Fact]
        public void NTMesh3_GetBounds_BoundaryEdgeIndices_AvoidBoxedInt32Allocations()
        {
            NTMesh3 nt = MakeSparseNTMesh(MakeSparseOpenMesh(22));

            double sink = 0;
            for (int w = 0; w < 16; ++w) {
                sink += nt.GetBounds().Volume;
                foreach (int eid in nt.BoundaryEdgeIndices())
                    sink += eid;
            }

            long boundsBytes = AllocationProbe.Measure(() => { sink += nt.GetBounds().Volume; }, 4, 10).Min;
            long bdryBytes = AllocationProbe.Measure(() => {
                long s = 0;
                foreach (int eid in nt.BoundaryEdgeIndices()) s += eid;
                sink += s;
            }, 4, 10).Min;

            Assert.True(double.IsFinite(sink));
#if !NETFRAMEWORK
            Assert.Equal(0L, boundsBytes);
            Assert.True(bdryBytes <= 256, $"Expected <= 256 B for NTMesh3.BoundaryEdgeIndices iterator, got {bdryBytes} B");
#else
            Assert.True(boundsBytes <= 16 * 1024);
            Assert.True(bdryBytes <= 16 * 1024);
#endif
        }

        sealed class PrecomputeOnlyReducer : Reducer
        {
            public PrecomputeOnlyReducer(DMesh3 m) : base(m) { }
            public void RunPrecompute() => Precompute(false);
            public bool FoundBoundary => HaveBoundary;
            public bool[] BoundaryCache => IsBoundaryVtxCache;
        }

        [Fact]
        public void Reducer_Precompute_AllocatesOnlyBoundaryCache_NoBoxedInt32()
        {
            DMesh3 mesh = MakeSparseOpenMesh(24);
            var red = new PrecomputeOnlyReducer(mesh);
            for (int w = 0; w < 8; ++w)
                red.RunPrecompute();

            long minBytes = AllocationProbe.Measure(() => red.RunPrecompute(), 4, 10).Min;
            // On base, BoundaryEdgeIndices boxes every edge id (~24 * MaxEdgeID > 180 KB) on top of bool[MaxVertexID].
            // After unboxing, Precompute allocates only bool[MaxVertexID] (~3 KB).
            long expectedMax = mesh.MaxVertexID + 1024;
#if !NETFRAMEWORK
            Assert.True(minBytes <= expectedMax, $"Expected <= {expectedMax} B in Reducer.Precompute, got {minBytes} B");
#else
            Assert.True(minBytes <= expectedMax + 16 * 1024);
#endif
            Assert.True(red.FoundBoundary);

            // Verify exact boundary vertex mask against independent edge scan.
            bool[] expected = new bool[mesh.MaxVertexID];
            for (int eid = 0; eid < mesh.MaxEdgeID; ++eid) {
                if (mesh.IsEdge(eid) && mesh.IsBoundaryEdge(eid)) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    expected[ev.a] = true;
                    expected[ev.b] = true;
                }
            }
            Assert.Equal(expected, red.BoundaryCache);
        }

        [Fact]
        public void UnboxedLoops_MatchExpectedResultsOnEmptySparseAndCompactCopy()
        {
            // Empty mesh
            var empty = new DMesh3();
            Assert.Equal(AxisAlignedBox3d.Empty, empty.GetBounds());
            Assert.Empty(empty.BoundaryEdgeIndices());
            Assert.Equal(0.0, empty.WindingNumber(Vector3d.Zero));

            var emptyNt = new NTMesh3();
            Assert.Equal(AxisAlignedBox3d.Empty, emptyNt.GetBounds());
            Assert.Empty(emptyNt.BoundaryEdgeIndices());

            // Sparse mesh with leading deleted vertices and attributes
            DMesh3 sparse = MakeSparseOpenMesh(14);
            AxisAlignedBox3d expectedBox = AxisAlignedBox3d.Empty;
            foreach (int vid in sparse.VertexIndices())
                expectedBox.Contain(sparse.GetVertex(vid));
            Assert.Equal(expectedBox.Min, sparse.GetBounds().Min);
            Assert.Equal(expectedBox.Max, sparse.GetBounds().Max);

            var expectedBdry = new List<int>();
            foreach (int eid in sparse.EdgeIndices())
                if (sparse.IsBoundaryEdge(eid))
                    expectedBdry.Add(eid);
            Assert.Equal(expectedBdry, sparse.BoundaryEdgeIndices().ToList());

            // WindingNumber on closed sphere: inside == 1, outside == 0
            DMesh3 closed = MakeSphere(10);
            Assert.InRange(closed.WindingNumber(Vector3d.Zero), 0.999999, 1.000001);
            Assert.InRange(closed.WindingNumber(new Vector3d(5, 0, 0)), -1e-6, 1e-6);

            // CompactCopy preserves exact vertex count, triangle count, bounds, attributes, and manifoldness
            DMesh3 compact = new DMesh3(sparse, bCompact: true);
            Assert.True(compact.IsCompact);
            Assert.Equal(sparse.VertexCount, compact.VertexCount);
            Assert.Equal(sparse.TriangleCount, compact.TriangleCount);
            Assert.Equal(sparse.GetBounds().Min, compact.GetBounds().Min);
            Assert.Equal(sparse.GetBounds().Max, compact.GetBounds().Max);
            Assert.True(compact.CheckValidity(eFailMode: FailMode.ReturnOnly));

            // NTMesh3 exact agreement
            NTMesh3 nt = MakeSparseNTMesh(sparse);
            AxisAlignedBox3d ntExp = AxisAlignedBox3d.Empty;
            foreach (int vid in nt.VertexIndices())
                ntExp.Contain(nt.GetVertex(vid));
            Assert.Equal(ntExp.Min, nt.GetBounds().Min);
            Assert.Equal(ntExp.Max, nt.GetBounds().Max);
            var ntExpBdry = nt.EdgeIndices().Where(e => nt.IsBoundaryEdge(e)).ToList();
            Assert.Equal(ntExpBdry, nt.BoundaryEdgeIndices().ToList());
        }

        [Fact]
        public void Reducer_Deterministic_Reusable_AndValidOnClosedAndSparseMeshes()
        {
            DMesh3 closed = MakeSphere(16);
            int target = closed.TriangleCount / 2;

            DMesh3 m1 = new DMesh3(closed);
            var r1 = new Reducer(m1);
            r1.ReduceToTriangleCount(target);
            Assert.True(m1.IsClosed());
            Assert.True(m1.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.True(m1.TriangleCount <= target);
            foreach (int vid in m1.VertexIndices())
                Assert.True(m1.GetVertex(vid).IsFinite);

            // Determinism: second fresh run produces bit-identical mesh
            DMesh3 m2 = new DMesh3(closed);
            new Reducer(m2).ReduceToTriangleCount(target);
            Assert.Equal(HashMesh(m1), HashMesh(m2));

            // Reuse: second pass on same Reducer matches fresh Reducer on intermediate mesh
            int target2 = target / 2;
            DMesh3 m2AfterFirst = new DMesh3(m1);
            r1.ReduceToTriangleCount(target2);
            new Reducer(m2AfterFirst).ReduceToTriangleCount(target2);
            Assert.Equal(HashMesh(m1), HashMesh(m2AfterFirst));
            Assert.True(m1.IsClosed());

            // Sparse open mesh reduction determinism
            DMesh3 sparse = MakeSparseOpenMesh(14);
            DMesh3 s1 = new DMesh3(sparse), s2 = new DMesh3(sparse);
            new Reducer(s1).ReduceToTriangleCount(sparse.TriangleCount / 2);
            new Reducer(s2).ReduceToTriangleCount(sparse.TriangleCount / 2);
            Assert.Equal(HashMesh(s1), HashMesh(s2));
            Assert.True(s1.CheckValidity(eFailMode: FailMode.ReturnOnly));

            // Similarity invariance (power-of-2 scale + translation)
            DMesh3 scaled = new DMesh3(closed);
            Vector3d shift = new Vector3d(128.0, -64.0, 32.0);
            MeshTransforms.Scale(scaled, 4.0);
            MeshTransforms.Translate(scaled, shift);
            new Reducer(scaled).ReduceToTriangleCount(target);
            Assert.True(scaled.IsClosed());
            Assert.Equal(m2.TriangleCount, scaled.TriangleCount);
            Assert.Equal(m2.VertexCount, scaled.VertexCount);
            AxisAlignedBox3d bRef = m2.GetBounds();
            AxisAlignedBox3d bScaled = scaled.GetBounds();
            Assert.True((bScaled.Min - (bRef.Min * 4.0 + shift)).Length < 1e-12);
            Assert.True((bScaled.Max - (bRef.Max * 4.0 + shift)).Length < 1e-12);
        }
    }
}
#endif
