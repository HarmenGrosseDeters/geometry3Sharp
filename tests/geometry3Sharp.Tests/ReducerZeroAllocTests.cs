// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Unit tests for the internal zero-allocation 1-ring struct enumerators on DMesh3 and the struct visitor
    /// traversal on DMeshAABBTree3 (#2226 S1).
    /// </summary>
    public class ReducerZeroAllocTests
    {
        static DMesh3 MakeSphere(double radius, int subdivisions, Vector3d center)
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = subdivisions };
            DMesh3 m = gen.Generate().MakeDMesh();
            if (center != Vector3d.Zero)
                MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 MakeHubFan(int spokes)
        {
            // Hub vertex 0 with `spokes` incident edges (>= 8 spills SmallListSet into linked_store).
            var m = new DMesh3();
            int hub = m.AppendVertex(Vector3d.Zero);
            int[] rim = new int[spokes];
            for (int k = 0; k < spokes; ++k) {
                double a = 2.0 * Math.PI * k / spokes;
                rim[k] = m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0));
            }
            for (int k = 0; k < spokes; ++k) {
                int a = rim[k], b = rim[(k + 1) % spokes];
                Assert.True(m.AppendTriangle(hub, a, b) >= 0);
            }
            return m;
        }

        static DMesh3 MakeBowtieMesh()
        {
            var m = new DMesh3();
            int c = m.AppendVertex(Vector3d.Zero);
            int a1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int a2 = m.AppendVertex(new Vector3d(1, 1, 0));
            int b1 = m.AppendVertex(new Vector3d(-1, 0, 0));
            int b2 = m.AppendVertex(new Vector3d(-1, -1, 0));
            Assert.True(m.AppendTriangle(c, a1, a2) >= 0);
            Assert.True(m.AppendTriangle(c, b1, b2) >= 0);
            return m;
        }

        static DMesh3 MakeSameOrientationSharedEdgeMesh()
        {
            // Two triangles sharing directed edge (0 -> 1): both et0 and et1 have sequential (0, 1),
            // exercising the has0 && has1 pendingTri path in DMesh3.VtxTriangleEnumerator.
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(0, 0, 0));
            int v1 = m.AppendVertex(new Vector3d(1, 0, 0));
            int v2 = m.AppendVertex(new Vector3d(0, 1, 0));
            int v3 = m.AppendVertex(new Vector3d(0, -1, 0));
            Assert.True(m.AppendTriangle(v0, v1, v2) >= 0);
            Assert.True(m.AppendTriangle(v0, v1, v3) >= 0);
            return m;
        }

        static List<int> ToList(DMesh3.VtxEdgeEnumerable src) { var r = new List<int>(); foreach (int x in src) r.Add(x); return r; }
        static List<int> ToList(DMesh3.VtxVertexEnumerable src) { var r = new List<int>(); foreach (int x in src) r.Add(x); return r; }
        static List<int> ToList(DMesh3.VtxTriangleEnumerable src) { var r = new List<int>(); foreach (int x in src) r.Add(x); return r; }

        [Fact]
        public void FastOneRingEnumerators_MatchPublicIteratorsInExactOrder()
        {
            DMesh3 sameOrient = MakeSameOrientationSharedEdgeMesh();
            // Confirm sameOrient actually produces 2 triangles for vertex 0 via both iterators
            Assert.Equal(2, ToList(sameOrient.VtxTrianglesFast(0)).Count);

            var meshes = new List<DMesh3> {
                MakeSphere(1.0, 8, Vector3d.Zero),
                MakeHubFan(24),
                MakeBowtieMesh(),
                sameOrient,
            };

            // Open mesh with holes (non-compact IDs) and an isolated vertex
            DMesh3 holes = MakeSphere(1.0, 6, Vector3d.Zero);
            for (int t = 0; t < holes.MaxTriangleID; t += 5)
                if (holes.IsTriangle(t)) holes.RemoveTriangle(t, bRemoveIsolatedVertices: true);
            int isolated = holes.AppendVertex(new Vector3d(5, 5, 5));
            meshes.Add(holes);

            foreach (DMesh3 m in meshes) {
                for (int v = -1; v <= m.MaxVertexID + 2; ++v) {
                    var expEdges = new List<int>(m.VtxEdgesItr(v));
                    Assert.Equal(expEdges, ToList(m.VtxEdgesFast(v)));

                    var expVerts = new List<int>(m.VtxVerticesItr(v));
                    Assert.Equal(expVerts, ToList(m.VtxVerticesFast(v)));

                    var expTris = new List<int>(m.VtxTrianglesItr(v));
                    Assert.Equal(expTris, ToList(m.VtxTrianglesFast(v)));

                    Assert.Equal(m.IsVertex(v) ? expTris.Count : -1, m.GetVtxTriangleCount(v));
                }
            }

            Assert.Empty(ToList(holes.VtxEdgesFast(isolated)));
            Assert.Empty(ToList(holes.VtxVerticesFast(isolated)));
            Assert.Empty(ToList(holes.VtxTrianglesFast(isolated)));

            // Default-constructed enumerators and enumerables (mesh == null guard) must safely return false
            var defE = default(DMesh3.VtxEdgeEnumerator);
            var defV = default(DMesh3.VtxVertexEnumerator);
            var defT = default(DMesh3.VtxTriangleEnumerator);
            Assert.False(defE.MoveNext());
            Assert.False(defV.MoveNext());
            Assert.False(defT.MoveNext());
            Assert.Empty(ToList(default(DMesh3.VtxEdgeEnumerable)));
            Assert.Empty(ToList(default(DMesh3.VtxVertexEnumerable)));
            Assert.Empty(ToList(default(DMesh3.VtxTriangleEnumerable)));
        }

        [Fact]
        public void FastOneRingEnumerators_AllocateZeroBytes()
        {
            DMesh3 hub = MakeHubFan(24);
            long sink = 0;
            // Warm up well past .NET's tiered-JIT / PGO promotion threshold (30 calls) on the exact
            // measurement helper and call path so one-time runtime / stub allocations settle first.
            for (int w = 0; w < 64; ++w)
                MeasureWalkBytes(hub, 1, ref sink);
            MeasureWalkBytes(hub, 64, ref sink);

            // Compare N vs 2N iterations across several trials so a one-time runtime allocation under
            // parallel load cannot flake the assertion, while any per-iteration heap allocation scales
            // linearly with N (diff = alloc(2N) - alloc(N) > 0 and alloc(2N) > 0 on every trial).
            const int N = 500;
            long minDiff = long.MaxValue;
            long minAlloc2N = long.MaxValue;
            for (int trial = 0; trial < 5; ++trial) {
                long allocN = MeasureWalkBytes(hub, N, ref sink);
                long alloc2N = MeasureWalkBytes(hub, 2 * N, ref sink);
                long absDiff = Math.Abs(alloc2N - allocN);
                if (absDiff < minDiff)
                    minDiff = absDiff;
                if (alloc2N < minAlloc2N)
                    minAlloc2N = alloc2N;
                if (minDiff == 0 && minAlloc2N == 0)
                    break;
            }

            Assert.True(sink > 0);
#if NETFRAMEWORK
            // .NET Framework reports per-context (~8 KB) allocation quanta; 500 x 25 vertices x 5 loops would
            // allocate > 4 MB with IEnumerable iterators, so N vs 2N differs by > 4 MB on any heap-alloc mutant.
            Assert.True(minDiff <= 16 * 1024, $"Expected N vs 2N diff <= 16 KB (one net48 quantum), got {minDiff} B");
            Assert.True(minAlloc2N <= 16 * 1024, $"Expected 2N alloc <= 16 KB (one net48 quantum), got {minAlloc2N} B");
#else
            Assert.Equal(0L, minDiff);
            Assert.Equal(0L, minAlloc2N);
            // every measured walk allocates nothing (not only the least of the trials), after the warm-up above (#2953)
            long walkSink = 0;
            Assert.Equal(0L, AllocationProbe.Measure(() => { walkSink += WalkAllOneRings(hub); }, 64, 20).Max);
            Assert.True(walkSink > 0);
#endif
        }

        static long MeasureWalkBytes(DMesh3 hub, int iterations, ref long sink)
        {
            long b0 = GC.GetAllocatedBytesForCurrentThread();
            for (int iter = 0; iter < iterations; ++iter)
                sink += WalkAllOneRings(hub);
            return GC.GetAllocatedBytesForCurrentThread() - b0;
        }

        static long WalkAllOneRings(DMesh3 m)
        {
            long sum = 0;
            for (int v = 0; v < m.MaxVertexID; ++v) {
                if (!m.IsVertex(v)) continue;
                foreach (int e in m.VtxEdgesFast(v)) sum += e + 1;
                foreach (int nb in m.VtxVerticesFast(v)) sum += nb + 1;
                foreach (int t in m.VtxTrianglesFast(v)) sum += t + 1;
                sum += m.GetVtxTriangleCount(v);
                if (m.IsBowtieVertex(v)) sum += 7;
            }
            return sum;
        }

        struct RecordingVisitor : DMeshAABBTree3.ITreeVisitor
        {
            public AxisAlignedBox3d QueryBox;
            public List<(AxisAlignedBox3d box, int depth)> Boxes;
            public List<int> Tris;

            public bool NextBox(ref AxisAlignedBox3d box, int depth)
            {
                Boxes.Add((box, depth));
                return box.Min.x <= QueryBox.Max.x && box.Max.x >= QueryBox.Min.x
                    && box.Min.y <= QueryBox.Max.y && box.Max.y >= QueryBox.Min.y
                    && box.Min.z <= QueryBox.Max.z && box.Max.z >= QueryBox.Min.z;
            }

            public void NextTriangle(int tID)
            {
                Tris.Add(tID);
            }
        }

        static void AssertVisitorMatchesTreeTraversal(DMeshAABBTree3 tree, AxisAlignedBox3d query, int expectedMinTris = 0)
        {
            var refBoxes = new List<(AxisAlignedBox3d, int)>();
            var refTris = new List<int>();
            tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                NextBoxDF = (bx, d) => {
                    refBoxes.Add((bx, d));
                    return bx.Min.x <= query.Max.x && bx.Max.x >= query.Min.x
                        && bx.Min.y <= query.Max.y && bx.Max.y >= query.Min.y
                        && bx.Min.z <= query.Max.z && bx.Max.z >= query.Min.z;
                },
                NextTriangleF = (tid) => refTris.Add(tid)
            });

            var vis = new RecordingVisitor {
                QueryBox = query,
                Boxes = new List<(AxisAlignedBox3d, int)>(),
                Tris = new List<int>()
            };
            tree.DoTraversal(ref vis);
            Assert.Equal(refBoxes, vis.Boxes);
            Assert.Equal(refTris, vis.Tris);
            Assert.True(vis.Tris.Count >= expectedMinTris);
        }

        [Fact]
        public void AabbTreeStructVisitor_MatchesTreeTraversalAndFilterAndTimestamp()
        {
            DMesh3 m = MakeSphere(1.0, 8, Vector3d.Zero);
            var tree = new DMeshAABBTree3(m, true);
            var query = new AxisAlignedBox3d(new Vector3d(0.2, -0.5, -0.5), new Vector3d(1.1, 0.5, 0.5));

            // 1. Unfiltered TopDownMidpoint traversal matches exact box+depth and triangle visit order
            AssertVisitorMatchesTreeTraversal(tree, query, expectedMinTris: 1);

            // 2. TriangleFilterF is respected identically
            tree.TriangleFilterF = (tid) => (tid & 1) == 0;
            AssertVisitorMatchesTreeTraversal(tree, query, expectedMinTris: 1);
            tree.TriangleFilterF = null;

            // 3. Concurrent reuse from multiple tasks
            var refVis = new RecordingVisitor {
                QueryBox = query,
                Boxes = new List<(AxisAlignedBox3d, int)>(),
                Tris = new List<int>()
            };
            tree.DoTraversal(ref refVis);
            var results = new int[4];
            Parallel.For(0, 4, (k) => {
                var v = new RecordingVisitor {
                    QueryBox = query,
                    Boxes = new List<(AxisAlignedBox3d, int)>(),
                    Tris = new List<int>()
                };
                tree.DoTraversal(ref v);
                results[k] = v.Tris.Count;
            });
            for (int k = 0; k < 4; ++k)
                Assert.Equal(refVis.Tris.Count, results[k]);

            // 4. Empty mesh + small meshes (0..5 tris) under BOTH TopDownMidpoint and BottomUpFromOneRings
            // (BottomUpFromOneRings emits single-child i0 < 0 nodes when a layer has an odd count)
            for (int count = 0; count <= 5; ++count) {
                var small = new DMesh3();
                for (int i = 0; i < count; ++i) {
                    int v0 = small.AppendVertex(new Vector3d(i * 2.0, 0, 0));
                    int v1 = small.AppendVertex(new Vector3d(i * 2.0 + 1.0, 0, 0));
                    int v2 = small.AppendVertex(new Vector3d(i * 2.0, 1.0, 0));
                    small.AppendTriangle(v0, v1, v2);
                }
                var sbox = new AxisAlignedBox3d(new Vector3d(-1, -1, -1), new Vector3d(20, 2, 1));

                var tdTree = new DMeshAABBTree3(small, true);
                AssertVisitorMatchesTreeTraversal(tdTree, sbox, expectedMinTris: count);

                var buTree = new DMeshAABBTree3(small, false);
                buTree.Build(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings);
                AssertVisitorMatchesTreeTraversal(buTree, sbox, expectedMinTris: count);
            }

            // 5. Stale mesh timestamp throws
            m.AppendVertex(new Vector3d(9, 9, 9));
            var staleVis = new RecordingVisitor {
                QueryBox = query,
                Boxes = new List<(AxisAlignedBox3d, int)>(),
                Tris = new List<int>()
            };
            Assert.Throws<Exception>(() => tree.DoTraversal(ref staleVis));
        }
    }
}
