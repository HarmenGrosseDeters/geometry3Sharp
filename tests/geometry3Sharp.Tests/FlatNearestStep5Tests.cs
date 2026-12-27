// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    [CollectionDefinition("FlatNearestStep5Default", DisableParallelization = true)]
    public class FlatNearestStep5DefaultCollection { }

    /// <summary>
    /// Bit-identity, filter, tie/degenerate, empty-mesh, invalidation, invariance, concurrency, and
    /// MeshMeshCut tests for Step 5 (#3369): flat-array TestIntersection and FindAllIntersections between two trees.
    /// (FindNearestTriangles was stopped at the 20% profile gate: 3.6% boxes+reads vs 92.9% DistTriangle3Triangle3.)
    /// </summary>
    public class FlatNearestStep5Tests
    {
        static DMesh3 MakeDeformedSphere(int divs = 10, double radius = 2.0)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = divs }.Generate().MakeDMesh();
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                m.SetVertex(vid, p * (1.0 + 0.14 * Math.Sin(3.0 * p.x) * Math.Cos(2.0 * p.y)));
            }
            return m;
        }

        static DMesh3 TransformedCopy(DMesh3 src, Func<Vector3d, Vector3d> xform)
        {
            DMesh3 copy = new DMesh3(src, false, MeshComponents.None);
            foreach (int v in copy.VertexIndices())
                copy.SetVertex(v, xform(copy.GetVertex(v)));
            return copy;
        }

        static void AssertIntersectionsBitEqual(
            DMeshAABBTree3.IntersectionsQueryResult expected,
            DMeshAABBTree3.IntersectionsQueryResult actual)
        {
            Assert.Equal(expected.Points.Count, actual.Points.Count);
            for (int i = 0; i < expected.Points.Count; ++i) {
                var a = expected.Points[i];
                var b = actual.Points[i];
                Assert.Equal(a.t0, b.t0);
                Assert.Equal(a.t1, b.t1);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point.x), BitConverter.DoubleToInt64Bits(b.point.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point.y), BitConverter.DoubleToInt64Bits(b.point.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point.z), BitConverter.DoubleToInt64Bits(b.point.z));
            }

            Assert.Equal(expected.Segments.Count, actual.Segments.Count);
            for (int i = 0; i < expected.Segments.Count; ++i) {
                var a = expected.Segments[i];
                var b = actual.Segments[i];
                Assert.Equal(a.t0, b.t0);
                Assert.Equal(a.t1, b.t1);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point0.x), BitConverter.DoubleToInt64Bits(b.point0.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point0.y), BitConverter.DoubleToInt64Bits(b.point0.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point0.z), BitConverter.DoubleToInt64Bits(b.point0.z));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point1.x), BitConverter.DoubleToInt64Bits(b.point1.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point1.y), BitConverter.DoubleToInt64Bits(b.point1.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.point1.z), BitConverter.DoubleToInt64Bits(b.point1.z));
            }
        }

        [Theory]
        [InlineData(DMeshAABBTree3.BuildStrategy.TopDownMidpoint)]
        [InlineData(DMeshAABBTree3.BuildStrategy.TopDownMedian)]
        [InlineData(DMeshAABBTree3.BuildStrategy.BottomUpFromOneRings)]
        public void BitIdenticalAcrossStrategiesTransformsAndOverlapCases(DMeshAABBTree3.BuildStrategy strategy)
        {
            DMesh3 meshA = MakeDeformedSphere(10);
            Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(0.37, 0.82, 0.43).Normalized, 27.0);
            Func<Vector3d, Vector3d> overlapXform = p => rot * (p * 0.93) + new Vector3d(0.55, -0.32, 0.21);
            Func<Vector3d, Vector3d> disjointXform = p => rot * p + new Vector3d(12.0, 0.0, 0.0);

            DMesh3 meshOverlap = TransformedCopy(meshA, overlapXform);
            DMesh3 meshDisjoint = TransformedCopy(meshA, disjointXform);
            // Tight enclosing box shell: root boxes overlap 100%, deep traversal, guaranteed non-intersecting
            AxisAlignedBox3d ab = meshA.CachedBounds;
            DMesh3 meshShell = new GridBox3Generator {
                Box = new Box3d(ab.Center, ab.Extents + new Vector3d(0.05)),
                EdgeVertices = 10,
                NoSharedVertices = false,
            }.Generate().MakeDMesh();

            var refA = new DMeshAABBTree3(meshA, false); refA.Build(strategy);
            var refOv = new DMeshAABBTree3(meshOverlap, false); refOv.Build(strategy);
            var refDis = new DMeshAABBTree3(meshDisjoint, false); refDis.Build(strategy);
            var refSh = new DMeshAABBTree3(meshShell, false); refSh.Build(strategy);

            var flatA = new DMeshAABBTree3(meshA, false) { UseFlatNearest = true }; flatA.Build(strategy); flatA.EnsureFlatNearestBuilt();
            var flatOv = new DMeshAABBTree3(meshOverlap, false) { UseFlatNearest = true }; flatOv.Build(strategy); flatOv.EnsureFlatNearestBuilt();
            var flatDis = new DMeshAABBTree3(meshDisjoint, false) { UseFlatNearest = true }; flatDis.Build(strategy); flatDis.EnsureFlatNearestBuilt();
            var flatSh = new DMeshAABBTree3(meshShell, false) { UseFlatNearest = true }; flatSh.Build(strategy); flatSh.EnsureFlatNearestBuilt();

            // 1. Overlapping meshes, no transform
            Assert.True(refA.TestIntersection(refOv));
            Assert.Equal(refA.TestIntersection(refOv), flatA.TestIntersection(flatOv));
            var rOv = refA.FindAllIntersections(refOv);
            var fOv = flatA.FindAllIntersections(flatOv);
            Assert.True(rOv.Segments.Count > 50);
            AssertIntersectionsBitEqual(rOv, fOv);

            // 2. Disjoint meshes, no transform
            Assert.False(refA.TestIntersection(refDis));
            Assert.Equal(refA.TestIntersection(refDis), flatA.TestIntersection(flatDis));
            AssertIntersectionsBitEqual(refA.FindAllIntersections(refDis), flatA.FindAllIntersections(flatDis));

            // 3. Tight enclosing shell (near-miss), no transform
            Assert.False(refA.TestIntersection(refSh));
            Assert.Equal(refA.TestIntersection(refSh), flatA.TestIntersection(flatSh));
            AssertIntersectionsBitEqual(refA.FindAllIntersections(refSh), flatA.FindAllIntersections(flatSh));

            // 4. Self-tree query (ReferenceEquals(this, otherTree)) with overlapping and disjoint TransformF
            Assert.True(refA.TestIntersection(refA, overlapXform));
            Assert.Equal(refA.TestIntersection(refA, overlapXform), flatA.TestIntersection(flatA, overlapXform));
            var rSelfX = refA.FindAllIntersections(refA, overlapXform);
            var fSelfX = flatA.FindAllIntersections(flatA, overlapXform);
            Assert.True(rSelfX.Segments.Count > 50);
            AssertIntersectionsBitEqual(rSelfX, fSelfX);

            Assert.False(refA.TestIntersection(refA, disjointXform));
            Assert.Equal(refA.TestIntersection(refA, disjointXform), flatA.TestIntersection(flatA, disjointXform));
            AssertIntersectionsBitEqual(refA.FindAllIntersections(refA, disjointXform), flatA.FindAllIntersections(flatA, disjointXform));

            // 5. Distinct trees with TransformF (both hit and near-miss)
            Func<Vector3d, Vector3d> tinyShift = p => p + new Vector3d(0.001, -0.002, 0.0015);
            Assert.False(refA.TestIntersection(refSh, tinyShift));
            Assert.Equal(refA.TestIntersection(refSh, tinyShift), flatA.TestIntersection(flatSh, tinyShift));
            AssertIntersectionsBitEqual(refA.FindAllIntersections(refOv, tinyShift), flatA.FindAllIntersections(flatOv, tinyShift));

            // 6. Mixed switches (one flat, one default) falls back cleanly and stays bit-identical
            Assert.Equal(refA.TestIntersection(refOv), flatA.TestIntersection(refOv));
            AssertIntersectionsBitEqual(rOv, flatA.FindAllIntersections(refOv));

            // 7. Determinism on repeated calls
            AssertIntersectionsBitEqual(fOv, flatA.FindAllIntersections(flatOv));
            AssertIntersectionsBitEqual(fSelfX, flatA.FindAllIntersections(flatA, overlapXform));
        }

        [Fact]
        public void BitIdenticalWithTriangleFiltersOnEitherOrBothTrees()
        {
            DMesh3 meshA = MakeDeformedSphere(10);
            Func<Vector3d, Vector3d> xform = p => p + new Vector3d(1.1, 0.25, -0.35);
            DMesh3 meshB = TransformedCopy(meshA, xform);

            var refA = new DMeshAABBTree3(meshA, true);
            var refB = new DMeshAABBTree3(meshB, true);
            var flatA = new DMeshAABBTree3(meshA, true) { UseFlatNearest = true }; flatA.EnsureFlatNearestBuilt();
            var flatB = new DMeshAABBTree3(meshB, true) { UseFlatNearest = true }; flatB.EnsureFlatNearestBuilt();

            Func<int, bool>[] filters = {
                null,
                tid => (tid & 1) == 0,
                tid => (tid % 3) == 1,
                tid => false,
            };

            foreach (var fA in filters) {
                foreach (var fB in filters) {
                    refA.TriangleFilterF = flatA.TriangleFilterF = fA;
                    refB.TriangleFilterF = flatB.TriangleFilterF = fB;

                    Assert.Equal(refA.TestIntersection(refB), flatA.TestIntersection(flatB));
                    AssertIntersectionsBitEqual(refA.FindAllIntersections(refB), flatA.FindAllIntersections(flatB));

                    Assert.Equal(refA.TestIntersection(refA, xform), flatA.TestIntersection(flatA, xform));
                    AssertIntersectionsBitEqual(refA.FindAllIntersections(refA, xform), flatA.FindAllIntersections(flatA, xform));
                }
            }
        }

        [Fact]
        public void BitIdenticalOnTiesCoplanarTouchDegenerateEmptyAndSimilarity()
        {
            // 1. Empty meshes: never allocate flat arrays and match reference
            var empty = new DMesh3();
            var nonEmpty = MakeDeformedSphere(6);
            var refEmpty = new DMeshAABBTree3(empty, true);
            var refNon = new DMeshAABBTree3(nonEmpty, true);
            var flatEmpty = new DMeshAABBTree3(empty, true) { UseFlatNearest = true };
            var flatNon = new DMeshAABBTree3(nonEmpty, true) { UseFlatNearest = true };
            flatNon.EnsureFlatNearestBuilt();

            for (int i = 0; i < 300; ++i) {
                Assert.False(flatEmpty.TestIntersection(flatNon));
                Assert.False(flatNon.TestIntersection(flatEmpty));
                Assert.False(flatEmpty.TestIntersection(flatEmpty));
            }
            AssertIntersectionsBitEqual(refEmpty.FindAllIntersections(refNon), flatEmpty.FindAllIntersections(flatNon));
            AssertIntersectionsBitEqual(refNon.FindAllIntersections(refEmpty), flatNon.FindAllIntersections(flatEmpty));
            AssertIntersectionsBitEqual(refEmpty.FindAllIntersections(refEmpty), flatEmpty.FindAllIntersections(flatEmpty));
            Assert.Equal(0, flatEmpty.FlatNearestMemoryBytes);

            // 2. Ties, vertex-touch, edge-touch, coplanar overlap, and degenerate triangles
            DMesh3 a = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)),
                EdgeVertices = 4,
            }.Generate().MakeDMesh();
            // Add collinear degenerate triangle and point-degenerate triangle to a
            int d0 = a.AppendVertex(new Vector3d(-0.5, 0, 0));
            int d1 = a.AppendVertex(new Vector3d(0.0, 0, 0));
            int d2 = a.AppendVertex(new Vector3d(0.5, 0, 0));
            a.AppendTriangle(d0, d1, d2);
            int p0 = a.AppendVertex(new Vector3d(0, 0, 1));
            int p1 = a.AppendVertex(new Vector3d(0, 0, 1));
            int p2 = a.AppendVertex(new Vector3d(0, 0, 1));
            a.AppendTriangle(p0, p1, p2);

            // Partner cases: identical (coplanar), touching face at x=2, touching vertex at (2,2,2), crossing degenerate tri
            Func<Vector3d, Vector3d>[] cases = {
                p => p,
                p => p + new Vector3d(2.0, 0, 0),
                p => p + new Vector3d(2.0, 2.0, 2.0),
                p => p + new Vector3d(0.25, 0.0, 0.0),
                p => p + new Vector3d(0.0, 0.0, 1.0),
            };
            var refA = new DMeshAABBTree3(a, true);
            var flatA = new DMeshAABBTree3(a, true) { UseFlatNearest = true };
            flatA.EnsureFlatNearestBuilt();

            foreach (var xf in cases) {
                DMesh3 b = TransformedCopy(a, xf);
                var refB = new DMeshAABBTree3(b, true);
                var flatB = new DMeshAABBTree3(b, true) { UseFlatNearest = true };
                flatB.EnsureFlatNearestBuilt();

                Assert.Equal(refA.TestIntersection(refB), flatA.TestIntersection(flatB));
                AssertIntersectionsBitEqual(refA.FindAllIntersections(refB), flatA.FindAllIntersections(flatB));

                Assert.Equal(refA.TestIntersection(refA, xf), flatA.TestIntersection(flatA, xf));
                AssertIntersectionsBitEqual(refA.FindAllIntersections(refA, xf), flatA.FindAllIntersections(flatA, xf));
            }

            // 3. Similarity.All invariance (exact bit-for-bit vs reference under every similarity)
            DMesh3 sA = MakeDeformedSphere(8);
            DMesh3 sB = TransformedCopy(sA, p => p + new Vector3d(1.2, -0.4, 0.3));
            foreach (Similarity s in Similarity.All()) {
                DMesh3 tA = Invariance.Transformed(sA, s);
                DMesh3 tB = Invariance.Transformed(sB, s);
                var rA = new DMeshAABBTree3(tA, true);
                var rB = new DMeshAABBTree3(tB, true);
                var fA = new DMeshAABBTree3(tA, true) { UseFlatNearest = true }; fA.EnsureFlatNearestBuilt();
                var fB = new DMeshAABBTree3(tB, true) { UseFlatNearest = true }; fB.EnsureFlatNearestBuilt();

                Assert.Equal(rA.TestIntersection(rB), fA.TestIntersection(fB));
                AssertIntersectionsBitEqual(rA.FindAllIntersections(rB), fA.FindAllIntersections(fB));
            }
        }

        [Fact]
        public void DetectsModifiedMeshOnEitherTreeAndRebuildsCleanly()
        {
            DMesh3 a = MakeDeformedSphere(8);
            DMesh3 b = TransformedCopy(a, p => p + new Vector3d(1.0, 0, 0));

            var treeA = new DMeshAABBTree3(a, true) { UseFlatNearest = true };
            var treeB = new DMeshAABBTree3(b, true) { UseFlatNearest = true };
            treeA.EnsureFlatNearestBuilt();
            treeB.EnsureFlatNearestBuilt();

            Assert.True(treeA.TestIntersection(treeB));

            // Unbuilt partner throws identically
            var unbuilt = new DMeshAABBTree3(b, false) { UseFlatNearest = true };
            Assert.Throws<Exception>(() => treeA.TestIntersection(unbuilt));
            Assert.Throws<Exception>(() => treeA.FindAllIntersections(unbuilt));

            // Mutate other mesh without rebuilding -> must throw
            b.SetVertex(0, b.GetVertex(0) + new Vector3d(50, 0, 0));
            Assert.Throws<Exception>(() => treeA.TestIntersection(treeB));
            Assert.Throws<Exception>(() => treeA.FindAllIntersections(treeB));
            treeB.Build();
            Assert.Equal(0, treeB.FlatNearestMemoryBytes);
            treeB.EnsureFlatNearestBuilt();

            // Mutate this mesh without rebuilding -> must throw
            a.SetVertex(0, a.GetVertex(0) + new Vector3d(-50, 0, 0));
            Assert.Throws<Exception>(() => treeA.TestIntersection(treeB));
            Assert.Throws<Exception>(() => treeA.FindAllIntersections(treeB));
            treeA.Build();
            Assert.Equal(0, treeA.FlatNearestMemoryBytes);
            treeA.EnsureFlatNearestBuilt();

            var refA = new DMeshAABBTree3(a, true);
            var refB = new DMeshAABBTree3(b, true);
            Assert.Equal(refA.TestIntersection(refB), treeA.TestIntersection(treeB));
            AssertIntersectionsBitEqual(refA.FindAllIntersections(refB), treeA.FindAllIntersections(treeB));
        }

        [Fact]
        public void LazyThresholdBuildsOnceUnderConcurrentTwoTreeQueries()
        {
            DMesh3 a = MakeDeformedSphere(8);
            DMesh3 b = TransformedCopy(a, p => p + new Vector3d(1.1, -0.2, 0.15));

            var refA = new DMeshAABBTree3(a, true);
            var refB = new DMeshAABBTree3(b, true);
            var flatA = new DMeshAABBTree3(a, true) { UseFlatNearest = true };
            var flatB = new DMeshAABBTree3(b, true) { UseFlatNearest = true };

            // Single call stays below threshold -> 0 flat bytes allocated on both trees
            bool refHit = refA.TestIntersection(refB);
            var refAll = refA.FindAllIntersections(refB);
            Assert.Equal(refHit, flatA.TestIntersection(flatB));
            AssertIntersectionsBitEqual(refAll, flatA.FindAllIntersections(flatB));
            Assert.Equal(0, flatA.FlatNearestMemoryBytes);
            Assert.Equal(0, flatB.FlatNearestMemoryBytes);

            // Concurrent calls crossing both thresholds
            int calls = (flatA.FlatNearestBuildThreshold + flatB.FlatNearestBuildThreshold) * 2;
            var hitGot = new bool[calls];
            var segCounts = new int[calls];
            Parallel.For(0, calls, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => {
                hitGot[i] = flatA.TestIntersection(flatB);
                if ((i & 31) == 0) {
                    var res = flatA.FindAllIntersections(flatB);
                    segCounts[i] = res.Segments.Count;
                }
            });

            Assert.All(hitGot, h => Assert.Equal(refHit, h));
            for (int i = 0; i < calls; i += 32)
                Assert.Equal(refAll.Segments.Count, segCounts[i]);
            Assert.True(flatA.FlatNearestMemoryBytes > 0);
            Assert.True(flatB.FlatNearestMemoryBytes > 0);
            Assert.Equal(1, flatA.FlatNearestBuildCount);
            Assert.Equal(1, flatB.FlatNearestBuildCount);
            AssertIntersectionsBitEqual(refAll, flatA.FindAllIntersections(flatB));
        }
    }

    [Collection("FlatNearestStep5Default")]
    public class FlatNearestStep5MeshMeshCutTests
    {
        [Fact]
        public void MeshMeshCutIsBitIdenticalWithUseFlatNearestDefault()
        {
            DMesh3 target = new Sphere3Generator_NormalizedCube { Radius = 2.0, EdgeVertices = 10 }.Generate().MakeDMesh();
            DMesh3 cutter = new GridBox3Generator {
                Box = new Box3d(new Vector3d(1.1, 0.25, -0.2), new Vector3d(1.2, 1.3, 1.1)),
                EdgeVertices = 6,
            }.Generate().MakeDMesh();

            DMesh3 targetRef = new DMesh3(target);
            DMesh3 targetFlat = new DMesh3(target);

#pragma warning disable CS0618 // Testing real-user MeshMeshCut bit-identity
            var cutRef = new MeshMeshCut { Target = targetRef, CutMesh = cutter };
            cutRef.Compute();

            bool prev = DMeshAABBTree3.UseFlatNearestDefault;
            try {
                DMeshAABBTree3.UseFlatNearestDefault = true;
                var cutFlat = new MeshMeshCut { Target = targetFlat, CutMesh = cutter };
                cutFlat.Compute();

                Assert.Equal(cutRef.Status, cutFlat.Status);
                Assert.Equal(cutRef.FailedSegmentInsertions, cutFlat.FailedSegmentInsertions);
            } finally {
                DMeshAABBTree3.UseFlatNearestDefault = prev;
            }
#pragma warning restore CS0618

            Assert.True(targetRef.TriangleCount > target.TriangleCount);
            Assert.Equal(targetRef.VertexCount, targetFlat.VertexCount);
            Assert.Equal(targetRef.TriangleCount, targetFlat.TriangleCount);
            Assert.Equal(targetRef.MaxVertexID, targetFlat.MaxVertexID);
            Assert.Equal(targetRef.MaxTriangleID, targetFlat.MaxTriangleID);

            foreach (int vid in targetRef.VertexIndices()) {
                Assert.True(targetFlat.IsVertex(vid));
                Vector3d a = targetRef.GetVertex(vid);
                Vector3d b = targetFlat.GetVertex(vid);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.x), BitConverter.DoubleToInt64Bits(b.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.y), BitConverter.DoubleToInt64Bits(b.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.z), BitConverter.DoubleToInt64Bits(b.z));
            }
            foreach (int tid in targetRef.TriangleIndices()) {
                Assert.True(targetFlat.IsTriangle(tid));
                Assert.Equal(targetRef.GetTriangle(tid), targetFlat.GetTriangle(tid));
            }
        }
    }
}
