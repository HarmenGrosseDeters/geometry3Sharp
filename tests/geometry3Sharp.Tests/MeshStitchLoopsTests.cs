using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshStitchLoopsTests
    {
        // Two coaxial open cylindrical collars (bottom y=0..1, top y=2..3) with different slice counts.
        static (DMesh3 mesh, EdgeLoop topOfLower, EdgeLoop bottomOfUpper) TwoCollars(int slices0 = 8, int slices1 = 12)
        {
            DMesh3 lower = new OpenCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 1, Slices = slices0 }.Generate().MakeDMesh();
            DMesh3 upper = new OpenCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 1, Slices = slices1 }.Generate().MakeDMesh();
            MeshTransforms.Translate(upper, new Vector3d(0, 2, 0));
            MeshEditor.Append(lower, upper);

            var loops = new MeshBoundaryLoops(lower).Loops;
            Assert.Equal(4, loops.Count);

            EdgeLoop l0 = loops.First(l => Math.Abs(l.Vertices.Average(v => lower.GetVertex(v).y) - 1.0) < 1e-6);
            EdgeLoop l1 = loops.First(l => Math.Abs(l.Vertices.Average(v => lower.GetVertex(v).y) - 2.0) < 1e-6);

            // Orient l1 to travel in the same angular direction as l0 around the Y axis.
            double Angle(int v) { Vector3d p = lower.GetVertex(v); return Math.Atan2(p.z, p.x); }
            double d0 = Math.Sin(Angle(l0.Vertices[1]) - Angle(l0.Vertices[0]));
            double d1 = Math.Sin(Angle(l1.Vertices[1]) - Angle(l1.Vertices[0]));
            if (d0 * d1 < 0)
                l1.Reverse();

            return (lower, l0, l1);
        }

        static (int[] c0, int[] c1) AngleCorrespondences(DMesh3 mesh, EdgeLoop l0, EdgeLoop l1, int count)
        {
            double Angle(int v) { Vector3d p = mesh.GetVertex(v); return Math.Atan2(p.z, p.x); }
            int[] c0 = new int[count];
            int[] c1 = new int[count];
            for (int k = 0; k < count; ++k) {
                int v0 = l0.Vertices[(k * l0.Vertices.Length) / count];
                double a0 = Angle(v0);
                int best = l1.Vertices.OrderBy(v => {
                    double da = Math.Abs(Angle(v) - a0);
                    return Math.Min(da, 2 * Math.PI - da);
                }).First();
                c0[k] = v0;
                c1[k] = best;
            }
            return (c0, c1);
        }

        [Fact]
        public void AddKnownCorrespondences_KeepsUpstreamContractsAndRollsBackReversedOrSwappedStitches()
        {
            var (mesh, l0, l1) = TwoCollars(8, 12);
            var st = new MeshStitchLoops(mesh, l0, l1);
            int triBefore = mesh.TriangleCount;

            // Null arrays throw ArgumentNullException; length mismatch keeps upstream Exception.
            Assert.Throws<ArgumentNullException>(() => st.AddKnownCorrespondences(null, Array.Empty<int>()));
            Assert.Throws<ArgumentNullException>(() => st.AddKnownCorrespondences(Array.Empty<int>(), null));
            Assert.Throws<Exception>(() => st.AddKnownCorrespondences(new[] { l0.Vertices[0] }, Array.Empty<int>()));

            // 0 correspondences keeps upstream no-op behavior (Stitch returns true and adds 0 triangles);
            // 1 correspondence keeps upstream blind-stitching exception in Stitch().
            st.AddKnownCorrespondences(Array.Empty<int>(), Array.Empty<int>());
            Assert.True(st.Stitch());
            Assert.Equal(triBefore, mesh.TriangleCount);

            st.AddKnownCorrespondences(new[] { l0.Vertices[0] }, new[] { l1.Vertices[0] });
            Assert.Throws<Exception>(() => st.Stitch());

            // Missing vertex (not in loop): throws IndexOutOfRangeException in Stitch() without modifying Mesh.
            st.AddKnownCorrespondences(new[] { l0.Vertices[0], 999999 }, new[] { l1.Vertices[0], l1.Vertices[6] });
            Assert.Throws<IndexOutOfRangeException>(() => st.Stitch());
            Assert.Equal(triBefore, mesh.TriangleCount);

            // Reversed / swapped correspondences on TwoCollars(8, 12): AddKnownCorrespondences succeeds like
            // upstream, Stitch() returns false, and rollback leaves zero stray triangles.
            st.AddKnownCorrespondences(
                new[] { l0.Vertices[0], l0.Vertices[2], l0.Vertices[5] },
                new[] { l1.Vertices[0], l1.Vertices[8], l1.Vertices[4] });
            Assert.False(st.Stitch());
            Assert.Equal(triBefore, mesh.TriangleCount);
            Assert.True(mesh.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }

        [Fact]
        public void Stitch_MidStitchFailure_RollsBackAllAddedTrianglesCleanly()
        {
            var (mesh, l0, l1) = TwoCollars(8, 12);
            var (c0, c1) = AngleCorrespondences(mesh, l0, l1, 3);

            // Close one edge of Loop0 by attaching an extra dummy triangle so stitching succeeds on early edges
            // and fails partway through when hitting the non-boundary edge.
            int a = l0.Vertices[3], b = l0.Vertices[4];
            int eid = mesh.FindEdge(a, b);
            Index2i ab = mesh.GetOrientedBoundaryEdgeV(eid);
            int blocker = mesh.AppendVertex(new Vector3d(0, 1.5, 0));
            Assert.True(mesh.AppendTriangle(ab.b, ab.a, blocker) >= 0);

            int triCountBefore = mesh.TriangleCount;
            int edgeCountBefore = mesh.EdgeCount;

            // Both TrustLoopOrientations = true and false must fail cleanly and roll back every partial triangle.
            foreach (bool trust in new[] { true, false }) {
                var st = new MeshStitchLoops(mesh, l0, l1) { TrustLoopOrientations = trust };
                st.AddKnownCorrespondences(c0, c1);
                Assert.False(st.Stitch());
                Assert.Equal(triCountBefore, mesh.TriangleCount);
                Assert.Equal(edgeCountBefore, mesh.EdgeCount);
                Assert.True(mesh.CheckValidity(eFailMode: FailMode.ReturnOnly));
            }
        }

        [Fact]
        public void Stitch_ValidDifferentLengthLoops_ProducesManifoldResultAndIsSafeOnReuse()
        {
            var (mesh, l0, l1) = TwoCollars(8, 12);
            var (c0, c1) = AngleCorrespondences(mesh, l0, l1, 3);

            var st = new MeshStitchLoops(mesh, l0, l1) { TrustLoopOrientations = false };
            st.AddKnownCorrespondences(c0, c1);
            Assert.True(st.Stitch());
            Assert.True(mesh.CheckValidity(eFailMode: FailMode.ReturnOnly));

            // The two inner boundary loops are now stitched, leaving only the 2 outer ends.
            var remainingLoops = new MeshBoundaryLoops(mesh);
            Assert.Equal(2, remainingLoops.Count);
            Assert.Equal(1, MeshTopologySummary.Compute(mesh).Components);

            // Reusing Stitch() on the already-stitched mesh must fail cleanly without modifying the mesh.
            int trisAfter = mesh.TriangleCount;
            Assert.False(st.Stitch());
            Assert.Equal(trisAfter, mesh.TriangleCount);
            Assert.True(mesh.CheckValidity(eFailMode: FailMode.ReturnOnly));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_ProduceIdenticalManifoldStitchTopology(string name)
        {
            Similarity s = Similarity.ByName(name);
            var (orig, l0, l1) = TwoCollars(8, 12);
            var (c0, c1) = AngleCorrespondences(orig, l0, l1, 3);

            DMesh3 m = Invariance.Transformed(orig, s);
            var ml0 = EdgeLoop.FromVertices(m, l0.Vertices);
            var ml1 = EdgeLoop.FromVertices(m, l1.Vertices);

            var st = new MeshStitchLoops(m, ml0, ml1) { TrustLoopOrientations = false };
            st.AddKnownCorrespondences(c0, c1);
            Assert.True(st.Stitch());
            Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.Equal(orig.TriangleCount + 8 + 12, m.TriangleCount);
            Assert.Equal(2, new MeshBoundaryLoops(m).Count);
        }

        [Fact]
        public void Stitch_MutatedShorterLoopAfterCorrespondences_ThrowsWithoutModifyingMesh()
        {
            var (mesh, l0, l1) = TwoCollars(8, 12);
            var st = new MeshStitchLoops(mesh, l0, l1);
            st.AddKnownCorrespondences(
                new[] { l0.Vertices[5], l0.Vertices[7] },
                new[] { l1.Vertices[6], l1.Vertices[10] });

            // Replace Loop0 with a shorter loop so previously computed span indices [5, 7] are out of range.
            st.Loop0 = new EdgeLoop(mesh, l0.Vertices.Take(3).ToArray(), l0.Edges.Take(3).ToArray(), false);
            int triBefore = mesh.TriangleCount;
            Assert.Throws<IndexOutOfRangeException>(() => st.Stitch());
            Assert.Equal(triBefore, mesh.TriangleCount);
        }
    }
}
