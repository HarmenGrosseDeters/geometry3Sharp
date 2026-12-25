using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3930 (F04, OC03): a hole of three vertices is filled with one triangle, which was checked only with ConstrainToHoleInterior: in the default mode a triangle that cuts the mesh was
    /// returned with true. OffsetDistance had no effect on such a hole.
    /// </summary>
    public class SmoothedHoleFillThreeCornersTests
    {
        static DMesh3 Box(Vector3d center, Vector3d half, int n)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half), EdgeVertices = n }.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            return new DMesh3(m, true);
        }

        // a box of half size 2 without the triangle of its upper side that is nearest to the middle; its three corners are in the middle of that side
        static DMesh3 WithHole(out Vector3d middle)
        {
            DMesh3 m = Box(Vector3d.Zero, new Vector3d(2, 2, 2), 5);
            int gone = m.TriangleIndices().OrderBy(t => m.GetTriCentroid(t).Distance(new Vector3d(0.1, 0.05, 2))).First();
            middle = m.GetTriCentroid(gone);
            Assert.Equal(MeshResult.Ok, m.RemoveTriangle(gone, false, false));
            Assert.Equal(3, new MeshBoundaryLoops(m)[0].VertexCount);
            return m;
        }
        // and a bar through the hole, without touching its rim
        static DMesh3 WithBar()
        {
            DMesh3 m = WithHole(out Vector3d middle);
            MeshEditor.Append(m, Box(middle, new Vector3d(0.05, 0.05, 0.5), 2));
            return m;
        }

        static SmoothedHoleFill Fill(DMesh3 m, string mode)
        {
            return new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) {
                ConstrainToHoleInterior = mode == "constrained", KeepSurroundings = mode != "surroundings", TargetEdgeLength = 0.5
            };
        }

        public static IEnumerable<object[]> ModesAndFrames()
        {
            return new[] { "default", "surroundings", "constrained" }.SelectMany(m => Similarity.Names().Select(n => new[] { m, n[0] }));
        }

        [Theory]
        [MemberData(nameof(ModesAndFrames))]
        public void ATriangleThatCutsTheMeshIsNotKept(string mode, string frame)
        {
            DMesh3 m = Invariance.Transformed(WithBar(), Similarity.ByName(frame)), given = new DMesh3(m);
            SmoothedHoleFill fill = Fill(m, mode);
            for (int run = 0; run < 2; ++run) {
                Assert.False(fill.Apply());
                Assert.Empty(fill.FillTriangles);
                Assert.Empty(fill.FillVertices);
                Assert.True(m.IsSameMesh(given, true, Epsilon: 0));
                Assert.True(m.CheckValidity(eFailMode: FailMode.ReturnOnly));
            }
        }

        [Theory]
        [MemberData(nameof(ModesAndFrames))]
        public void AFreeHoleIsFilledWithItsTriangle(string mode, string frame)
        {
            DMesh3 m = Invariance.Transformed(WithHole(out _), Similarity.ByName(frame));
            int n = m.TriangleCount;
            SmoothedHoleFill fill = Fill(m, mode);
            Assert.True(fill.Apply());
            Assert.Equal(n + 1, m.TriangleCount);
            Assert.Single(fill.FillTriangles);
            Assert.False(fill.SurroundingsRemeshed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Fact]
        public void ATriangleWithoutAreaIsNotKept()
        {
            // three corners on a line: the one triangle has no area
            foreach (string mode in new[] { "default", "surroundings", "constrained" }) {
                var m = new DMesh3(false, false, false, false);
                int a = m.AppendVertex(Vector3d.Zero), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(2, 0, 0));
                int top = m.AppendVertex(new Vector3d(1, 1, 1)), side = m.AppendVertex(new Vector3d(1, -1, 1));
                m.AppendTriangle(a, b, top); m.AppendTriangle(b, c, top); m.AppendTriangle(c, a, side);
                m.AppendTriangle(a, top, side); m.AppendTriangle(top, c, side);
                var given = new DMesh3(m);
                Assert.Equal(3, new MeshBoundaryLoops(m)[0].VertexCount);
                Assert.False(Fill(m, mode).Apply(), mode);
                Assert.True(m.IsSameMesh(given, true, Epsilon: 0), mode);
            }
        }

        [Theory]
        [MemberData(nameof(ModesAndFrames))]
        public void AnOffsetMovesTheFill(string mode, string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 m = WithHole(out _);
            double volume = Invariance.Volume(Box(Vector3d.Zero, new Vector3d(2, 2, 2), 5));
            m = Invariance.Transformed(m, s);
            Vector3d up = (Invariance.Transformed(Box(Vector3d.AxisZ, Vector3d.One, 2), s).CachedBounds.Center - Invariance.Transformed(Box(Vector3d.Zero, Vector3d.One, 2), s).CachedBounds.Center).Normalized;
            SmoothedHoleFill fill = Fill(m, mode);
            fill.TargetEdgeLength *= s.Scale;
            fill.OffsetDirection = up;
            fill.OffsetDistance = 0.5 * s.Scale;
            Assert.True(fill.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(fill.FillTriangles.Length > 1);
            double added = Invariance.Volume(m) / Math.Pow(s.Scale, 3) - volume;
            Assert.True(added > 0.02, frame + ": " + added);
        }
    }
}
