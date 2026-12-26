using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: a small open box that touches a second body at its hole. No fill inside the hole is possible, and the one that remeshes the surroundings
    // shrank the box to almost nothing, with Apply() true
    public class SmoothedHoleFillShrunkPartTests
    {
        static void Box(DMesh3 m, Vector3d a, Vector3d b, bool open)
        {
            var v = new int[8];
            for (int i = 0; i < 8; ++i)
                v[i] = m.AppendVertex(new Vector3d((i & 1) == 0 ? a.x : b.x, (i & 2) == 0 ? a.y : b.y, (i & 4) == 0 ? a.z : b.z));
            void Quad(int p, int q, int r, int s) { m.AppendTriangle(v[p], v[q], v[r]); m.AppendTriangle(v[p], v[r], v[s]); }
            Quad(0, 2, 3, 1);
            if (!open) Quad(4, 5, 7, 6);
            Quad(0, 1, 5, 4); Quad(2, 6, 7, 3); Quad(0, 4, 6, 2); Quad(1, 3, 7, 5);
        }

        // the box open at the top, z -depth..0, and a neighbour: "lid" stands on it, "through" pokes through the hole
        static DMesh3 Part(double depth, string neighbour)
        {
            var m = new DMesh3();
            Box(m, new Vector3d(0, 0, -depth), new Vector3d(1, 0.8, 0), true);
            if (neighbour == "lid") Box(m, new Vector3d(-0.5, -0.5, 0), new Vector3d(1.5, 1.5, 1), false);
            if (neighbour == "through") Box(m, new Vector3d(0.3, 0.3, -0.1), new Vector3d(0.6, 0.6, 1), false);
            return m;
        }

        static SmoothedHoleFill Fill(DMesh3 m, double scale = 1) => new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) { TargetEdgeLength = 0.9 * scale };

        static void SameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            foreach (int v in a.VertexIndices()) Assert.Equal(a.GetVertex(v), b.GetVertex(v));
        }

        [Theory]
        [InlineData(0.5, "lid")] [InlineData(1, "lid")] [InlineData(2, "lid")] [InlineData(1, "through")] [InlineData(2, "through")]
        public void ALossOfThePart_IsRefused_AndTheMeshIsAsBefore(double depth, string neighbour)
        {
            DMesh3 m = Part(depth, neighbour);
            SmoothedHoleFill f = Fill(m);
            for (int run = 0; run < 2; ++run) {        // (the same instance twice)
                Assert.False(f.Apply());
                Assert.False(f.RestoreIncomplete);
                Assert.Empty(f.FillTriangles);
                if (depth >= 1) Assert.True(f.VolumeChange < -0.3, $"{f.VolumeChange}");
                SameMesh(Part(depth, neighbour), m);
            }
        }

        [Theory]
        [InlineData(1)] [InlineData(2)]
        public void WithoutTheNeighbour_TheBoxIsClosed(double depth)
        {
            DMesh3 m = Part(depth, "");
            Assert.True(Fill(m).Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.InRange(MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x, 0.799 * depth, 0.801 * depth);
        }

        // a long tube of 12 sides with a box on its open rim: the fill cuts the rim off, 0.052 of the cube of the hole's diameter and 2 percent of the
        // part, which is above the guard and no reason to refuse it. A short one loses the same and is refused, as that is more than a quarter. The
        // last one, of 6 sides and longer triangles, loses 6 percent of the part, but half the cube of the diameter
        [Theory]
        [InlineData(12, 40, 0.5, 0.2, true)] [InlineData(12, 8, 0.5, 0.2, true)] [InlineData(12, 5, 0.5, 0.2, true)] [InlineData(12, 4, 0.5, 0.2, false)] [InlineData(12, 4, 0.5, 0.1, false)]
        [InlineData(12, 3, 0.5, 0.2, false)] [InlineData(6, 40, 2, 0.4, false)]
        public void ASmallLossOfALongPart_IsNoReasonToRefuse(int n, int rows, double step, double edge, bool filled)
        {
            var m = new DMesh3();
            for (int k = 0; k < rows; ++k)
                for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n), -step * k));
            int bottom = m.AppendVertex(new Vector3d(0, 0, -step * (rows - 1)));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                for (int k = 0; k + 1 < rows; ++k) {
                    m.AppendTriangle(k * n + i, (k + 1) * n + i, (k + 1) * n + j);
                    m.AppendTriangle(k * n + i, (k + 1) * n + j, k * n + j);
                }
                m.AppendTriangle(bottom, (rows - 1) * n + j, (rows - 1) * n + i);
            }
            Box(m, new Vector3d(-2, -2, 0), new Vector3d(2, 2, 2), false);
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) { TargetEdgeLength = edge };
            Assert.Equal(filled, f.Apply());
            Assert.InRange(f.VolumeChange, n == 6 ? -0.6 : -0.25, -0.03);
            if (filled) Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // the guard decides: with 0 it is off, and the old fill comes back
        [Fact]
        public void WithTheGuardOff_TheOldFillIsKept()
        {
            DMesh3 m = Part(1, "lid");
            SmoothedHoleFill f = Fill(m);
            f.VolumeGuard = 0;
            Assert.True(f.Apply());
            Assert.True(m.IsClosed());
            Assert.True(f.SurroundingsRemeshed);
        }

        // (above the loss of this case, 0.38 of the cube of the hole's diameter)
        [Fact]
        public void ASmallerLossThanTheGuard_IsKept()
        {
            DMesh3 m = Part(1, "lid");
            SmoothedHoleFill f = Fill(m);
            f.VolumeGuard = 0.5;
            Assert.True(f.Apply());
            Assert.True(m.IsClosed());
            Assert.InRange(f.VolumeChange, -0.5, -0.3);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void EveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Part(1, "through"), b = Invariance.Transformed(a, s), before = new DMesh3(b);
            SmoothedHoleFill fa = Fill(a), fb = Fill(b, s.Scale);
            Assert.False(fa.Apply());
            Assert.False(fb.Apply());
            SameMesh(before, b);
            if (s.IsExact) Assert.Equal(fa.VolumeChange, fb.VolumeChange);
        }
    }
}
