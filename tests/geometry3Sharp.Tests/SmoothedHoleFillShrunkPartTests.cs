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
        [InlineData(0.05, "lid")] [InlineData(0.5, "lid")] [InlineData(1, "lid")] [InlineData(2, "lid")] [InlineData(1, "through")] [InlineData(2, "through")]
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

        // a tube of n sides with 'rows' rows of corners, open at the top (and at the bottom), with a box on its rim
        // (12 sides with edges of 0.2 are no case for a test: the last digit of the sines, which differs between platforms, decides whether that fill is sound)
        static DMesh3 Tube(int n, int rows, double step, bool bottomOpen)
        {
            var m = new DMesh3();
            for (int k = 0; k < rows; ++k)
                for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n), -step * k));
            int bottom = bottomOpen ? -1 : m.AppendVertex(new Vector3d(0, 0, -step * (rows - 1)));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                for (int k = 0; k + 1 < rows; ++k) {
                    m.AppendTriangle(k * n + i, (k + 1) * n + i, (k + 1) * n + j);
                    m.AppendTriangle(k * n + i, (k + 1) * n + j, k * n + j);
                }
                if (!bottomOpen) m.AppendTriangle(bottom, (rows - 1) * n + j, (rows - 1) * n + i);
            }
            Box(m, new Vector3d(-2, -2, 0), new Vector3d(2, 2, 2), false);
            return m;
        }

        static SmoothedHoleFill FillTop(DMesh3 m, double edge) =>
            new SmoothedHoleFill(m, new MeshBoundaryLoops(m).OrderByDescending(l => m.GetVertex(l.Vertices[0]).z).First()) { TargetEdgeLength = edge };

        // a long tube with a box on its open rim: the fill cuts the rim off, 0.052 of the cube of the hole's diameter and 2 percent of the part, which is above
        // the guard and no reason to refuse it. A short one loses the same and is refused, as that is more than a quarter. The
        // last one, of 6 sides and longer triangles, loses 6 percent of the part, but half the cube of the diameter
        [Theory]
        [InlineData(16, 40, 0.5, 0.25, true)] [InlineData(16, 8, 0.5, 0.25, true)] [InlineData(16, 5, 0.5, 0.25, true)] [InlineData(16, 4, 0.5, 0.25, false)]
        [InlineData(12, 4, 0.5, 0.1, false)] [InlineData(16, 3, 0.5, 0.25, false)] [InlineData(6, 40, 2, 0.4, false)]
        public void ASmallLossOfALongPart_IsNoReasonToRefuse(int n, int rows, double step, double edge, bool filled)
        {
            DMesh3 m = Tube(n, rows, step, false);
            SmoothedHoleFill f = FillTop(m, edge);
            Assert.Equal(filled, f.Apply());
            Assert.InRange(f.VolumeChange, n == 6 ? -0.6 : -0.25, -0.03);
            if (filled) Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // the verdicts do not hang on the last digits of the corners
        [Theory]
        [InlineData(16, 8, 0.5, 0.25, true, true)] [InlineData(16, 6, 0.5, 0.25, true, true)] [InlineData(16, 5, 0.5, 0.25, false, true)]
        [InlineData(16, 5, 0.5, 0.25, true, false)] [InlineData(16, 4, 0.5, 0.25, false, false)]
        public void TheLastDigitsOfTheCorners_DoNotDecide(int n, int rows, double step, double edge, bool bottomOpen, bool filled)
        {
            for (int seed = 0; seed < 6; ++seed) {
                DMesh3 m = Tube(n, rows, step, bottomOpen);
                var random = new Random(seed);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    m.SetVertex(v, new Vector3d(p.x * (1 + random.Next(-1, 2) * 2.3e-16), p.y * (1 + random.Next(-1, 2) * 2.3e-16), p.z));
                }
                Assert.Equal(filled, FillTop(m, edge).Apply());
            }
        }

        // a part that has another opening: that is taken as closed by a fan. The same losses as those of the closed tube, but with 5 rows
        // the remeshing reaches the lower rim and leaves 0.76 of a volume of 6
        [Theory]
        [InlineData(16, 8, 0.5, 0.25, true)] [InlineData(16, 6, 0.5, 0.25, true)] [InlineData(16, 5, 0.5, 0.25, false)] [InlineData(16, 4, 0.5, 0.25, false)] [InlineData(6, 40, 2, 0.4, false)]
        public void WithAnotherOpening_ThatOneCountsAsClosed(int n, int rows, double step, double edge, bool filled)
        {
            DMesh3 m = Tube(n, rows, step, true), before = new DMesh3(m);
            Assert.Equal(filled, FillTop(m, edge).Apply());
            if (!filled) SameMesh(before, m);
        }

        // the same verdicts where the triangles face the other way, as those of a hollow do
        [Theory]
        [InlineData(16, 5, 0.5, 0.25, false, true)] [InlineData(16, 4, 0.5, 0.25, false, false)] [InlineData(6, 40, 2, 0.4, false, false)]
        [InlineData(16, 6, 0.5, 0.25, true, true)] [InlineData(16, 4, 0.5, 0.25, true, false)] [InlineData(6, 40, 2, 0.4, true, false)]
        public void TurnedInsideOut(int n, int rows, double step, double edge, bool bottomOpen, bool filled)
        {
            DMesh3 m = Tube(n, rows, step, bottomOpen);
            m.ReverseOrientation();
            Assert.Equal(filled, FillTop(m, edge).Apply());
        }

        // a second body that shares one corner with the box does not count as a piece of it, be it larger, or open
        [Theory]
        [InlineData(1, false)] [InlineData(1, true)] [InlineData(5, false)] [InlineData(5, true)]
        public void ABodyAtOneCorner_DoesNotCount(double size, bool open)
        {
            DMesh3 m = Tube(12, 5, 0.5, false);
            const int corner = 4 * 12;      // (at the lower rim, so the remeshing leaves the body as it is)
            Vector3d p = m.GetVertex(corner);
            int a = m.AppendVertex(p + new Vector3d(size, 0, -2 * size)), b = m.AppendVertex(p + new Vector3d(size, size, -size)), c = m.AppendVertex(p + new Vector3d(size, 0, -0.5 * size));
            m.AppendTriangle(corner, b, a); m.AppendTriangle(corner, c, b); m.AppendTriangle(corner, a, c);
            if (!open) m.AppendTriangle(a, b, c);
            var before = new DMesh3(m);
            SmoothedHoleFill f = FillTop(m, 0.4);
            Assert.False(f.Apply());
            Assert.InRange(f.VolumeChange, -0.25, -0.03);      // (so the part decides)
            SameMesh(before, m);
        }

        // a wide open sheet with a small hole has no volume to lose, also where the hole is on top of a low hill, which the smoothing wears down
        [Fact]
        public void AnOpenSheet_IsNoPartToLose()
        {
            const int n = 12;
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) m.AppendVertex(new Vector3d(i, j, 0.3 * Math.Exp(-0.5 * ((i - 6.5) * (i - 6.5) + (j - 6) * (j - 6)))));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    if (i == 6 && (j == 6 || j == 5)) continue;
                    int v = i * (n + 1) + j;
                    m.AppendTriangle(v, v + n + 1, v + n + 2); m.AppendTriangle(v, v + n + 2, v + 1);
                }
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m).OrderBy(l => l.Vertices.Length).First()) { TargetEdgeLength = 1, DeclineConstrainedForTests = true };
            Assert.True(f.Apply());
            Assert.True(f.SurroundingsRemeshed);
        }

        // boxes with a hole over several of their triangles and a small body in it: a refusal has the loss as its reason, and a fill that stays has none. (Often
        // the region that is left has no triangle of the fill)
        [Fact]
        public void ManyBoxes_AreRefusedForALossOnly()
        {
            int refused = 0, kept = 0;
            foreach (int seed in Enumerable.Range(0, 200).Where(s => s % 3 == 0)) {       // (boxes with one hole)
                DMesh3 m = WithBody(seed, out SmoothedHoleFill f), old = WithBody(seed, out SmoothedHoleFill g), before = new DMesh3(m);
                g.VolumeGuard = 0;
                if (!g.Apply() || !g.SurroundingsRemeshed) continue;
                bool ok = f.Apply();
                double left = PartVolume(old) / PartVolume(before);
                if (ok) { ++kept; Assert.True(left > 0.7, $"seed {seed} left {left}"); }
                else {
                    ++refused;
                    Assert.True(left < 0.8 || f.VolumeChange < -0.25, $"seed {seed} left {left} change {f.VolumeChange}");
                    SameMesh(before, m);
                }
            }
            Assert.True(kept > 5 && refused > 5, $"{kept} {refused}");
        }

        static DMesh3 WithBody(int seed, out SmoothedHoleFill f)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop loop);
            double mean = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(loop);
            Vector3d c = loop.Vertices.Aggregate(Vector3d.Zero, (s, v) => s + m.GetVertex(v)) / loop.Vertices.Length;
            Box(m, c - 0.1 * mean * Vector3d.One, c + 0.1 * mean * Vector3d.One, false);
            f = new SmoothedHoleFill(m, loop) { TargetEdgeLength = 2 * mean };
            return m;
        }

        // the volume, with the holes closed by fans
        static double PartVolume(DMesh3 mesh)
        {
            var m = new DMesh3(mesh);
            foreach (EdgeLoop l in new MeshBoundaryLoops(m)) new SimpleHoleFiller(m, l).Fill();
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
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

        // a guard above a quarter lets more of the hole's diameter go, but not the part
        [Fact]
        public void AWiderGuard()
        {
            DMesh3 m = Tube(6, 40, 2, false);
            SmoothedHoleFill f = FillTop(m, 0.4);
            f.VolumeGuard = 0.6;
            Assert.True(f.Apply());
            Assert.InRange(f.VolumeChange, -0.6, -0.3);
            m = Part(1, "lid");
            f = Fill(m);
            f.VolumeGuard = 0.6;
            Assert.False(f.Apply());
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
