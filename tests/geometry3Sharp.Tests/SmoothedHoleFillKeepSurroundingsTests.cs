using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using static geometry3Sharp.Tests.SmoothedHoleFillSurroundingsBaseTests;

namespace geometry3Sharp.Tests
{
    /// <summary> SmoothedHoleFill.KeepSurroundings and SurroundingsRemeshed (#2749) </summary>
    public class SmoothedHoleFillKeepSurroundingsTests
    {
        static SmoothedHoleFill Fill(DMesh3 m, EdgeLoop l) => new SmoothedHoleFill(m, l) { TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(l) };

        static void SameMesh(DMesh3 a, DMesh3 b, Func<Vector3d, Vector3d> map = null)
        {
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
            foreach (int v in a.VertexIndices()) Assert.Equal(map == null ? a.GetVertex(v) : map(a.GetVertex(v)), b.GetVertex(v));
        }

        [Fact]
        public void TheOutputs_AreThoseOfTheFillInsideTheHole()
        {
            DMesh3 a = BoxHoleNextToACorner(out EdgeLoop la), b = BoxHoleNextToACorner(out EdgeLoop lb);
            SmoothedHoleFill f = Fill(a, la), inside = Fill(b, lb);
            inside.ConstrainToHoleInterior = true;
            Assert.True(f.KeepSurroundings);
            Assert.True(f.Apply() && inside.Apply());
            SameMesh(a, b);
            Assert.Equal(inside.FillTriangles, f.FillTriangles);
            Assert.Equal(inside.FillVertices, f.FillVertices);
            Assert.NotEmpty(f.FillVertices);
            Assert.Equal(inside.AttemptCount, f.AttemptCount);
            Assert.False(f.SurroundingsRemeshed || inside.SurroundingsRemeshed || f.ConstrainedFallbackUsed || f.VolumeGuardRetried);
        }

        [Fact]
        public void SwitchedOff_TheSurroundingsAreRemeshed_AndTheResultSaysSo()
        {
            DMesh3 m = BoxHoleNextToACorner(out EdgeLoop loop);
            var before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, loop);
            f.KeepSurroundings = false; f.VolumeGuard = 0; f.FallBackToConstrained = false;
            Assert.True(f.Apply());
            Assert.True(f.SurroundingsRemeshed);
            Assert.Contains(before.TriangleIndices(), t => !m.IsTriangle(t) || m.GetTriangle(t) != before.GetTriangle(t));
        }

        [Fact]
        public void SwitchedOff_AFillThatTheGuardOrTheFallbackReplaced_DidNotRemeshThem()
        {
            int guard = 0, fallback = 0, kept = 0;
            // (73, 130, 190: the fill crosses itself in triangles that its own check does not see, and the inner fill replaces it)
            foreach (int seed in Enumerable.Range(0, 30).Concat(new[] { 73, 130, 190 })) {
                DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop loop);
                var before = new DMesh3(m);
                SmoothedHoleFill f = Fill(m, loop);
                f.KeepSurroundings = false;
                Assert.True(f.Apply());
                Assert.Equal(f.VolumeGuardRetried || f.ConstrainedFallbackUsed, !f.SurroundingsRemeshed);
                if (!f.SurroundingsRemeshed) KeepsAll(before, m);
                if (f.VolumeGuardRetried) ++guard; else if (f.ConstrainedFallbackUsed) ++fallback; else ++kept;
            }
            Assert.True(guard > 0 && fallback >= 3 && kept > 0, $"{guard} {fallback} {kept}");
        }

        // where no fill inside the hole is possible, the old way fills it (as it did), and the result says so
        [Fact]
        public void NoFillInsideTheHole_TheSurroundingsAreRemeshed()
        {
            DMesh3 a = BoxHoleNextToACorner(out EdgeLoop la), b = BoxHoleNextToACorner(out EdgeLoop lb);
            SmoothedHoleFill f = Fill(a, la), old = Fill(b, lb);
            f.DeclineConstrainedForTests = true;
            old.KeepSurroundings = false; old.VolumeGuard = 0; old.FallBackToConstrained = false;
            Assert.True(f.Apply() && old.Apply());
            Assert.True(f.SurroundingsRemeshed);
            Assert.False(f.VolumeGuardRetried || f.ConstrainedFallbackUsed);
            Assert.NotEqual(0, f.VolumeChange);
            SameMesh(b, a);
        }

        // ten triangles are left of this box: the hole is all around them, and every fill inside it cuts them. The other way leaves a closed crumb without
        // volume, which is refused (#4081); with the guard off it is kept
        [Fact]
        public void AHoleThatIsMostOfTheSolid_IsRefused_WithoutTheGuardFilledTheOldWay()
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(52, out EdgeLoop loop), n = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, loop), inside = Fill(n, new EdgeLoop(n, loop.Vertices, loop.Edges, false));
            inside.ConstrainToHoleInterior = true; inside.declineSlivers = true;
            Assert.False(inside.Apply());
            Assert.False(f.Apply());
            Assert.Equal(inside.AttemptCount + 1, f.AttemptCount);
            KeepsAll(SmoothedHoleFillUnevenHoleTests.UnevenBox(52, out _), m);
            f.VolumeGuard = 0;
            Assert.True(f.Apply());
            Assert.True(f.SurroundingsRemeshed);
            Assert.Equal(inside.AttemptCount + 1, f.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            Assert.InRange(Volume(m), 0, 1e-5);
            f.VolumeGuard = 0.03;
            // the same instance on another hole: the inner fill is tried again, by the guard and the fallback too
            f.Mesh = SmoothedHoleFillUnevenHoleTests.UnevenBox(73, out EdgeLoop second);
            f.FillLoop = second; f.TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(second); f.KeepSurroundings = false;
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed && !f.SurroundingsRemeshed);
        }

        // the guard's only remedy is the inner fill, which was declined already. The other fill loses more than a quarter of this small part and is
        // refused (#4081), whatever the guard is, but not where it is off
        [Theory]
        [InlineData(1e-6)] [InlineData(0.03)] [InlineData(1)]
        public void AfterADeclinedInnerFill_TheGuardDoesNotTryItAgain(double guard)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(178, out EdgeLoop loop), n = SmoothedHoleFillUnevenHoleTests.UnevenBox(178, out EdgeLoop other);
            SmoothedHoleFill f = Fill(m, loop), inside = Fill(n, other);
            f.VolumeGuard = guard;
            inside.ConstrainToHoleInterior = true; inside.declineSlivers = true;
            Assert.False(inside.Apply());
            Assert.False(f.Apply() || f.RestoreIncomplete);
            Assert.True(f.VolumeChange < -1e-6);
            Assert.Equal(inside.AttemptCount + 1, f.AttemptCount);
            KeepsAll(SmoothedHoleFillUnevenHoleTests.UnevenBox(178, out _), m);
            f = Fill(m, loop);
            f.VolumeGuard = 0;
            Assert.True(f.Apply() && f.SurroundingsRemeshed);
            Assert.True(Volume(m) < 0.75 * Volume(SmoothedHoleFillUnevenHoleTests.UnevenBox(178, out _)));
            Assert.Equal(inside.AttemptCount + 1, f.AttemptCount);
        }

        // neither way fills this hole: each is tried once, the inner fill not again as the fallback
        [Fact]
        public void NeitherWay_TheInnerFillIsTriedOnce()
        {
            DMesh3 a = SmoothedHoleFillUnevenHoleTests.UnevenBox(367, out EdgeLoop la), b = SmoothedHoleFillUnevenHoleTests.UnevenBox(367, out EdgeLoop lb);
            DMesh3 c = SmoothedHoleFillUnevenHoleTests.UnevenBox(367, out EdgeLoop lc);
            var before = new DMesh3(a);
            SmoothedHoleFill f = Fill(a, la), inside = Fill(b, lb), old = Fill(c, lc);
            inside.ConstrainToHoleInterior = true; inside.declineSlivers = true;
            old.KeepSurroundings = false; old.FallBackToConstrained = false;
            Assert.False(f.Apply() || inside.Apply() || old.Apply());
            Assert.True(inside.AttemptCount > 0 && old.AttemptCount > 0);
            Assert.Equal(inside.AttemptCount + old.AttemptCount, f.AttemptCount);
            Assert.False(f.SurroundingsRemeshed || f.RestoreIncomplete);
            Assert.Equal((before.TriangleCount, before.VertexCount), (a.TriangleCount, a.VertexCount));
            KeepsAll(before, a);
        }

        // a stray triangle through the hole: every fill cuts it, in either way
        [Fact]
        public void NoFillAtAll_LeavesTheMeshAsItWas()
        {
            DMesh3 m = BoxHoleNextToACorner(out EdgeLoop loop);
            m.AppendTriangle(m.AppendVertex(new Vector3d(0.5, 0.5, 0.5)), m.AppendVertex(new Vector3d(1.5, 0.5, 0.6)), m.AppendVertex(new Vector3d(1.5, 0.6, 0.5)));
            var before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, loop);
            Assert.False(f.Apply());
            Assert.False(f.SurroundingsRemeshed || f.RestoreIncomplete);
            Assert.Empty(f.FillTriangles);
            Assert.Equal((before.TriangleCount, before.VertexCount), (m.TriangleCount, m.VertexCount));
            KeepsAll(before, m);
        }

        // a flat sheet of two triangles beside a box; its rim is all it has
        static DMesh3 Sheet(out EdgeLoop loop, double bend = 0)
        {
            var m = new DMesh3();
            m.AppendVertex(Vector3d.Zero); m.AppendVertex(new Vector3d(1, 0, 0)); m.AppendVertex(new Vector3d(1, 1, bend)); m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(5, 5, 5), 0.5 * Vector3d.One) }.Generate().MakeDMesh());
            loop = Assert.Single(new MeshBoundaryLoops(m));
            return m;
        }

        // the remeshing had no vertex to hold on to and drew the sheet into one point, with true (#4081)
        [Theory]
        [InlineData(true, true)] [InlineData(true, false)] [InlineData(false, true)] [InlineData(false, false)]
        public void AFlatSheetOfTwoTriangles_IsNotShrunkToAPoint(bool keep, bool guard)
        {
            DMesh3 m = Sheet(out EdgeLoop loop);
            var before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, loop);
            f.KeepSurroundings = keep;
            if (!guard) f.VolumeGuard = 0;
            for (int again = 0; again < 2; ++again) {
                Assert.False(f.Apply());
                Assert.False(f.SurroundingsRemeshed || f.RestoreIncomplete);
                Assert.Empty(f.FillTriangles);
                Assert.Equal((before.TriangleCount, before.VertexCount), (m.TriangleCount, m.VertexCount));
                KeepsAll(before, m);
            }
        }

        // (turned freely, some come together up to rounding only, or on a short line)
        [Fact]
        public void AFlatSheetOfTwoTriangles_TurnedFreely_IsRefused()
        {
            var r = new Random(4081);
            for (int k = 0; k < 60; ++k) {
                DMesh3 m = Sheet(out EdgeLoop loop);
                var q = new Quaterniond(new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized, 360 * r.NextDouble());
                double stretch = 0.5 + r.NextDouble(), shear = r.NextDouble() - 0.5;
                foreach (int v in m.VertexIndices().ToList()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, q * new Vector3d(p.x + shear * p.y, stretch * p.y, p.z)); }
                var before = new DMesh3(m);
                SmoothedHoleFill f = Fill(m, loop);
                bool filled = f.Apply();
                double area = f.FillTriangles.Sum(t => m.GetTriArea(t));
                Assert.True(!filled || area > 0.1, $"{k}: {area}");
                if (!filled) KeepsAll(before, m);
            }
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void AFlatSheetOfTwoTriangles_IsRefusedInEveryFrame_ABentOneIsFilled(string name)
        {
            Similarity s = Similarity.ByName(name);
            foreach (double bend in new[] { 0, 0.2 }) {
                DMesh3 m = Sheet(out EdgeLoop loop, bend);
                foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
                SmoothedHoleFill f = Fill(m, loop);
                Assert.Equal(bend > 0, f.Apply());
                double k = s.ApplyLength(1);
                Assert.InRange(m.TriangleIndices().Sum(t => m.GetTriArea(t)) / (k * k), bend > 0 ? 7.9 : 6.99, bend > 0 ? 8.3 : 7.01);
            }
        }

        // the fill with an offset is meant to change the surface: as with the switch off
        [Fact]
        public void WithAnOffset_ItIsNotUsed()
        {
            DMesh3 a = BoxHoleNextToACorner(out EdgeLoop la), b = BoxHoleNextToACorner(out EdgeLoop lb);
            SmoothedHoleFill f = Fill(a, la), old = Fill(b, lb);
            old.KeepSurroundings = false;
            foreach (SmoothedHoleFill x in new[] { f, old }) { x.OffsetDistance = 0.3; x.OffsetDirection = Vector3d.AxisX; }
            Assert.True(f.Apply() && old.Apply());
            Assert.True(f.SurroundingsRemeshed && old.SurroundingsRemeshed);
            SameMesh(b, a);
        }

        [Fact]
        public void Reuse_TheOutputsAreThoseOfTheLastApply()
        {
            DMesh3 a = BoxHoleNextToACorner(out EdgeLoop la), b = BoxHoleNextToACorner(out EdgeLoop lb), c = BoxHoleNextToACorner(out EdgeLoop lc);
            SmoothedHoleFill f = Fill(a, la);
            f.KeepSurroundings = false; f.VolumeGuard = 0; f.FallBackToConstrained = false;
            Assert.True(f.Apply() && f.SurroundingsRemeshed);
            f.Mesh = b; f.FillLoop = lb; f.KeepSurroundings = true;
            Assert.True(f.Apply());
            Assert.False(f.SurroundingsRemeshed);
            Assert.Equal(0, f.VolumeChange);
            Assert.True(Fill(c, lc).Apply());
            SameMesh(c, b);
            // (declined once: the next call tries the fill inside the hole again)
            DMesh3 d = BoxHoleNextToACorner(out EdgeLoop ld), e = BoxHoleNextToACorner(out EdgeLoop le);
            f.Mesh = d; f.FillLoop = ld; f.DeclineConstrainedForTests = true;
            Assert.True(f.Apply() && f.SurroundingsRemeshed);
            f.Mesh = e; f.FillLoop = le; f.DeclineConstrainedForTests = false;
            Assert.True(f.Apply() && !f.SurroundingsRemeshed);
            SameMesh(c, e);
        }

        [Fact]
        public void AHoleOfOneTriangle_IsFilledByIt()
        {
            DMesh3 m = BoxHoleNextToACorner(out EdgeLoop loop);
            Assert.True(new LiepaHoleFill(m, loop).Apply());
            m.RemoveTriangle(m.TriangleIndices().First(), true, false);
            SmoothedHoleFill f = Fill(m, new MeshBoundaryLoops(m).Loops.Single());
            Assert.True(f.Apply());
            Assert.False(f.SurroundingsRemeshed);
            Assert.Single(f.FillTriangles);
        }

        [Fact]
        public void RefineAndFair_IsUsedByTheDefault()
        {
            DMesh3 m = BoxHoleNextToACorner(out EdgeLoop loop);
            var before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, loop);
            f.RefineAndFair = true;
            Assert.True(f.Apply());
            Assert.True(f.RefinedAndFaired && !f.SurroundingsRemeshed);
            KeepsAll(before, m);
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().Select(s => new object[] { s.Name });

        [Theory]
        [MemberData(nameof(Frames))]
        public void IsInvariantUnderSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = BoxHoleNextToACorner(out EdgeLoop la), b = BoxHoleNextToACorner(out EdgeLoop lb);
            double edge = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(la);
            foreach (int v in b.VertexIndices().ToList()) b.SetVertex(v, s.Apply(b.GetVertex(v)));
            var before = new DMesh3(b);
            SmoothedHoleFill fa = Fill(a, la), fb = Fill(b, lb);
            fb.TargetEdgeLength = s.ApplyLength(edge);
            Assert.True(fa.Apply() && fb.Apply());
            Assert.False(fa.SurroundingsRemeshed || fb.SurroundingsRemeshed);
            KeepsAll(before, b);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
            if (s.IsExact) SameMesh(a, b, s.Apply);
            double k = s.ApplyLength(1);
            Assert.InRange(b.TriangleIndices().Sum(t => b.GetTriArea(t)) / (k * k), 24 - 0.01, 24 + 0.01);
        }
    }
}
