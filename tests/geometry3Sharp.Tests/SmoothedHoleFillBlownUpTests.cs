using System.Globalization;
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: the smoothing can swell a fill to many times its area. The remeshing then makes tens of thousands to millions of triangles, and the
    // check declines the fill; that was repeated with every edge length
    public class SmoothedHoleFillBlownUpTests
    {
        const int N0 = 64;

        // a horn, closed at the bottom and open at the top, whose wall rises 'steep' over 0.02 in each ring: the smoothed fill rises far above the
        // hole. With a lid (a box of its own above the hole) the fill runs into it. gentle: so many rings at the hole rise 0.05 only
        static DMesh3 Horn(double steep, bool lid, int N = N0, int gentle = 0)
        {
            int rings = 4 + gentle;
            double Depth(int k) => 0.05 * Math.Min(k, gentle) + steep * Math.Max(0, k - gentle);
            var m = new DMesh3();
            for (int k = 0; k < rings; ++k)
                for (int i = 0; i < N; ++i) {
                    double t = 2 * Math.PI * i / N, r = 1 + 0.02 * k;
                    m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), -Depth(k)));
                }
            for (int k = 0; k + 1 < rings; ++k)
                for (int i = 0; i < N; ++i) {
                    int j = (i + 1) % N;
                    m.AppendTriangle(k * N + i, (k + 1) * N + i, (k + 1) * N + j);
                    m.AppendTriangle(k * N + i, (k + 1) * N + j, k * N + j);
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -Depth(rings - 1)));
            for (int i = 0; i < N; ++i)
                m.AppendTriangle(bottom, (rings - 1) * N + (i + 1) % N, (rings - 1) * N + i);
            if (lid) {
                var g = new GridBox3Generator { Box = new Box3d(new Vector3d(0.2, 0.1, 1.5), new Vector3d(3, 3, 0.1)), EdgeVertices = 3, NoSharedVertices = false };
                g.Generate();
                new MeshEditor(m).AppendMesh(g.MakeDMesh());
            }
            return m;
        }

        static SmoothedHoleFill Fill(DMesh3 m)
        {
            EdgeLoop l = Assert.Single(new MeshBoundaryLoops(m));
            return new SmoothedHoleFill(m, l) { TargetEdgeLength = l.Vertices.Select((v, i) => m.GetVertex(v).Distance(m.GetVertex(l.Vertices[(i + 1) % l.Vertices.Length]))).Average() };
        }

        static IEnumerable<string> Triples(DMesh3 m, IEnumerable<int> tris) => tris.Select(t => m.GetTriangle(t)).Select(t => string.Join(" ", new[] { t.a, t.b, t.c }.OrderBy(x => x))).OrderBy(x => x);

        [Fact]
        public void AFillThatRunsFarThroughTheMesh_IsDeclinedOnce_AndTheBareTriangulationTaken()
        {
            DMesh3 m = Horn(2, true), bare = Horn(2, true);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);        // (7 before, with 180,000 triangles made for nothing)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Empty(f.FillVertices);
            Assert.False(f.SurroundingsRemeshed);
            var liepa = new LiepaHoleFill(bare, new MeshBoundaryLoops(bare)[0]);
            Assert.True(liepa.Apply(), liepa.FailureReason);
            Assert.Equal(Triples(bare, bare.TriangleIndices()), Triples(m, m.TriangleIndices()));
        }

        // a fill that swells as much but is in nobody's way is what the caller asked for: it stays
        [Fact]
        public void AFillThatRisesFar_ButMeetsNothing_Stays()
        {
            DMesh3 m = Horn(2, false);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(1, f.AttemptCount);
            Assert.True(f.FillTriangles.Length > 10000);
            Assert.True(m.IsClosed());
            Assert.True(f.FillTriangles.Max(t => m.GetTriCentroid(t).z) > 3);
            Assert.True(f.FillTriangles.Sum(t => m.GetTriArea(t)) > 15 * Math.PI);        // (15 times the area of the hole)
        }

        // (22 s to 60 s before, all seven attempts)
        [Fact]
        public void AFillThatRisesFartherStill_IsDeclinedOnce_AlsoIfItMeetsNothing()
        {
            DMesh3 m = Horn(8, false);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(N0 - 2, f.FillTriangles.Length);
        }

        // above the 500 vertices of LiepaHoleFill the flat triangulation takes its place (no way to fill the hole without remeshing the surroundings before)
        [Theory]
        [InlineData(2, true)] [InlineData(8, false)]
        public void ALongLoop_WhoseFillSwells_GetsTheFlatTriangulation(double steep, bool lid)
        {
            const int N = 520;
            DMesh3 m = Horn(steep, lid, N);
            EdgeLoop l = Assert.Single(new MeshBoundaryLoops(m));
            Assert.True(l.Vertices.Length > SmoothedHoleFill.LongLoopVertices);
            var f = new SmoothedHoleFill(m, l) { TargetEdgeLength = 0.1 };
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.Equal(N - 2, f.FillTriangles.Length);
            Assert.Empty(f.FillVertices);
            Assert.False(f.SurroundingsRemeshed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // the fill does not swell as much, but is declined. After a large one only the clearly coarser lengths come before the bare triangulation (after a
        // small one all do, AFillOfFewTriangles_IsStillTried), and where it cuts the mesh already before the second remeshing (the lid), that is not done
        [Theory]
        [InlineData(1, 0.088, 8000, 10000, 2, N0 - 2)]      // (the edges of the rim, 0.098, are not clearly longer)
        public void AfterALargeFillThatIsDeclined_ComeTheCoarserLengths_ThenTheBareTriangulation(double steep, double length, int least, int most, int attempts, int triangles)
        {
            DMesh3 m = Horn(steep, true);
            SmoothedHoleFill f = Fill(m);
            f.TargetEdgeLength = length;
            f.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(attempts, f.AttemptCount);        // (up to 7 before)
            Assert.Equal(triangles, f.FillTriangles.Length);
            Assert.InRange(f.MostTriangles, Math.Max(least, SmoothedHoleFill.LargeFill), most);     // (18,248, 38,098 and 73,762 without the early end)
        }

        // edges far shorter than those of the rim come from a coarse fill: that one swells as much, only with fewer triangles, and is judged by those of the asked length
        [Fact]
        public void ACoarseFillThatSwells_IsDeclinedOnce_AndTheFlatOneRefined()
        {
            DMesh3 m = Horn(3, true, 24);
            SmoothedHoleFill f = Fill(m);
            f.TargetEdgeLength = 0.06;
            f.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength}");
            Assert.All(f.FillVertices, v => Assert.Equal(0, m.GetVertex(v).z, 1e-9));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // the refined fill starts from the triangulation of LiepaHoleFill only: a long loop keeps its remeshed fill
        [Fact]
        public void ALongLoop_KeepsItsRemeshedFill_AlsoWithRefineAndFair()
        {
            DMesh3 m = Horn(0.01, false, 520);
            var f = new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = 0.1, ConstrainToHoleInterior = true, RefineAndFair = true };
            Assert.True(f.Apply());
            Assert.Equal(1, f.AttemptCount);
            Assert.False(f.RefinedAndFaired);
            Assert.True(f.FillVertices.Length > 0);
            Assert.True(m.IsClosed());
        }

        // the fill that also remeshes the surroundings ends as early; without another way to fill the hole the mesh is put back
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void WithTheSurroundings_ItIsDeclinedToo(bool fallBack)
        {
            DMesh3 m = Horn(2, true, N0, 2), before = Horn(2, true, N0, 2);
            SmoothedHoleFill f = Fill(m);
            f.KeepSurroundings = false;
            f.FallBackToConstrained = fallBack;
            Assert.Equal(fallBack, f.Apply());
            Assert.Equal(fallBack, f.ConstrainedFallbackUsed);
            Assert.False(f.RestoreIncomplete);
            Assert.Equal(fallBack ? 2 : 1, f.AttemptCount);
            Assert.True(f.MostTriangles < 10000, $"{f.MostTriangles}");
            if (fallBack) { Assert.Equal("", MeshRobustRepair.NotCleanReason(m)); return; }
            AssertSameMesh(before, m);
        }

        static void AssertSameMesh(DMesh3 before, DMesh3 m)
        {
            Assert.Equal(Triples(before, before.TriangleIndices()), Triples(m, m.TriangleIndices()));
            foreach (int v in before.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));
        }

        // a prism of n sides, H high, with a hole of four edges in one side, 'size' high from the top; the bottom and the top are fans
        static DMesh3 Prism(int n, double R, double H, double size)
        {
            var m = new DMesh3();
            for (int i = 0; i < 2 * n; ++i) {
                double a = 2 * Math.PI * (i % n) / n;
                m.AppendVertex(new Vector3d(R * Math.Cos(a), R * Math.Sin(a), i < n ? 0 : H));
            }
            int bottom = m.AppendVertex(Vector3d.Zero), top = m.AppendVertex(new Vector3d(0, 0, H));
            int u0 = m.AppendVertex(m.GetVertex(n) - size * Vector3d.AxisZ), u1 = m.AppendVertex(m.GetVertex(n + 1) - size * Vector3d.AxisZ);
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n, ti = n + i, tj = n + j;
                m.AppendTriangle(top, ti, tj);
                m.AppendTriangle(bottom, j, i);
                if (i == 0) { m.AppendTriangle(0, 1, u1); m.AppendTriangle(0, u1, u0); }
                else if (i == 1) { m.AppendTriangle(1, j, tj); m.AppendTriangle(1, tj, u1); m.AppendTriangle(u1, tj, n + 1); }
                else if (j == 0) { m.AppendTriangle(i, 0, u0); m.AppendTriangle(i, u0, ti); m.AppendTriangle(ti, u0, n); }
                else { m.AppendTriangle(i, j, tj); m.AppendTriangle(i, tj, ti); }
            }
            return m;
        }

        // the remeshing of the surroundings pulls a long thin prism together to needles and splits those on and on: 70,000 triangles for an area
        // of 4,800, whose fill is declined
        [Theory]
        [MemberData(nameof(Frames))]
        public void ARemeshingThatRunsAway_IsStopped(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Invariance.Transformed(Prism(29, 0.5, 40, 0.1), s), before = new DMesh3(m);
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) { TargetEdgeLength = 0.28 * s.Scale, KeepSurroundings = false, FallBackToConstrained = false };
            Assert.False(f.Apply());
            Assert.False(f.RestoreIncomplete);
            Assert.True(f.MostTriangles < 1000, $"{f.MostTriangles}");      // (5,000 left of them before)
            AssertSameMesh(before, m);
        }

        // where the fill inside the hole is declined and the surroundings would need far more triangles than the hole, they are not remeshed;
        // a hole that is a good part of the surroundings, and a caller who asks for them, get their fill tried as before
        [Theory]
        [InlineData(0.05, 5000, true, true)] [InlineData(0.05, 6500, true, false)]
        [InlineData(0.05, 5000, false, false)] [InlineData(0.4, 100, true, false)]
        public void SurroundingsOfFarMoreTriangles_AreNotRemeshed(double size, double limit, bool keep, bool declined)
        {
            // (a cube with a hole over the whole width of a side strip: area 6)
            DMesh3 m = Prism(4, Math.Sqrt(0.5), 1, size), before = new DMesh3(m);
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) {
                TargetEdgeLength = 0.05, KeepSurroundings = keep, FallBackToConstrained = false, DeclineConstrainedForTests = keep, SurroundingsTriangles = limit };
            bool ok = f.Apply();
            Assert.Equal(declined, f.MostTriangles < 100);
            if (declined) { Assert.False(ok); Assert.False(f.RestoreIncomplete); AssertSameMesh(before, m); }
        }

        // (14 million triangles, out of memory or hours before)
        [Fact]
        public void ATinyHole_EndsAtOnce()
        {
            DMesh3 m = Prism(4, Math.Sqrt(0.5), 1, 1e-3), before = new DMesh3(m);
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) { TargetEdgeLength = 1e-3, DeclineConstrainedForTests = true };
            Assert.False(f.Apply());
            Assert.Equal("", f.RestoreIncomplete ? "not put back" : "");
            AssertSameMesh(before, m);
        }

        // more than one round of smoothing: none follows on a fill that blew up
        [Fact]
        public void MoreRounds_EndToo()
        {
            DMesh3 m = Horn(2, true);
            SmoothedHoleFill f = Fill(m);
            f.SmoothSolveIterations = 3;
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.True(f.MostTriangles < 10000, $"{f.MostTriangles}");
        }

        // many triangles alone are no reason to stop: the area needs them
        [Fact]
        public void ManyTriangles_ThatTheAreaNeeds_AreMade()
        {
            DMesh3 m = Prism(4, Math.Sqrt(0.5), 1, 0.05);
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) { TargetEdgeLength = 0.02, KeepSurroundings = false, FallBackToConstrained = false };
            f.Apply();
            Assert.True(f.MostTriangles > 1000, $"{f.MostTriangles}");      // (more than 10,000 in the first remeshing; the smoothing then shrinks the part)
        }

        static SmoothedHoleFill OffsetFill(DMesh3 m, double distance, int limit, Vector3d? direction = null)
        {
            SmoothedHoleFill f = Fill(m);
            f.OffsetDistance = distance;
            f.OffsetDirection = direction ?? Vector3d.AxisZ;
            f.OffsetMaxTriangles = limit;
            f.OffsetHoleShares = 0;         // (the limit alone, without what the hole needs)
            return f;
        }

        static IEnumerable<string> Corners(DMesh3 m) => m.TriangleIndices().Select(t => m.GetTriangle(t))
            .Select(t => string.Join(" ", new[] { t.a, t.b, t.c }.Select(v => m.GetVertex(v).ToString("R")).OrderBy(x => x, StringComparer.Ordinal))).OrderBy(x => x, StringComparer.Ordinal);

        // the remeshing of a lifted fill ends where it grows beyond the limit, and the refusal says so and what to do (#4081)
        [Fact]
        public void AnOffsetFill_ThatGrowsBeyondTheLimit_IsRefusedWithTheReason()
        {
            DMesh3 m = Horn(2, false), before = Horn(2, false);
            SmoothedHoleFill f = OffsetFill(m, 0.1, 3000);
            Assert.False(f.Apply());
            Assert.Contains("beyond 3,000 triangles", f.FailureReason);
            Assert.Contains("longer TargetEdgeLength", f.FailureReason);
            Assert.InRange(f.PeakTriangles, 3001, 30000);
            Assert.Equal(Corners(before), Corners(m));
            Assert.Equal(before.VertexIndices().Select(before.GetVertex), m.VertexIndices().Select(m.GetVertex));
        }

        [Fact]
        public void AnOffsetFill_UpToTheLimit_IsTheSameAsWithoutOne()
        {
            DMesh3 m = Horn(2, false), whole = Horn(2, false);
            SmoothedHoleFill unlimited = OffsetFill(whole, 0.1, int.MaxValue);
            Assert.True(unlimited.Apply());
            SmoothedHoleFill f = OffsetFill(m, 0.1, unlimited.PeakTriangles);
            Assert.True(f.Apply());
            Assert.Equal("", f.FailureReason);
            Assert.Equal(Corners(whole), Corners(m));
        }

        // the reason is that of the last Apply()
        [Fact]
        public void TheFailureReason_IsOfTheLastApply()
        {
            DMesh3 m = Horn(2, false);
            SmoothedHoleFill f = OffsetFill(m, 0.1, 3000);
            Assert.False(f.Apply());
            f.OffsetMaxTriangles = int.MaxValue;
            Assert.True(f.Apply());
            Assert.Equal("", f.FailureReason);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheOffsetLimit_InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 b = Invariance.Transformed(Horn(2, false), s), before = Invariance.Transformed(Horn(2, false), s);
            Vector3d up = (s.Apply(Vector3d.AxisZ) - s.Apply(Vector3d.Zero)).Normalized;
            SmoothedHoleFill f = OffsetFill(b, 0.1 * s.Scale, 3000, up);
            Assert.False(f.Apply());
            Assert.Contains("beyond 3,000 triangles", f.FailureReason);
            Assert.Equal(Corners(before), Corners(b));
        }

        // the limit ends the first remeshing and the one with the surroundings, not only the later ones
        [Theory]
        [InlineData(1000, 4000)]
        [InlineData(11800, 14500)]
        public void TheLimit_EndsEachRemeshing(int limit, int most)
        {
            SmoothedHoleFill f = OffsetFill(Horn(2, false), 0.1, limit);
            Assert.False(f.Apply());
            Assert.Equal(2, f.EndedRemeshings);
            Assert.InRange(f.PeakTriangles, limit + 1, most);
        }

        // only the copy that stays inside the hole grows beyond this limit: the reason is that of the whole Apply()
        [Fact]
        public void TheFailureReason_IsAlsoThatOfTheCopyInsideTheHole()
        {
            SmoothedHoleFill f = OffsetFill(Horn(2, false), 0.1, 13000);
            Assert.False(f.Apply());
            Assert.Equal(1, f.EndedRemeshings);
            Assert.Contains("beyond 13,000 triangles", f.FailureReason);
        }

        // the surroundings are large triangles beside a short rim: their remeshing ends, and the fill inside the hole is taken
        [Fact]
        public void AnOffsetFill_ThatALaterAttemptMakes_HasNoFailureReason()
        {
            const int n = 60;
            var m = new DMesh3();
            foreach (double r in new[] { 1.0, 4.0 })
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(r * Math.Cos(2 * Math.PI * i / n), r * Math.Sin(2 * Math.PI * i / n), 0));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                m.AppendTriangle(i, n + i, n + j);
                m.AppendTriangle(i, n + j, j);
            }
            EdgeLoop rim = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.All(v => v < n));
            var f = new SmoothedHoleFill(m, rim) { OffsetDistance = 0.05, OffsetDirection = Vector3d.AxisZ, OffsetMaxTriangles = 1000, OffsetHoleShares = 0 };
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed);
            Assert.True(f.EndedRemeshings > 0);
            Assert.Equal("", f.FailureReason);
        }

        [Fact]
        public void AFailureOfAnotherKind_HasNoFailureReason()
        {
            DMesh3 m = Horn(2, false);
            SmoothedHoleFill f = OffsetFill(m, 0.1, 3000);
            Assert.False(f.Apply());
            Assert.NotEqual("", f.FailureReason);
            int gone = Assert.Single(new MeshBoundaryLoops(m)).Vertices[0];
            Assert.Equal(MeshResult.Ok, m.RemoveVertex(gone));
            Assert.False(f.Apply());
            Assert.Equal("", f.FailureReason);
        }

        // without an offset, or with a remesher set up by the caller, there is no such limit
        [Theory]
        [InlineData(0.0, false)]
        [InlineData(0.1, true)]
        public void TheLimit_IsOnlyForTheOwnRemeshingOfAnOffsetFill(double distance, bool configured)
        {
            DMesh3 m = Horn(2, false), whole = Horn(2, false);
            SmoothedHoleFill f = OffsetFill(m, distance, 100), unlimited = OffsetFill(whole, distance, int.MaxValue);
            if (configured)
                f.ConfigureRemesherF = unlimited.ConfigureRemesherF = (r, first) => { };
            Assert.Equal(unlimited.Apply(), f.Apply());
            Assert.Equal(0, f.EndedRemeshings);
            Assert.Equal(Corners(whole), Corners(m));
        }

        // the limit grows with the hole: ten times the triangles of a flat fill and of a wall of OffsetDistance on the rim, where that is more than 200,000
        [Theory]
        [InlineData(200000)]
        [InlineData(100)]
        public void TheLimit_GrowsWithWhatTheHoleNeeds(int least)
        {
            DMesh3 m = Horn(2, false);
            EdgeLoop rim = Assert.Single(new MeshBoundaryLoops(m));
            double around = rim.Edges.Sum(e => { Index2i v = m.GetEdgeV(e); return m.GetVertex(v.a).Distance(m.GetVertex(v.b)); });
            double length = around / rim.Edges.Length;
            var f = new SmoothedHoleFill(m, rim) { OffsetDistance = 0.1, OffsetDirection = Vector3d.AxisZ, TargetEdgeLength = length, OffsetMaxTriangles = least };
            f.Apply();
            double ofTheHole = 10 * (around * around / (4 * Math.PI) + around * 0.1) / (0.25 * Math.Sqrt(3) * length * length);
            Assert.Equal(Math.Max(least, ofTheHole), f.OffsetLimit, 1e-6 * f.OffsetLimit);
        }

        [Fact]
        public void ANewFiller_HasTheTwoNumbersOfTheOffsetLimit()
        {
            SmoothedHoleFill f = Fill(Horn(2, false));
            Assert.Equal(200000, f.OffsetMaxTriangles);
            Assert.Equal(10, f.OffsetHoleShares);
        }

        [Fact]
        public void TheReason_NamesTheNumberThatApplied()
        {
            SmoothedHoleFill f = OffsetFill(Horn(2, false), 0.1, 100);
            f.OffsetHoleShares = 0.5;       // (more than 100, less than the fill has)
            Assert.False(f.Apply());
            Assert.InRange(f.OffsetLimit, 101, 20000);
            Assert.Contains($"beyond {f.OffsetLimit.ToString("N0", CultureInfo.InvariantCulture)} triangles", f.FailureReason);
        }

        [Fact]
        public void AFill_ThatItsHoleNeeds_GrowsBeyondTheFixedNumber()
        {
            DMesh3 m = Horn(2, false), whole = Horn(2, false);
            SmoothedHoleFill f = OffsetFill(m, 0.1, 100), unlimited = OffsetFill(whole, 0.1, int.MaxValue);
            f.OffsetHoleShares = 1000;
            Assert.True(unlimited.Apply());
            Assert.True(f.Apply());
            Assert.Equal(Corners(whole), Corners(m));
        }

        [Fact]
        public void TheCopyThatStaysInsideTheHole_HasTheSameLimit()
        {
            DMesh3 m = Horn(2, false);
            SmoothedHoleFill f = OffsetFill(m, 0.1, 1234);
            SmoothedHoleFill c = f.constrained_copy(Assert.Single(new MeshBoundaryLoops(m)));
            Assert.Equal(1234, c.OffsetMaxTriangles);
            Assert.Equal(0, c.OffsetHoleShares);
        }

        // a fill with an offset is meant to leave the surface: the limits of the other fills do not end it
        [Fact]
        public void WithAnOffset_TheFillIsNotEndedAtTheUsualLimits()
        {
            DMesh3 m = Horn(4, false);
            SmoothedHoleFill f = Fill(m);
            f.ConstrainToHoleInterior = true;
            f.OffsetDistance = 0.1;
            f.OffsetDirection = Vector3d.AxisZ;
            f.Apply();
            Assert.True(f.MostTriangles > 10000, $"{f.MostTriangles}");
        }

        // a caller who sets up the remeshing, eg with shorter edges, gets what they ask for
        [Fact]
        public void WithOwnRemesherSettings_NothingEndsEarly()
        {
            DMesh3 m = Horn(2, true, N0, 2);
            SmoothedHoleFill f = Fill(m);
            f.KeepSurroundings = false;
            f.FallBackToConstrained = false;
            f.ConfigureRemesherF = (r, first) => { };
            f.Apply();
            Assert.True(f.MostTriangles > 10000, $"{f.MostTriangles}");
        }

        // a small one is remeshed and checked as before (no time to save); the second case passes 5,000 triangles with the third length only
        [Theory]
        [InlineData(0.5, 40, 7)] [InlineData(1, 40, 6)]
        public void AFillOfFewTriangles_IsStillTried(double steep, int n, int attempts)
        {
            DMesh3 m = Horn(steep, true, n);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(attempts, f.AttemptCount);
        }

        [Fact]
        public void TheSameInstance_Twice()
        {
            DMesh3 m = Horn(2, true);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            List<string> first = Triples(m, f.FillTriangles).ToList();
            foreach (int t in f.FillTriangles) m.RemoveTriangle(t, false, false);
            f.FillLoop = new MeshBoundaryLoops(m)[0];
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.Equal(first, Triples(m, f.FillTriangles));
        }

        // --- a large fill: a coarse one shows beforehand that it will be declined

        const int Large = 120;
        const double NoTrial = 1e300;

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.TriangleIndices().Select(t => (t, a.GetTriangle(t))), b.TriangleIndices().Select(t => (t, b.GetTriangle(t))));
            Assert.Equal(a.VertexIndices().Select(v => (v, a.GetVertex(v))), b.VertexIndices().Select(v => (v, b.GetVertex(v))));
        }

        // fine: edges clearly shorter than those of the rim (the flat fill is then refined)
        [Theory]
        [InlineData(1, 1)] [InlineData(2, 1)] [InlineData(1, 0.7)]
        public void ALargeFillThatRunsIntoTheMesh_IsNotEvenMade(double steep, double fine)
        {
            DMesh3 m = Horn(steep, true, Large), old = new DMesh3(m);
            SmoothedHoleFill f = Fill(m), g = Fill(old);
            f.TargetEdgeLength *= fine; g.TargetEdgeLength *= fine;
            f.ConstrainToHoleInterior = g.ConstrainToHoleInterior = true;
            g.TrialTriangles = NoTrial;
            Assert.True(f.Apply() && g.Apply());
            Assert.True(g.AttemptCount > 1 && g.MostTriangles > 1000, $"{g.AttemptCount} {g.MostTriangles}");
            Assert.Equal(1, f.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(f.FillTriangles.Length, g.FillTriangles.Length);
            if (fine == 1) {
                Assert.Equal(Large - 2, f.MostTriangles);
                Assert.Equal(Triples(old, old.TriangleIndices()), Triples(m, m.TriangleIndices()));
            }
        }

        // a large fill that is in nobody's way: the trial leaves no trace, not even in the ids
        [Theory]
        [InlineData(0.7, false)] [InlineData(0.3, false)] [InlineData(0.01, true)] [InlineData(0.01, false)]
        public void ALargeFillThatMeetsNothing_IsTheSameWithTheTrial(double steep, bool lid)
        {
            DMesh3 m = Horn(steep, lid, Large), old = new DMesh3(m);
            SmoothedHoleFill f = Fill(m), g = Fill(old);
            g.TrialTriangles = NoTrial;
            Assert.True(f.Apply() && g.Apply());
            Assert.Equal(1, f.AttemptCount);
            Assert.True(f.FillVertices.Length > 1000);
            AssertSameBits(old, m);
        }

        // a fill that swells far and would get very many triangles is not made either, although it meets nothing (#4081)
        [Theory]
        [InlineData(1.4, 0, true)] [InlineData(1.4, 5000, true)] [InlineData(1.4, 100000, false)] [InlineData(0.7, 1000, false)]
        public void AVeryLargeFillThatSwellsFar_IsNotEvenMade(double steep, double limit, bool declined)
        {
            DMesh3 m = Horn(steep, false, Large), old = new DMesh3(m);
            SmoothedHoleFill f = Fill(m), g = Fill(old);
            if (limit > 0) f.FarSwollenTriangles = limit;
            g.TrialTriangles = NoTrial;
            Assert.True(f.Apply() && g.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            if (declined) {
                Assert.Equal(1, f.AttemptCount);
                Assert.Equal(Large - 2, f.FillTriangles.Length);
                Assert.True(g.AttemptCount > 1 || g.FillTriangles.Length > 10000);
            } else
                AssertSameBits(old, m);
        }

        // the same swelling where the fill needs fewer triangles: it costs little and is made as before (#4081)
        [Fact]
        public void ASmallFillThatSwellsFar_IsMadeAsBefore()
        {
            DMesh3 m = Horn(1.7, false, 92), old = new DMesh3(m);
            SmoothedHoleFill f = Fill(m), g = Fill(old);
            f.TrialTriangles = 100;
            g.TrialTriangles = NoTrial;
            Assert.True(f.Apply() && g.Apply());
            Assert.True(f.FillTriangles.Length > 5000);
            AssertSameBits(old, m);
        }

        // an open tray, L long and 1 wide, with 'fine' short edges around one corner of its rim
        static DMesh3 Tray(int fine, double round, double L = 20)
        {
            var P = new List<Vector2d> { new Vector2d(L, 0), new Vector2d(L, 1), new Vector2d(0, 1) };
            for (int i = 0; i <= fine; ++i) {
                double t = Math.PI + 0.5 * Math.PI * i / fine;
                P.Add(new Vector2d(round + round * Math.Cos(t), round + round * Math.Sin(t)));
            }
            var m = new DMesh3();
            for (int k = 0; k < 2; ++k)
                foreach (Vector2d q in P) m.AppendVertex(new Vector3d(q.x, q.y, -0.5 * k));
            int N = P.Count, bottom = m.AppendVertex(new Vector3d(L / 2, 0.5, -0.5));
            for (int i = 0; i < N; ++i) {
                int j = (i + 1) % N;
                m.AppendTriangle(i, N + i, N + j);
                m.AppendTriangle(i, N + j, j);
                m.AppendTriangle(bottom, N + j, N + i);
            }
            return m;
        }

        // edges of very different lengths around the hole: its remeshing makes far more triangles than it keeps, and the fill is declined in the end. The flat
        // triangulation comes next, as after the whole remeshing (#4081)
        [Theory]
        [InlineData(400, 0.3, 0, true, false)] [InlineData(400, 0.3, 100000, false, false)] [InlineData(300, 0.1, 0, false, false)]
        [InlineData(300, 0.1, 15000, true, true)]
        public void ARemeshingInsideTheHoleThatOvershootsFar_IsStopped(int fine, double round, double limit, bool stopped, bool surroundings)
        {
            DMesh3 m = Tray(fine, round);
            SmoothedHoleFill f = Fill(m);
            f.ConstrainToHoleInterior = !surroundings;
            f.TrialTriangles = NoTrial;
            if (limit > 0) f.OvershootTriangles = limit;
            Assert.True(f.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            int rim = fine + 4;
            Assert.Equal(rim - 2, f.FillTriangles.Length);
            if (stopped) Assert.InRange(f.MostTriangles, rim - 2, rim);
            else Assert.True(f.MostTriangles > 15000, $"{f.MostTriangles}");
        }

        // the coarse trial overshoots too in such a hole. It goes on to its end, as it can't tell that a fill swells into the mesh before: without that, the fill
        // of a hole with 3,960 edges at its rim made 8 million triangles
        [Fact]
        public void ATrialThatOvershoots_IsNotStopped()
        {
            SmoothedHoleFill f = Fill(Tray(100, 0.1));
            f.ConstrainToHoleInterior = true;
            f.TrialTriangles = f.OvershootTriangles = 100;
            Assert.True(f.Apply());
            Assert.True(f.TrialSize > 0);
        }

        // large sound fills make up to 3.9 times the triangles they need on the way, so less than the limit of 5 times is no reason to stop
        [Fact]
        public void ARemeshingInsideTheHoleThatOvershootsLess_GoesOn()
        {
            DMesh3 m = Tray(60, 0.1, 5);
            SmoothedHoleFill f = Fill(m);
            f.OvershootTriangles = 1000;
            f.TrialTriangles = NoTrial;
            f.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.True(f.MostTriangles > 5000, $"{f.MostTriangles}");
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void ARemeshingInsideTheHoleThatOvershootsFar_IsStoppedInEveryFrame(string name)
        {
            DMesh3 m = Invariance.Transformed(Tray(200, 0.1), Similarity.ByName(name));
            SmoothedHoleFill f = Fill(m);
            f.OvershootTriangles = 4000;
            f.TrialTriangles = NoTrial;
            f.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.InRange(f.MostTriangles, 202, 204);
        }

        // an open horn with a small box in its opening, which leaves no flat fill
        static DMesh3 HornWithBox(double steep, int N)
        {
            DMesh3 m = Horn(steep, false, N);
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.3, 0.1, 0), 0.02 * Vector3d.One) }.Generate().MakeDMesh());
            return m;
        }

        // the trial shows that the fill swells into the mesh, and there is no flat one either. Then no other very large fill inside the hole that swells as far is
        // remeshed (117,648 triangles before, #4081). With the surroundings remeshed the last attempt has a fold. With it mended (#4329) the fill is sound for most
        // last digits of the coordinates, but for 3 of 40 it still crosses itself and is refused, eg with the cosines of Windows: both are right
        [Theory]
        [InlineData(false, 10000, 5, 12000)] [InlineData(true, 10000, 6, 28000)] [InlineData(false, 0, 5, 70000)]
        public void AfterTheTrialStruck_AndTheFlatFillWasDeclined_LittleIsTried(bool surroundings, double limit, int attempts, int most)
        {
            DMesh3 m = HornWithBox(1.4, Large);
            var before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m);
            f.ConstrainToHoleInterior = !surroundings;
            if (limit > 0) f.StruckTriangles = limit;
            bool filled = f.Apply();
            Assert.False(filled && !surroundings);
            Assert.Equal(attempts, f.AttemptCount);
            Assert.InRange(f.MostTriangles, most / 2, most);
            if (filled) Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            else AssertSameMesh(before, m);
        }

        // a horn with a very short edge at its rim, where the flat fill has a sliver, and a box that the smooth fill runs into
        static DMesh3 HornWithShortEdge(double steep, int N, double part, bool box)
        {
            DMesh3 m = Horn(steep, false, N);
            m.SetVertex(1, Vector3d.Lerp(m.GetVertex(0), m.GetVertex(1), part));
            if (box) new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.1, 0.05, 0.6), new Vector3d(0.3, 0.2, 0.05)) }.Generate().MakeDMesh());
            return m;
        }

        // a large fill that is ended early because it cuts the mesh, and a flat one with a sliver: fills with shorter edges have the same shape and are left out (#4081)
        [Fact]
        public void AfterAFillThatWasEndedEarly_AndADeclinedFlatOne_NoShorterEdgesAreTried()
        {
            DMesh3 m = HornWithShortEdge(1, 170, 3e-6, true);
            var before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m);
            f.ConstrainToHoleInterior = f.declineSlivers = true;
            Assert.False(f.Apply());
            Assert.Equal(3, f.AttemptCount);     // (the flat one, and the asked length from both triangulations)
            AssertSameMesh(before, m);
        }

        // a large fill that is declined at its end says nothing about shorter edges: here only a shorter one is sound (#4081)
        [Theory]
        [InlineData(1.0, 82, 1e-6)] [InlineData(1.1, 80, 1e-6)]
        public void AfterALargeFillThatWasDeclinedAtItsEnd_ShorterEdgesAreTried(double steep, int N, double part)
        {
            DMesh3 m = HornWithShortEdge(steep, N, part, false);
            SmoothedHoleFill f = Fill(m);
            f.ConstrainToHoleInterior = f.declineSlivers = true;
            Assert.True(f.Apply());
            Assert.True(f.FillTriangles.Length > SmoothedHoleFill.LargeFill);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // after a small one they are tried, also where the flat one came first (that small box makes the trial strike, and the lid stops every smooth fill)
        [Fact]
        public void AfterASmallFillAndTheFlatOneWereDeclined_ShorterEdgesAreTried()
        {
            DMesh3 m = Horn(1.8, true, 40);
            SmoothedHoleFill f = Fill(m);
            f.TrialTriangles = 10;
            m.SetVertex(1, Vector3d.Lerp(m.GetVertex(0), m.GetVertex(1), 3e-6));
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.1, 0.05, 0.3), new Vector3d(0.5, 0.5, 0.1)) }.Generate().MakeDMesh());
            f.ConstrainToHoleInterior = f.declineSlivers = true;
            Assert.False(f.Apply());
            Assert.Equal(7, f.AttemptCount);
        }

        // the coarse fill grows 2.3 times and meets a small box that the fine one passes. That one grows less than 5 times and is made, however many triangles it needs (#4081)
        [Fact]
        public void AfterTheTrialStruck_AFillThatSwellsLittle_IsMade()
        {
            DMesh3 m = Horn(0.25, false, 150);
            foreach (Box3d box in new[] { new Box3d(new Vector3d(0.67, 0.1, -0.01), 0.03 * Vector3d.One), new Box3d(new Vector3d(0.1, 0.1, 1.3), new Vector3d(0.02, 0.02, 0.05)) })
                new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = box }.Generate().MakeDMesh());
            SmoothedHoleFill f = Fill(m);
            f.TargetEdgeLength *= 0.8;
            f.ConstrainToHoleInterior = true;
            f.StruckTriangles = 1000;
            Assert.True(f.Apply());
            Assert.Equal(3, f.AttemptCount);     // (the flat one first, as the trial struck: a box stands in its way)
            Assert.InRange(f.FillTriangles.Length, 25000, 45000);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // a balloon of 52,000 triangles, 19 times the area of the hole, that cuts nothing: made, also after the trial struck (#4081)
        // (With shorter edges a coarse fill is made first and refined at the end: only the coarse one counts for the limit)
        [Theory]
        [InlineData(96, 0.8, 0)] [InlineData(96, 0.66, 41000)]
        public void AfterTheTrialStruck_AFarSwellingFillThatIsNotVeryLarge_IsMade(int N, double length, double limit)
        {
            DMesh3 m = Horn(1.2, false, N);
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.67, 0.1, -0.01), 0.03 * Vector3d.One) }.Generate().MakeDMesh());
            SmoothedHoleFill f = Fill(m);
            f.TargetEdgeLength *= length;
            if (limit > 0) f.StruckTriangles = limit;
            Assert.True(f.Apply());
            Assert.InRange(f.FillTriangles.Length * length * length / N / N, 2.4, 4.5);
            Assert.True(!(limit > 0) || f.FillTriangles.Length > limit);
            Assert.False(f.SurroundingsRemeshed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // without a strike of the trial a fill that swells as far is made, whatever its size
        [Fact]
        public void WithoutAStrikeOfTheTrial_AFarSwellingLargeFill_IsMade()
        {
            DMesh3 m = Horn(1.2, false, 96);
            SmoothedHoleFill f = Fill(m);
            f.TargetEdgeLength *= 0.8;
            f.TrialTriangles = NoTrial;
            f.StruckTriangles = 10000;
            Assert.True(f.Apply());
            Assert.InRange(f.FillTriangles.Length, 45000, 60000);
        }

        // the trial with the surroundings: above 50,000 triangles, and only if the one inside the hole struck
        [Theory]
        [InlineData(2.2, 180, 0, true)] [InlineData(1.4, Large, 0, false)] [InlineData(1.4, Large, 2000, true)]
        public void TheTrialWithTheSurroundings_IsMadeOnlyWhereItCanSaveMuch(double steep, int N, double limit, bool made)
        {
            DMesh3 m = HornWithBox(steep, N);
            SmoothedHoleFill f = Fill(m);
            f.StruckTriangles = 10000;
            if (limit > 0) f.StruckSurroundings = limit;
            f.Apply();
            Assert.Equal(6, f.AttemptCount);     // (the surroundings had their turn)
            Assert.Equal(made, f.SurroundingsTrialSize > 0);
        }

        // (the lid stops every smooth fill, and a very short edge of the rim the flat one)
        [Fact]
        public void TheTrialWithTheSurroundings_IsNotMadeWithoutAStrikeInsideTheHole()
        {
            DMesh3 m = Horn(1.4, true, 40);
            SmoothedHoleFill f = Fill(m);
            m.SetVertex(1, Vector3d.Lerp(m.GetVertex(0), m.GetVertex(1), 3e-6));
            f.StruckSurroundings = 100;
            f.Apply();
            Assert.Equal(8, f.AttemptCount);     // (the surroundings had their turn)
            Assert.Equal(0, f.TrialSize);
            Assert.Equal(0, f.SurroundingsTrialSize);
        }

        // where the surroundings need very many triangles, a coarse fill with them is made first: this one swells far too (37,566 triangles for nothing before)
        [Fact]
        public void AfterTheTrialStruck_LargeSurroundingsWhoseTrialStrikesToo_AreLeftAlone()
        {
            DMesh3 m = HornWithBox(2, Large);
            var before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m);
            f.StruckTriangles = 10000;
            f.StruckSurroundings = 2000;
            Assert.False(f.Apply());
            Assert.Equal(6, f.AttemptCount);
            Assert.InRange(f.MostTriangles, 1, 12000);
            AssertSameMesh(before, m);
        }

        // and this one doesn't: the fill with the surroundings is sound, although the trial inside the hole struck
        [Fact]
        public void AfterTheTrialStruck_LargeSurroundingsWhoseTrialIsFine_AreRemeshed()
        {
            DMesh3 m = HornWithBox(1, 150);
            SmoothedHoleFill f = Fill(m);
            f.StruckTriangles = 10000;
            f.StruckSurroundings = 2000;
            Assert.True(f.Apply());
            Assert.True(f.SurroundingsRemeshed);
            Assert.InRange(f.MostTriangles, 20000, 50000);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // a fill that cuts the mesh but grew little may come out well in the end: it is made (#4081)
        [Theory]
        [InlineData(0.05)] [InlineData(0.07)]
        public void ALargeFillThatGrowsLittle_IsMadeAlthoughItCuts(double steep)
        {
            DMesh3 m = Horn(steep, false, Large);
            var post = new GridBox3Generator { Box = new Box3d(new Vector3d(0.1, 0.05, 0.4), new Vector3d(0.1, 0.1, 0.35)), EdgeVertices = 2, NoSharedVertices = false };
            post.Generate();
            new MeshEditor(m).AppendMesh(post.MakeDMesh());
            DMesh3 old = new DMesh3(m);
            SmoothedHoleFill f = Fill(m), g = Fill(old);
            g.TrialTriangles = NoTrial;
            Assert.Equal(g.Apply(), f.Apply());
            Assert.True(g.AttemptCount > 1, "the first fill is sound");
            Assert.Equal(g.AttemptCount, f.AttemptCount);
            AssertSameBits(old, m);
        }

        [Fact]
        public void TheTrial_IsSmall_AndTakesTheSettings()
        {
            int size(Action<SmoothedHoleFill> set, out int made)
            {
                SmoothedHoleFill f = Fill(Horn(0.01, true, Large));
                f.ConstrainToHoleInterior = true;
                set(f);
                f.Apply();
                made = f.FillTriangles.Length;
                return f.TrialSize;
            }
            int usual = size(f => { }, out int fine);
            Assert.True(usual > 100 && 5 * usual < fine, $"{usual} {fine}");
            Assert.NotEqual(usual, size(f => f.SmoothAlpha = 0.1, out _));
            Assert.NotEqual(usual, size(f => f.InitialRemeshPasses = 2, out _));
            Assert.Equal(0, size(f => f.TrialTriangles = NoTrial, out _));
        }

        // the bare triangulation is not possible either (a needle stands through the hole): the others are still tried, and the answer is the same
        [Fact]
        public void WhereTheFlatFillIsNotSoundEither_TheOthersFollow()
        {
            DMesh3 m = Horn(1, true, Large);
            var needle = new GridBox3Generator { Box = new Box3d(new Vector3d(0.1, 0.05, 0), new Vector3d(0.05, 0.05, 0.3)), EdgeVertices = 2, NoSharedVertices = false };
            needle.Generate();
            new MeshEditor(m).AppendMesh(needle.MakeDMesh());
            DMesh3 old = new DMesh3(m), before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m), g = Fill(old);
            f.ConstrainToHoleInterior = g.ConstrainToHoleInterior = true;
            g.TrialTriangles = NoTrial;
            Assert.Equal(g.Apply(), f.Apply());
            Assert.Equal(g.AttemptCount, f.AttemptCount);
            Assert.True(f.AttemptCount > 1);
            Assert.Equal(Triples(old, old.TriangleIndices()), Triples(m, m.TriangleIndices()));
        }

        // where the caller changes what the trial stands on, there is none
        [Theory]
        [InlineData("no smoothing")] [InlineData("own remesher")] [InlineData("no remeshing before")] [InlineData("no remeshing after")] [InlineData("surroundings remeshed")]
        [InlineData("no triangulation")] [InlineData("no steps")]
        public void WithoutTheSmoothing_OrWithOwnSettings_ThereIsNoTrial(string what)
        {
            DMesh3 m = Horn(1, true, Large), old = new DMesh3(m);
            SmoothedHoleFill f = Fill(m), g = Fill(old);
            foreach (SmoothedHoleFill x in new[] { f, g })
                switch (what) {
                    case "no smoothing": x.EnableLaplacianSmooth = false; break;
                    case "own remesher": x.ConfigureRemesherF = (r, first) => { }; break;
                    case "no remeshing before": x.RemeshBeforeSmooth = false; break;
                    case "no remeshing after": x.RemeshAfterSmooth = false; break;
                    case "surroundings remeshed": x.KeepSurroundings = x.FallBackToConstrained = false; x.VolumeGuard = 0; break;
                    case "no triangulation": x.startFromLiepa = false; break;
                    case "no steps": x.SmoothSolveIterations = 0; break;
                }
            g.TrialTriangles = NoTrial;
            Assert.Equal(g.Apply(), f.Apply());
            Assert.Equal(g.AttemptCount, f.AttemptCount);
            AssertSameBits(old, m);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheTrial_InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Horn(1, true, Large), b = Invariance.Transformed(a, s);
            SmoothedHoleFill fa = Fill(a), fb = Fill(b);
            Assert.True(fa.Apply() && fb.Apply());
            Assert.Equal(1, fa.AttemptCount);
            Assert.Equal(1, fb.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
            if (s.IsExact) {
                Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
                foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
            }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void EveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Horn(2, true), b = Invariance.Transformed(a, s);
            SmoothedHoleFill fa = Fill(a), fb = Fill(b);
            Assert.True(fa.Apply());
            Assert.True(fb.Apply());
            Assert.Equal(2, fb.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
            if (s.IsExact) {
                Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
                foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
            }
        }
    }
}
