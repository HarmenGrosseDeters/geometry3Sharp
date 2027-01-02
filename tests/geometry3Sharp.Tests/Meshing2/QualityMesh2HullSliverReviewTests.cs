using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests added for the review of PR 4841: <c>Refine</c> of a peeled mesh, the isolated-point guard, the second try's
    /// cancellation and the limit of a segment that ends inside a tiny recess.
    /// </summary>
    public class QualityMesh2HullSliverReviewTests
    {
        static ConstrainedMesh2 PeeledJitteredSquare(out QualityMesh2 mesher)
        {
            mesher = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 };
            var res = mesher.Compute(QualityMesh2HullSliverTests.JitteredFlatSideInput());
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.Equal(3, res.Mesh.PeeledHullTriangleCount);
            return res.Mesh;
        }

        [Fact]
        public void Refine_OfPeeledMesh_CarriesCountAndAreaOver_AndSaysSo()
        {
            var peeled = PeeledJitteredSquare(out var mesher);
            double area = peeled.PeeledHullArea;
            Assert.True(area > 0);

            var r1 = mesher.Refine(peeled);
            Assert.Equal(Triangulation2Status.Success, r1.Status);
            Assert.Equal(3, r1.Mesh.PeeledHullTriangleCount);
            Assert.Equal(area, r1.Mesh.PeeledHullArea);
            Assert.Contains(r1.Diagnostics, d => d.IndexOf("missing from the input mesh", StringComparison.OrdinalIgnoreCase) >= 0);

            // A second call on the same object and the same mesh gives the same answer; the input mesh is not modified.
            var r2 = mesher.Refine(peeled);
            Assert.Equal(3, r2.Mesh.PeeledHullTriangleCount);
            Assert.Equal(area, r2.Mesh.PeeledHullArea);
            Assert.Equal(3, peeled.PeeledHullTriangleCount);
            Assert.Equal(area, peeled.PeeledHullArea);
            Assert.Equal(r1.Mesh.TriangleCount, r2.Mesh.TriangleCount);

            // MaxArea makes the run do real work; the report is still carried over, not doubled.
            var r3 = new QualityMesh2 { MinAngle = 20, MaxArea = 50, SteinerLimit = 4000 }.Refine(peeled);
            Assert.Equal(Triangulation2Status.Success, r3.Status);
            Assert.True(r3.Mesh.TriangleCount > peeled.TriangleCount);
            Assert.Equal(3, r3.Mesh.PeeledHullTriangleCount);
            Assert.Equal(area, r3.Mesh.PeeledHullArea);
            var r4 = r3.Mesh;
            var again = new QualityMesh2 { MinAngle = 20, MaxArea = 20, SteinerLimit = 4000 }.Refine(r4);
            Assert.Equal(3, again.Mesh.PeeledHullTriangleCount);
            Assert.Equal(area, again.Mesh.PeeledHullArea);
        }

        [Fact]
        public void Refine_OfUnpeeledMesh_ReportsNothing_AndAddsWhatItPeelsItself()
        {
            var cdt = new ConstrainedDelaunayMesh2().Compute(QualityMesh2HullSliverTests.JitteredFlatSideInput());
            Assert.Equal(Triangulation2Status.Success, cdt.Status);
            Assert.Equal(0, cdt.Mesh.PeeledHullTriangleCount);

            var mesher = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 };
            var own = mesher.Refine(cdt.Mesh);
            Assert.Equal(Triangulation2Status.Success, own.Status);
            Assert.Equal(3, own.Mesh.PeeledHullTriangleCount);
            Assert.True(own.Mesh.PeeledHullArea > 0);
            Assert.Equal(0, cdt.Mesh.PeeledHullTriangleCount);

            // An earlier report on the input (as left by a previous peeled run) is added to what this run peels.
            var marked = new ConstrainedDelaunayMesh2().Compute(QualityMesh2HullSliverTests.JitteredFlatSideInput()).Mesh;
            marked.PeeledHullTriangleCount = 5;
            marked.PeeledHullArea = 1.5;
            var sum = mesher.Refine(marked);
            Assert.Equal(Triangulation2Status.Success, sum.Status);
            Assert.Equal(5 + own.Mesh.PeeledHullTriangleCount, sum.Mesh.PeeledHullTriangleCount);
            Assert.Equal(1.5 + own.Mesh.PeeledHullArea, sum.Mesh.PeeledHullArea, 12);
            Assert.Equal(5, marked.PeeledHullTriangleCount);
            var sum2 = mesher.Refine(marked);
            Assert.Equal(sum.Mesh.PeeledHullTriangleCount, sum2.Mesh.PeeledHullTriangleCount);
            Assert.Equal(sum.Mesh.PeeledHullArea, sum2.Mesh.PeeledHullArea);
        }

        [Fact]
        public void IsolatedPointBelowStrip_IsNeverLost_WhenPeeling()
        {
            var input = QualityMesh2HullSliverTests.JitteredFlatSideInput();
            input.Points.Add(new Vector2d(50, -1e-3));
            int iso = input.Points.Count - 1;
            var res = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.True(res.Mesh.PeeledHullTriangleCount > 0, "the plant must peel");
            int vid = res.Mesh.InputToVertex[iso];
            Assert.True(res.Mesh.Triangles.Any(t => t.a == vid || t.b == vid || t.c == vid), "the isolated point is in no triangle");
        }

        [Fact]
        public void CancelInSecondTry_Throws_AndSameObjectThenGivesTheSameResult()
        {
            var input = QualityMesh2HullSliverTests.JitteredFlatSideInput();
            int calls = 0;
            CancellationTokenSource cts = null;
            long cancelAt = long.MaxValue;
            Func<double, double, double> size = (x, y) => { if (++calls >= cancelAt) cts?.Cancel(); return y < 1.0 ? 1e9 : 4.0; };
            var mesher = new QualityMesh2 { MinAngle = 20, SteinerLimit = 4000, SizeFunction = size };

            var baseline = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.Success, baseline.Status);
            Assert.True(baseline.Mesh.PeeledHullTriangleCount > 0);
            int total = calls;
            Assert.True(total > 100);

            // The first (hull domain) run makes almost all size calls; the second try is short, so also cancel a few calls before the end.
            foreach (long cancelPoint in new long[] { total / 2, total * 9 / 10, total - 4000, total - 2000, total - 1000, total - 500 }) {
                double fraction = (double)cancelPoint / total;
                calls = 0;
                cts = new CancellationTokenSource();
                cancelAt = cancelPoint;
                bool thrown = false;
                try { mesher.Compute(input, cts.Token); } catch (OperationCanceledException) { thrown = true; }
                Assert.True(thrown, "a cancel at " + cancelPoint + "/" + total + " (" + fraction.ToString("F3") + ") of the size calls must throw");
                // The second try must stop at the cancellation, not run to its end (L13): a run that ignored the token would make all calls.
                Assert.True(calls < total, "after cancelling at " + cancelPoint + " the run still made all " + total + " calls");
            }

            cancelAt = long.MaxValue;
            cts = null;
            calls = 0;
            var after = mesher.Compute(input);
            Assert.Equal(baseline.Status, after.Status);
            Assert.Equal(baseline.Mesh.TriangleCount, after.Mesh.TriangleCount);
            Assert.Equal(baseline.Mesh.PeeledHullTriangleCount, after.Mesh.PeeledHullTriangleCount);
            Assert.Equal(baseline.Mesh.PeeledHullArea, after.Mesh.PeeledHullArea);
        }

        static ConstrainedMesh2Input SegmentEndingInTinyRecessInput(bool asRing)
        {
            double d = 1.1574787586725708E-06;
            var pts = new[] { (130, 0.0), (160, 0), (160, d), (200, d), (200, 0), (230, 0), (230, 100), (130, 100), (170, 50), (175, 3.4724362760177123E-07) };
            var inp = new ConstrainedMesh2Input();
            foreach (var p in pts) inp.Points.Add(new Vector2d(p.Item1, p.Item2));
            if (asRing) inp.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4, 5, 6, 7 }));
            else for (int i = 0; i < 8; ++i) inp.Segments.Add(new Mesh2Segment(i, (i + 1) % 8));
            inp.Segments.Add(new Mesh2Segment(8, 9));
            return inp;
        }

        /// <summary>
        /// A documented limit (review of PR 4841, point 7). The segment 8-9 ends at point 9 inside a recess 1.2e-6 deep. Peeling keeps one
        /// triangle next to every input segment in the domain, and the constrained Delaunay triangulation gives segment piece 9-crossing the
        /// triangle (9, crossing, corner 3): 25 long and 8e-7 high. It stays in the domain; refining it leaves triangles with angles down
        /// to 1e-8 degrees, some of them not between two constrained edges. They are all listed in <c>BadTriangles</c> (so not silent).
        /// The same outline as a <see cref="Mesh2Ring"/> has no strip, no peeling and no bad triangle.
        /// </summary>
        [Fact]
        public void SegmentEndingInsideTinyRecess_IsAKnownLimit_ListedAsBad_AndRingHasNone()
        {
            var res = new QualityMesh2 { MinAngle = 20 }.Compute(SegmentEndingInTinyRecessInput(asRing: false));
            Assert.Equal(Triangulation2Status.Success, res.Status);
            var m = res.Mesh;
            Assert.True(m.PeeledHullTriangleCount > 0);
            var exempt = new HashSet<int>(m.InputAngleExemptedTriangles);
            Assert.Contains(m.BadTriangles, t => !exempt.Contains(t));          // the limit: unforced small angles remain, and are listed
            Assert.True(m.BadTriangles.Count > 0);
            int tip = 9;
            Assert.Contains(m.BadTriangles, t => m.Triangles[t].a == tip || m.Triangles[t].b == tip || m.Triangles[t].c == tip);

            var ring = new QualityMesh2 { MinAngle = 20 }.Compute(SegmentEndingInTinyRecessInput(asRing: true));
            Assert.Equal(Triangulation2Status.Success, ring.Status);
            Assert.Equal(0, ring.Mesh.PeeledHullTriangleCount);
            Assert.Empty(ring.Mesh.BadTriangles);
        }
    }
}
