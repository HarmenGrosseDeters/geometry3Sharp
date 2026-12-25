using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR5.OpenContract.LoftA
{
    /// <summary> Red tests for ContourLoftStack / ContourLoftStackRun. </summary>
    [Trait("BugHunt", "OpenContract")]
    public class LoftATests
    {
        // ---- helpers ----

        // the rectangle [x0, x1] x [y0, y1] at height z, counter-clockwise, k points per side
        static List<Vector3d> Rect(double x0, double x1, double y0, double y1, double z, int k = 1)
        {
            var c = new List<Vector3d>();
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x0 + (x1 - x0) * i / k, y0, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x1, y0 + (y1 - y0) * i / k, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x1 - (x1 - x0) * i / k, y1, z));
            for (int i = 0; i < k; ++i) c.Add(new Vector3d(x0, y1 - (y1 - y0) * i / k, z));
            return c;
        }

        static List<Vector3d> Disc(int n, double r, double z, double cx, double cy)
        {
            var c = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double a = 2 * Math.PI * i / n;
                c.Add(new Vector3d(cx + r * Math.Cos(a), cy + r * Math.Sin(a), z));
            }
            return c;
        }

        static IList<IList<Vector3d>> Slice(params List<Vector3d>[] contours)
        {
            var s = new List<IList<Vector3d>>();
            foreach (var c in contours) s.Add(c);
            return s;
        }

        static IList<IList<IList<Vector3d>>> Stack(params IList<IList<Vector3d>>[] slices)
        {
            var s = new List<IList<IList<Vector3d>>>();
            foreach (var sl in slices) s.Add(sl);
            return s;
        }

        static double Volume(DMesh3 m)
        {
            double vol = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tr = m.GetTriangle(t);
                vol += m.GetVertex(tr.a).Dot(m.GetVertex(tr.b).Cross(m.GetVertex(tr.c))) / 6;
            }
            return vol;
        }

        // ---- the tests ----

        [Fact]
        public void HoleWithIsland_ThatEndsUnderAContinuingContour_IsAClosedSolid()
        {
            // slab 0: the block [0,20]x[0,10] with a square moat (hole 6x6, island 2x2). Slab 1: only a boss [11,19]x[1,9], away from the
            // moat, so hole and island both end at z = 1 below the solid slope. No branching group, and the ending hole's child ends too.
            var s = Stack(
                Slice(Rect(0, 20, 0, 10, 0), Rect(2, 8, 2, 8, 0), Rect(4, 6, 4, 6, 0)),
                Slice(Rect(0, 20, 0, 10, 1), Rect(2, 8, 2, 8, 1), Rect(4, 6, 4, 6, 1)),
                Slice(Rect(11, 19, 1, 9, 2)));
            var r = new ContourLoftStack { CapEnds = true }.Compute(s);
            Assert.True(r.Status == ContourLoftStackStatus.Success, r.Status + ": " + r.Reason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            // one ball: the moat is a blind groove
            Assert.Equal(2, r.Mesh.VertexCount - r.Mesh.EdgeCount + r.Mesh.TriangleCount);
            // slab 0: 200 - 36 + 4 = 168; slab 1, planar sides, prismatoid: (200 + 4 * 14 * 9 + 64) / 6 = 128
            Assert.Equal(168.0 + 128.0, Volume(r.Mesh), 6);
        }

        // ---- open contracts ----

        [Fact]
        public void LoweredSaddle_DoesNotBypassIsAdmissible()
        {
            // no triangle is admissible: without the option the status is NoAdmissibleBand
            Func<IList<IList<IList<Vector3d>>>> stack = () => Stack(Slice(Disc(48, 4, 0, 0, 0)), Slice(Disc(24, 1.6, 1, -2.2, 0), Disc(24, 1.6, 1, 2.2, 0)));
            var off = new ContourLoftStack { IsAdmissible = t => false }.Compute(stack());
            Assert.Equal(ContourLoftStackStatus.NoAdmissibleBand, off.Status);
            var on = new ContourLoftStack { IsAdmissible = t => false, LoweredSaddle = true }.Compute(stack());
            Assert.Equal(ContourLoftStackStatus.NoAdmissibleBand, on.Status);
        }

        [Fact]
        public void CostDelegate_IndicesOfAClockwiseContour_ReferToTheGivenContour()
        {
            // one contour per slice, given clockwise (seen from above): I and J should index the contours as given, as in ContourLoft
            var c0 = Rect(0, 4, 0, 2, 0); var c1 = Rect(0, 4, 0, 2, 1);
            c0.Reverse(); c1.Reverse();
            int calls = 0, wrong = 0;
            Func<ContourLoftTriangle, double> cost = t => {
                calls++;
                Vector3d edgeStart = t.EdgeOnFirst ? c0[t.I] : c1[t.J];
                if (edgeStart != t.A) wrong++;
                return (t.B - t.A).Cross(t.C - t.A).Length;
            };
            new ContourLoft { Cost = ContourLoftCost.Custom, CustomCost = cost }.Compute(c0, c1);
            Assert.True(calls > 0);
            Assert.Equal(0, wrong);
            new ContourLoftStack { Cost = ContourLoftCost.Custom, CustomCost = cost }.Compute(Stack(Slice(c0), Slice(c1)));
            Assert.Equal(0, wrong);
        }
    }
}
