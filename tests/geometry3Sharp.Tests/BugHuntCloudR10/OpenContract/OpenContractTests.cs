using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR10
{
    // The documentation does not settle these cases: each needs a decision (change the code, or write down that the result is meant).
    public class OpenContractTests
    {
        static Vector2d V(double x, double y) { return new Vector2d(x, y); }

        static DGraph2 Graph(double[] xy, int[] edges)
        {
            var g = new DGraph2();
            for (int i = 0; i < xy.Length; i += 2)
                g.AppendVertex(V(xy[i], xy[i + 1]));
            for (int i = 0; i < edges.Length; i += 2)
                Assert.True(g.AppendEdge(edges[i], edges[i + 1]) >= 0);
            return g;
        }

        static bool HasEdge(List<Vector2d> r, Vector2d a, Vector2d b, bool loop)
        {
            for (int i = 0; i < (loop ? r.Count : r.Count - 1); ++i) {
                if (r[i] == a && r[(i + 1) % r.Count] == b)
                    return true;
            }
            return false;
        }

        static string Text(IEnumerable<Vector2d> r) { return string.Join(" ", r.Select(p => "(" + p.x + "," + p.y + ")")); }

        static List<Vector2d> Loop(params Vector2d[] pts)
        {
            var s = new PolySimplification2(new Polygon2d(pts));
            s.Simplify();
            return s.Result;
        }

        static DCurve3 LineX(int n, bool closed)
        {
            return new DCurve3(Enumerable.Range(0, n).Select(i => new Vector3d(i, 0, 0)).ToList(), closed);
        }

        // The same promise for a thin polygon: the segment (0,0)-(3,0) has length 3.
        [Fact]
        public void PolySimplification2_LongSegmentOfAThinLoop_Stays()
        {
            List<Vector2d> r = Loop(V(0, 0), V(3, 0), V(2.75, 0.1), V(2, 0.15), V(1, 0.15), V(0.25, 0.1));
            Assert.True(HasEdge(r, V(0, 0), V(3, 0), true), Text(r));
        }

        // Simplify() computes Result from the polygon given to the constructor. A second call gives the same points, also when the first result
        // was handed on and moved.
        [Fact]
        public void PolySimplification2_SecondSimplify_GivesTheSamePoints()
        {
            var pts = new[] { V(0, 0), V(1, 0), V(0.5, 0.005) };
            var s = new PolySimplification2(new Polygon2d(pts));
            s.Simplify();
            var taken = new Polygon2d();
            taken.SetVertices(s.Result, true);
            taken.Translate(V(100, 0));
            s.Simplify();
            Assert.Equal(Text(pts), Text(s.Result));
        }

        // The ray from the origin along +x meets the graph first at (1,0), the near end of the edge (1,0)-(2,0).
        [Fact]
        public void FindRayIntersection_EdgeAlongTheRay()
        {
            DGraph2 g = Graph(new double[] { 1, 0, 2, 0, 2, 1 }, new[] { 0, 1, 1, 2 });
            int eid; double t;
            Assert.True(DGraph2Util.FindRayIntersection(Vector2d.Zero, Vector2d.AxisX, out eid, out t, g));
            Assert.Equal(1.0, t, 9);
        }

        // A ray that starts inside a closed triangle meets it. Along +x it leaves at the corner (6,0): t = 3.
        [Fact]
        public void FindRayIntersection_ThroughACorner()
        {
            DGraph2 g = Graph(new double[] { 1, 2, 6, 0, 1, -2 }, new[] { 0, 1, 1, 2, 2, 0 });
            int eid; double t;
            Assert.True(DGraph2Util.FindRayIntersection(V(3, 0), Vector2d.AxisX, out eid, out t, g));
            Assert.Equal(3.0, t, 9);
        }

        // "Remove vertices that are colinear w/ their two neighbours, within angle tolerance" (5 degrees). A line of 1741 points, a segment of
        // 100 and then a zigzag of height 0.07 in steps of 1. No vertex that turns by less than 4.9 degrees may be left.
        [Fact]
        public void DGraph2Resampler_CollapseFlatVertices_LeavesNoFlatVertex()
        {
            const int N = 1741;
            var g = new DGraph2();
            g.AppendVertex(V(0, 0));
            for (int k = 0; k < N - 1; ++k)
                g.AppendVertex(V(100 + k, (k % 2 == 1) ? 0.07 : 0.0));
            for (int k = 0; k + 1 < N; ++k)
                g.AppendEdge(k, k + 1);
            new DGraph2Resampler(g).CollapseFlatVertices();
            int flat = 0;
            foreach (int vid in g.VertexIndices()) {
                int[] nbrs = g.VtxVerticesItr(vid).ToArray();
                if (nbrs.Length != 2)
                    continue;
                Vector2d v = g.GetVertex(vid), a = v - g.GetVertex(nbrs[0]), b = g.GetVertex(nbrs[1]) - v;
                if (Math.Abs(Math.Atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y)) * 180.0 / Math.PI < 4.9)
                    flat++;
            }
            Assert.Equal(0, flat);
        }

        // The tangent of a curve by arc length has the length 1. Right angle (0,0,0), (1,0,0), (1,1,0), middle of the second side.
        [Fact]
        public void SampledArcLengthParam_Tangent_HasUnitLength()
        {
            var p = new SampledArcLengthParam(new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0) });
            Assert.Equal(1.0, p.Sample(1.5).tangent.Length, 9);
        }

        // SetKnot: "direct access to all knots". Knots 0 0 .25 1 1, degree 1, t = 0.4: B0 = 0, B1 = 0.6/0.75 = 0.8, B2 = 0.15/0.75 = 0.2.
        // A refusal is right too.
        [Fact]
        public void BSplineBasis_SetKnot_OfAUniformBasis()
        {
            var b = new BSplineBasis(3, 1, true);
            try {
                b.SetKnot(2, 0.25);
            } catch (Exception) {
                return;
            }
            int lo = 0, hi = 0;
            b.Compute(0.4, 0, ref lo, ref hi);
            Assert.Equal(1, lo);
            Assert.Equal(0.8, b.GetD0(1), 12);
            Assert.Equal(0.2, b.GetD0(2), 12);
        }

        // Apply: "if we did not move brush far enough, don't do anything". 1000 steps of 0.00005 move the brush by 0.05.
        [Fact]
        public void SculptCurveMove_ManySmallSteps()
        {
            var c = new DCurve3(Enumerable.Range(0, 3).Select(i => new Vector3d(i, 0, 0)).ToList(), false);
            var m = new SculptCurveMove() { Curve = c, Radius = 0.5 };
            m.BeginDeformation(new Frame3f(Vector3d.Zero));
            for (int k = 1; k <= 1000; ++k)
                m.UpdateDeformation(new Frame3f(new Vector3d(0, k * 0.00005, 0)));
            Assert.InRange(c[0].y, 0.04, 0.06);
        }

        // UseSoftConstraintNormalEquations = false solves (L + W) x = L p + W t. p = (0,1), t = (0,3), weights 3: x = (0.4, 2.6).
        [Fact]
        public void LaplacianCurveDeformer_NormalEquationsSwitchedOffAfterASolve()
        {
            var d = new LaplacianCurveDeformer(LineX(2, false));
            var r = new Vector3d[2];
            Assert.True(d.Solve(r));
            d.UseSoftConstraintNormalEquations = false;
            d.SetConstraint(0, new Vector3d(0, 0, 0), 3);
            d.SetConstraint(1, new Vector3d(3, 0, 0), 3);
            Assert.True(d.Solve(r));
            Assert.Equal(0.4, r[0].x, 6);
            Assert.Equal(2.6, r[1].x, 6);
        }
    }
}
