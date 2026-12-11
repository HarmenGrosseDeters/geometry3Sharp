using System;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2571: SafeRounding's repair moves the surface by up to RoundingMaxDisplacement of the diagonal, which changes the volume of a
    /// Difference far above the rounding error (1e-9 against 1e-15 on a body of volume 44); MeshRoundingRepair.VolumeChange reports it.
    /// The case: a sheared cube-sphere body cut by two consecutive 12-gon prisms on a bent path, the second starting on the face the first cut.
    /// </summary>
    public class ExactBooleanRoundingVolumeChangeTests
    {
        static double Vol(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        static DMesh3 Body(Random r)
        {
            var g = new Sphere3Generator_NormalizedCube { EdgeVertices = 6, Radius = 1 };
            g.Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)); g.Generate();
            DMesh3 m = g.MakeDMesh();
            double sx = 3 + r.Next(4), sy = 2 + r.Next(3), sz = 2 + r.Next(3), sh = (r.Next(9) - 4) / 8.0;
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(p.x * sx + sh * p.z * sz, p.y * sy, p.z * sz)); }
            return m;
        }

        /// <summary> the point i / n of the rational circle (x, y) = ((1 - t^2), 2t) / (1 + t^2) per quarter: + - * / only, the same bits on every runtime (as Shapes.Circle of the demos) </summary>
        static Vector2d Circle(double u)
        {
            double q = (u - Math.Floor(u)) * 4;
            int k = (int)Math.Floor(q);
            double t = q - k, d = 1 + t * t;
            double x = (1 - t * t) / d, y = 2 * t / d;
            switch (k & 3) {
                case 1: return new Vector2d(-y, x);
                case 2: return new Vector2d(-x, -y);
                case 3: return new Vector2d(y, -x);
                default: return new Vector2d(x, y);
            }
        }

        static DMesh3 Prism(Vector3d c0, Vector3d c1, Vector3d d0, Vector3d d1, int n, double rad)
        {
            var m = new DMesh3(); var a = new int[n]; var b = new int[n];
            Func<Vector3d, Vector3d, int, Vector3d> pt = (c, d, i) => {
                Vector3d u = d.UnitCross(Math.Abs(d.z) < 0.9 ? Vector3d.AxisZ : Vector3d.AxisX), v = d.Cross(u);
                Vector2d q = Circle((double)i / n); return c + rad * (q.x * u + q.y * v); };
            for (int i = 0; i < n; ++i) { a[i] = m.AppendVertex(pt(c0, d0, i)); b[i] = m.AppendVertex(pt(c1, d1, i)); }
            for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(a[i], a[j], b[j]); m.AppendTriangle(a[i], b[j], b[i]); }
            int ca = m.AppendVertex(c0), cb = m.AppendVertex(c1);
            for (int i = 0; i < n; ++i) { int j = (i + 1) % n; m.AppendTriangle(ca, a[j], a[i]); m.AppendTriangle(cb, b[i], b[j]); }
            if (Vol(m) < 0) m.ReverseOrientation();
            return m;
        }

        static void Scale(DMesh3 m, double s) { foreach (int v in m.VertexIndices()) m.SetVertex(v, m.GetVertex(v) * s); }

        /// <summary> the two cuts in a row; returns the Difference and Intersection of the second, with the volume of the body it cut </summary>
        static (ExactMeshBoolean d, ExactMeshBoolean i, double volA, double volFirst) Chain(bool safe, double scale = 1)
        {
            var r = new Random(35);
            DMesh3 a = Body(r);
            var cs = new Vector3d[4]; var ds = new Vector3d[4];
            cs[0] = new Vector3d(-3.5, 0.5 * (r.Next(5) - 2) / 2, 0.5 * (r.Next(5) - 2) / 2);
            ds[0] = new Vector3d(1, (r.Next(5) - 2) / 16.0, (r.Next(5) - 2) / 16.0).Normalized;
            for (int k = 1; k < 4; ++k) { ds[k] = new Vector3d(1, (r.Next(5) - 2) / 8.0, (r.Next(5) - 2) / 8.0).Normalized; cs[k] = cs[k - 1] + 2 * (ds[k - 1] + ds[k]).Normalized; }
            Scale(a, scale);
            DMesh3 b0 = Prism(cs[0], cs[1], ds[0], ds[1], 12, 0.75), b1 = Prism(cs[1], cs[2], ds[1], ds[2], 12, 0.75);
            Scale(b0, scale); Scale(b1, scale);
            var first = new ExactMeshBoolean(a, b0, Ops.Difference) { SafeRounding = safe };
            Assert.True(first.Compute());
            double volFirst = (first.Rounding == null ? 0 : first.Rounding.VolumeChange);
            DMesh3 cut = first.Result;
            var d = new ExactMeshBoolean(cut, b1, Ops.Difference) { SafeRounding = safe };
            var i = new ExactMeshBoolean(cut, b1, Ops.Intersection) { SafeRounding = safe };
            Assert.True(d.Compute()); Assert.True(i.Compute());
            return (d, i, Vol(cut), volFirst);
        }

        [Fact]
        public void Difference_VolumeDrift_IsReportedByVolumeChange()
        {
            var (d, i, volA, firstChange) = Chain(true);
            Assert.Equal(0.0, firstChange);                                  // the first cut has no coplanar contact: nothing to repair
            double drift = Vol(d.Result) - (volA - Vol(i.Result));
            Assert.True(Math.Abs(drift) > 1e-9, "the repro must show the drift of #2571: " + drift);
            Assert.True(d.Rounding.MaxDrift > 0);
            Assert.Equal(d.Rounding.VolumeAfter - d.Rounding.VolumeBefore, d.Rounding.VolumeChange);
            Assert.Equal(drift, d.Rounding.VolumeChange, 11);                 // the rounded exact result had V(A) - V(I); the change is the whole drift
            Assert.True(i.Rounding == null || i.Rounding.VolumeChange == 0);                       // the Intersection of the same inputs needed no repair
            Assert.True(Math.Abs(d.Rounding.VolumeChange) < d.Rounding.MaxDrift * MeshMeasurements.VolumeArea(d.Result, d.Result.TriangleIndices(), d.Result.GetVertex).y);   // distance times area
        }

        [Fact]
        public void WithoutSafeRounding_NoChange_AndVolumeIsAMinusIntersection()
        {
            var (d, i, volA, _) = Chain(false);
            Assert.Null(d.Rounding);
            Assert.Equal(volA - Vol(i.Result), Vol(d.Result), 11);
        }

        [Fact]
        public void VolumeChange_ScalesByTheCubeUnderPowersOfTwo()
        {
            double v = Chain(true).d.Rounding.VolumeChange;
            Assert.NotEqual(0.0, v);
            foreach (double s in new[] { 0.5, 2, 8 })
                Assert.Equal(v * s * s * s, Chain(true, s).d.Rounding.VolumeChange);   // bit for bit (2^k frames)
        }
    }
}
