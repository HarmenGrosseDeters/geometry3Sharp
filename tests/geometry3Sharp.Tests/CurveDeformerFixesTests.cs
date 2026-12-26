using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Deformers of DCurve3 (#3930, wave R10): closed curves, edge lengths of a sculpt step, small steps, the dimensions of a solve. </summary>
    public class CurveDeformerFixesTests
    {
        static Vector3d V(double x, double y, double z = 0) => new Vector3d(x, y, z);

        static DCurve3 Curve(bool closed, params Vector3d[] v) => new DCurve3(v.ToList(), closed);

        static DCurve3 LineX(int n, bool closed) => Curve(closed, Enumerable.Range(0, n).Select(i => V(i, 0)).ToArray());

        static Vector3d[] Wavy(Random rnd, int n) => Enumerable.Range(0, n).Select(i => V(5 * Math.Cos(6.28 * i / n) + rnd.NextDouble(), 5 * Math.Sin(6.28 * i / n) + rnd.NextDouble(), rnd.NextDouble())).ToArray();

        // ---- ArcLengthSoftTranslation --------------------------------------------------------------------------------------

        // arc length from vertex a to b, the shorter way on a closed curve
        static double ArcDistance(Vector3d[] v, bool closed, int a, int b)
        {
            double between = 0, all = closed ? v[0].Distance(v[v.Length - 1]) : 0;
            for (int i = 0; i + 1 < v.Length; ++i) {
                double d = v[i].Distance(v[i + 1]);
                all += d;
                if (i >= Math.Min(a, b) && i < Math.Max(a, b)) between += d;
            }
            return closed ? Math.Min(between, all - between) : between;
        }

        /// <summary>
        /// "arclength in either direction along curve, from handle, over which deformation falls off": each vertex moves by the weight of its
        /// arc length, on closed curves across the first vertex too, once also where the two directions meet.
        /// </summary>
        [Fact]
        public void SoftTranslation_WeightsAreThoseOfTheArcLength()
        {
            var rnd = new Random(1);
            for (int k = 0; k < 2000; ++k) {
                int n = 1 + rnd.Next(9), handle = rnd.Next(n);
                bool closed = k % 2 == 0;
                Vector3d[] v = Wavy(rnd, n);
                double radius = 40 * rnd.NextDouble();
                DCurve3 c = Curve(closed, v);
                var d = new ArcLengthSoftTranslation() { Curve = c, Handle = v[handle], ArcRadius = radius };
                d.BeginDeformation();
                Assert.Equal(d.roi_index.Length, d.roi_index.Distinct().Count());
                Assert.Equal(handle, d.roi_index[0]);
                d.UpdateDeformation(v[handle] + V(0, 0, 1));
                for (int i = 0; i < n; ++i) {
                    double weight = MathUtil.WyvillFalloff01(MathUtil.Clamp(ArcDistance(v, closed, handle, i) / radius, 0.0, 1.0));
                    Assert.True(Math.Abs(c[i].z - v[i].z - weight) < 1e-12, $"case {k}, {n} vertices, handle {handle}: vertex {i} moved by {c[i].z - v[i].z}, weight {weight}");
                }
            }
        }

        /// <summary> A smaller radius on the same object leaves no old vertices behind. </summary>
        [Fact]
        public void SoftTranslation_UsedTwice_IsLikeANewOne()
        {
            var open = new ArcLengthSoftTranslation() { Curve = LineX(3, false), Handle = V(0, 0), ArcRadius = 1, WeightFunc = (a, r) => 1.0 };
            open.BeginDeformation();
            Assert.Equal(new[] { 0 }, open.roi_index);           // (a vertex at the radius is outside)

            DCurve3 c = LineX(8, true);
            var d = new ArcLengthSoftTranslation() { Curve = c, Handle = V(0, 0), ArcRadius = 100 };
            d.BeginDeformation();
            Assert.Equal(8, d.roi_index.Length);
            d.ArcRadius = 1.5;
            d.BeginDeformation();
            Assert.Equal(new[] { 0, 1 }, d.roi_index);          // (the closing edge has length 7)
            Assert.Equal(2, d.start_positions.Length);
        }

        // ---- InPlaceIterativeCurveSmooth -----------------------------------------------------------------------------------

        /// <summary> An even straight curve is smooth: its vertices stay, also at map coordinates, for every Alpha. </summary>
        [Theory]
        [InlineData(0.1f)]
        [InlineData(0.35f)]
        [InlineData(0.7f)]
        public void Smooth_StraightCurve_Stays(float alpha)
        {
            DCurve3 c = Curve(false, Enumerable.Range(0, 11).Select(i => V(1e7 + i, -5e6)).ToArray());
            new InPlaceIterativeCurveSmooth(c, alpha).UpdateDeformation(5);
            for (int i = 0; i < 11; ++i)
                Assert.True(c[i].Distance(V(1e7 + i, -5e6)) < 1e-7, c[i] + "");
            // a closed curve of equal points
            c = Curve(true, V(1e7, 1e7), V(1e7, 1e7), V(1e7, 1e7));
            new InPlaceIterativeCurveSmooth(c, alpha).UpdateDeformation(5);
            Assert.All(c.Vertices, v => Assert.True(v.Distance(V(1e7, 1e7)) < 1e-7));
        }

        // ---- SculptCurveMove, SculptCurveSmooth ------------------------------------------------------------------------------

        /// <summary> "returns max edge length of moved vertices, after deformation": over random curves, both tools, one object for all steps. </summary>
        [Fact]
        public void Sculpt_EdgeLengths_AreThoseAfterTheStep()
        {
            var rnd = new Random(2);
            int changed = 0, unchanged = 0;
            for (int k = 0; k < 500; ++k) {
                int n = 1 + rnd.Next(9);
                bool closed = k % 2 == 0;
                DCurve3 c = Curve(closed, Wavy(rnd, n));
                StandardSculptCurveDeformation m = (k % 4 < 2) ? (StandardSculptCurveDeformation)new SculptCurveMove() : new SculptCurveSmooth();
                if (k % 8 == 0) { m.SmoothAlpha = 0.5; m.SmoothIterations = 2; }
                m.Curve = c;
                m.Radius = 1 + 5 * rnd.NextDouble();
                m.BeginDeformation(new Frame3f(c[rnd.Next(n)]));
                for (int step = 0; step < 4; ++step) {
                    Vector3d[] before = c.Vertices.ToArray();
                    var info = m.UpdateDeformation(new Frame3f(V(12 * rnd.NextDouble() - 6, 12 * rnd.NextDouble() - 6, rnd.NextDouble())));
                    double min = double.MaxValue, max = 0;
                    for (int i = 0; i < (closed && n > 1 ? n : n - 1); ++i) {
                        int j = (i + 1) % n;
                        if (m.ModifiedV[i] || m.ModifiedV[j]) {
                            min = Math.Min(min, c[i].DistanceSquared(c[j]));
                            max = Math.Max(max, c[i].DistanceSquared(c[j]));
                        }
                    }
                    Assert.Equal(min, info.minEdgeLenSqr);
                    Assert.Equal(max, info.maxEdgeLenSqr);
                    if (info.bNoChange) {
                        unchanged++;
                        Assert.Equal(before, c.Vertices.ToArray());
                    } else
                        changed++;
                }
            }
            Assert.True(changed > 500 && unchanged > 200, changed + " " + unchanged);
        }

        /// <summary> The whole line moves up: its edges keep the length 1. One corner of a triangle moves: both its edges count. </summary>
        [Fact]
        public void SculptMove_EdgeLengths()
        {
            var m = new SculptCurveMove() { Curve = LineX(3, false), Radius = 10, WeightFunc = (d, r) => 1.0 };
            m.BeginDeformation(new Frame3f(V(1, 0)));
            var info = m.UpdateDeformation(new Frame3f(V(1, 5)));
            Assert.False(info.bNoChange);
            Assert.Equal(1.0, info.maxEdgeLenSqr, 9);
            Assert.Equal(1.0, info.minEdgeLenSqr, 9);

            m = new SculptCurveMove() { Curve = Curve(true, V(0, 0), V(1, 0), V(0, 1)), Radius = 0.5 };
            m.BeginDeformation(new Frame3f(Vector3d.Zero));
            info = m.UpdateDeformation(new Frame3f(V(0, -3)));
            Assert.Equal(16.0, info.maxEdgeLenSqr, 9);
            Assert.Equal(10.0, info.minEdgeLenSqr, 9);
        }

        [Fact]
        public void SculptMove_NoVertexInTheBrush_IsNoChange()
        {
            var m = new SculptCurveMove() { Curve = LineX(3, false), Radius = 0.5 };
            m.BeginDeformation(new Frame3f(V(0, 100)));
            var info = m.UpdateDeformation(new Frame3f(V(0, 0)));
            Assert.True(info.bNoChange);
            Assert.Equal(0.0, info.maxEdgeLenSqr);
            Assert.Equal(double.MaxValue, info.minEdgeLenSqr);
            // the brush has moved all the same, and takes vertex 0 along from here
            Assert.False(m.UpdateDeformation(new Frame3f(V(0, 1))).bNoChange);
            Assert.Equal(1.0, m.Curve[0].y, 6);
        }

        /// <summary> "if we did not move brush far enough, don't do anything": the way of small steps adds up, their turns alone do nothing. </summary>
        [Fact]
        public void SculptMove_SmallSteps_AddUp()
        {
            var m = new SculptCurveMove() { Curve = LineX(3, false), Radius = 0.5 };
            m.BeginDeformation(new Frame3f(Vector3d.Zero));
            int still = 0;
            for (int k = 1; k <= 1000; ++k)
                still += m.UpdateDeformation(new Frame3f(V(0, k * 0.00005))).bNoChange ? 1 : 0;
            Assert.InRange(m.Curve[0].y, 0.045, 0.0501);
            Assert.InRange(still, 400, 700);

            m = new SculptCurveMove() { Curve = LineX(3, false), Radius = 10, WeightFunc = (d, r) => 1.0 };
            m.BeginDeformation(new Frame3f(Vector3d.Zero));
            var turned = new Quaternionf(Vector3f.AxisZ, 90);
            Assert.True(m.UpdateDeformation(new Frame3f(Vector3f.Zero, turned)).bNoChange);
            m.UpdateDeformation(new Frame3f(new Vector3f(0, 1, 0), turned));
            for (int i = 0; i < 3; ++i)
                Assert.True(m.Curve[i].Distance(V(i, 1)) < 1e-6, m.Curve[i] + "");
        }

        class Turntable : SculptCurveMove
        {
            public int Calls;
            public override DeformInfo Apply(Frame3f vNextPos) { Calls++; return base.Apply(vNextPos); }
        }

        /// <summary> A subclass sees every step in its Apply, small ones too. </summary>
        [Fact]
        public void SculptMove_SmallStep_CallsApply()
        {
            var m = new Turntable() { Curve = LineX(3, false) };
            m.BeginDeformation(new Frame3f(Vector3d.Zero));
            m.UpdateDeformation(new Frame3f(V(0, 0.00005)));
            m.UpdateDeformation(new Frame3f(V(0, 1)));
            Assert.Equal(2, m.Calls);
        }

        // ---- LaplacianCurveDeformer ------------------------------------------------------------------------------------------

        /// <summary> "Solve in each dimension can be disabled using .SolveX/Y/Z", in both solvers. </summary>
        [Fact]
        public void Laplacian_DisabledDimensions_Stay()
        {
            for (int mask = 0; mask < 8; ++mask) {
                bool[] on = { (mask & 1) != 0, (mask & 2) != 0, (mask & 4) != 0 };
                Vector3d[] v = Wavy(new Random(mask), 7);
                var results = new List<Vector3d[]>();
                for (int solver = 0; solver < 2; ++solver) {
                    var d = new LaplacianCurveDeformer(Curve(true, v)) { SolveX = on[0], SolveY = on[1], SolveZ = on[2] };
                    d.SetConstraint(0, v[0] + V(7, 8, 9), 1);
                    d.SetConstraint(3, v[3] + V(7, 8, 9), 1);
                    var r = new Vector3d[7];
                    Assert.True(solver == 0 ? d.SolveMultipleCG(r) : d.SolveMultipleRHS(r));
                    for (int i = 0; i < 7; ++i)
                        for (int j = 0; j < 3; ++j)
                            Assert.True(Math.Abs(r[i][j] - v[i][j] - (on[j] ? 7 + j : 0)) < 1e-6, $"mask {mask} solver {solver}: {v[i]} {r[i]}");
                    results.Add(r);
                }
            }
        }

        /// <summary> A curve with one constraint moves as a whole, however few vertices it has. </summary>
        [Fact]
        public void Laplacian_FewVertices_Translate()
        {
            foreach (bool closed in new[] { true, false }) {
                for (int n = 1; n < 5; ++n) {
                    DCurve3 c = LineX(n, closed);
                    var d = new LaplacianCurveDeformer(c);
                    d.SetConstraint(n - 1, V(n - 1, 2, 1), 1);
                    Assert.True(d.SolveAndUpdateCurve());
                    for (int i = 0; i < n; ++i)
                        Assert.True(c[i].Distance(V(i, 2, 1)) < 1e-6, $"{n} {closed}: {c[i]}");
                    // without a constraint nothing moves
                    c = LineX(n, closed);
                    Assert.True(new LaplacianCurveDeformer(c).SolveAndUpdateCurve());
                    Assert.Equal(LineX(n, closed).Vertices.ToArray(), c.Vertices.ToArray());
                }
            }
            // the constraint that sets the whole position does so for a disabled coordinate too
            var f = new LaplacianCurveDeformer(LineX(3, false)) { SolveZ = false };
            f.SetConstraint(0, V(0, 1, 9), 10, true);
            var r = new Vector3d[3];
            Assert.True(f.SolveMultipleRHS(r));
            Assert.Equal(V(0, 1, 9), r[0]);
            Assert.Equal(0.0, r[1].z);
            Assert.Equal(new Index2i(-1, -1), LineX(1, true).Neighbours(0));
            Assert.Equal(new Index2i(-1, -1), LineX(1, false).Neighbours(0));
            Assert.Equal(new Index2i(1, 1), LineX(2, true).Neighbours(0));
        }

        /// <summary> UseSoftConstraintNormalEquations counts at Initialize: changed later, the solve is still one of the two forms, not a mix. </summary>
        [Fact]
        public void Laplacian_NormalEquations_CountAtInitialize()
        {
            foreach (bool normal in new[] { true, false }) {
                var r = new Vector3d[2];
                var d = new LaplacianCurveDeformer(LineX(2, false)) { UseSoftConstraintNormalEquations = normal };
                Assert.True(d.Solve(r));
                d.UseSoftConstraintNormalEquations = !normal;
                d.SetConstraint(0, V(0, 0), 3);
                d.SetConstraint(1, V(3, 0), 3);
                // (M + W) x = M p + W t with p = (0,1), t = (0,3), and M = L, W = 3 or M = L L = 2 L, W = 9
                double w = normal ? 9 : 3, l = normal ? 2 : 1, x = l * 2 / (w + 2 * l);
                for (int k = 0; k < 2; ++k) {
                    Assert.True(d.Solve(r));
                    Assert.Equal(x, r[0].x, 6);
                    Assert.Equal(3 - x, r[1].x, 6);
                    d.UseSoftConstraintNormalEquations = normal;
                    d.Initialize();
                }
            }
        }

        /// <summary> The same for LaplacianMeshDeformer: changed after a solve, the switch does not change the result. </summary>
        [Fact]
        public void LaplacianMesh_NormalEquations_CountAtInitialize()
        {
            foreach (bool normal in new[] { true, false }) {
                var results = new List<Vector3d[]>();
                foreach (bool change in new[] { false, true }) {
                    var mesh = new DMesh3();
                    foreach (Vector3d v in new[] { V(0, 0), V(1, 0), V(1, 1), V(0, 1) })
                        mesh.AppendVertex(v);
                    mesh.AppendTriangle(0, 1, 2);
                    mesh.AppendTriangle(0, 2, 3);
                    var d = new LaplacianMeshDeformer(mesh) { UseSoftConstraintNormalEquations = normal };
                    var r = new Vector3d[4];
                    d.SetConstraint(0, V(0, 0), 3);
                    Assert.True(d.Solve(r));
                    d.UseSoftConstraintNormalEquations = normal ^ change;
                    d.SetConstraint(2, V(3, 1, 2), 3);
                    Assert.True(d.Solve(r));
                    results.Add(r);
                }
                Assert.Equal(results[0], results[1]);
                Assert.InRange(results[0][2].z, 0.5, 1.99);
            }
        }

        // ---- similarities ------------------------------------------------------------------------------------------------------

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Deformers_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            Vector3d[] v = Wavy(new Random(5), 12);
            foreach (bool closed in new[] { true, false }) {
                Vector3d[] run(Similarity f, int tool)
                {
                    DCurve3 c = Curve(closed, v.Select(f.Apply).ToArray());
                    if (tool == 0) {
                        var d = new ArcLengthSoftTranslation() { Curve = c, Handle = f.Apply(v[0]), ArcRadius = 9 * f.Scale };
                        d.BeginDeformation();
                        d.UpdateDeformation(f.Apply(v[0] + V(1, 2, 3)));
                    } else if (tool == 1) {
                        new InPlaceIterativeCurveSmooth(c, 0.35f).UpdateDeformation(4);
                    } else {
                        var d = new SculptCurveMove() { Curve = c, Radius = 4 * f.Scale, SmoothAlpha = 0.3, SmoothIterations = 2 };
                        d.BeginDeformation(new Frame3f(f.Apply(V(5, 0.5, 0.25))));
                        var info = d.UpdateDeformation(new Frame3f(f.Apply(V(6, 2.5, 0.25))));
                        return c.Vertices.Append(V(info.minEdgeLenSqr, info.maxEdgeLenSqr) / f.Scale).ToArray();       // (scales like a length)
                    }
                    return c.Vertices.ToArray();
                }
                // (the brush is a Frame3f, of type float: only the exact frames for the tool 2)
                for (int tool = 0; tool < (s.IsExact ? 3 : 2); ++tool) {
                    Vector3d[] a = run(Similarity.Identity, tool), b = run(s, tool);
                    for (int i = 0; i < a.Length; ++i) {
                        if (s.IsExact) Assert.Equal(s.Apply(a[i]), b[i]);
                        else Assert.True(s.Apply(a[i]).Distance(b[i]) < 1000 * s.Scale * s.Resolution(10), $"tool {tool} vertex {i}: {b[i]}");
                    }
                }
            }
        }
    }
}
