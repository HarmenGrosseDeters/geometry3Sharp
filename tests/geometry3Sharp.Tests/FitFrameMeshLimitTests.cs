using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // package 17 of the class-by-class bug hunt (#3898): fitting, rotations, small mathematical functions and mesh queries at their limits, and boxes, lines and tubes
    // at map coordinates
    public class FitFrameMeshLimitTests
    {
        static readonly Vector3d Map = new Vector3d(500000.3, 5700000.3, 120);

        // ---- QuadraticFit2.FitCircle2

        [Theory]
        [InlineData(100, 100, 10)]
        [InlineData(1000, 1000, 10)]
        [InlineData(10000, 10000, 10)]              // (was r = 400)
        [InlineData(60000, 0, 30)]                  // (was r = 83518)
        [InlineData(-300, 200, 1)]
        [InlineData(0, 0, 1000)]
        [InlineData(500000, 5700000, 10)]
        public void FitCircle2_PointsOnACircle_GiveThatCircle(double cx, double cy, double r)
        {
            var center = new Vector2d(cx, cy);
            foreach (double arc in new[] { 2 * Math.PI, 2, 1 }) {
                var pts = Enumerable.Range(0, 12).Select(k => center + r * new Vector2d(Math.Cos(0.3 + arc * k / 12), Math.Sin(0.3 + arc * k / 12))).ToArray();
                double err = QuadraticFit2.FitCircle2(pts, out Circle2d c);
                double tol = 1e-10 * r + 1e-13 * center.Length * 1000;
                Assert.True(err < 1e-12 && c.Center.Distance(center) < tol && Math.Abs(c.Radius - r) < tol, $"arc {arc}: center off by {c.Center.Distance(center)}, radius {c.Radius}");
            }
        }

        [Fact]
        public void FromToConstrained_VectorsNearlyAlongTheAxis_StillGiveTheAngle()
        {
            Quaterniond q = Quaterniond.FromToConstrained(new Vector3d(1e-7, 0, 1), new Vector3d(0, 1e-7, 1), Vector3d.AxisZ);
            Assert.True((q * Vector3d.AxisX).Distance(Vector3d.AxisY) < 1e-8);
        }

        [Fact]
        public void FromToConstrained_AlongTheAxisUpToFloatRounding_IsNoRotation()
        {
            var rng = new Random(5);
            for (int run = 0; run < 2000; ++run) {
                Vector3f axis = new Vector3f(rng.Next(-9, 10), rng.Next(-9, 10), rng.Next(1, 10)), to = new Vector3f(rng.Next(-9, 10), 1, rng.Next(-9, 10));
                Vector3f unit = axis.Normalized;
                foreach (Vector3f from in new[] { axis, 2.7f * unit, new Vector3f(unit.x * 1.0000001f, unit.y, unit.z) })
                    Assert.Equal(Quaternionf.Identity, Quaternionf.FromToConstrained(from, to, unit));
            }
        }

        [Theory]
        [InlineData(1e-300)]
        [InlineData(1e-17)]
        [InlineData(1e200)]
        [InlineData(1e307)]
        public void FromToConstrained_TinyAndHugeVectors_GiveTheSameAngle(double size)
        {
            Vector3d from = new Vector3d(3, 1, 2), to = new Vector3d(-1, 4, 0.5), axis = new Vector3d(1, 2, 5);
            Quaterniond expected = Quaterniond.FromToConstrained(from, to, axis);
            foreach (Quaterniond q in new[] { Quaterniond.FromToConstrained(size * from, to, axis), Quaterniond.FromToConstrained(from, size * to, axis), Quaterniond.FromToConstrained(from, to, size * axis) })
                Assert.True(Math.Abs(q.Dot(expected)) > 1 - 1e-12);
            Assert.Equal(Quaterniond.Identity, Quaterniond.FromToConstrained(from, to, new Vector3d(double.PositiveInfinity, 0, 0)));
        }

        [Fact]
        public void FitCircle2_PointsOnALine_AreRefused()
        {
            var rng = new Random(3);
            for (int run = 0; run < 400; ++run) {
                int n = 2 + rng.Next(20), a = rng.Next(-9, 10), b = rng.Next(-9, 10);
                if (a == 0 && b == 0) a = 1;
                double scale = new[] { 1, 1e-7, 0.1, 1e5 }[run % 4];
                Vector2d at = run % 3 == 0 ? new Vector2d(500000, 5700000) : run % 3 == 1 ? new Vector2d(5700000, 500000) : new Vector2d(2, 1);
                if (run % 3 != 2) scale = 0.1;
                var pts = Enumerable.Range(0, n).Select(i => at + scale * i * new Vector2d(a, b)).ToArray();
                if (run % 5 == 0)       // (two points nearly coincide: their direction is only rounding)
                    pts = pts.Concat(new[] { new Vector2d(pts[0].x * (1 + 2.3e-16), pts[0].y) }).ToArray();
                Assert.Equal(double.MaxValue, QuadraticFit2.FitCircle2(pts, out Circle2d c));
                Assert.Equal(Vector2d.Zero, c.Center);
                Assert.Equal(0, c.Radius);
            }
        }

        [Theory]
        [InlineData(3e6)]
        [InlineData(1e3)]
        public void FitCircle2_AShallowArc_IsNoLine(double radiusByLength)
        {
            // a chord of length 1 in a slanted direction, no point of it at the first place of the list being an end
            Vector2d d = new Vector2d(0.6, 0.8), n = new Vector2d(-0.8, 0.6), center = radiusByLength * n;
            var pts = new[] { 0, -0.5, 0.3, 0.5, -0.2 }.Select(x => x * d + x * x / (radiusByLength + Math.Sqrt(radiusByLength * radiusByLength - x * x)) * n).ToArray();
            Assert.True(QuadraticFit2.FitCircle2(pts, out Circle2d c) < 1e-12);
            Assert.True(c.Center.Distance(center) < 1e-3 * radiusByLength && Math.Abs(c.Radius - radiusByLength) < 1e-3 * radiusByLength, c.Center + " " + c.Radius);
        }

        // ---- FromToConstrained

        [Fact]
        public void FromToConstrained_TurnsByTheAngle_HoweverSmall()
        {
            var rng = new Random(1);
            for (int run = 0; run < 400; ++run) {
                Vector3d axis = Direction(rng), x = axis.UnitCross(Direction(rng)), y = axis.Cross(x);
                double angle = new[] { 0, 1e-12, 1e-7, 9e-5, 1.1e-4, 0.5, 2, Math.PI - 1e-9, Math.PI - 5e-5, Math.PI }[run % 10] * (rng.Next(2) == 0 ? 1 : -1);
                double la = 0.1 + 5 * rng.NextDouble();
                Vector3d want = Math.Cos(angle) * x + Math.Sin(angle) * y;
                Vector3d from = 3 * x + rng.NextDouble() * axis, to = 0.2 * want - rng.NextDouble() * axis;
                Quaterniond q = Quaterniond.FromToConstrained(from, to, la * axis);
                Assert.Equal(1, q.Length, 12);
                Assert.True((q * x).Distance(want) < 1e-14 + 1e-13 * 10, $"{angle}: {(q * x).Distance(want)}");
                Assert.True((q * axis).Distance(axis) < 1e-12);
                Quaternionf f = Quaternionf.FromToConstrained((Vector3f)from, (Vector3f)to, (Vector3f)(la * axis));
                Assert.True(((Vector3d)(f * (Vector3f)x)).Distance(want) < 2e-6, $"{angle}: {((Vector3d)(f * (Vector3f)x)).Distance(want)}");
            }
        }

        [Fact]
        public void FromToConstrained_WithoutADirection_IsNoRotation()
        {
            foreach (Quaterniond q in new[] { Quaterniond.FromToConstrained(Vector3d.AxisZ, Vector3d.AxisX, 2 * Vector3d.AxisZ), Quaterniond.FromToConstrained(Vector3d.AxisX, Vector3d.AxisZ, Vector3d.AxisZ),
                Quaterniond.FromToConstrained(Vector3d.AxisX, Vector3d.AxisY, Vector3d.Zero), Quaternionf.FromToConstrained(Vector3f.AxisX, Vector3f.AxisY, Vector3f.Zero) })
                Assert.Equal(Quaterniond.Identity, q);
            Assert.Equal(Quaterniond.Identity, Quaterniond.FromToConstrained(Vector3d.AxisX, new Vector3d(-1, 1, 0), Vector3d.Zero));
            // along a slanted axis only rounding is left of the projection
            var rng = new Random(6);
            for (int run = 0; run < 100; ++run) {
                Vector3d axis = Direction(rng), other = Direction(rng);
                foreach (double k in new[] { -7.3, 1, 300 }) {
                    Assert.Equal(Quaterniond.Identity, Quaterniond.FromToConstrained(k * axis, other, axis));
                    Assert.Equal(Quaterniond.Identity, Quaterniond.FromToConstrained(other, k * axis, axis));
                }
            }
        }

        static Vector3d Direction(Random rng) { return new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized; }

        // ---- SingularValueDecomposition without a result

        // asserts on wall time (the wait for a getter that once did not end): runs while no other test runs
        [Collection(geometry3Sharp.Tests.WallClockCollection.Name)]
        public class WallClock
        {
            [Theory]
            [InlineData(false, 3, 3)]
            [InlineData(true, 3, 3)]
            [InlineData(true, 5, 4)]
            public void Svd_WithoutConvergence_TheMatricesEnd(bool solve, int rows, int cols)
            {
                var rng = new Random(2);
                double[] a = Enumerable.Range(0, rows * cols).Select(k => rng.NextDouble()).ToArray();
                var svd = new SingularValueDecomposition(rows, cols, 1);
                double[] u = new double[rows * rows], v = new double[cols * cols], s = new double[cols];
                if (solve) Assert.Equal(0xFFFFFFFF, svd.Solve(a));
                Assert.True(Task.Run(() => { svd.GetU(u); svd.GetV(v); svd.GetSingularValues(s); }).Wait(20000), "GetU or GetV does not end");
                Orthogonal(u, rows); Orthogonal(v, cols);

                // with more iterations the same matrix converges, and the values are sorted
                var again = new SingularValueDecomposition(rows, cols, 32);
                Assert.True(again.Solve(a) < 32);
                again.GetSingularValues(s);
                for (int k = 1; k < cols; ++k) Assert.True(s[k - 1] >= s[k]);
            }
        }

        [Fact]
        public void Svd_WithoutConvergence_AfterOneThatConverged_IsAsAFreshOne()
        {
            var svd = new SingularValueDecomposition(3, 3, 1);
            Assert.Equal(0u, svd.Solve(new double[] { 1, 0, 0, 0, 3, 0, 0, 0, 2 }));            // (converges at once, order 1, 2, 0)
            var sorted = new double[3];
            svd.GetSingularValues(sorted);
            Assert.Equal(new double[] { 3, 2, 1 }, sorted);
            double[] a = { 1, 2, 3, 4, 5, 7, 7, 8, 1 };
            var fresh = new SingularValueDecomposition(3, 3, 1);
            Assert.Equal(0xFFFFFFFF, svd.Solve(a)); Assert.Equal(0xFFFFFFFF, fresh.Solve(a));
            foreach (Action<SingularValueDecomposition, double[]> get in new Action<SingularValueDecomposition, double[]>[] { (d, x) => d.GetU(x), (d, x) => d.GetV(x), (d, x) => d.GetSingularValues(x) }) {
                double[] x = new double[9], y = new double[9];
                get(svd, x); get(fresh, y);
                Assert.Equal(y, x);
            }
        }

        static void Orthogonal(double[] m, int n)
        {
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j)
                    Assert.Equal(i == j ? 1 : 0, Enumerable.Range(0, n).Sum(k => m[i * n + k] * m[j * n + k]), 12);
        }

        // ---- MathUtil

        [Fact]
        public void SmoothRise0To1_IsZeroLeftOfThePole_AndRises()
        {
            foreach (float speed in new[] { 0.5f, 1, 2, 3 })
                foreach (float yshift in new[] { 0, 0.25f }) {
                    foreach (float x in new[] { -1000, 0, 3.5f, 4 }) Assert.Equal(0, MathUtil.SmoothRise0To1(x, yshift, 5, speed));
                    Assert.Equal(yshift, MathUtil.SmoothRise0To1(5, yshift, 5, speed), 5);
                    float last = 0;
                    for (float x = 4; x < 100; x += 0.25f) {
                        float y = MathUtil.SmoothRise0To1(x, yshift, 5, speed);
                        Assert.True(y >= last && y <= 1);
                        last = y;
                    }
                    Assert.True(last > 0.89f);
                }
        }

        [Fact]
        public void LinearRampT_WithoutARamp_IsAStep()
        {
            foreach (float x in new[] { 1f, 1.5f }) {
                Assert.Equal(1, MathUtil.LinearRampT(1, 1, x));
                Assert.Equal(-1, MathUtil.LinearRampT(1, 1, -x));
            }
            Assert.Equal(0, MathUtil.LinearRampT(1, 1, 0.99f));
            Assert.Equal(1, MathUtil.LinearRampT(3, 1, 3));
            Assert.Equal(-0.5f, MathUtil.LinearRampT(3, 1, -2));
        }

        [Fact]
        public void SolveQuadratic_OfAConstant_HasNoRoot_UnlessItIsZero()
        {
            Assert.False(MathUtil.SolveQuadratic(0, 0, 5, out _, out _));
            Assert.False(MathUtil.SolveQuadratic(0, 0, -1e-300, out _, out _));
            Assert.True(MathUtil.SolveQuadratic(0, 0, 0, out double lo, out double hi));
            Assert.Equal(0, lo); Assert.Equal(0, hi);
        }

        // ---- PrimitiveFit3.SurfaceNormal

        [Theory]
        [InlineData(PrimitiveFit3.Primitives.Cylinder)]
        [InlineData(PrimitiveFit3.Primitives.Cone)]
        [InlineData(PrimitiveFit3.Primitives.Sphere)]
        public void SurfaceNormal_OnTheAxis_IsANormalOfTheSurface(PrimitiveFit3.Primitives kind)
        {
            Vector3d axis = new Vector3d(1, 2, -3).Normalized, x = axis.UnitCross(Vector3d.AxisX), y = axis.Cross(x), at = new Vector3d(4, -5, 6);
            var rng = new Random(4);
            var pts = new List<Vector3d>(); var normals = new List<Vector3d>();
            for (int k = 0; k < 300; ++k) {
                double h = 1 + 3 * rng.NextDouble(), a = 7 * rng.NextDouble();
                Vector3d ring = Math.Cos(a) * x + Math.Sin(a) * y, any = Direction(rng);
                pts.Add(at + (kind == PrimitiveFit3.Primitives.Sphere ? 2 * any : h * axis + (kind == PrimitiveFit3.Primitives.Cone ? 0.5 * h : 2) * ring));
                normals.Add(kind == PrimitiveFit3.Primitives.Sphere ? any : kind == PrimitiveFit3.Primitives.Cone ? (ring - 0.5 * axis).Normalized : ring);
            }
            var fit = new PrimitiveFit3(pts, normals) { Primitive = kind };
            Assert.True(fit.Compute());
            if (kind == PrimitiveFit3.Primitives.Sphere) {
                Assert.Equal(1, fit.SurfaceNormal(fit.SphereCenter).Length, 12);
                Assert.True(fit.SurfaceNormal(fit.SphereCenter + Vector3d.AxisX).Distance(Vector3d.AxisX) < 1e-9);
                return;
            }
            bool cone = kind == PrimitiveFit3.Primitives.Cone;
            Vector3d from = cone ? fit.Cone.Apex : fit.Cylinder.Axis.Origin, along = cone ? fit.Cone.Axis : fit.Cylinder.Axis.Direction;
            for (int k = 0; k <= 200; ++k) {
                double h = 0.1 * k * k;
                Vector3d n = fit.SurfaceNormal(from + h * along);
                Assert.Equal(1, n.Length, 12);
                if (cone == false || h > 0)
                    Assert.True(Math.Abs(n.Dot(along) - (cone ? -1 / Math.Sqrt(5) : 0)) < 1e-6, h + ": " + n.Dot(along));        // (half angle atan 0.5)
                if (cone)
                    Assert.True(fit.SurfaceNormal(from - h * along).Distance(-along) < 1e-12);          // (the apex is nearest)
            }
            // beside the axis: away from it
            Assert.True(fit.SurfaceNormal(from + 2 * along + 1e-6 * x).Dot(x) > 0.85);
        }

        // ---- maps and ids

        [Fact]
        public void MapEdgeToBaseMesh_OfAnEdgeAtANewVertex_IsInvalid()
        {
            DMesh3 mesh = Grid(4, 4);
            var sub = new DSubmesh3(mesh, new[] { 0, 1, 2, 3, 4, 5 });
            int added = sub.SubMesh.AppendVertex(new Vector3d(9, 9, 9));
            int edge = sub.SubMesh.BoundaryEdgeIndices().First(), t = sub.SubMesh.GetEdgeT(edge).a;
            Index2i along = sub.SubMesh.GetOrientedBoundaryEdgeV(edge);
            Assert.True(sub.SubMesh.AppendTriangle(along.b, along.a, added) >= 0);
            foreach (int e in sub.SubMesh.EdgeIndices()) {
                Index2i v = sub.SubMesh.GetEdgeV(e);
                int mapped = sub.MapEdgeToBaseMesh(e);
                if (v.a == added || v.b == added) Assert.Equal(DMesh3.InvalidID, mapped);
                else Assert.Equal(mesh.FindEdge(sub.MapVertexToBaseMesh(v.a), sub.MapVertexToBaseMesh(v.b)), mapped);
            }
        }

        [Fact]
        public void IsVertex_IsQuad_IsTriangle_OfIdsOutside()
        {
            var quads = new SimpleQuadMesh();
            var tris = new SimpleMesh();
            for (int k = 0; k < 4; ++k) { quads.AppendVertex(k % 2, k / 2, 0); tris.AppendVertex(k % 2, k / 2, 0); }
            quads.AppendQuad(0, 1, 3, 2); tris.AppendTriangle(0, 1, 2);
            foreach (int id in new[] { -1, int.MinValue, int.MaxValue, 1431655766, 1073741825 }) {
                Assert.False(quads.IsVertex(id)); Assert.False(quads.IsQuad(id));
                Assert.False(tris.IsVertex(id)); Assert.False(tris.IsTriangle(id));
            }
            Assert.True(quads.IsQuad(0) && quads.IsVertex(3) && tris.IsVertex(3) && tris.IsTriangle(0));
            Assert.False(quads.IsQuad(1) || quads.IsVertex(4) || tris.IsVertex(4) || tris.IsTriangle(1));
        }

        [Fact]
        public void TryToSimpleQuadMesh_KeepsEveryGroup()
        {
            var poly = new DPolyMesh();
            for (int k = 0; k < 4; ++k) poly.AppendVertex(k % 2, k / 2, 0);
            int[] groups = { 7, -1, 0, -5 };
            foreach (int g in groups) poly.AppendQuad(0, 1, 3, 2, g);
            Assert.True(poly.TryToSimpleQuadMesh(out SimpleQuadMesh quads));
            Assert.Equal(groups, groups.Select((g, k) => quads.GetFaceGroup(k)));
        }

        // ---- meshes

        static DMesh3 Grid(int nx, int ny, double d = 1)
        {
            var m = new DMesh3();
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) m.AppendVertex(new Vector3d(i * d, j * d, 0));
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = i + j * (nx + 1), b = a + 1, c = b + nx + 1, e = c - 1;
                    m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, e);
                }
            return m;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(0.5)]
        public void FastCollapsePass_AnEdgeOfTheGivenLength_IsNotShorter(double d)
        {
            DMesh3 m = Grid(10, 10, d);
            new Reducer(m).FastCollapsePass(d);
            Assert.Equal(200, m.TriangleCount);
            new Reducer(m).FastCollapsePass(d * (1 + 1e-12));
            Assert.True(m.TriangleCount < 200);
            Assert.True(m.CheckValidity(true, FailMode.ReturnOnly));
        }

        [Fact]
        public void FastCollapsePass_EdgesOfLengthZero_AreCollapsedAlsoWithTheLimitZero()
        {
            DMesh3 m = Grid(8, 8, 1);
            int inner = m.EdgeIndices().First(e => !m.IsBoundaryEdge(e) && !m.IsBoundaryVertex(m.GetEdgeV(e).a) && !m.IsBoundaryVertex(m.GetEdgeV(e).b)), v = m.GetEdgeV(inner).a;
            Assert.Equal(MeshResult.Ok, m.SplitEdge(inner, out DMesh3.EdgeSplitInfo split));
            m.SetVertex(split.vNew, m.GetVertex(v));
            new Reducer(m).FastCollapsePass(0);
            Assert.Equal(128, m.TriangleCount);
            // lengths whose squares are 0
            m = Grid(10, 10, 1e-170);
            new Reducer(m).FastCollapsePass(1e-165);
            Assert.True(m.TriangleCount < 200);
        }

        [Fact]
        public void FastCollapsePass_LengthsWhoseSquaresOverflow_AreShorterThanTheLargestLength()
        {
            DMesh3 m = Grid(10, 10, 1e200);
            new Reducer(m).FastCollapsePass(double.MaxValue, 1);
            Assert.True(m.TriangleCount < 200);
        }

        [Fact]
        public void FoldedEdges_DoNotDependOnTheOrientation()
        {
            DMesh3 flat = Grid(4, 4);
            flat.ReverseTriOrientation(10);
            Assert.Equal(3, MeshRepairMetrics.InconsistentlyOrientedEdges(flat));
            Assert.Empty(MeshRepairMetrics.FoldedEdges(flat));

            var fold = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 1, 0), new Vector3d(1, 0, 0), new Vector3d(1, 0, 0.01) }) fold.AppendVertex(p);
            fold.AppendTriangle(0, 2, 1); int t = fold.AppendTriangle(0, 1, 3);
            for (int k = 0; k < 2; ++k) {
                Assert.Equal(k, MeshRepairMetrics.InconsistentlyOrientedEdges(fold));
                Assert.Equal(new[] { fold.FindEdge(0, 1) }, MeshRepairMetrics.FoldedEdges(fold));
                fold.ReverseTriOrientation(t);
            }
            DMesh3 box = Box(Vector3d.Zero, 1);
            Assert.Equal(12, MeshRepairMetrics.FoldedEdges(box, 80).Count);
            box.ReverseTriOrientation(0);
            Assert.Equal(12, MeshRepairMetrics.FoldedEdges(box, 80).Count);
        }

        static DMesh3 Box(Vector3d center, double half, bool reversed = false, DMesh3 into = null)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(center, half * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            if (reversed) m.ReverseOrientation();
            if (into == null) return m;
            MeshEditor.Append(into, m);
            return into;
        }

        static double Volume(DMesh3 m)
        {
            Vector3d o = m.GetVertex(m.VertexIndices().First());
            return m.TriangleIndices().Sum(t => { Index3i v = m.GetTriangle(t); return (m.GetVertex(v.a) - o).Dot((m.GetVertex(v.b) - o).Cross(m.GetVertex(v.c) - o)) / 6; });
        }

        [Theory]
        [InlineData(0.1, false)]
        [InlineData(0.005, false)]
        [InlineData(0.0005, false)]
        [InlineData(0.005, true)]
        public void OrientedByReference_TheCavityBehindAThinWall_StaysEmpty(double wall, bool map)
        {
            Vector3d at = map ? Map : Vector3d.Zero;
            DMesh3 reference = Box(at, 1 - wall, true, Box(at, 1)), mesh = Box(at, 1 - wall, false, Box(at, 1));
            DMesh3 result = MeshRobustRepair.OrientedByReference(mesh, reference);
            Assert.Equal(8 - 8 * Math.Pow(1 - wall, 3), Volume(result), 8);
            // a surface that lies beside that of the reference by less than the wall: the sides farther away tell more
            if (wall == 0.1)
                Assert.Equal(8 - 8 * Math.Pow(0.8995, 3), Volume(MeshRobustRepair.OrientedByReference(Box(at, 0.8995, false, Box(at, 1)), reference)), 8);
            // the other way round: a solid in the reference stays one
            result = MeshRobustRepair.OrientedByReference(reference, Box(at, 1));
            Assert.Equal(8 + 8 * Math.Pow(1 - wall, 3), Volume(result), 8);
        }

        [Theory]
        [InlineData(0.995, 1, 0.997)]           // the cavity lies inside the wall of the reference (was filled)
        [InlineData(0.9997, 0.9998, 0.98)]      // the outside too (was turned inside out)
        [InlineData(0.995, 1.003, 0.99)]        // the wall lies between the two
        public void OrientedByReference_BesideAThinWall_KeepsTheOrientation(double referenceCavity, double outside, double cavity)
        {
            DMesh3 reference = Box(Vector3d.Zero, referenceCavity, true, Box(Vector3d.Zero, 1)), mesh = Box(Vector3d.Zero, cavity, true, Box(Vector3d.Zero, outside));
            Assert.Equal(8 * Math.Pow(outside, 3) - 8 * Math.Pow(cavity, 3), Volume(MeshRobustRepair.OrientedByReference(mesh, reference)), 8);
        }

        [Fact]
        public void OrientedByReference_AGapThinnerThanOnePercent_IsNoCavity()
        {
            // the reference is solid on both sides of the surface, apart from a gap of 0.001 just behind it
            DMesh3 reference = Box(Vector3d.Zero, 0.799, false, Box(Vector3d.Zero, 0.8, true, Box(Vector3d.Zero, 1)));
            foreach (bool inward in new[] { false, true })
                Assert.Equal(8 + 8 * Math.Pow(0.8, 3), Volume(MeshRobustRepair.OrientedByReference(Box(Vector3d.Zero, 0.8, inward, Box(Vector3d.Zero, 1)), reference)), 8);
        }

        // ---- MeshEditor at map coordinates

        [Fact]
        public void AppendBoxAndLine_AreWhereTheyShouldBe()
        {
            Vector3d dir = new Vector3d(1, -2, 0.5).Normalized;
            var seg = new Segment3d(Map, Map + 40 * dir);
            foreach (bool colors in new[] { false, true }) {
                DMesh3 New() { return new DMesh3(true, colors); }
                var made = new List<(DMesh3 m, Vector3d c, double volume, double far)>();
                void Add(Action<DMesh3> f, Vector3d c, double volume, double far) { DMesh3 m = New(); f(m); made.Add((m, c, volume, far)); }
                Add(m => MeshEditor.AppendBox(m, Map, 0.2f), Map, 0.064, 0.2 * Math.Sqrt(3));
                Add(m => MeshEditor.AppendBox(m, Map, 0.2f, Colorf.Red), Map, 0.064, 0.2 * Math.Sqrt(3));
                Add(m => MeshEditor.AppendBox(m, Map, dir, 0.2f), Map, 0.064, 0.2 * Math.Sqrt(3));
                Add(m => MeshEditor.AppendBox(m, Map, dir, 0.2f, Colorf.Red), Map, 0.064, 0.2 * Math.Sqrt(3));
                Add(m => MeshEditor.AppendLine(m, seg, 0.1f), seg.Center, 4 * 0.01 * 40, Math.Sqrt(400 + 0.02));
                Add(m => new MeshEditor(m).AppendLine(seg, 0.1f), seg.Center, 4 * 0.01 * 40, Math.Sqrt(400 + 0.02));
                Add(m => new MeshEditor(m).AppendLine(seg, 0.1f, Colorf.Red), seg.Center, 4 * 0.01 * 40, Math.Sqrt(400 + 0.02));
                int k = 0;
                foreach (var (m, c, volume, far) in made) {
                    Assert.True(m.IsClosed() && m.TriangleCount == 12);
                    Assert.True(Math.Abs(Volume(m) - volume) < 1e-6 * volume + 1e-7, k + ": volume " + Volume(m));
                    foreach (int v in m.VertexIndices()) Assert.True(Math.Abs(m.GetVertex(v).Distance(c) - far) < 1e-6, k + ": " + m.GetVertex(v).Distance(c));
                    if (colors) Assert.Equal(new[] { 1, 3, 6 }.Contains(k) ? 0f : 1f, m.GetVertexColor(0).y);
                    ++k;
                }
                // the ends of the line
                foreach (var made4 in made.Skip(4))
                    foreach (int v in made4.m.VertexIndices()) {
                        double along = (made4.m.GetVertex(v) - Map).Dot(dir);
                        Assert.True(Math.Min(Math.Abs(along), Math.Abs(along - 40)) < 1e-6, along + " along the line");
                    }
                // the box stands on its normal
                Assert.All(made[2].m.VertexIndices(), v => Assert.Equal(0.2, Math.Abs((made[2].m.GetVertex(v) - Map).Dot(dir)), 6));
            }
        }

        [Fact]
        public void AppendPathSolid_IsWhereItShouldBe()
        {
            Vector3d dir = new Vector3d(3, 4, 0) / 5;
            foreach (Vector3d at in new[] { Vector3d.Zero, Map }) {
                var m = new DMesh3(true, true);
                new MeshEditor(m).AppendPathSolid(new[] { at, at + 5 * dir, at + 10 * dir }, 0.1, Colorf.Red);
                Assert.True(m.IsClosed());
                double want = 1.5 * Math.Sqrt(3) * 0.01 * 10;
                Assert.True(Math.Abs(Volume(m) - want) < 1e-4 * want, "volume " + Volume(m) + " instead of " + want);
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v) - at;
                    double beside = (p - p.Dot(dir) * dir).Length;
                    Assert.True(beside < 1e-6 || Math.Abs(beside - 0.1) < 1e-6, "radius " + beside);
                }
                Assert.Equal(0f, m.GetVertexColor(0).y);
            }
            Assert.ThrowsAny<Exception>(() => new MeshEditor(new DMesh3()).AppendPathSolid(new Vector3d[0], 0.1, Colorf.Red));
        }
    }
}
