// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for the internal exact XY origin shift in ExactSlopeKernel and SlopeMap (docs/internal/design/TERRAIN.md 5.8, #2344):
    /// differential bit-identity against EnableKernelOriginShift = false across offsets 0, 1e8, 9e9, 6e10, pure-Y/pure-X,
    /// ramps and open toes; no double shift under LocalFrame; exact-only fallback to (0, 0); ApproxLocal error bound;
    /// reuse and Similarity.All() invariance; and direct kills for the exact-kernel and quadtree hand mutants.
    /// </summary>
    public class TerrainSlopeKernelOriginShiftTests
    {
        // ---- independent BigInteger rational arithmetic for ApproxLocal bound verification ----
        struct Q
        {
            public BigInteger N, D;
            public Q(BigInteger n, BigInteger d) { if (d.Sign < 0) { n = -n; d = -d; } N = n; D = d; }
            public static Q Of(double x)
            {
                if (x == 0) return new Q(0, 1);
                long bits = BitConverter.DoubleToInt64Bits(x);
                int exp = (int)((bits >> 52) & 0x7FF);
                long frac = bits & 0xFFFFFFFFFFFFFL;
                if (exp == 0) exp = 1; else frac |= 1L << 52;
                BigInteger m = bits < 0 ? -frac : frac;
                int e = exp - 1075;
                return e >= 0 ? new Q(m << e, 1) : new Q(m, BigInteger.One << -e);
            }
            public static Q operator +(Q a, Q b) => new Q(a.N * b.D + b.N * a.D, a.D * b.D);
            public static Q operator -(Q a, Q b) => new Q(a.N * b.D - b.N * a.D, a.D * b.D);
            public static Q operator *(Q a, Q b) => new Q(a.N * b.N, a.D * b.D);
            public static Q operator /(Q a, Q b) => new Q(a.N * b.D, a.D * b.N);
            public Q Abs() => new Q(BigInteger.Abs(N), D);
            public int CompareTo(Q b) => (N * b.D).CompareTo(b.N * D);
        }

        static ulong HashMesh(DMesh3 m)
        {
            if (m == null) return 0;
            ulong h = 14695981039346656037UL;
            void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
            Mix((ulong)m.VertexCount);
            Mix((ulong)m.TriangleCount);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
            }
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                Mix((ulong)tri.a); Mix((ulong)tri.b); Mix((ulong)tri.c);
                Mix((ulong)(m.HasTriangleGroups ? m.GetTriangleGroup(t) : 0));
            }
            return h;
        }

        static ulong HashCatchLines(List<CatchLine> lines)
        {
            if (lines == null) return 0;
            ulong h = 14695981039346656037UL;
            void Mix(ulong x) { h ^= x; h *= 1099511628211UL; }
            Mix((ulong)lines.Count);
            foreach (var cl in lines) {
                Mix((ulong)cl.Points.Count);
                Mix(cl.Closed ? 1UL : 0UL);
                foreach (Vector3d p in cl.Points) {
                    Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                    Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
                    Mix((ulong)BitConverter.DoubleToInt64Bits(p.z));
                }
            }
            return h;
        }

        static void AssertDesignsBitIdentical(TerrainSlopeDesign a, TerrainSlopeDesign b)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.Attempts, b.Attempts);
            Assert.Equal(a.Realizations, b.Realizations);
            Assert.Equal(a.Message, b.Message);
            Assert.Equal(a.AttemptFailures, b.AttemptFailures);
            Assert.Equal(a.ProblemTriangles, b.ProblemTriangles);
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.UsedSlopeMargin), BitConverter.DoubleToInt64Bits(b.UsedSlopeMargin));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.UsedMinFeatureSize), BitConverter.DoubleToInt64Bits(b.UsedMinFeatureSize));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.UsedToeLowering), BitConverter.DoubleToInt64Bits(b.UsedToeLowering));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.FacetAngle), BitConverter.DoubleToInt64Bits(b.FacetAngle));
            Assert.Equal(BitConverter.DoubleToInt64Bits(a.MaxSlopeRatio), BitConverter.DoubleToInt64Bits(b.MaxSlopeRatio));
            Assert.Equal(a.UndercutCauses.Count, b.UndercutCauses.Count);
            for (int i = 0; i < a.UndercutCauses.Count; ++i) {
                Assert.Equal(a.UndercutCauses[i].Piece, b.UndercutCauses[i].Piece);
                Assert.Equal(a.UndercutCauses[i].Cause, b.UndercutCauses[i].Cause);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.UndercutCauses[i].At.x), BitConverter.DoubleToInt64Bits(b.UndercutCauses[i].At.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.UndercutCauses[i].At.y), BitConverter.DoubleToInt64Bits(b.UndercutCauses[i].At.y));
            }
            Assert.Equal(a.Pieces.Count, b.Pieces.Count);
            for (int i = 0; i < a.Pieces.Count; ++i) {
                Assert.Equal(a.Pieces[i].Toe, b.Pieces[i].Toe);
                Assert.Equal(a.Pieces[i].Segment, b.Pieces[i].Segment);
                Assert.Equal(a.Pieces[i].Kind, b.Pieces[i].Kind);
                Assert.Equal(a.Pieces[i].Ramp, b.Pieces[i].Ramp);
                Assert.Equal(a.Pieces[i].Bend, b.Pieces[i].Bend);
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Pieces[i].P0.x), BitConverter.DoubleToInt64Bits(b.Pieces[i].P0.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Pieces[i].P0.y), BitConverter.DoubleToInt64Bits(b.Pieces[i].P0.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Pieces[i].P0.z), BitConverter.DoubleToInt64Bits(b.Pieces[i].P0.z));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Pieces[i].P1.x), BitConverter.DoubleToInt64Bits(b.Pieces[i].P1.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Pieces[i].P1.y), BitConverter.DoubleToInt64Bits(b.Pieces[i].P1.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Pieces[i].P1.z), BitConverter.DoubleToInt64Bits(b.Pieces[i].P1.z));
            }
            Assert.Equal(HashMesh(a.SlopeSurface), HashMesh(b.SlopeSurface));
            Assert.Equal(HashMesh(a.SlopeRegion), HashMesh(b.SlopeRegion));
            Assert.Equal(HashMesh(a.Composite), HashMesh(b.Composite));
            Assert.Equal(HashMesh(a.LastRealized), HashMesh(b.LastRealized));
            Assert.Equal(HashCatchLines(a.CatchLines), HashCatchLines(b.CatchLines));
        }

        static TerrainSlopeDesign SmallWavy(Vector2d offset, int n = 8, double heightLimit = 30.0, bool withTerrain = false)
        {
            var pts = new List<Vector3d>(n);
            double r = 60.0;
            for (int i = 0; i < n; ++i) {
                double a = 2.0 * Math.PI * i / n;
                double rr = r * (1.0 + 0.15 * Math.Sin(3.0 * a));
                pts.Add(new Vector3d(offset.x + rr * Math.Cos(a), offset.y + rr * Math.Sin(a), 2.0 * Math.Sin(2.0 * a)));
            }
            var d = new TerrainSlopeDesign() {
                Toes = { SlopeToe.Constant(pts, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) },
                Tolerance = 0.1,
            };
            if (withTerrain) {
                var box = new AxisAlignedBox2d(pts[0].xy, pts[0].xy);
                foreach (var p in pts) box.Contain(p.xy);
                box.Expand(120.0);
                int nx = 16, ny = 16;
                var terrain = new DMesh3();
                for (int j = 0; j <= ny; ++j)
                    for (int i = 0; i <= nx; ++i) {
                        double x = box.Min.x + box.Width * i / nx;
                        double y = box.Min.y + box.Height * j / ny;
                        double z = 25.0 + 10.0 * Math.Sin(0.02 * (x - offset.x)) * Math.Cos(0.02 * (y - offset.y));
                        terrain.AppendVertex(new Vector3d(x, y, z));
                    }
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        int v = j * (nx + 1) + i;
                        terrain.AppendTriangle(v, v + 1, v + nx + 2);
                        terrain.AppendTriangle(v, v + nx + 2, v + nx + 1);
                    }
                d.Terrain = terrain;
                d.BuildComposite = true;
            } else {
                d.HeightLimit = heightLimit;
            }
            return d;
        }

        // ---- Direct ExactSlopeKernel tests (kills Rounded, Y-shift, and Height mutants directly) ----

        [Theory]
        [InlineData(1e8, 0.9e8)]
        [InlineData(9e9, 8.1e9)]
        [InlineData(6e10, 5.4e10)]
        [InlineData(0.0, 9e9)]
        [InlineData(9e9, 0.0)]
        [InlineData(-9e9, -6e10)]
        public void ExactSlopeKernel_ShiftedOrigin_MatchesUnshiftedBitForBit(double ox, double oy)
        {
            var origin = new Vector2d(ox, oy);
            var k0 = new ExactSlopeKernel();
            var k1 = new ExactSlopeKernel(origin);
            Assert.Equal(origin, k1.Origin);

            // Sloped planes with non-trivial Nx and Ny near origin, plus a horizontal cap plane
            var o3 = new Vector3d(ox, oy, 0);
            Vector3d[][] planePts = {
                new[] { o3 + new Vector3d(10, 5, 2), o3 + new Vector3d(30, 8, 14), o3 + new Vector3d(12, 27, 19) },
                new[] { o3 + new Vector3d(-15, 12, 5), o3 + new Vector3d(20, -10, 22), o3 + new Vector3d(5, 35, 11) },
                new[] { o3 + new Vector3d(0, -20, 3), o3 + new Vector3d(-25, 18, 25), o3 + new Vector3d(28, 15, 7) },
                new[] { o3 + new Vector3d(4, 3, 1), o3 + new Vector3d(24, 9, 9), o3 + new Vector3d(7, 29, 17) },
            };
            var p0 = new int[planePts.Length + 1];
            var p1 = new int[planePts.Length + 1];
            for (int i = 0; i < planePts.Length; ++i) {
                p0[i] = k0.AddPlane(planePts[i][0], planePts[i][1], planePts[i][2]);
                p1[i] = k1.AddPlane(planePts[i][0], planePts[i][1], planePts[i][2]);
                Assert.Equal(BitConverter.DoubleToInt64Bits(k0.GradientBound(p0[i])), BitConverter.DoubleToInt64Bits(k1.GradientBound(p1[i])));
            }
            p0[planePts.Length] = k0.AddHorizontalPlane(42.5);
            p1[planePts.Length] = k1.AddHorizontalPlane(42.5);
            Assert.Equal(0.0, k1.GradientBound(p1[planePts.Length]));

            var lines0 = new List<int>();
            var lines1 = new List<int>();
            for (int i = 0; i < p0.Length; ++i)
                for (int j = i + 1; j < p0.Length; ++j) {
                    lines0.Add(k0.PlaneLine(p0[i], p0[j]));
                    lines1.Add(k1.PlaneLine(p1[i], p1[j]));
                }
            lines0.Add(k0.PointLine(origin + new Vector2d(-10, -5), origin + new Vector2d(17, 13)));
            lines1.Add(k1.PointLine(origin + new Vector2d(-10, -5), origin + new Vector2d(17, 13)));

            var verts0 = new List<int>();
            var verts1 = new List<int>();
            Vector2d[] pts = {
                origin + new Vector2d(10, 5),
                origin + new Vector2d(-7, 19),
                origin + new Vector2d(23, -11),
            };
            foreach (var pt in pts) {
                verts0.Add(k0.PointVertex(pt));
                verts1.Add(k1.PointVertex(pt));
            }
            for (int i = 0; i < lines0.Count; ++i)
                for (int j = i + 1; j < lines0.Count; ++j) {
                    int v0 = k0.Crossing(lines0[i], lines0[j]);
                    int v1 = k1.Crossing(lines1[i], lines1[j]);
                    Assert.Equal(v0 < 0, v1 < 0);
                    if (v0 >= 0) {
                        verts0.Add(v0);
                        verts1.Add(v1);
                    }
                }
            Assert.True(verts0.Count > 10);

            // Side, Orient, CompareXY, IsAt, Approx (global), Rounded, Height (shift 0 and non-zero) all match bit-for-bit
            for (int i = 0; i < verts0.Count; ++i) {
                // Check Approx() BEFORE Rounded() so v.rounded is false on crossings (kills M14: public Approx not redirected)
                Vector2d a1 = k1.Approx(verts1[i]);
                Vector2d r0 = k0.Rounded(verts0[i]);
                Assert.Equal(BitConverter.DoubleToInt64Bits(r0.x), BitConverter.DoubleToInt64Bits(a1.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r0.y), BitConverter.DoubleToInt64Bits(a1.y));
                Vector2d r1 = k1.Rounded(verts1[i]);
                Assert.Equal(BitConverter.DoubleToInt64Bits(r0.x), BitConverter.DoubleToInt64Bits(r1.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(r0.y), BitConverter.DoubleToInt64Bits(r1.y));
                foreach (var pt in pts)
                    Assert.Equal(k0.IsAt(verts0[i], pt), k1.IsAt(verts1[i], pt));
                for (int l = 0; l < lines0.Count; ++l)
                    Assert.Equal(k0.Side(verts0[i], lines0[l]), k1.Side(verts1[i], lines1[l]));
                for (int pl = 0; pl < p0.Length; ++pl) {
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(k0.Height(p0[pl], r0.x, r0.y)),
                        BitConverter.DoubleToInt64Bits(k1.Height(p1[pl], r1.x, r1.y)));
                    Assert.Equal(
                        BitConverter.DoubleToInt64Bits(k0.Height(p0[pl], r0.x, r0.y, 0.25)),
                        BitConverter.DoubleToInt64Bits(k1.Height(p1[pl], r1.x, r1.y, 0.25)));
                    Vector2d loc = k1.ApproxLocal(verts1[i]);
                    double hApprox = k1.ApproxHeightLocal(p1[pl], loc.x, loc.y);
                    double hExact = k1.Height(p1[pl], r1.x, r1.y);
                    Assert.True(MathUtil.IsFinite(hApprox));
                    Assert.True(Math.Abs(hApprox - hExact) <= 1e-6 * (1.0 + Math.Abs(hExact)),
                        $"plane {pl} v {i}: approxLocal {hApprox} vs exact {hExact}");
                }
            }
            for (int i = 0; i < Math.Min(12, verts0.Count); ++i)
                for (int j = i + 1; j < Math.Min(12, verts0.Count); ++j) {
                    Assert.Equal(k0.CompareXY(verts0[i], verts0[j]), k1.CompareXY(verts1[i], verts1[j]));
                    for (int m = j + 1; m < Math.Min(12, verts0.Count); ++m)
                        Assert.Equal(k0.Orient(verts0[i], verts0[j], verts0[m]), k1.Orient(verts1[i], verts1[j], verts1[m]));
                }

            // At 9e9+ (including pure-Y (0, 9e9)), a PlaneLine passing ~1e-7 away from a crossing must decide in
            // ExactInterval when shifted while the unshifted kernel falls back to ExactDyadic (global width ~1e-5 >> 1e-7)
            if (Math.Max(Math.Abs(ox), Math.Abs(oy)) >= 9e9) {
                int vCross0 = verts0[pts.Length];
                int vCross1 = verts1[pts.Length];
                Vector2d r = k0.Rounded(vCross0);
                // Horizontal plane at height(p[0], vCross) + 1e-7 intersected with p[0] creates a line ~1e-7 from vCross
                double zNear = k0.Height(p0[0], r.x, r.y) + 1e-7;
                int hp0 = k0.AddHorizontalPlane(zNear), hp1 = k1.AddHorizontalPlane(zNear);
                int near0 = k0.PlaneLine(p0[0], hp0);
                int near1 = k1.PlaneLine(p1[0], hp1);
                long ex0Before = k0.ExactPredicates, ex1Before = k1.ExactPredicates;
                int s0 = k0.Side(vCross0, near0);
                int s1 = k1.Side(vCross1, near1);
                Assert.Equal(s0, s1);
                Assert.NotEqual(0, s1);
                Assert.True(k0.ExactPredicates > ex0Before,
                    $"expected unshifted interval filter to fall back on near-miss at ({ox},{oy})");
                Assert.Equal(ex1Before, k1.ExactPredicates);
            }

            // Crossing vertex (v.L1 >= 0) landing exactly on a known global double point: kills dropping the shift in IsAt
            Vector2d pKnown = origin + new Vector2d(10, 5);
            int ka0 = k0.PointLine(pKnown + new Vector2d(-7, -3), pKnown + new Vector2d(7, 3));
            int kb0 = k0.PointLine(pKnown + new Vector2d(-4, 9), pKnown + new Vector2d(4, -9));
            int kv0 = k0.Crossing(ka0, kb0);
            int ka1 = k1.PointLine(pKnown + new Vector2d(-7, -3), pKnown + new Vector2d(7, 3));
            int kb1 = k1.PointLine(pKnown + new Vector2d(-4, 9), pKnown + new Vector2d(4, -9));
            int kv1 = k1.Crossing(ka1, kb1);
            Assert.True(kv0 >= 0 && kv1 >= 0);
            Assert.True(k0.IsAt(kv0, pKnown));
            Assert.True(k1.IsAt(kv1, pKnown));
            Assert.False(k1.IsAt(kv1, pKnown - origin));
        }

        [Fact]
        public void ExactSlopeKernel_ExactDifference_EdgeCases()
        {
            double[] vals = {
                0.0, -0.0, double.Epsilon, -double.Epsilon,
                ExactSlopeKernel.MinNormal, -ExactSlopeKernel.MinNormal,
                1.0, -1.0, 1e10, -1e10, 1e10 + 1e-4, 1e-6,
                double.MaxValue, -double.MaxValue, 0.5 * double.MaxValue
            };
            foreach (double x in vals)
                foreach (double o in vals) {
                    bool got = ExactSlopeKernel.ExactDifference(x, o);
                    double diff = x - o;
                    bool expected = MathUtil.IsFinite(diff) && (Q.Of(x) - Q.Of(o)).CompareTo(Q.Of(diff)) == 0;
                    Assert.Equal(expected, got);
                }
            Assert.False(ExactSlopeKernel.ExactDifference(double.NaN, 0.0));
            Assert.False(ExactSlopeKernel.ExactDifference(double.PositiveInfinity, 1.0));
            Assert.False(ExactSlopeKernel.ExactDifference(1.0, double.NegativeInfinity));
        }

        [Fact]
        public void ExactSlopeKernel_ApproxLocal_MeetsSlopeApproxBound_IncludingFallback()
        {
            var origin = new Vector2d(6e10, 5.4e10);
            var k = new ExactSlopeKernel(origin);
            var o3 = new Vector3d(origin.x, origin.y, 0);

            // Case 1: well-conditioned crossing (accepted by approx_position)
            int l1a = k.PointLine(origin + new Vector2d(-10, -3), origin + new Vector2d(20, 14));
            int l2a = k.PointLine(origin + new Vector2d(-5, 19), origin + new Vector2d(18, -11));
            int va = k.Crossing(l1a, l2a);
            Assert.True(va >= 0);

            // Case 2: nearly parallel PlaneLines (two non-integer slopes differing by 1e-13 in z):
            // the denominator W ~ 1e-13 has relative interval width ~ 1e-2 >> 2e-12, forcing approx_position to reject
            // and exercise ApproxLocal's exact local rounding fallback
            double s3 = 1.0 / 3.0;
            int pa = k.AddPlane(o3 + new Vector3d(0, 0, 0), o3 + new Vector3d(10, 0, 10 * s3), o3 + new Vector3d(0, 10, 10 * s3));
            int pb = k.AddHorizontalPlane(1.0);
            int pc = k.AddPlane(o3 + new Vector3d(0, 0, 0), o3 + new Vector3d(10, 0, 10 * s3), o3 + new Vector3d(0, 10, 10 * s3 + 1e-13));
            int pd = k.AddHorizontalPlane(2.0);
            int l1b = k.PlaneLine(pa, pb);
            int l2b = k.PlaneLine(pc, pd);
            int vb = k.Crossing(l1b, l2b);
            Assert.True(vb >= 0);

            // Check Case 1 against independent BigInteger rational intersection
            {
                Vector2d u1 = origin + new Vector2d(-10, -3), w1 = origin + new Vector2d(20, 14);
                Vector2d u2 = origin + new Vector2d(-5, 19), w2 = origin + new Vector2d(18, -11);
                Q dx1 = Q.Of(w1.x) - Q.Of(u1.x), dy1 = Q.Of(w1.y) - Q.Of(u1.y);
                Q a1 = new Q(0, 1) - dy1, b1 = dx1;
                Q c1 = dy1 * (Q.Of(u1.x) - Q.Of(origin.x)) - dx1 * (Q.Of(u1.y) - Q.Of(origin.y));
                Q dx2 = Q.Of(w2.x) - Q.Of(u2.x), dy2 = Q.Of(w2.y) - Q.Of(u2.y);
                Q a2 = new Q(0, 1) - dy2, b2 = dx2;
                Q c2 = dy2 * (Q.Of(u2.x) - Q.Of(origin.x)) - dx2 * (Q.Of(u2.y) - Q.Of(origin.y));
                Q W = a1 * b2 - a2 * b1;
                Q xStar = (b1 * c2 - b2 * c1) / W;
                Q yStar = (c1 * a2 - c2 * a1) / W;

                long cBefore = k.ExactConstructions;
                Vector2d loc = k.ApproxLocal(va);
                Assert.Equal(cBefore, k.ExactConstructions);
                Assert.True(MathUtil.IsFinite(loc.x) && MathUtil.IsFinite(loc.y));
                Q err = (Q.Of(loc.x) - xStar).Abs() + (Q.Of(loc.y) - yStar).Abs();
                double boundDouble = 4e-12 * (Math.Abs(loc.x) + Math.Abs(loc.y)) + double.Epsilon;
                Assert.True(err.CompareTo(Q.Of(boundDouble)) <= 0,
                    $"ApproxLocal error exceeds slope_approx.py bound at ({loc.x},{loc.y})");
            }

            // Check Case 2: triggers fallback (ExactConstructions increases), and exact local rounding is within bound
            {
                // Plane pa: (z1/10) x' + (z1/10) y' = 1  (with z1 = fl(10 * s3))
                // Plane pc: (z1/10) x' + (z2/10) y' = 2  (with z2 = fl(10 * s3 + 1e-13))
                // Difference: ((z2 - z1)/10) y'* = 1 => y'* = 10 / (z2 - z1), x'* = 10 / z1 - y'*
                Q z1 = Q.Of(10 * s3), z2 = Q.Of(10 * s3 + 1e-13);
                Q yStar = Q.Of(10.0) / (z2 - z1);
                Q xStar = Q.Of(10.0) / z1 - yStar;
                long cBefore = k.ExactConstructions;
                Vector2d loc = k.ApproxLocal(vb);
                Assert.Equal(cBefore + 1, k.ExactConstructions);
                Assert.True(MathUtil.IsFinite(loc.x) && MathUtil.IsFinite(loc.y));
                Q err = (Q.Of(loc.x) - xStar).Abs() + (Q.Of(loc.y) - yStar).Abs();
                double boundDouble = 4e-12 * (Math.Abs(loc.x) + Math.Abs(loc.y)) + double.Epsilon;
                Assert.True(err.CompareTo(Q.Of(boundDouble)) <= 0,
                    $"ApproxLocal fallback error exceeds slope_approx.py bound at ({loc.x},{loc.y})");
                // Second call hits cached localRounded without another ExactConstruction
                Vector2d loc2 = k.ApproxLocal(vb);
                Assert.Equal(cBefore + 1, k.ExactConstructions);
                Assert.Equal(loc, loc2);
            }
        }

        [Fact]
        public void ExactSlopeKernel_NonFiniteOrigin_Throws_AndInexactPointStillExact()
        {
            Assert.Throws<ArgumentException>(() => new ExactSlopeKernel(new Vector2d(double.NaN, 0)));
            Assert.Throws<ArgumentException>(() => new ExactSlopeKernel(new Vector2d(0, double.PositiveInfinity)));

            // Direct caller passes points whose difference to Origin is NOT exact in binary64
            var origin = new Vector2d(1e10, 1e10);
            var k0 = new ExactSlopeKernel();
            var k1 = new ExactSlopeKernel(origin);
            int p0 = k0.AddPlane(new Vector3d(1e-6, 2e-6, 3), new Vector3d(10, 1, 8), new Vector3d(2, 12, 11));
            int p1 = k1.AddPlane(new Vector3d(1e-6, 2e-6, 3), new Vector3d(10, 1, 8), new Vector3d(2, 12, 11));
            int q0 = k0.AddPlane(new Vector3d(3e-6, -1e-6, 4), new Vector3d(9, -3, 12), new Vector3d(-4, 8, 9));
            int q1 = k1.AddPlane(new Vector3d(3e-6, -1e-6, 4), new Vector3d(9, -3, 12), new Vector3d(-4, 8, 9));
            int l0 = k0.PlaneLine(p0, q0), l1 = k1.PlaneLine(p1, q1);
            int m0 = k0.PointLine(new Vector2d(1e-6, 0), new Vector2d(5, 7));
            int m1 = k1.PointLine(new Vector2d(1e-6, 0), new Vector2d(5, 7));
            int v0 = k0.Crossing(l0, m0), v1 = k1.Crossing(l1, m1);
            Assert.True(v0 >= 0 && v1 >= 0);
            Vector2d r0 = k0.Rounded(v0), r1 = k1.Rounded(v1);
            Assert.Equal(BitConverter.DoubleToInt64Bits(r0.x), BitConverter.DoubleToInt64Bits(r1.x));
            Assert.Equal(BitConverter.DoubleToInt64Bits(r0.y), BitConverter.DoubleToInt64Bits(r1.y));
            Assert.Equal(
                BitConverter.DoubleToInt64Bits(k0.Height(p0, r0.x, r0.y)),
                BitConverter.DoubleToInt64Bits(k1.Height(p1, r1.x, r1.y)));
            int pv0 = k0.PointVertex(new Vector2d(1e-6, 2e-6));
            int pv1 = k1.PointVertex(new Vector2d(1e-6, 2e-6));
            Assert.Equal(k0.Side(pv0, l0), k1.Side(pv1, l1));
            Assert.True(k1.IsAt(pv1, new Vector2d(1e-6, 2e-6)));
        }

        // ---- Direct SlopeMap test (kills "face_box in global coordinates while quadtree is local") ----

        [Fact]
        public void SlopeMap_ShiftedKernel_MatchesUnshifted_AndQuadtreeHitsFaces()
        {
            var origin = new Vector2d(1e8, 0.9e8);
            DMesh3 BuildMap(ExactSlopeKernel k)
            {
                var toe = new List<Vector3d> {
                    new Vector3d(origin.x - 10, origin.y - 10, 0),
                    new Vector3d(origin.x + 10, origin.y - 10, 0),
                    new Vector3d(origin.x + 10, origin.y + 10, 0),
                    new Vector3d(origin.x - 10, origin.y + 10, 0),
                };
                var box = new AxisAlignedBox2d(origin - new Vector2d(50, 50), origin + new Vector2d(50, 50));
                var map = new SlopeMap(k);
                Assert.True(map.BuildDomain(
                    new List<List<Vector3d>> { toe },
                    new List<bool> { true },
                    new List<SlopeToe.Sides> { SlopeToe.Sides.Outside },
                    box, out string why, out _), why);
                int cap = k.AddHorizontalPlane(20.0);
                map.LabelDomain(cap);
                // Insert one sloped strip plane rising outward from segment 0 (y = origin.y - 10 -> y - 20 at z = 20)
                Vector3d a = toe[0], b = toe[1];
                int strip = k.AddPlane(a, b, new Vector3d(b.x, b.y - 20.0, 20.0));
                var reach = new AxisAlignedBox2d(origin - new Vector2d(35, 35), origin + new Vector2d(35, 35));
                map.InsertPiece(0, new List<int> { strip }, new List<int>(), new List<double>(), new List<int>(), new List<double>(),
                    a, b, 0.0, 1.0, reach, 0.25);
                map.Simplify();
                return map.Realize(cap, false);
            }

            DMesh3 m0 = BuildMap(new ExactSlopeKernel());
            DMesh3 m1 = BuildMap(new ExactSlopeKernel(origin));
            Assert.Equal(HashMesh(m0), HashMesh(m1));
            Assert.True(m1.TriangleIndices().Any(t => m1.GetTriangleGroup(t) == 0),
                "expected piece 0 to label faces in shifted SlopeMap (failed if face_box and quadtree disagree on coordinates)");
            Assert.True(m1.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(m1));
        }

        [Fact]
        public void SlopeMap_ToLocalOutward_RoundsOutwardForInexactBoxes()
        {
            var origin = new Vector2d(1e10, 1e10);
            var map = new SlopeMap(new ExactSlopeKernel(origin));
            // Coordinates far from origin so b.Min - origin and b.Max - origin are NOT exact in binary64
            var b = new AxisAlignedBox2d(1e-6, 2e-6, 1.0 + 3e-6, 2.0 + 5e-6);
            Assert.False(ExactSlopeKernel.ExactDifference(b.Min.x, origin.x));
            Assert.False(ExactSlopeKernel.ExactDifference(b.Min.y, origin.y));
            Assert.False(ExactSlopeKernel.ExactDifference(b.Max.x, origin.x));
            Assert.False(ExactSlopeKernel.ExactDifference(b.Max.y, origin.y));

            AxisAlignedBox2d loc = map.to_local_outward(b);
            Assert.True(Q.Of(loc.Min.x).CompareTo(Q.Of(b.Min.x) - Q.Of(origin.x)) <= 0, "Min.x rounded inward");
            Assert.True(Q.Of(loc.Min.y).CompareTo(Q.Of(b.Min.y) - Q.Of(origin.y)) <= 0, "Min.y rounded inward");
            Assert.True(Q.Of(loc.Max.x).CompareTo(Q.Of(b.Max.x) - Q.Of(origin.x)) >= 0, "Max.x rounded inward");
            Assert.True(Q.Of(loc.Max.y).CompareTo(Q.Of(b.Max.y) - Q.Of(origin.y)) >= 0, "Max.y rounded inward");
        }

        // ---- Differential TerrainSlopeDesign tests across offsets 0, 1e8, 9e9, 6e10 ----

        [Theory]
        [InlineData(0.0)]
        [InlineData(1e8)]
        [InlineData(9e9)]
        [InlineData(6e10)]
        public void Differential_Offsets_0_1e8_9e9_6e10_MatchesUnshiftedBitForBit(double offset)
        {
            var off = new Vector2d(offset, 0.9 * offset);
            var unshifted = SmallWavy(off, n: 8, heightLimit: 25.0);
            unshifted.EnableKernelOriginShift = false;
            unshifted.Compute();

            var shifted = SmallWavy(off, n: 8, heightLimit: 25.0);
            shifted.EnableKernelOriginShift = true;
            shifted.Compute();

            AssertDesignsBitIdentical(unshifted, shifted);
            Assert.Equal(Vector2d.Zero, unshifted.UsedKernelOrigin);
            if (offset == 0.0) {
                Assert.Equal(Vector2d.Zero, shifted.UsedKernelOrigin);
            } else {
                Assert.True(shifted.UsedKernelOrigin.x != 0 && shifted.UsedKernelOrigin.y != 0,
                    $"expected both axes shifted at offset {offset}, got {shifted.UsedKernelOrigin}");
            }
            if (offset >= 9e9) {
                Assert.True(shifted.ExactFallbacks < unshifted.ExactFallbacks,
                    $"expected fewer ExactFallbacks at offset {offset}: shifted={shifted.ExactFallbacks} vs unshifted={unshifted.ExactFallbacks}");
            }
            if (offset <= 1e8) {
                Assert.Equal(TerrainSlopeDesign.Statuses.Success, shifted.Status);
            }
            Assert.NotNull(shifted.LastRealized);
            Assert.True(shifted.LastRealized.TriangleCount > 0);
            Assert.True(Invariance.AllFinite(shifted.LastRealized));
            if (shifted.Status == TerrainSlopeDesign.Statuses.Success) {
                Assert.NotNull(shifted.SlopeSurface);
                Assert.True(shifted.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
                Assert.True(Invariance.AllFinite(shifted.SlopeSurface));
                Assert.True(shifted.MaxSlopeRatio <= 1.0);
            }
        }

        [Theory]
        [InlineData(0.0, 9e9)]
        [InlineData(9e9, 0.0)]
        public void Differential_SingleAxisOffset_ShiftsActiveAxisAndMatchesUnshiftedBitForBit(double ox, double oy)
        {
            var off = new Vector2d(ox, oy);
            var unshifted = SmallWavy(off, n: 8, heightLimit: 25.0);
            unshifted.EnableKernelOriginShift = false;
            unshifted.Compute();

            var shifted = SmallWavy(off, n: 8, heightLimit: 25.0);
            shifted.EnableKernelOriginShift = true;
            shifted.Compute();

            AssertDesignsBitIdentical(unshifted, shifted);
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, shifted.Status);
            Assert.NotNull(shifted.SlopeSurface);
            Assert.True(shifted.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(shifted.SlopeSurface));
            Assert.True(shifted.MaxSlopeRatio <= 1.0);
            if (ox == 0.0) Assert.Equal(0.0, shifted.UsedKernelOrigin.x); else Assert.NotEqual(0.0, shifted.UsedKernelOrigin.x);
            if (oy == 0.0) Assert.Equal(0.0, shifted.UsedKernelOrigin.y); else Assert.NotEqual(0.0, shifted.UsedKernelOrigin.y);
            Assert.True(shifted.ExactFallbacks < unshifted.ExactFallbacks,
                $"expected fewer ExactFallbacks at ({ox},{oy}): shifted={shifted.ExactFallbacks} vs unshifted={unshifted.ExactFallbacks}");
        }

        [Fact]
        public void Differential_NegativeOffsets_InAndOutOfSterbenzBand_MatchesUnshiftedBitForBit()
        {
            // (a) Negative offset inside the Sterbenz band: both axes shift to negative origin and cut ExactFallbacks
            var negOff = new Vector2d(-9e9, -6e10);
            var n0 = SmallWavy(negOff, n: 8, heightLimit: 25.0);
            n0.EnableKernelOriginShift = false;
            n0.Compute();
            var n1 = SmallWavy(negOff, n: 8, heightLimit: 25.0);
            n1.EnableKernelOriginShift = true;
            n1.Compute();
            AssertDesignsBitIdentical(n0, n1);
            Assert.True(n1.UsedKernelOrigin.x < 0 && n1.UsedKernelOrigin.y < 0,
                $"expected negative UsedKernelOrigin, got {n1.UsedKernelOrigin}");
            Assert.True(n1.ExactFallbacks < n0.ExactFallbacks,
                $"expected fewer ExactFallbacks at negative offset: shifted={n1.ExactFallbacks} vs unshifted={n0.ExactFallbacks}");
            Assert.NotNull(n1.LastRealized);
            Assert.True(Invariance.AllFinite(n1.LastRealized));

            // (b) Negative-centered toe whose box2 crosses 0: outside negative Sterbenz band -> must fall back to (0, 0)
            TerrainSlopeDesign MakeNegCrossingZero()
            {
                var toe = new List<Vector3d> {
                    new Vector3d(-110, -110, 0),
                    new Vector3d(-10, -110, 0),
                    new Vector3d(-10, -10, 0),
                    new Vector3d(-110, -10, 0),
                };
                return new TerrainSlopeDesign() {
                    Toes = { SlopeToe.Constant(toe, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) },
                    HeightLimit = 100.0,
                    Tolerance = 0.2,
                };
            }
            var c0 = MakeNegCrossingZero(); c0.EnableKernelOriginShift = false; c0.Compute();
            var c1 = MakeNegCrossingZero(); c1.EnableKernelOriginShift = true; c1.Compute();
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, c1.Status);
            Assert.Equal(Vector2d.Zero, c1.UsedKernelOrigin);
            AssertDesignsBitIdentical(c0, c1);
            Assert.True(c1.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(c1.SlopeSurface));
        }

        [Fact]
        public void Differential_AutoDirectionWithTerrain_AtOffset1e8_MatchesUnshiftedBitForBit()
        {
            var off = new Vector2d(1e8, 0.9e8);
            var a0 = SmallWavy(off, n: 8, withTerrain: true);
            a0.Direction = TerrainSlopeDesign.Directions.Auto;
            a0.EnableKernelOriginShift = false;
            a0.Compute();

            var a1 = SmallWavy(off, n: 8, withTerrain: true);
            a1.Direction = TerrainSlopeDesign.Directions.Auto;
            a1.EnableKernelOriginShift = true;
            a1.Compute();

            Assert.Equal(TerrainSlopeDesign.Statuses.Success, a1.Status);
            AssertDesignsBitIdentical(a0, a1);
            Assert.Equal(Vector2d.Zero, a0.UsedKernelOrigin);
            Assert.True(a1.UsedKernelOrigin.x != 0 && a1.UsedKernelOrigin.y != 0,
                $"expected shifted UsedKernelOrigin in Auto mode, got {a1.UsedKernelOrigin}");
            Assert.NotNull(a1.AutoCut);
            Assert.NotNull(a1.AutoFill);
            Assert.True(a1.AutoCut.UsedKernelOrigin.x != 0 && a1.AutoCut.UsedKernelOrigin.y != 0);
            Assert.True(a1.AutoFill.UsedKernelOrigin.x != 0 && a1.AutoFill.UsedKernelOrigin.y != 0);
            Assert.NotNull(a1.SlopeSurface);
            Assert.True(a1.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(a1.SlopeSurface));
            Assert.NotNull(a1.Composite);
            Assert.True(a1.Composite.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(a1.Composite));
        }

        [Fact]
        public void Differential_WithRamp_AndOpenToe_AtOffset1e8_MatchesUnshiftedBitForBit()
        {
            var off = new Vector2d(1e8, 0.9e8);
            // 1. Design with a ramp (exercises InsertPolygonPiece and height_down in local coordinates)
            TerrainSlopeDesign MakeRampDesign()
            {
                var start = new Vector2d(-10, -20);
                var toe = TerrainSlopeRampTests.PitWithStart(20, 0, start)
                    .Select(p => new Vector3d(p.x + off.x, p.y + off.y, p.z)).ToList();
                var ramp = new SlopeRamp() {
                    Toe = 0,
                    Path = new List<Vector2d> { start + off, new Vector2d(15, -23) + off },
                    Grade = SlopeSpec.Percent(10),
                    Width = 4.0,
                    Side = SlopeToe.Sides.Right,
                };
                return new TerrainSlopeDesign() {
                    Toes = { SlopeToe.Constant(toe, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1)) },
                    Ramps = { ramp },
                    HeightLimit = 10.0,
                    Tolerance = 0.05,
                };
            }
            var r0 = MakeRampDesign(); r0.EnableKernelOriginShift = false; r0.Compute();
            var r1 = MakeRampDesign(); r1.EnableKernelOriginShift = true; r1.Compute();
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, r1.Status);
            Assert.True(r1.UsedKernelOrigin.x != 0 && r1.UsedKernelOrigin.y != 0);
            AssertDesignsBitIdentical(r0, r1);
            Assert.True(r1.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(r1.SlopeSurface));

            // 2. Open V-shaped toe whose converging end normals meet strictly inside box2 (tStop ~ 28.3 < reach ~ 63),
            // actively exercising trim_ray's local barrier trimming
            TerrainSlopeDesign MakeOpenToeDesign()
            {
                var toe = new List<Vector3d> {
                    new Vector3d(off.x - 20, off.y, 0),
                    new Vector3d(off.x, off.y + 20, 2),
                    new Vector3d(off.x + 20, off.y, 0),
                };
                return new TerrainSlopeDesign() {
                    Toes = { SlopeToe.Constant(toe, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(1.5)) },
                    HeightLimit = 40.0,
                    Tolerance = 0.1,
                };
            }
            var o0 = MakeOpenToeDesign(); o0.EnableKernelOriginShift = false; o0.Compute();
            var o1 = MakeOpenToeDesign(); o1.EnableKernelOriginShift = true; o1.Compute();
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, o1.Status);
            Assert.True(o1.UsedKernelOrigin.x != 0 && o1.UsedKernelOrigin.y != 0);
            AssertDesignsBitIdentical(o0, o1);
            Assert.True(o1.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(o1.SlopeSurface));
        }

        [Theory]
        [InlineData(9e9)]
        [InlineData(6e10)]
        public void Differential_OpenVToe_At9e9And6e10_MatchesLocalFrameAndSucceeds(double offset)
        {
            // N1 repro: open V-toe whose converging lateral rays meet inside box2. With first_hit and trim_ray both in
            // kernel-local coordinates, shifted matches LocalFrame and succeeds at both 9e9 and 6e10.
            var off = new Vector2d(offset, 0.9 * offset);
            TerrainSlopeDesign MakeVToe(bool localFrame)
            {
                var toe = new List<Vector3d> {
                    new Vector3d(off.x - 20, off.y, 0),
                    new Vector3d(off.x, off.y + 20, 2),
                    new Vector3d(off.x + 20, off.y, 0),
                };
                return new TerrainSlopeDesign() {
                    Toes = { SlopeToe.Constant(toe, false, SlopeToe.Sides.Right, SlopeSpec.Ratio(1.5)) },
                    HeightLimit = 40.0,
                    Tolerance = 0.1,
                    LocalFrame = localFrame,
                };
            }

            var shifted = MakeVToe(localFrame: false);
            shifted.EnableKernelOriginShift = true;
            Assert.True(shifted.Compute(), $"shifted({offset}): {shifted.Status} {shifted.Message}");
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, shifted.Status);
            Assert.True(shifted.UsedKernelOrigin.x != 0 && shifted.UsedKernelOrigin.y != 0);
            Assert.NotNull(shifted.SlopeSurface);
            Assert.True(shifted.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(shifted.SlopeSurface));
            Assert.True(shifted.MaxSlopeRatio <= 1.0);

            var local = MakeVToe(localFrame: true);
            Assert.True(local.Compute(), $"local({offset}): {local.Status} {local.Message}");
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, local.Status);
            Assert.Equal(Vector2d.Zero, local.UsedKernelOrigin);
            Assert.NotNull(local.SlopeSurface);
            Assert.True(local.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(local.SlopeSurface));

            // Every shifted vertex mapped into LocalFrame's origin lies on LocalFrame's surface within Tolerance
            var spatial = new DMeshAABBTree3(local.SlopeSurface, true);
            foreach (Vector3d v in shifted.SlopeSurface.Vertices()) {
                var pLoc = new Vector3d(v.x - local.UsedOrigin.x, v.y - local.UsedOrigin.y, v.z);
                double d2;
                int tid = spatial.FindNearestTriangle(pLoc, out d2);
                Assert.True(tid >= 0 && Math.Sqrt(d2) <= shifted.Tolerance,
                    $"shifted V-toe at {offset}: vertex {pLoc} is {Math.Sqrt(d2)} from LocalFrame surface (tol {shifted.Tolerance})");
            }
        }

        // ---- No double shift with LocalFrame = true, and exact-only fallback to (0, 0) ----

        [Fact]
        public void LocalFrameOn_NeverShiftsKernelTwice_CutAndAuto()
        {
            var off = new Vector2d(1e8, 0.9e8);
            var dCut = SmallWavy(off, n: 8, heightLimit: 25.0);
            dCut.LocalFrame = true;
            Assert.True(dCut.Compute(), dCut.Status + " " + dCut.Message);
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, dCut.Status);
            Assert.NotEqual(Vector2d.Zero, dCut.UsedOrigin);
            Assert.Equal(Vector2d.Zero, dCut.UsedKernelOrigin);
            Assert.True(dCut.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(dCut.SlopeSurface));

            var dAuto = SmallWavy(off, n: 8, withTerrain: true);
            dAuto.Direction = TerrainSlopeDesign.Directions.Auto;
            dAuto.LocalFrame = true;
            Assert.True(dAuto.Compute(), dAuto.Status + " " + dAuto.Message);
            Assert.NotEqual(Vector2d.Zero, dAuto.UsedOrigin);
            Assert.Equal(Vector2d.Zero, dAuto.UsedKernelOrigin);
            Assert.NotNull(dAuto.AutoCut);
            Assert.NotNull(dAuto.AutoFill);
            Assert.Equal(Vector2d.Zero, dAuto.AutoCut.UsedKernelOrigin);
            Assert.Equal(Vector2d.Zero, dAuto.AutoFill.UsedKernelOrigin);
            Assert.True(Invariance.AllFinite(dAuto.SlopeSurface));
        }

        [Fact]
        public void InexactShift_FallsBackToZeroOrigin_AndMatchesUnshifted()
        {
            // Domain spans [0, 200] in X and Y with HeightLimit = 200: box2 crosses 0, outside Sterbenz band -> (0, 0)
            TerrainSlopeDesign MakeCrossingZero()
            {
                var toe = new List<Vector3d> {
                    new Vector3d(10, 10, 0),
                    new Vector3d(110, 10, 0),
                    new Vector3d(110, 110, 0),
                    new Vector3d(10, 110, 0),
                };
                return new TerrainSlopeDesign() {
                    Toes = { SlopeToe.Constant(toe, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) },
                    HeightLimit = 100.0,
                    Tolerance = 0.2,
                };
            }
            var d0 = MakeCrossingZero(); d0.EnableKernelOriginShift = false; d0.Compute();
            var d1 = MakeCrossingZero(); d1.EnableKernelOriginShift = true; d1.Compute();
            Assert.Equal(TerrainSlopeDesign.Statuses.Success, d1.Status);
            Assert.Equal(Vector2d.Zero, d1.UsedKernelOrigin);
            AssertDesignsBitIdentical(d0, d1);
        }

        // ---- Reuse and Similarity.All() invariance (CLAUDE.md) ----

        [Fact]
        public void Reuse_TwoComputesOnOneInstance_AreBitIdentical_AndResetUsedKernelOrigin()
        {
            var off = new Vector2d(1e8, 0.9e8);
            var d = SmallWavy(off, n: 8, heightLimit: 25.0);
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            ulong h1 = HashMesh(d.SlopeSurface);
            Vector2d ko1 = d.UsedKernelOrigin;
            Assert.True(ko1.x != 0 && ko1.y != 0);

            Assert.True(d.Compute(), d.Status + " " + d.Message);
            ulong h2 = HashMesh(d.SlopeSurface);
            Assert.Equal(h1, h2);
            Assert.Equal(ko1, d.UsedKernelOrigin);

            // Recompute at origin 0 on the same instance: UsedKernelOrigin must reset cleanly to (0, 0)
            var centered = SmallWavy(Vector2d.Zero, n: 8, heightLimit: 25.0);
            d.Toes = centered.Toes;
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.Equal(Vector2d.Zero, d.UsedKernelOrigin);
            Assert.True(d.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(d.SlopeSurface));

            // Recompute shifted, then trigger an early InvalidInput before build() (kills M7: UsedKernelOrigin not reset in compute_here)
            var shiftedAgain = SmallWavy(off, n: 8, heightLimit: 25.0);
            d.Toes = shiftedAgain.Toes;
            Assert.True(d.Compute(), d.Status + " " + d.Message);
            Assert.True(d.UsedKernelOrigin.x != 0 && d.UsedKernelOrigin.y != 0);
            d.Toes = new List<SlopeToe>();
            Assert.False(d.Compute());
            Assert.Equal(TerrainSlopeDesign.Statuses.InvalidInput, d.Status);
            Assert.Equal(Vector2d.Zero, d.UsedKernelOrigin);
        }

        static Similarity ZUp(Similarity s) =>
            s.IsRotated ? new Similarity(s.Name + " (about z)", s.Scale, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31), s.Translation) : s;

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_SimilarityAll_MatchesUnshifted_AndPow2IsBitwise(string name)
        {
            Similarity s = ZUp(Similarity.ByName(name));
            TerrainSlopeDesign Build(Similarity tr, bool shift)
            {
                var basePts = new List<Vector3d>();
                int n = 6;
                for (int i = 0; i < n; ++i) {
                    double a = 2.0 * Math.PI * i / n;
                    double rr = 40.0 * (1.0 + 0.1 * Math.Sin(3.0 * a));
                    basePts.Add(tr.Apply(new Vector3d(rr * Math.Cos(a), rr * Math.Sin(a), 1.5 * Math.Sin(2.0 * a))));
                }
                double zBase = tr.Apply(new Vector3d(0, 0, 20.0)).z;
                return new TerrainSlopeDesign() {
                    Toes = { SlopeToe.Constant(basePts, true, SlopeToe.Sides.Outside, SlopeSpec.Ratio(1.5)) },
                    HeightLimit = zBase,
                    Tolerance = tr.ApplyLength(0.1),
                    EnableKernelOriginShift = shift,
                };
            }

            var d0 = Build(s, shift: false);
            var d1 = Build(s, shift: true);
            Assert.True(d0.Compute(), $"{s.Name} unshifted: {d0.Status} {d0.Message}");
            Assert.True(d1.Compute(), $"{s.Name} shifted: {d1.Status} {d1.Message}");
            AssertDesignsBitIdentical(d0, d1);
            Assert.True(d1.SlopeSurface.CheckValidity(true, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(d1.SlopeSurface));

            if (s.IsExact) {
                var id = Build(Similarity.Identity, shift: true);
                Assert.True(id.Compute(), $"identity: {id.Status} {id.Message}");
                Assert.Equal("", Invariance.Difference(id.SlopeSurface, Invariance.MappedBack(d1.SlopeSurface, s)));
            }
        }
    }
}
