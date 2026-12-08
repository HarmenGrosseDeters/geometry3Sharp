using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using Meshing2Acceptance;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Exact decimal rounding oracle in <see cref="BigInteger"/> arithmetic (independent of the running runtime's
    /// <see cref="Math.Round(double, int)"/>, portable to .NET Framework 4.8 and .NET 10/11).
    /// Takes the exact real value of an IEEE 754 binary64 <see cref="double"/>, rounds it to <c>d</c> decimal places
    /// under <see cref="MidpointRounding.ToEven"/> or <see cref="MidpointRounding.AwayFromZero"/>, and returns the
    /// nearest representable binary64 (ties to even), preserving <c>-0.0</c>.
    /// </summary>
    internal static class ExactDecimalRoundOracle
    {
        public static double Round(double x, int d, MidpointRounding mode = MidpointRounding.ToEven)
            => Round(x, d, mode, out _);

        public static double Round(double x, int d, MidpointRounding mode, out BigInteger roundedK)
        {
            if (d < 0) throw new ArgumentOutOfRangeException(nameof(d));
            if (mode != MidpointRounding.ToEven && mode != MidpointRounding.AwayFromZero)
                throw new NotSupportedException(mode.ToString());
            if (double.IsNaN(x) || double.IsInfinity(x) || x == 0.0) {
                roundedK = BigInteger.Zero;
                return x;
            }
            long bits = BitConverter.DoubleToInt64Bits(x);
            bool neg = bits < 0;
            int expField = (int)((bits >> 52) & 0x7FFL);
            long fracField = bits & ((1L << 52) - 1);
            BigInteger mant = expField == 0 ? new BigInteger(fracField) : new BigInteger((1L << 52) | fracField);
            int e = expField == 0 ? -1074 : expField - 1075;

            // |x| * 10^d = (mant * 5^d) * 2^(e + d)
            BigInteger n = mant * BigInteger.Pow(5, d);
            int shift = e + d;
            BigInteger k;
            if (shift >= 0) {
                k = n << shift;
            } else {
                int s = -shift;
                BigInteger q = n >> s;
                BigInteger r = n - (q << s);
                BigInteger half = BigInteger.One << (s - 1);
                int cmp = r.CompareTo(half);
                if (cmp < 0) k = q;
                else if (cmp > 0) k = q + 1;
                else if (mode == MidpointRounding.AwayFromZero) k = q + 1;
                else k = q.IsEven ? q : q + 1;
            }
            roundedK = neg ? -k : k;
            if (k.IsZero) return neg ? -0.0 : 0.0;
            return RationalToNearestDouble(k, BigInteger.Pow(10, d), neg);
        }

        static int PositiveBitLength(BigInteger v)
        {
            byte[] bytes = v.ToByteArray();
            int len = bytes.Length;
            while (len > 1 && bytes[len - 1] == 0) --len;
            byte top = bytes[len - 1];
            int bits = (len - 1) * 8;
            while (top != 0) { ++bits; top >>= 1; }
            return bits;
        }

        static int CompareShift(BigInteger num, BigInteger den, int p)
            => p >= 0 ? num.CompareTo(den << p) : (num << (-p)).CompareTo(den);

        static double RationalToNearestDouble(BigInteger num, BigInteger den, bool neg)
        {
            int p = PositiveBitLength(num) - PositiveBitLength(den);
            while (CompareShift(num, den, p) < 0) --p;
            while (CompareShift(num, den, p + 1) >= 0) ++p;

            int be = p >= -1022 ? p - 52 : -1074;
            BigInteger sNum = be < 0 ? (num << (-be)) : num;
            BigInteger sDen = be > 0 ? (den << be) : den;
            BigInteger q = BigInteger.DivRem(sNum, sDen, out BigInteger r);
            int cmp = (r << 1).CompareTo(sDen);
            if (cmp > 0 || (cmp == 0 && !q.IsEven)) q += 1;

            // Subnormals have p < -1022 so q <= 2^52 < 2^53; normal binade carry hits q == 2^53 for any p >= -1022.
            if (q == (BigInteger.One << 53)) {
                q >>= 1;
                be += 1;
            }
            long signBit = neg ? unchecked((long)0x8000000000000000UL) : 0L;
            if (be > 971) return neg ? double.NegativeInfinity : double.PositiveInfinity;
            if (be == -1074 && q < (BigInteger.One << 52))
                return BitConverter.Int64BitsToDouble(signBit | (long)q);
            long expField = be + 1075;
            long fracField = (long)q & ((1L << 52) - 1);
            return BitConverter.Int64BitsToDouble(signBit | (expField << 52) | fracField);
        }
    }

    /// <summary>
    /// Tests for the decimal output grid (m4.grid, spec O12, F-65, #2357).
    /// Class name matches <c>FullyQualifiedName~SnapRounding2Tests</c> in <c>stryker-mesh-snaprounding.json</c>.
    /// </summary>
    public class SnapRounding2TestsDecimalGrid
    {
        static void AssertExactDecimalGrid(ConstrainedMesh2 mesh, int decimalPlaces)
        {
            string fmt = "F" + decimalPlaces.ToString(CultureInfo.InvariantCulture);
            for (int i = 0; i < mesh.Vertices.Count; ++i) {
                var p = mesh.Vertices[i];
                Assert.False(double.IsNaN(p.x) || double.IsInfinity(p.x));
                Assert.False(double.IsNaN(p.y) || double.IsInfinity(p.y));
                double rx = ExactDecimalRoundOracle.Round(p.x, decimalPlaces, MidpointRounding.ToEven);
                double ry = ExactDecimalRoundOracle.Round(p.y, decimalPlaces, MidpointRounding.ToEven);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rx), BitConverter.DoubleToInt64Bits(p.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ry), BitConverter.DoubleToInt64Bits(p.y));
                double rxAway = ExactDecimalRoundOracle.Round(p.x, decimalPlaces, MidpointRounding.AwayFromZero);
                double ryAway = ExactDecimalRoundOracle.Round(p.y, decimalPlaces, MidpointRounding.AwayFromZero);
                Assert.Equal(BitConverter.DoubleToInt64Bits(rxAway), BitConverter.DoubleToInt64Bits(p.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ryAway), BitConverter.DoubleToInt64Bits(p.y));
                double px = double.Parse(p.x.ToString(fmt, CultureInfo.InvariantCulture), CultureInfo.InvariantCulture);
                double py = double.Parse(p.y.ToString(fmt, CultureInfo.InvariantCulture), CultureInfo.InvariantCulture);
                Assert.Equal(BitConverter.DoubleToInt64Bits(px), BitConverter.DoubleToInt64Bits(p.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(py), BitConverter.DoubleToInt64Bits(p.y));
            }
            for (int t = 0; t < mesh.TriangleCount; ++t) {
                var tri = mesh.Triangles[t];
                var a = mesh.Vertices[tri.a];
                var b = mesh.Vertices[tri.b];
                var c = mesh.Vertices[tri.c];
                Assert.True(ExactPredicates.Orient2d(a, b, c) > 0, $"Triangle {t} is not strictly CCW");
                // After exact decimal rounding, orientation stays strictly positive (0 flipped triangles).
                var ra = new Vector2d(ExactDecimalRoundOracle.Round(a.x, decimalPlaces), ExactDecimalRoundOracle.Round(a.y, decimalPlaces));
                var rb = new Vector2d(ExactDecimalRoundOracle.Round(b.x, decimalPlaces), ExactDecimalRoundOracle.Round(b.y, decimalPlaces));
                var rc = new Vector2d(ExactDecimalRoundOracle.Round(c.x, decimalPlaces), ExactDecimalRoundOracle.Round(c.y, decimalPlaces));
                Assert.True(ExactPredicates.Orient2d(ra, rb, rc) > 0, $"Triangle {t} flipped after decimal rounding");
            }
        }

        static ConstrainedMesh2Input BuildF65Decimal(double ox = 0, double oy = 0)
        {
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] {
                new Vector2d(ox, oy), new Vector2d(ox + 10, oy),
                new Vector2d(ox + 10, oy + 10), new Vector2d(ox, oy + 10)
            });
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, hole: false));
            for (int i = 0; i < 8; ++i) {
                double y = oy + 2.0 + 0.7 * i;
                int p0 = input.Points.Count;
                input.Points.Add(new Vector2d(ox + 0.5, y));
                input.Points.Add(new Vector2d(ox + 9.5, y + 0.004 * (i + 1)));
                input.Points.Add(new Vector2d(ox + 0.5, y + 0.003));
                input.Points.Add(new Vector2d(ox + 9.5, y + 0.002));
                input.Segments.Add(new Mesh2Segment(p0, p0 + 1));
                input.Segments.Add(new Mesh2Segment(p0 + 2, p0 + 3));
            }
            return input;
        }

        // Guide claim: meshing-2d-and-tet#quality-meshing
        [Fact]
        public void SnapGrid_DecimalCentres_MatchExactDecimalRounding_WithoutUlpDrift()
        {
            // Demonstrate the exact binary64 1-ULP difference between k * 0.01 and k / 100.0
            long k57 = 57;
            Assert.NotEqual(0.57, k57 * 0.01);
            var grid2 = new SnapGrid(0.01, decimalPlaces: 2);
            Assert.Equal(2, grid2.DecimalPlaces);
            Assert.Equal(100.0, grid2.DecimalScale);
            Assert.Equal(BitConverter.DoubleToInt64Bits(0.57), BitConverter.DoubleToInt64Bits(grid2.Centre(57)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(-0.57), BitConverter.DoubleToInt64Bits(grid2.Centre(-57)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(0.0), BitConverter.DoubleToInt64Bits(grid2.Centre(0)));

            // Default (decimalPlaces = -1) preserves exact k * W for power-of-two invariance
            var binGrid = new SnapGrid(0.01);
            Assert.Equal(-1, binGrid.DecimalPlaces);
            Assert.Equal(0.0, binGrid.DecimalScale);
            Assert.Equal(BitConverter.DoubleToInt64Bits(k57 * 0.01), BitConverter.DoubleToInt64Bits(binGrid.Centre(57)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(0.0), BitConverter.DoubleToInt64Bits(binGrid.Centre(0)));

            // Check all d in 0..15 across negative, zero, positive, and large UTM-like indices, plus the 2^51 bound
            long[] ks = { -571204329L, -57L, -1L, 0L, 1L, 29L, 57L, 571204329L };
            for (int d = 0; d <= 15; ++d) {
                double scale = SnapGrid.Pow10(d);
                double step = 1.0 / scale;
                var g = new SnapGrid(step, d);
                Assert.Equal(d, g.DecimalPlaces);
                Assert.Equal(scale, g.DecimalScale);
                foreach (long k in ks) {
                    double c = g.Centre(k);
                    double expected = k == 0 ? 0.0 : k / scale;
                    Assert.Equal(BitConverter.DoubleToInt64Bits(expected), BitConverter.DoubleToInt64Bits(c));
                    Assert.Equal(k, g.Pixel(c));
                    Assert.True(g.OnGrid(new Vector2d(c, c)));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(c, d, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(c));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(c, d, MidpointRounding.AwayFromZero)), BitConverter.DoubleToInt64Bits(c));
                }
            }

            // Decimal mode enforces the tighter 2^51 pixel-index bound so Pixel(Centre(k)) == k holds everywhere
            var g5 = new SnapGrid(1e-5, decimalPlaces: 5);
            double edgeNear2_51 = g5.Centre((1L << 51) - 1000);
            Assert.True(QualityMesh2.Refiner.RoundableOnGrid(g5, new Vector2d(edgeNear2_51, 0)));
            Assert.True(g5.CircumcentrePixelCentre(new Vector2d(edgeNear2_51 - 1, 0), new Vector2d(edgeNear2_51 + 1, 0), new Vector2d(edgeNear2_51, 1), out _));
            double edgePast2_51 = g5.Centre((1L << 51) + 1000);
            Assert.False(QualityMesh2.Refiner.RoundableOnGrid(g5, new Vector2d(edgePast2_51, 0)));
            Assert.False(g5.CircumcentrePixelCentre(new Vector2d(edgePast2_51 - 1, 0), new Vector2d(edgePast2_51 + 1, 0), new Vector2d(edgePast2_51, 1), out _));
            // Binary mode still allows up to 2^52
            var g5Bin = new SnapGrid(1e-5);
            Assert.True(QualityMesh2.Refiner.RoundableOnGrid(g5Bin, new Vector2d(edgePast2_51, 0)));
            Assert.True(g5Bin.CircumcentrePixelCentre(new Vector2d(edgePast2_51 - 1, 0), new Vector2d(edgePast2_51 + 1, 0), new Vector2d(edgePast2_51, 1), out _));
        }

        [Fact]
        public void SnapRounding2_DecimalGrid_ChainPointsVerticesAndHeights_AreExactDecimal()
        {
            // Diagonals (0.29, 0.29)-(0.85, 0.85) and (0.29, 0.85)-(0.85, 0.29) cross at pixel (57, 57),
            // where 57 * 0.01 != 0.57 on BOTH x and y axes, testing extra hot-pixel centres, ChainPoints, and height interpolation.
            var input = new ConstrainedMesh2Input();
            input.Points.AddRange(new[] {
                new Vector2d(0.291, 0.291),
                new Vector2d(0.849, 0.291),
                new Vector2d(0.849, 0.849),
                new Vector2d(0.291, 0.849)
            });
            input.Heights = new List<double> { 10.0, 20.0, 30.0, 40.0 };
            input.Segments.Add(new Mesh2Segment(0, 2));
            input.Segments.Add(new Mesh2Segment(1, 3));

            var snap = SnapRounding2.Apply(input, 0.01, decimalPlaces: 2);
            Assert.True(snap.Result.Points.Count > 4, "Expected crossing hot pixel at (57, 57)");
            Assert.Contains(snap.Result.Points, p =>
                BitConverter.DoubleToInt64Bits(p.x) == BitConverter.DoubleToInt64Bits(0.57)
                && BitConverter.DoubleToInt64Bits(p.y) == BitConverter.DoubleToInt64Bits(0.57));
            foreach (var p in snap.Result.Points) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(p.x, 2, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(p.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(p.y, 2, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(p.y));
            }
            Assert.NotNull(snap.Result.Heights);
            Assert.Equal(snap.Result.Points.Count, snap.Result.Heights.Count);
            Assert.All(snap.Result.Heights, h => Assert.InRange(h, 10.0, 40.0));
            foreach (var (a, b) in new[] { (0, 2), (1, 3) }) {
                var chain = snap.ChainPoints(a, b);
                Assert.True(chain.Count >= 3);
                Assert.Contains(chain, p =>
                    BitConverter.DoubleToInt64Bits(p.x) == BitConverter.DoubleToInt64Bits(0.57)
                    && BitConverter.DoubleToInt64Bits(p.y) == BitConverter.DoubleToInt64Bits(0.57));
                foreach (var p in chain) {
                    Assert.Equal(BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(p.x, 2, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(p.x));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(p.y, 2, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(p.y));
                }
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void F65_Decimal001Grid_ZeroFlippedTriangles_ValidOracle_AndNoLargeInteriorBadTriangles(bool conforming)
        {
            var input = BuildF65Decimal();
            var mesher = new QualityMesh2 { MinAngle = 30, OutputDecimalPlaces = 2, Conforming = conforming };
            var res = mesher.Compute(input);
            Assert.Equal(Triangulation2Status.Success, res.Status);
            Assert.NotNull(res.Mesh);
            Assert.True(res.Mesh.TriangleCount > 0);
            AssertExactDecimalGrid(res.Mesh, 2);

            // Verify against exact oracle first (checks all angles, grid compliance, unsplittable exemptions, and Delaunay)
            var m2In = ToOracleInput(input, snapTol: 0.01, minAngle: 30, conforming: conforming);
            var m2Out = ConstrainedDelaunayMesh2Candidate.Output(res);
            m2Out.BadTriangles = res.Mesh.BadTriangles.ToArray();
            m2Out.SteinerLimitReached = res.Mesh.SteinerLimitReached;
            var report = Oracle.Check(m2In, m2Out, new OracleExpect { Milestone = Milestone.M3, StatedArea = 100, StatedAreaTolerance = new Q(1, 16), MayMoveVertices = true });
            Assert.True(report.Ok, "Oracle failed on decimal F-65: " + report);

            // Check F-65 second expectation: no bad triangle (< 30 deg) away from segments has shortest edge > 20 grid cells (0.20).
            double Dist2ToSeg(Vector2d p, Vector2d u, Vector2d w)
            {
                double dx = w.x - u.x, dy = w.y - u.y, l2 = dx * dx + dy * dy;
                double t = l2 > 0 ? Math.Max(0, Math.Min(1, ((p.x - u.x) * dx + (p.y - u.y) * dy) / l2)) : 0;
                double qx = u.x + t * dx - p.x, qy = u.y + t * dy - p.y;
                return qx * qx + qy * qy;
            }
            foreach (int ti in res.Mesh.BadTriangles) {
                var tri = res.Mesh.Triangles[ti];
                var a = res.Mesh.Vertices[tri.a];
                var b = res.Mesh.Vertices[tri.b];
                var c = res.Mesh.Vertices[tri.c];
                double minSegDist2 = double.PositiveInfinity;
                foreach (var s in res.Mesh.Subsegments) {
                    var u = res.Mesh.Vertices[s.A];
                    var w = res.Mesh.Vertices[s.B];
                    minSegDist2 = Math.Min(minSegDist2, Dist2ToSeg(a, u, w));
                    minSegDist2 = Math.Min(minSegDist2, Dist2ToSeg(b, u, w));
                    minSegDist2 = Math.Min(minSegDist2, Dist2ToSeg(c, u, w));
                }
                if (minSegDist2 <= 0.05 * 0.05) continue; // within 5 grid cells of a segment
                double minEdge = Math.Sqrt(Math.Min(a.DistanceSquared(b), Math.Min(b.DistanceSquared(c), c.DistanceSquared(a))));
                Assert.True(minEdge <= 20.0 * 0.01 + 1e-12,
                    $"Interior bad triangle {ti} ({a}, {b}, {c}) away from segments (dist={Math.Sqrt(minSegDist2)}) has shortest edge {minEdge} > 20 grid cells");
            }
        }

        [Fact]
        public void UtmScale_AndMultipleDecimalPrecisions_CdtAndQuality_AreExactDecimal()
        {
            // UTM scale (370000, 5710000) with OutputDecimalPlaces = 2 (1 cm production grid)
            var utmInput = BuildF65Decimal(370000.0, 5710000.0);
            var cdtRes = new ConstrainedDelaunayMesh2 { OutputDecimalPlaces = 2 }.Compute(utmInput);
            Assert.Equal(Triangulation2Status.Success, cdtRes.Status);
            AssertExactDecimalGrid(cdtRes.Mesh, 2);

            var qualRes = new QualityMesh2 { MinAngle = 25, OutputDecimalPlaces = 2 }.Compute(utmInput);
            Assert.Equal(Triangulation2Status.Success, qualRes.Status);
            AssertExactDecimalGrid(qualRes.Mesh, 2);

            // Hull domain (point set without outer ring) on decimal grid
            var hullInput = new ConstrainedMesh2Input();
            hullInput.Points.AddRange(new[] {
                new Vector2d(0.113, 0.294), new Vector2d(10.289, 0.291),
                new Vector2d(10.294, 8.712), new Vector2d(0.112, 8.714),
                new Vector2d(3.291, 4.142), new Vector2d(6.734, 2.861)
            });
            var hullRes = new QualityMesh2 { MinAngle = 20, OutputDecimalPlaces = 2 }.Compute(hullInput);
            Assert.Equal(Triangulation2Status.Success, hullRes.Status);
            AssertExactDecimalGrid(hullRes.Mesh, 2);

            // Integer grid (d = 0), 1 decimal place (d = 1), and 3 decimal places (d = 3)
            foreach (int d in new[] { 0, 1, 3 }) {
                var sq = new ConstrainedMesh2Input();
                sq.Points.AddRange(new[] {
                    new Vector2d(0.1234, 0.2891), new Vector2d(20.2912, 0.2894),
                    new Vector2d(20.2918, 20.7311), new Vector2d(0.1231, 20.7319),
                    new Vector2d(5.291, 5.292), new Vector2d(14.713, 12.294)
                });
                sq.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, hole: false));
                sq.Segments.Add(new Mesh2Segment(4, 5));
                var r = new QualityMesh2 { MinAngle = 20, OutputDecimalPlaces = d }.Compute(sq);
                Assert.Equal(Triangulation2Status.Success, r.Status);
                AssertExactDecimalGrid(r.Mesh, d);
            }

            // Maximum supported precision (d = 15) on a small [0, 1e-4]^2 domain (1e-4 * 10^15 = 1e11 < 2^40)
            var micro = new ConstrainedMesh2Input();
            micro.Points.AddRange(new[] {
                new Vector2d(0, 0), new Vector2d(1e-4, 0),
                new Vector2d(1e-4, 1e-4), new Vector2d(0, 1e-4),
                new Vector2d(2.3e-5, 5.7e-5), new Vector2d(7.1e-5, 3.4e-5)
            });
            micro.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, hole: false));
            micro.Segments.Add(new Mesh2Segment(4, 5));
            var r15 = new QualityMesh2 { MinAngle = 20, OutputDecimalPlaces = 15 }.Compute(micro);
            Assert.Equal(Triangulation2Status.Success, r15.Status);
            AssertExactDecimalGrid(r15.Mesh, 15);
        }

        [Fact]
        public void Validation_Reuse_Determinism_AndSimilarityInvariance()
        {
            var input = BuildF65Decimal();

            // Invalid OutputDecimalPlaces
            Assert.Throws<ArgumentOutOfRangeException>(() => new ConstrainedDelaunayMesh2 { OutputDecimalPlaces = -1 }.Compute(input));
            Assert.Throws<ArgumentOutOfRangeException>(() => new ConstrainedDelaunayMesh2 { OutputDecimalPlaces = 16 }.Compute(input));
            Assert.Throws<ArgumentOutOfRangeException>(() => new QualityMesh2 { MinAngle = 20, OutputDecimalPlaces = -1 }.Compute(input));
            Assert.Throws<ArgumentOutOfRangeException>(() => new QualityMesh2 { MinAngle = 20, OutputDecimalPlaces = 16 }.Compute(input));

            // Conflicting / invalid SnapTolerance paired with OutputDecimalPlaces
            foreach (double badTol in new[] { 0.05, -0.01, double.NaN, double.PositiveInfinity, double.NegativeInfinity }) {
                Assert.Throws<ArgumentException>(() => new ConstrainedDelaunayMesh2 { SnapTolerance = badTol, OutputDecimalPlaces = 2 }.Compute(input));
                Assert.Throws<ArgumentException>(() => new QualityMesh2 { MinAngle = 20, SnapTolerance = badTol, OutputDecimalPlaces = 2 }.Compute(input));
            }

            // Matching SnapTolerance = 0.01 or -0.0 with OutputDecimalPlaces = 2 equals SnapTolerance = 0, OutputDecimalPlaces = 2 bit-for-bit
            var mA = new QualityMesh2 { MinAngle = 25, OutputDecimalPlaces = 2 };
            var mB = new QualityMesh2 { MinAngle = 25, SnapTolerance = 0.01, OutputDecimalPlaces = 2 };
            var mNegZero = new QualityMesh2 { MinAngle = 25, SnapTolerance = -0.0, OutputDecimalPlaces = 2 };
            var rA1 = mA.Compute(input);
            var rA2 = mA.Compute(input); // reuse on same instance
            var rB = mB.Compute(input);
            var rNegZero = mNegZero.Compute(input);
            Assert.Equal(Triangulation2Status.Success, rA1.Status);
            AssertMeshesBitIdentical(rA1.Mesh, rA2.Mesh);
            AssertMeshesBitIdentical(rA1.Mesh, rB.Mesh);
            AssertMeshesBitIdentical(rA1.Mesh, rNegZero.Mesh);

            // Instance reuse across option changes (2 -> invalid exception -> null) stays clean and matches fresh instance
            mA.OutputDecimalPlaces = 16;
            Assert.Throws<ArgumentOutOfRangeException>(() => mA.Compute(input));
            mA.OutputDecimalPlaces = null;
            mA.SnapTolerance = 0.01;
            var rAfterChange = mA.Compute(input);
            var rFreshBin = new QualityMesh2 { MinAngle = 25, SnapTolerance = 0.01 }.Compute(input);
            Assert.Equal(Triangulation2Status.Success, rAfterChange.Status);
            AssertMeshesBitIdentical(rFreshBin.Mesh, rAfterChange.Mesh);

            // Parallel determinism
            var parallel = new ConstrainedMesh2[8];
            Parallel.For(0, parallel.Length, idx => {
                var r = new QualityMesh2 { MinAngle = 25, OutputDecimalPlaces = 2 }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, r.Status);
                parallel[idx] = r.Mesh;
            });
            for (int i = 0; i < parallel.Length; ++i) AssertMeshesBitIdentical(rA1.Mesh, parallel[i]);

            // Similarity.All2D() invariance: rotated / UTM translated copies stay on exact decimal grid with 0 flips
            foreach (var sim in new[] { Similarity.Identity, Similarity.Utm, Similarity.RotatedZ }) {
                var moved = new ConstrainedMesh2Input {
                    Points = input.Points.Select(p => sim.Apply2d(p)).ToList(),
                    Segments = new List<Mesh2Segment>(input.Segments),
                    Rings = new List<Mesh2Ring>(input.Rings)
                };
                var rm = new QualityMesh2 { MinAngle = 25, OutputDecimalPlaces = 2 }.Compute(moved);
                Assert.Equal(Triangulation2Status.Success, rm.Status);
                AssertExactDecimalGrid(rm.Mesh, 2);
            }
        }

        // Guide claim: meshing-2d-and-tet#quality-meshing (#2357: O12 decimal-grid idempotence and 1-cell snap bound)
        [Fact]
        public void DecimalGrid_OracleSelfCheck_Idempotence_AndOneCellSnapBound()
        {
            // 1. Self-check the exact BigInteger decimal oracle on ties, subnormals, -0.0, and binary64 values near midpoints
            Assert.Equal(BitConverter.DoubleToInt64Bits(0.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(0.5, 0, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(1.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(0.5, 0, MidpointRounding.AwayFromZero)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(2.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(1.5, 0, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(-2.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(-1.5, 0, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(-0.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(-0.5, 0, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(-1.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(-0.5, 0, MidpointRounding.AwayFromZero)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(-0.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(-0.0, 2, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(0.0), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(5e-324, 15, MidpointRounding.ToEven)));
            // 2.675 and 655.925 are stored slightly below the exact decimal midpoint in binary64
            Assert.Equal(BitConverter.DoubleToInt64Bits(2.67), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(2.675, 2, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(2.67), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(2.675, 2, MidpointRounding.AwayFromZero)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(655.92), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(655.925, 2, MidpointRounding.AwayFromZero)));
            // 1.005 is stored slightly below the exact midpoint (1.00499999999999989... -> 1.00);
            // 0.005 and 1.145 are stored slightly above their exact midpoints (-> 0.01 and 1.15).
            Assert.Equal(BitConverter.DoubleToInt64Bits(1.00), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(1.005, 2, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(0.01), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(0.005, 2, MidpointRounding.ToEven)));
            Assert.Equal(BitConverter.DoubleToInt64Bits(1.15), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(1.145, 2, MidpointRounding.ToEven)));
            // Binade carry for normal exponents p in [-1022, -971] (where be = p - 52 < -1022):
            double twoNeg1000 = Math.Pow(2.0, -1000);
            Assert.Equal(BitConverter.DoubleToInt64Bits(twoNeg1000), BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(twoNeg1000, 321, MidpointRounding.ToEven)));

            // 2. Idempotence of exact decimal grid centres k / 10^d within O12's |k| < 2^40 limit:
            //    unchanged by both the exact decimal oracle and the running runtime's Math.Round.
            long maxK = (1L << 40) - 1;
            long[] centreIndices = {
                -maxK, -(maxK - 1), -(1L << 30) - 1, -571204329L, -57L, -1L, 0L,
                1L, 29L, 57L, 571204329L, (1L << 30) + 1, maxK - 1, maxK
            };
            foreach (int d in new[] { 0, 1, 2, 3, 6, 10, 15 }) {
                double scale = SnapGrid.Pow10(d);
                var grid = new SnapGrid(1.0 / scale, d);
                foreach (long k in centreIndices) {
                    double c = grid.Centre(k);
                    long cBits = BitConverter.DoubleToInt64Bits(c);
                    Assert.Equal(cBits, BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(c, d, MidpointRounding.ToEven)));
                    Assert.Equal(cBits, BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(c, d, MidpointRounding.AwayFromZero)));
                    Assert.Equal(cBits, BitConverter.DoubleToInt64Bits(Math.Round(c, d, MidpointRounding.ToEven)));
                    Assert.Equal(cBits, BitConverter.DoubleToInt64Bits(Math.Round(c, d, MidpointRounding.AwayFromZero)));
                }
            }

            // 3. One-cell snap bound: inputs snap to an exact decimal centre k / 10^d whose index k differs from
            //    exact decimal rounding of the input by at most 1 unit of 10^-d (from W = fl(10^-d) and half-up ties).
            ulong state = 7UL;
            double NextUnit()
            {
                ulong z = (state += 0x9E3779B97F4A7C15UL);
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
                z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
                return ((z ^ (z >> 31)) >> 11) * (1.0 / 9007199254740992.0);
            }
            foreach (int d in new[] { 0, 1, 2, 3, 6, 10, 15 }) {
                double scale = SnapGrid.Pow10(d);
                var grid = new SnapGrid(1.0 / scale, d);
                double limit = (1L << 39) / scale;
                double span = Math.Min(1000.0, limit);
                for (int i = 0; i < 220; ++i) {
                    double x;
                    if (i < 100)
                        x = -span + 2.0 * span * NextUnit();
                    else if (i < 200)
                        x = (Math.Floor(-100000.0 + 200000.0 * NextUnit()) + 0.5) / scale;
                    else {
                        // Midpoint-adjacent values near the |k| < 2^40 limit (maximum fl(10^-d) drift)
                        long kNear = (i % 2 == 0 ? 1L : -1L) * ((1L << 40) - 10 - (i - 200));
                        x = (kNear + 0.5) / scale;
                    }
                    if (Math.Abs(x) * scale >= (1L << 40)) continue;
                    long kGrid = grid.Pixel(x);
                    double snapped = grid.Round(new Vector2d(x, 0.0)).x;
                    Assert.Equal(BitConverter.DoubleToInt64Bits(grid.Centre(kGrid)), BitConverter.DoubleToInt64Bits(snapped));
                    Assert.Equal(BitConverter.DoubleToInt64Bits(ExactDecimalRoundOracle.Round(snapped, d, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(snapped));
                    ExactDecimalRoundOracle.Round(x, d, MidpointRounding.ToEven, out BigInteger kEven);
                    ExactDecimalRoundOracle.Round(x, d, MidpointRounding.AwayFromZero, out BigInteger kAway);
                    Assert.True(BigInteger.Abs(new BigInteger(kGrid) - kEven) <= 1, $"d={d} x={x:G17}: kGrid={kGrid}, kEven={kEven}");
                    Assert.True(BigInteger.Abs(new BigInteger(kGrid) - kAway) <= 1, $"d={d} x={x:G17}: kGrid={kGrid}, kAway={kAway}");
                }
            }
        }

        // Guide claim: meshing-2d-and-tet#quality-meshing (#2357: three pinned procedural squares near decimal midpoints)
        [Fact]
        public void DecimalGrid_MidpointSquares_PinnedContract_BothMeshers()
        {
            var cases = new[] {
                // Probe idx=5: x = 2.675 (< 2.675 in binary64); O12 and exact oracle both give 2.67 (|k_out - k_oracle| = 0).
                (d: 2, xIn: 2.675, expectedOut: 2.67, expectedOracle: 2.67, expectedDelta: 0L),
                // Probe idx=2017: x = -97.354500000000002 (0xc05856b020c49ba6); fl(1e-3) > 1e-3 snaps to -97.354 while oracle gives -97.355 (delta = 1).
                (d: 3, xIn: BitConverter.Int64BitsToDouble(unchecked((long)0xc05856b020c49ba6UL)), expectedOut: -97.354, expectedOracle: -97.355, expectedDelta: 1L),
                // Probe idx=2028: exact binary64 midpoint 56.9375; fl(1e-3) > 1e-3 snaps to 56.937 while oracle gives 56.938 (delta = 1).
                (d: 3, xIn: 56.9375, expectedOut: 56.937, expectedOracle: 56.938, expectedDelta: 1L),
            };

            foreach (var c in cases) {
                double oracleVal = ExactDecimalRoundOracle.Round(c.xIn, c.d, MidpointRounding.ToEven, out BigInteger kOracle);
                Assert.Equal(BitConverter.DoubleToInt64Bits(c.expectedOracle), BitConverter.DoubleToInt64Bits(oracleVal));

                double x0 = Math.Floor(c.xIn) - 2.0;
                var input = new ConstrainedMesh2Input();
                input.Points.AddRange(new[] {
                    new Vector2d(x0, 0.0), new Vector2d(c.xIn, 0.0),
                    new Vector2d(c.xIn, 2.0), new Vector2d(x0, 2.0)
                });
                input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }, hole: false));

                var cdtRes = new ConstrainedDelaunayMesh2 { OutputDecimalPlaces = c.d }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, cdtRes.Status);
                Assert.NotNull(cdtRes.Mesh);
                Assert.True(cdtRes.Mesh.TriangleCount > 0);
                AssertExactDecimalGrid(cdtRes.Mesh, c.d);

                var qmRes = new QualityMesh2 { MinAngle = 20, OutputDecimalPlaces = c.d }.Compute(input);
                Assert.Equal(Triangulation2Status.Success, qmRes.Status);
                Assert.NotNull(qmRes.Mesh);
                Assert.True(qmRes.Mesh.TriangleCount > 0);
                AssertExactDecimalGrid(qmRes.Mesh, c.d);

                long expectedOutBits = BitConverter.DoubleToInt64Bits(c.expectedOut);
                foreach (var mesh in new[] { cdtRes.Mesh, qmRes.Mesh }) {
                    double snappedX = mesh.Vertices[1].x;
                    Assert.Equal(expectedOutBits, BitConverter.DoubleToInt64Bits(snappedX));
                    ExactDecimalRoundOracle.Round(snappedX, c.d, MidpointRounding.ToEven, out BigInteger kOut);
                    Assert.Equal(new BigInteger(c.expectedDelta), BigInteger.Abs(kOut - kOracle));
                    // Post-export idempotence holds on both the exact oracle and the running runtime's Math.Round.
                    foreach (var p in mesh.Vertices) {
                        Assert.Equal(BitConverter.DoubleToInt64Bits(Math.Round(p.x, c.d, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(p.x));
                        Assert.Equal(BitConverter.DoubleToInt64Bits(Math.Round(p.y, c.d, MidpointRounding.ToEven)), BitConverter.DoubleToInt64Bits(p.y));
                    }
                }
            }
        }

        static void AssertMeshesBitIdentical(ConstrainedMesh2 a, ConstrainedMesh2 b)
        {
            Assert.Equal(a.Vertices.Count, b.Vertices.Count);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            for (int i = 0; i < a.Vertices.Count; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Vertices[i].x), BitConverter.DoubleToInt64Bits(b.Vertices[i].x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(a.Vertices[i].y), BitConverter.DoubleToInt64Bits(b.Vertices[i].y));
            }
            for (int t = 0; t < a.TriangleCount; ++t) Assert.Equal(a.Triangles[t], b.Triangles[t]);
        }

        static Mesh2Input ToOracleInput(ConstrainedMesh2Input src, double snapTol, double minAngle, bool conforming)
        {
            var m = new Mesh2Input {
                X = src.Points.Select(p => p.x).ToArray(),
                Y = src.Points.Select(p => p.y).ToArray(),
                SnapTolerance = snapTol,
                MinAngleDeg = minAngle,
                Conforming = conforming,
                ConstrainedQuality = !conforming
            };
            foreach (var s in src.Segments) m.Segments.Add(new SegmentInput(s.A, s.B, s.Marker, s.Locked));
            foreach (var r in src.Rings) m.Rings.Add(new RingInput(r.Vertices, r.Hole, r.Marker));
            return m;
        }
    }
}
