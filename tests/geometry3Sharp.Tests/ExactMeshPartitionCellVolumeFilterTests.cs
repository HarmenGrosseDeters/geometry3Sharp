using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for #2153 item 3 (Lever 1: ExactInterval filter for sign and 4*ulp thickness in
    /// ExactMeshPartition.compute_cell_exact_volume_and_area; Lever 2: balanced pairwise ExactRational.Sum
    /// fallback in compute_cell_exact_volume_and_area and ExactMeshPartitionCoupledRounding.compute_unrounded_shell_volume_sign).
    /// </summary>
    public class ExactMeshPartitionCellVolumeFilterTests
    {
        static double UlpAt(double v)
        {
            double a = Math.Abs(v);
            return BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(a) + 1) - a;
        }

        static DMesh3 MakeTiltedPrism(int slices, double r, double h, double rx, double ry, Vector3d center, double twistLocalY = 0, Vector3d shift = default)
        {
            var m = new CappedCylinderGenerator {
                BaseRadius = (float)r, TopRadius = (float)r, Height = (float)h, Slices = slices
            }.Generate().MakeDMesh();
            Quaterniond q = Quaterniond.AxisAngleR(Vector3d.AxisY, ry)
                          * Quaterniond.AxisAngleR(Vector3d.AxisX, rx)
                          * Quaterniond.AxisAngleR(Vector3d.AxisY, twistLocalY);
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = q * m.GetVertex(vid) + center + shift;
                m.SetVertex(vid, v);
            }
            return m;
        }

        static DMesh3[] MakeOneUlpWaferPrisms(int slices)
        {
            Vector3d ctr = new Vector3d(500000.0, 5712043.5, 100.0);
            double ux = UlpAt(ctr.x), uy = UlpAt(ctr.y);
            return new[] {
                MakeTiltedPrism(slices, 20.0, 20.0, 0.17, 0.23, ctr, 0.0),
                MakeTiltedPrism(slices, 20.0, 20.0, 0.17, 0.23, ctr, 0.0, new Vector3d(ux, uy, 0.0))
            };
        }

        static ExactMeshPartition RunPartition(DMesh3[] inputs, bool forceExact)
        {
            var p = new ExactMeshPartition(inputs.Select(m => new DMesh3(m)).ToList()) {
                Rule = PartitionMaterialRule.ExactOccupancyMask,
                SafeRounding = true,
                StrictRounding = true,
                AbsorbThinCells = true,
                SimplifyFlatRegions = false,
                ForceExactCellVolume = forceExact
            };
            Assert.True(p.Compute(), p.Error);
            Assert.Equal(PartitionStatus.Success, p.Status);
            Assert.True(p.RoundingClean, p.Error);
            return p;
        }

        static void AssertEveryMaterialClean(ExactMeshPartition p, string label)
        {
            Assert.True(p.MaterialIds.Length > 0, label);
            foreach (int m in p.MaterialIds) {
                DMesh3 mat = p.ExtractMaterial(m);
                Assert.True(mat.IsClosed(), $"{label}: material {m} not closed");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: true));
                foreach (int v in mat.VertexIndices())
                    Assert.True(mat.GetVertex(v).IsFinite, $"{label}: material {m} non-finite vertex");
            }
        }

        static string ComplexHash(ExactMeshPartition p)
        {
            NTMesh3 c = p.Complex;
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(c.VertexCount * 28 + c.TriangleCount * 20 + 64);
                void AddInt(int v) => buf.AddRange(BitConverter.GetBytes(v));
                void AddDouble(double d) => buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(d + 0.0)));
                AddInt(c.VertexCount);
                foreach (int vid in c.VertexIndices()) {
                    AddInt(vid);
                    Vector3d v = c.GetVertex(vid);
                    AddDouble(v.x);
                    AddDouble(v.y);
                    AddDouble(v.z);
                }
                AddInt(c.TriangleCount);
                foreach (int tid in c.TriangleIndices()) {
                    AddInt(tid);
                    Index3i t = c.GetTriangle(tid);
                    AddInt(t.a); AddInt(t.b); AddInt(t.c);
                    AddInt(c.GetTriangleGroup(tid));
                }
                AddInt(p.InterfaceMaterials.Length);
                foreach (Index2i im in p.InterfaceMaterials) {
                    AddInt(im.a); AddInt(im.b);
                }
                AddInt(p.AbsorbedCells.Count);
                foreach (int ac in p.AbsorbedCells)
                    AddInt(ac);
                return BitConverter.ToString(sha.ComputeHash(buf.ToArray())).Replace("-", "");
            }
        }

        // Builds a minimal ExactMeshArrangement seeded with a unit box so ScaleExp is fixed cleanly, then adds
        // exact rational points for a closed box [0, 1] x [0, 1] x [zBot, zBot + hNum / hDen] whose vertices carry
        // distinct prime denominators, plus an anchor vertex at (0,0,0) when zBot > 0 so originId = (0,0,0) creates
        // controlled cancellation between the bottom (-zBot) and top (+(zBot + h)) faces in ExactInterval.
        static (ExactMeshArrangement arr, List<Index3i> tris) BuildExactRationalBox(
            BigInteger hNum, BigInteger hDen, int strips, bool reverseOrientation = false,
            BigInteger? zBotNum = null, BigInteger? zBotDen = null)
        {
            BigInteger zbn = zBotNum ?? BigInteger.Zero;
            BigInteger zbd = zBotDen ?? BigInteger.One;
            var seed = new DMesh3();
            int s0 = seed.AppendVertex(new Vector3d(0, 0, 0));
            int s1 = seed.AppendVertex(new Vector3d(1, 0, 0));
            int s2 = seed.AppendVertex(new Vector3d(0, 1, 0));
            seed.AppendTriangle(s0, s1, s2);
            var arr = new ExactMeshArrangement(new List<DMesh3> { seed });
            arr.Compute();

            // Convert world coordinates (x/wx, y/wy, z/wz) into arr's shifted integer grid: X_grid = world * 2^(-ScaleExp) - Center.
            int negScale = -arr.ScaleExp;
            BigInteger gridScale = negScale >= 0 ? (BigInteger.One << negScale) : BigInteger.One;
            BigInteger invScale = negScale < 0 ? (BigInteger.One << -negScale) : BigInteger.One;
            BigInteger cx = arr.Center[0], cy = arr.Center[1], cz = arr.Center[2];

            int AddRatPt(BigInteger xn, BigInteger xd, BigInteger yn, BigInteger yd, BigInteger zn, BigInteger zd)
            {
                BigInteger w = xd * yd * zd * invScale;
                BigInteger gx = xn * yd * zd * gridScale - cx * w;
                BigInteger gy = yn * xd * zd * gridScale - cy * w;
                BigInteger gz = zn * xd * yd * gridScale - cz * w;
                return arr.AddPoint(ExactPoint3.Create(gx, gy, gz, w));
            }

            // zTop = zBot + h = (zbn * hDen + hNum * zbd) / (zbd * hDen)
            BigInteger ztn = zbn * hDen + hNum * zbd;
            BigInteger ztd = zbd * hDen;

            // Distinct odd primes for strip x-coordinates in (0, 1) so every interior triangle carries distinct W > 1.
            int[] primes = new[] { 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41 };
            int nx = strips + 1;
            var xNum = new BigInteger[nx];
            var xDen = new BigInteger[nx];
            xNum[0] = 0; xDen[0] = 1;
            xNum[nx - 1] = 1; xDen[nx - 1] = 1;
            for (int i = 1; i < nx - 1; ++i) {
                int p = primes[(i - 1) % primes.Length];
                BigInteger d = new BigInteger(p) * new BigInteger(nx);
                BigInteger n = new BigInteger(i) * new BigInteger(p) + 1;
                if (n >= d) n = d - 1;
                xNum[i] = n;
                xDen[i] = d;
            }

            // Bottom (z = zBot) and top (z = zTop) vertices at y = 0 and y = 1
            int[] b0 = new int[nx], b1 = new int[nx], t0 = new int[nx], t1 = new int[nx];
            for (int i = 0; i < nx; ++i) {
                b0[i] = AddRatPt(xNum[i], xDen[i], 0, 1, zbn, zbd);
                b1[i] = AddRatPt(xNum[i], xDen[i], 1, 1, zbn, zbd);
                t0[i] = AddRatPt(xNum[i], xDen[i], 0, 1, ztn, ztd);
                t1[i] = AddRatPt(xNum[i], xDen[i], 1, 1, ztn, ztd);
            }

            var tris = new List<Index3i>();
            void AddTri(int a, int b, int c)
            {
                tris.Add(reverseOrientation ? new Index3i(a, c, b) : new Index3i(a, b, c));
            }

            // When zBot > 0, include a zero-volume pair of opposite degenerate triangles touching (0, 0, 0) so
            // originId = (0, 0, 0) is strictly outside the z = [zBot, zTop] slab (inducing realistic cancellation).
            if (!zbn.IsZero) {
                int pOrigin = AddRatPt(0, 1, 0, 1, 0, 1);
                tris.Add(new Index3i(pOrigin, pOrigin, pOrigin));
            }

            // Top (+z) and bottom (-z) strips, plus front (-y) and back (+y) strips
            for (int i = 0; i < strips; ++i) {
                // Top face (outward +z): (t0[i], t0[i+1], t1[i+1]), (t0[i], t1[i+1], t1[i])
                AddTri(t0[i], t0[i + 1], t1[i + 1]);
                AddTri(t0[i], t1[i + 1], t1[i]);
                // Bottom face (outward -z): (b0[i], b1[i+1], b0[i+1]), (b0[i], b1[i], b1[i+1])
                AddTri(b0[i], b1[i + 1], b0[i + 1]);
                AddTri(b0[i], b1[i], b1[i + 1]);
                // Front face y = 0 (outward -y): (b0[i], b0[i+1], t0[i+1]), (b0[i], t0[i+1], t0[i])
                AddTri(b0[i], b0[i + 1], t0[i + 1]);
                AddTri(b0[i], t0[i + 1], t0[i]);
                // Back face y = 1 (outward +y): (b1[i], t1[i+1], b1[i+1]), (b1[i], t1[i], t1[i+1])
                AddTri(b1[i], t1[i + 1], b1[i + 1]);
                AddTri(b1[i], t1[i], t1[i + 1]);
            }
            // Left face x = 0 (outward -x): (b0[0], t0[0], t1[0]), (b0[0], t1[0], b1[0])
            AddTri(b0[0], t0[0], t1[0]);
            AddTri(b0[0], t1[0], b1[0]);
            // Right face x = 1 (outward +x): (b0[last], b1[last], t1[last]), (b0[last], t1[last], t0[last])
            int last = nx - 1;
            AddTri(b0[last], b1[last], t1[last]);
            AddTri(b0[last], t1[last], t0[last]);

            return (arr, tris);
        }

        [Fact]
        public void TryDecideCellAbsorbableByInterval_SoundnessAndBoundaries()
        {
            double cellMaxAbs = 1.0;
            double thresh = 4.0 * UlpAt(cellMaxAbs); // 4 * 2^-52 = 2^-50
            ExactInterval unitArea = new ExactInterval(2.0, 2.0);

            // 1. Non-positive or NaN area -> -1 (not absorbable)
            Assert.Equal(-1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(1.0, 1.0), new ExactInterval(0.0, 1.0), 0, true, cellMaxAbs));
            Assert.Equal(-1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(1.0, 1.0), new ExactInterval(-1.0, 1.0), 0, true, cellMaxAbs));
            Assert.Equal(-1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(1.0, 1.0), new ExactInterval(double.NaN, 1.0), 0, true, cellMaxAbs));

            // 2. Strictly negative volume -> -1
            Assert.Equal(-1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(-2.0, -1.0), unitArea, 0, true, cellMaxAbs));

            // 3. Non-positive upper bound [0, 0] and [-1, 0] -> -1 (provably V <= 0 => not absorbable)
            Assert.Equal(-1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                ExactInterval.Of(0.0), unitArea, 0, true, cellMaxAbs));
            Assert.Equal(-1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(-1.0, 0.0), unitArea, 0, true, cellMaxAbs));

            // 4. Straddling zero [-eps, +eps] -> 0 (must fall back)
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(-1e-12, 1e-12), unitArea, 0, true, cellMaxAbs));

            // 5. Clamped exponent -> 0 (must fall back even when positive)
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(1.0, 2.0), unitArea, 0, false, cellMaxAbs));

            // 6. Thick cell (2 * V / A >> 4 * ulp) -> -1 (provably NOT absorbable)
            Assert.Equal(-1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(6.0 * 1e-6, 6.0 * 2e-6), unitArea, 0, true, cellMaxAbs));

            // 7. Thin cell (2 * V / A << 4 * ulp) -> +1 (provably absorbable)
            double smallV = 0.25 * thresh; // with A = 2.0, 2*V/A = V = 0.25 * thresh << thresh
            Assert.Equal(1, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(6.0 * smallV * 0.9, 6.0 * smallV * 1.1), unitArea, 0, true, cellMaxAbs));

            // 8. Straddling 4 * ulp (Lo < thresh < Hi) -> 0 (must fall back; kills wrong comparison side at 4*ulp)
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(6.0 * thresh * 0.9, 6.0 * thresh * 1.1), unitArea, 0, true, cellMaxAbs));

            // 9. Underflow in scale_iv / division by 6 (volIv.Lo <= 0) -> 0 (must fall back)
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(1.0, 2.0), unitArea, -1500, true, cellMaxAbs));
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(double.Epsilon, 2.0 * double.Epsilon), unitArea, 0, true, cellMaxAbs));

            // 10. NaN / +Infinity volume interval (including [smallV, +Inf] reaching thickIv.Hi == +Inf) -> 0
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(double.NegativeInfinity, double.PositiveInfinity), unitArea, 0, true, cellMaxAbs));
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(6.0 * smallV, double.PositiveInfinity), unitArea, 0, true, cellMaxAbs));
            Assert.Equal(0, ExactMeshPartition.TryDecideCellAbsorbableByInterval(
                new ExactInterval(double.NaN, double.NaN), unitArea, 0, true, cellMaxAbs));

            // 11. Pin near-threshold implication directly against master IsCellThicknessAbsorbable(enclose_rational(V)):
            // for 6*V = 6*thresh*(1 + k*2^-52), every decisive filter verdict (!= 0) must equal master's exact verdict.
            // thresh = 2^-50, so V = (2^52 + k) / 2^102 and 6*V = 6*(2^52 + k) / 2^102.
            BigInteger baseNum = BigInteger.One << 52;
            BigInteger den102 = BigInteger.One << 102;
            int sawDecidedPos = 0, sawDecidedNeg = 0, sawUndecided = 0;
            for (int k = -8; k <= 8; ++k) {
                BigInteger v6Num = 6 * (baseNum + k);
                ExactInterval v6Iv = ExactMeshPartition.enclose_rational(v6Num, den102, 0);
                ExactInterval masterVolIv = ExactMeshPartition.enclose_rational(v6Num, 6 * den102, 0);
                bool masterAbs = ExactMeshPartition.IsCellThicknessAbsorbable(1, masterVolIv, unitArea, cellMaxAbs);
                int verdict = ExactMeshPartition.TryDecideCellAbsorbableByInterval(v6Iv, unitArea, 0, true, cellMaxAbs);
                if (verdict > 0) {
                    Assert.True(masterAbs, $"k={k}: filter returned +1 but master IsCellThicknessAbsorbable returned false");
                    sawDecidedPos++;
                } else if (verdict < 0) {
                    Assert.False(masterAbs, $"k={k}: filter returned -1 but master IsCellThicknessAbsorbable returned true");
                    sawDecidedNeg++;
                } else {
                    sawUndecided++;
                }
            }
            Assert.True(sawDecidedPos > 0 && sawDecidedNeg > 0 && sawUndecided > 0,
                $"expected pos/neg/undecided across threshold sweep, got +{sawDecidedPos}/-{sawDecidedNeg}/0:{sawUndecided}");

            // 12. Subnormal scale_iv regression (#2379 exact-review N1): when volIv lands on the subnormal grid
            // (< 2^-1022) and ScaleB round-trips both ends, RN(V) on the 2^-1074 grid can round up above q*2^vShift,
            // making filter volIv.Hi == x < Up(x) = master absVHi. Guarding volIv.Lo >= 2^-1022 forces fallback (0).
            // Probe: vShift = -1100; v6Iv = [lo, hi] with fl(hi/6) = 2^30 - 2^-23, fl(lo/6) = 2^29 + 2^-23;
            // exact V = (3*2^53 - 4) / (6 * 2^1123) inside v6Iv * 2^-1100 / 6 -> RN(V) = 16s, master volIv = [15s, 17s]
            // (s = 2^-1074); sweep A = m * 2^-1030 across m = 2113..2240 (128 values fail on 05ce339cf without normal guard).
            const int subShift = -1100;
            double qLo = Math.Pow(2.0, 29) + Math.Pow(2.0, -23);
            double qHi = Math.Pow(2.0, 30) - Math.Pow(2.0, -23);
            BigInteger v6HiNum = 6 * (BigInteger.One << 53) - 8; // exact binary64: v6HiNum * 2^-23 == 6 * qHi rounded down
            double v6Lo = 6.0 * qLo;
            double v6Hi = (double)v6HiNum * Math.Pow(2.0, -23);
            Assert.Equal(qLo, v6Lo / 6.0);
            Assert.Equal(qHi, v6Hi / 6.0);
            ExactInterval subV6Iv = new ExactInterval(v6Lo, v6Hi);
            ExactInterval masterSubVolIv = ExactMeshPartition.enclose_rational(
                v6HiNum, 6 * (BigInteger.One << 23), subShift);
            double scaleA = Math.Pow(2.0, -1030);
            int subChecked = 0;
            for (int m = 2113; m <= 2240; ++m) {
                ExactInterval subAreaIv = ExactInterval.Of(m * scaleA);
                bool masterAbs = ExactMeshPartition.IsCellThicknessAbsorbable(1, masterSubVolIv, subAreaIv, cellMaxAbs);
                int verdict = ExactMeshPartition.TryDecideCellAbsorbableByInterval(subV6Iv, subAreaIv, subShift, true, cellMaxAbs);
                Assert.False(verdict > 0 && !masterAbs,
                    $"m={m}: subnormal filter returned +1 while master IsCellThicknessAbsorbable returned false");
                Assert.False(verdict < 0 && masterAbs,
                    $"m={m}: subnormal filter returned -1 while master IsCellThicknessAbsorbable returned true");
                Assert.Equal(0, verdict); // normal-range guard forces fallback on subnormal volIv
                subChecked++;
            }
            Assert.Equal(128, subChecked);
        }

        [Fact]
        public void EvaluateCellVolumeAndArea_EmptyAndDegenerateTriangles_ReturnFalseWithoutIntervalDecision()
        {
            // Direct regression for empty outwardTris and normExp == long.MinValue (all vertices equal to originId,
            // killing M20 where normExp == long.MinValue returns true).
            var mesh = new DMesh3();
            int v0 = mesh.AppendVertex(new Vector3d(1.0, 2.0, 3.0));
            int v1 = mesh.AppendVertex(new Vector3d(2.0, 2.0, 3.0));
            int v2 = mesh.AppendVertex(new Vector3d(1.0, 3.0, 3.0));
            mesh.AppendTriangle(v0, v1, v2);
            var arr = new ExactMeshArrangement(new List<DMesh3> { mesh });
            arr.Compute();
            int pid = 0;

            // Empty list
            Assert.False(ExactMeshPartition.EvaluateCellVolumeAndArea(
                arr, new List<Index3i>(), 3.0, forceExact: false, out bool decidedEmpty));
            Assert.False(decidedEmpty);

            // Fully degenerate triangle list (all three vertex ids identical -> every diff is zero -> normExp == long.MinValue)
            var degen = new List<Index3i> { new Index3i(pid, pid, pid) };
            Assert.False(ExactMeshPartition.EvaluateCellVolumeAndArea(
                arr, degen, 3.0, forceExact: false, out bool decidedDegen));
            Assert.False(decidedDegen);
            Assert.False(ExactMeshPartition.EvaluateCellVolumeAndArea(
                arr, degen, 3.0, forceExact: true, out bool decidedDegenExact));
            Assert.False(decidedDegenExact);
        }

        [Fact]
        public void StraddlingCells_FallBackToBalancedExactSum_AndMatchForcedExact()
        {
            double cellMaxAbs = 1.0;

            // A. Exact-cancellation cells straddling zero (z in [1, 1 + 1/(2^80+1)] with origin at (0,0,0)):
            // Bottom (-1) and top (+1 + 2^-80) cancel in ExactInterval, so v6Iv MUST straddle 0 -> decidedByInterval == false
            // -> balanced ExactRational.Sum runs at BOTH EvaluateCellVolumeAndArea and compute_unrounded_shell_volume_sign.
            BigInteger tinyDen = (BigInteger.One << 80) + 1;
            foreach (var (hNum, reverse, expectedSign, expectedAbsorb) in new[] {
                (BigInteger.One, false, 1, true),   // tiny positive volume -> sign +1, absorbable true
                (BigInteger.One, true, -1, false),  // reversed -> sign -1, absorbable false
                (BigInteger.Zero, false, 0, false), // exact zero volume -> sign 0, absorbable false
            }) {
                var (arr, tris) = BuildExactRationalBox(hNum, tinyDen, strips: 5, reverseOrientation: reverse,
                    zBotNum: BigInteger.One, zBotDen: BigInteger.One);
                // 5 strips => 5*8 + 4 = 44 triangles, distinct prime denominators on interior strip vertices
                bool fastAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: false, out bool decidedByIv);
                bool exactAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: true, out bool exactDecidedByIv);

                Assert.False(decidedByIv, $"h={hNum} rev={reverse}: expected ExactInterval to straddle 0 and trigger fallback");
                Assert.False(exactDecidedByIv);
                Assert.Equal(expectedAbsorb, fastAbs);
                Assert.Equal(exactAbs, fastAbs);

                // Also test Site 2: ExactMeshPartitionCoupledRounding.compute_unrounded_shell_volume_sign
                int fastShellSign = ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: false);
                int exactShellSign = ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: true);
                Assert.Equal(expectedSign, fastShellSign);
                Assert.Equal(exactShellSign, fastShellSign);
            }

            // B. Cells whose ExactInterval thickness straddles 4 * ulp(1.0) = 2^-50 with v6Iv.Lo > 0:
            // With zBot = 1/32, bottom/top cancellation gives v6Iv half-width ~ 0.1 * 6 * 2^-50 so v6Iv.Lo > 0
            // (passing the sign check) while thickIv straddles 4 * ulp(1.0) = 2^-50:
            // one cell has exact 2*V/A < thresh (absorbable == true) and one has exact 2*V/A > thresh (absorbable == false).
            BigInteger baseDen = BigInteger.One << 50; // 1 / baseDen == thresh == 2^-50
            BigInteger oneBelowNum = 255;              // (255/256) * 2^-50 -> 2V/A < thresh -> true
            BigInteger oneBelowDen = baseDen << 8;
            BigInteger oneAboveNum = 257;              // (257/256) * 2^-50 -> 2V/A > thresh -> false
            BigInteger oneAboveDen = baseDen << 8;

            foreach (var (hNum, hDen, expectedAbsorb) in new[] {
                (oneBelowNum, oneBelowDen, true),
                (oneAboveNum, oneAboveDen, false),
            }) {
                var (arr, tris) = BuildExactRationalBox(hNum, hDen, strips: 4,
                    zBotNum: BigInteger.One, zBotDen: new BigInteger(32));
                bool fastAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: false, out bool decidedByIv);
                bool exactAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: true, out _);

                Assert.False(decidedByIv, $"expected 4*ulp boundary cell (expectedAbsorb={expectedAbsorb}) to fall back to exact");
                Assert.Equal(expectedAbsorb, fastAbs);
                Assert.Equal(exactAbs, fastAbs);
                Assert.Equal(1, ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: false));
                Assert.Equal(1, ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: true));
            }

            // C. Non-straddling positive thick, positive thin (dyadic), and negative exterior cells:
            // Lever 1 MUST decide them without fallback, and match forced-exact.
            foreach (var (hNum, hDen, reverse, expectedAbsorb, expectedSign) in new[] {
                (BigInteger.One, BigInteger.One, false, false, 1),          // unit cube: thick -> false
                (BigInteger.One, BigInteger.One, true, false, -1),          // reversed unit cube -> false
                (BigInteger.One, BigInteger.One << 10, false, false, 1),    // h = 2^-10 >> 4*ulp -> false
                (BigInteger.One, BigInteger.One << 52, false, true, 1),     // h = 2^-52 = 1 ulp (zBot=0) -> thin absorbable -> true
            }) {
                var (arr, tris) = BuildExactRationalBox(hNum, hDen, strips: 3, reverseOrientation: reverse);
                bool fastAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: false, out bool decidedByIv);
                bool exactAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: true, out _);

                Assert.True(decidedByIv, $"h={hNum}/{hDen} rev={reverse}: expected ExactInterval fast-path");
                Assert.Equal(expectedAbsorb, fastAbs);
                Assert.Equal(exactAbs, fastAbs);
                Assert.Equal(expectedSign, ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: false));
                Assert.Equal(expectedSign, ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: true));
            }
        }

        [Fact]
        public void BalancedExactRationalSum_OddTermCount_DroppingLastTermFlipsSign()
        {
            // Kills any mutant that drops a term (including the odd tail element in ExactRational.Sum or off-by-one loop)
            // in BOTH EvaluateCellVolumeAndArea and compute_unrounded_shell_volume_sign:
            // Build an exact-cancellation list of 5 nonzero triangles (odd count!) whose first 4 triangles sum to
            // a tiny negative volume and whose 5th triangle adds a slightly larger positive volume so the true sum
            // is strictly positive (+1), while ExactInterval straddles 0.
            var seed = new DMesh3();
            int s0 = seed.AppendVertex(new Vector3d(0, 0, 0));
            int s1 = seed.AppendVertex(new Vector3d(1, 0, 0));
            int s2 = seed.AppendVertex(new Vector3d(0, 1, 0));
            seed.AppendTriangle(s0, s1, s2);
            var arr = new ExactMeshArrangement(new List<DMesh3> { seed });
            arr.Compute();

            int negScale = -arr.ScaleExp;
            BigInteger gs = negScale >= 0 ? (BigInteger.One << negScale) : BigInteger.One;
            BigInteger inv = negScale < 0 ? (BigInteger.One << -negScale) : BigInteger.One;
            BigInteger cx = arr.Center[0], cy = arr.Center[1], cz = arr.Center[2];

            int AddPt(BigInteger xn, BigInteger xd, BigInteger yn, BigInteger yd, BigInteger zn, BigInteger zd)
            {
                BigInteger w = xd * yd * zd * inv;
                return arr.AddPoint(ExactPoint3.Create(
                    xn * yd * zd * gs - cx * w,
                    yn * xd * zd * gs - cy * w,
                    zn * xd * yd * gs - cz * w, w));
            }

            // Origin o = (0, 0, 0). Every vertex has x, y, z >= 0 so ComparePoints guarantees originId == pO.
            // Triangle (pX, pY, (0,0,z)) contributes det = +z; reversed (pY, pX, (0,0,z)) contributes det = -z.
            // First include an exact O(1) canceling pair (+4/3, -4/3): since 4/3 is not dyadic, ExactInterval
            // widens to [-O(2^-52), +O(2^-52)], forcing the ExactRational.Sum fallback on the 7 nonzero terms (odd count!).
            // Choose 5 distinct prime-denominator z_k values near 2^-80:
            // first 4 (reversed winding) sum to -(1/3 + 1/5 + 1/7 + 1/11) * 2^-80 = -(887/1155) * 2^-80,
            // 5th (positive winding) adds +(10/13) * 2^-80 = +(11550/15015) * 2^-80;
            // exact total = +19/15015 * 2^-80 > 0.
            // Dropping the 7th (odd tail) term flips the exact sign from +1 to -1!
            int pO = AddPt(0, 1, 0, 1, 0, 1);
            int pX = AddPt(1, 1, 0, 1, 0, 1);
            int pY = AddPt(0, 1, 1, 1, 0, 1);
            int pZ = AddPt(0, 1, 0, 1, 4, 3);
            BigInteger shift80 = BigInteger.One << 80;
            int c1 = AddPt(0, 1, 0, 1, 1, 3 * shift80);
            int c2 = AddPt(0, 1, 0, 1, 1, 5 * shift80);
            int c3 = AddPt(0, 1, 0, 1, 1, 7 * shift80);
            int c4 = AddPt(0, 1, 0, 1, 1, 11 * shift80);
            int c5 = AddPt(0, 1, 0, 1, 10, 13 * shift80);

            var tris = new List<Index3i> {
                new Index3i(pO, pX, pY), // det = 0 (origin anchor; strictly minimum point)
                new Index3i(pX, pY, pZ), // det = +4/3
                new Index3i(pY, pX, pZ), // det = -4/3 (exact cancel; widens ExactInterval across 0)
                new Index3i(pY, pX, c1), // det = -1/3 * 2^-80
                new Index3i(pY, pX, c2), // det = -1/5 * 2^-80
                new Index3i(pY, pX, c3), // det = -1/7 * 2^-80
                new Index3i(pY, pX, c4), // det = -1/11 * 2^-80
                new Index3i(pX, pY, c5), // det = +10/13 * 2^-80 (7th nonzero term flips sum to +19/15015 * 2^-80 > 0)
            };

            bool fastAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                arr, tris, cellMaxAbs: 1.0, forceExact: false, out bool decidedByIv);
            bool exactAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                arr, tris, cellMaxAbs: 1.0, forceExact: true, out _);

            Assert.False(decidedByIv);
            Assert.True(fastAbs);
            Assert.Equal(exactAbs, fastAbs);

            Assert.Equal(1, ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: false));
            Assert.Equal(1, ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: true));
        }

        [Fact]
        public void WaferPrisms_S12_FastEqualsForcedExact_BitIdentical()
        {
            DMesh3[] pair = MakeOneUlpWaferPrisms(12);
            ExactMeshPartition fast = RunPartition(pair, forceExact: false);
            ExactMeshPartition forced = RunPartition(pair, forceExact: true);

            AssertEveryMaterialClean(fast, "wafer_s12_fast");

            Assert.True(fast.AbsorbedCells.Count >= 2, $"expected >= 2 absorbed wafer cells, got {fast.AbsorbedCells.Count}");
            Assert.True(fast.CellVolumeIntervalDecided > 0, "expected Lever 1 ExactInterval fast-path to decide cells");
            Assert.Equal(0, fast.CellVolumeExactFallback);
            Assert.Equal(0, forced.CellVolumeIntervalDecided);
            Assert.Equal(fast.CellVolumeIntervalDecided, forced.CellVolumeExactFallback);
            Assert.Equal(ComplexHash(forced), ComplexHash(fast));
        }

        [Fact]
        public void WaferPrisms_S48_AllCells_FastEqualsForcedExact_IdenticalVerdicts()
        {
            // Builds the exact arrangement + 3D cell decomposition of the 48-slice tilted UTM 1-ulp wafer prisms
            // (exterior ~592 pieces, two ~492-piece 1-ulp wafer cells, and bulk interior cell) and checks that
            // Lever 1 (ExactInterval fast-path) matches Lever 2 (forced balanced ExactRational.Sum) on EVERY cell
            // for both EvaluateCellVolumeAndArea and compute_unrounded_shell_volume_sign, without paying policy_r2 twice.
            DMesh3[] pair = MakeOneUlpWaferPrisms(48);
            var arr = new ExactMeshArrangement(pair.Select(m => new DMesh3(m)).ToList());
            arr.Compute();

            var outTris = arr.Output;
            var allTris = new List<Index3i>(outTris.Count);
            for (int i = 0; i < outTris.Count; ++i) {
                var ot = outTris[i];
                allTris.Add(new Index3i(ot.A, ot.B, ot.C));
            }
            ExactMeshCells cells = ExactMeshCells.Build(arr, allTris, null, new bool[allTris.Count]);
            Assert.True(cells.CellCount >= 4, $"expected >= 4 cells (exterior + interior + 2 wafers), got {cells.CellCount}");

            var cellOutwardTris = new List<Index3i>[cells.CellCount];
            for (int c = 0; c < cells.CellCount; ++c)
                cellOutwardTris[c] = new List<Index3i>();
            for (int k = 0; k < allTris.Count; ++k) {
                int cf = cells.Cell[2 * k];
                int cb = cells.Cell[2 * k + 1];
                if (cf == cb) continue;
                Index3i t = allTris[k];
                cellOutwardTris[cb].Add(t);
                cellOutwardTris[cf].Add(new Index3i(t.a, t.c, t.b));
            }

            int absorbableCount = 0;
            int exteriorCount = 0;
            int bulkPositiveCount = 0;
            int maxPieceCount = 0;
            for (int c = 0; c < cells.CellCount; ++c) {
                List<Index3i> tris = cellOutwardTris[c];
                if (tris.Count == 0) continue;
                if (tris.Count > maxPieceCount) maxPieceCount = tris.Count;

                var cellPts = new List<int>();
                var seen = new HashSet<int>();
                for (int k = 0; k < tris.Count; ++k) {
                    Index3i t = tris[k];
                    if (seen.Add(t.a)) cellPts.Add(t.a);
                    if (seen.Add(t.b)) cellPts.Add(t.b);
                    if (seen.Add(t.c)) cellPts.Add(t.c);
                }
                Vector3d[] rPts = arr.PointsToVectors(cellPts);
                double cellMaxAbs = 0.0;
                for (int k = 0; k < rPts.Length; ++k) {
                    Vector3d p = rPts[k];
                    double m = Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
                    if (m > cellMaxAbs) cellMaxAbs = m;
                }

                bool fastAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: false, out bool decidedByIv);
                bool exactAbs = ExactMeshPartition.EvaluateCellVolumeAndArea(
                    arr, tris, cellMaxAbs, forceExact: true, out bool exactDecidedByIv);

                Assert.True(decidedByIv, $"s48 cell {c} ({tris.Count} pieces): expected ExactInterval fast-path");
                Assert.False(exactDecidedByIv);
                Assert.Equal(exactAbs, fastAbs);

                int fastShellSign = ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: false);
                int exactShellSign = ExactMeshPartition.compute_unrounded_shell_volume_sign(arr, tris, forceExact: true);
                Assert.Equal(exactShellSign, fastShellSign);

                if (fastAbs) absorbableCount++;
                if (fastShellSign < 0) exteriorCount++;
                if (fastShellSign > 0 && !fastAbs) bulkPositiveCount++;
            }

            Assert.True(maxPieceCount >= 400, $"expected s48 cells with >= 400 pieces, got {maxPieceCount}");
            Assert.True(absorbableCount >= 2, $"expected >= 2 absorbable s48 wafer cells, got {absorbableCount}");
            Assert.Equal(1, exteriorCount);
            Assert.True(bulkPositiveCount >= 1, $"expected >= 1 non-absorbable bulk cell, got {bulkPositiveCount}");
        }

        static DMesh3 MakeTetrahedron(Vector3d ctr, double scale, Vector3d shift)
        {
            var m = new DMesh3();
            int v0 = m.AppendVertex(ctr + shift + scale * new Vector3d(1, 1, 1));
            int v1 = m.AppendVertex(ctr + shift + scale * new Vector3d(1, -1, -1));
            int v2 = m.AppendVertex(ctr + shift + scale * new Vector3d(-1, 1, -1));
            int v3 = m.AppendVertex(ctr + shift + scale * new Vector3d(-1, -1, 1));
            m.AppendTriangle(v0, v1, v2);
            m.AppendTriangle(v0, v3, v1);
            m.AppendTriangle(v0, v2, v3);
            m.AppendTriangle(v1, v3, v2);
            return m;
        }

        static readonly Lazy<(DMesh3[] BasePair, int[] MaterialIds, Dictionary<int, DMesh3> Materials)> SimilarityPlainCache =
            new Lazy<(DMesh3[], int[], Dictionary<int, DMesh3>)>(() => {
                Vector3d ctr = new Vector3d(16.0, -8.0, 4.0);
                double ux = UlpAt(ctr.x);
                DMesh3[] basePair = new[] {
                    MakeTetrahedron(ctr, 2.0, Vector3d.Zero),
                    MakeTetrahedron(ctr, 2.0, new Vector3d(ux, 0.0, 0.0))
                };
                ExactMeshPartition plain = RunPartition(basePair, forceExact: false);
                var mats = new Dictionary<int, DMesh3>();
                foreach (int m in plain.MaterialIds)
                    mats[m] = plain.ExtractMaterial(m);
                return (basePair, plain.MaterialIds, mats);
            });

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void WaferTetrahedra_SimilarityAll_2kBitForBit_AndFastMatchesForcedExact(string name)
        {
            Similarity sim = Similarity.ByName(name);
            var baseline = SimilarityPlainCache.Value;
            DMesh3[] tPair = new[] {
                Invariance.Transformed(baseline.BasePair[0], sim),
                Invariance.Transformed(baseline.BasePair[1], sim)
            };

            ExactMeshPartition fast = RunPartition(tPair, forceExact: false);
            ExactMeshPartition forced = RunPartition(tPair, forceExact: true);
            AssertEveryMaterialClean(fast, $"sim={name}_fast");
            Assert.Equal(ComplexHash(forced), ComplexHash(fast));

            if (sim.IsExact) {
                Assert.True(fast.AbsorbedCells.Count >= 2, $"sim={name}: expected >= 2 absorbed wafer cells");
                Assert.True(fast.CellVolumeIntervalDecided > 0, $"sim={name}: expected ExactInterval fast-path");
                Assert.Equal(baseline.MaterialIds, fast.MaterialIds);
                foreach (int m in baseline.MaterialIds) {
                    DMesh3 back = Invariance.MappedBack(fast.ExtractMaterial(m), sim);
                    Assert.Equal("", Invariance.Difference(baseline.Materials[m], back));
                }
            }
        }

        [Fact]
        public void PartitionReuse_ComputeTwice_ResetsCountersAndMatchesFreshBitForBit()
        {
            Vector3d ctr = new Vector3d(16.0, -8.0, 4.0);
            double ux = UlpAt(ctr.x);
            DMesh3[] pair = new[] {
                MakeTetrahedron(ctr, 2.0, Vector3d.Zero),
                MakeTetrahedron(ctr, 2.0, new Vector3d(ux, 0.0, 0.0))
            };
            ExactMeshPartition fresh = RunPartition(pair, forceExact: false);
            string expectedHash = ComplexHash(fresh);

            var reusable = new ExactMeshPartition(pair.Select(m => new DMesh3(m)).ToList()) {
                Rule = PartitionMaterialRule.ExactOccupancyMask,
                SafeRounding = true,
                StrictRounding = true,
                AbsorbThinCells = true,
                SimplifyFlatRegions = false,
                ForceExactCellVolume = false
            };
            Assert.True(reusable.Compute(), reusable.Error);
            int ivCount1 = reusable.CellVolumeIntervalDecided;
            int fbCount1 = reusable.CellVolumeExactFallback;
            Assert.True(ivCount1 > 0);
            Assert.Equal(expectedHash, ComplexHash(reusable));

            // Second Compute() with ForceExactCellVolume = true: counters reset, all cells use exact fallback, hash identical.
            reusable.ForceExactCellVolume = true;
            Assert.True(reusable.Compute(), reusable.Error);
            Assert.Equal(0, reusable.CellVolumeIntervalDecided);
            Assert.Equal(ivCount1 + fbCount1, reusable.CellVolumeExactFallback);
            Assert.Equal(expectedHash, ComplexHash(reusable));

            // Third Compute() back to fast mode: counters reset cleanly to the exact first-run split, hash identical.
            reusable.ForceExactCellVolume = false;
            Assert.True(reusable.Compute(), reusable.Error);
            Assert.Equal(ivCount1, reusable.CellVolumeIntervalDecided);
            Assert.Equal(fbCount1, reusable.CellVolumeExactFallback);
            Assert.Equal(expectedHash, ComplexHash(reusable));
        }
    }
}
