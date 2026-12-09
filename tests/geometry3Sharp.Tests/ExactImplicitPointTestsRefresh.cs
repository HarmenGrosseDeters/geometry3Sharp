using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Security.Cryptography;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Tests for ExactMeshArrangement monotonic approx / approxErr refresh from already-materialized
    /// exact points at the end of merge_points (#1047 Lever 2):
    /// - direct FixedPoint3 to double conversion bit-identical to ExactPoint3.ApproxVector3d (#2333)
    /// - derived error bound for W == 1, W > 1, subnormal / zero, huge finite, and overflowed coordinates
    /// - strict radius monotonicity (only updates when e &lt; curErr; skips when e &gt;= oldErr or non-finite)
    /// - 42327-class nearly-coplanar flat-wall case (fails on base without refresh) covering W == 1 and W > 1
    ///   in both FixedPoint3 (r > 0) and ExactBox (r < 0) paths, plus second merge_points() crossing refresh
    /// - generic mesh where refresh skips unmaterialized points
    /// - dyadic (no-trig) golden master hash pins, Similarity.All() (2^k bit-for-bit), reuse, and parallel == serial determinism.
    /// </summary>
    public class ExactImplicitPointTestsRefresh
    {
        const double U = 2.220446049250313e-16; // 2^-52

        // Bit-exact canonical mesh hash (vertex count, vertex ids + exact IEEE bits, triangle count, triangle ids + corners).
        static string MeshHash(DMesh3 mesh)
        {
            using (var sha = SHA256.Create()) {
                var buf = new List<byte>(mesh.VertexCount * 28 + mesh.TriangleCount * 16 + 16);
                void AddInt(int v) => buf.AddRange(BitConverter.GetBytes(v));
                void AddDouble(double d) => buf.AddRange(BitConverter.GetBytes(BitConverter.DoubleToInt64Bits(d + 0.0)));
                AddInt(mesh.VertexCount);
                foreach (int vid in mesh.VertexIndices()) {
                    AddInt(vid);
                    Vector3d v = mesh.GetVertex(vid);
                    AddDouble(v.x);
                    AddDouble(v.y);
                    AddDouble(v.z);
                }
                AddInt(mesh.TriangleCount);
                foreach (int tid in mesh.TriangleIndices()) {
                    AddInt(tid);
                    Index3i t = mesh.GetTriangle(tid);
                    AddInt(t.a);
                    AddInt(t.b);
                    AddInt(t.c);
                }
                byte[] hash = sha.ComputeHash(buf.ToArray());
                return BitConverter.ToString(hash).Replace("-", "");
            }
        }

        // Exact |a_k - x_k / W| <= e verification in BigInteger arithmetic (no rounding of the check).
        static BigInteger Scaled(double v, int exp)
        {
            BigInteger m;
            int e;
            ExactPoint3.Decompose(v, out m, out e);
            return m.IsZero ? BigInteger.Zero : (m << (e - exp));
        }

        static void AssertPointWithinBound(ExactPoint3 x, Vector3d a, double e, string label)
        {
            Assert.True(e >= 0 && double.IsInfinity(e) == false && double.IsNaN(e) == false, $"{label}: invalid bound {e}");
            for (int k = 0; k < 3; ++k) {
                const int exp = -1100;
                BigInteger lhs = BigInteger.Abs(Scaled(a[k], exp) * x.W - (x[k] << -exp));
                BigInteger rhs = Scaled(e, exp) * x.W;
                Assert.True(lhs <= rhs, $"{label} axis {k}: |{a[k]} - exact| > {e}");
            }
        }

        static double MaxAbs(Vector3d a)
        {
            return Math.Max(Math.Abs(a.x), Math.Max(Math.Abs(a.y), Math.Abs(a.z)));
        }

        // 42327-class procedural case built strictly from exact dyadic arithmetic (no libm trig, so inputs and
        // golden hashes are bit-identical across Windows/Linux/ARM64): two subdivided boxes whose faces are tilted
        // by ~2^-44 (~5.7e-14) and shifted in-plane, producing EdgePlane intersections where |sp| < esp
        // (segment_point clamps dt = 1, leaving approxErr ~ |Q - P|), while merge_points() materializes exactRef.
        static DMesh3[] MakeDyadicNearlyCoplanarWallPair()
        {
            var a = new GridBox3Generator {
                Box = new Box3d(new Vector3d(10.0, -5.0, 3.0), new Vector3d(4.0, 3.0, 2.0)),
                EdgeVertices = 4
            }.Generate().MakeDMesh();
            var b = new DMesh3(a);
            double eps1 = ExactPoint3.ScaleB(1.0, -44);
            double eps2 = ExactPoint3.ScaleB(1.0, -45);
            foreach (int vid in b.VertexIndices()) {
                Vector3d v = b.GetVertex(vid);
                double dx = v.x - 10.0, dy = v.y + 5.0, dz = v.z - 3.0;
                b.SetVertex(vid, new Vector3d(
                    v.x + 0.75 + eps1 * dz,
                    v.y - 0.5 + eps2 * dx,
                    v.z + eps1 * dx - eps2 * dy));
            }
            return new[] { a, b };
        }

        // Generic well-conditioned binary pair built strictly from exact dyadic coordinates (no libm trig):
        // unit box + second box transformed by the exact dyadic orthogonal-scaled matrix
        // (1/8) * [[6, -3, 2], [2, 6, -3], [-3, 2, 6]] (det = 343/512 > 0). Almost no point materializes
        // exactRef during merge_points(), so the refresh pass skips them.
        static DMesh3[] MakeDyadicGenericBoxPair()
        {
            var a = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            var b = new GridBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(0.875, 0.75, 0.625)),
                EdgeVertices = 3
            }.Generate().MakeDMesh();
            foreach (int vid in b.VertexIndices()) {
                Vector3d v = b.GetVertex(vid);
                double nx = (6.0 * v.x - 3.0 * v.y + 2.0 * v.z) * 0.125 + 0.625;
                double ny = (2.0 * v.x + 6.0 * v.y - 3.0 * v.z) * 0.125 + 0.375;
                double nz = (-3.0 * v.x + 2.0 * v.y + 6.0 * v.z) * 0.125 + 0.25;
                b.SetVertex(vid, new Vector3d(nx, ny, nz));
            }
            return new[] { a, b };
        }

        // Minimal dyadic pair with an EdgePlane intersection that lands on an exact integer grid point (W == 1)
        // while its edge is nearly parallel to the triangle plane (|sp| < esp -> dt = 1 -> loose approxErr),
        // exercising the W == 1 branch inside refresh_approx_from_exact for both FixedPoint3 and ExactBox.
        static List<DMesh3> MakeWIsOneStaleEdgePlaneMeshes()
        {
            // 1 ulp(100.0) = 2^-46, so 100.0 +- eps are exact distinct IEEE doubles; far triangle at z = -1000
            // puts the z = 100 plane ~550 units from Center, giving esp ~ 25*|N| >> |sp| = |N| -> dt = 1.
            double eps = ExactPoint3.ScaleB(1.0, -46);
            var m0 = new DMesh3();
            int a0 = m0.AppendVertex(new Vector3d(100.0, 100.0, 100.0));
            int a1 = m0.AppendVertex(new Vector3d(104.0, 100.0, 100.0));
            int a2 = m0.AppendVertex(new Vector3d(100.0, 104.0, 100.0));
            m0.AppendTriangle(a0, a1, a2);
            int o0 = m0.AppendVertex(new Vector3d(0.0, 0.0, -1000.0));
            int o1 = m0.AppendVertex(new Vector3d(1.0, 0.0, -1000.0));
            int o2 = m0.AppendVertex(new Vector3d(0.0, 1.0, -1000.0));
            m0.AppendTriangle(o0, o1, o2);

            // Mesh 1: triangle whose edge (101, 101, 100 - eps) -> (103, 101, 100 + eps) crosses z = 100
            // at the exact integer grid midpoint (102, 101, 100) (W == 1 in reduced canonical form).
            // Because |sp| = |sq| ~ eps * |N| << 3*U*|N|*|P|, segment_point sets dt = 1 and approxErr ~ 2.0,
            // so its order-key interval overlaps other points in merge_points() and materializes exactRef.
            var m1 = new DMesh3();
            int b0 = m1.AppendVertex(new Vector3d(101.0, 101.0, 100.0 - eps));
            int b1 = m1.AppendVertex(new Vector3d(103.0, 101.0, 100.0 + eps));
            int b2 = m1.AppendVertex(new Vector3d(102.0, 102.0, 100.0 + 2.0 * eps));
            m1.AppendTriangle(b0, b1, b2);
            return new List<DMesh3> { m0, m1 };
        }

        static ExactMeshBoolean RunBoolean(DMesh3 a, DMesh3 b, Ops op, bool safeRounding = true)
        {
            var boolOp = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                SafeRounding = safeRounding
            };
            boolOp.Compute();
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, boolOp.Status);
            Assert.NotNull(boolOp.Result);
            Assert.True(Invariance.AllFinite(boolOp.Result));
            return boolOp;
        }

        static (Vector3d approx, double err)[] SnapshotCanonicalApprox(ExactMeshArrangement arr)
        {
            var ids = new List<int>();
            for (int id = 0; id < arr.PointCount; ++id)
                if (arr.Canonical(id) == id)
                    ids.Add(id);
            ids.Sort(arr.ComparePoints);
            return ids.Select(id => (arr.Approx(id), arr.ApproxError(id))).ToArray();
        }

        static void AssertSnapshotsBitIdentical((Vector3d approx, double err)[] expected, (Vector3d approx, double err)[] actual)
        {
            Assert.Equal(expected.Length, actual.Length);
            for (int i = 0; i < expected.Length; ++i) {
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected[i].approx.x), BitConverter.DoubleToInt64Bits(actual[i].approx.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected[i].approx.y), BitConverter.DoubleToInt64Bits(actual[i].approx.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected[i].approx.z), BitConverter.DoubleToInt64Bits(actual[i].approx.z));
                Assert.Equal(BitConverter.DoubleToInt64Bits(expected[i].err), BitConverter.DoubleToInt64Bits(actual[i].err));
            }
        }

        [Fact]
        public void FixedApprox_MatchesExactPoint3ApproxVector3d_BitForBit()
        {
            var cases = new[] {
                // W == 1 exact double (IsDouble == true)
                ExactPoint3.FromInteger(new BigInteger(42), new BigInteger(-1337), BigInteger.Zero),
                // W == 1 beyond 53 bits (tests #2333 roundTiesToEven ties to even/odd)
                ExactPoint3.FromInteger((BigInteger.One << 120) + (BigInteger.One << 66), -((BigInteger.One << 180) + (BigInteger.One << 126) + 1), (BigInteger.One << 200) - 1),
                // W > 1 small and multi-limb rationals (distinct axes, negative and positive)
                ExactPoint3.Create(new BigInteger(1), new BigInteger(-2), new BigInteger(3), new BigInteger(7)),
                ExactPoint3.Create(
                    (BigInteger.One << 210) + 123456789,
                    -((BigInteger.One << 140) + 987654321),
                    (BigInteger.One << 70) + 55555,
                    (BigInteger.One << 190) + 7777777),
                // Near the 2^255 - 1 FixedPoint3 boundary with W > 1 and zero component
                ExactPoint3.Create(
                    (BigInteger.One << 254) - 17,
                    BigInteger.Zero,
                    -((BigInteger.One << 254) - 31),
                    (BigInteger.One << 253) + 13),
            };

            foreach (ExactPoint3 ep in cases) {
                FixedPoint3 f;
                Assert.True(FixedPoint3.TryCreate(ep, out f));
                bool wIsOne;
                Vector3d got = ExactMeshArrangement.approx_of(ref f, out wIsOne);
                Assert.Equal(ep.W.IsOne, wIsOne);
                Vector3d want = ep.ApproxVector3d();
                Assert.Equal(BitConverter.DoubleToInt64Bits(want.x), BitConverter.DoubleToInt64Bits(got.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(want.y), BitConverter.DoubleToInt64Bits(got.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(want.z), BitConverter.DoubleToInt64Bits(got.z));
                double err = ExactMeshArrangement.exact_approx_error(got, wIsOne);
                AssertPointWithinBound(ep, got, err, ep.ToString());
            }

            // N1 (B3 mutant: f.WIsOne -> f.IsDouble): W == 1 with X = 2^60 + 1 is NOT IsDouble, yet W == 1 still
            // yields wIsOne == true and err == 1 * U * max_abs(a) + Tiny (not 4 * U).
            ExactPoint3 bigW1 = ExactPoint3.FromInteger((BigInteger.One << 60) + 1, BigInteger.Zero, BigInteger.Zero);
            FixedPoint3 fBigW1;
            Assert.True(FixedPoint3.TryCreate(bigW1, out fBigW1));
            Assert.True(fBigW1.WIsOne);
            Assert.False(fBigW1.IsDouble);
            bool bigWIsOne;
            Vector3d bigA = ExactMeshArrangement.approx_of(ref fBigW1, out bigWIsOne);
            Assert.True(bigWIsOne);
            double bigErr = ExactMeshArrangement.exact_approx_error(bigA, bigWIsOne);
            double expectedBigErr = 1.0 * U * MaxAbs(bigA) + ExactMeshArrangement.Tiny;
            Assert.Equal(expectedBigErr, bigErr);
            AssertPointWithinBound(bigW1, bigA, bigErr, "W==1 X=2^60+1");
            Vector3d curBigA = Vector3d.Zero;
            double curBigE = 1e6;
            Assert.True(ExactMeshArrangement.try_tighten_approx(ref curBigA, ref curBigE, bigA, bigWIsOne));
            Assert.Equal(expectedBigErr, curBigE);
        }

        [Fact]
        public void ExactApproxError_And_TryTighten_DeriveBoundAndEnforceMonotonicity()
        {
            // Exact formula checks for W == 1 and W > 1 (kills constant and operator mutants)
            var a = new Vector3d(-3.0, 16.0, 2.0);
            Assert.Equal(1.0 * U * 16.0 + ExactMeshArrangement.Tiny, ExactMeshArrangement.exact_approx_error(a, true));
            Assert.Equal(4.0 * U * 16.0 + ExactMeshArrangement.Tiny, ExactMeshArrangement.exact_approx_error(a, false));

            // Zero and subnormal coordinates: Tiny dominates (2^-1075 << 1e-300)
            Assert.Equal(ExactMeshArrangement.Tiny, ExactMeshArrangement.exact_approx_error(Vector3d.Zero, true));
            Assert.Equal(ExactMeshArrangement.Tiny, ExactMeshArrangement.exact_approx_error(Vector3d.Zero, false));
            ExactPoint3 subnormal = ExactPoint3.Create(BigInteger.One, -BigInteger.One, BigInteger.Zero, BigInteger.One << 1075);
            Vector3d subA = subnormal.ApproxVector3d();
            double subE = ExactMeshArrangement.exact_approx_error(subA, subnormal.W.IsOne);
            Assert.True(subE >= ExactMeshArrangement.Tiny);
            AssertPointWithinBound(subnormal, subA, subE, "subnormal 2^-1075");

            ExactPoint3 subnormalMid = ExactPoint3.Create(BigInteger.One, new BigInteger(3), BigInteger.Zero, BigInteger.One << 1050);
            Vector3d subMidA = subnormalMid.ApproxVector3d();
            double subMidE = ExactMeshArrangement.exact_approx_error(subMidA, subnormalMid.W.IsOne);
            AssertPointWithinBound(subnormalMid, subMidA, subMidE, "subnormal 2^-1050");

            // Huge finite coordinates: 4 * U * double.MaxValue (~1.6e293) + Tiny is finite and tightens +Infinity
            var huge = new Vector3d(double.MaxValue, -double.MaxValue, double.MaxValue);
            double hugeE = ExactMeshArrangement.exact_approx_error(huge, false);
            Assert.True(hugeE > 0 && double.IsInfinity(hugeE) == false && double.IsNaN(hugeE) == false);
            Vector3d curA = Vector3d.Zero;
            double curE = double.PositiveInfinity;
            Assert.True(ExactMeshArrangement.try_tighten_approx(ref curA, ref curE, huge, false));
            Assert.Equal(huge, curA);
            Assert.Equal(hugeE, curE);

            // Overflowed / NaN coordinates must never overwrite finite or infinite state
            foreach (Vector3d bad in new[] {
                new Vector3d(double.PositiveInfinity, 0, 0),
                new Vector3d(0, double.NegativeInfinity, 1),
                new Vector3d(1, 2, double.NaN)
            }) {
                Vector3d origA = new Vector3d(1, 2, 3);
                double origE = 10.0;
                Assert.False(ExactMeshArrangement.try_tighten_approx(ref origA, ref origE, bad, false));
                Assert.Equal(new Vector3d(1, 2, 3), origA);
                Assert.Equal(10.0, origE);

                double infE = double.PositiveInfinity;
                Assert.False(ExactMeshArrangement.try_tighten_approx(ref origA, ref infE, bad, false));
                Assert.Equal(new Vector3d(1, 2, 3), origA);
                Assert.Equal(double.PositiveInfinity, infE);
            }

            // Strict monotonicity: equal bound (e == curE) must NOT overwrite (kills `<` -> `<=`)
            double tightE = ExactMeshArrangement.exact_approx_error(a, false);
            Vector3d distinctA = new Vector3d(99, 99, 99);
            double equalE = tightE;
            Assert.False(ExactMeshArrangement.try_tighten_approx(ref distinctA, ref equalE, a, false));
            Assert.Equal(new Vector3d(99, 99, 99), distinctA);
            Assert.Equal(tightE, equalE);

            // Already tighter bound (curE < e) must NEVER be widened
            double tighterE = tightE * 0.5;
            Assert.False(ExactMeshArrangement.try_tighten_approx(ref distinctA, ref tighterE, a, false));
            Assert.Equal(new Vector3d(99, 99, 99), distinctA);
            Assert.Equal(tightE * 0.5, tighterE);

            // Strictly looser bound (curE > e) IS replaced
            double looserE = tightE * 2.0;
            Assert.True(ExactMeshArrangement.try_tighten_approx(ref distinctA, ref looserE, a, false));
            Assert.Equal(a, distinctA);
            Assert.Equal(tightE, looserE);
        }

        [Fact]
        public void NearlyCoplanarWall_TightensStaleBounds_ForWGreaterThanOneAndWEqualsOne_InFixedAndBigInt()
        {
            DMesh3[] pair = MakeDyadicNearlyCoplanarWallPair();

            // Baseline with refresh OFF: confirm the fixture produces stale loose EdgePlane bounds on materialized points
            var arrOff = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(pair[0]), new DMesh3(pair[1]) }) {
                SelfIntersections = true,
                RefreshExactApprox = false
            };
            arrOff.Compute();
            int staleBefore = 0;
            for (int id = 0; id < arrOff.PointCount; ++id) {
                if (arrOff.Canonical(id) != id || arrOff.HasExact(id) == false)
                    continue;
                double tight = ExactMeshArrangement.exact_approx_error(arrOff.Approx(id), arrOff.Exact(id).W.IsOne);
                if (arrOff.ApproxError(id) > 1e3 * tight)
                    staleBefore++;
            }
            Assert.True(staleBefore >= 10, $"fixture must produce >= 10 stale loose bounds, got {staleBefore}");

            // Refresh ON in both FixedPoint3 (r > 0) and ExactBox (r < 0) paths:
            // check exact tightened bound for W > 1 points (kills mutating wIsOne to true in either branch).
            foreach (bool fixedWidth in new[] { true, false }) {
                var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(pair[0]), new DMesh3(pair[1]) }) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth
                };
                arr.Compute();

                int staleAfter = 0;
                int exactBoundWNotOne = 0;
                // Record HasExact before calling arr.Exact(id) in the verification pass.
                bool[] hadExact = new bool[arr.PointCount];
                for (int id = 0; id < arr.PointCount; ++id)
                    hadExact[id] = arr.HasExact(id);

                for (int id = 0; id < arr.PointCount; ++id) {
                    Vector3d a = arr.Approx(id);
                    double e = arr.ApproxError(id);
                    ExactPoint3 ep = arr.Exact(id);
                    AssertPointWithinBound(ep, a, e, $"fixed={fixedWidth} id={id}");
                    if (arr.Canonical(id) != id || hadExact[id] == false)
                        continue;
                    double expectedE = ExactMeshArrangement.exact_approx_error(a, ep.W.IsOne);
                    if (e > 1e3 * expectedE) {
                        staleAfter++;
                    } else if (arr.KindOf(id) == ExactMeshArrangement.PointKind.EdgePlane && ep.W.IsOne == false) {
                        // A refreshed EdgePlane point with W > 1 must get exact 4*U*max_abs(a) + Tiny (not 1*U)
                        if (e == expectedE)
                            exactBoundWNotOne++;
                    }
                }
                // Aligned with staleBefore (> 1e3 * expectedE): drops 52 -> 0 on both master and #2471; with refresh
                // disabled the count stays at 52 (fails on base without refresh). Under the tighter > 8*U*max_abs(a)
                // check, the 19 extra normal EdgePlane points (9 -> 28, all <= 7.26 * expectedE) stay lazy through
                // merge_points() once #2409 lever 4 shatters the mega-cluster and become exact later in triangulate_touched.
                Assert.True(staleAfter * 4 < staleBefore, $"fixed={fixedWidth}: expected refresh to tighten stale bounds ({staleAfter} vs {staleBefore})");
                Assert.True(exactBoundWNotOne > 0, $"fixed={fixedWidth}: expected refreshed W > 1 EdgePlane points to have exact 4*U bound");
                Assert.Equal(arrOff.Output.Count, arr.Output.Count);
            }

            // Exercise the W == 1 branch inside refresh_approx_from_exact for both FixedPoint3 (r > 0) and ExactBox (r < 0):
            // kills mutating `wIsOne = f.WIsOne` / `wIsOne = ep.W.IsOne` to `false`.
            foreach (bool fixedWidth in new[] { true, false }) {
                var arrOffW1 = new ExactMeshArrangement(MakeWIsOneStaleEdgePlaneMeshes()) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    RefreshExactApprox = false
                };
                arrOffW1.Compute();
                int looseW1Before = 0;
                for (int id = 0; id < arrOffW1.PointCount; ++id) {
                    if (arrOffW1.KindOf(id) == ExactMeshArrangement.PointKind.EdgePlane
                        && arrOffW1.Canonical(id) == id && arrOffW1.HasExact(id)) {
                        ExactPoint3 ep = arrOffW1.Exact(id);
                        if (ep.W.IsOne && arrOffW1.ApproxError(id) > 1e3 * ExactMeshArrangement.exact_approx_error(arrOffW1.Approx(id), true))
                            looseW1Before++;
                    }
                }
                Assert.True(looseW1Before > 0, $"fixed={fixedWidth}: W==1 fixture must produce a stale loose EdgePlane point");

                var arrW1 = new ExactMeshArrangement(MakeWIsOneStaleEdgePlaneMeshes()) {
                    SelfIntersections = true,
                    FixedWidthPoints = fixedWidth,
                    RefreshExactApprox = true
                };
                arrW1.Compute();
                int exactBoundWOne = 0;
                for (int id = 0; id < arrW1.PointCount; ++id) {
                    if (arrW1.KindOf(id) == ExactMeshArrangement.PointKind.EdgePlane
                        && arrW1.Canonical(id) == id && arrW1.HasExact(id)) {
                        Vector3d a = arrW1.Approx(id);
                        double e = arrW1.ApproxError(id);
                        ExactPoint3 ep = arrW1.Exact(id);
                        AssertPointWithinBound(ep, a, e, $"W==1 fixed={fixedWidth} id={id}");
                        if (ep.W.IsOne) {
                            Assert.Equal(ExactMeshArrangement.exact_approx_error(a, true), e);
                            exactBoundWOne++;
                        }
                    }
                }
                Assert.True(exactBoundWOne > 0, $"fixed={fixedWidth}: expected refreshed W==1 EdgePlane point with exact 1*U bound");
            }

            // Two meshes sharing the same box with different edge subdivisions (EdgeVertices 4 vs 2) plus nearly-coplanar B:
            // overlapping edges of A and A2 cross B's nearly-coplanar face at identical exact points with distinct EdgePlane
            // PointKeys (and loose approxErr), so they merge in merge_points() and the non-canonical duplicate stays untouched.
            var aCoarse = new GridBox3Generator {
                Box = new Box3d(new Vector3d(10.0, -5.0, 3.0), new Vector3d(4.0, 3.0, 2.0)),
                EdgeVertices = 2
            }.Generate().MakeDMesh();
            var arrDup = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(pair[0]), new DMesh3(pair[1]), aCoarse }) {
                SelfIntersections = true,
                RecordRefreshCounts = true
            };
            arrDup.Compute();
            Assert.NotNull(arrDup.RefreshCounts);
            Assert.True(arrDup.RefreshCounts.Count >= 1 && arrDup.RefreshCounts[0] > 0,
                $"expected 1st merge_points to refresh points, got [{string.Join(", ", arrDup.RefreshCounts)}]");
            int nonCanLoose = 0;
            for (int id = 0; id < arrDup.PointCount; ++id) {
                if (arrDup.Canonical(id) == id)
                    continue;
                double mc = MaxAbs(arrDup.Approx(id));
                if (arrDup.ApproxError(id) > 1e3 * (4.0 * U * mc + ExactMeshArrangement.Tiny))
                    nonCanLoose++;
            }
            Assert.True(nonCanLoose > 0, "expected merged non-canonical loose points to be skipped by refresh");
        }

        [Fact]
        public void SecondMergePoints_RefreshesStaleCrossingPoints()
        {
            // N2 (R2 mutant: refresh in the first merge_points call only):
            // Triangle T0 lies in z = 0; T1 is nearly coplanar to T0 (tilted by 2^-52 around y = 2, so it cuts T0
            // along y = 2); T2 is a vertical plane x = 2 cutting T0 along x = 2. During prepare_triangle(), those
            // two segments cross on T0 and create a new PlanesPointImplicit(T0, T1, T2) crossing point after the
            // first merge_points(). Because |det(n0, n1, n2)| / (|n0||n1||n2|) = 2^-54 < edet, planes_point produces
            // an infinite approxErr; the second merge_points() clusters it, materializes exactRef, and
            // refresh_approx_from_exact tightens it (RefreshCounts[1] > 0).
            double eps = ExactPoint3.ScaleB(1.0, -52);
            var m0 = new DMesh3();
            m0.AppendTriangle(
                m0.AppendVertex(new Vector3d(0.0, 0.0, 0.0)),
                m0.AppendVertex(new Vector3d(8.0, 0.0, 0.0)),
                m0.AppendVertex(new Vector3d(0.0, 8.0, 0.0)));
            var m1 = new DMesh3();
            m1.AppendTriangle(
                m1.AppendVertex(new Vector3d(-1.0, -2.0, -eps)),
                m1.AppendVertex(new Vector3d(9.0, -2.0, -eps)),
                m1.AppendVertex(new Vector3d(2.0, 6.0, eps)));
            var m2 = new DMesh3();
            m2.AppendTriangle(
                m2.AppendVertex(new Vector3d(2.0, -1.0, -2.0)),
                m2.AppendVertex(new Vector3d(2.0, 8.0, -2.0)),
                m2.AppendVertex(new Vector3d(2.0, 2.0, 4.0)));

            var arr = new ExactMeshArrangement(new List<DMesh3> { m0, m1, m2 }) {
                SelfIntersections = true,
                RecordRefreshCounts = true
            };
            arr.Compute();

            Assert.True(arr.SegmentCrossings > 0, "expected segment crossing in prepare_triangle");
            Assert.NotNull(arr.RefreshCounts);
            Assert.Equal(2, arr.RefreshCounts.Count);
            Assert.True(arr.RefreshCounts[1] > 0,
                $"expected 2nd merge_points to refresh stale crossing points, got [{string.Join(", ", arr.RefreshCounts)}]");

            for (int id = 0; id < arr.PointCount; ++id)
                AssertPointWithinBound(arr.Exact(id), arr.Approx(id), arr.ApproxError(id), $"crossing id={id}");

            // Reuse check: second Compute() on the same instance resets RefreshCounts cleanly
            int c0 = arr.RefreshCounts[0], c1 = arr.RefreshCounts[1];
            arr.Compute();
            Assert.Equal(2, arr.RefreshCounts.Count);
            Assert.Equal(c0, arr.RefreshCounts[0]);
            Assert.Equal(c1, arr.RefreshCounts[1]);
        }

        [Fact]
        public void GenericBoxPair_RefreshDoesNotMaterializeExtraPoints_AndMatchesOff()
        {
            DMesh3[] pair = MakeDyadicGenericBoxPair();
            var arrOn = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(pair[0]), new DMesh3(pair[1]) }) {
                SelfIntersections = true,
                RefreshExactApprox = true
            };
            arrOn.Compute();

            var arrOff = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(pair[0]), new DMesh3(pair[1]) }) {
                SelfIntersections = true,
                RefreshExactApprox = false
            };
            arrOff.Compute();

            int exactOn = 0, exactOff = 0, unmaterializedOn = 0;
            for (int id = 0; id < arrOn.PointCount; ++id) {
                if (arrOn.HasExact(id)) exactOn++; else unmaterializedOn++;
            }
            for (int id = 0; id < arrOff.PointCount; ++id) {
                if (arrOff.HasExact(id)) exactOff++;
            }
            Assert.True(unmaterializedOn > 0, "generic mesh must have unmaterialized points skipped by refresh");
            Assert.True(exactOn <= exactOff, $"refresh must never materialize extra exact points ({exactOn} vs {exactOff})");
            Assert.Equal(arrOff.Output.Count, arrOn.Output.Count);

            for (int id = 0; id < arrOn.PointCount; ++id)
                AssertPointWithinBound(arrOn.Exact(id), arrOn.Approx(id), arrOn.ApproxError(id), $"generic id={id}");
        }

        [Fact]
        public void RefreshApprox_SimilarityAll_2kBitForBit()
        {
            DMesh3[] pair = MakeDyadicNearlyCoplanarWallPair();
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                ExactMeshBoolean baseOp = RunBoolean(pair[0], pair[1], op);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(baseOp.Result));
                string baseHash = MeshHash(baseOp.Result);

                foreach (Similarity s in Similarity.All()) {
                    DMesh3 ta = Invariance.Transformed(pair[0], s);
                    DMesh3 tb = Invariance.Transformed(pair[1], s);
                    ExactMeshBoolean tr = RunBoolean(ta, tb, op);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(tr.Result));
                    if (s.IsExact) {
                        DMesh3 back = Invariance.MappedBack(tr.Result, s);
                        Assert.Equal(baseHash, MeshHash(back));
                    }
                }
            }
        }

        [Fact]
        public void RefreshApprox_SerialEqualsParallel_RepeatedAndReused()
        {
            DMesh3[] pairA = MakeDyadicNearlyCoplanarWallPair();
            DMesh3[] pairB = MakeDyadicGenericBoxPair();

            // Parallel vs serial bit-for-bit on ExactMeshBoolean (Union)
            string parHash;
            {
                ExactMeshBoolean bPar1 = RunBoolean(pairA[0], pairA[1], Ops.Union);
                ExactMeshBoolean bPar2 = RunBoolean(pairA[0], pairA[1], Ops.Union);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(bPar1.Result));
                parHash = MeshHash(bPar1.Result);
                Assert.Equal(parHash, MeshHash(bPar2.Result));
                Assert.Equal("", Invariance.Difference(bPar1.Result, bPar2.Result));
            }
            bool prevSerial = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                ExactMeshBoolean bSer = RunBoolean(pairA[0], pairA[1], Ops.Union);
                Assert.Equal(parHash, MeshHash(bSer.Result));
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }

            // Arrangement parallel vs serial: canonical (Approx, ApproxError) sorted by ComparePoints agree bit-for-bit
            (Vector3d approx, double err)[] RunAndSnapshot(bool serial)
            {
                bool saved = gParallel.SerialOnThisThread;
                try {
                    gParallel.SerialOnThisThread = serial;
                    var arr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(pairA[0]), new DMesh3(pairA[1]) }) {
                        SelfIntersections = true
                    };
                    arr.Compute();
                    return SnapshotCanonicalApprox(arr);
                } finally {
                    gParallel.SerialOnThisThread = saved;
                }
            }
            var snapPar = RunAndSnapshot(false);
            var snapSer = RunAndSnapshot(true);
            AssertSnapshotsBitIdentical(snapSer, snapPar);

            // Reuse: Compute() on the same ExactMeshArrangement instance (case A -> case B -> case A)
            // matches fresh instance bit-for-bit in output count AND canonical (Approx, ApproxError) snapshot.
            var reusableArr = new ExactMeshArrangement(new List<DMesh3> { new DMesh3(pairA[0]), new DMesh3(pairA[1]) }) {
                SelfIntersections = true
            };
            reusableArr.Compute();
            int countA1 = reusableArr.Output.Count;
            AssertSnapshotsBitIdentical(snapPar, SnapshotCanonicalApprox(reusableArr));
            reusableArr.Meshes = new List<DMesh3> { new DMesh3(pairB[0]), new DMesh3(pairB[1]) };
            reusableArr.Compute();
            reusableArr.Meshes = new List<DMesh3> { new DMesh3(pairA[0]), new DMesh3(pairA[1]) };
            reusableArr.Compute();
            Assert.Equal(countA1, reusableArr.Output.Count);
            AssertSnapshotsBitIdentical(snapPar, SnapshotCanonicalApprox(reusableArr));

            // Reuse: ExactMeshBoolean instance across A -> B -> A matches fresh instance bit-for-bit
            var reusableBool = new ExactMeshBoolean(new DMesh3(pairA[0]), new DMesh3(pairA[1]), Ops.Union);
            reusableBool.Compute();
            Assert.Equal(parHash, MeshHash(reusableBool.Result));
            reusableBool.MeshA = new DMesh3(pairB[0]);
            reusableBool.MeshB = new DMesh3(pairB[1]);
            reusableBool.Compute();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(reusableBool.Result));
            reusableBool.MeshA = new DMesh3(pairA[0]);
            reusableBool.MeshB = new DMesh3(pairA[1]);
            reusableBool.Compute();
            Assert.Equal(parHash, MeshHash(reusableBool.Result));
        }

        [Fact]
        public void GoldenHashPins_42327ClassAndGeneric_MatchMaster()
        {
            // Both fixtures are built purely from exact dyadic arithmetic (no libm trig),
            // so these golden hashes hold bit-for-bit on every OS/CPU/runtime.
            DMesh3[] wall = MakeDyadicNearlyCoplanarWallPair();
            DMesh3[] generic = MakeDyadicGenericBoxPair();

            // Golden hashes, wall U / I / D then generic U / I / D. With the ear clip (SimplifyKernelEars = false) they are the hashes
            // pinned against unmodified master 44e1dc41e (bit-identical output, dyadic inputs): the arrangement, #2352's refresh
            // included, is unchanged. With the default kernel ears (V2 of lever S2, #2326) the flat regions are retriangulated
            // differently (cocircular ties, triangle order); wall U (StripZips = 3, maxDrift 7.92e-13 -> 4.71e-13) and wall D
            // (StripZips = 2) re-pinned under #2355 (zip_strip keeps unsplit outer triangle IDs); all StripZips == 0 rows stay
            // bit-identical and triangle counts / cleanliness are unchanged.
            var expected = new System.Collections.Generic.Dictionary<bool, string[]> {
                [false] = new[] {
                    "FDAF0F1C26FB056D3A8CD63666463DD55A1DE26D7A2E21378C0369323A0E0436",
                    "3892AD30CFB79B51F91A8115E63C5524AC9AA53A85B606AB2E7D80E8AE325DF9",
                    "BFBD87719206BAA669E379263EC693B6AAF3A20C3C72E84E36447765E5092748",
                    "9CB790895A242CF13A1FF021BF460588B9FB036B35C2629160A8D4D43FF6B26F",
                    "9BF65D60C8B4D450E9BE402A2C7E84565E5E9582DD0DBECE5A2ECE804C77323C",
                    "AAABD8442A3FB664FA4162EA13ED4846C8EC368E521651F343BD382204ECF142" },
                [true] = new[] {
                    "C7557462FCDF268FFC5CE5DF0229ABC64A8B3FA421DA2F38C61B9921E809FFB0",
                    "C41993BD6BEC0D80557247EF0814E4D852F9C13CBD425FEDDE3D3346BFECA2D7",
                    "8B11DC2EC9E058EDCC9B80F6E41BA4F36D25506E9C27D22A2EFC5654C3F0050E",
                    "58F43F7C32AED10A9F3C9BF0ADABA49E27BCDC0170017C1EA8A2F79275634C5E",
                    "83F9B0ABAE409D6785A612B977DC9467DBD9CE3343870998BBED227A953148F1",
                    "A48411A3550096BE6849B4E5C5C175AFF5410B73B2D0BD2C239E5EAD21354286" },
            };
            foreach (bool kernelEars in new[] { true, false }) {
                int k = 0;
                foreach (DMesh3[] pair in new[] { wall, generic })
                    foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                        var boolOp = new ExactMeshBoolean(new DMesh3(pair[0]), new DMesh3(pair[1]), op) { SimplifyKernelEars = kernelEars };
                        boolOp.Compute();
                        Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, boolOp.Status);
                        Assert.True(Invariance.AllFinite(boolOp.Result));
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(boolOp.Result));
                        Assert.Equal(expected[kernelEars][k++], MeshHash(boolOp.Result));
                    }
            }
        }
    }
}
