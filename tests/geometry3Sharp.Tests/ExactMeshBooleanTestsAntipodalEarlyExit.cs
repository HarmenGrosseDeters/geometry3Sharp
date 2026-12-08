// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 lever 2: strict early exit of the 20-ray retry loop in ExactMeshBoolean.antipodal_front_winding
    /// via the ray-independent lower bound antipodal_min_bound (minBound(p) > 1e-6, or wideImpossible / minBound > WideBound).
    /// Procedural inputs only.
    /// </summary>
    public class ExactMeshBooleanTestsAntipodalEarlyExit
    {
        static DMesh3 OpenBox(Vector3d min, Vector3d max, int edgeVertices, bool openTop)
        {
            DMesh3 m = new GridBox3Generator() {
                Box = new Box3d(new AxisAlignedBox3d(min, max)),
                EdgeVertices = edgeVertices
            }.Generate().MakeDMesh();
            double cutZ = openTop ? max.z : min.z;
            foreach (int t in m.TriangleIndices().ToArray()) {
                double cz = m.GetTriCentroid(t).z;
                if (openTop ? cz > cutZ - 1e-9 : cz < cutZ + 1e-9)
                    m.RemoveTriangle(t, true, false);
            }
            return m;
        }

        // Open box A ([0,1]^3, open top at z=1) plus open box B shifted so B's horizontal face sits at
        // z = 1 - rimOffset, placing arrangement piece centroids near A's open rim edge at distance ~rimOffset.
        static void MakeRimNearPair(double rimOffset, out DMesh3 a, out DMesh3 b)
        {
            a = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 4, openTop: true);
            b = OpenBox(new Vector3d(-0.2, 0.25, 0.2), new Vector3d(0.6, 0.75, 1.0 - rimOffset), 4, openTop: false);
        }

        static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op, bool earlyExit = true)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                TracedAcrossEdges = true,
                AntipodalEarlyExit = earlyExit
            };
        }

        static void AssertValidOpenResult(ExactMeshBoolean r, string what)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.True(r.Result != null && r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            Assert.True(r.RoundingClean, $"{what}: rounding not clean");
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(r.Result, false);
            MeshRobustRepair.Defects allowed = MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.Equal(MeshRobustRepair.Defects.None, defects & ~allowed);
        }

        static void AssertIdenticalOpenWinding(ExactMeshBoolean a, ExactMeshBoolean b, string what)
        {
            Assert.NotNull(a.OpenWindingPerPiece);
            Assert.NotNull(b.OpenWindingPerPiece);
            Assert.Equal(a.OpenWindingPerPiece.Length, b.OpenWindingPerPiece.Length);
            for (int i = 0; i < a.OpenWindingPerPiece.Length; ++i) {
                int[] wa = a.OpenWindingPerPiece[i], wb = b.OpenWindingPerPiece[i];
                if (wa == null || wb == null) {
                    Assert.Equal(wa, wb);
                    continue;
                }
                Assert.Equal(wa, wb);
            }
        }

        static void AssertIdenticalAntipodalCounters(ExactMeshBoolean a, ExactMeshBoolean b, string what)
        {
            foreach (string key in new[] {
                "antipodal_undecided", "antipodal_wide", "antipodal_unresolved",
                "antipodal_fast_winding", "antipodal_snapped", "antipodal_hierarchical",
                "l2_direct", "l2_traced", "l2_carried"
            }) {
                Assert.True(a.Counts[key] == b.Counts[key],
                    $"{what}: counter {key} differed ({a.Counts[key]} vs {b.Counts[key]})");
            }
        }

        [Fact]
        public void MinBound_SoundAcrossOptimalAndPerturbedRays_SafeNorms_RoundingMargin_AndGuards()
        {
            // 1. Randomized and adversarial stress across scales (including SafeNorms at 1e-180 and 1e180),
            // near-antipodal segments (1.01*tol .. 2.0), WideBound boundary, 1e-6 boundary, and multi-segment loops.
            var rng = new Random(2409);
            int checkedOk = 0, checkedWideImp = 0, checkedOver1e6 = 0;
            for (int trial = 0; trial < 500; ++trial) {
                double scale = trial % 25 == 0 ? 1e-180 : trial % 25 == 1 ? 1e180 : Math.Pow(2, -10 + rng.Next(30));
                Vector3d p = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * scale;
                double pm = Math.Abs(p.x) + Math.Abs(p.y) + Math.Abs(p.z);
                int ns = trial % 5 == 0 ? 1 : 1 + rng.Next(12);
                var segs = new Vector3d[2 * ns];
                Vector3d optX1 = Vector3d.AxisZ;
                for (int s = 0; s < ns; ++s) {
                    Vector3d dir = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
                    if (dir.LengthSquared < 0.5) dir = Vector3d.AxisX;
                    Vector3d perp = Math.Abs(dir.x) < 0.8 ? dir.Cross(Vector3d.AxisX).Normalized : dir.Cross(Vector3d.AxisY).Normalized;
                    double d0 = (0.2 + rng.NextDouble()) * scale;
                    double d1 = (0.2 + rng.NextDouble()) * scale;
                    Vector3d e0 = p + dir * d0;
                    Vector3d e1;
                    if (s == 0 && trial % 3 == 0) {
                        // Near-antipodal segment: abLen spans 1.1e-14 (wideImpossible) through 1e-5 (WideBound)
                        double angle = Math.Pow(10, -13.9 + 9.0 * rng.NextDouble());
                        e1 = p + (-dir + perp * angle) * d1;
                        optX1 = perp;
                    } else {
                        Vector3d dir2 = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
                        if (dir2.LengthSquared < 0.5) dir2 = Vector3d.AxisY;
                        e1 = p + dir2 * d1;
                        if (s == 0) optX1 = (dir + dir2).Normalized;
                    }
                    segs[2 * s] = e0;
                    segs[2 * s + 1] = e1;
                }

                bool wideImp;
                double minBound = ExactMeshBoolean.antipodal_min_bound(p, pm, segs, out wideImp);
                Assert.True(minBound >= 0 && double.IsNaN(minBound) == false, $"trial {trial}: bad minBound {minBound}");
                if (wideImp) checkedWideImp++;
                if (minBound > 1e-6) checkedOver1e6++;

                // Test optimal maximizer direction, small perturbations, Zero vector, and random directions
                Vector3d[] dirs = {
                    optX1,
                    -optX1,
                    Vector3d.Zero,
                    (optX1 + new Vector3d(1e-14, -1e-14, 1e-14)).Normalized,
                    new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized
                };
                foreach (Vector3d x1 in dirs) {
                    double w, bound, rb;
                    int stWide = ExactMeshBoolean.antipodal_value(p, pm, x1, 0, segs, out w, out bound, out rb, 0, 0, ExactMeshBoolean.WideBound);
                    if (stWide == 0) {
                        checkedOk++;
                        Assert.False(wideImp, $"trial {trial}: wideImpossible true but WideBound returned status 0 (bound={bound})");
                        Assert.True(minBound <= bound, $"trial {trial}: minBound {minBound} exceeded actual bound {bound}");
                    }
                    int stTight = ExactMeshBoolean.antipodal_value(p, pm, x1, 0, segs, out w, out bound, out rb, 0, 0, 1e-6);
                    if (stTight == 0) {
                        Assert.True(minBound <= 1e-6, $"trial {trial}: minBound {minBound} > 1e-6 but tight antipodal_value succeeded (bound={bound})");
                        Assert.True(minBound <= bound, $"trial {trial}: minBound {minBound} exceeded tight bound {bound}");
                    }
                }
            }
            Assert.True(checkedOk > 200, $"expected >200 status-0 checks, got {checkedOk}");
            Assert.True(checkedWideImp > 0, "expected wideImpossible trials > 0");
            Assert.True(checkedOver1e6 > 50, $"expected minBound > 1e-6 trials > 50, got {checkedOver1e6}");

            // 2. Rounding-margin sharpness (kills dropping 128 * U in maxHypot):
            // For a zero-length segment e0 == e1 at p = 0, a == b, num == 0, theta == 0, abs == 0, w == 0,
            // so antipodal_sum has ZERO extra abs/|w| slack: bound = (4 * tol / hypot + 2 * PortableAtan2Error) / FourPI.
            // Scan integer directions to hit cases where fl(hypot) > fl(abLen * (1 + 0.5 * abLen)) by >= 1 ulp:
            // dropping 128 * U makes minBound > bound on those witnesses.
            int roundingWitnesses = 0;
            for (int k = 1; k <= 300; ++k) {
                Vector3d e = new Vector3d(k, 2 * k + 1, 3 * k + 5);
                Vector3d[] single = { e, e };
                Vector3d x1 = e.Normalized;
                double w, bound, rb;
                int st = ExactMeshBoolean.antipodal_value(Vector3d.Zero, 0, x1, 0, single, out w, out bound, out rb, 0, 0, 1e-6);
                Assert.Equal(0, st);
                bool wideImp;
                double mb = ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, single, out wideImp);
                Assert.False(wideImp);
                Assert.True(mb <= bound, $"k={k}: minBound {mb:R} exceeded exact zero-slack bound {bound:R}");

                // Check whether this k actually exercises fl(hypot) > fl(abLen * (1 + 0.5 * abLen))
                double la = Math.Sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
                Vector3d a = e / la;
                double abLen = (a + a).Length;
                double den = 1 + a.Dot(a) + a.Dot(x1) + a.Dot(x1);
                double num = a.Dot(a.Cross(x1));
                double hypot = Math.Sqrt(num * num + den * den);
                double rawMax = abLen * (1 + 0.5 * abLen);
                if (hypot > rawMax)
                    roundingWitnesses++;
            }
            Assert.True(roundingWitnesses > 20, $"expected >20 witnesses with fl(hypot) > fl(abLen*(1+0.5*abLen)), got {roundingWitnesses}");

            // 3. Formula tightness at abLen = 1 (kills dropping 0.5 * abLen -> abLen alone, and kills loose over-factors):
            // Angle 120 deg between a and b => |a + b| = 1.0, exact maxHypot = 1.0 * 1.5 = 1.5.
            {
                Vector3d e0 = new Vector3d(1, 0, 0);
                Vector3d e1 = new Vector3d(-0.5, Math.Sqrt(0.75), 0);
                Vector3d x1 = (e0 + e1).Normalized; // exact maximizer: abLen = 1, hypot = 1.5
                double w, bound, rb;
                int st = ExactMeshBoolean.antipodal_value(Vector3d.Zero, 0, x1, 0, new[] { e0, e1 }, out w, out bound, out rb, 0, 0, 1e-6);
                Assert.Equal(0, st);
                bool wideImp;
                double mb = ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, new[] { e0, e1 }, out wideImp);
                Assert.False(wideImp);
                Assert.True(mb <= bound, $"120-deg maximizer: minBound {mb:R} > actual bound {bound:R}");
                Assert.True(mb >= bound * 0.99, $"120-deg maximizer: minBound {mb:R} too loose vs {bound:R}");
            }

            // 3b. Sharpness of the 0.4 * maxHypot wideImpossible threshold (kills 0.4 -> 0.5 and 0.4 -> 0.3):
            // At p = 0, e0 = (1, 0, 0), e1 = (-1, y, 0), la = 1, lb = sqrt(1 + y^2) ~ 1,
            // tol = 16 * (2.3e-16 * 1 + 2.3e-16 * (1 + y) + 1e-15) ~ 2.336e-14, maxHypot ~ y + 128 * U (~ y + 1.421e-14).
            // Choosing y so tol / maxHypot = 0.44 (in (0.4, 0.5)) must set wideImpossible = true;
            // choosing y so tol / maxHypot = 0.35 (in (0.3, 0.4)) must set wideImpossible = false.
            {
                bool wi;
                double tolApprox = 16.0 * (2.0 * 2.3e-16 + 1e-15); // 2.336e-14
                double yAbove04 = tolApprox / 0.44 - 128.0 * (1.0 / 9007199254740992.0);
                double mbAbove = ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0,
                    new[] { new Vector3d(1, 0, 0), new Vector3d(-1, yAbove04, 0) }, out wi);
                Assert.True(wi, $"expected wideImpossible=true at tol/maxHypot~0.44 (minBound={mbAbove:R})");
                Assert.True(mbAbove < ExactMeshBoolean.WideBound, $"expected single-segment minBound {mbAbove:R} < WideBound");

                double yBelow04 = tolApprox / 0.35 - 128.0 * (1.0 / 9007199254740992.0);
                double mbBelow = ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0,
                    new[] { new Vector3d(1, 0, 0), new Vector3d(-1, yBelow04, 0) }, out wi);
                Assert.False(wi, $"expected wideImpossible=false at tol/maxHypot~0.35 (minBound={mbBelow:R})");
            }

            // 4. Conservative guards: null, empty, NaN, zero-distance, on-segment, and reset of wideImpossible on later NaN
            {
                bool wi;
                Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, null, out wi));
                Assert.False(wi);
                Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, new Vector3d[0], out wi));
                Assert.False(wi);
                Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, new[] { new Vector3d(double.NaN, 0, 0), Vector3d.AxisX }, out wi));
                Assert.False(wi);
                Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.AxisX, 1, new[] { Vector3d.AxisX, Vector3d.AxisY }, out wi));
                Assert.False(wi);
                Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, new[] { Vector3d.AxisX, -Vector3d.AxisX }, out wi));
                Assert.False(wi);

                // Segment 0 triggers wideImpossible (abLen ~ 2.5e-14 < 2.5 * tol), segment 1 has NaN -> must reset wideImpossible = false!
                var seg0A = new Vector3d(1, 0, 0);
                var seg0B = new Vector3d(-1, 2.5e-14, 0);
                double mOnly = ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, new[] { seg0A, seg0B }, out wi);
                Assert.True(wi, "expected segment 0 alone to trigger wideImpossible");
                Assert.True(mOnly > 1e-6);

                double mWithNaN = ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0,
                    new[] { seg0A, seg0B, new Vector3d(double.NaN, 0, 0), Vector3d.AxisZ }, out wi);
                Assert.Equal(0.0, mWithNaN);
                Assert.False(wi);

                // Infinity endpoint (overflow) -> conservative (0, false)
                Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0,
                    new[] { new Vector3d(double.PositiveInfinity, 0, 0), Vector3d.AxisY }, out wi));
                Assert.False(wi);

                // Asymmetric SafeNorms: sa normal (1.0), sb tiny normal (1e-180) -> exercises scaled_norm on lb alone
                // (kills sa/sb copy-paste mutants), must stay <= actual bound.
                {
                    Vector3d e0 = new Vector3d(1, 0, 0);
                    Vector3d e1 = new Vector3d(-1e-180, 1e-180, 0);
                    Vector3d[] asym = { e0, e1 };
                    double mbAsym = ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, asym, out wi);
                    Assert.False(wi);
                    double w, bound, rb;
                    int st = ExactMeshBoolean.antipodal_value(Vector3d.Zero, 0, Vector3d.AxisY, 0, asym, out w, out bound, out rb, 0, 0, 1e-6);
                    Assert.Equal(0, st);
                    Assert.True(mbAsym > 0 && mbAsym <= bound, $"asym SafeNorms: minBound {mbAsym:R} vs bound {bound:R}");

                    // Opposite asymmetric SafeNorms (e0 = (1,0,0), e1 = (-1e-180,0,0)): kills scaled_norm(b) -> scaled_norm(a)
                    // copy-paste mutant (with lb = 1, b becomes (-1e-180,0,0) and abLen = 1 > tol instead of 0 <= tol).
                    Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0,
                        new[] { new Vector3d(1, 0, 0), new Vector3d(-1e-180, 0, 0) }, out wi));
                    Assert.False(wi);
                }

                // 5. Class 5 subnormal-norm witnesses (la or lb < 2^-1022): scaled_norm rounds to 2^-1074, breaking
                // |a|, |b| <= 1 + 4u; antipodal_min_bound must conservatively return (0, false) on both witnesses.
                {
                    double eps = double.Epsilon; // 2^-1074
                    // Witness 1: 4 copies of a subnormal segment where antipodal_value(..., 1e-6) returns status 0
                    // (bound ~ 8.05e-7 <= 1e-6), whereas unguarded minBound would wrongly report ~1.13e-6 > 1e-6.
                    var w1a = new Vector3d(20796001 * eps, 20796002 * eps, 0);
                    var w1b = new Vector3d(-41591977 * eps, -41591979 * eps, 1 * eps);
                    var w1Segs = new[] { w1a, w1b, w1a, w1b, w1a, w1b, w1a, w1b };
                    Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, w1Segs, out wi));
                    Assert.False(wi);

                    // Witness 2: subnormal segment where antipodal_value(..., WideBound) returns status 0
                    // (tol <= 0.4 * hypot), whereas unguarded minBound would wrongly set wideImpossible = true.
                    var w2a = new Vector3d(2400000000002.0 * eps, 1799999999998.0 * eps, 0);
                    var w2b = new Vector3d(-1221120000089.0 * eps, -915840000065.0 * eps, 0);
                    Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0, new[] { w2a, w2b }, out wi));
                    Assert.False(wi);

                    // Asymmetric subnormal: la normal, lb subnormal (kills checking only la >= 2^-1022)
                    Assert.Equal(0.0, ExactMeshBoolean.antipodal_min_bound(Vector3d.Zero, 0,
                        new[] { Vector3d.AxisX, w2b }, out wi));
                    Assert.False(wi);
                }
            }
        }

        [Fact]
        public void EndToEnd_WideBand_And_WideImpossibleBand_BitIdenticalOutputAndCounters()
        {
            // 1. WideBand (1e-6 < minBound <= WideBound): rimOffset = 2e-9 puts piece centroids ~2e-9 from A's rim,
            // so all 20 rays fail maxBound = 1e-6, minBound > 1e-6, and WideBound decides on attempt 0.
            DMesh3 aWide, bWide;
            MakeRimNearPair(2e-9, out aWide, out bWide);

            ExactMeshBoolean onWide = NewOp(aWide, bWide, Ops.Union, earlyExit: true);
            onWide.RecordOpenWinding = true;
            Assert.True(onWide.Compute(), onWide.Error);
            AssertValidOpenResult(onWide, "wideBand on");
            Assert.True(onWide.AntipodalEarlyExits > 0, $"expected AntipodalEarlyExits > 0, got {onWide.AntipodalEarlyExits}");
            Assert.True(onWide.Counts["antipodal_wide"] > 0, $"expected antipodal_wide > 0, got {onWide.Counts["antipodal_wide"]}");

            ExactMeshBoolean offWide = NewOp(aWide, bWide, Ops.Union, earlyExit: false);
            offWide.RecordOpenWinding = true;
            Assert.True(offWide.Compute(), offWide.Error);
            AssertValidOpenResult(offWide, "wideBand off");
            Assert.Equal(0L, offWide.AntipodalEarlyExits);

            Assert.Equal("", Invariance.Difference(offWide.Result, onWide.Result));
            AssertIdenticalOpenWinding(offWide, onWide, "wideBand");
            AssertIdenticalAntipodalCounters(offWide, onWide, "wideBand");
            Assert.True(onWide.Counts["winding_plane_sides"] < offWide.Counts["winding_plane_sides"],
                $"wideBand: expected fewer plane sides ({onWide.Counts["winding_plane_sides"]} vs {offWide.Counts["winding_plane_sides"]})");

            // 2. WideImpossible / rim band (tol < abLen < 2.5 * tol): disjoint closed small box at distance ~2e-14
            // from OpenUnitBox's open rim edge (same clean geometry as Issue1587), so pieces sit just outside
            // status == 1 (inside wideImpossible) while keeping the intersection result closed, manifold and rounding-clean.
            DMesh3 aImp = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
            DMesh3 bImp = ExactMeshBooleanTestsIssue1587.SmallBox(1e-14);

            ExactMeshBoolean onImp = NewOp(aImp, bImp, Ops.Intersection, earlyExit: true);
            onImp.RecordOpenWinding = true;
            Assert.True(onImp.Compute(), onImp.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(onImp.Result, true));
            Assert.True(Invariance.AllFinite(onImp.Result));
            Assert.True(onImp.AntipodalEarlyExits > 0, $"expected AntipodalEarlyExits > 0 on SmallBox(1e-14), got {onImp.AntipodalEarlyExits}");
            Assert.True(onImp.Counts["antipodal_unresolved"] > 0, "expected antipodal_unresolved > 0 on SmallBox(1e-14)");

            ExactMeshBoolean offImp = NewOp(aImp, bImp, Ops.Intersection, earlyExit: false);
            offImp.RecordOpenWinding = true;
            Assert.True(offImp.Compute(), offImp.Error);

            Assert.Equal("", Invariance.Difference(offImp.Result, onImp.Result));
            AssertIdenticalOpenWinding(offImp, onImp, "wideImpossible");
            AssertIdenticalAntipodalCounters(offImp, onImp, "wideImpossible");
            Assert.True(onImp.Counts["winding_plane_sides"] < offImp.Counts["winding_plane_sides"],
                $"wideImpossible: expected fewer plane sides ({onImp.Counts["winding_plane_sides"]} vs {offImp.Counts["winding_plane_sides"]})");

            // 3. UnresolvedByFastWinding = false: both on and off must fail identically with BooleanStatus.OpenInput
            ExactMeshBoolean onFail = NewOp(aImp, bImp, Ops.Intersection, earlyExit: true);
            onFail.UnresolvedByFastWinding = false;
            Assert.False(onFail.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.OpenInput, onFail.Status);

            ExactMeshBoolean offFail = NewOp(aImp, bImp, Ops.Intersection, earlyExit: false);
            offFail.UnresolvedByFastWinding = false;
            Assert.False(offFail.Compute());
            Assert.Equal(ExactMeshBoolean.BooleanStatus.OpenInput, offFail.Status);
            // 4. M6 killer (wideImpossible == true while minBound <= WideBound): in centered grid coordinates around
            // (0.5,0.5,0.5), tol ~ 1.12e-13 on OpenUnitBox's open rim segment (1, 1/3, 1)-(1, 2/3, 1) (la = lb = 1/6).
            // A tiny closed box of side 1e-16 centred at (1 - 7e-15, 0.5, 1 - 7e-15) puts ALL 12 face centroids at
            // distance ~9.9e-15 => abLen ~ 2.38e-13 (~2.12 * tol, strictly in (1.0 * tol, 2.5 * tol)), so every face
            // has wideImpossible == true while single-segment minBound ~ 1 / (2.12 * pi) ~ 0.15 < WideBound (0.25).
            // Thus antipodal_wide == 0, antipodal_unresolved == 12, and AntipodalEarlyExits > 0 ONLY via wideImpossible.
            {
                DMesh3 aBox = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
                var tinyC = new Vector3d(1.0 - 1.0e-14, 0.5, 1.0 - 1.0e-14);
                DMesh3 tinyBox = new GridBox3Generator() {
                    Box = new Box3d(tinyC, new Vector3d(1e-15, 1e-15, 1e-15)),
                    EdgeVertices = 2
                }.Generate().MakeDMesh();
                ExactMeshBoolean rOn = NewOp(aBox, tinyBox, Ops.Intersection, earlyExit: true);
                rOn.PerPatchOpenWinding = false;
                rOn.TracedOpenWinding = false;
                ExactMeshBoolean rOff = NewOp(aBox, tinyBox, Ops.Intersection, earlyExit: false);
                rOff.PerPatchOpenWinding = false;
                rOff.TracedOpenWinding = false;
                Assert.True(rOn.Compute(), rOn.Error);
                Assert.True(rOff.Compute(), rOff.Error);
                Assert.Equal("", Invariance.Difference(rOff.Result, rOn.Result));
                AssertIdenticalAntipodalCounters(rOff, rOn, "M6 tinyBox");
                Assert.Equal(0L, rOn.Counts["antipodal_wide"]);
                Assert.True(rOn.Counts["antipodal_unresolved"] > 0, "M6: expected unresolved pieces");
                Assert.True(rOn.AntipodalEarlyExits > 0 && rOn.Counts["winding_plane_sides"] < rOff.Counts["winding_plane_sides"],
                    $"M6: exits={rOn.AntipodalEarlyExits}, sides={rOn.Counts["winding_plane_sides"]} vs {rOff.Counts["winding_plane_sides"]}");
            }

            // 5. M7 killer (wideImpossible == false while minBound > WideBound): OpenUnitBox's open rim segment along
            // (1, 1/3, 1)-(1, 2/3, 1) plus 3 detached outward-angled triangles whose open edges lie along
            // (1, 1/3, 1 + dz)-(1, 2/3, 1 + dz) (not coplanar with x = 1, same length 1/3). Against SmallBox(1.4e-14),
            // each segment has abLen ~ 3.5e-13 > 2.5 * tol (wideImpossible == false) and contributes ~0.10, so 4 segments
            // sum to minBound ~ 0.40 > WideBound (0.25).
            {
                DMesh3 multiRim = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
                for (int r = 0; r < 3; ++r) {
                    double dz = (r + 1) * 1e-15;
                    int v0 = multiRim.AppendVertex(new Vector3d(1.0, 1.0 / 3.0, 1.0 + dz));
                    int v1 = multiRim.AppendVertex(new Vector3d(1.0, 2.0 / 3.0, 1.0 + dz));
                    int v2 = multiRim.AppendVertex(new Vector3d(1.3 + 0.1 * r, 0.5, 1.3));
                    multiRim.AppendTriangle(v0, v1, v2);
                }
                DMesh3 sb = ExactMeshBooleanTestsIssue1587.SmallBox(1.4e-14);
                ExactMeshBoolean rOn = NewOp(multiRim, sb, Ops.Intersection, earlyExit: true);
                rOn.PerPatchOpenWinding = false;
                rOn.TracedOpenWinding = false;
                ExactMeshBoolean rOff = NewOp(multiRim, sb, Ops.Intersection, earlyExit: false);
                rOff.PerPatchOpenWinding = false;
                rOff.TracedOpenWinding = false;
                Assert.True(rOn.Compute(), rOn.Error);
                Assert.True(rOff.Compute(), rOff.Error);
                Assert.Equal("", Invariance.Difference(rOff.Result, rOn.Result));
                AssertIdenticalAntipodalCounters(rOff, rOn, "M7 multiRim");
                Assert.True(rOn.Counts["antipodal_unresolved"] > 0, "M7: expected unresolved pieces");
                Assert.True(rOn.AntipodalEarlyExits > 0 && rOn.Counts["winding_plane_sides"] < rOff.Counts["winding_plane_sides"],
                    $"M7: exits={rOn.AntipodalEarlyExits}, sides={rOn.Counts["winding_plane_sides"]} vs {rOff.Counts["winding_plane_sides"]}");
            }

            // 6. M9 killer (minBound in (1e-7, 1e-6] with attempt 0 ray-aligned failing 1e-6 while attempt >= 1 succeeds):
            // Plain per-piece evaluation on SmallBox(d) across d in [1.5e-9, 5e-9] (where minBound ~ 2.5e-7..9e-7 <= 1e-6):
            // valid code (> 1e-6) lets attempt >= 1 succeed at <= 1e-6 (matching off's antipodal_undecided/antipodal_wide);
            // lowering the threshold to 1e-7 wrongly enters earlyWide and inflates antipodal_undecided and antipodal_wide.
            {
                DMesh3 aBox = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
                foreach (double d in new[] { 1.5e-9, 2.0e-9, 2.5e-9, 3.5e-9, 5.0e-9 }) {
                    DMesh3 sb = ExactMeshBooleanTestsIssue1587.SmallBox(d);
                    for (int seed = 1; seed <= 4; ++seed) {
                        ExactMeshBoolean rOn = NewOp(aBox, sb, Ops.Intersection, earlyExit: true);
                        rOn.PerPatchOpenWinding = false;
                        rOn.TracedOpenWinding = false;
                        rOn.Seed = seed;
                        ExactMeshBoolean rOff = NewOp(aBox, sb, Ops.Intersection, earlyExit: false);
                        rOff.PerPatchOpenWinding = false;
                        rOff.TracedOpenWinding = false;
                        rOff.Seed = seed;
                        Assert.True(rOn.Compute(), rOn.Error);
                        Assert.True(rOff.Compute(), rOff.Error);
                        Assert.Equal("", Invariance.Difference(rOff.Result, rOn.Result));
                        AssertIdenticalAntipodalCounters(rOff, rOn, $"M9 d={d:R} seed={seed}");
                    }
                }
            }

            // 7. AntipodalTree (far.Tree != null) + AntipodalEarlyExit: lowering AntipodalTreeMinSegments enables the
            // hierarchical tree on MakeRimNearPair(2e-9); output and all decision/antipodal_* counters match off, while
            // skipped-work counters (antipodal_hierarchical_fallbacks, winding_plane_sides) strictly decrease.
            {
                ExactMeshBoolean treeOn = NewOp(aWide, bWide, Ops.Union, earlyExit: true);
                treeOn.AntipodalTreeMinSegments = 4;
                treeOn.RecordOpenWinding = true;
                Assert.True(treeOn.Compute(), treeOn.Error);
                AssertValidOpenResult(treeOn, "tree wideBand on");

                ExactMeshBoolean treeOff = NewOp(aWide, bWide, Ops.Union, earlyExit: false);
                treeOff.AntipodalTreeMinSegments = 4;
                treeOff.RecordOpenWinding = true;
                Assert.True(treeOff.Compute(), treeOff.Error);

                Assert.Equal("", Invariance.Difference(treeOff.Result, treeOn.Result));
                AssertIdenticalOpenWinding(treeOff, treeOn, "tree wideBand");
                AssertIdenticalAntipodalCounters(treeOff, treeOn, "tree wideBand");
                Assert.True(treeOn.AntipodalEarlyExits > 0);
                Assert.True(treeOn.Counts["antipodal_hierarchical_fallbacks"] < treeOff.Counts["antipodal_hierarchical_fallbacks"],
                    $"tree: expected fewer hier fallbacks ({treeOn.Counts["antipodal_hierarchical_fallbacks"]} vs {treeOff.Counts["antipodal_hierarchical_fallbacks"]})");
                Assert.True(treeOn.Counts["winding_plane_sides"] < treeOff.Counts["winding_plane_sides"]);
            }

            // 8. earlyWide retry on attempt >= 1 and all-20-fail fallthrough in earlyWide:
            // At d in [2.2e-14, 3.5e-14], SmallBox(d) near OpenUnitBox's open rim has |w_true - 0.5| ~ 0.125 and
            // minBound ~ 0.04..0.11 (strictly in (1e-6, WideBound] with wideImpossible == false), so rays with poor
            // hypot fail |rw - h| > rbound on attempt 0 and retry via earlyWide on attempt >= 1 (succeeding on k >= 1
            // or exhausting all 20 rays into antipodal_unresolved with tried == 0).
            {
                DMesh3 aBox = ExactMeshBooleanTestsIssue1587.OpenUnitBox();
                foreach (double d in new[] { 1.8e-14, 2.2e-14, 2.8e-14, 3.5e-14 }) {
                    DMesh3 sb = ExactMeshBooleanTestsIssue1587.SmallBox(d);
                    for (int seed = 1; seed <= 3; ++seed) {
                        ExactMeshBoolean rOn = NewOp(aBox, sb, Ops.Intersection, earlyExit: true);
                        rOn.PerPatchOpenWinding = false;
                        rOn.TracedOpenWinding = false;
                        rOn.Seed = seed;
                        ExactMeshBoolean rOff = NewOp(aBox, sb, Ops.Intersection, earlyExit: false);
                        rOff.PerPatchOpenWinding = false;
                        rOff.TracedOpenWinding = false;
                        rOff.Seed = seed;
                        Assert.True(rOn.Compute(), rOn.Error);
                        Assert.True(rOff.Compute(), rOff.Error);
                        Assert.Equal("", Invariance.Difference(rOff.Result, rOn.Result));
                        AssertIdenticalAntipodalCounters(rOff, rOn, $"earlyWide retry d={d:R} seed={seed}");
                    }
                }

                // All-20-fail in earlyWide: a flat open sheet in z = 0 has w_true = +0.5 on its front side, so a
                // closed box whose top face lies in z = 0 with centroid at (0.5, 1 - 2e-9, 0) has 1e-6 < minBound <= WideBound
                // (against the single open mesh sheet) yet |w_k - 0.5| <= bound_k for all 20 rays -> all 20 earlyWide
                // attempts fail and fall through cleanly to antipodal_unresolved with AntipodalEarlyExits == 0.
                var sheet = new DMesh3();
                int s0 = sheet.AppendVertex(new Vector3d(0, 0, 0));
                int s1 = sheet.AppendVertex(new Vector3d(1, 0, 0));
                int s2 = sheet.AppendVertex(new Vector3d(1, 1, 0));
                int s3 = sheet.AppendVertex(new Vector3d(0, 1, 0));
                sheet.AppendTriangle(s0, s1, s2);
                sheet.AppendTriangle(s0, s2, s3);
                DMesh3 closedProbe = new GridBox3Generator() {
                    Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0.499, 1.0 - 3e-9, -0.01), new Vector3d(0.501, 1.0 - 1e-9, 0.0))),
                    EdgeVertices = 2
                }.Generate().MakeDMesh();
                ExactMeshBoolean tieOn = NewOp(sheet, closedProbe, Ops.Union, earlyExit: true);
                tieOn.PerPatchOpenWinding = false;
                tieOn.TracedOpenWinding = false;
                ExactMeshBoolean tieOff = NewOp(sheet, closedProbe, Ops.Union, earlyExit: false);
                tieOff.PerPatchOpenWinding = false;
                tieOff.TracedOpenWinding = false;
                Assert.True(tieOn.Compute(), tieOn.Error);
                Assert.True(tieOff.Compute(), tieOff.Error);
                Assert.Equal("", Invariance.Difference(tieOff.Result, tieOn.Result));
                AssertIdenticalAntipodalCounters(tieOff, tieOn, "earlyWide all-20-fail tie");
                Assert.True(tieOn.Counts["antipodal_unresolved"] > 0, "expected all-20-fail tie piece to reach antipodal_unresolved");
                Assert.Equal(tieOn.Counts["antipodal_wide"], tieOn.AntipodalEarlyExits);
            }
        }

        [Fact]
        public void Determinism_Reuse_SerialEqualsParallel_SimilarityAll_AndCancellation()
        {
            DMesh3 a, b;
            MakeRimNearPair(2e-9, out a, out b);

            // 1. Reuse on the same instance (Compute twice + toggle off)
            ExactMeshBoolean op = NewOp(a, b, Ops.Union, earlyExit: true);
            Assert.True(op.Compute(), op.Error);
            AssertValidOpenResult(op, "first Compute");
            DMesh3 first = new DMesh3(op.Result);
            long exits1 = op.AntipodalEarlyExits;
            long sides1 = op.Counts["winding_plane_sides"];
            Assert.True(exits1 > 0);

            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(exits1, op.AntipodalEarlyExits);
            Assert.Equal(sides1, op.Counts["winding_plane_sides"]);

            op.AntipodalEarlyExit = false;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result));
            Assert.Equal(0L, op.AntipodalEarlyExits);
            Assert.True(op.Counts["winding_plane_sides"] > sides1);

            // 2. Serial == Parallel (bit-identical mesh and counters)
            ExactMeshBoolean serial = NewOp(a, b, Ops.Union, earlyExit: true);
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(serial.Compute(), serial.Error);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.Equal("", Invariance.Difference(first, serial.Result));
            Assert.Equal(exits1, serial.AntipodalEarlyExits);
            Assert.Equal(sides1, serial.Counts["winding_plane_sides"]);
            AssertIdenticalAntipodalCounters(op, serial, "serial vs parallel");

            // 3. Similarity invariance (2^k exact transforms bit-identical; non-exact transforms valid and matching off)
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ta = Invariance.Transformed(a, sim);
                DMesh3 tb = Invariance.Transformed(b, sim);
                ExactMeshBoolean r = NewOp(ta, tb, Ops.Union, earlyExit: true);
                Assert.True(r.Compute(), $"{sim.Name}: {r.Error}");
                AssertValidOpenResult(r, sim.Name);
                ExactMeshBoolean rOff = NewOp(ta, tb, Ops.Union, earlyExit: false);
                Assert.True(rOff.Compute(), $"{sim.Name} off: {rOff.Error}");
                Assert.Equal("", Invariance.Difference(rOff.Result, r.Result));
                AssertIdenticalAntipodalCounters(rOff, r, sim.Name);
                if (sim.IsExact) {
                    DMesh3 back = Invariance.MappedBack(r.Result, sim);
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }

            // 4. Pre-cancellation leaves AntipodalEarlyExits == 0 and reuse recovers
            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                ExactMeshBoolean cancelled = NewOp(a, b, Ops.Union, earlyExit: true);
                cancelled.Cancellation = cts.Token;
                Assert.False(cancelled.Compute());
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, cancelled.Status);
                Assert.Equal(0L, cancelled.AntipodalEarlyExits);

                cancelled.Cancellation = CancellationToken.None;
                Assert.True(cancelled.Compute(), cancelled.Error);
                Assert.Equal("", Invariance.Difference(first, cancelled.Result));
                Assert.Equal(exits1, cancelled.AntipodalEarlyExits);
            }
        }

        [Fact]
        public void Cancellation_MidFlight_ResetsEarlyExitCounter_AndReuseRecovers()
        {
            // Mid-flight cancellation during open-winding classification (Class 7: kills dropping AntipodalEarlyExits = 0 in cancelled())
            DMesh3 aDense = OpenBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1), 12, openTop: true);
            DMesh3 bDense = OpenBox(new Vector3d(-0.2, 0.25, 0.2), new Vector3d(0.6, 0.75, 1.0 - 2e-9), 12, openTop: false);
            ExactMeshBoolean denseRef = NewOp(aDense, bDense, Ops.Union, earlyExit: true);
            Assert.True(denseRef.Compute(), denseRef.Error);
            Assert.True(denseRef.AntipodalEarlyExits > 0);

            foreach (int delayMs in new[] { 0, 0, 2, 5, 10, 20 }) {
                using (var flightCts = new CancellationTokenSource()) {
                    ExactMeshBoolean inFlight = NewOp(aDense, bDense, Ops.Union, earlyExit: true);
                    inFlight.Cancellation = flightCts.Token;
                    int stop = 0;
                    TimeSpan delay = TimeSpan.FromMilliseconds(delayMs);
                    var watcher = new Thread(() => {
                        while (Volatile.Read(ref stop) == 0) {
                            if (inFlight.Patches > 0) {
                                var sw = Stopwatch.StartNew();
                                while (sw.Elapsed < delay && Volatile.Read(ref stop) == 0)
                                    Thread.SpinWait(20);
                                flightCts.Cancel();
                                return;
                            }
                            Thread.SpinWait(20);
                        }
                    }) { IsBackground = true };
                    watcher.Start();
                    bool ok = inFlight.Compute();
                    Volatile.Write(ref stop, 1);
                    watcher.Join();

                    if (ok == false) {
                        Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, inFlight.Status);
                        Assert.Null(inFlight.Result);
                        Assert.Equal(0L, inFlight.AntipodalEarlyExits);
                        inFlight.Cancellation = CancellationToken.None;
                        Assert.True(inFlight.Compute(), inFlight.Error);
                        AssertValidOpenResult(inFlight, $"post-mid-cancel reuse ({delayMs} ms)");
                    }
                    Assert.Equal("", Invariance.Difference(denseRef.Result, inFlight.Result));
                    Assert.Equal(denseRef.AntipodalEarlyExits, inFlight.AntipodalEarlyExits);
                }
            }
        }
    }
}
