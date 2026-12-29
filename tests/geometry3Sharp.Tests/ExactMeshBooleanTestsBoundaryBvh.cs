// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2409 open-classification lever 1: BoundaryBound BVH in ExactMeshBoolean.gradient_bound().
    /// Uses only base-compatible APIs so tools/new_tests_on_base.py can compile and run every test
    /// here directly against origin/master (tightness and work assertions fail on master).
    /// </summary>
    public class ExactMeshBooleanTestsBoundaryBvh
    {
        static readonly BigInteger PiLowerNum = BigInteger.Parse("314159265358979323846264338327950288419716939937510582097494459");
        static readonly BigInteger PiDen = BigInteger.Pow(10, 62);

        // Exact rational upper bound for min(length / (4 pi d^2), 1 / (2 pi d)) in units of 2^-shift,
        // rounded up (using PiLowerNum / PiDen < pi so each term is strictly >= the real Biot-Savart bound).
        static BigInteger ExactTermScaled(double length, double d, int shift)
        {
            if (length == 0)
                return BigInteger.Zero;
            BigInteger mL, md; int eL, ed;
            ExactPoint3.Decompose(length, out mL, out eL);
            ExactPoint3.Decompose(d, out md, out ed);

            // Term 1: mL * 2^eL / (4 * (PiLowerNum / PiDen) * md^2 * 2^(2*ed)) * 2^shift
            int k1 = eL - 2 * ed + shift;
            BigInteger num1 = mL * PiDen, den1 = 4 * PiLowerNum * md * md;
            if (k1 >= 0) num1 <<= k1; else den1 <<= -k1;
            BigInteger t1 = (num1 + den1 - 1) / den1;

            // Term 2: 1 / (2 * (PiLowerNum / PiDen) * md * 2^ed) * 2^shift
            int k2 = shift - ed;
            BigInteger num2 = PiDen, den2 = 2 * PiLowerNum * md;
            if (k2 >= 0) num2 <<= k2; else den2 <<= -k2;
            BigInteger t2 = (num2 + den2 - 1) / den2;

            return BigInteger.Min(t1, t2);
        }

        static bool DoubleAtLeastScaled(double v, BigInteger scaled, int shift)
        {
            if (double.IsPositiveInfinity(v))
                return true;
            if (double.IsNaN(v) || v < 0)
                return false;
            BigInteger mv; int ev;
            ExactPoint3.Decompose(v, out mv, out ev);
            int k = ev + shift;
            if (k >= 0)
                return (mv << k) >= scaled;
            return mv >= (scaled << -k);
        }

        static Vector3d[] MakeRingSegments(int ns, double radius, Vector3d center, Vector3d uAxis, Vector3d vAxis, double zJitter, Random rng)
        {
            var pts = new Vector3d[ns];
            Vector3d wAxis = uAxis.Cross(vAxis);
            for (int i = 0; i < ns; ++i) {
                double ang = 2.0 * Math.PI * i / ns;
                double r = radius * (1.0 + (rng != null ? (rng.NextDouble() - 0.5) * 0.08 : 0.0));
                double z = zJitter != 0 && rng != null ? (rng.NextDouble() - 0.5) * zJitter : 0.0;
                Vector3d p = center + uAxis * (r * Math.Cos(ang)) + vAxis * (r * Math.Sin(ang)) + wAxis * z;
                pts[i] = new Vector3d(Math.Round(p.x), Math.Round(p.y), Math.Round(p.z));
            }
            var segs = new Vector3d[2 * ns];
            for (int i = 0; i < ns; ++i) {
                segs[2 * i] = pts[i];
                segs[2 * i + 1] = pts[(i + 1) % ns];
            }
            return segs;
        }

        [Fact]
        public void GradientBound_RandomProceduralRings_IsConservativeAgainstExactPerSegmentSum_AndTightInsideHollowRing()
        {
            var rng = new Random(24091);
            int checkedFinite = 0, checkedInf = 0;
            int[] sizes = { 5, 8, 17, 64, 180 };

            foreach (int ns in sizes) {
                for (int ringKind = 0; ringKind < 4; ++ringKind) {
                    Vector3d center, uAxis, vAxis;
                    double radius = 1e6;
                    double zJitter = 0;
                    if (ringKind == 0) {
                        // Flat planar ring in z = 0 (1087141 regime)
                        center = Vector3d.Zero;
                        uAxis = Vector3d.AxisX;
                        vAxis = Vector3d.AxisY;
                    } else if (ringKind == 1) {
                        // Tilted 3D ring with jitter
                        center = new Vector3d(2e5, -3e5, 4e5);
                        Vector3d a = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5).Normalized;
                        Vector3d b = a.Cross(Math.Abs(a.x) < 0.8 ? Vector3d.AxisX : Vector3d.AxisY).Normalized;
                        uAxis = b;
                        vAxis = a.Cross(b).Normalized;
                        zJitter = 5e4;
                    } else if (ringKind == 2) {
                        // Far-from-origin planar ring (large s, large near = 1e-3 s)
                        center = new Vector3d(1e8, -2e8, 1.5e8);
                        uAxis = Vector3d.AxisX;
                        vAxis = Vector3d.AxisY;
                        radius = 2e7;
                    } else {
                        // Two concentric planar rings (multi-loop boundary)
                        center = new Vector3d(0, 0, -5e5);
                        uAxis = Vector3d.AxisX;
                        vAxis = Vector3d.AxisY;
                    }

                    Vector3d[] segs;
                    if (ringKind == 3) {
                        int n1 = ns / 2, n2 = ns - n1;
                        Vector3d[] r1 = MakeRingSegments(n1, radius, center, uAxis, vAxis, 0, rng);
                        Vector3d[] r2 = MakeRingSegments(n2, radius * 0.45, center, uAxis, vAxis, 0, rng);
                        segs = new Vector3d[r1.Length + r2.Length];
                        Array.Copy(r1, 0, segs, 0, r1.Length);
                        Array.Copy(r2, 0, segs, r1.Length, r2.Length);
                    } else {
                        segs = MakeRingSegments(ns, radius, center, uAxis, vAxis, zJitter, rng);
                    }

                    ExactMeshBoolean.BoundaryBound bb = ExactMeshBoolean.boundary_bound(segs);

                    for (int q = 0; q < 20; ++q) {
                        Vector3d p;
                        if (q < 8) {
                            // Inside the hollow center, slightly above the ring plane
                            double rr = radius * 0.25 * rng.NextDouble();
                            double ang = 2.0 * Math.PI * rng.NextDouble();
                            double dz = (0.006 + 0.02 * rng.NextDouble()) * radius;
                            p = center + uAxis * (rr * Math.Cos(ang)) + vAxis * (rr * Math.Sin(ang)) + uAxis.Cross(vAxis) * dz;
                        } else if (q < 14) {
                            // Near a boundary segment (some finite, some < near -> +infinity)
                            int t = rng.Next(ns);
                            Vector3d mid = 0.5 * (segs[2 * t] + segs[2 * t + 1]);
                            double off = (q % 2 == 0 ? 0.0002 : 0.05) * radius;
                            p = mid + new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * off;
                        } else {
                            // Far exterior box
                            p = center + new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5) * (8.0 * radius);
                        }
                        double half = (1.0 + 50.0 * rng.NextDouble()) * 1e2;
                        var box = new[] {
                            Math.Round(p.x - half), Math.Round(p.y - half), Math.Round(p.z - half),
                            Math.Round(p.x + half), Math.Round(p.y + half), Math.Round(p.z + half)
                        };

                        double bvh = ExactMeshBoolean.gradient_bound(box, bb);

                        // Independent exact per-segment Biot-Savart sum using BigInteger rational arithmetic
                        double s = bb.Size;
                        for (int c = 0; c < 6; ++c)
                            s = MathUtil.MaxExact(s, 3 * Math.Abs(box[c]));
                        double near = 1e-3 * s, slack = 1e-12 * s;
                        const int Shift = 200;
                        BigInteger exactSum = BigInteger.Zero;
                        bool anyNear = false;
                        for (int t = 0; t < ns; ++t) {
                            double dt = ExactMeshBoolean.box_distance(box, 0, bb.Boxes, 6 * t) - slack;
                            if (!(dt >= near)) {
                                anyNear = true;
                                break;
                            }
                            exactSum += ExactTermScaled(bb.Lengths[t], dt, Shift);
                        }

                        if (anyNear) {
                            Assert.True(double.IsPositiveInfinity(bvh), $"ns={ns} kind={ringKind} q={q}: expected +inf, got {bvh}");
                            checkedInf++;
                        } else {
                            Assert.True(!double.IsNaN(bvh) && !double.IsInfinity(bvh) && bvh > 0, $"ns={ns} kind={ringKind} q={q}: expected finite positive bound, got {bvh}");
                            Assert.True(DoubleAtLeastScaled(bvh, exactSum, Shift),
                                $"ns={ns} kind={ringKind} q={q}: BVH bound {bvh:R} fell below exact per-segment sum");
                            checkedFinite++;
                        }
                    }
                }
            }
            Assert.True(checkedFinite > 250 && checkedInf > 15, $"finite={checkedFinite}, inf={checkedInf}");

            // Tightness check on a hollow planar ring (1087141 regime): this assertion FAILS on origin/master
            // where gradient_bound takes the single-box b.All shortcut at dz = 0.01 * R instead of refining the ring.
            Vector3d[] hollowRing = MakeRingSegments(128, 1e6, Vector3d.Zero, Vector3d.AxisX, Vector3d.AxisY, 0, null);
            ExactMeshBoolean.BoundaryBound ringBb = ExactMeshBoolean.boundary_bound(hollowRing);
            double[] centerBox = { -1e4, -1e4, 1e4, 1e4, 1e4, 2e4 };
            double sRing = ringBb.Size;
            for (int c = 0; c < 6; ++c)
                sRing = MathUtil.MaxExact(sRing, 3 * Math.Abs(centerBox[c]));
            double dAll = ExactMeshBoolean.box_distance(centerBox, 0, ringBb.All, 0) - 1e-12 * sRing;
            Assert.True(dAll >= 1e-3 * sRing, "query box must be in the d >= near regime of b.All");
            double oldFlatBound = ExactMeshBoolean.sum_bound(ExactMeshBoolean.far_term(ringBb.Total, 128, dAll), ringBb);
            double newBvhBound = ExactMeshBoolean.gradient_bound(centerBox, ringBb);
            Assert.True(newBvhBound * 50.0 < oldFlatBound,
                $"expected BVH bound at hollow ring center to be >50x tighter than b.All shortcut: bvh={newBvhBound:G6}, old={oldFlatBound:G6}, ratio={oldFlatBound / newBvhBound:F1}x");
        }

        // Open cylindrical cup with a flat planar boundary rim in z = 0 (4 * perQuad algebraic rational polygon
        // segments around radius R, zero libm calls so input vertices are bit-identical across every runtime/OS).
        static DMesh3 OpenFlatRimCup(int perQuad, int rings, double radius, double height)
        {
            int nSeg = 4 * perQuad;
            var m = new DMesh3();
            var ringV = new int[rings + 1, nSeg];
            for (int r = 0; r <= rings; ++r) {
                double tf = (double)r / rings;
                double z = Math.Round(height * tf * 1024.0) / 1024.0;
                double rad = radius * (1.0 - 0.15 * tf * tf);
                for (int q = 0; q < 4; ++q) {
                    for (int j = 0; j < perQuad; ++j) {
                        double t = (double)j / perQuad;
                        double d = 1.0 + t * t;
                        double cx = (1.0 - t * t) / d;
                        double cy = (2.0 * t) / d;
                        double ux = q == 0 ? cx : (q == 1 ? -cy : (q == 2 ? -cx : cy));
                        double uy = q == 0 ? cy : (q == 1 ? cx : (q == 2 ? -cy : -cx));
                        double vx = Math.Round(rad * ux * 1024.0) / 1024.0;
                        double vy = Math.Round(rad * uy * 1024.0) / 1024.0;
                        ringV[r, q * perQuad + j] = m.AppendVertex(new Vector3d(vx, vy, z));
                    }
                }
            }
            for (int r = 0; r < rings; ++r) {
                for (int i = 0; i < nSeg; ++i) {
                    int ni = (i + 1) % nSeg;
                    m.AppendTriangle(ringV[r, i], ringV[r, ni], ringV[r + 1, ni]);
                    m.AppendTriangle(ringV[r, i], ringV[r + 1, ni], ringV[r + 1, i]);
                }
            }
            int apex = m.AppendVertex(new Vector3d(0, 0, height + 1.0));
            for (int i = 0; i < nSeg; ++i) {
                int ni = (i + 1) % nSeg;
                m.AppendTriangle(ringV[rings, i], ringV[rings, ni], apex);
            }
            return m;
        }

        // Open finely-subdivided wavy sheet hovering slightly above z = 0 (pure polynomial, zero libm calls).
        static DMesh3 OpenWavySheet(int nx, int ny, double xMin, double xMax, double yMin, double yMax, double baseZ)
        {
            var m = new DMesh3();
            var vid = new int[nx + 1, ny + 1];
            for (int ix = 0; ix <= nx; ++ix) {
                double u = (double)ix / nx;
                double x = Math.Round((xMin + (xMax - xMin) * u) * 1024.0) / 1024.0;
                double u2 = 2.0 * u - 1.0;
                for (int iy = 0; iy <= ny; ++iy) {
                    double v = (double)iy / ny;
                    double y = Math.Round((yMin + (yMax - yMin) * v) * 1024.0) / 1024.0;
                    double v2 = 2.0 * v - 1.0;
                    double z = Math.Round((baseZ + 0.18 * (u2 * u2 - v2 * v2) * (1.0 - 0.5 * u2 * v2)) * 1024.0) / 1024.0;
                    vid[ix, iy] = m.AppendVertex(new Vector3d(x, y, z));
                }
            }
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                    m.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
                }
            }
            return m;
        }

        static void BuildHollowRingScene(out DMesh3 cup, out DMesh3 sheet)
        {
            // Cup rim lies in z = 0 at radius 20 (96 boundary segments).
            // Sheet spans [-11, 23] x [-11, 11] at z ~ 0.65 (d_all ~ 0.47 >= near ~ 0.08),
            // intersecting the cup wall at x ~ 20 while its interior lies well inside the hollow z = 0 ring.
            cup = OpenFlatRimCup(perQuad: 24, rings: 4, radius: 20.0, height: 8.0);
            sheet = OpenWavySheet(nx: 22, ny: 16, xMin: -11.0, xMax: 23.0, yMin: -11.0, yMax: 11.0, baseZ: 0.65);
        }

        static ExactMeshBoolean NewOp(DMesh3 a, DMesh3 b, Ops op, bool safeRounding = false)
        {
            return new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), op) {
                AllowOpenMeshes = true,
                AntipodalMaxBoundarySegments = 20000,
                AntipodalTreeMinSegments = 64,
                PerPatchOpenWinding = true,
                TracedOpenWinding = true,
                TracedAcrossEdges = true,
                TracedSurfaceCarry = true,
                SafeRounding = safeRounding
            };
        }

        static ulong MeshBitHash(DMesh3 m)
        {
            ulong h = 14695981039346656037UL;
            Action<ulong> mix = v => { h ^= v; h *= 1099511628211UL; };
            mix((ulong)m.VertexCount);
            mix((ulong)m.TriangleCount);
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                mix((ulong)vid);
                mix((ulong)BitConverter.DoubleToInt64Bits(v.x));
                mix((ulong)BitConverter.DoubleToInt64Bits(v.y));
                mix((ulong)BitConverter.DoubleToInt64Bits(v.z));
            }
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                mix((ulong)tid);
                mix((ulong)t.a);
                mix((ulong)t.b);
                mix((ulong)t.c);
            }
            return h;
        }

        static void AssertValidOpenResult(ExactMeshBoolean r, string what)
        {
            Assert.True(r.Status == ExactMeshBoolean.BooleanStatus.Success, $"{what}: {r.Status} {r.Error}");
            Assert.True(r.Result != null && r.Result.TriangleCount > 0, $"{what}: empty result");
            Assert.True(Invariance.AllFinite(r.Result), $"{what}: non-finite output");
            if (r.SafeRounding)
                Assert.True(r.RoundingClean, $"{what}: rounding not clean");
            MeshRobustRepair.Defects defects = MeshRobustRepair.FindDefects(r.Result, false);
            MeshRobustRepair.Defects allowed = MeshRobustRepair.Defects.NotClosed | MeshRobustRepair.Defects.DegenerateTriangles;
            Assert.Equal(MeshRobustRepair.Defects.None, defects & ~allowed);
        }

        [Fact]
        public void HollowRingOpenBoolean_MatchesMasterPinnedHash_AndReducesAntipodalWork()
        {
            BuildHollowRingScene(out DMesh3 cup, out DMesh3 sheet);

            ExactMeshBoolean uRaw = NewOp(cup, sheet, Ops.Union, safeRounding: false);
            Assert.True(uRaw.Compute(), uRaw.Error);
            AssertValidOpenResult(uRaw, "Union raw");

            ExactMeshBoolean uSafe = NewOp(cup, sheet, Ops.Union, safeRounding: true);
            uSafe.VerifyTracedOpenWinding = true;
            Assert.True(uSafe.Compute(), uSafe.Error);
            AssertValidOpenResult(uSafe, "Union safe");
            Assert.Equal(0L, uSafe.TracedMismatches);

            ExactMeshBoolean dRaw = NewOp(cup, sheet, Ops.Difference, safeRounding: false);
            dRaw.VerifyTracedOpenWinding = true;
            Assert.True(dRaw.Compute(), dRaw.Error);
            AssertValidOpenResult(dRaw, "Difference raw");
            Assert.Equal(0L, dRaw.TracedMismatches);

            // L1 per-patch path (piece_cost routes through gradient_bound's BVH): zero mismatches, bit-identical output.
            ExactMeshBoolean uL1 = NewOp(cup, sheet, Ops.Union, safeRounding: false);
            uL1.TracedOpenWinding = false;
            uL1.VerifyPerPatchOpenWinding = true;
            Assert.True(uL1.Compute(), uL1.Error);
            AssertValidOpenResult(uL1, "Union L1");
            Assert.Equal(0L, uL1.PerPatchMismatches);
            Assert.Equal("", Invariance.Difference(uRaw.Result, uL1.Result));

            // Master-pinned bit-identical output hashes (verified on both net10.0 and net48, and against origin/master).
            Assert.Equal(0x9DF87B2E53A8C029UL, MeshBitHash(uRaw.Result));
            Assert.Equal(0x9DF87B2E53A8C029UL, MeshBitHash(uSafe.Result));
            Assert.Equal(0x5FC17E1E53895229UL, MeshBitHash(dRaw.Result));

            // Work assertions that fail without the BoundaryBound BVH: evaluations of the boundary tree, decided or not
            // (with it 2730 and TracedSurfaceCarried=928, without it 3247 and 384).
            long evaluations = 0;
            foreach (string name in new[] { "antipodal_hierarchical", "antipodal_hierarchical_fallbacks" })
                evaluations += uRaw.Counts.ContainsKey(name) ? uRaw.Counts[name] : 0;
            Assert.True(evaluations < 3000, $"expected BoundaryBound BVH to cut the evaluations of the boundary tree below 3000, got {evaluations}");
            Assert.True(uRaw.TracedSurfaceCarried > 700,
                $"expected BoundaryBound BVH to lift TracedSurfaceCarried above 700, got {uRaw.TracedSurfaceCarried}");
        }

        [Fact]
        public void HollowRingOpenBoolean_SimilarityAll_ExactScalesBitIdentical()
        {
            BuildHollowRingScene(out DMesh3 cup, out DMesh3 sheet);
            ExactMeshBoolean baseline = NewOp(cup, sheet, Ops.Union, safeRounding: false);
            Assert.True(baseline.Compute(), baseline.Error);
            AssertValidOpenResult(baseline, "baseline");
            long baseHier = baseline.Counts.ContainsKey("antipodal_hierarchical") ? baseline.Counts["antipodal_hierarchical"] : 0;
            long baseCross = baseline.Counts.ContainsKey("l2_cross_steps") ? baseline.Counts["l2_cross_steps"] : 0;

            foreach (Similarity sim in Similarity.All()) {
                DMesh3 ca = Invariance.Transformed(cup, sim);
                DMesh3 cb = Invariance.Transformed(sheet, sim);
                ExactMeshBoolean op = NewOp(ca, cb, Ops.Union, safeRounding: false);
                Assert.True(op.Compute(), $"{sim.Name}: {op.Error}");
                AssertValidOpenResult(op, sim.Name);

                if (sim.IsExact) {
                    DMesh3 back = Invariance.MappedBack(op.Result, sim);
                    Assert.Equal("", Invariance.Difference(baseline.Result, back));
                    long simHier = op.Counts.ContainsKey("antipodal_hierarchical") ? op.Counts["antipodal_hierarchical"] : 0;
                    long simCross = op.Counts.ContainsKey("l2_cross_steps") ? op.Counts["l2_cross_steps"] : 0;
                    Assert.Equal(baseHier, simHier);
                    Assert.Equal(baseCross, simCross);
                    Assert.Equal(baseline.TracedSurfaceCarried, op.TracedSurfaceCarried);
                    Assert.Equal(baseline.TracedSurfaceReplayed, op.TracedSurfaceReplayed);
                } else {
                    // Non-exact similarity (rotation / non-power-of-two scale / UTM): triangle count stays close to baseline.
                    int diff = Math.Abs(op.Result.TriangleCount - baseline.Result.TriangleCount);
                    Assert.True(diff <= baseline.Result.TriangleCount / 20 + 20,
                        $"{sim.Name}: unexpected triangle count {op.Result.TriangleCount} vs baseline {baseline.Result.TriangleCount}");
                }
            }
        }

        [Fact]
        public void HollowRingOpenBoolean_SerialEqualsParallel_RepeatedAndReused()
        {
            BuildHollowRingScene(out DMesh3 cup, out DMesh3 sheet);

            ExactMeshBoolean par1 = NewOp(cup, sheet, Ops.Union, safeRounding: false);
            Assert.True(par1.Compute(), par1.Error);
            AssertValidOpenResult(par1, "par1");

            ExactMeshBoolean par2 = NewOp(cup, sheet, Ops.Union, safeRounding: false);
            Assert.True(par2.Compute(), par2.Error);
            Assert.Equal("", Invariance.Difference(par1.Result, par2.Result));

            ExactMeshBoolean ser = NewOp(cup, sheet, Ops.Union, safeRounding: false);
            bool prevSerial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(ser.Compute(), ser.Error);
            } finally {
                gParallel.SerialOnThisThread = prevSerial;
            }
            Assert.Equal("", Invariance.Difference(par1.Result, ser.Result));
            Assert.Equal(par1.Counts["antipodal_hierarchical"], ser.Counts["antipodal_hierarchical"]);
            Assert.Equal(par1.Counts["l2_cross_steps"], ser.Counts["l2_cross_steps"]);
            Assert.Equal(par1.TracedSurfaceCarried, ser.TracedSurfaceCarried);
            Assert.Equal(par1.TracedSurfaceReplayed, ser.TracedSurfaceReplayed);

            // Reuse the same instance across two Compute() calls
            Assert.True(par1.Compute(), par1.Error);
            Assert.Equal("", Invariance.Difference(ser.Result, par1.Result));
            Assert.Equal(ser.Counts["antipodal_hierarchical"], par1.Counts["antipodal_hierarchical"]);
            Assert.Equal(ser.TracedSurfaceCarried, par1.TracedSurfaceCarried);
            Assert.Equal(ser.TracedSurfaceReplayed, par1.TracedSurfaceReplayed);
        }
    }
}
