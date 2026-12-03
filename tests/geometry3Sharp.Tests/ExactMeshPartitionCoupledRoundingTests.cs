using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Verification &amp; regression suite for internal complex-aware coupled rounding escalation in
    /// <see cref="ExactMeshPartition"/> (see docs/design/EXACT_PARTITION_COUPLED_ROUNDING.md).
    /// Covers all 5 procedural stress families (A-E), strict <see cref="MeshRobustRepair.NotCleanReason"/> checks,
    /// nested-cavity area-floor propagation, B0-clean bit-identity, edge-collapse and anti-tunneling regressions,
    /// shell-based cross-material nesting audit, <see cref="Similarity.All"/> and extreme 2^k bit-identity,
    /// reuse &amp; serial-vs-parallel determinism, provenance, cancellation, and range refusal.
    /// </summary>
    public class ExactMeshPartitionCoupledRoundingTests
    {
        // Standard UTM zone 32U offset matching Similarity.Utm (never 5.2e6 / 5.6e6).
        const double UtmEasting = 632117.25;
        const double UtmNorthing = 5712043.5;
        const double UtmElevation = 113.75;

        public static IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d extents = 0.5 * (max - min);
            return new GridBox3Generator { Box = new Box3d(center, extents), EdgeVertices = 2 }.Generate().MakeDMesh();
        }

        static DMesh3 MakeRotatedBox(Vector3d center, Vector3d halfExtents, Quaterniond rot)
        {
            var m = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, halfExtents), EdgeVertices = 2 }.Generate().MakeDMesh();
            MeshTransforms.Rotate(m, Vector3d.Zero, rot);
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 MakeTet(Vector3d p, Vector3d q0, Vector3d q1, Vector3d q2)
        {
            if (ExactPredicates.Orient3d(q0, q1, q2, p) > 0) {
                Vector3d tmp = q1; q1 = q2; q2 = tmp;
            }
            var tet = new DMesh3();
            int vp = tet.AppendVertex(p);
            int v0 = tet.AppendVertex(q0);
            int v1 = tet.AppendVertex(q1);
            int v2 = tet.AppendVertex(q2);
            tet.AppendTriangle(v0, v1, v2);
            tet.AppendTriangle(v0, v2, vp);
            tet.AppendTriangle(v2, v1, vp);
            tet.AppendTriangle(v1, v0, vp);
            return tet;
        }

        static DMesh3 MakeWedge(double angleDeg, double x0, double x1, double z0, double z1)
        {
            double rad = angleDeg * Math.PI / 180.0;
            double dx = x1 - x0;
            double dy = dx * Math.Tan(rad);
            var m = new DMesh3();
            int v0 = m.AppendVertex(new Vector3d(x0, 0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, 0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, dy, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, 0, z1));
            int v4 = m.AppendVertex(new Vector3d(x1, 0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, dy, z1));
            m.AppendTriangle(v0, v2, v1);
            m.AppendTriangle(v3, v4, v5);
            m.AppendTriangle(v0, v1, v4);
            m.AppendTriangle(v0, v4, v3);
            m.AppendTriangle(v1, v2, v5);
            m.AppendTriangle(v1, v5, v4);
            m.AppendTriangle(v2, v0, v3);
            m.AppendTriangle(v2, v3, v5);
            return m;
        }

        static DMesh3 TransformMesh(DMesh3 src, Similarity sim)
        {
            var copy = new DMesh3(src);
            foreach (int vid in copy.VertexIndices())
                copy.SetVertex(vid, sim.Apply(copy.GetVertex(vid)));
            return copy;
        }

        static DMesh3 ScaleMeshPow2(DMesh3 src, int exp)
        {
            var copy = new DMesh3(src);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d v = copy.GetVertex(vid);
                copy.SetVertex(vid, new Vector3d(
                    ExactMeshBoolean.ldexp_exact(v.x, exp),
                    ExactMeshBoolean.ldexp_exact(v.y, exp),
                    ExactMeshBoolean.ldexp_exact(v.z, exp)));
            }
            return copy;
        }

        static double UlpOf(double x)
        {
            double ax = Math.Abs(x);
            if (ax == 0.0 || double.IsNaN(ax) || double.IsInfinity(ax)) return double.Epsilon;
            long bits = BitConverter.DoubleToInt64Bits(ax);
            int e = (int)((bits >> 52) & 0x7FF) - 1023;
            int uExp = e - 52;
            if (uExp < -1022) return double.Epsilon;
            return BitConverter.Int64BitsToDouble((long)(uExp + 1023) << 52);
        }

        // Canonical B1 repro (Family A): flat tet protruding ~1 ulp out of a rotated box face.
        static DMesh3[] MakeB1CanonicalFixture()
        {
            var rot = new Quaterniond(new Vector3d(-0.4112801700796736, -0.44284139037547204, 0.7967057955541391), 37.4566351400952);
            var boxB = MakeRotatedBox(new Vector3d(0.125, 0.25, -1), new Vector3d(3, 3, 1), rot);
            var P = new Vector3d(1.063783051644427, 0.11520864507639227, 0.44931627762301596);
            var Q0 = new Vector3d(1.2616597502820914, 0.3387979863807363, 0.47851591103421687);
            var Q1 = new Vector3d(0.7902790230357921, 0.17039325479155337, 0.33908830846168053);
            var Q2 = new Vector3d(1.1394103816157009, -0.16356530594327243, 0.5303446133723184);
            var tetA = MakeTet(P, Q0, Q1, Q2);
            return new[] { tetA, boxB };
        }

        // Family B: Thick lever-arm inverted tet tip (~50 ulp height, fails B0 zero-absorption).
        static DMesh3[] MakeLeverArmFixture()
        {
            Vector3d axis = new Vector3d(0.37, -0.61, 0.70);
            axis.Normalize();
            Quaterniond q = Quaterniond.AxisAngleD(axis, 53.0);
            Vector3d shift = new Vector3d(0.11, -0.17, -1.0);
            var boxB = MakeRotatedBox(shift, new Vector3d(4.0, 4.0, 1.0), q);
            Vector3d nTop = (q * Vector3d.AxisZ).Normalized;
            Vector3d u = nTop.Cross(Vector3d.AxisX).Normalized;
            Vector3d v = nTop.Cross(u).Normalized;
            Vector3d faceCenter = shift + nTop * 1.0;

            double ulp = UlpOf(4.0);
            double h = 48.0 * ulp;
            double dDepth = 1.1 * h;
            Vector3d Q0 = faceCenter + u * (-0.5) - nTop * dDepth;
            Vector3d Q1 = faceCenter + u * (0.5) - nTop * dDepth;
            Vector3d Q2 = faceCenter + v * 5e-4 - nTop * dDepth;
            Vector3d P = faceCenter + v * 0.18 + nTop * h;
            var tetA = MakeTet(P, Q0, Q1, Q2);
            return new[] { tetA, boxB };
        }

        // Family C: Unabsorbable sandwiched 3-material slice (~10 ulp gap, > 4 ulp absorption cap).
        static DMesh3[] MakeSandwiched3MatFixture()
        {
            Vector3d axis = new Vector3d(-0.52, 0.31, 0.79);
            axis.Normalize();
            Quaterniond q = Quaterniond.AxisAngleD(axis, 41.0);
            Vector3d shift = new Vector3d(0.08, -0.12, 0.0);
            Vector3d nTop = (q * Vector3d.AxisZ).Normalized;
            Vector3d u = nTop.Cross(Vector3d.AxisX).Normalized;

            double gap = 10.0 * UlpOf(3.0);
            var boxBot = MakeRotatedBox(shift - nTop * 1.0, new Vector3d(3.0, 3.0, 1.0), q);
            Quaterniond qTop = Quaterniond.AxisAngleD(u, 2e-12) * q;
            var boxTop = MakeRotatedBox(shift + nTop * (1.0 + gap), new Vector3d(3.0, 3.0, 1.0), qTop);

            Vector3d axisMid = new Vector3d(0.41, 0.82, -0.39);
            axisMid.Normalize();
            var midBox = MakeRotatedBox(shift, new Vector3d(0.6, 0.6, 0.6), Quaterniond.AxisAngleD(axisMid, 67.0));
            return new[] { midBox, boxBot, boxTop };
        }

        // Family D: Acute 3-material wedge in rotated or UTM (5712043.5) frame.
        static DMesh3[] MakeAcuteWedge3MatFixture(bool utm)
        {
            Vector3d axis = new Vector3d(0.28, -0.73, 0.62);
            axis.Normalize();
            Quaterniond q = Quaterniond.AxisAngleD(axis, 29.0);
            Vector3d shift = utm
                ? new Vector3d(UtmEasting, UtmNorthing, UtmElevation)
                : new Vector3d(0.1, -0.2, 0.3);

            var b0 = MakeBox(new Vector3d(-1, -1, -1), new Vector3d(1, 1, 1));
            var b1 = MakeBox(new Vector3d(-0.2, -1.2, -0.8), new Vector3d(1.2, 2e-15, 0.8));
            var w = MakeWedge(1e-7, -0.2, 1.4, -0.9, 0.9);
            var inputs = new[] { b0, b1, w };
            for (int i = 0; i < inputs.Length; ++i) {
                MeshTransforms.Rotate(inputs[i], Vector3d.Zero, q);
                MeshTransforms.Translate(inputs[i], shift);
            }
            return inputs;
        }

        // Family E: Near-coplanar 3-material grazing tet embedded between two stacked boxes (creates cavity shell in top box).
        static DMesh3[] MakeNearCoplanarCavityFixture(bool rotated)
        {
            double height = 24.0 * UlpOf(2.0);
            var bot = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 1));
            var top = MakeBox(new Vector3d(0, 0, 1), new Vector3d(2, 2, 2));
            var tet = new DMesh3();
            int a = tet.AppendVertex(new Vector3d(0.2, 0.2, 1.0));
            int b = tet.AppendVertex(new Vector3d(1.8, 0.2, 1.0));
            int c = tet.AppendVertex(new Vector3d(1.0, 1.8, 1.0));
            int d = tet.AppendVertex(new Vector3d(0.5, 0.5, 1.0 + height));
            tet.AppendTriangle(a, c, b);
            tet.AppendTriangle(a, b, d);
            tet.AppendTriangle(b, c, d);
            tet.AppendTriangle(c, a, d);
            var inputs = new[] { bot, tet, top };
            if (rotated) {
                Vector3d axis = new Vector3d(-0.44, 0.68, 0.58);
                axis.Normalize();
                Quaterniond q = Quaterniond.AxisAngleD(axis, 31.0);
                Vector3d shift = new Vector3d(0.1, 0.2, 0.3);
                for (int i = 0; i < inputs.Length; ++i) {
                    MeshTransforms.Rotate(inputs[i], Vector3d.Zero, q);
                    MeshTransforms.Translate(inputs[i], shift);
                }
            }
            return inputs;
        }

        static void AssertFiniteAndCleanPartition(ExactMeshPartition part, string label, bool allowPinchContact = false)
        {
            Assert.Equal(PartitionStatus.Success, part.Status);
            Assert.True(part.RoundingClean, $"{label}: RoundingClean false ({part.Error})");
            Assert.NotNull(part.Complex);
            Assert.True(part.Complex.TriangleCount > 0, $"{label}: empty complex");
            if (part.Counts != null && part.Counts.TryGetValue("partition_coupled_nesting_violations", out long nv))
                Assert.Equal(0L, nv);

            foreach (int vid in part.Complex.VertexIndices()) {
                Vector3d p = part.Complex.GetVertex(vid);
                Assert.False(double.IsNaN(p.x) || double.IsInfinity(p.x), $"{label}: non-finite x");
                Assert.False(double.IsNaN(p.y) || double.IsInfinity(p.y), $"{label}: non-finite y");
                Assert.False(double.IsNaN(p.z) || double.IsInfinity(p.z), $"{label}: non-finite z");
            }

            Assert.True(part.MaterialIds.Length > 0, $"{label}: no materials");
            foreach (int m in part.MaterialIds) {
                DMesh3 mat = part.ExtractMaterial(m);
                Assert.True(mat.TriangleCount >= 4, $"{label} mat {m}: too few triangles");
                Assert.True(part.ExactMaterialVolumes.TryGetValue(m, out var vol), $"{label} mat {m}: missing volume");
                Assert.False(double.IsNaN(vol.Lo) || double.IsInfinity(vol.Lo) || double.IsNaN(vol.Hi) || double.IsInfinity(vol.Hi),
                    $"{label} mat {m}: non-finite exact volume [{vol.Lo}, {vol.Hi}]");
                Assert.True(vol.Lo <= vol.Hi && vol.Hi > 0.0, $"{label} mat {m}: non-positive exact volume upper bound [{vol.Lo}, {vol.Hi}]");

                if (!allowPinchContact) {
                    string reason = MeshRobustRepair.NotCleanReason(mat);
                    Assert.True(string.IsNullOrEmpty(reason), $"{label} mat {m}: NotCleanReason=\"{reason}\"");
                } else {
                    string noSi = MeshRobustRepair.NotCleanReason(mat, checkSelfIntersections: false);
                    Assert.True(string.IsNullOrEmpty(noSi), $"{label} mat {m}: NotCleanReason(checkSI=false)=\"{noSi}\"");
                    foreach (var comp in MeshConnectedComponents.Separate(mat)) {
                        string compReason = MeshRobustRepair.NotCleanReason(comp, checkSelfIntersections: true);
                        Assert.True(string.IsNullOrEmpty(compReason), $"{label} mat {m} comp: NotCleanReason=\"{compReason}\"");
                    }
                }
            }
        }

        static void AssertBitIdenticalPartitions(ExactMeshPartition a, ExactMeshPartition b, string label, double scaleAtoB = 1.0)
        {
            Assert.Equal(a.Status, b.Status);
            Assert.Equal(a.RoundingClean, b.RoundingClean);
            Assert.Equal(a.MaterialIds, b.MaterialIds);
            Assert.Equal(a.AbsorbedCells.Count, b.AbsorbedCells.Count);
            if (a.Complex == null || b.Complex == null) {
                Assert.Equal(a.Complex == null, b.Complex == null);
                return;
            }
            Assert.Equal(a.Complex.VertexCount, b.Complex.VertexCount);
            Assert.Equal(a.Complex.TriangleCount, b.Complex.TriangleCount);
            double invScale = 1.0 / scaleAtoB;
            for (int v = 0; v < a.Complex.MaxVertexID; ++v) {
                if (!a.Complex.IsVertex(v)) continue;
                Assert.True(b.Complex.IsVertex(v), $"{label}: vertex {v} missing");
                Vector3d pa = a.Complex.GetVertex(v);
                Vector3d pb = b.Complex.GetVertex(v) * invScale;
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.x), BitConverter.DoubleToInt64Bits(pb.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.y), BitConverter.DoubleToInt64Bits(pb.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(pa.z), BitConverter.DoubleToInt64Bits(pb.z));
            }
            for (int t = 0; t < a.Complex.MaxTriangleID; ++t) {
                if (!a.Complex.IsTriangle(t)) continue;
                Assert.True(b.Complex.IsTriangle(t), $"{label}: tri {t} missing");
                Assert.Equal(a.Complex.GetTriangle(t), b.Complex.GetTriangle(t));
                Assert.Equal(a.InterfaceMaterials[t], b.InterfaceMaterials[t]);
            }
        }

        [Fact]
        public void B0CleanPath_ZeroEscalation_BitIdenticalToBaseline()
        {
            // When baseline B0 already succeeds cleanly, internal escalation never runs and output is bit-identical.
            var inputs = new[] {
                MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2)),
                MakeBox(new Vector3d(1, 0.5, 0.5), new Vector3d(3, 2.5, 2.5)),
                MakeBox(new Vector3d(0.5, 1, 0.25), new Vector3d(2.5, 3, 2.25))
            };
            var pDefault = new ExactMeshPartition(inputs) { Rule = PartitionMaterialRule.LowestIndexWins };
            Assert.True(pDefault.Compute(), pDefault.Error);
            Assert.False(pDefault.Counts.ContainsKey("partition_coupled_escalations"));

            var pNoEsc = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                EnableCoupledEscalation = false
            };
            Assert.True(pNoEsc.Compute(), pNoEsc.Error);
            AssertBitIdenticalPartitions(pDefault, pNoEsc, "B0CleanZeroOverhead");
        }

        [Fact]
        public void FamilyA_B1Canonical_ZeroAbsorptionEscalationClean()
        {
            var inputs = MakeB1CanonicalFixture();

            // Baseline without escalation fails with RoundingNotClean when AbsorbThinCells=false.
            var baseline = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true,
                EnableCoupledEscalation = false
            };
            Assert.False(baseline.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, baseline.Status);

            // Default internal escalation resolves B1 cleanly with zero thin-cell absorption and strict NotCleanReason == "".
            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(escalated.Compute(), escalated.Error);
            Assert.Empty(escalated.AbsorbedCells);
            Assert.Equal(1L, escalated.Counts["partition_coupled_escalations"]);
            AssertFiniteAndCleanPartition(escalated, "FamilyA_B1Canonical");
        }

        [Fact]
        public void FamilyA_Utm5712043_5_TetTip_ZeroAbsorptionClean()
        {
            var utmShift = new Vector3d(UtmEasting, UtmNorthing, UtmElevation);
            var inputs = MakeB1CanonicalFixture().Select(m => {
                var c = new DMesh3(m);
                MeshTransforms.Translate(c, utmShift);
                return c;
            }).ToArray();

            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(escalated.Compute(), escalated.Error);
            Assert.Empty(escalated.AbsorbedCells);
            AssertFiniteAndCleanPartition(escalated, "FamilyA_UTM");
        }

        [Fact]
        public void FamilyB_ThickLeverArm_ZeroAbsorptionClean()
        {
            var inputs = MakeLeverArmFixture();
            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(escalated.Compute(), escalated.Error);
            Assert.Empty(escalated.AbsorbedCells);
            AssertFiniteAndCleanPartition(escalated, "FamilyB_LeverArm");
        }

        [Fact]
        public void FamilyC_UnabsorbableSandwiched3Mat_EscalationClean()
        {
            var inputs = MakeSandwiched3MatFixture();

            // Even baseline WITH <= 4 ulp absorption fails this 10-ulp sandwiched 3-material slice.
            var baselineAbs = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = true,
                StrictRounding = true,
                EnableCoupledEscalation = false
            };
            Assert.False(baselineAbs.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, baselineAbs.Status);

            // Default internal escalation solves it cleanly with zero absorption and strict NotCleanReason == "".
            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = true,
                StrictRounding = true
            };
            Assert.True(escalated.Compute(), escalated.Error);
            Assert.Empty(escalated.AbsorbedCells);
            Assert.Equal(3, escalated.MaterialIds.Length);
            Assert.Equal(1L, escalated.Counts["partition_coupled_escalations"]);
            AssertFiniteAndCleanPartition(escalated, "FamilyC_Sandwiched3Mat");
        }

        [Fact]
        public void CollapseFixRegression_NearCoincidentCurved3Mat_ExecutesCollapsesAndStrictClean()
        {
            // Regression test for the swept-tet collapse bug (passing id1=-1 instead of keepV caused 0 collapses).
            // Procedural curved 3-material UTM assembly (two boxes with tiny overlap + grazing sphere) that fails
            // baseline B0 even with AbsorbThinCells=true, and requires complex-aware edge collapses
            // (partition_coupled_collapses > 0) to reach strict NotCleanReason(checkSelfIntersections: true) == "".
            var rng = new Random(9100);
            Quaterniond rot = Quaterniond.Identity;
            double eps = 0.0;
            for (int i = 0; i <= 21; ++i) {
                var ax = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                if (ax.Length < 1e-6) ax = Vector3d.AxisX;
                ax.Normalize();
                rot = Quaterniond.AxisAngleD(ax, rng.NextDouble() * 180.0);
                if (i % 2 == 0) { rng.NextDouble(); rng.NextDouble(); rng.NextDouble(); }
                int kind = i % 4;
                if (kind == 0 || kind == 1 || kind == 2) {
                    double v = rng.NextDouble();
                    if (i == 21) eps = Math.Pow(10.0, -10.0 + v * 4.0);
                }
            }
            var b1 = MakeBox(new Vector3d(-1, -1, -1), new Vector3d(0, 1, 1));
            var b2 = MakeBox(new Vector3d(-eps, -1, -1), new Vector3d(1, 1, 1));
            var sph = new Sphere3Generator_NormalizedCube { Radius = 0.75, EdgeVertices = 5 }.Generate().MakeDMesh();
            MeshTransforms.Translate(sph, new Vector3d(eps * 0.5, 0.1, -0.1));

            var utmShift = new Vector3d(5712043.5, 5712043.5, 412.25);
            DMesh3[] inputs = new[] { b1, b2, sph };
            for (int i = 0; i < inputs.Length; ++i) {
                var m = inputs[i];
                foreach (int vid in m.VertexIndices())
                    m.SetVertex(vid, rot * m.GetVertex(vid) + utmShift);
            }

            var baseline = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = true,
                StrictRounding = true,
                EnableCoupledEscalation = false
            };
            Assert.False(baseline.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, baseline.Status);

            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = true,
                StrictRounding = true
            };
            Assert.True(escalated.Compute(), escalated.Error);
            Assert.Equal(1L, escalated.Counts["partition_coupled_escalations"]);
            Assert.True(escalated.Counts.TryGetValue("partition_coupled_collapses", out long collapses) && collapses > 0,
                $"Expected complex-aware edge collapses > 0, got {collapses}");
            AssertFiniteAndCleanPartition(escalated, "CollapseFixRegression_NearCoincidentCurved3Mat");
        }

        [Fact]
        public void SweptTetAntiTunnel_RejectsPiercingAndKeepVIncidentPenetration_AllowsValidKeepVTouch()
        {
            // Swept tetrahedron for edge collapse dropV(0) -> keepV(1) on surviving triangle (0, 2, 3):
            // S = conv(p0=(0,0,0), p1=(1,0,0), pa=(0,1,0), pb=(0,0,1)).
            Vector3d p0 = new Vector3d(0, 0, 0);
            Vector3d p1 = new Vector3d(1, 0, 0);
            Vector3d pa = new Vector3d(0, 1, 0);
            Vector3d pb = new Vector3d(0, 0, 1);

            // 1. Disjoint triangle strictly inside S -> MUST be rejected (tunneling).
            var insideTri = new Triangle3d(new Vector3d(0.1, 0.1, 0.1), new Vector3d(0.2, 0.1, 0.1), new Vector3d(0.1, 0.2, 0.1));
            Assert.False(ExactMeshPartition.TestSweptTetClear(0, 1, 2, 3, p0, p1, pa, pb, new Index3i(10, 11, 12), insideTri));

            // 2. Disjoint triangle piercing through swept side face (p0, p1, pa) -> MUST be rejected (tunneling).
            var piercingTri = new Triangle3d(new Vector3d(0.25, 0.25, -0.5), new Vector3d(0.25, 0.25, 0.5), new Vector3d(0.5, 0.25, -0.5));
            Assert.False(ExactMeshPartition.TestSweptTetClear(0, 1, 2, 3, p0, p1, pa, pb, new Index3i(10, 11, 12), piercingTri));

            // 3. Triangle incident to keepV(1) whose unshared vertex pokes into the interior of S -> MUST be rejected!
            //    Proves excluding keepV from point_in_closed_tet does NOT miss keepV-incident tunneling.
            var keepVIntrusive = new Triangle3d(p1, new Vector3d(0.2, 0.2, 0.2), new Vector3d(1.5, 0.5, 0.0));
            Assert.False(ExactMeshPartition.TestSweptTetClear(0, 1, 2, 3, p0, p1, pa, pb, new Index3i(1, 11, 12), keepVIntrusive));

            // 4. Triangle incident to keepV(1) that stays strictly outside S (touching ONLY at keepV) -> MUST be accepted!
            //    Proves the collapses=0 false-rejection bug stays fixed.
            var keepVValid = new Triangle3d(p1, new Vector3d(2.0, 0.0, 0.0), new Vector3d(1.5, 1.0, 0.0));
            Assert.True(ExactMeshPartition.TestSweptTetClear(0, 1, 2, 3, p0, p1, pa, pb, new Index3i(1, 11, 12), keepVValid));

            // 5. 1V move (id1 = -1) sweeping across an opposing triangle at x = 0.5 -> MUST be rejected.
            Assert.False(ExactMeshPartition.TestSweptTetClear(0, -1, 2, 3, p0, p1, pa, pb, new Index3i(10, 11, 12), insideTri));
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FamilyD_AcuteWedge3Mat_RotatedAndUtm_Clean(bool utm)
        {
            var inputs = MakeAcuteWedge3MatFixture(utm);
            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(escalated.Compute(), escalated.Error);
            Assert.Empty(escalated.AbsorbedCells);
            AssertFiniteAndCleanPartition(escalated, utm ? "FamilyD_UTM" : "FamilyD_Rot", allowPinchContact: true);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void FamilyE_NearCoplanarCavity_AreaDiagPropagation_NotCleanEmpty(bool rotated)
        {
            var inputs = MakeNearCoplanarCavityFixture(rotated);
            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(escalated.Compute(), escalated.Error);
            Assert.Empty(escalated.AbsorbedCells);
            AssertFiniteAndCleanPartition(escalated, rotated ? "FamilyE_Rot" : "FamilyE_Axis");
        }

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void SimilarityAll_B1Canonical_CleanAndPow2BitIdentical(string similarityName)
        {
            Similarity sim = Similarity.ByName(similarityName);
            var baseInputs = MakeB1CanonicalFixture();
            var xformed = baseInputs.Select(m => TransformMesh(m, sim)).ToArray();

            var part = new ExactMeshPartition(xformed) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(part.Compute(), $"B1@{similarityName}: {part.Error}");
            Assert.Empty(part.AbsorbedCells);
            AssertFiniteAndCleanPartition(part, $"B1@{similarityName}");

            if (sim.IsExact) {
                var refPart = new ExactMeshPartition(baseInputs) {
                    Rule = PartitionMaterialRule.HighestIndexWins,
                    SafeRounding = true,
                    AbsorbThinCells = false,
                    StrictRounding = true
                };
                Assert.True(refPart.Compute(), refPart.Error);
                AssertBitIdenticalPartitions(refPart, part, $"B1@{similarityName}", sim.Scale);
            }
        }

        [Theory]
        [InlineData(-150)]
        [InlineData(150)]
        public void ExtremePow2Scaling_BitIdenticalNoOverflowOrUnderflow(int exp)
        {
            // Inside Stage 1's [2^-200, 2^200] range, exact ldexp_exact / -ilogb_pos power-of-two scaling
            // produces bit-identical topology and 2^exp-scaled coordinates across escalation.
            var baseInputs = MakeB1CanonicalFixture();
            var refPart = new ExactMeshPartition(baseInputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(refPart.Compute(), refPart.Error);

            var scaledInputs = baseInputs.Select(m => ScaleMeshPow2(m, exp)).ToArray();
            var scaledPart = new ExactMeshPartition(scaledInputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(scaledPart.Compute(), $"pow2({exp}): {scaledPart.Error}");
            AssertFiniteAndCleanPartition(scaledPart, $"pow2({exp})");

            Assert.Equal(refPart.MaterialIds, scaledPart.MaterialIds);
            Assert.Equal(refPart.Complex.VertexCount, scaledPart.Complex.VertexCount);
            Assert.Equal(refPart.Complex.TriangleCount, scaledPart.Complex.TriangleCount);
            for (int v = 0; v < refPart.Complex.MaxVertexID; ++v) {
                if (!refPart.Complex.IsVertex(v)) continue;
                Vector3d rv = refPart.Complex.GetVertex(v);
                Vector3d sv = scaledPart.Complex.GetVertex(v);
                Vector3d unscaled = new Vector3d(
                    ExactMeshBoolean.ldexp_exact(sv.x, -exp),
                    ExactMeshBoolean.ldexp_exact(sv.y, -exp),
                    ExactMeshBoolean.ldexp_exact(sv.z, -exp));
                Assert.Equal(BitConverter.DoubleToInt64Bits(rv.x), BitConverter.DoubleToInt64Bits(unscaled.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(rv.y), BitConverter.DoubleToInt64Bits(unscaled.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(rv.z), BitConverter.DoubleToInt64Bits(unscaled.z));
            }
        }

        [Fact]
        public void ReuseDeterminism_SerialVsParallel_AndRepeatedRuns()
        {
            var inputs = MakeSandwiched3MatFixture();

            var freshParallel = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true,
                ArrangementSingleShard = false
            };
            Assert.True(freshParallel.Compute(), freshParallel.Error);

            var freshSerial = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true,
                ArrangementSingleShard = true
            };
            Assert.True(freshSerial.Compute(), freshSerial.Error);
            AssertBitIdenticalPartitions(freshParallel, freshSerial, "SerialVsParallel");

            var reused = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true,
                EnableCoupledEscalation = false
            };
            Assert.False(reused.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, reused.Status);

            reused.EnableCoupledEscalation = true;
            Assert.True(reused.Compute(), reused.Error);
            AssertBitIdenticalPartitions(freshParallel, reused, "ReuseRun1");

            reused.EnableCoupledEscalation = false;
            Assert.False(reused.Compute());
            Assert.Equal(PartitionStatus.RoundingNotClean, reused.Status);

            reused.EnableCoupledEscalation = true;
            Assert.True(reused.Compute(), reused.Error);
            AssertBitIdenticalPartitions(freshParallel, reused, "ReuseRun2");
        }

        [Fact]
        public void Provenance_Cancellation_AndOutOfRangeRefusal()
        {
            var b1 = MakeB1CanonicalFixture();
            var withProv = new ExactMeshPartition(b1) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true,
                TrackFaceProvenance = true
            };
            Assert.True(withProv.Compute(), withProv.Error);
            Assert.NotNull(withProv.ResultProvenance);
            Assert.Equal(withProv.Complex.TriangleCount, withProv.ResultProvenance.Length);
            foreach (int tid in withProv.Complex.TriangleIndices()) {
                var prov = withProv.ResultProvenance[tid];
                Assert.True(prov.MeshIndex >= 0 && prov.MeshIndex < b1.Length);
                Assert.True(prov.SourceTriangle >= 0);
            }

            using (var cts = new CancellationTokenSource()) {
                cts.Cancel();
                var cancelled = new ExactMeshPartition(b1) {
                    Rule = PartitionMaterialRule.HighestIndexWins,
                    SafeRounding = true,
                    Cancellation = cts.Token
                };
                Assert.False(cancelled.Compute());
                Assert.Equal(PartitionStatus.Cancelled, cancelled.Status);
            }

            var huge = ScaleMeshPow2(MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1)), 410);
            var huge2 = ScaleMeshPow2(MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5)), 410);
            var hugePart = new ExactMeshPartition(new[] { huge, huge2 }) {
                Rule = PartitionMaterialRule.LowestIndexWins,
                SafeRounding = true,
                StrictRounding = true
            };
            bool hugeOk = hugePart.Compute();
            Assert.False(hugeOk);
            Assert.True(hugePart.Status == PartitionStatus.RoundingNotClean || hugePart.Status == PartitionStatus.InvalidInput);
        }

        [Fact]
        public void AuditCrossMaterialNesting_RejectsPinchConnectedAndAllSharedVertexNestedShells()
        {
            // Cube [0, 10]^3 as material 2 (sheet 0: (2, 0)), vertices 0..7.
            var boxVerts = new[] {
                new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(10, 10, 0), new Vector3d(0, 10, 0),
                new Vector3d(0, 0, 10), new Vector3d(10, 0, 10), new Vector3d(10, 10, 10), new Vector3d(0, 10, 10)
            };
            var boxTris = new[] {
                new Index3i(0, 3, 2), new Index3i(0, 2, 1),
                new Index3i(4, 5, 6), new Index3i(4, 6, 7),
                new Index3i(0, 1, 5), new Index3i(0, 5, 4),
                new Index3i(3, 7, 6), new Index3i(3, 6, 2),
                new Index3i(0, 4, 7), new Index3i(0, 7, 3),
                new Index3i(1, 2, 6), new Index3i(1, 6, 5)
            };
            var sheetKeys = new List<Index2i> { new Index2i(2, 0), new Index2i(1, 0) };

            // 1. Pinch-connected shells of material 1 sharing corner vertex 0 = (0,0,0):
            //    Shell A is outside cube m2; Shell B is strictly inside cube m2.
            //    Must split into 2-manifold shells (not vertex-connected components) and reject!
            var pos1 = new List<Vector3d>(boxVerts) {
                new Vector3d(-2, 0, 0), new Vector3d(0, -2, 0), new Vector3d(0, 0, -2), // 8, 9, 10 (outside)
                new Vector3d(2, 1, 1), new Vector3d(1, 2, 1), new Vector3d(1, 1, 2)    // 11, 12, 13 (inside)
            };
            var tris1 = new List<Index3i>(boxTris);
            var sheets1 = new List<int>();
            for (int i = 0; i < boxTris.Length; ++i) sheets1.Add(0);
            // Shell A (exterior tet on vertex 0, 8, 9, 10)
            tris1.Add(new Index3i(0, 9, 8)); tris1.Add(new Index3i(0, 8, 10));
            tris1.Add(new Index3i(0, 10, 9)); tris1.Add(new Index3i(8, 9, 10));
            // Shell B (interior tet on vertex 0, 11, 12, 13)
            tris1.Add(new Index3i(0, 11, 12)); tris1.Add(new Index3i(0, 12, 13));
            tris1.Add(new Index3i(0, 13, 11)); tris1.Add(new Index3i(11, 13, 12));
            for (int i = 0; i < 8; ++i) sheets1.Add(1);
            Assert.False(ExactMeshPartition.TestAuditCrossMaterialNesting(pos1.ToArray(), tris1.ToArray(), sheets1.ToArray(), sheetKeys));

            // 2. All-shared-vertex nested shell: material 1 tet spans 4 corners (0, 2, 5, 7) of cube m2,
            //    so every vertex belongs to matVerts[m2] while its interior & non-shared face centroids lie inside m2.
            var tris2 = new List<Index3i>(boxTris) {
                new Index3i(0, 2, 5), new Index3i(0, 5, 7), new Index3i(0, 7, 2), new Index3i(2, 7, 5)
            };
            var sheets2 = new List<int>();
            for (int i = 0; i < boxTris.Length; ++i) sheets2.Add(0);
            for (int i = 0; i < 4; ++i) sheets2.Add(1);
            Assert.False(ExactMeshPartition.TestAuditCrossMaterialNesting(boxVerts, tris2.ToArray(), sheets2.ToArray(), sheetKeys));

            // 3. Valid control: only exterior Shell A pinching m2 at vertex 0 -> must pass.
            var tris3 = new List<Index3i>(boxTris) {
                new Index3i(0, 9, 8), new Index3i(0, 8, 10), new Index3i(0, 10, 9), new Index3i(8, 9, 10)
            };
            var sheets3 = new List<int>();
            for (int i = 0; i < boxTris.Length; ++i) sheets3.Add(0);
            for (int i = 0; i < 4; ++i) sheets3.Add(1);
            Assert.True(ExactMeshPartition.TestAuditCrossMaterialNesting(pos1.ToArray(), tris3.ToArray(), sheets3.ToArray(), sheetKeys));
        }
    }
}
