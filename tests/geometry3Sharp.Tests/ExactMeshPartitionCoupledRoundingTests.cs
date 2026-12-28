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
    /// <see cref="ExactMeshPartition"/> (see docs/internal/design/EXACT_PARTITION_COUPLED_ROUNDING.md).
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

            // 4. S2 exact rational barycentre (inside by +1/3 ulp): slab m2 = [1, 1+u] x [0,10] x [0,10] has thickness 1 ulp.
            //    Material 1 tet spans 4 shared corners (0, 3, 4, 6); double centroid (1 + 1 + (1+u)) * (1/3) rounds onto x = 1 (AtOrigin),
            //    whereas exact rational barycentre x = 1 + u/3 lies strictly inside m2 -> MUST reject.
            double u1 = UlpOf(1.0);
            var slabVerts = new[] {
                new Vector3d(1.0, 0, 0), new Vector3d(1.0 + u1, 0, 0), new Vector3d(1.0 + u1, 10, 0), new Vector3d(1.0, 10, 0),
                new Vector3d(1.0, 0, 10), new Vector3d(1.0 + u1, 0, 10), new Vector3d(1.0 + u1, 10, 10), new Vector3d(1.0, 10, 10)
            };
            var tris4 = new List<Index3i>(boxTris) {
                new Index3i(0, 4, 3), new Index3i(0, 3, 6), new Index3i(3, 4, 6), new Index3i(4, 0, 6)
            };
            var sheets4 = new List<int>();
            for (int i = 0; i < boxTris.Length; ++i) sheets4.Add(0);
            for (int i = 0; i < 4; ++i) sheets4.Add(1);
            Assert.False(ExactMeshPartition.TestAuditCrossMaterialNesting(slabVerts, tris4.ToArray(), sheets4.ToArray(), sheetKeys));

            // 5. S2 exact rational barycentre control (outside by -1/3 ulp): m2 has two disjoint boxes [1, 11]x[0,10]^2
            //    and [1-2u, 1-u]x[2,3]^2; material 1 tet spans 4 shared vertices (0, 3, 4) on x=1 and (1-u, 2, 2) on x=1-u.
            //    Double centroid rounds onto x = 1, whereas exact rational barycentre x = 1 - u/3 lies strictly in the 1-ulp gap -> MUST pass.
            var gapVerts = new List<Vector3d> {
                new Vector3d(1.0, 0, 0), new Vector3d(11.0, 0, 0), new Vector3d(11.0, 10, 0), new Vector3d(1.0, 10, 0),
                new Vector3d(1.0, 0, 10), new Vector3d(11.0, 0, 10), new Vector3d(11.0, 10, 10), new Vector3d(1.0, 10, 10),
                new Vector3d(1.0 - 2.0 * u1, 2, 2), new Vector3d(1.0 - u1, 2, 2), new Vector3d(1.0 - u1, 3, 2), new Vector3d(1.0 - 2.0 * u1, 3, 2),
                new Vector3d(1.0 - 2.0 * u1, 2, 3), new Vector3d(1.0 - u1, 2, 3), new Vector3d(1.0 - u1, 3, 3), new Vector3d(1.0 - 2.0 * u1, 3, 3)
            };
            var tris5 = new List<Index3i>(boxTris);
            for (int i = 0; i < boxTris.Length; ++i)
                tris5.Add(new Index3i(boxTris[i].a + 8, boxTris[i].b + 8, boxTris[i].c + 8));
            // Exterior tet using corners 0=(1,0,0), 3=(1,10,0), 4=(1,0,10) and 9=(1-u, 2, 2)
            tris5.Add(new Index3i(0, 3, 4));
            tris5.Add(new Index3i(0, 4, 9));
            tris5.Add(new Index3i(4, 3, 9));
            tris5.Add(new Index3i(3, 0, 9));
            var sheets5 = new List<int>();
            for (int i = 0; i < 2 * boxTris.Length; ++i) sheets5.Add(0);
            for (int i = 0; i < 4; ++i) sheets5.Add(1);
            Assert.True(ExactMeshPartition.TestAuditCrossMaterialNesting(gapVerts.ToArray(), tris5.ToArray(), sheets5.ToArray(), sheetKeys));
        }

        static void AssertFullBaselineEquality(ExactMeshPartition baseline, ExactMeshPartition actual, string label)
        {
            Assert.Equal(baseline.Status, actual.Status);
            Assert.Equal(baseline.Error, actual.Error);
            Assert.Equal(baseline.RoundingClean, actual.RoundingClean);
            Assert.Equal(baseline.SharedThreeWitnesses.Count, actual.SharedThreeWitnesses.Count);
            for (int i = 0; i < baseline.SharedThreeWitnesses.Count; ++i) {
                var wa = baseline.SharedThreeWitnesses[i];
                var wb = actual.SharedThreeWitnesses[i];
                Assert.Equal(wa.SheetA, wb.SheetA);
                Assert.Equal(wa.SheetB, wb.SheetB);
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.A.x), BitConverter.DoubleToInt64Bits(wb.A.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.A.y), BitConverter.DoubleToInt64Bits(wb.A.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.A.z), BitConverter.DoubleToInt64Bits(wb.A.z));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.B.x), BitConverter.DoubleToInt64Bits(wb.B.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.B.y), BitConverter.DoubleToInt64Bits(wb.B.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.B.z), BitConverter.DoubleToInt64Bits(wb.B.z));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.C.x), BitConverter.DoubleToInt64Bits(wb.C.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.C.y), BitConverter.DoubleToInt64Bits(wb.C.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(wa.C.z), BitConverter.DoubleToInt64Bits(wb.C.z));
            }
            Assert.Equal(baseline.ExactMaterialVolumes.Count, actual.ExactMaterialVolumes.Count);
            foreach (var kv in baseline.ExactMaterialVolumes) {
                Assert.True(actual.ExactMaterialVolumes.TryGetValue(kv.Key, out var av), $"{label}: missing ExactMaterialVolumes[{kv.Key}]");
                Assert.Equal(BitConverter.DoubleToInt64Bits(kv.Value.Lo), BitConverter.DoubleToInt64Bits(av.Lo));
                Assert.Equal(BitConverter.DoubleToInt64Bits(kv.Value.Hi), BitConverter.DoubleToInt64Bits(av.Hi));
            }
            Assert.Equal(baseline.OccupancyMaskOfMaterial.Count, actual.OccupancyMaskOfMaterial.Count);
            foreach (var kv in baseline.OccupancyMaskOfMaterial) {
                Assert.True(actual.OccupancyMaskOfMaterial.TryGetValue(kv.Key, out var am), $"{label}: missing OccupancyMask[{kv.Key}]");
                Assert.Equal(kv.Value, am);
            }
            if (baseline.ResultProvenance == null) {
                Assert.Null(actual.ResultProvenance);
            } else {
                Assert.NotNull(actual.ResultProvenance);
                Assert.Equal(baseline.ResultProvenance.Length, actual.ResultProvenance.Length);
                for (int i = 0; i < baseline.ResultProvenance.Length; ++i) {
                    Assert.Equal(baseline.ResultProvenance[i].MeshIndex, actual.ResultProvenance[i].MeshIndex);
                    Assert.Equal(baseline.ResultProvenance[i].SourceTriangle, actual.ResultProvenance[i].SourceTriangle);
                    Assert.Equal(baseline.ResultProvenance[i].Reversed, actual.ResultProvenance[i].Reversed);
                }
            }
            foreach (var kv in baseline.Counts) {
                if (kv.Key.StartsWith("partition_coupled_", StringComparison.Ordinal)) continue;
                Assert.True(actual.Counts.TryGetValue(kv.Key, out long av), $"{label}: missing count {kv.Key}");
                Assert.Equal(kv.Value, av);
            }
            foreach (var kv in actual.Counts) {
                if (kv.Key.StartsWith("partition_coupled_", StringComparison.Ordinal)) continue;
                Assert.True(baseline.Counts.TryGetValue(kv.Key, out long bv), $"{label}: unexpected extra baseline count {kv.Key}");
                Assert.Equal(bv, kv.Value);
            }
            Assert.Equal(baseline.AbsorbedCells, actual.AbsorbedCells);
            if (baseline.Complex != null && actual.Complex != null) {
                for (int t = 0; t < baseline.Complex.MaxTriangleID; ++t) {
                    if (!baseline.Complex.IsTriangle(t)) continue;
                    Assert.Equal(baseline.Complex.GetTriangleGroup(t), actual.Complex.GetTriangleGroup(t));
                }
            }
            AssertBitIdenticalPartitions(baseline, actual, label);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void EscalationBuildFailure_FallsBackToIntactBaselineOutputs(bool strictRounding)
        {
            // S4: If build_complex_output fails on a certified escalated complex, Compute() must preserve
            // ExactMaterialVolumes / Error / Status bit-identically to the baseline (Success when StrictRounding=false,
            // RoundingNotClean when StrictRounding=true).
            var inputs = MakeB1CanonicalFixture();

            // Control: verify this exact configuration actually reaches escClean == true when build succeeds.
            var cleanControl = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = strictRounding,
                TrackFaceProvenance = true,
                EnableCoupledEscalation = true
            };
            Assert.True(cleanControl.Compute(), cleanControl.Error);
            Assert.True(cleanControl.RoundingClean);
            Assert.Equal(1L, cleanControl.Counts["partition_coupled_escalations"]);

            var baseline = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = strictRounding,
                TrackFaceProvenance = true,
                EnableCoupledEscalation = false
            };
            bool okBase = baseline.Compute();
            Assert.Equal(!strictRounding, okBase);
            Assert.False(baseline.RoundingClean);
            if (strictRounding) Assert.Empty(baseline.ExactMaterialVolumes);
            else Assert.NotEmpty(baseline.ExactMaterialVolumes);

            var buildFail = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = strictRounding,
                TrackFaceProvenance = true,
                EnableCoupledEscalation = true,
                ForceEscalationBuildFailureForTest = true,
                WithoutTinySpotsForTest = true      // (it makes the scene clean)
            };
            bool okFail = buildFail.Compute();
            Assert.Equal(okBase, okFail);
            Assert.Equal(strictRounding ? PartitionStatus.RoundingNotClean : PartitionStatus.Success, buildFail.Status);
            Assert.False(buildFail.RoundingClean);
            Assert.False(buildFail.Counts.ContainsKey("partition_coupled_escalations"));
            AssertFullBaselineEquality(baseline, buildFail, $"S4_BuildFailureFallback_strict={strictRounding}");
        }

        [Fact]
        public void IncrementalExactDyadicShellVolume_MovesAndChainedCollapses_MatchFreshExactVolume()
        {
            // B1 (kills m01, m02, m03, m04, m06, m10):
            // Two cancelling lobes in one shell (outward 6-gon bipyramid with 6V = +4 and distant inward tetrahedron
            // at x in [100, 101] with 6V = -(4 - 2*ulp(4))). Net exact 6V = +2*ulp(4) > 0, while ExactInterval straddles 0
            // due to the x=100 lever arm, forcing ExactDyadic fallback on 1V moves, shared-edge 2V moves, and chained collapses.
            // Every step verifies exact ExactVol6 value equality against ShellExactVol6Fresh AND ExactInterval enclosure.
            double u4 = UlpOf(4.0);
            var pos = new[] {
                new Vector3d(0, 0, 0),       // 0: e0
                new Vector3d(1, 0, 0),       // 1: e1
                new Vector3d(1, 1, 0),       // 2: e2
                new Vector3d(0.4, 1, 0),     // 3: e3 (collinear on y=1)
                new Vector3d(0, 1, 0),       // 4: e4
                new Vector3d(0, 0.4, 0),     // 5: e5 (collinear on x=0)
                new Vector3d(0.5, 0.5, -1),  // 6: vBot
                new Vector3d(0.5, 0.5, 1),   // 7: vTop
                new Vector3d(100, 0, 0),     // 8: b0
                new Vector3d(101, 0, 0),     // 9: b1
                new Vector3d(100, 1, 0),     // 10: b2
                new Vector3d(100, 0, 4.0 - 2.0 * u4) // 11: b3 (6V_B = -(4 - 2*u4))
            };
            var tris = new[] {
                // Lobe A top (CCW seen from +Z)
                new Index3i(0, 1, 7), new Index3i(1, 2, 7), new Index3i(2, 3, 7),
                new Index3i(3, 4, 7), new Index3i(4, 5, 7), new Index3i(5, 0, 7),
                // Lobe A bottom
                new Index3i(1, 0, 6), new Index3i(2, 1, 6), new Index3i(3, 2, 6),
                new Index3i(4, 3, 6), new Index3i(5, 4, 6), new Index3i(0, 5, 6),
                // Lobe B inward tetrahedron (6V < 0)
                new Index3i(8, 9, 10), new Index3i(8, 10, 11), new Index3i(10, 9, 11), new Index3i(9, 8, 11)
            };
            var sheets = new int[tris.Length];
            var sheetKeys = new List<Index2i> { new Index2i(1, 0) };
            var shellBack = new int[tris.Length];
            var shellFront = new int[tris.Length];
            for (int i = 0; i < tris.Length; ++i) { shellBack[i] = 0; shellFront[i] = -1; }
            var shell = new ExactMeshPartition.CoupledShell {
                MaterialId = 1,
                ExpectedSign = 1,
                FlatTris = new List<int>(tris.Length),
                SortedVerts = new List<int>(pos.Length)
            };
            var part = new ExactMeshPartition(Array.Empty<DMesh3>()) { RoundingMaxDisplacement = 1e-4 };
            var state = new ExactMeshPartition.CoupledComplexState {
                Owner = part,
                Pos = (Vector3d[])pos.Clone(),
                OrigPos = (Vector3d[])pos.Clone(),
                VComp = new int[pos.Length],
                CompMaxAbs = new[] { 101.0 },
                CompDiag = new[] { 102.0 },
                AreaDiag = new[] { 102.0 },
                MergedVerts = new List<int>[pos.Length],
                Tris = tris,
                Sheets = sheets,
                SheetKeys = sheetKeys,
                ShellBack = shellBack,
                ShellFront = shellFront,
                Shells = new List<ExactMeshPartition.CoupledShell> { shell }
            };
            state.RebuildAdjacencyAndTree();

            void AssertCacheExactAndEnclosed(string step)
            {
                ExactDyadic fresh = state.ShellExactVol6Fresh(shell);
                Assert.True(shell.HasExactVol6, $"{step}: expected HasExactVol6");
                Assert.Equal(0, ExactDyadic.Compare(fresh, shell.ExactVol6));
                Assert.True(ExactDyadic.Compare(ExactDyadic.Of(shell.VolInterval.Lo), fresh) <= 0,
                    $"{step}: VolInterval.Lo exceeded fresh exact 6V");
                Assert.True(ExactDyadic.Compare(fresh, ExactDyadic.Of(shell.VolInterval.Hi)) <= 0,
                    $"{step}: VolInterval.Hi fell below fresh exact 6V");
                Assert.Equal(state.ShellVolumeSignFresh(shell), state.ShellVolumeSignCurrent(shell));
            }

            // Precondition: ExactInterval straddles 0 (Sign() == 2 undecided), lazy ExactDyadic not yet initialized.
            Assert.Equal(2, shell.VolInterval.Sign());
            Assert.False(shell.HasExactVol6);
            Assert.Equal(1, state.ShellVolumeSignFresh(shell));

            // 1. 1V probe triggers lazy EnsureExactVol6 while Pos[11] holds candidate, flipping 6V from +2*u4 to -2*u4 (kills m10, m06).
            Vector3d old11 = state.Pos[11];
            state.Pos[11] = new Vector3d(100, 0, 4.0 + 2.0 * u4);
            int probe1v = state.ShellVolumeSignAfterMove(shell, 11, old11, -1, default(Vector3d));
            Assert.True(shell.HasExactVol6);
            Assert.Equal(-1, probe1v);
            Assert.Equal(state.ShellVolumeSignFresh(shell), probe1v);
            state.Pos[11] = old11;
            AssertCacheExactAndEnclosed("after_lazy_init");

            // Commit 1V move so exact 6V changes from +2*u4 to +4*u4 (kills m02: value check AND subsequent sign-separating probe).
            var affected = new List<int> { 0 };
            state.CommitMoveToShells(11, new Vector3d(100, 0, 4.0 - 4.0 * u4), -1, default(Vector3d), affected);
            Assert.Equal(2, shell.VolInterval.Sign());
            AssertCacheExactAndEnclosed("after_1v_commit");

            // 2. Shared-edge 2V probe on adjacent vertices 2 (e2) and 3 (e3) sharing two triangles (2,3,7) and (3,2,6):
            //    With base 6V = +4*u4, moving v2 by +2*u4 and v3 by -2*u4 in y gives true 6V = +2.4*u4 > 0 (+1),
            //    whereas double-counting the shared triangles in listV adds -4*u4 -> -1.6*u4 < 0 (-1) (kills m01).
            Vector3d old2 = state.Pos[2], old3 = state.Pos[3];
            state.Pos[2] = new Vector3d(1.0, 1.0 + 2.0 * u4, 0);
            state.Pos[3] = new Vector3d(0.4, 1.0 - 2.0 * u4, 0);
            int probe2vSep = state.ShellVolumeSignAfterMove(shell, 2, old2, 3, old3);
            Assert.Equal(1, probe2vSep);
            Assert.Equal(state.ShellVolumeSignFresh(shell), probe2vSep);
            state.Pos[2] = old2;
            state.Pos[3] = old3;

            // Commit shared-edge 2V move and verify exact value + interval enclosure, then restore.
            state.CommitMoveToShells(2, new Vector3d(1.0, 1.0 + 2.0 * u4, 0), 3, new Vector3d(0.4, 1.0 - 2.0 * u4, 0), affected);
            AssertCacheExactAndEnclosed("after_2v_commit");
            state.CommitMoveToShells(2, old2, 3, old3, affected);
            AssertCacheExactAndEnclosed("after_2v_restore");

            // 3. Collapse with nonzero removed-triangle volume while interval straddles 0 (kills m03 and m04):
            //    Move z11 -> 4 + 4*u4 and v3 -> (0.4, 1 + 8*u4, 0) so exact 6V = +12*u4 > 0 with straddling interval.
            //    Collapsing dropV=3 -> keepV=4 removes triangles (3,4,7) and (4,3,6) whose exact 6V sum is +0.8,
            //    dropping net exact 6V from +12*u4 to -4*u4 < 0 while (VolInterval + deltaInt) still straddles 0.
            //    - Without `-oldE` in ShellCollapseKeepsVolume exact path (m03), deltaEx omits -0.8 -> +0.8 > 0 (wrongly returns true).
            //    - Without `-oldI` in UpdateShellsBeforeCollapse (m04), VolInterval shifts to [+0.8 - eps, +0.8 + eps] (wrongly +1 & unenclosed).
            state.CommitMoveToShells(11, new Vector3d(100, 0, 4.0 + 4.0 * u4), 3, new Vector3d(0.4, 1.0 + 8.0 * u4, 0), affected);
            Assert.Equal(2, shell.VolInterval.Sign());
            Assert.Equal(1, state.ShellVolumeSignCurrent(shell));
            AssertCacheExactAndEnclosed("before_collapse_1");

            Assert.False(state.ShellCollapseKeepsVolume(shell, dropV: 3, keepV: 4));
            state.UpdateShellsBeforeCollapse(dropV: 3, keepV: 4, affected);
            for (int ti = 0; ti < state.Tris.Length; ++ti) {
                if (state.TriDead[ti]) continue;
                Index3i t = state.Tris[ti];
                int na = t.a == 3 ? 4 : t.a, nb = t.b == 3 ? 4 : t.b, nc = t.c == 3 ? 4 : t.c;
                if (na == nb || nb == nc || nc == na) state.TriDead[ti] = true;
                else state.Tris[ti] = new Index3i(na, nb, nc);
            }
            Assert.Equal(2, shell.VolInterval.Sign());
            Assert.Equal(-1, state.ShellVolumeSignCurrent(shell));
            AssertCacheExactAndEnclosed("after_collapse_1");

            //    Collapse 2 (chained on keepV=4 -> new keepV=5): removes corner (0,1), dropping 6V further negative.
            Assert.False(state.ShellCollapseKeepsVolume(shell, dropV: 4, keepV: 5));
            state.UpdateShellsBeforeCollapse(dropV: 4, keepV: 5, affected);
            for (int ti = 0; ti < state.Tris.Length; ++ti) {
                if (state.TriDead[ti]) continue;
                Index3i t = state.Tris[ti];
                int na = t.a == 4 ? 5 : t.a, nb = t.b == 4 ? 5 : t.b, nc = t.c == 4 ? 5 : t.c;
                if (na == nb || nb == nc || nc == na) state.TriDead[ti] = true;
                else state.Tris[ti] = new Index3i(na, nb, nc);
            }
            Assert.Equal(-1, state.ShellVolumeSignCurrent(shell));
            AssertCacheExactAndEnclosed("after_collapse_2");
        }

        [Fact]
        public void FinalFreshShellGate_RejectsInvertedShellEvenWhenIncrementalCacheLies()
        {
            // B2 (kills m11): A clean outward unit box passes audit_global, audit_rounded_orientations (nShells == 1
            // with positive volume), audit_cross_material_nesting (1 material), and WithinBounds (zero drift).
            // When the shell's unrounded ground-truth ExpectedSign is -1 (e.g. a flipped cavity) AND its incremental
            // cache is corrupted to falsely match -1 (so the cached check reports 0 inverted shells), ONLY the final
            // fresh-shell gate (finalInvShells.Count == 0 in certify_final_coupled_state) catches the inversion.
            var box = MakeBox(new Vector3d(0, 0, 0), new Vector3d(1, 1, 1));
            var pos = new Vector3d[box.VertexCount];
            for (int v = 0; v < box.VertexCount; ++v) pos[v] = box.GetVertex(v);
            var tris = new Index3i[box.TriangleCount];
            for (int t = 0; t < box.TriangleCount; ++t) tris[t] = box.GetTriangle(t);
            var sheets = new int[tris.Length];
            var sheetKeys = new List<Index2i> { new Index2i(1, 0) };
            var shellBack = new int[tris.Length];
            var shellFront = new int[tris.Length];
            for (int i = 0; i < tris.Length; ++i) { shellBack[i] = 0; shellFront[i] = -1; }

            ExactMeshPartition.CoupledComplexState BuildState(int expectedSign, bool corruptCache)
            {
                var sh = new ExactMeshPartition.CoupledShell {
                    MaterialId = 1,
                    ExpectedSign = expectedSign,
                    FlatTris = new List<int>(tris.Length),
                    SortedVerts = new List<int>(pos.Length)
                };
                var part = new ExactMeshPartition(Array.Empty<DMesh3>()) { RoundingMaxDisplacement = 1e-4 };
                var st = new ExactMeshPartition.CoupledComplexState {
                    Owner = part,
                    Pos = (Vector3d[])pos.Clone(),
                    OrigPos = (Vector3d[])pos.Clone(),
                    VComp = new int[pos.Length],
                    CompMaxAbs = new[] { 1.0 },
                    CompDiag = new[] { Math.Sqrt(3.0) },
                    AreaDiag = new[] { Math.Sqrt(3.0) },
                    MergedVerts = new List<int>[pos.Length],
                    Tris = (Index3i[])tris.Clone(),
                    Sheets = (int[])sheets.Clone(),
                    SheetKeys = sheetKeys,
                    ShellBack = (int[])shellBack.Clone(),
                    ShellFront = (int[])shellFront.Clone(),
                    Shells = new List<ExactMeshPartition.CoupledShell> { sh }
                };
                st.RebuildAdjacencyAndTree();
                if (corruptCache) {
                    sh.VolInterval = new ExactInterval(-6.0, -6.0);
                    sh.ExactVol6 = ExactDyadic.Of(-6.0);
                    sh.HasExactVol6 = true;
                }
                return st;
            }

            // Control: ExpectedSign == +1 matches the outward box -> certifies clean.
            var okState = BuildState(expectedSign: 1, corruptCache: false);
            Assert.True(okState.Owner.TestCertifyFinalCoupledState(okState, sheetKeys, out int okS3));
            Assert.Equal(0, okS3);

            // Corrupted-cache inversion: cached sign says -1 (matches ExpectedSign == -1), fresh volume sign is +1 -> MUST fail.
            var badState = BuildState(expectedSign: -1, corruptCache: true);
            Assert.Equal(-1, badState.ShellVolumeSignCurrent(badState.Shells[0]));
            Assert.Equal(1, badState.ShellVolumeSignFresh(badState.Shells[0]));
            Assert.False(badState.Owner.TestCertifyFinalCoupledState(badState, sheetKeys, out int badS3));
            Assert.Equal(0, badS3);
        }

        [Fact]
        public void CollapseAttemptCap_StopsAtMaxTotalCollapseAttempts()
        {
            // B3 (kills m09): 700 uncollapsible collinear triangles (700 * 6 = 4200 > MaxTotalCollapseAttempts = 4096)
            // with RoundingMaxDisplacement = 1e-12 so every edge attempt fails WithinBounds in O(1).
            // Triangle #682 enters try_complex_aware_edge_collapse at 682 * 6 = 4092 attempts and must stop mid-triangle
            // at exactly MaxTotalCollapseAttempts (4096); removing the cap inside try_complex_aware_edge_collapse (m09)
            // overshoots to 4098.
            const int nTris = 700;
            var pos = new Vector3d[nTris * 3];
            var tris = new Index3i[nTris];
            var sheets = new int[nTris];
            var shellBack = new int[nTris];
            var shellFront = new int[nTris];
            for (int i = 0; i < nTris; ++i) {
                pos[3 * i + 0] = new Vector3d(i, 0.0, 0.0);
                pos[3 * i + 1] = new Vector3d(i + 0.5, 0.0, 0.0);
                pos[3 * i + 2] = new Vector3d(i + 0.8, 0.0, 0.0);
                tris[i] = new Index3i(3 * i + 0, 3 * i + 1, 3 * i + 2);
                shellBack[i] = -1;
                shellFront[i] = -1;
            }
            var sheetKeys = new List<Index2i> { new Index2i(1, 0) };
            var part = new ExactMeshPartition(Array.Empty<DMesh3>()) { RoundingMaxDisplacement = 1e-12 };
            var state = new ExactMeshPartition.CoupledComplexState {
                Owner = part,
                Pos = (Vector3d[])pos.Clone(),
                OrigPos = (Vector3d[])pos.Clone(),
                VComp = new int[pos.Length],
                CompMaxAbs = new[] { (double)nTris },
                CompDiag = new[] { (double)nTris },
                AreaDiag = new[] { (double)nTris },
                MergedVerts = new List<int>[pos.Length],
                Tris = tris,
                Sheets = sheets,
                SheetKeys = sheetKeys,
                ShellBack = shellBack,
                ShellFront = shellFront,
                Shells = new List<ExactMeshPartition.CoupledShell>()
            };
            state.RebuildAdjacencyAndTree();

            Assert.False(part.drain_complex_aware_collapses(state));
            Assert.Equal(ExactMeshPartition.CoupledComplexState.MaxTotalCollapseAttempts, state.TotalCollapseAttempts);

            // Direct follow-up call at the cap must also return false without incrementing TotalCollapseAttempts.
            Assert.False(ExactMeshPartition.try_complex_aware_edge_collapse(
                state, 0, new List<int>(8), new Queue<int>(), new bool[nTris]));
            Assert.Equal(ExactMeshPartition.CoupledComplexState.MaxTotalCollapseAttempts, state.TotalCollapseAttempts);
        }

        [Fact]
        public void CollapseVolumeGate_RejectsShellInvertingCollapse()
        {
            // M11 killer: an octahedron lobe (6V = +2.02 -> +2.00 after collapsing sliver edge 3-0 of length 0.01)
            // plus a distant inverted lobe (6V = -2.01) in the same shell (initial 6V = +0.01 > 0).
            // All pre-volume checks (WithinBounds, per-sheet link condition, afterDeg < beforeDeg, no SI, swept-tet)
            // pass; ONLY ShellCollapseKeepsVolume rejects the inversion (6V -> -0.01 < 0).
            Index3i[] MakeShellTris() => new[] {
                // Lobe A (octahedron around [0,1]^2 x [-1,1], sliver tris at index 3 and 7)
                new Index3i(0, 1, 5), new Index3i(1, 2, 5), new Index3i(2, 3, 5), new Index3i(3, 0, 5),
                new Index3i(1, 0, 4), new Index3i(2, 1, 4), new Index3i(3, 2, 4), new Index3i(0, 3, 4),
                // Lobe B (distant inward-oriented tetrahedron at x in [50, 51])
                new Index3i(6, 7, 8), new Index3i(6, 8, 9), new Index3i(8, 7, 9), new Index3i(7, 6, 9)
            };
            Vector3d[] MakePos(double z9) => new[] {
                new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 0.01, 0),
                new Vector3d(0.5, 0.5, -1.0), new Vector3d(0.5, 0.5, 1.0),
                new Vector3d(50, 0, 0), new Vector3d(51, 0, 0), new Vector3d(50, 1, 0), new Vector3d(50, 0, z9)
            };
            var tris = MakeShellTris();
            var sheets = new int[tris.Length];
            var sheetKeys = new List<Index2i> { new Index2i(1, 0) };
            var part = new ExactMeshPartition(Array.Empty<DMesh3>()) { RoundingMaxDisplacement = 1e-4 };

            // Control: z9 = 1.99 => 6V drops +0.03 -> +0.01 > 0 => collapse MUST succeed.
            Assert.True(part.TestTryCollapse(MakePos(1.99), tris, sheets, sheetKeys, dtIdx: 3, shellMatId: 1, expectedSign: 1, compDiag: 2e5));

            // Inversion case: z9 = 2.01 => 6V flips +0.01 -> -0.01 < 0 => ShellCollapseKeepsVolume MUST reject.
            Assert.False(part.TestTryCollapse(MakePos(2.01), tris, sheets, sheetKeys, dtIdx: 3, shellMatId: 1, expectedSign: 1, compDiag: 2e5));
        }

        internal static DMesh3[] MakeCurvedSandwichRepro(int edgeVertices)
        {
            Vector3d axis = new Vector3d(-0.52, 0.31, 0.79);
            axis.Normalize();
            Quaterniond q = Quaterniond.AxisAngleD(axis, 41.0);
            Vector3d shift = new Vector3d(0.08, -0.12, 0.0);
            Vector3d nTop = (q * Vector3d.AxisZ).Normalized;
            Vector3d u = nTop.Cross(Vector3d.AxisX).Normalized;

            double gap = 80.0 * UlpOf(3.0);
            var boxBot = MakeRotatedBox(shift - nTop * 1.0, new Vector3d(3.0, 3.0, 1.0), q);
            Quaterniond qTop = Quaterniond.AxisAngleD(u, 2e-12) * q;
            var boxTop = MakeRotatedBox(shift + nTop * (1.0 + gap), new Vector3d(3.0, 3.0, 1.0), qTop);

            var sph = new Sphere3Generator_NormalizedCube { Radius = 0.7, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(sph, shift);
            return new[] { sph, boxBot, boxTop };
        }

        [Fact]
        public void B1_CurvedSandwichWorkCount_IncrementalVolumeAndGlobalCapsBounded()
        {
            // B1 Class 10 work-count scaling test (reproducer from #2148 review):
            // Family C sandwich with gap = 80 ulp(3) and Sphere3Generator_NormalizedCube(R=0.7) at growing resolutions.
            // Verifies global joint-probe and collapse-attempt caps AND O(deg) incremental shell volume work
            // (shell_vol_tris grows far slower than O(N * probes) when mesh triangle count more than doubles).
            int[] sizes = { 7, 10 };
            long[] volTris = new long[sizes.Length];
            int[] inputTris = new int[sizes.Length];

            for (int i = 0; i < sizes.Length; ++i) {
                var inputs = MakeCurvedSandwichRepro(sizes[i]);
                inputTris[i] = inputs[0].TriangleCount + inputs[1].TriangleCount + inputs[2].TriangleCount;
                var part = new ExactMeshPartition(inputs) {
                    Rule = PartitionMaterialRule.HighestIndexWins,
                    SafeRounding = true,
                    AbsorbThinCells = true,
                    StrictRounding = true,
                    WithoutTinySpotsForTest = true      // (it makes the scenes clean)
                };
                Assert.False(part.Compute());
                Assert.Equal(PartitionStatus.RoundingNotClean, part.Status);
                Assert.True(part.Counts.TryGetValue("partition_coupled_joint_probes", out long probes) && probes > 0 && probes <= 131072,
                    $"ev={sizes[i]}: expected 0 < probes <= 131072, got {probes}");
                Assert.True(part.Counts.TryGetValue("partition_coupled_collapse_attempts", out long cAtt) && cAtt <= 4096,
                    $"ev={sizes[i]}: expected collapse_attempts <= 4096, got {cAtt}");
                Assert.True(part.Counts.TryGetValue("partition_coupled_shell_vol_tris", out long vt) && vt > 0,
                    $"ev={sizes[i]}: expected shell_vol_tris > 0, got {vt}");
                // Incremental O(deg) volume updates evaluate < 16 shell triangles per probe on average,
                // whereas O(|shell|) full recomputation would evaluate >= inputTris * probes (~10^8).
                Assert.True(vt < 16L * (probes + cAtt + inputTris[i]),
                    $"ev={sizes[i]}: shell_vol_tris={vt} exceeded O(deg) incremental bound for probes={probes}, cAtt={cAtt}, inputTris={inputTris[i]}");
                volTris[i] = vt;
            }

            // Input triangles more than double (456 -> 996, 2.18x), while incremental shell_vol_tris stays nearly flat (< 1.5x).
            Assert.True(inputTris[1] > 2 * inputTris[0], $"Expected >2x triangle growth, got {inputTris[0]} -> {inputTris[1]}");
            Assert.True(volTris[1] * 2L < volTris[0] * 3L,
                $"Expected sub-linear incremental shell volume work (< 1.5x), got {volTris[0]} -> {volTris[1]}");
        }

        [Theory]
        [InlineData(false, false, false)]
        [InlineData(false, true, true)]
        [InlineData(true, false, true)]
        [InlineData(true, true, false)]
        public void PublicOptOut_AndFailingEscalation_PreserveBaselineOutputsBitIdentically(
            bool strictRounding, bool absorbThinCells, bool trackProvenance)
        {
            // S3 + S5 + M4: On a genuinely failing scene (curved sandwich ev=7, gap=80 ulp), verify:
            //  1) Public EnableCoupledEscalation = false disables escalation completely (no partition_coupled_* counts or phase timer).
            //  2) Default EnableCoupledEscalation = true runs escalation, records diagnostic partition_coupled_* work counts
            //     and coupled_escalation phase timer, and on non-certification preserves Status, Error, RoundingClean,
            //     SharedThreeWitnesses, AbsorbedCells, Complex, InterfaceMaterials, ResultProvenance, MaterialIds,
            //     ExactMaterialVolumes, OccupancyMaskOfMaterial, and all baseline Counts bit-identically to the opt-out baseline.
            var inputs = MakeCurvedSandwichRepro(7);

            var optOut = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                StrictRounding = strictRounding,
                AbsorbThinCells = absorbThinCells,
                TrackFaceProvenance = trackProvenance,
                EnableCoupledEscalation = false
            };
            bool okOff = optOut.Compute();
            Assert.Equal(!strictRounding, okOff);
            Assert.False(optOut.RoundingClean);
            foreach (var k in optOut.Counts.Keys)
                Assert.False(k.StartsWith("partition_coupled_", StringComparison.Ordinal), $"Unexpected coupled count {k} when opt-out");
            Assert.False(optOut.PhaseMilliseconds.ContainsKey("coupled_escalation"));

            var escalated = new ExactMeshPartition(inputs) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                StrictRounding = strictRounding,
                AbsorbThinCells = absorbThinCells,
                TrackFaceProvenance = trackProvenance,
                WithoutTinySpotsForTest = true      // (it makes the scene clean)
            };
            Assert.True(escalated.EnableCoupledEscalation);
            bool okOn = escalated.Compute();
            Assert.Equal(okOff, okOn);
            Assert.False(escalated.RoundingClean);
            Assert.False(escalated.Counts.ContainsKey("partition_coupled_escalations"));
            Assert.True(escalated.Counts.TryGetValue("partition_coupled_joint_probes", out long probes) && probes > 0,
                $"Expected escalation to run and record probes > 0, got {probes}");
            Assert.True(escalated.PhaseMilliseconds.ContainsKey("coupled_escalation"));

            AssertFullBaselineEquality(optOut, escalated, $"S3S5_strict={strictRounding}_abs={absorbThinCells}_prov={trackProvenance}");
        }
    }
}

