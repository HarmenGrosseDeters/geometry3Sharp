using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Public-API fail-first regression tests for complex-aware coupled rounding escalation in
    /// <see cref="ExactMeshPartition"/>. Uses only public APIs present on the base branch so
    /// <c>tools/new_tests_on_base.py --require-failing</c> compiles and runs them against the
    /// baseline library, where baseline Policy R2 fails with <see cref="PartitionStatus.RoundingNotClean"/>.
    /// </summary>
    public class ExactMeshPartitionCoupledRoundingTestsFailFirst
    {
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

        static void AssertStrictCleanPartition(ExactMeshPartition part, string label)
        {
            Assert.Equal(PartitionStatus.Success, part.Status);
            Assert.True(part.RoundingClean, $"{label}: RoundingClean false ({part.Error})");
            Assert.NotNull(part.Complex);
            Assert.True(part.Complex.TriangleCount > 0, $"{label}: empty complex");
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
                string reason = MeshRobustRepair.NotCleanReason(mat);
                Assert.True(string.IsNullOrEmpty(reason), $"{label} mat {m}: NotCleanReason=\"{reason}\"");
            }
        }

        [Fact]
        public void FamilyA_B1Canonical_PublicApi_ResolvesCleanlyWithoutThinCellAbsorption()
        {
            var rot = new Quaterniond(new Vector3d(-0.4112801700796736, -0.44284139037547204, 0.7967057955541391), 37.4566351400952);
            var boxB = MakeRotatedBox(new Vector3d(0.125, 0.25, -1), new Vector3d(3, 3, 1), rot);
            var P = new Vector3d(1.063783051644427, 0.11520864507639227, 0.44931627762301596);
            var Q0 = new Vector3d(1.2616597502820914, 0.3387979863807363, 0.47851591103421687);
            var Q1 = new Vector3d(0.7902790230357921, 0.17039325479155337, 0.33908830846168053);
            var Q2 = new Vector3d(1.1394103816157009, -0.16356530594327243, 0.5303446133723184);
            var tetA = MakeTet(P, Q0, Q1, Q2);

            var part = new ExactMeshPartition(new[] { tetA, boxB }) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = false,
                StrictRounding = true
            };
            Assert.True(part.Compute(), part.Error);
            Assert.Empty(part.AbsorbedCells);
            AssertStrictCleanPartition(part, "FailFirst_FamilyA_B1");
        }

        [Fact]
        public void FamilyC_UnabsorbableSandwiched3Mat_PublicApi_ResolvesCleanly()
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

            var part = new ExactMeshPartition(new[] { midBox, boxBot, boxTop }) {
                Rule = PartitionMaterialRule.HighestIndexWins,
                SafeRounding = true,
                AbsorbThinCells = true,
                StrictRounding = true
            };
            Assert.True(part.Compute(), part.Error);
            Assert.Empty(part.AbsorbedCells);
            Assert.Equal(3, part.MaterialIds.Length);
            AssertStrictCleanPartition(part, "FailFirst_FamilyC_Sandwiched3Mat");
        }
    }
}
