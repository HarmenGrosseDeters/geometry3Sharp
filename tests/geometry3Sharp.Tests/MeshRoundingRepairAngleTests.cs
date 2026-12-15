using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The angle helpers of the rounding diagnostics (#1047): one definition for "flat", "bent" and "folded back", checked against fixtures whose angle
    /// is known. Oriented normals: 0 = the same direction, 90 = right angle, 180 = opposite (a fold). Plane angle: the orientation is ignored.
    /// </summary>
    public class MeshRoundingRepairAngleTests
    {
        // two triangles that share the edge (0,0,0)-(1,0,0), consistently oriented (the shared edge runs a->b in one and b->a in the other);
        // the free corner of the second one decides the dihedral: on the other side of the edge (in the plane) = flat, in the plane y = 0 above = right angle,
        // on the same side as the first = folded back
        static void Normals(Vector3d freeA, Vector3d freeB, out Vector3d na, out Vector3d nb)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0));
            int c = m.AppendVertex(freeA), d = m.AppendVertex(freeB);
            int t0 = m.AppendTriangle(a, b, c), t1 = m.AppendTriangle(b, a, d);
            Assert.True(t0 >= 0 && t1 >= 0);
            na = m.GetTriNormal(t0);
            nb = m.GetTriNormal(t1);
        }

        [Fact]
        public void Flat_RightAngle_FoldedBack_HaveTheirKnownAngles()
        {
            Vector3d na, nb;
            Normals(new Vector3d(0.5, 1, 0), new Vector3d(0.5, -1, 0), out na, out nb); // flat: one on each side in the plane z = 0
            Assert.Equal(0.0, MeshRoundingRepair.NormalAngleDegrees(na, nb), 9);
            Assert.Equal(0.0, MeshRoundingRepair.PlaneAngleDegrees(na, nb), 9);
            Normals(new Vector3d(0.5, 1, 0), new Vector3d(0.5, 0, 1), out na, out nb); // second one stands up: 90 degrees
            Assert.Equal(90.0, MeshRoundingRepair.NormalAngleDegrees(na, nb), 9);
            Assert.Equal(90.0, MeshRoundingRepair.PlaneAngleDegrees(na, nb), 9);
            Normals(new Vector3d(0.5, 1, 0), new Vector3d(0.5, 2, 0), out na, out nb); // both on the same side: folded back onto each other
            Assert.Equal(180.0, MeshRoundingRepair.NormalAngleDegrees(na, nb), 9);
            Assert.Equal(0.0, MeshRoundingRepair.PlaneAngleDegrees(na, nb), 9); // the plane angle cannot tell a fold from a flat pair
            Normals(new Vector3d(0.5, 1, 0), new Vector3d(0.5, -1, 1), out na, out nb); // a 45 degree bend
            Assert.Equal(45.0, MeshRoundingRepair.NormalAngleDegrees(na, nb), 9);
            Assert.Equal(45.0, MeshRoundingRepair.PlaneAngleDegrees(na, nb), 9);
            Normals(new Vector3d(0.5, 1, 0), new Vector3d(0.5, 1, 1), out na, out nb); // 135 degrees: bent back, a plane angle of 45
            Assert.Equal(135.0, MeshRoundingRepair.NormalAngleDegrees(na, nb), 9);
            Assert.Equal(45.0, MeshRoundingRepair.PlaneAngleDegrees(na, nb), 9);
        }

        [Fact]
        public void ScaledVectors_ZeroVector_AndTheSymmetry()
        {
            var a = new Vector3d(0, 0, 3);
            var b = new Vector3d(0, 0, -0.25);
            Assert.Equal(180.0, MeshRoundingRepair.NormalAngleDegrees(a, b), 9);
            Assert.Equal(MeshRoundingRepair.NormalAngleDegrees(a, new Vector3d(1, 0, 1)), MeshRoundingRepair.NormalAngleDegrees(new Vector3d(1, 0, 1), a), 12);
            Assert.True(double.IsNaN(MeshRoundingRepair.NormalAngleDegrees(Vector3d.Zero, a)));
            Assert.True(double.IsNaN(MeshRoundingRepair.PlaneAngleDegrees(a, Vector3d.Zero)));
            // tiny angles stay exact enough to separate "flat" (below 1 degree) from the rest
            double tiny = MeshRoundingRepair.NormalAngleDegrees(new Vector3d(0, 0, 1), new Vector3d(1e-9, 0, 1));
            Assert.True(tiny > 0 && tiny < 1e-6);
        }

        [Fact]
        public void TheClusterClasses_FlatBentFolded_Fold170_FromTheKnownAngles()
        {
            Func<double, System.Collections.Generic.List<int>> classes = ang => {
                var r = new RepairDiagnostics.ClusterRecord { MaxDihedral = ang, Triangles = 2, Pairs = 1, Layers = 1 };
                return new System.Collections.Generic.List<int>(RepairDiagnostics.Classes(r));
            };
            Assert.Contains(RepairDiagnostics.ClassNoSharedEdge, classes(-1));
            Assert.Contains(RepairDiagnostics.ClassFlat, classes(0.5));
            Assert.Contains(RepairDiagnostics.ClassBent, classes(1));
            Assert.Contains(RepairDiagnostics.ClassBent, classes(89.9));
            Assert.Contains(RepairDiagnostics.ClassFolded, classes(90));
            Assert.DoesNotContain(RepairDiagnostics.ClassFold170, classes(135));  // a sharp crease is folded, not a fold back
            Assert.DoesNotContain(RepairDiagnostics.ClassFold170, classes(170));
            Assert.Contains(RepairDiagnostics.ClassFold170, classes(180));
            Assert.Contains(RepairDiagnostics.ClassFolded, classes(180));
        }
    }
}
