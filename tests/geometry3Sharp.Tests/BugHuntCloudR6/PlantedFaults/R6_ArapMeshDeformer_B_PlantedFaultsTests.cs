using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ArapMeshDeformer_B_PlantedFaultsTests
    {
        static Vector3d V(double x, double y, double z) { return new Vector3d(x, y, z); }

        // the unit square (0,0) (1,0) (1,1) (0,1), two triangles, with its corners mapped by f
        static int[] AddSquare(DMesh3 m, Func<Vector3d, Vector3d> f)
        {
            var v = new int[4];
            v[0] = m.AppendVertex(f(V(0, 0, 0)));
            v[1] = m.AppendVertex(f(V(1, 0, 0)));
            v[2] = m.AppendVertex(f(V(1, 1, 0)));
            v[3] = m.AppendVertex(f(V(0, 1, 0)));
            m.AppendTriangle(v[0], v[1], v[2]);
            m.AppendTriangle(v[0], v[2], v[3]);
            return v;
        }

        // a fixed wall [-1,1] x [-1,1] at z = 0 and a plate [-0.5,0.5] x [-0.25,0.25] at z = 1; all vertices are handles
        static DMesh3 WallAndPlate(out int[] wall, out int[] plate)
        {
            var m = new DMesh3();
            wall = AddSquare(m, p => V(2 * p.x - 1, 2 * p.y - 1, 0));
            plate = AddSquare(m, p => V(p.x - 0.5, 0.5 * p.y - 0.25, 1));
            return m;
        }

        static Dictionary<int, Vector3d> MovePlate(DMesh3 m, int[] wall, int[] plate, double dz)
        {
            var h = new Dictionary<int, Vector3d>();
            foreach (int v in wall) h[v] = m.GetVertex(v);
            foreach (int v in plate) h[v] = m.GetVertex(v) + V(0, 0, dz);
            return h;
        }

        // Promise (docs/design/ARAP_DEFORMATION.md): "FirstContactTime is the failed step's conservative sweep lower bound mapped to
        // [HandleFraction, 1]"; field: "it is mapped to the global handle-fraction axis".
        // The plate moves rigidly from z = 1 by -1.25, so it meets the wall z = 0 at the fraction 1 / 1.25 = 0.8, whatever the steps are.
        // With 2 steps the failed step goes from 0.5 (z = 0.375) to 1 (z = -0.25); the sweep time is 0.375 / 0.625 = 0.6, and
        // 0.5 + 0.5 * 0.6 = 0.8. The code returns nextFrac * 0.6 = 0.6 (line 676).
        [Fact]
        public void ComputePath_FirstContactTime_IsNotOffsetByTheStartOfTheStep()
        {
            int[] wall, plate;
            DMesh3 mesh = WallAndPlate(out wall, out plate);
            var target = MovePlate(mesh, wall, plate, -1.25);

            var one = new ArapMeshDeformer(mesh).ComputePath(target, 1);
            Assert.True(one.Status == ArapMeshDeformer.Status.StoppedAtContact, "premise, 1 step: status " + one.Status);
            Assert.True(Math.Abs(one.FirstContactTime - 0.8) < 1e-3, "premise, 1 step: contact time " + one.FirstContactTime.ToString("R"));

            var two = new ArapMeshDeformer(mesh).ComputePath(target, 2);
            Assert.True(two.Status == ArapMeshDeformer.Status.StoppedAtContact, "premise, 2 steps: status " + two.Status);
            Assert.True(two.HandleFraction == 0.5, "premise, 2 steps: handle fraction " + two.HandleFraction.ToString("R"));
            Assert.True(Math.Abs(two.FirstContactTime - 0.8) < 1e-3,
                "the plate meets the wall at the handle fraction 0.8, FirstContactTime is " + two.FirstContactTime.ToString("R"));
        }
    }
}
