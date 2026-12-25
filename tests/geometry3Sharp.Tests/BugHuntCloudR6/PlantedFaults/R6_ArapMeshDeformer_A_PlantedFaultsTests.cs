using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ArapMeshDeformer_A_PlantedFaultsTests
    {
        // Two triangles, all six vertices are handles (every pose is exactly linear in the handle fraction): a wall at z = 0
        // and a small tilted plate above its inside whose lowest corner is at z = 1. The plate moves by (0, 0, -1.2).
        static DMesh3 WallAndPlate(out Dictionary<int, Vector3d> target)
        {
            var m = new DMesh3();
            int w0 = m.AppendVertex(new Vector3d(-10, -10, 0)), w1 = m.AppendVertex(new Vector3d(10, -10, 0)), w2 = m.AppendVertex(new Vector3d(0, 15, 0));
            int p0 = m.AppendVertex(new Vector3d(-1, -1, 1)), p1 = m.AppendVertex(new Vector3d(1, -1, 1.04)), p2 = m.AppendVertex(new Vector3d(0, 1, 1.08));
            m.AppendTriangle(w0, w1, w2);
            m.AppendTriangle(p0, p1, p2);
            target = new Dictionary<int, Vector3d>();
            foreach (int v in new[] { w0, w1, w2 }) target[v] = m.GetVertex(v);
            foreach (int v in new[] { p0, p1, p2 }) target[v] = m.GetVertex(v) + new Vector3d(0, 0, -1.2);
            return m;
        }

        // Promise (ResultInfo.FirstContactTime): "In ComputePath/SolvePath it is mapped to the global handle-fraction axis";
        // ARAP_DEFORMATION.md: "the failed step's conservative sweep lower bound mapped to [HandleFraction, 1]".
        // By hand: the lowest corner is at z = 1 - 1.2 f, so the contact is at f = 1 / 1.2 = 0.8333, for any number of steps.
        // With 2 steps, step 2 runs from f = 0.5 (z = 0.4) to f = 1 (z = -0.2): local time 0.4 / 0.6 = 2/3, mapped 0.5 + 2/3 * 0.5 = 0.8333.
        // The code multiplies nextFrac * local time = 1 * 2/3 = 0.6667 (the start fraction of the step is left out).
        [Fact]
        public void ComputePath_FirstContactTimeOfALaterStep_IsNotMappedToTheHandleFractionAxis()
        {
            Dictionary<int, Vector3d> target;
            DMesh3 mesh = WallAndPlate(out target);
            double exact = 1.0 / 1.2;

            var one = new ArapMeshDeformer(mesh).ComputePath(target, 1);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, one.Status);
            Assert.True(Math.Abs(one.FirstContactTime - exact) < 1e-3, "premise: 1 step gives the contact at 0.8333, got " + one.FirstContactTime.ToString("R"));

            var two = new ArapMeshDeformer(mesh).ComputePath(target, 2);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, two.Status);
            Assert.Equal(0.5, two.HandleFraction);
            Assert.True(Math.Abs(two.FirstContactTime - exact) < 1e-3,
                "first contact of the 2-step path: expected " + exact.ToString("R") + ", got " + two.FirstContactTime.ToString("R"));
        }
    }
}
