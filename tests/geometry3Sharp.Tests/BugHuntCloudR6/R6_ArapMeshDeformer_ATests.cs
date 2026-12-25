using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ArapMeshDeformer_ATests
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

        // Promise (ResultInfo.QuasiNewtonLocalSteps): "Number of candidate steps of QuasiNewtonHistory that were evaluated
        // (one local step each, halvings included); 0 when it is off." It is on here, and the path returns the mesh and the Iterations of
        // step 1, which is the solve at half the motion. That solve, run directly, counts candidates; StoppedAtContact reports 0.
        [Fact]
        public void ComputePath_StoppedAtContact_LosesTheQuasiNewtonCounters()
        {
            // a 5 x 3 grid with the left column fixed and the middle of the right column lifted to z = 2, through a wall at z = 1.5
            var mesh = new DMesh3();
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 5; ++i) mesh.AppendVertex(new Vector3d(i, j, 0));
            for (int j = 0; j < 2; ++j)
                for (int i = 0; i < 4; ++i) {
                    int v = 5 * j + i;
                    mesh.AppendTriangle(v, v + 1, v + 6);
                    mesh.AppendTriangle(v, v + 6, v + 5);
                }
            int w0 = mesh.AppendVertex(new Vector3d(1.5, -10, 1.5)), w1 = mesh.AppendVertex(new Vector3d(20, 1, 1.5)), w2 = mesh.AppendVertex(new Vector3d(1.5, 12, 1.5));
            mesh.AppendTriangle(w0, w1, w2);
            var half = new Dictionary<int, Vector3d>();
            foreach (int v in new[] { 0, 5, 10, w0, w1, w2 }) half[v] = mesh.GetVertex(v);
            var full = new Dictionary<int, Vector3d>(half);
            half[9] = new Vector3d(4, 1, 1);
            full[9] = new Vector3d(4, 1, 2);

            var arap = new ArapMeshDeformer(mesh);
            arap.Options.QuasiNewtonHistory = 5;
            arap.Options.EnergyTolerance = 0;
            var direct = arap.Compute(half);
            Assert.NotNull(direct.Mesh);
            Assert.True(direct.QuasiNewtonLocalSteps > 0, "premise: the solve at half the motion evaluates quasi-Newton candidates");

            var path = arap.ComputePath(full, 2);
            Assert.Equal(ArapMeshDeformer.Status.StoppedAtContact, path.Status);
            Assert.Equal(0.5, path.HandleFraction);
            Assert.Equal(direct.Iterations, path.Iterations);
            foreach (int v in mesh.VertexIndices()) Assert.Equal(direct.Mesh.GetVertex(v), path.Mesh.GetVertex(v));
            Assert.True(path.QuasiNewtonLocalSteps >= direct.QuasiNewtonLocalSteps,
                "quasi-Newton candidates evaluated: at least " + direct.QuasiNewtonLocalSteps + ", reported " + path.QuasiNewtonLocalSteps);
        }

        // Promise (ResultInfo.Energy): "Energy of the returned mesh divided by twice the weighted sum of squared rest edge lengths
        // (dimensionless, equal for all similarities)". Two separate triangles, one at rest and one stretched, and the same
        // problem turned by 45 degrees about z. Each component is divided by its largest coordinate difference from its first
        // vertex, which a rotation changes by a different factor per component (10 -> 7.78 and 1 -> 1.41), so the weighting changes.
        // An independent solver gives the same surface in both frames; energies 0.27798 and 0.15326 with the code's scales.
        [Fact]
        public void Energy_OfAMeshWithTwoComponents_ChangesUnderARotation()
        {
            Vector3d[] points = {
                new Vector3d(0, 0, 0), new Vector3d(10, 0, 0), new Vector3d(5, 6, 0),
                new Vector3d(100, 0, 0), new Vector3d(101, 1, 0), new Vector3d(99.9, 1, 0)
            };
            Matrix3d turn = Matrix3d.AxisAngleD(Vector3d.AxisZ, 45);
            var results = new ArapMeshDeformer.ResultInfo[2];
            for (int k = 0; k < 2; ++k) {
                var mesh = new DMesh3();
                foreach (Vector3d p in points) mesh.AppendVertex(k == 0 ? p : turn * p);
                mesh.AppendTriangle(0, 1, 2);
                mesh.AppendTriangle(3, 4, 5);
                var stretched = new Vector3d(102, 2, 0);
                var handles = new Dictionary<int, Vector3d> {
                    [0] = mesh.GetVertex(0), [1] = mesh.GetVertex(1), [3] = mesh.GetVertex(3), [4] = k == 0 ? stretched : turn * stretched
                };
                var arap = new ArapMeshDeformer(mesh);
                arap.Options.EnergyTolerance = 0;
                arap.Options.MaxIterations = 5000;
                results[k] = arap.Compute(handles);
                Assert.Equal(ArapMeshDeformer.Status.Success, results[k].Status);
            }
            foreach (int v in new[] { 2, 5 })
                Assert.True((turn * results[0].Mesh.GetVertex(v) - results[1].Mesh.GetVertex(v)).Length < 1e-5, "premise: both frames give the same surface");
            Assert.True(results[0].Energy > 0.01, "premise: the second triangle is stretched");
            Assert.True(Math.Abs(results[1].Energy - results[0].Energy) < 1e-3 * results[0].Energy,
                "energy " + results[0].Energy.ToString("R") + ", after a rotation by 45 degrees " + results[1].Energy.ToString("R"));
        }

        // Promise: Status.DegenerateTriangle; ARAP_DEFORMATION.md: "Validate finite coordinates, triangle geometry and handles";
        // the comment at HasRepresentableArea: "The three projected orientations decide collinearity exactly".
        // (0,0,0), (1,3,0), (3,9,0) are on the line y = 3x: 1 * 9 - 3 * 3 = 0, area exactly 0. With all vertices as handles the class
        // says DegenerateTriangle. With a free vertex the test runs on coordinates divided by 10, where rounding gives the triangle an area of
        // about 1e-17 and cotangents of about 1e16, and the solve reports Success (energy about 1e-16 for a strongly bent mesh).
        [Fact]
        public void CollapsedTriangle_WithAFreeVertex_IsSuccessInsteadOfDegenerateTriangle()
        {
            var mesh = new DMesh3();
            int a = mesh.AppendVertex(new Vector3d(0, 0, 0)), b = mesh.AppendVertex(new Vector3d(1, 3, 0));
            int c = mesh.AppendVertex(new Vector3d(3, 9, 0)), d = mesh.AppendVertex(new Vector3d(10, 0, 0));
            mesh.AppendTriangle(a, b, c);
            mesh.AppendTriangle(c, d, a);
            Assert.Equal(2, mesh.TriangleCount);
            var handles = new Dictionary<int, Vector3d> { [a] = mesh.GetVertex(a), [c] = mesh.GetVertex(c), [d] = new Vector3d(15, 0, 5) };

            var all = new Dictionary<int, Vector3d>(handles);
            all[b] = mesh.GetVertex(b);
            Assert.Equal(ArapMeshDeformer.Status.DegenerateTriangle, new ArapMeshDeformer(mesh).Compute(all).Status);

            var result = new ArapMeshDeformer(mesh).Compute(handles);
            Assert.True(result.Status == ArapMeshDeformer.Status.DegenerateTriangle,
                "a triangle of area exactly 0: expected DegenerateTriangle, got " + result.Status + " with energy " + result.Energy.ToString("R"));
        }
    }
}
