using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR6
{
    public class R6_ArapMeshDeformer_B_OpenContractTests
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

        // Promise: SelfIntersections is the "Verdict of the self-intersection check of Mesh"; Intersects: "The returned mesh intersects
        // itself and the input does not"; StoppedAtContact "carries the last verified clean mesh".
        // Shift -2 in 4 steps: step 1 ends at z = 0.5 (clean, returned), step 2 at z = 0 (in the wall, not returned). The returned mesh
        // has the plate at z = 0.5 and the wall at z = 0: it does not intersect itself.
        [Fact]
        public void ComputePath_StoppedAtContact_CallsTheCleanReturnedMeshIntersecting()
        {
            int[] wall, plate;
            DMesh3 mesh = WallAndPlate(out wall, out plate);
            var r = new ArapMeshDeformer(mesh).ComputePath(MovePlate(mesh, wall, plate, -2), 4);
            Assert.True(r.Status == ArapMeshDeformer.Status.StoppedAtContact, "premise: status " + r.Status);
            Assert.True(r.HandleFraction == 0.25, "premise: handle fraction " + r.HandleFraction.ToString("R"));
            Assert.True(r.Mesh != null, "premise: a mesh is returned");
            foreach (int v in plate)
                Assert.True(Math.Abs(r.Mesh.GetVertex(v).z - 0.5) < 1e-12, "premise: the returned plate is at z = 0.5");
            Assert.False(MeshRepairMetrics.HasSelfIntersections(r.Mesh), "premise: the returned mesh is clean");
            Assert.True(r.SelfIntersections != ArapMeshDeformer.SelfIntersectionStatus.Intersects,
                "the returned mesh does not intersect itself, SelfIntersections is " + r.SelfIntersections);
        }
    }
}
