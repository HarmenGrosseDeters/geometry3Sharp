using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Faults that showed in long chains of operations (#3930, bug hunt G5 chains) </summary>
    public class RemeshChainsTests
    {
        static DMesh3 Box(Vector3d min, Vector3d max, int sub)
        {
            var g = new GridBox3Generator {
                Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)),
                EdgeVertices = sub + 1
            };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 Sphere(double r, int edgeVerts)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = edgeVerts };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 Bool(DMesh3 a, DMesh3 b, ExactMeshBoolean.Operations op)
        {
            var eb = new ExactMeshBoolean(a, b, op);
            Assert.True(eb.Compute());
            return eb.Result;
        }

        // the unguarded run takes the small shell through the surface beside it, which leaves no crossing
        static void CheckNesting(DMesh3 input, double edge, Similarity s)
        {
            var mesh = new DMesh3(input);
            MeshTransforms.PerVertexTransform(mesh, s.Apply);
            var moved = new DMesh3(mesh);
            GuardedRemeshStatus status = GuardedRemesh.Remesh(mesh, s.ApplyLength(edge), out GuardedRemeshReport _);
            Assert.NotEqual(GuardedRemeshStatus.Unguarded, status);
            Assert.True(RemeshCertificate.Compute(moved, mesh).NestingPreserved, s.Name);
            Assert.Equal(MeshRobustRepair.NotCleanReason(moved), MeshRobustRepair.NotCleanReason(mesh));
        }

        [Fact]
        public void GuardedRemesh_CavityStaysInside()
        {
            DMesh3 hollow = Bool(Sphere(10, 24), Box(new Vector3d(9.85, -0.05, -0.05), new Vector3d(9.95, 0.05, 0.05), 1),
                ExactMeshBoolean.Operations.Difference);
            foreach (Similarity s in Similarity.All())
                CheckNesting(hollow, 5.0, s);
        }

        [Fact]
        public void GuardedRemesh_SolidInACavityStaysOutOfTheWall()
        {
            DMesh3 hollow = Bool(Box(new Vector3d(-15, -15, -15), new Vector3d(15, 15, 15), 2), Sphere(10, 24),
                ExactMeshBoolean.Operations.Difference);
            DMesh3 scene = Bool(hollow, Box(new Vector3d(9.92, -0.025, -0.025), new Vector3d(9.97, 0.025, 0.025), 1),
                ExactMeshBoolean.Operations.Union);
            foreach (Similarity s in Similarity.All())
                CheckNesting(scene, 4.0, s);
        }

        [Fact]
        public void Reducer_ProjectionAfterRefinementKeepsBoundaryVertices()
        {
            DMesh3 dome = Sphere(10, 8);
            var below = new List<int>();
            foreach (int t in dome.TriangleIndices())
                if (dome.GetTriCentroid(t).z < 0)
                    below.Add(t);
            foreach (int t in below)
                dome.RemoveTriangle(t, true, false);

            foreach (Similarity s in Similarity.All()) {
                var mesh = new DMesh3(dome);
                MeshTransforms.PerVertexTransform(mesh, s.Apply);
                var before = new DMesh3(mesh);
                DMesh3 target = Sphere(11, 8);
                MeshTransforms.PerVertexTransform(target, s.Apply);
                var reducer = new Reducer(mesh);
                reducer.SetProjectionTarget(MeshProjectionTarget.Auto(target));
                reducer.ReduceToTriangleCount(dome.TriangleCount / 2);

                int boundary = 0, projected = 0;
                foreach (int v in mesh.VertexIndices()) {
                    if (mesh.IsBoundaryVertex(v)) {
                        ++boundary;
                        Assert.Equal(before.GetVertex(v), mesh.GetVertex(v));
                    } else if (mesh.GetVertex(v).Distance(before.GetVertex(v)) > s.ApplyLength(0.5))
                        ++projected;
                }
                // (the projection still runs on the rest)
                Assert.True(boundary > 0 && projected > 0, s.Name);

                // (without the option the boundary is projected, as before)
                var free = new DMesh3(before);
                var loose = new Reducer(free) { PreserveBoundaryShape = false };
                loose.SetProjectionTarget(MeshProjectionTarget.Auto(target));
                loose.ReduceToTriangleCount(dome.TriangleCount / 2);
                int left = 0;
                foreach (int v in free.VertexIndices())
                    if (free.IsBoundaryVertex(v) && free.GetVertex(v).Distance(before.GetVertex(v)) > s.ApplyLength(0.5))
                        ++left;
                Assert.True(left > 0, s.Name);
            }
        }
    }
}
