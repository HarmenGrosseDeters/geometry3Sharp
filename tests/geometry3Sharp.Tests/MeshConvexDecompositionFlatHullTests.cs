using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>Hulls of MeshConvexDecomposition without triangles that have no area (#4451).</summary>
    public class MeshConvexDecompositionFlatHullTests
    {
        // a box with many vertices along its edges, turned: rounded, they are beside the edges, so the exact hull keeps them
        static DMesh3 TurnedGridBox()
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.4)), EdgeVertices = 7, NoSharedVertices = false };
            DMesh3 box = g.Generate().MakeDMesh();
            return Invariance.Transformed(box, Similarity.Rotated);
        }

        static MeshConvexDecomposition Run(DMesh3 mesh)
        {
            var d = new MeshConvexDecomposition(mesh);
            Assert.True(d.Compute(), d.Error);
            return d;
        }

        [Fact]
        public void HullsOfTurnedBoxHaveNoFlatTriangles()
        {
            DMesh3 mesh = TurnedGridBox();
            // the input of the test must have the fault: its exact hull has triangles without area
            Assert.NotEqual(MeshRobustRepair.Defects.None, MeshRobustRepair.FindDefects(ConvexHull3.Compute(mesh)) & MeshRobustRepair.Defects.DegenerateTriangles);

            MeshConvexDecomposition d = Run(mesh);
            ConvexDecompositionPiece piece = Assert.Single(d.Pieces);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(piece.Hull, checkSelfIntersections: true));
            Assert.True(ConvexHull3.IsClosedMeshConvex(piece.Hull));
            // the part is inside of its hull, exactly
            var hull = new ConvexHull3(piece.Hull) { BuildMesh = false };
            Assert.True(hull.Compute(), hull.Error);
            foreach (Vector3d v in mesh.Vertices())
                Assert.True(hull.PointLocation(v) <= 0);
            Assert.InRange(piece.HullVolume, 0.28 * 8 * (1 - 1e-7), 0.28 * 8 * (1 + 1e-7));
        }

        // A vertex farther beside an edge than the smallest step (9e-9 diagonals, on a short edge, so that the triangle has no area):
        // the step follows its distance. The hull is a thin triangle below a square.
        [Fact]
        public void LargerHullTakesInAVertexFartherFromItsEdge()
        {
            var points = new[] {
                new Vector3d(-2.5e-4, 0, 0), new Vector3d(2.5e-4, 0, 0), new Vector3d(0, 2.7e-8, 0),
                new Vector3d(-1, -1, 1), new Vector3d(1, -1, 1), new Vector3d(1, 1, 1), new Vector3d(-1, 1, 1),
            };
            var exact = new ConvexHull3(points) { BuildMesh = true };
            Assert.True(exact.Compute(), exact.Error);
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(exact.Result));
            ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out double moved);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(larger.Result, checkSelfIntersections: true));
            Assert.InRange(moved, 2.7e-8, 1e-7);
        }

        [Fact]
        public void SameHullsForEveryPowerOfTwoScale()
        {
            DMesh3 mesh = TurnedGridBox();
            DMesh3 hull = Run(mesh).Pieces[0].Hull;
            foreach (Similarity sim in Similarity.All()) {
                MeshConvexDecomposition d = Run(Invariance.Transformed(mesh, sim));
                DMesh3 h = Assert.Single(d.Pieces).Hull;
                Assert.Equal("", MeshRobustRepair.NotCleanReason(h, checkSelfIntersections: true));
                if (!sim.IsExact)
                    continue;
                Assert.Equal(hull.TriangleIndices().Select(t => hull.GetTriangle(t)), h.TriangleIndices().Select(t => h.GetTriangle(t)));
                Assert.Equal(hull.VertexIndices().Select(v => sim.Apply(hull.GetVertex(v))), h.VertexIndices().Select(v => h.GetVertex(v)));
            }
        }

        [Fact]
        public void LargerHullReachesNoFartherThanStated()
        {
            ConvexHull3 exact = new ConvexHull3(TurnedGridBox()) { BuildMesh = true };
            Assert.True(exact.Compute(), exact.Error);
            ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out double moved);
            Assert.NotSame(exact, larger);
            Assert.InRange(moved, 1e-10, 1e-7);
            var tree = new DMeshAABBTree3(exact.Result, true);
            foreach (Vector3d v in larger.HullVertices) {
                if (exact.PointLocation(v) <= 0)
                    continue;
                tree.FindNearestTriangle(v, out double distanceSquared);
                Assert.InRange(distanceSquared, 0, moved * moved * (1 + 1e-6));
            }
            // and the exact hull is inside of it
            var outer = new ConvexHull3(larger.Result) { BuildMesh = false };
            Assert.True(outer.Compute(), outer.Error);
            foreach (Vector3d v in exact.HullVertices)
                Assert.True(outer.PointLocation(v) <= 0);
            // nothing to do: the same object, nothing moved
            ConvexHull3 cube = new ConvexHull3(new TrivialBox3Generator().Generate().MakeDMesh()) { BuildMesh = true };
            Assert.True(cube.Compute(), cube.Error);
            Assert.Same(cube, MeshConvexDecomposition.LeaveOutFlatVertices(cube, 0, out moved));
            Assert.Equal(0.0, moved);
        }

        // Thin hulls: the centre lies nearly in line with a long edge, so moving the edge's ends away from it does not move the edge out,
        // and a vertex beside the edge stays outside of the larger vertices alone. The new hull must still contain it.
        [Fact]
        public void LargerHullContainsTheExactHullWhereItIsThin()
        {
            var r = new Random(4);
            int changed = 0;
            for (int run = 0; run < 300; ++run) {
                double thin = Math.Pow(10, -r.Next(6, 11));
                var points = new System.Collections.Generic.List<Vector3d>();
                for (int i = 0; i < 6; ++i)
                    points.Add(new Vector3d(r.NextDouble(), thin * r.NextDouble(), thin * r.NextDouble()));
                Vector3d a = new Vector3d(0, 0, 0), b = new Vector3d(1, 0, 0);
                points.Add(a);
                points.Add(b);
                points.Add(new Vector3d(r.NextDouble(), -thin * 0.1 * r.NextDouble(), -thin * 0.1 * r.NextDouble()));
                var exact = new ConvexHull3(points) { BuildMesh = true };
                if (!exact.Compute())
                    continue;
                ConvexHull3 larger = MeshConvexDecomposition.LeaveOutFlatVertices(exact, 0, out _);
                if (larger == exact)
                    continue;
                changed++;
                var outer = new ConvexHull3(larger.Result) { BuildMesh = false };
                Assert.True(outer.Compute(), outer.Error);
                foreach (Vector3d v in exact.HullVertices)
                    Assert.True(outer.PointLocation(v) <= 0, $"run {run}");
            }
            Assert.True(changed > 10, changed.ToString());
        }
    }
}
