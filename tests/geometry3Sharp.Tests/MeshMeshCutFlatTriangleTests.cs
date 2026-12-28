using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

#pragma warning disable CS0618 // MeshMeshCut is obsolete: it is still in the API

namespace geometry3Sharp.Tests
{
    /// <summary>MeshMeshCut beside triangles without area: no crack, or CutHasCracks (#4453).</summary>
    public class MeshMeshCutFlatTriangleTests
    {
        static DMesh3 Box() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();

        // a vertex on an edge of triangle t: one of the three new triangles has no area, the mesh stays closed
        static void PokeOnEdge(DMesh3 mesh, int t, int weightZero)
        {
            var w = new Vector3d(0.5, 0.5, 0.5);
            w[weightZero] = 0;
            Assert.Equal(MeshResult.Ok, mesh.PokeTriangle(t, w, out _));
        }

        static MeshMeshCut Cut(DMesh3 target, Vector3d centre)
        {
            var cutter = new TrivialBox3Generator {
                Box = new Box3d(centre + new Vector3d(0.013, 0.027, 0.041), new Vector3d(0.7, 0.6, 0.5))
            }.Generate().MakeDMesh();
            var op = new MeshMeshCut { Target = target, CutMesh = cutter };
            op.Compute();
            return op;
        }

        static Dictionary<int, double> AreaPerGroup(DMesh3 mesh) =>
            mesh.TriangleIndices().GroupBy(t => mesh.GetTriangleGroup(t))
                .Select(g => (g.Key, Area: g.Sum(t => mesh.GetTriArea(t))))
                .Where(g => g.Area > 1e-9).ToDictionary(g => g.Key, g => g.Area);

        [Fact]
        public void CutBesideAFlatTriangleHasNoCrack()
        {
            DMesh3 mesh = Box();
            mesh.EnableTriangleGroups();
            foreach (int t in mesh.TriangleIndices())
                mesh.SetTriangleGroup(t, 1 + t);
            PokeOnEdge(mesh, 2, 0);
            Dictionary<int, double> areas = AreaPerGroup(mesh);
            var op = Cut(mesh, new Vector3d(1, 1, 1));
            Assert.False(op.CutHasCracks);
            Assert.Empty(mesh.BoundaryEdgeIndices());
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true));
            Dictionary<int, double> after = AreaPerGroup(mesh);
            Assert.Equal(areas.Keys.OrderBy(k => k), after.Keys.OrderBy(k => k));
            foreach (int g in areas.Keys)
                Assert.Equal(areas[g], after[g], 9);
        }

        // two vertices on edges: the edge cannot be flipped, and the cut cracks
        [Fact]
        public void CrackIsReported()
        {
            DMesh3 mesh = Box();
            PokeOnEdge(mesh, 2, 0);
            PokeOnEdge(mesh, 7, 1);
            var op = Cut(mesh, new Vector3d(1, 1, 1));
            Assert.Equal(0, op.FailedSegmentInsertions);
            Assert.NotEmpty(mesh.BoundaryEdgeIndices());
            Assert.True(op.CutHasCracks);
        }

        [Fact]
        public void SplitOpenBorderIsNoCrack()
        {
            DMesh3 sheet = new TrivialRectGenerator { Width = 2, Height = 2 }.Generate().MakeDMesh();
            int before = sheet.BoundaryEdgeIndices().Count();
            var op = Cut(sheet, new Vector3d(1, 0, 0));
            Assert.True(sheet.BoundaryEdgeIndices().Count() > before, "the cut must split the border");
            Assert.False(op.CutHasCracks);
        }

        [Fact]
        public void SameForEveryPowerOfTwoScale()
        {
            foreach (bool crack in new[] { false, true }) {
                DMesh3 input = Box();
                PokeOnEdge(input, 2, 0);
                if (crack)
                    PokeOnEdge(input, 7, 1);
                DMesh3 reference = new DMesh3(input);
                Cut(reference, new Vector3d(1, 1, 1));
                foreach (Similarity sim in Similarity.All()) {
                    if (!sim.IsExact)
                        continue;
                    DMesh3 mesh = Invariance.Transformed(input, sim);
                    var cutter = new TrivialBox3Generator {
                        Box = new Box3d(new Vector3d(1.013, 1.027, 1.041), new Vector3d(0.7, 0.6, 0.5))
                    }.Generate().MakeDMesh();
                    double scale = sim.Apply(new Vector3d(1, 0, 0)).Distance(sim.Apply(Vector3d.Zero));
                    var op = new MeshMeshCut { Target = mesh, CutMesh = Invariance.Transformed(cutter, sim), VertexSnapTol = 1e-5 * scale };
                    op.Compute();
                    Assert.Equal(crack, op.CutHasCracks);
                    Assert.Equal(reference.TriangleIndices().Select(t => reference.GetTriangle(t)),
                        mesh.TriangleIndices().Select(t => mesh.GetTriangle(t)));
                }
            }
        }
    }
}
