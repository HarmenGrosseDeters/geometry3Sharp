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

        // three vertices on edges that no flip can clear: the cut cracks
        static DMesh3 CrackingBox()
        {
            DMesh3 mesh = Box();
            PokeOnEdge(mesh, 10, 0);
            PokeOnEdge(mesh, 10, 2);
            PokeOnEdge(mesh, 12, 2);
            return mesh;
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

        [Fact]
        public void CrackIsReported()
        {
            DMesh3 mesh = CrackingBox();
            var op = Cut(mesh, new Vector3d(1, 1, 1));
            Assert.Equal(0, op.FailedSegmentInsertions);
            Assert.NotEmpty(mesh.BoundaryEdgeIndices());
            Assert.True(op.CutHasCracks);
        }

        // two needles whose long edge is the same after a flip: flipped there and back, the last pass decided, and the cut cracked
        [Fact]
        public void NeedlesAreNotFlippedBackAndForth()
        {
            DMesh3 mesh = Box();
            PokeOnEdge(mesh, 2, 0);
            PokeOnEdge(mesh, 7, 1);
            var op = Cut(mesh, new Vector3d(1, 1, 1));
            Assert.False(op.CutHasCracks);
            Assert.Empty(mesh.BoundaryEdgeIndices());
        }

        // a small crack beside an open sheet whose border the cut splits some 200 times
        [Fact]
        public void CrackIsReportedBesideASplitBorder()
        {
            DMesh3 mesh = new GriddedRectGenerator { Width = 200, Height = 200, EdgeVertices = 41 }.Generate().MakeDMesh();
            DMesh3 box = CrackingBox();
            var centre = new Vector3d(20, 30, 10);
            MeshTransforms.Scale(box, 0.001);
            MeshTransforms.Translate(box, centre);
            MeshEditor.Append(mesh, box);
            var cutter = new TrivialBox3Generator {
                Box = new Box3d(centre + 0.001 * new Vector3d(1.013, 1.027, 1.041), 0.001 * new Vector3d(0.7, 0.6, 0.5))
            }.Generate().MakeDMesh();
            for (int i = 0; i < 100; ++i) {
                var tooth = new Box3d(new Vector3d(-99 + 1.98 * (i + 0.3), 0, -100), new Vector3d(0.6, 1, 1));
                MeshEditor.Append(cutter, new TrivialBox3Generator { Box = tooth }.Generate().MakeDMesh());
            }
            var op = new MeshMeshCut { Target = mesh, CutMesh = cutter };
            op.Compute();
            Assert.Contains(mesh.BoundaryEdgeIndices(), e => mesh.GetVertex(mesh.GetEdgeV(e).a).Distance(centre) < 0.02);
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

        // every open edge stays near the border, and the crack shows only in the length: the border doubles
        [Fact]
        public void CrackAlongTheBorderIsReported()
        {
            DMesh3 sheet = new TrivialRectGenerator { Width = 2, Height = 2 }.Generate().MakeDMesh();
            Assert.Equal(MeshResult.Ok, sheet.PokeTriangle(1, new Vector3d(0.5, 0.5, 2e-6), out _));
            var cutter = new TrivialBox3Generator {
                Box = new Box3d(new Vector3d(-0.087, -0.173, 0.041), new Vector3d(1.1, 0.8, 0.5))
            }.Generate().MakeDMesh();
            var op = new MeshMeshCut { Target = sheet, CutMesh = cutter };
            op.Compute();
            Assert.Equal(12, sheet.BoundaryEdgeIndices().Sum(e => sheet.GetVertex(sheet.GetEdgeV(e).a)
                .Distance(sheet.GetVertex(sheet.GetEdgeV(e).b))), 3);
            Assert.True(op.CutHasCracks);
        }

        // map coordinates with a fine tolerance: the border check counts cells from a corner of the border
        [Fact]
        public void SplitOpenBorderAtMapCoordinatesIsNoCrack()
        {
            DMesh3 sheet = new TrivialRectGenerator { Width = 2, Height = 2 }.Generate().MakeDMesh();
            var centre = new Vector3d(5e5, 5.6e6, 100);
            MeshTransforms.Scale(sheet, 1e-4);
            MeshTransforms.Translate(sheet, centre);
            var cutter = new TrivialBox3Generator {
                Box = new Box3d(centre + 1e-4 * new Vector3d(1.013, 0.027, 0.041), 1e-4 * new Vector3d(0.7, 0.6, 0.5))
            }.Generate().MakeDMesh();
            var op = new MeshMeshCut { Target = sheet, CutMesh = cutter, VertexSnapTol = 1e-8 };
            op.Compute();
            Assert.True(sheet.BoundaryEdgeIndices().Count() > 4, "the cut must split the border");
            Assert.False(op.CutHasCracks);
        }

        [Fact]
        public void SameForEveryPowerOfTwoScale()
        {
            foreach (bool crack in new[] { false, true }) {
                DMesh3 input = crack ? CrackingBox() : Box();
                if (!crack)
                    PokeOnEdge(input, 2, 0);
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
