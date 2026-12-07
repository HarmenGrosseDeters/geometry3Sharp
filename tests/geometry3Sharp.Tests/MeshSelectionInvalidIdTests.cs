using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R54 (invalid IDs in MeshFaceSelection, MeshVertexSelection, and MeshConnectedComponents).
    /// </summary>
    public class MeshSelectionInvalidIdTests
    {
        static DMesh3 Grid(int n) =>
            new GriddedRectGenerator { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();

        [Fact]
        public void ExpandToFaceNeighbours_OnOpenBoundary_NeverPassesInvalidIdToFilter()
        {
            DMesh3 mesh = Grid(3);
            var sel = new MeshFaceSelection(mesh);
            sel.Select(0);

            var seen = new List<int>();
            sel.ExpandToFaceNeighbours(t => { seen.Add(t); return true; });

            Assert.NotEmpty(seen);
            Assert.All(seen, t => Assert.True(mesh.IsTriangle(t), $"filter received invalid triangle id {t}"));
            Assert.True(sel.Count > 1);
            Assert.All(sel, t => Assert.True(mesh.IsTriangle(t)));
        }

        [Fact]
        public void MeshFaceSelection_FloodFill_IgnoresInvalidAndDeletedSeedsAndKeepsValidOnes()
        {
            DMesh3 mesh = Grid(3);
            int removedT = 0;
            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(removedT, false));

            // Invalid seed alone: -1, deleted triangle, out-of-range
            var selInvalid = new MeshFaceSelection(mesh);
            selInvalid.FloodFill(-1);
            Assert.Equal(0, selInvalid.Count);

            selInvalid.FloodFill(new[] { -1, removedT, mesh.MaxTriangleID + 50 });
            Assert.Equal(0, selInvalid.Count);

            // Mixed invalid + valid seed: selects entire valid component with no invalid IDs
            int validT = mesh.TriangleIndices().First();
            var selMixed = new MeshFaceSelection(mesh);
            selMixed.FloodFill(new[] { -1, removedT, validT, 99999 });
            Assert.Equal(mesh.TriangleCount, selMixed.Count);
            Assert.All(selMixed, t => Assert.True(mesh.IsTriangle(t)));
        }

        [Fact]
        public void MeshVertexSelection_FloodFill_IgnoresInvalidAndDeletedSeedsAndKeepsValidOnes()
        {
            DMesh3 mesh = Grid(4);
            int removedV = mesh.VertexIndices().First(v => !mesh.IsBoundaryVertex(v));
            Assert.Equal(MeshResult.Ok, mesh.RemoveVertex(removedV, true, false));

            var selInvalid = new MeshVertexSelection(mesh);
            selInvalid.FloodFill(-1);
            Assert.Equal(0, selInvalid.Count);

            selInvalid.FloodFill(new[] { -1, removedV, mesh.MaxVertexID + 50 });
            Assert.Equal(0, selInvalid.Count);

            int validV = mesh.VertexIndices().First(v => mesh.GetVtxEdgeCount(v) > 0);
            var selMixed = new MeshVertexSelection(mesh);
            selMixed.FloodFill(new[] { -1, removedV, validV, 99999 });
            Assert.True(selMixed.Count > 1);
            Assert.All(selMixed, v => Assert.True(mesh.IsVertex(v)));
        }

        [Fact]
        public void StaticFindConnectedT_InvalidOrDeletedSeed_ReturnsEmptySetAndValidSeedMatchesComponent()
        {
            DMesh3 mesh = Grid(3);
            int removedT = 0;
            Assert.Equal(MeshResult.Ok, mesh.RemoveTriangle(removedT, false));

            Assert.Empty(MeshConnectedComponents.FindConnectedT(mesh, -1));
            Assert.Empty(MeshConnectedComponents.FindConnectedT(mesh, removedT));
            Assert.Empty(MeshConnectedComponents.FindConnectedT(mesh, mesh.MaxTriangleID + 50));

            int validT = mesh.TriangleIndices().First();
            HashSet<int> comp = MeshConnectedComponents.FindConnectedT(mesh, validT);
            Assert.Equal(mesh.TriangleCount, comp.Count);
            Assert.All(comp, t => Assert.True(mesh.IsTriangle(t)));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_SelectionAndConnectedT_IdenticalIds(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 baseMesh = Grid(3);
            DMesh3 moved = Invariance.Transformed(baseMesh, s);

            var refFace = new MeshFaceSelection(baseMesh);
            refFace.Select(0);
            refFace.ExpandToFaceNeighbours(t => { Assert.True(baseMesh.IsTriangle(t)); return true; });
            var movFace = new MeshFaceSelection(moved);
            movFace.Select(0);
            movFace.ExpandToFaceNeighbours(t => { Assert.True(moved.IsTriangle(t)); return true; });
            Assert.Equal(refFace.OrderBy(x => x).ToArray(), movFace.OrderBy(x => x).ToArray());

            var refFF = new MeshFaceSelection(baseMesh); refFF.FloodFill(new[] { -1, 0 });
            var movFF = new MeshFaceSelection(moved); movFF.FloodFill(new[] { -1, 0 });
            Assert.Equal(refFF.OrderBy(x => x).ToArray(), movFF.OrderBy(x => x).ToArray());

            var refVF = new MeshVertexSelection(baseMesh); refVF.FloodFill(new[] { -1, 0 });
            var movVF = new MeshVertexSelection(moved); movVF.FloodFill(new[] { -1, 0 });
            Assert.Equal(refVF.OrderBy(x => x).ToArray(), movVF.OrderBy(x => x).ToArray());

            Assert.Equal(
                MeshConnectedComponents.FindConnectedT(baseMesh, 0).OrderBy(x => x).ToArray(),
                MeshConnectedComponents.FindConnectedT(moved, 0).OrderBy(x => x).ToArray());
            Assert.Empty(MeshConnectedComponents.FindConnectedT(moved, -1));
        }
    }
}
