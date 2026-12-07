using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R55 (MeshValidation.IsBoundaryLoop and IsEdgeLoop).
    /// </summary>
    public class MeshValidationLoopTests
    {
        static DMesh3 Grid(int n) =>
            new GriddedRectGenerator { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();

        [Fact]
        public void IsBoundaryLoop_InvalidVertexId_ReturnsNotAVertexWithoutThrowing()
        {
            DMesh3 mesh = Grid(4);
            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { -1, 0, 1 }, new int[3], false)));
            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { 0, 1, mesh.MaxVertexID + 5 }, new int[3], false)));

            // Deleted interior vertex id returns NotAVertex while outer boundary vertices remain boundary vertices.
            int removed = mesh.VertexIndices().First(v => !mesh.IsBoundaryVertex(v));
            Assert.Equal(MeshResult.Ok, mesh.RemoveVertex(removed, true, false));
            int bdryV = mesh.VertexIndices().First(v => mesh.IsBoundaryVertex(v));
            int bdryV2 = mesh.VertexIndices().Last(v => mesh.IsBoundaryVertex(v));
            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { bdryV, removed, bdryV2 }, new int[3], false)));
        }

        [Fact]
        public void ShortAndRepeatedVertexLoops_RejectedByBothIsEdgeLoopAndIsBoundaryLoop()
        {
            DMesh3 mesh = Grid(3);
            EdgeLoop bdry = new MeshBoundaryLoops(mesh)[0];
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(mesh, bdry));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(mesh, bdry));

            // 0. Valid 3-vertex triangle loop returns Ok in both methods (kills N < 3 -> N <= 3).
            var singleTri = new DMesh3();
            singleTri.AppendVertex(Vector3d.Zero);
            singleTri.AppendVertex(Vector3d.AxisX);
            singleTri.AppendVertex(Vector3d.AxisY);
            singleTri.AppendTriangle(0, 1, 2);
            EdgeLoop triLoop = new MeshBoundaryLoops(singleTri)[0];
            Assert.Equal(3, triLoop.VertexCount);
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(singleTri, triLoop));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(singleTri, triLoop));

            // 1. Boundary loop listed twice (kills dropping duplicate-vertex check in both methods).
            int[] twiceV = bdry.Vertices.Concat(bdry.Vertices).ToArray();
            int[] twiceE = bdry.Edges.Concat(bdry.Edges).ToArray();
            var doubled = new EdgeLoop(mesh, twiceV, twiceE, false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, doubled));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, doubled));

            // 2. Two-vertex back-and-forth edge loop: IsEdgeLoop returns NearDenegerateInputGeometry (was Ok on master);
            //    IsBoundaryLoop keeps master's IncorrectLoopOrientation.
            int bdryEid = bdry.Edges[0];
            Index2i bev = mesh.GetOrientedBoundaryEdgeV(bdryEid);
            var twoV = new EdgeLoop(mesh, new[] { bev.a, bev.b }, new[] { bdryEid, bdryEid }, false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, twoV));
            Assert.Equal(ValidationStatus.IncorrectLoopOrientation, MeshValidation.IsBoundaryLoop(mesh, twoV));

            // 3. Empty loop rejected by both (was Ok on master; kills dropping N < 3 in IsBoundaryLoop);
            //    1-vertex loop on vertex 0 keeps master's VerticesNotConnectedByEdge, while 1-vertex on a
            //    higher-id vertex (where FindEdge(v, v) finds an incident edge) returns NearDenegerateInputGeometry in IsEdgeLoop.
            var empty = new EdgeLoop(mesh, Array.Empty<int>(), Array.Empty<int>(), false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, empty));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, empty));

            var singleZero = new EdgeLoop(mesh, new[] { 0 }, Array.Empty<int>(), false);
            Assert.Equal(ValidationStatus.VerticesNotConnectedByEdge, MeshValidation.IsEdgeLoop(mesh, singleZero));
            Assert.Equal(ValidationStatus.VerticesNotConnectedByEdge, MeshValidation.IsBoundaryLoop(mesh, singleZero));

            int hiV = bdry.Vertices.Max();
            var singleHi = new EdgeLoop(mesh, new[] { hiV }, Array.Empty<int>(), false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, singleHi));
            Assert.NotEqual(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(mesh, singleHi));

            // 4. Existing error statuses still returned for valid-length simple loops.
            var reversed = new EdgeLoop(mesh, Enumerable.Reverse(bdry.Vertices).ToArray(), Enumerable.Reverse(bdry.Edges).ToArray(), false);
            Assert.Equal(ValidationStatus.IncorrectLoopOrientation, MeshValidation.IsBoundaryLoop(mesh, reversed));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(mesh, reversed));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_LoopValidationStatusesUnchanged(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh = Invariance.Transformed(Grid(3), s);
            EdgeLoop bdry = new MeshBoundaryLoops(mesh)[0];

            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(mesh, bdry));
            Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(mesh, bdry));

            var doubled = new EdgeLoop(mesh, bdry.Vertices.Concat(bdry.Vertices).ToArray(), bdry.Edges.Concat(bdry.Edges).ToArray(), false);
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsBoundaryLoop(mesh, doubled));
            Assert.Equal(ValidationStatus.NearDenegerateInputGeometry, MeshValidation.IsEdgeLoop(mesh, doubled));

            Assert.Equal(ValidationStatus.NotAVertex,
                MeshValidation.IsBoundaryLoop(mesh, new EdgeLoop(mesh, new[] { -1, 0, 1 }, new int[3], false)));
        }
    }
}
