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

        [Fact]
        public void BowtieLoopsFromMeshBoundaryLoops_PassValidationAndDownstreamValidators()
        {
            // Verify that every loop emitted by MeshBoundaryLoops on bowtie meshes (2-wing bowtie, 3-wing bowtie,
            // and interleaved 2-bowtie) is simple and keeps ValidationStatus.Ok in MeshValidation and its callers.
            // 1. 2-wing bowtie: two triangles sharing vertex 0.
            var bow2 = new DMesh3();
            bow2.AppendVertex(new Vector3d(0, 0, 0));
            bow2.AppendVertex(new Vector3d(1, 0, 0));
            bow2.AppendVertex(new Vector3d(0, 1, 0));
            bow2.AppendVertex(new Vector3d(-1, 0, 0));
            bow2.AppendVertex(new Vector3d(0, -1, 0));
            bow2.AppendTriangle(0, 1, 2);
            bow2.AppendTriangle(0, 3, 4);
            Assert.True(bow2.IsBowtieVertex(0));

            // 2. 3-wing bowtie: three triangles sharing vertex 0.
            var bow3 = new DMesh3(bow2);
            int v5 = bow3.AppendVertex(new Vector3d(1, -1, 0));
            int v6 = bow3.AppendVertex(new Vector3d(2, -0.5, 0));
            bow3.AppendTriangle(0, v5, v6);
            Assert.True(bow3.IsBowtieVertex(0));

            // 3. Two-bowtie mesh: two disjoint triangle strips pinched at vertices 0 and 1 without sharing an edge.
            var twoPinch = new DMesh3();
            twoPinch.AppendVertex(new Vector3d(0, 0, 0));   // 0 (bowtie)
            twoPinch.AppendVertex(new Vector3d(2, 0, 0));   // 1 (bowtie)
            twoPinch.AppendVertex(new Vector3d(1, 1, 0));   // 2
            twoPinch.AppendVertex(new Vector3d(1, 2, 0));   // 3
            twoPinch.AppendVertex(new Vector3d(1, -1, 0));  // 4
            twoPinch.AppendVertex(new Vector3d(1, -2, 0));  // 5
            twoPinch.AppendTriangle(0, 2, 3);
            twoPinch.AppendTriangle(2, 1, 3);
            twoPinch.AppendTriangle(0, 5, 4);
            twoPinch.AppendTriangle(4, 5, 1);
            Assert.True(twoPinch.IsBowtieVertex(0));
            Assert.True(twoPinch.IsBowtieVertex(1));

            foreach (var (m, expectedLoops) in new[] { (bow2, 2), (bow3, 3), (twoPinch, 2) }) {
                foreach (bool filtered in new[] { false, true }) {
                    var bdry = filtered
                        ? new MeshBoundaryLoops(m, false) { EdgeFilterF = _ => true }
                        : new MeshBoundaryLoops(m, false);
                    Assert.True(bdry.Compute());
                    Assert.Equal(expectedLoops, bdry.Count);
                    Assert.All(bdry.Loops, l => Assert.Contains(l.Vertices, v => m.IsBowtieVertex(v)));
                    if (filtered)
                        Assert.True(bdry.Loops.Any(l => l.BowtieVertices != null && l.BowtieVertices.Length > 0));
                    foreach (EdgeLoop loop in bdry.Loops) {
                        Assert.Equal(ValidationStatus.Ok, MeshValidation.IsBoundaryLoop(m, loop));
                        Assert.Equal(ValidationStatus.Ok, MeshValidation.IsEdgeLoop(m, loop));
                        Assert.Equal(ValidationStatus.Ok, new SimpleHoleFiller(m, loop).Validate());
                        Assert.Equal(ValidationStatus.Ok, new MeshExtrudeLoop(m, loop).Validate());
                        Assert.Equal(ValidationStatus.Ok, new MeshLoopClosure(m, loop).Validate());
                        Assert.Equal(ValidationStatus.Ok, new MeshLoopSmooth(m, loop).Validate());
                    }
                }
            }
        }
    }
}
