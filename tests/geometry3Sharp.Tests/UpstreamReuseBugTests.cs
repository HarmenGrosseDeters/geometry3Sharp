using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R57 (reuse bugs in MeshAssembly.Decompose, SimpleHoleFiller.Fill, and MeshIterativeSmooth.Smooth).
    /// </summary>
    public class UpstreamReuseBugTests
    {
        static DMesh3 Grid(int n) =>
            new GriddedRectGenerator { Width = n - 1, Height = n - 1, EdgeVertices = n }.Generate().MakeDMesh();

        static DMesh3 ClosedSphere() =>
            new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 4 }.Generate().MakeDMesh();

        [Fact]
        public void MeshAssembly_DecomposeTwiceAndAcrossSourceChanges_ResetsOpenAndClosedLists()
        {
            // Calling Decompose() twice on an open mesh must keep OpenMeshes.Count == 1 (kills not resetting OpenMeshes).
            DMesh3 open = Grid(3);
            var asm = new MeshAssembly(open);
            asm.Decompose();
            Assert.Single(asm.OpenMeshes);
            Assert.Empty(asm.ClosedSolids);

            asm.Decompose();
            Assert.Single(asm.OpenMeshes);
            Assert.Empty(asm.ClosedSolids);
            Assert.True(asm.OpenMeshes[0].CheckValidity(false, FailMode.ReturnOnly));

            // Switching from a closed solid to an open mesh must clear ClosedSolids (kills not resetting ClosedSolids).
            var asmSwitch = new MeshAssembly(ClosedSphere());
            asmSwitch.Decompose();
            Assert.Single(asmSwitch.ClosedSolids);
            Assert.Empty(asmSwitch.OpenMeshes);

            asmSwitch.SourceMesh = open;
            asmSwitch.Decompose();
            Assert.Empty(asmSwitch.ClosedSolids);
            Assert.Single(asmSwitch.OpenMeshes);
        }

        [Fact]
        public void SimpleHoleFiller_FailedSecondFill_ClearsNewTrianglesAndNewVertex()
        {
            // 3-vertex hole: first Fill() succeeds, second Fill() fails on duplicate triangle -> NewTriangles must be null.
            DMesh3 m3 = Grid(3);
            int interiorTri = m3.TriangleIndices().First(t => m3.GetTriNeighbourTris(t).array.All(n => n >= 0));
            m3.RemoveTriangle(interiorTri, false);
            EdgeLoop triHole = new MeshBoundaryLoops(m3).OrderBy(l => l.VertexCount).First();
            Assert.Equal(3, triHole.VertexCount);

            var fill3 = new SimpleHoleFiller(m3, triHole);
            Assert.True(fill3.Fill());
            Assert.NotNull(fill3.NewTriangles);
            Assert.Single(fill3.NewTriangles);
            Assert.Equal(DMesh3.InvalidID, fill3.NewVertex);

            Assert.False(fill3.Fill());
            Assert.Null(fill3.NewTriangles);
            Assert.Equal(DMesh3.InvalidID, fill3.NewVertex);

            // 4-vertex hole: first Fill() creates a NewVertex + 4 triangles; reusing with a <3 vertex loop fails
            // and must reset BOTH NewVertex and NewTriangles (kills not resetting NewVertex).
            DMesh3 m4 = Grid(4);
            int interiorV = m4.VertexIndices().First(v => !m4.IsBoundaryVertex(v));
            m4.RemoveVertex(interiorV, true, false);
            EdgeLoop quadHole = new MeshBoundaryLoops(m4).OrderBy(l => l.VertexCount).First();
            Assert.True(quadHole.VertexCount >= 4);

            var fill4 = new SimpleHoleFiller(m4, quadHole);
            Assert.True(fill4.Fill());
            Assert.NotEqual(DMesh3.InvalidID, fill4.NewVertex);
            Assert.NotNull(fill4.NewTriangles);
            Assert.True(m4.CheckValidity(false, FailMode.ReturnOnly));

            fill4.Loop = new EdgeLoop(m4, new[] { 0, 1 }, new[] { 0, 0 }, false);
            Assert.False(fill4.Fill());
            Assert.Equal(DMesh3.InvalidID, fill4.NewVertex);
            Assert.Null(fill4.NewTriangles);
        }

        [Fact]
        public void MeshIterativeSmooth_ReuseWithMoreVertices_ResizesBufferAndProducesCleanResult()
        {
            DMesh3 mesh = Grid(4);
            int[] allInterior = mesh.VertexIndices().Where(v => !mesh.IsBoundaryVertex(v)).ToArray();
            Assert.True(allInterior.Length >= 2);
            foreach (int v in allInterior)
                mesh.SetVertex(v, mesh.GetVertex(v) + new Vector3d(0, 0, 1.0));

            var smoother = new MeshIterativeSmooth(mesh, new[] { allInterior[0] }) { Alpha = 0.25, Rounds = 2 };
            Assert.True(smoother.Smooth());

            // Growing Vertices on the same instance used to throw IndexOutOfRangeException.
            smoother.Vertices = allInterior;
            Assert.True(smoother.Smooth());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
            foreach (int v in mesh.VertexIndices())
                Assert.True(mesh.GetVertex(v).IsFinite);

            // Matches a fresh instance run after the first step.
            DMesh3 meshFresh = Grid(4);
            foreach (int v in allInterior)
                meshFresh.SetVertex(v, meshFresh.GetVertex(v) + new Vector3d(0, 0, 1.0));
            Assert.True(new MeshIterativeSmooth(meshFresh, new[] { allInterior[0] }) { Alpha = 0.25, Rounds = 2 }.Smooth());
            Assert.True(new MeshIterativeSmooth(meshFresh, allInterior) { Alpha = 0.25, Rounds = 2 }.Smooth());
            Assert.Equal("", Invariance.Difference(mesh, meshFresh));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_ReuseOperations_BitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 baseGrid = Grid(4);

            // MeshAssembly double Decompose
            DMesh3 movedGrid = Invariance.Transformed(baseGrid, s);
            var asm = new MeshAssembly(movedGrid);
            asm.Decompose();
            asm.Decompose();
            Assert.Single(asm.OpenMeshes);
            Assert.Empty(asm.ClosedSolids);
            Assert.True(asm.OpenMeshes[0].CheckValidity(false, FailMode.ReturnOnly));

            // MeshIterativeSmooth grown Vertices reuse
            int[] interior = baseGrid.VertexIndices().Where(v => !baseGrid.IsBoundaryVertex(v)).ToArray();
            foreach (int v in interior)
                baseGrid.SetVertex(v, baseGrid.GetVertex(v) + new Vector3d(0, 0, 0.5));
            DMesh3 refSmooth = new DMesh3(baseGrid);
            var refS = new MeshIterativeSmooth(refSmooth, new[] { interior[0] }) { Alpha = 0.25, Rounds = 2 };
            Assert.True(refS.Smooth());
            refS.Vertices = interior;
            Assert.True(refS.Smooth());

            DMesh3 movedSmooth = Invariance.Transformed(baseGrid, s);
            var movS = new MeshIterativeSmooth(movedSmooth, new[] { interior[0] }) { Alpha = 0.25, Rounds = 2 };
            Assert.True(movS.Smooth());
            movS.Vertices = interior;
            Assert.True(movS.Smooth());
            Assert.True(movedSmooth.CheckValidity(false, FailMode.ReturnOnly));

            if (s.IsExact) {
                DMesh3 back = Invariance.MappedBack(movedSmooth, s);
                Assert.Equal("", Invariance.Difference(refSmooth, back));
            }

            // SimpleHoleFiller fill + failed second fill
            DMesh3 refHoleMesh = Grid(3);
            int intTri = refHoleMesh.TriangleIndices().First(t => refHoleMesh.GetTriNeighbourTris(t).array.All(n => n >= 0));
            refHoleMesh.RemoveTriangle(intTri, false);
            DMesh3 movHoleMesh = Invariance.Transformed(refHoleMesh, s);

            EdgeLoop refLoop = new MeshBoundaryLoops(refHoleMesh).OrderBy(l => l.VertexCount).First();
            var refFill = new SimpleHoleFiller(refHoleMesh, refLoop);
            Assert.True(refFill.Fill());
            Assert.False(refFill.Fill());
            Assert.Null(refFill.NewTriangles);

            EdgeLoop movLoop = new MeshBoundaryLoops(movHoleMesh).OrderBy(l => l.VertexCount).First();
            var movFill = new SimpleHoleFiller(movHoleMesh, movLoop);
            Assert.True(movFill.Fill());
            Assert.False(movFill.Fill());
            Assert.Null(movFill.NewTriangles);
            Assert.True(movHoleMesh.CheckValidity(false, FailMode.ReturnOnly));
            if (s.IsExact) {
                DMesh3 backHole = Invariance.MappedBack(movHoleMesh, s);
                Assert.Equal("", Invariance.Difference(refHoleMesh, backHole));
            }
        }
    }
}
