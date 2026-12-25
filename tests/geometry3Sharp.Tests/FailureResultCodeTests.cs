using System.IO;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Failure values that a caller can reach and that no test named (#3849): each is returned for its input, and a refused
    /// mesh edit leaves the mesh as it was.
    /// </summary>
    public class FailureResultCodeTests
    {
        static DMesh3 Mesh(int vertices, params Index3i[] triangles)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < vertices; ++i)
                mesh.AppendVertex(new Vector3d(i, i * i, 0));
            foreach (Index3i t in triangles)
                Assert.True(mesh.AppendTriangle(t) >= 0);
            return mesh;
        }

        static DMesh3 Tetrahedron() => Mesh(4, new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(0, 3, 2), new Index3i(1, 2, 3));

        // three triangles in a fan at vertex 0
        static DMesh3 Fan() => Mesh(5, new Index3i(0, 1, 2), new Index3i(0, 2, 3), new Index3i(0, 3, 4));

        static void Refused(DMesh3 mesh, MeshResult expected, System.Func<DMesh3, MeshResult> edit)
        {
            var before = new DMesh3(mesh);
            Assert.Equal(expected, edit(mesh));
            Assert.Equal(before.VertexCount, mesh.VertexCount);
            Assert.Equal(before.EdgeCount, mesh.EdgeCount);
            Assert.Equal(before.TriangleCount, mesh.TriangleCount);
            foreach (int t in before.TriangleIndices())
                Assert.Equal(before.GetTriangle(t), mesh.GetTriangle(t));
            foreach (int v in before.VertexIndices())
                Assert.Equal(before.GetVertex(v), mesh.GetVertex(v));
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void Edit_OfAnElementThatDoesNotExist()
        {
            Refused(Fan(), MeshResult.Failed_NotATriangle, m => m.ReverseTriOrientation(99));
            Refused(Fan(), MeshResult.Failed_NotATriangle, m => m.RemoveTriangle(99));
            Refused(Fan(), MeshResult.Failed_NotAVertex, m => m.RemoveVertex(99));
            Refused(Fan(), MeshResult.Failed_NotAnEdge, m => m.SplitEdge(99, out _));
            Refused(Fan(), MeshResult.Failed_NotAnEdge, m => m.SplitEdge(1, 3, out _));
            Refused(Fan(), MeshResult.Failed_NotAnEdge, m => m.FlipEdge(99, out _));
            Refused(Fan(), MeshResult.Failed_NotAnEdge, m => m.CollapseEdge(1, 3, out _));
        }

        [Fact]
        public void Insert_AtAnIdAlreadyUsed()
        {
            var info = new NewVertexInfo() { v = Vector3d.Zero };
            Refused(Fan(), MeshResult.Failed_VertexAlreadyExists, m => m.InsertVertex(0, ref info));
            Refused(Fan(), MeshResult.Failed_TriangleAlreadyExists, m => m.InsertTriangle(0, new Index3i(1, 2, 4)));
        }

        [Fact]
        public void Edit_ThatWouldBreakTheSurface()
        {
            Refused(Fan(), MeshResult.Failed_IsBoundaryEdge, m => m.FlipEdge(1, 2, out _));
            Refused(Fan(), MeshResult.Failed_WouldCreateNonmanifoldEdge, m => m.InsertTriangle(3, new Index3i(0, 2, 4)));
            // without its middle triangle the fan would touch itself at vertex 0 only
            Refused(Fan(), MeshResult.Failed_WouldCreateBowtie, m => m.RemoveTriangle(1, true, true));
            Refused(Mesh(3, new Index3i(0, 1, 2)), MeshResult.Failed_CollapseTriangle, m => m.CollapseEdge(0, 1, out _));
            Refused(Tetrahedron(), MeshResult.Failed_CollapseTetrahedron, m => m.CollapseEdge(0, 1, out _));
            Refused(Tetrahedron(), MeshResult.Failed_NotABoundaryEdge, m => m.MergeEdges(m.FindEdge(0, 1), m.FindEdge(2, 3), out _));
        }

        [Fact]
        public void BoundaryLoop_WithAnInnerVertexOrEdge()
        {
            // vertex 0 of a tetrahedron is on no boundary
            Assert.Equal(ValidationStatus.NotBoundaryVertex,
                MeshValidation.IsBoundaryLoop(Tetrahedron(), new EdgeLoop(Tetrahedron()) { Vertices = new[] { 0, 1, 2 } }));
            // in the fan all five vertices are on the boundary, but the edge from 0 to 2 is inner
            DMesh3 fan = Fan();
            Assert.Equal(ValidationStatus.NotBoundaryEdge,
                MeshValidation.IsBoundaryLoop(fan, new EdgeLoop(fan) { Vertices = new[] { 0, 2, 3 } }));
        }

        [Fact]
        public void TwoSidedTriangle_IsADuplicate()
        {
            DMesh3 mesh = Mesh(3, new Index3i(0, 1, 2), new Index3i(0, 2, 1));
            Assert.Equal(ValidationStatus.DuplicateTriangles, MeshValidation.HasDuplicateTriangles(mesh));
        }

        [Fact]
        public void ReadFile_WithoutAnExtension()
        {
            var reader = new StandardMeshReader() { MeshBuilder = new DMesh3Builder() };
            Assert.Equal(IOCode.InvalidFilenameError, reader.Read("mesh", ReadOptions.Defaults).code);
        }

        [Fact]
        public void TetMesh_WithoutAnything_IsRefused()
        {
            TetMeshReadResult r = TetMeshReader.Read(new StringReader("MeshVersionFormatted 2\nDimension 3\nVertices\n0\nTetrahedra\n0\nEnd\n"), TetMeshWriter.Format.Medit);
            Assert.Equal(TetMeshReadStatus.EmptyInput, r.Status);
        }

        [Fact]
        public void CylinderFit_WithoutNormals_SaysSo()
        {
            var points = new Vector3d[64];
            for (int i = 0; i < points.Length; ++i)
                points[i] = new Vector3d(System.Math.Cos(i), System.Math.Sin(i), i % 8);
            var fit = new PrimitiveFit3(points) { Primitive = PrimitiveFit3.Primitives.Cylinder, EstimateNormals = false };
            Assert.False(fit.Compute());
            Assert.Equal(PrimitiveFit3.Results.NoNormals, fit.Result);
        }
    }
}
