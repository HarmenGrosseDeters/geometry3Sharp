using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> a result has vertex normals only if they are real ones, not the (0,1,0) of a new vertex (#4360) </summary>
    public class ResultNormalsTests
    {
        static DMesh3 Box(double x, double y, double z, bool normals = false)
        {
            var m = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x, y, z), Vector3d.One) }.Generate().MakeDMesh();
            if (!normals) m.DiscardVertexNormals();
            return m;
        }

        static DMesh3 Union()
        {
            var op = new ExactMeshBoolean(Box(0, 0, 0), Box(1, 0.5, 0.5), ExactMeshBoolean.Operations.Union);
            Assert.True(op.Compute());
            return op.Result;
        }

        static void NoPlaceholders(DMesh3 m)
        {
            Assert.True(m.HasVertexNormals);
            foreach (int v in m.VertexIndices()) {
                Vector3d n = m.GetVertexNormal(v);
                Assert.True(n.Dot(MeshNormals.QuickCompute(m, v)) > 0.5, "vertex " + v + " has normal " + n);
            }
        }

        [Fact]
        public void BooleanResultsHaveNoNormals()
        {
            DMesh3 a = Box(0, 0, 0), b = Box(1, 0.5, 0.5);
            Assert.False(Union().HasVertexNormals);
            var pipeline = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union);
            Assert.True(pipeline.Compute());
            Assert.False(pipeline.Result.HasVertexNormals);
            var winding = new MeshWindingNumberBoolean(a, b, MeshWindingNumberBoolean.Operations.Union);
            Assert.True(winding.Compute());
            Assert.False(winding.Result.HasVertexNormals);
        }

        [Fact]
        public void OffsetWrapAndSweepResultsHaveNoNormals()
        {
            var offset = new MeshOffset(Box(0, 0, 0), 0.2);
            Assert.True(offset.Compute());
            Assert.False(offset.Result.HasVertexNormals);
            var wrap = new MeshAlphaWrap(Box(0, 0, 0));
            Assert.True(wrap.Compute());
            Assert.False(wrap.Result.HasVertexNormals);
            var mitered = new MeshMiteredOffset() { Mesh = Box(0, 0, 0), Distance = 0.2 };
            Assert.True(mitered.Compute());
            Assert.False(mitered.Result.HasVertexNormals);
            var sum = new ExactMeshMinkowskiSum(Box(0, 0, 0), Box(0, 0, 0));
            Assert.True(sum.Compute());
            Assert.False(sum.Result.HasVertexNormals);
            var cubes = new MarchingCubes() { Implicit = new ImplicitSphere3d() { Radius = 1 }, Bounds = new AxisAlignedBox3d(-1.5, -1.5, -1.5, 1.5, 1.5, 1.5), CubeSize = 0.25 };
            cubes.Generate();
            Assert.False(cubes.Mesh.HasVertexNormals);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RepairKeepsTheNormalsOfAPassedThroughPart(bool inputHasNormals)
        {
            // one clean box, passed through, beside two overlapping ones that are united
            DMesh3 input = Box(10, 0, 0, inputHasNormals);
            MeshEditor.Append(input, Box(0, 0, 0, inputHasNormals));
            MeshEditor.Append(input, Box(1, 0.5, 0.5, inputHasNormals));
            var repair = new MeshRobustRepair(input);
            Assert.True(repair.Apply());
            Assert.True(repair.PassedThroughTriangles > 0);
            if (inputHasNormals)
                NoPlaceholders(repair.Mesh);
            else
                Assert.False(repair.Mesh.HasVertexNormals);
        }

        [Theory]
        [InlineData(false, false)]
        [InlineData(false, true)]
        [InlineData(true, false)]
        [InlineData(true, true)]
        public void PartsPutTogetherHaveRealNormalsOrNone(bool first, bool second)
        {
            var whole = new DMesh3(false);
            MeshEditor.AppendKeepingNormals(whole, Box(0, 0, 0, first));
            MeshEditor.AppendKeepingNormals(whole, Box(5, 0, 0, second));
            Assert.Equal(16, whole.VertexCount);
            if (first || second)
                NoPlaceholders(whole);
            else
                Assert.False(whole.HasVertexNormals);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ArapDeformerComputesNormalsOfABooleanResult(bool copy)
        {
            DMesh3 mesh = copy ? new DSubmesh3(new DMesh3(Union(), true), Union().TriangleIndices().ToArray()).SubMesh : Union();
            Assert.False(mesh.HasVertexNormals);
            var result = new ArapMeshDeformer(mesh).Compute(Handles(mesh));
            Assert.Equal(ArapMeshDeformer.Status.Success, result.Status);
            NoPlaceholders(result.Mesh);
        }

        [Fact]
        public void BiharmonicDeformerComputesNormalsOfABooleanResult()
        {
            DMesh3 mesh = Union();
            var result = new BiharmonicMeshDeformer(mesh).Compute(Handles(mesh));
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, result.Status);
            NoPlaceholders(result.Mesh);
        }

        [Fact]
        public void DeformerLeavesAMeshWithDiscardedNormalsWithout()
        {
            DMesh3 mesh = Union();
            mesh.DiscardVertexNormals();
            Assert.False(new ArapMeshDeformer(mesh).Compute(Handles(mesh)).Mesh.HasVertexNormals);
        }

        static Dictionary<int, Vector3d> Handles(DMesh3 mesh)
        {
            double min = mesh.GetBounds().Min.x, max = mesh.GetBounds().Max.x;
            return mesh.VertexIndices().Where(v => mesh.GetVertex(v).x == min || mesh.GetVertex(v).x == max)
                .ToDictionary(v => v, v => mesh.GetVertex(v) + new Vector3d(0, 0, mesh.GetVertex(v).x == max ? 0.1 : 0));
        }

        [Fact]
        public void SkinDeformComputesNormalsOfABooleanResult()
        {
            var skin = new MeshSkinWeights(Union(), new[] { new Segment3d(new Vector3d(-1, 0, 0), new Vector3d(2, 0.5, 0.5)) });
            Assert.True(skin.Compute());
            NoPlaceholders(skin.Deform(new[] { Quaterniond.Identity }, new[] { Vector3d.Zero }));
        }

        [Fact]
        public void SurfaceFrameFollowsTheFaceOfABooleanResult()
        {
            DMesh3 mesh = Union();
            foreach (int t in mesh.TriangleIndices()) {
                Frame3f frame = MeshQueries.SurfaceFrame(mesh, t, new Vector3d(0.25, 0.25, 0.5));
                Assert.True(((Vector3d)frame.Z).Dot(mesh.GetTriNormal(t)) > 0.999, "triangle " + t);
            }
        }

        [Fact]
        public void ExtrudingAFaceOfABooleanResultFollowsTheFace()
        {
            DMesh3 mesh = Union();
            int[] side = mesh.TriangleIndices().Where(t => mesh.GetTriNormal(t).x < -0.9).ToArray();
            double min = mesh.GetBounds().Min.x;
            var extrude = new MeshExtrudeFaces(mesh, side) { ExtrudedPositionF = (v, n, vid) => v + 0.5 * (Vector3d)n };
            Assert.True(extrude.Extrude());
            Assert.Equal(min - 0.5, mesh.GetBounds().Min.x, 6);
        }

        [Fact]
        public void AGeneratorWhoseNormalsAreNotWantedClaimsNone()
        {
            var generator = new TrivialBox3Generator() { WantNormals = false };
            Assert.False(generator.Generate().MakeDMesh().HasVertexNormals);
            generator.WantNormals = true;
            Assert.True(generator.Generate().MakeDMesh().HasVertexNormals);
        }

        [Fact]
        public void PlyKeepsTheNormalsOfAMeshBesideOneWithout()
        {
            DMesh3 with = Box(5, 0, 0, true), without = Union();
            var options = WriteOptions.Defaults;
            options.bPerVertexNormals = true;
            var text = new StringWriter();
            var result = new PLYWriter().Write(text, new List<WriteMesh>() { new WriteMesh(without), new WriteMesh(with) }, options);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.Contains("computed", result.message);
            string[] lines = text.ToString().Split('\n');
            Assert.Contains("property float nx", lines);
            int first = Array.IndexOf(lines, "end_header") + 1;
            Vector3d normal(int i) {
                double[] f = lines[first + i].Split(' ').Select(s => double.Parse(s, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
                return new Vector3d(f[3], f[4], f[5]);
            }
            int[] ids = without.VertexIndices().ToArray();
            for (int i = 0; i < ids.Length; ++i)
                Assert.True(normal(i).Distance(MeshNormals.QuickCompute(without, ids[i])) < 1e-5);
            for (int i = 0; i < with.VertexCount; ++i)
                Assert.True(normal(ids.Length + i).Distance(with.GetVertexNormal(i)) < 1e-5);
        }

        [Fact]
        public void ObjOfABooleanResultStoresNoNormals()
        {
            var text = new StringWriter();
            var options = WriteOptions.Defaults;
            options.bPerVertexNormals = true;
            var result = new OBJWriter().Write(text, new List<WriteMesh>() { new WriteMesh(Union()) }, options);
            Assert.Equal(IOCode.Ok, result.code);
            Assert.DoesNotContain("\nvn ", text.ToString());
        }
    }
}
