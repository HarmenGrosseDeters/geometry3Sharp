using System;
using System.Collections.Generic;
using System.IO;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> promises of the guides that the code broke (#3930) </summary>
    public class G5GuidePromiseTests
    {
        static DMesh3 Box() => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();

        [Fact]
        public void StandardMeshWriter_NullArguments_ReturnAnError()
        {
            string path = Path.Combine(Path.GetTempPath(), "g3_null_" + Guid.NewGuid().ToString("N") + ".obj");
            var options = WriteOptions.Defaults;
            Assert.Equal(IOCode.WriterError, StandardMeshWriter.WriteMesh(path, null, options).code);
            Assert.Equal(IOCode.WriterError, StandardMeshWriter.WriteFile(path, null, options).code);
            Assert.Equal(IOCode.WriterError, StandardMeshWriter.WriteMeshes(path, null, options).code);
            Assert.Equal(IOCode.WriterError, StandardMeshWriter.WriteMeshes(path, new List<DMesh3> { Box(), null }, options).code);
            Assert.Equal(IOCode.InvalidFilenameError, StandardMeshWriter.WriteMesh(null, Box(), options).code);
            Assert.False(File.Exists(path));
        }

        class Ball : ImplicitFunction3d
        {
            public double Value(ref Vector3d p) => p.Distance(new Vector3d(0.5, 0.5, 0.5)) - 0.3;
        }

        [Fact]
        public void DualContouring_WithoutImplicit_SaysWhatItNeeds()
        {
            var bounds = new AxisAlignedBox3d(Vector3d.Zero, Vector3d.One);
            var dense = new DualContouring { Bounds = bounds, CellSize = 0.25, InsideIsLess = true };
            Assert.Contains("Implicit", Assert.Throws<ArgumentException>(dense.Generate).Message);
            var ball = new Ball();
            var sparse = new DualContouring {
                Bounds = bounds, CellSize = 0.25, InsideIsLess = true,
                NodeValueF = n => { var p = new Vector3d(n.x, n.y, n.z) * 0.25; return ball.Value(ref p); },
                CandidateCells = new List<Vector3i> { new Vector3i(0, 1, 1), new Vector3i(1, 1, 1) }
            };
            Assert.Contains("Implicit", Assert.Throws<ArgumentException>(sparse.Generate).Message);
            sparse.HermiteF = (Vector3d a, Vector3d b, Vector3d crossing, out Vector3d point, out Vector3d normal) => {
                point = normal = Vector3d.Zero;
                return false;
            };
            Assert.Contains("Implicit", Assert.Throws<ArgumentException>(sparse.Generate).Message);
            sparse.HermiteF = (Vector3d a, Vector3d b, Vector3d crossing, out Vector3d point, out Vector3d normal) => {
                point = crossing;
                normal = (crossing - new Vector3d(0.5, 0.5, 0.5)).Normalized;
                return true;
            };
            sparse.Generate();
            Assert.True(sparse.Mesh.TriangleCount > 0);
            sparse.HermiteF = null;
            sparse.Implicit = ball;
            sparse.Generate();
            Assert.True(sparse.Mesh.TriangleCount > 0);
        }
    }
}
