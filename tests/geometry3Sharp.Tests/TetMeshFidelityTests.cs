using System;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class TetMeshFidelityTests
    {
        static DMesh3 Box(Vector3d half) =>
            new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, half) }.Generate().MakeDMesh();

        // the tets of a box itself (5 tets), so every number is known
        static TetMesh3 BoxTets(double x, double y, double z)
        {
            var t = new TetMesh3();
            for (int i = 0; i < 8; ++i)
                t.Vertices.Add(new Vector3d((i & 1) != 0 ? x : -x, (i & 2) != 0 ? y : -y, (i & 4) != 0 ? z : -z));
            foreach (var q in new[] { new[] { 0, 1, 2, 4 }, new[] { 3, 2, 1, 7 }, new[] { 5, 4, 7, 1 }, new[] { 6, 7, 4, 2 }, new[] { 1, 2, 4, 7 } })
                t.Tets.Add(new Index4i(q[0], q[1], q[2], q[3]));
            // the boundary: the facets of one tet only, outward
            var faces = new System.Collections.Generic.Dictionary<(int, int, int), (Index3i Face, int Uses)>();
            foreach (Index4i c in t.Tets) {
                foreach (Index3i f in new[] { new Index3i(c.b, c.c, c.d), new Index3i(c.a, c.d, c.c), new Index3i(c.a, c.b, c.d), new Index3i(c.a, c.c, c.b) }) {
                    int[] k = { f.a, f.b, f.c };
                    Array.Sort(k);
                    var key = (k[0], k[1], k[2]);
                    faces[key] = (f, faces.TryGetValue(key, out var seen) ? seen.Uses + 1 : 1);
                }
            }
            foreach (var face in faces.Values)
                if (face.Uses == 1)
                    t.BoundaryTriangles.Add(face.Face);
            return t;
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void BoxGrownInZ_GivesTheKnownDriftAndDistances(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            TetMesh3 tets = BoxTets(4, 2, 1.25);
            Assert.Null(TetMeshQuality.NotValidReason(tets));
            for (int i = 0; i < tets.Vertices.Count; ++i)
                tets.Vertices[i] = s.Apply(tets.Vertices[i]);
            TetMeshFidelity f = TetMeshFidelity.Measure(tets, Invariance.Transformed(Box(new Vector3d(4, 2, 1)), s));
            double tol = s.IsExact ? 0 : s.DistanceResolution(5);
            Assert.InRange(f.VolumeDrift, 0.25 - tol, 0.25 + tol);
            Assert.InRange(f.MaxBoundaryVertexToInput / s.Scale, 0.25 - tol, 0.25 + tol);
            // the input's corners lie on the side faces of the grown box
            Assert.InRange(f.MaxInputVertexToBoundary / s.Scale, -tol, tol);
        }

        [Fact]
        public void SmallerBox_HasNegativeDrift()
        {
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(4, 2, 0.5), Box(new Vector3d(4, 2, 1)));
            Assert.Equal(-0.5, f.VolumeDrift);
            Assert.Equal(0.0, f.MaxBoundaryVertexToInput);
            Assert.Equal(0.5, f.MaxInputVertexToBoundary);
        }

        [Fact]
        public void OpenOrMisorientedInput_HasNoDrift()
        {
            DMesh3 open = Box(new Vector3d(4, 2, 1));
            open.RemoveTriangle(0);
            Assert.True(double.IsNaN(TetMeshFidelity.Measure(BoxTets(4, 2, 1), open).VolumeDrift));
            DMesh3 flipped = Box(new Vector3d(4, 2, 1));
            flipped.ReverseTriOrientation(0);
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(4, 2, 1), flipped);
            Assert.True(double.IsNaN(f.VolumeDrift));
            Assert.Equal(0.0, f.MaxBoundaryVertexToInput);
        }

        [Fact]
        public void EmptyInput_MeasuresNothing()
        {
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(1, 1, 1), new DMesh3());
            Assert.True(double.IsNaN(f.VolumeDrift) && double.IsNaN(f.MaxBoundaryVertexToInput) && double.IsNaN(f.MaxInputVertexToBoundary));
        }

        // #2964: Success, and 41 % more volume than the input, which the offset makes smaller
        [Theory]
        [InlineData(600, 0.41, 14.14)]
        [InlineData(2400, 0.10, 5.30)]
        public void ThinSlab_ReportsItsDrift(double relativeOffset, double drift, double distance)
        {
            DMesh3 slab = Box(new Vector3d(3000, 3000, 35));
            var op = new MeshTetrahedralization(slab) { RelativeOffset = relativeOffset };
            Assert.True(op.Compute(), op.Error);
            TetMeshFidelity f = TetMeshFidelity.Measure(op.Result, slab);
            Assert.InRange(f.VolumeDrift, drift - 0.02, drift + 0.02);
            Assert.InRange(f.MaxBoundaryVertexToInput, 0.9 * distance, 1.1 * distance);
        }

        // every run reports it, and a run without a result does not keep the one before
        [Fact]
        public void Compute_ReportsFidelity_OfEveryRun()
        {
            DMesh3 box = Box(new Vector3d(4, 2, 1));
            var op = new MeshTetrahedralization(box) { RelativeAlpha = 10, CreaseAngleDegrees = 30 };
            Assert.Null(op.Fidelity);
            Assert.True(op.Compute(), op.Error);
            TetMeshFidelity f = TetMeshFidelity.Measure(op.Result, box);
            Assert.Equal(f.VolumeDrift, op.Fidelity.VolumeDrift);
            Assert.Equal(f.MaxBoundaryVertexToInput, op.Fidelity.MaxBoundaryVertexToInput);
            Assert.Equal(f.MaxInputVertexToBoundary, op.Fidelity.MaxInputVertexToBoundary);
            op.CancelF = () => true;
            Assert.False(op.Compute());
            Assert.Null(op.Fidelity);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Compute_FidelityScalesWithTheInput(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            if (!s.IsExact)
                return;     // (another frame gives another tet mesh, so other numbers)
            DMesh3 box = Box(new Vector3d(4, 2, 1));
            var a = new MeshTetrahedralization(box) { RelativeAlpha = 10 };
            var b = new MeshTetrahedralization(Invariance.Transformed(box, s)) { RelativeAlpha = 10 };
            Assert.True(a.Compute(), a.Error);
            Assert.True(b.Compute(), b.Error);
            Assert.Equal(a.Fidelity.VolumeDrift, b.Fidelity.VolumeDrift);
            Assert.Equal(a.Fidelity.MaxBoundaryVertexToInput, b.Fidelity.MaxBoundaryVertexToInput / s.Scale);
            Assert.Equal(a.Fidelity.MaxInputVertexToBoundary, b.Fidelity.MaxInputVertexToBoundary / s.Scale);
        }

        // an inside-out input has the same solid, and a vertex in no triangle is no part of it
        [Fact]
        public void InsideOutInputAndUnusedVertex_ChangeNothing()
        {
            DMesh3 box = Box(new Vector3d(4, 2, 1));
            box.ReverseOrientation();
            box.AppendVertex(new Vector3d(100, 100, 100));
            TetMeshFidelity f = TetMeshFidelity.Measure(BoxTets(4, 2, 0.5), box);
            Assert.Equal(-0.5, f.VolumeDrift);
            Assert.Equal(0.5, f.MaxInputVertexToBoundary);
        }
    }
}
