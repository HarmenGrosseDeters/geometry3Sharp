using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Remesher.MaxDeviation asks the flat regions of the reference first (#3755, FlatRegions; its own tests are in ReducerFlatRegionsTests).
    /// The meshes stay the same bit for bit
    /// </summary>
    public class RemesherFlatRegionsTests
    {
        // a box of cells x cells x cells, or a plate of which the right half has waves
        static DMesh3 Input(string shape, int cells)
        {
            if (shape == "waves") {
                var m = new DMesh3();
                for (int j = 0; j <= cells; ++j)
                    for (int i = 0; i <= cells; ++i) m.AppendVertex(new Vector3d(i, j, i < cells / 2 ? 0 : 0.2 * Math.Sin(0.9 * i) * Math.Cos(0.7 * j)));
                for (int j = 0; j < cells; ++j)
                    for (int i = 0; i < cells; ++i) {
                        int a = (cells + 1) * j + i, b = a + cells + 1;
                        m.AppendTriangle(a, a + 1, b + 1);
                        m.AppendTriangle(a, b + 1, b);
                    }
                return m;
            }
            var g = new GridBox3Generator() { EdgeVertices = cells + 1, Box = new Box3d(Vector3d.Zero, 0.5 * cells * Vector3d.One) };
            g.Generate();
            DMesh3 box = g.MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            if (shape == "turned") MeshTransforms.Rotate(box, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
            return new DMesh3(box, true);
        }

        // (no creases held: smoothing rounds the edges of a box, so the check also refuses)
        static Remesher Remeshed(DMesh3 input, double edge, double eps, bool flat, Action<Remesher> more = null)
        {
            var r = new Remesher(new DMesh3(input)) { MaxDeviation = eps, PreventNormalFlips = true, SmoothSpeedT = 0.5, DeviationFlatRegions = flat };
            r.SetTargetEdgeLength(edge);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(input)));
            MeshConstraintUtil.PreserveBoundaryLoops(r);
            more?.Invoke(r);
            for (int pass = 0; pass < 4; ++pass)
                r.BasicRemeshPass();
            return r;
        }

        static void AssertSame(DMesh3 a, DMesh3 b, double scale = 1)
        {
            Assert.True(a.VertexIndices().SequenceEqual(b.VertexIndices()) && a.TriangleIndices().SequenceEqual(b.TriangleIndices()));
            foreach (int v in a.VertexIndices()) Assert.Equal(scale * a.GetVertex(v), b.GetVertex(v));
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
        }

        [Theory]
        [InlineData("box", 12, 3, false, false)]
        [InlineData("turned", 12, 5, true, true)]
        [InlineData("turned", 10, 1, false, false)]
        [InlineData("waves", 24, 3, false, true)]
        [InlineData("waves", 24, 2, true, true)]
        public void SameMeshWithAndWithout(string shape, int cells, double edge, bool intersections, bool refuses)
        {
            DMesh3 input = Input(shape, cells);
            Remesher without = Remeshed(input, edge, 0.05, false, r => r.PreventSelfIntersections = intersections);
            Assert.Equal(0, without.DeviationFlatCertified);
            foreach (bool parallel in new[] { true, false }) {
                Remesher with = Remeshed(input, edge, 0.05, true, r => { r.PreventSelfIntersections = intersections; r.EnableParallelSmooth = r.EnableParallelProjection = parallel; });
                Assert.True(with.DeviationFlatCertified > 500, $"{with.DeviationFlatCertified}");
                Assert.Equal(without.DeviationRejected, with.DeviationRejected);
                AssertSame(without.Mesh, with.Mesh);
            }
            Assert.Equal(refuses, without.DeviationRejected > 0);
        }

        /// <summary> a changed MaxDeviation and a new reference on one instance: the regions follow </summary>
        [Fact]
        public void ChangedToleranceAndReference()
        {
            DMesh3 input = Input("waves", 24), box = Input("box", 12);
            Remesher Run(bool flat)
            {
                Remesher r = Remeshed(input, 2, 0.3, flat);
                r.MaxDeviation = 0.02;
                r.BasicRemeshPass();
                r.MaxDeviation = 3;
                DMesh3 moved = new DMesh3(input);
                foreach (int v in moved.VertexIndices().ToList()) moved.SetVertex(v, moved.GetVertex(v) + new Vector3d(0, 0, 2.5));
                r.SetDeviationReference(moved);
                r.BasicRemeshPass();
                if (flat) Assert.True(r.DeviationFlatCertified > 100);
                return r;
            }
            Remesher a = Run(false), b = Run(true);
            Assert.Equal(a.DeviationRejected, b.DeviationRejected);
            AssertSame(a.Mesh, b.Mesh);
        }

        /// <summary>
        /// a tolerance at which the subdivision gives up on many large triangles that are within it (the regions alone accept them, and the
        /// result was another mesh): the same moves are refused with and without the regions
        /// </summary>
        [Theory]
        [InlineData("turned", 12, 5, 0.002)]
        [InlineData("box", 14, 6, 0.001)]
        public void SameWhereTheSubdivisionGivesUp(string shape, int cells, double edge, double eps)
        {
            DMesh3 input = Input(shape, cells);
            Remesher without = Remeshed(input, edge, eps, false), with = Remeshed(input, edge, eps, true);
            Assert.True(with.DeviationFlatCertified > 500 && without.DeviationRejected > 0, $"{with.DeviationFlatCertified} {without.DeviationRejected}");
            Assert.Equal(without.DeviationRejected, with.DeviationRejected);
            AssertSame(without.Mesh, with.Mesh);
        }

        /// <summary> the similarity images of a box: the scales 2^k give the same mesh bit for bit, all use the regions and stay closed </summary>
        [Fact]
        public void Similarities()
        {
            DMesh3 input = Input("box", 10), reference = null;
            foreach (Similarity s in Similarity.All()) {
                var m = new DMesh3(input);
                foreach (int v in m.VertexIndices().ToList()) m.SetVertex(v, s.Apply(m.GetVertex(v)));
                Remesher r = Remeshed(m, s.ApplyLength(3), s.ApplyLength(0.05), true);
                Assert.True(r.DeviationFlatCertified > 500 && r.Mesh.IsClosed(), s.Name);
                if (s.Name == Similarity.Identity.Name) reference = r.Mesh;
                else if (s.IsExact) AssertSame(reference, r.Mesh, s.Scale);
            }
        }
    }
}
