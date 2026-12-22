using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Vertices that MeshPlaneCut, MeshIsoCurves, MeshMeshCut and MeshBoolean insert: their colors and UVs are those of the
    /// point where they are, not of the middle of the edge or triangle that was split. The attributes of the inputs are
    /// affine functions of the position, so every vertex of a result must still satisfy them.
    /// </summary>
    public class CutAttributeTests
    {
        static Vector3f Color(Vector3d p) => new Vector3f((float)(0.5 + 0.2 * p.x), (float)(0.5 + 0.2 * p.y), (float)(0.5 + 0.2 * p.z));
        static Vector2f Uv(Vector3d p) => new Vector2f((float)(p.x + 2 * p.y), (float)(p.z - p.x));

        /// <summary> the mesh with colors and UVs of its positions, then moved by sim </summary>
        static DMesh3 Attributed(DMesh3 m, Similarity sim)
        {
            m.EnableVertexColors(Vector3f.Zero);
            m.EnableVertexUVs(Vector2f.Zero);
            foreach (int vid in m.VertexIndices().ToArray()) {
                Vector3d p = m.GetVertex(vid);
                m.SetVertexColor(vid, Color(p));
                m.SetVertexUV(vid, Uv(p));
                m.SetVertex(vid, sim.Apply(p));
            }
            return m;
        }

        static void AssertAttributesFit(DMesh3 m, Similarity sim)
        {
            // float attributes, and the rounding of the transformed positions
            double tol = 1e-5 + 8 * sim.Resolution(2);
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = sim.Inverse(m.GetVertex(vid));
                Assert.True(((Vector3f)m.GetVertexColor(vid)).Distance(Color(p)) < tol, "color at " + p + ", " + sim.Name);
                Assert.True(m.GetVertexUV(vid).Distance(Uv(p)) < tol, "uv at " + p + ", " + sim.Name);
            }
        }

        static DMesh3 Sphere(Vector3d center, double radius, int edgeVertices = 6)
        {
            DMesh3 m = DegenerateFamilies.Sphere(edgeVertices);
            foreach (int vid in m.VertexIndices().ToArray())
                m.SetVertex(vid, center + radius * m.GetVertex(vid));
            return m;
        }

        [Fact]
        public void PlaneCut_NewVerticesHaveTheAttributesOfTheirPosition()
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Attributed(Sphere(Vector3d.Zero, 1), sim);
                int before = m.VertexCount;
                Assert.True(new MeshPlaneCut(m, sim.Apply(new Vector3d(0.137, 0, 0)), sim.ApplyDirection(new Vector3d(1, 0.3, 0.1).Normalized)).Cut());
                Assert.True(m.VertexIndices().Any(v => v >= before));
                AssertAttributesFit(m, sim);
            }
        }

        [Fact]
        public void IsoCurves_NewVerticesHaveTheAttributesOfTheirPosition()
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 m = Attributed(Sphere(Vector3d.Zero, 1), sim);
                int before = m.VertexCount;
                var iso = new MeshIsoCurves(m, p => sim.Inverse(p).x - 0.137);
                iso.Compute();
                iso.SplitAtIsoCrossings();
                Assert.True(m.VertexCount > before);
                AssertAttributesFit(m, sim);
            }
        }

        [Fact]
        public void MeshMeshCut_NewVerticesHaveTheAttributesOfTheirPosition()
        {
            foreach (Similarity sim in Similarity.All()) {
                DMesh3 target = Attributed(Sphere(Vector3d.Zero, 1), sim);
                DMesh3 tool = Attributed(Sphere(new Vector3d(0.93, 0.21, 0.13), 0.7), sim);
                int before = target.VertexCount;
                var cut = new MeshMeshCut { Target = target, CutMesh = tool, VertexSnapTol = sim.ApplyLength(1e-5) };       // (an absolute length)
                cut.Compute();
                Assert.True(target.VertexCount > before);
                AssertAttributesFit(target, sim);
            }
        }

        [Theory]
        [InlineData(0.93, 0.21, 0.13, 6)]
        // the cuts leave seam vertices that only one side has, which MeshBoolean adds by splitting a boundary edge of the other
        [InlineData(0.10126645355544353, 0.6424555553321054, 0.028636812711431092, 4)]
        public void MeshBoolean_NewVerticesHaveTheAttributesOfTheirPosition(double x, double y, double z, int toolVertices)
        {
            foreach (Similarity sim in Similarity.All()) {
                var boolean = new MeshBoolean {
                    VertexSnapTol = sim.ApplyLength(1e-5),
                    Target = Attributed(Sphere(Vector3d.Zero, 1), sim),
                    Tool = Attributed(Sphere(new Vector3d(x, y, z), 0.7, toolVertices), sim)
                };
                Assert.True(boolean.Compute());
                AssertAttributesFit(boolean.Result, sim);
            }
        }

        /// <summary> the flat mesh with UVs equal to x, y </summary>
        static DMesh3 FlatWithUv(Vector2d[] corners, params Index3i[] triangles)
        {
            var m = new DMesh3();
            m.EnableVertexUVs(Vector2f.Zero);
            foreach (Vector2d p in corners)
                m.SetVertexUV(m.AppendVertex(new Vector3d(p.x, p.y, 0)), (Vector2f)p);
            foreach (Index3i t in triangles)
                m.AppendTriangle(t);
            return m;
        }

        static void AssertUvIsPosition(DMesh3 m)
        {
            foreach (int vid in m.VertexIndices())
                Assert.True(m.GetVertexUV(vid).Distance((Vector2f)m.GetVertex(vid).xy) < 1e-5f, "at " + m.GetVertex(vid));
        }

        [Fact]
        public void InsertUVPolyCurve_CornersOnEdgesHaveTheAttributesOfTheirPosition()
        {
            DMesh3 m = FlatWithUv(new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 4), new Vector2d(0, 4) },
                new Index3i(0, 1, 2), new Index3i(0, 2, 3));
            var insert = new MeshInsertUVPolyCurve(m, new PolyLine2d(new[] { new Vector2d(1, 0), new Vector2d(4, 3) }));
            Assert.True(insert.Apply());
            Assert.True(m.VertexCount > 4);
            AssertUvIsPosition(m);
        }

        [Fact]
        public void InsertUVPolyCurve_WithItsOwnCoordinates_CornerOnAnEdgeIsOnTheEdge()
        {
            // the curve lives in the UVs of a tilted triangle: the corner on an edge is at that place of the 3D edge too
            var m = new DMesh3();
            m.EnableVertexUVs(Vector2f.Zero);
            foreach (Vector3d p in new[] { new Vector3d(0, 0, 0), new Vector3d(4, 0, 8), new Vector3d(0, 4, 0) })
                m.SetVertexUV(m.AppendVertex(p), new Vector2f((float)p.x, (float)p.y));
            m.AppendTriangle(0, 1, 2);
            var insert = new MeshInsertUVPolyCurve(m, new PolyLine2d(new[] { new Vector2d(1, 0), new Vector2d(1, 3) })) {
                PointF = vid => (Vector2d)m.GetVertexUV(vid),
                SetPointF = (vid, p) => m.SetVertexUV(vid, (Vector2f)p)
            };
            Assert.True(insert.Apply());
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                Assert.True(m.GetVertexUV(vid).Distance((Vector2f)p.xy) < 1e-5f && Math.Abs(p.z - 2 * p.x) < 1e-5, "at " + p);
            }
        }

        [Fact]
        public void RemeshQualityPass_InsertedVertexHasTheAttributesOfItsPosition()
        {
            DMesh3 m = FlatWithUv(new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(1.145, 0.183), new Vector2d(1.868, -2.515) },
                new Index3i(0, 1, 2), new Index3i(1, 0, 3));
            var pass = new RemeshQualityPass(m, new DMesh3(m)) {
                MaxDeviation = 0.5, MaxTriangleGrowth = 10, MaxPasses = 1,
                EnableFlips = false, EnableCollapses = false, EnableRelocation = false
            };
            pass.Compute();
            Assert.True(m.VertexCount > 4);
            AssertUvIsPosition(m);
        }

        [Theory]
        [InlineData(1.0)]
        [InlineData(1e-200)]
        [InlineData(1e200)]
        public void CutParameters_AreScaleFree_AndDegenerateInputGivesTheMiddle(double s)
        {
            Vector3d a = new Vector3d(1, 2, 3) * s, b = new Vector3d(5, 2, 3) * s, c = new Vector3d(1, 6, 3) * s;
            Assert.Equal(0.25, CutParameters.OnEdge(a, b, new Vector3d(2, 2, 3) * s), 12);
            Assert.Equal(0.0, CutParameters.OnEdge(a, b, new Vector3d(-2, 2, 3) * s));
            Assert.Equal(1.0, CutParameters.OnEdge(a, b, new Vector3d(9, 2, 3) * s));
            Assert.Equal(0.5, CutParameters.OnEdge(a, a, b));
            Vector3d w = CutParameters.InTriangle(a, b, c, new Vector3d(2, 4, 3) * s);
            Assert.True(w.EpsilonEqual(new Vector3d(0.25, 0.25, 0.5), 1e-12), w.ToString());
            Assert.Equal(Vector3d.One / 3.0, CutParameters.InTriangle(a, b, b, c));
            Assert.Equal(Vector3d.One / 3.0, CutParameters.InTriangle(a, a, a, c));
            // outside the triangle: clamped to weights that sum to 1
            w = CutParameters.InTriangle(a, b, c, new Vector3d(9, 2, 3) * s);
            Assert.True(w.x >= 0 && w.y >= 0 && w.z >= 0);
            Assert.Equal(1.0, w.x + w.y + w.z, 12);
        }
    }
}
