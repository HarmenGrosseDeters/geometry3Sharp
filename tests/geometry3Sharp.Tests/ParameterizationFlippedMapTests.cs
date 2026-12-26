using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// LSCM, ARAP, BFF and cone flattening must not report Success for a map with flipped UV triangles (finding P1 in
    /// docs/internal/ISSUE_CASE_FINDINGS.md; issue https://github.com/GeometryCollective/boundary-first-flattening/issues/97).
    /// Through the public API without the new status, so it also runs against libraries without it.
    /// </summary>
    public class ParameterizationFlippedMapTests
    {
        static DMesh3 OpenCylinder(int sides, int rings)
        {
            var m = new DMesh3();
            for (int j = 0; j <= rings; ++j)
                for (int i = 0; i < sides; ++i) {
                    double a = 2 * Math.PI * i / sides;
                    m.AppendVertex(new Vector3d(Math.Cos(a), Math.Sin(a), 0.6 * j));
                }
            for (int j = 0; j < rings; ++j)
                for (int i = 0; i < sides; ++i) {
                    int a = j * sides + i, b = j * sides + (i + 1) % sides, c = a + sides, d = b + sides;
                    m.AppendTriangle(a, b, d); m.AppendTriangle(a, d, c);
                }
            return m;
        }

        // UV triangles whose signed area is not positive (the surface triangles all have area)
        static int NotPositive(DMesh3 m, Vector2d[] uv)
        {
            int n = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                Vector2d a = uv[tri.a], b = uv[tri.b], c = uv[tri.c];
                if ((b - a).x * (c - a).y - (b - a).y * (c - a).x <= 0) n++;
            }
            return n;
        }

        [Fact]
        public void LowPolyCylinder_LscmAndArapWithFlippedMap_NotSuccess()
        {
            // an open cylinder of 8 sides and 3 rings (an annulus without a seam): LSCM collapses the unpinned ring and
            // ARAP keeps flipped triangles; neither may say Success, and a map they keep shows the flips
            DMesh3 m = OpenCylinder(8, 3);
            foreach (var (name, r) in new[] { ("lscm", new LSCMParameterization(m).Compute()), ("arap", new ARAPParameterization(m).Compute()) }) {
                Assert.True(r.Status != ParameterizationStatus.Success, $"{name}: Success with a flipped map");
                Assert.False(r.Succeeded, name);
                if (r.UV != null)
                    Assert.True(NotPositive(m, r.UV) > 0, $"{name}: the kept map has no flipped triangle");
            }
        }

        // a closed, lumpy sphere of 588 triangles: radius 1 to 9, angles from about 9 to 136 degrees, none degenerate
        static DMesh3 LumpySphere()
        {
            DMesh3 s = new Sphere3Generator_NormalizedCube() { EdgeVertices = 8, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in s.VertexIndices().ToList()) {
                Vector3d p = s.GetVertex(v);
                double w = Math.Sin(4 * p.x) * Math.Sin(4 * p.y) * Math.Sin(4 * p.z);
                s.SetVertex(v, p * (1 + 8 * w * w));
            }
            return s;
        }

        static DMesh3 LumpyDisc()
        {
            var cut = new MeshDiscCut(LumpySphere());
            Assert.True(cut.Compute());
            return cut.CutMesh;
        }

        static void AssertFlippedAndKept(DMesh3 m, ParameterizationResult r)
        {
            Assert.Equal(ParameterizationStatus.FlippedTriangles, r.Status);
            Assert.False(r.Succeeded);
            Assert.True(NotPositive(m, r.UV) > 0);
            Assert.Equal(NotPositive(m, r.UV), r.Distortion.FlippedTriangles);
            Assert.Contains(r.Distortion.FlippedTriangles + " flipped", r.Error);
        }

        [Theory]
        [InlineData(BoundaryFirstFlattening.ExtensionModes.Conformal)]
        [InlineData(BoundaryFirstFlattening.ExtensionModes.Harmonic)]
        public void Bff_FlippedMap_StatusSaysSoAndKeepsTheMap(BoundaryFirstFlattening.ExtensionModes extension)
        {
            DMesh3 disc = LumpyDisc();
            var bff = new BoundaryFirstFlattening(disc) { Extension = extension };
            ParameterizationResult first = bff.Compute();
            AssertFlippedAndKept(disc, first);
            ParameterizationResult again = bff.Compute();
            Assert.Equal(first.Status, again.Status);
            Assert.Equal(first.UV, again.UV);
            Assert.Equal(first.UV, new BoundaryFirstFlattening(disc) { Extension = extension }.Compute().UV);    // repeatable
        }

        [Fact]
        public void Bff_FlippedMap_SameInEveryFrame()
        {
            DMesh3 disc = LumpyDisc();
            ParameterizationResult reference = new BoundaryFirstFlattening(disc).Compute();
            foreach (var s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(disc, s);
                ParameterizationResult r = new BoundaryFirstFlattening(moved).Compute();
                Assert.Equal(ParameterizationStatus.FlippedTriangles, r.Status);
                Assert.Equal(NotPositive(moved, r.UV), r.Distortion.FlippedTriangles);
                if (s.IsExact)
                    Assert.All(disc.VertexIndices(), v => Assert.Equal(s.Scale * reference.UV[v], r.UV[v]));
            }
        }

        [Fact]
        public void ConeFlattening_FlippedMap_StatusSaysSoAndKeepsTheMap()
        {
            var cones = new ConeFlattening(LumpySphere());
            ParameterizationResult first = cones.Compute();
            AssertFlippedAndKept(cones.CutMesh, first);
            ParameterizationResult again = cones.Compute();
            Assert.Equal(first.Status, again.Status);
            Assert.Equal(first.UV, again.UV);
        }

        [Fact]
        public void ConeFlattening_FlippedMap_SameInEveryFrame()
        {
            foreach (var s in Similarity.All()) {
                var cones = new ConeFlattening(Invariance.Transformed(LumpySphere(), s));
                ParameterizationResult r = cones.Compute();
                AssertFlippedAndKept(cones.CutMesh, r);
            }
        }

        [Fact]
        public void Atlas_FoldedConeMap_IsStillJudgedByTheOverlapTest()
        {
            var atlas = new UVAtlasGenerator(LumpySphere()) { Method = UVAtlasGenerator.Methods.Cones };
            Assert.True(atlas.Compute(), atlas.Error);
            Assert.True(atlas.ConeAttempts[0].Cones > 0, "the folded cone map was taken for a failed solve");
            Assert.False(atlas.ConeAttempts[0].Injective);
        }

        [Fact]
        public void Atlas_FoldedBffMap_DoesNotSwitchToLscm()
        {
            // a bumpy 4 x 4 height field: BFF folds one triangle, LSCM would be injective. The atlas goes on from the
            // folded BFF map (its flip-free fallback), as it did when BFF reported Success
            const int g = 4;
            var m = new DMesh3();
            for (int j = 0; j <= g; ++j)
                for (int i = 0; i <= g; ++i) {
                    double x = (double)i / g, y = (double)j / g;
                    m.AppendVertex(new Vector3d(x, y, Math.Sin(6 * x) * Math.Sin(6 * y)));
                }
            for (int j = 0; j < g; ++j)
                for (int i = 0; i < g; ++i) {
                    int a = j * (g + 1) + i;
                    m.AppendTriangle(a, a + 1, a + g + 2); m.AppendTriangle(a, a + g + 2, a + g + 1);
                }
            Assert.Equal(ParameterizationStatus.FlippedTriangles, new BoundaryFirstFlattening(m).Compute().Status);
            var atlas = new UVAtlasGenerator(m) { Method = UVAtlasGenerator.Methods.SingleChart };
            atlas.Compute();        // one chart of a bumpy field is over the distortion limits
            Assert.NotEqual(UVAtlasStatus.Failed, atlas.Status);
            Assert.Contains(atlas.Charts[0].Method, new[] { "slim", "tutte" });
        }
    }
}
