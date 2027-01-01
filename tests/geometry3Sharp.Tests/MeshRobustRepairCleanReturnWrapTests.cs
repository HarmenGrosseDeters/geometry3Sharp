using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2733: AlphaWrap clean-return guard tests using the new internal AfterAlphaWrapTestHook
    /// (kept in its own file so MeshRobustRepairCleanReturnTests.cs compiles on the base commit for new-tests-on-base).
    /// Covers open boundary ("not closed"), degenerate triangles ("degenerate triangles"), and
    /// closed non-degenerate self-intersections ("self-intersections", killing O5 / M6).
    /// </summary>
    public class MeshRobustRepairCleanReturnWrapTests
    {
        static DMesh3 Sphere(double radius, Vector3d center, int subdivisions = 6)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = subdivisions };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static MeshRobustRepair FastWrapRepair(Action<DMesh3> hook = null)
        {
            DMesh3 s = Sphere(1.0, Vector3d.Zero, 6);
            s.RemoveTriangle(s.TriangleIndices().First(), true, false);
            return new MeshRobustRepair(s) { WrapInput = MeshRobustRepair.InputWraps.None,
                RepairF = m => new DMesh3(m),
                ExactResolve = false,
                SkipSolidifyForTests = true,
                WrapRelativeAlpha = 12,
                WrapRelativeOffset = 120,
                SimplifyAlphaWrap = false,
                NoClusterRepair = true,
                AfterAlphaWrapTestHook = hook
            };
        }

        [Fact]
        public void UncleanAlphaWrap_ReturnsFalse_AndReportsDefect()
        {
            // Control: without injected defect, AlphaWrap succeeds cleanly
            MeshRobustRepair clean = FastWrapRepair();
            Assert.True(clean.Apply(), clean.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, clean.ResultPath);
            Assert.True(clean.UsedAlphaWrap);
            Assert.Equal("", clean.WrapReason);
            Assert.Equal("", clean.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(clean.Mesh, true));
            Assert.True(clean.Mesh.IsClosed());
            Assert.True(clean.Mesh.Vertices().All(v => v.IsFinite));

            // Defect 1: open boundary injected into the wrap before the AlphaWrap clean check
            MeshRobustRepair openWrap = FastWrapRepair(m => m.RemoveTriangle(m.TriangleIndices().First(), true, false));
            Assert.False(openWrap.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, openWrap.ResultPath);
            Assert.True(openWrap.UsedAlphaWrap);
            Assert.Equal("not closed", openWrap.WrapReason);
            Assert.Equal("not closed", openWrap.ResultReason);
            Assert.Equal("not closed", MeshRobustRepair.NotCleanReason(openWrap.Mesh, true));
            Assert.True(openWrap.Mesh.Vertices().All(v => v.IsFinite));

            // Defect 2: degenerate triangle injected into the wrap before the AlphaWrap clean check
            MeshRobustRepair degenWrap = FastWrapRepair(m => {
                int tid = m.TriangleIndices().First();
                Index3i tv = m.GetTriangle(tid);
                m.SetVertex(tv.b, m.GetVertex(tv.a));
            });
            Assert.False(degenWrap.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, degenWrap.ResultPath);
            Assert.True(degenWrap.UsedAlphaWrap);
            Assert.Equal("degenerate triangles", degenWrap.WrapReason);
            Assert.Equal("degenerate triangles", degenWrap.ResultReason);
            Assert.Equal("degenerate triangles", MeshRobustRepair.NotCleanReason(degenWrap.Mesh, true));

            // Defect 3: closed, non-degenerate self-intersection (one vertex pushed through the opposite wall; kills O5 / M6)
            MeshRobustRepair siWrap = FastWrapRepair(m => {
                Vector3d c = m.GetBounds().Center;
                int v0 = m.VertexIndices().First();
                Vector3d p = m.GetVertex(v0);
                m.SetVertex(v0, c - 1.5 * (p - c));
            });
            Assert.False(siWrap.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, siWrap.ResultPath);
            Assert.True(siWrap.UsedAlphaWrap);
            Assert.Equal("self-intersections", siWrap.WrapReason);
            Assert.Equal("self-intersections", siWrap.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(siWrap.Mesh, false));
            Assert.Equal("self-intersections", MeshRobustRepair.NotCleanReason(siWrap.Mesh, true));
            Assert.True(siWrap.Mesh.IsClosed());
            Assert.True(siWrap.Mesh.Vertices().All(v => v.IsFinite));
        }
    }
}
