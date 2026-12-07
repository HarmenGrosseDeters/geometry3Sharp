using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The projection moves of a Remesher with MinTriangleQuality (#2229): a projection takes the largest of the full, half, quarter and eighth step
    /// that the guard accepts. The guard of a projection move was the flip test alone, so a single move could take a triangle of quality 0.9 to 1e-12
    /// (seen on a Thingi10K mesh: quality 0.93 to 1e-14 by one move, which left a "degenerate triangles" result), although the option is documented to
    /// reject projection moves that create sliver triangles. The guard now refuses a move that leaves a triangle below Remesher.ProjectionQualityFloor.
    /// </summary>
    public class RemesherProjectionQualityTests
    {
        // a triangle ABC with a vertex V inside it (a fan of three triangles); A, B, C are pinned, so only V is projected
        static DMesh3 Fan(out int v)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(0, 0, 0)), b = m.AppendVertex(new Vector3d(1, 0, 0)), c = m.AppendVertex(new Vector3d(0.5, 1.6, 0));
            v = m.AppendVertex(new Vector3d(0.5, 0.8, 0));
            m.AppendTriangle(a, b, v); m.AppendTriangle(b, c, v); m.AppendTriangle(c, a, v);
            return m;
        }

        // the surface the vertex is projected onto: a plane parallel to the fan, almost containing its edge AB (at y = h), large enough to hold the vertex
        static DMesh3 Plane(double h)
        {
            var m = new DMesh3();
            int p0 = m.AppendVertex(new Vector3d(-5, h, -5)), p1 = m.AppendVertex(new Vector3d(5, h, -5)), p2 = m.AppendVertex(new Vector3d(5, h, 5)), p3 = m.AppendVertex(new Vector3d(-5, h, 5));
            m.AppendTriangle(p0, p2, p1); m.AppendTriangle(p0, p3, p2);
            return m;
        }

        static double MinQuality(DMesh3 m)
        {
            double q = double.MaxValue;
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                q = Math.Min(q, MeshRefinerBase.TriangleQuality(ref a, ref b, ref c));
            }
            return q;
        }

        // only the projection phase acts: no edge operations, no smoothing
        static Remesher Make(DMesh3 mesh, DMesh3 plane, double minQuality, bool pro = false)
        {
            Remesher r = pro ? new RemesherPro(mesh) : new Remesher(mesh);
            r.EnableFlips = r.EnableCollapses = r.EnableSplits = r.EnableSmoothing = false;
            r.EnableParallelProjection = false;
            r.MinTriangleQuality = minQuality;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(plane));
            r.SetTargetEdgeLength(1.0);
            r.SetExternalConstraints(new MeshConstraints());
            foreach (int v in mesh.VertexIndices())
                if (mesh.GetVertex(v).y == 0 || mesh.GetVertex(v).y == 1.6)
                    r.Constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            return r;
        }

        // Fails on master: the full step puts V at y = 1e-12 (a sliver of quality about 1e-12 at the edge AB, facing the same way), and the flip test accepts it
        [Fact]
        public void ProjectionMove_ThatMakesASliver_IsNotTaken()
        {
            DMesh3 mesh = Fan(out int v);
            Remesher r = Make(mesh, Plane(1e-12), 0.2);
            r.BasicRemeshPass();
            Assert.True(MinQuality(mesh) >= Remesher.ProjectionQualityFloor, "min quality " + MinQuality(mesh));
            // a smaller step towards the plane is taken (the largest of the half, quarter and eighth that keeps the quality)
            Assert.True(mesh.GetVertex(v).y < 0.8 && mesh.GetVertex(v).y > 0.1, "y = " + mesh.GetVertex(v).y);
            Assert.Equal(0, r.InvertingPassesRejected);
        }

        [Fact]
        public void ProjectionMove_ThatMakesASliver_RemesherPro()
        {
            DMesh3 mesh = Fan(out int v);
            RemesherPro r = (RemesherPro)Make(mesh, Plane(1e-12), 0.2, pro: true);
            r.RemeshIteration();
            Assert.True(MinQuality(mesh) >= Remesher.ProjectionQualityFloor, "min quality " + MinQuality(mesh));
        }

        [Fact]
        public void ProjectionMove_WithoutMinTriangleQuality_IsUnchanged()
        {
            // the default and PreventNormalFlips alone: the flip test only, as before (the sliver is made)
            foreach (bool preventFlips in new[] { false, true }) {
                DMesh3 mesh = Fan(out int v);
                Remesher r = Make(mesh, Plane(1e-12), 0);
                r.PreventNormalFlips = preventFlips;
                r.BasicRemeshPass();
                Assert.True(mesh.GetVertex(v).y < 1e-11, "y = " + mesh.GetVertex(v).y);
            }
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameResultUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 mesh0 = Fan(out int v0);
            Make(mesh0, Plane(1e-12), 0.2).BasicRemeshPass();
            // the same fan and plane, transformed (the plane's offset 1e-12 scales with it; the pinned vertices are found by their ids)
            DMesh3 mesh1 = Invariance.Transformed(Fan(out int v1), s);
            DMesh3 plane1 = Invariance.Transformed(Plane(1e-12), s);
            Remesher r = new Remesher(mesh1);
            r.EnableFlips = r.EnableCollapses = r.EnableSplits = r.EnableSmoothing = false;
            r.EnableParallelProjection = false;
            r.MinTriangleQuality = 0.2;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(plane1));
            r.SetTargetEdgeLength(s.ApplyLength(1.0));
            r.SetExternalConstraints(new MeshConstraints());
            for (int k = 0; k < 3; ++k) r.Constraints.SetOrUpdateVertexConstraint(k, VertexConstraint.Pinned);
            r.BasicRemeshPass();
            DMesh3 back = Invariance.MappedBack(mesh1, s);
            Assert.True(MinQuality(back) >= Remesher.ProjectionQualityFloor, s.Name + ": " + MinQuality(back));
            if (s.IsExact)
                Assert.Equal("", Invariance.Difference(mesh0, back));
        }

        [Fact]
        public void Reuse_PassesRepeatedOnOneInstance_KeepTheQuality()
        {
            DMesh3 mesh = Fan(out int v);
            Remesher r = Make(mesh, Plane(1e-12), 0.2);
            for (int k = 0; k < 6; ++k) {
                r.BasicRemeshPass();
                Assert.True(MinQuality(mesh) >= Remesher.ProjectionQualityFloor, "pass " + k + ": " + MinQuality(mesh));
            }
            Assert.True(mesh.GetVertex(v).y < 0.4);     // (it creeps towards the plane, a step at a time, as long as the quality stays above the floor)
        }

        [Fact]
        public void ParallelEqualsSerial_RepeatedRuns()
        {
            foreach (bool pro in new[] { false, true }) {
                DMesh3 serial = Fan(out int v);
                Remesher rs = Make(serial, Plane(1e-12), 0.2, pro);
                rs.BasicRemeshPass();
                for (int k = 0; k < 2; ++k) {
                    DMesh3 par = Fan(out int _);
                    Remesher rp = Make(par, Plane(1e-12), 0.2, pro);
                    rp.EnableParallelProjection = true;
                    rp.BasicRemeshPass();
                    Assert.Equal("", Invariance.Difference(serial, par));
                }
            }
        }

        [Fact]
        public void ProjectionMove_BetweenTheFloorAndMinTriangleQuality_IsTaken()
        {
            // the plane at y = 0.05: the full step leaves the triangle at AB at quality about 0.12, below MinTriangleQuality 0.2 but above the sliver floor: taken
            // (a projection has to follow the surface; twin boxes got a worse remesh when the floor was MinTriangleQuality itself, #2303)
            DMesh3 mesh = Fan(out int v);
            Remesher r = Make(mesh, Plane(0.05), 0.2);
            r.BasicRemeshPass();
            Assert.Equal(0.05, mesh.GetVertex(v).y, 12);
            Assert.InRange(MinQuality(mesh), Remesher.ProjectionQualityFloor, 0.2);
        }

        [Fact]
        public void ProjectionMove_ThatKeepsTheQuality_IsTakenInFull()
        {
            // the plane at y = 0.4: the full step goes to y = 0.4, the triangle at AB stays at quality well above 0.2
            DMesh3 mesh = Fan(out int v);
            Remesher r = Make(mesh, Plane(0.4), 0.2);
            r.BasicRemeshPass();
            Assert.Equal(0.4, mesh.GetVertex(v).y, 12);
            Assert.True(MinQuality(mesh) >= 0.2);
        }
    }
}
