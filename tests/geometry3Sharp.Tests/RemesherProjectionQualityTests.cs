using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The projection moves of a Remesher with MinTriangleQuality (#2303): a projection takes the largest of the full, half, quarter and eighth step
    /// that the guard accepts. The guard of a projection move was the flip test alone, so a single move could take a triangle of quality 0.9 to 1e-12
    /// (seen on a Thingi10K mesh: quality 0.93 to 1e-14 by one move, which left a "degenerate triangles" result), although the option is documented to
    /// reject projection moves that create sliver triangles. The guard now refuses a move that leaves a triangle below Remesher.ProjectionQualityFloor (default 1e-9).
    /// </summary>
    public partial class RemesherProjectionQualityTests
    {
        // Floor as a literal: this file uses no new API, so that its tests compile and fail on the base
        // (new-tests-on-base); RemesherProjectionQualityFloorSettingTests.cs checks that the two agree
        internal const double Floor = 1e-9;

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
            Remesher r = pro ? new RemesherPro(mesh) { MinTriangleQuality = 0, PreventSelfIntersections = false }: new Remesher(mesh) { MinTriangleQuality = 0, PreventSelfIntersections = false };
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
            Assert.True(MinQuality(mesh) >= Floor, "min quality " + MinQuality(mesh));
            // a smaller step towards the plane is taken (the largest of the half, quarter and eighth that keeps the quality)
            Assert.True(mesh.GetVertex(v).y < 0.8 && mesh.GetVertex(v).y > 0.1, "y = " + mesh.GetVertex(v).y);
            Assert.Equal(0, r.InvertingPassesRejected);
        }

        // a floor for near-degenerate moves only: a full step that takes a triangle from 0.9 to about 2e-5 (between the floor of 1e-9 and 1e-3) is
        // taken in full, as on master (a default floor of 1e-3 would take a half step)
        [Fact]
        public void ProjectionMove_AboveTheFloor_IsTakenInFull()
        {
            DMesh3 mesh = Fan(out int v);
            Remesher r = Make(mesh, Plane(1e-5), 0.2);
            r.BasicRemeshPass();
            Assert.Equal(1e-5, mesh.GetVertex(v).y);
            Assert.InRange(MinQuality(mesh), Floor, 1e-3);
        }

        // the floor is for projection moves only: smoothing keeps its MinTriangleQuality check. Uniform smoothing of the free vertex of this
        // fan would take its worst triangle from 0.222 to 0.071 (above the floor, below 0.2): refused with MinTriangleQuality = 0.2, as on master
        [Fact]
        public void SmoothingMove_BelowMinTriangleQuality_IsStillRefused()
        {
            Vector2d[] ring = { new Vector2d(0.3775714334990256, -0.0421347941703519), new Vector2d(0.6793371421389416, 1.5684144873935546),
                new Vector2d(-0.13410639224213103, 0.30301081600695334), new Vector2d(-1.551018074149386, 0.09768646724383007),
                new Vector2d(-0.2150368886886072, -0.2794015160989686), new Vector2d(0.16808068751536961, -0.3459602474329421) };
            Vector3d v0 = new Vector3d(-0.043961009496804794, 0.030311338524479092, 0);
            foreach (double minQuality in new[] { 0.2, 0.0 }) {
                var m = new DMesh3();
                int c = m.AppendVertex(v0);
                int[] r = ring.Select(p => m.AppendVertex(new Vector3d(p.x, p.y, 0))).ToArray();
                for (int i = 0; i < r.Length; ++i) m.AppendTriangle(c, r[i], r[(i + 1) % r.Length]);
                var rm = new Remesher(m) { EnableFlips = false, EnableCollapses = false, EnableSplits = false, MinTriangleQuality = minQuality, SmoothSpeedT = 1.0 };
                rm.SetTargetEdgeLength(1);
                rm.SetExternalConstraints(new MeshConstraints());
                foreach (int k in r) rm.Constraints.SetOrUpdateVertexConstraint(k, VertexConstraint.Pinned);
                rm.BasicRemeshPass();
                if (minQuality > 0) {
                    Assert.Equal(v0, m.GetVertex(c));       // refused: the worst triangle would fall below 0.2
                    Assert.True(MinQuality(m) > 0.2, "min quality " + MinQuality(m));
                } else
                    Assert.InRange(MinQuality(m), Floor, 0.2);      // (without the option the move is taken: the case does degrade)
            }
        }

        [Fact]
        public void ProjectionMove_ThatMakesASliver_RemesherPro()
        {
            DMesh3 mesh = Fan(out int v);
            RemesherPro r = (RemesherPro)Make(mesh, Plane(1e-12), 0.2, pro: true);
            r.RemeshIteration();
            Assert.True(MinQuality(mesh) >= Floor, "min quality " + MinQuality(mesh));
        }

        // two free vertices of one triangle (the third pinned) whose projections pass the guard one by one, each against the other's old position (the triangle's
        // area halves), but together make it collinear: A (1, 1) goes to (1, 0.75) and B (2, 1) to (2, 1.5 - 1e-6) (their targets: two tiny triangles there)
        static DMesh3 TwoMovesMesh(out int a, out int b)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 0));
            a = m.AppendVertex(new Vector3d(1, 1, 0)); b = m.AppendVertex(new Vector3d(2, 1, 0));
            m.AppendTriangle(0, b, a);
            return m;
        }

        static DMesh3 TwoTinyTargets()
        {
            var t = new DMesh3();
            foreach (var c in new[] { new Vector3d(1, 0.75, 0), new Vector3d(2, 1.5 - 1e-6, 0) }) {
                int p = t.AppendVertex(c), q = t.AppendVertex(c + new Vector3d(1e-4, 0, 0)), r = t.AppendVertex(c + new Vector3d(0, 1e-4, 0));
                t.AppendTriangle(p, q, r);
            }
            return t;
        }

        static Remesher MakeTwoMoves(DMesh3 mesh, bool pro = false)
        {
            Remesher r = pro ? new RemesherPro(mesh) { MinTriangleQuality = 0, PreventSelfIntersections = false }: new Remesher(mesh) { MinTriangleQuality = 0, PreventSelfIntersections = false };
            r.EnableFlips = r.EnableCollapses = r.EnableSplits = r.EnableSmoothing = false;
            r.EnableParallelProjection = false;
            r.MinTriangleQuality = 0.2;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(TwoTinyTargets()));
            r.SetTargetEdgeLength(1.0);
            r.SetExternalConstraints(new MeshConstraints());
            r.Constraints.SetOrUpdateVertexConstraint(0, VertexConstraint.Pinned);
            return r;
        }

        // the floor checks each projection move alone (against the positions before the pass): two moves that each pass are both taken, even
        // where together they lower a triangle (here to 7.4e-5, above the floor of 1e-9 and below MinTriangleQuality). Two moves that together
        // go below the floor are a known gap of issue #2303; none occurred on the 20 Thingi10K meshes of the Remesh2Reference probe. A combined
        // check of the buffered moves (reverting all three vertices) cascaded with the floor and made 1043471 worse, so it is not done
        [Fact]
        public void TwoProjectionMoves_ThatTogetherLowerAQuality_AreBothTaken()
        {
            DMesh3 mesh = TwoMovesMesh(out int a, out int b);
            Vector3d a0 = mesh.GetVertex(a), b0 = mesh.GetVertex(b);
            MakeTwoMoves(mesh).BasicRemeshPass();
            Assert.True(mesh.GetVertex(a) != a0 && mesh.GetVertex(b) != b0, "both moves taken");
            Assert.InRange(MinQuality(mesh), Floor, 1e-3);
        }


        // a grid of free vertices projected onto a sphere: no triangle below the floor after the passes, parallel equals serial
        static DMesh3 Grid(int n)
        {
            var m = new DMesh3();
            int[,] id = new int[n + 1, n + 1];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    id[i, j] = m.AppendVertex(new Vector3d(i + 0.31 * Math.Sin(7.1 * i + 3.3 * j), j + 0.29 * Math.Cos(5.3 * i - 2.1 * j), 0));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(id[i, j], id[i + 1, j], id[i + 1, j + 1]); m.AppendTriangle(id[i, j], id[i + 1, j + 1], id[i, j + 1]);
                }
            return m;
        }

        static DMesh3 SphereTarget(int n)
        {
            var g = new Sphere3Generator_NormalizedCube() { Radius = 0.75 * n, EdgeVertices = 16 };
            g.Generate();
            DMesh3 s = g.MakeDMesh();
            foreach (int v in s.VertexIndices()) s.SetVertex(v, s.GetVertex(v) + new Vector3d(n / 2.0, n / 2.0, -0.4 * n));
            return s;
        }

        static DMesh3 RunGrid(bool parallel, bool pro)
        {
            int n = 10;
            DMesh3 mesh = Grid(n);
            Remesher r = pro ? new RemesherPro(mesh) { MinTriangleQuality = 0, PreventSelfIntersections = false }: new Remesher(mesh) { MinTriangleQuality = 0, PreventSelfIntersections = false };
            r.EnableFlips = r.EnableCollapses = r.EnableSplits = r.EnableSmoothing = false;
            r.EnableParallelProjection = parallel;
            r.MinTriangleQuality = 0.2;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(SphereTarget(n)));
            r.SetTargetEdgeLength(1.0);
            r.SetExternalConstraints(new MeshConstraints());
            foreach (int v in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(v);
                if (p.x < 0.6 || p.y < 0.6 || p.x > n - 0.6 || p.y > n - 0.6) r.Constraints.SetOrUpdateVertexConstraint(v, VertexConstraint.Pinned);
            }
            for (int k = 0; k < 4; ++k) { if (pro) ((RemesherPro)r).RemeshIteration(); else r.BasicRemeshPass(); }
            return mesh;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ProjectedGrid_KeepsTheFloor_ParallelEqualsSerial(bool pro)
        {
            DMesh3 serial = RunGrid(false, pro);
            Assert.True(MinQuality(serial) >= Floor, "min quality " + MinQuality(serial));
            for (int k = 0; k < 2; ++k)
                Assert.Equal("", Invariance.Difference(serial, RunGrid(true, pro)));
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
            Remesher r = new Remesher(mesh1) { MinTriangleQuality = 0, PreventSelfIntersections = false };
            r.EnableFlips = r.EnableCollapses = r.EnableSplits = r.EnableSmoothing = false;
            r.EnableParallelProjection = false;
            r.MinTriangleQuality = 0.2;
            r.SetProjectionTarget(MeshProjectionTarget.Auto(plane1));
            r.SetTargetEdgeLength(s.ApplyLength(1.0));
            r.SetExternalConstraints(new MeshConstraints());
            for (int k = 0; k < 3; ++k) r.Constraints.SetOrUpdateVertexConstraint(k, VertexConstraint.Pinned);
            r.BasicRemeshPass();
            DMesh3 back = Invariance.MappedBack(mesh1, s);
            Assert.True(MinQuality(back) >= Floor, s.Name + ": " + MinQuality(back));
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
                Assert.True(MinQuality(mesh) >= Floor, "pass " + k + ": " + MinQuality(mesh));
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
            Assert.InRange(MinQuality(mesh), Floor, 0.2);
        }

        [Fact]
        public void ProjectionMove_OfAnExistingSliver_IsNotHeldBack()
        {
            // the triangle at AB is below the floor already (V at y = 1e-5, quality 1e-5); the plane at y = 5e-6 makes it twice as thin: taken, as before #2303
            // (refusing a move that only worsens a sliver left such vertices unprojected on a Thingi10K mesh: 1043471 and 93370 got worse)
            DMesh3 mesh = Fan(out int v);
            mesh.SetVertex(v, new Vector3d(0.5, 1e-5, 0));
            Remesher r = Make(mesh, Plane(5e-6), 0.2);
            r.BasicRemeshPass();
            Assert.Equal(5e-6, mesh.GetVertex(v).y, 15);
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
