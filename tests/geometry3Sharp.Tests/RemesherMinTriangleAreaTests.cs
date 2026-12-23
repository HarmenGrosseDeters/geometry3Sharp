using System;
using System.Collections.Generic;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #2229: a Remesher edge flip must not create a triangle below the degenerate area of NotCleanReason (1e-12 * diagonal^2) that is
    /// smaller than the pair it replaces. Fixture (a procedural case with a known gain): a closed bipyramid over 7 ring vertices, the top apex
    /// with valence 8 and the ring vertices with valence 4, so the valence rule flips the apex-ring edges; three consecutive ring vertices
    /// are an equilateral cluster of side 2e-6, so the flip of the middle one makes the triangle of the three (area 1.7e-12 against a floor of
    /// 1e-11) and a needle of quality 3.4e-6, which the quality test of the flip (below 1e-6) does not see.
    /// </summary>
    public class RemesherMinTriangleAreaTests
    {
        const int N = 8;       // (a search over 7..12 ring vertices and every cluster position: 8 with the cluster at ring vertex 1 is one of those that makes the flip)
        const double Side = 2e-6;

        // the ring: vertices 2..9; 0 = top apex, 1 = bottom apex; the cluster is the ring vertices 0, 1, 2 (ids 2, 3, 4)
        static DMesh3 Bipyramid(double scale = 1.0)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0, 0, 1) * scale);
            m.AppendVertex(new Vector3d(0, 0, -1) * scale);
            var ring = new Vector3d[N];
            for (int i = 0; i < N; i++) {
                double a = 2 * Math.PI * i / N;
                ring[i] = new Vector3d(Math.Cos(a), Math.Sin(a), 0);
            }
            // a cluster around ring[1]: an equilateral triangle of the given side in the plane tangent to the ring
            Vector3d c = ring[1], tang = new Vector3d(-Math.Sin(2 * Math.PI * 1 / N), Math.Cos(2 * Math.PI * 1 / N), 0), up = new Vector3d(0, 0, 1);
            ring[0] = c - tang * (Side / 2);
            ring[2] = c + tang * (Side / 2);
            ring[1] = c + up * (Side * Math.Sqrt(3) / 2);
            for (int i = 0; i < N; i++) m.AppendVertex(ring[i] * scale);
            for (int i = 0; i < N; i++) {
                int a = 2 + i, b = 2 + (i + 1) % N;
                m.AppendTriangle(0, a, b);
                m.AppendTriangle(1, b, a);
            }
            return m;
        }

        sealed class SubclassedRemesher : Remesher { public SubclassedRemesher(DMesh3 m) : base(m) { } }

        static Remesher FlipsOnly(DMesh3 m, double rel, Remesher r = null)
        {
            r = r ?? new Remesher(m) { KeepNarrowGaps = false };
            r.MinTriangleAreaRelative = rel; r.MinTriangleQuality = 0; r.PreventNormalFlips = false;
            r.EnableSplits = false; r.EnableCollapses = false; r.EnableSmoothing = false;
            r.SetTargetEdgeLength(10);
            return r;
        }

        // the triangles below the NotCleanReason floor of this mesh (1e-12 of the squared diagonal of its bounds)
        static int BelowFloor(DMesh3 m)
        {
            AxisAlignedBox3d box = m.GetBounds();
            double floor = 1e-12 * (box.Max - box.Min).LengthSquared;
            int n = 0;
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                if (0.5 * (b - a).Cross(c - a).Length < floor) n++;
            }
            return n;
        }

        static DMesh3 Run(double rel, double scale = 1.0)
        {
            DMesh3 m = Bipyramid(scale);
            var r = FlipsOnly(m, rel);
            for (int i = 0; i < 3; i++) r.BasicRemeshPass();
            return m;
        }

        [Fact]
        public void Fixture_InputHasNoTriangleBelowTheFloor()
        {
            Assert.Equal(0, BelowFloor(Bipyramid()));
        }

        [Fact]
        public void KnownGain_FlipsMakeBelowFloorTrianglesWithoutTheFloor_NoneWithIt()
        {
            Assert.True(BelowFloor(Run(0)) >= 1, "the fixture must make a flip create a triangle below the floor (known gain)");
            Assert.Equal(0, BelowFloor(Run(1e-12)));
        }

        [Fact]
        public void DefaultIsOff()
        {
            Assert.Equal(0, new Remesher(new DMesh3()).MinTriangleAreaRelative);
            DMesh3 m = Bipyramid();
            var r = new Remesher(m) { MinTriangleQuality = 0, KeepNarrowGaps = false };
            r.EnableSplits = false; r.EnableCollapses = false; r.EnableSmoothing = false; r.SetTargetEdgeLength(10);
            for (int i = 0; i < 3; i++) r.BasicRemeshPass();
            Assert.Equal("", Invariance.Difference(m, Run(0)));
        }

        static Func<DMesh3, Remesher> Make(double scale = 1.0) => m => FlipsOnly(m, 0);
        static readonly Action<Remesher> Passes = r => { for (int i = 0; i < 3; i++) r.BasicRemeshPass(); };

        // Guide claim: remeshing-and-deformation#remesher
        [Fact]
        public void GuardedRemesh_RepeatsADegenerateResultWithTheFloor()
        {
            Assert.True(BelowFloor(Run(0)) > 0);
            DMesh3 m = Bipyramid();
            var st = GuardedRemesh.run_kept(m, Make(), Passes, 0, 0, out long _, out Remesher kept);
            Assert.Equal(GuardedRemeshStatus.Unguarded, st);
            Assert.Equal(1e-12, kept.MinTriangleAreaRelative);
            GuardedRemesh.Run(Bipyramid(), Make(), Passes, 0, 0, out long _, out GuardedRemeshReport report);
            Assert.True(report.AreaFloorUsed);
            Assert.Equal(0, BelowFloor(m));
            Assert.Equal("", Invariance.Difference(Run(1e-12), m));
            foreach (Similarity s in Similarity.All()) {
                if (!s.IsExact) continue;
                DMesh3 t = Invariance.Transformed(Bipyramid(), s);
                GuardedRemesh.Run(t, x => { var r = FlipsOnly(x, 0); r.SetTargetEdgeLength(s.ApplyLength(10)); return r; }, Passes);
                Assert.Equal("", Invariance.Difference(m, Invariance.MappedBack(t, s)));
            }
        }

        [Fact]
        public void GuardedRemesh_InputWithADegenerateTriangle_IsRunOnce()
        {
            DMesh3 input = Run(0);
            int runs = 0;
            var m = new DMesh3(input);
            GuardedRemesh.run_kept(m, Make(), r => { runs++; }, 0, 0, out long _, out Remesher kept);
            Assert.Equal(1, runs);
            Assert.Equal(0, kept.MinTriangleAreaRelative);
            Assert.Equal("", Invariance.Difference(input, m));
        }

        [Fact]
        public void GuardedRemesh_KeepsTheFirstResult_IfTheFlooredOneStaysDegenerate()
        {
            DMesh3 m = Bipyramid();
            int runs = 0;
            GuardedRemesh.run_kept(m, Make(), r => {
                runs++;
                bool floored = r.MinTriangleAreaRelative > 0;
                r.MinTriangleAreaRelative = 0;
                Passes(r);
                if (floored) r.Mesh.SetVertex(1, new Vector3d(0, 0, -2));      // (another result, still degenerate)
            }, 0, 0, out long _, out Remesher kept);
            Assert.Equal(2, runs);
            Assert.Equal(0, kept.MinTriangleAreaRelative);
            Assert.Equal("", Invariance.Difference(Run(0), m));
        }

        // the floored run has no degenerate triangle but is worse in another way: a turned triangle, or a mesh far from the input
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void GuardedRemesh_KeepsTheFirstResult_IfTheFlooredOneIsWorse(bool far)
        {
            DMesh3 m = Bipyramid();
            Action<Remesher> run = r => {
                Passes(r);
                if (!(r.MinTriangleAreaRelative > 0)) return;
                if (far)
                    MeshTransforms.Translate(r.Mesh, new Vector3d(100, 0, 0));
                else
                    r.Mesh.ReverseTriOrientation(0);
            };
            GuardedRemesh.run_kept(m, Make(), run, 0, 0, out long _, out Remesher kept);
            Assert.Equal(0, kept.MinTriangleAreaRelative);
            Assert.Equal("", Invariance.Difference(Run(0), m));
        }

        // the floored result differs from the first only by a small closed part that crosses the surface: no other defect, not farther away
        [Fact]
        public void GuardedRemesh_KeepsTheFirstResult_IfTheFlooredOneOnlyHasANewCrossing()
        {
            DMesh3 m = Bipyramid();
            Action<Remesher> run = r => {
                Passes(r);
                if (!(r.MinTriangleAreaRelative > 0)) return;
                var box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(-0.4, -0.1, 0.5), new Vector3d(0.2, 0.2, 0.2)), NoSharedVertices = false }.Generate().MakeDMesh();
                if (MeshMeasurements.VolumeArea(box, box.TriangleIndices(), box.GetVertex).x < 0) box.ReverseOrientation();
                MeshEditor.Append(r.Mesh, box);
            };
            var st = GuardedRemesh.run_kept(m, Make(), run, 0, 0, out long _, out Remesher kept);
            Assert.Equal(GuardedRemeshStatus.Unguarded, st);
            Assert.Equal(0, kept.MinTriangleAreaRelative);
            Assert.Equal("", Invariance.Difference(Run(0), m));
        }

        [Fact]
        public void GuardedRemesh_KeepsTheFirstResult_IfTheFlooredOneEndsWithCrossings()
        {
            DMesh3 m = Bipyramid();
            Action<Remesher> run = r => {
                Passes(r);
                if (r.MinTriangleAreaRelative > 0) r.Mesh.SetVertex(0, new Vector3d(0, 0, -3));      // (the top apex through the bottom: crossings)
            };
            var st = GuardedRemesh.run_kept(m, Make(), run, 0, 0, out long _, out Remesher kept);
            Assert.Equal(GuardedRemeshStatus.Unguarded, st);
            Assert.Equal(0, kept.MinTriangleAreaRelative);
            Assert.Equal("", Invariance.Difference(Run(0), m));
        }

        public static IEnumerable<object[]> Frames()
        {
            foreach (var s in Similarity.All()) yield return new object[] { s.Name };
        }

        [Theory, MemberData(nameof(Frames))]
        public void Invariance_AllFrames(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 baseline = Run(1e-12);
            DMesh3 t = Invariance.Transformed(Bipyramid(), sim);
            var r = FlipsOnly(t, 1e-12);
            for (int i = 0; i < 3; i++) r.BasicRemeshPass();
            DMesh3 mapped = Invariance.MappedBack(t, sim);
            if (sim.IsExact)
                Assert.Equal("", Invariance.Difference(baseline, mapped));
            else
                Assert.Equal(baseline.TriangleCount, mapped.TriangleCount);
            Assert.Equal(0, BelowFloor(t));
        }

        [Fact]
        public void RepeatedRunsAndReuse_AreBitIdentical()
        {
            Assert.Equal("", Invariance.Difference(Run(1e-12), Run(1e-12)));
            DMesh3 m = Bipyramid();
            var r = FlipsOnly(m, 1e-12);
            for (int i = 0; i < 3; i++) r.BasicRemeshPass();
            for (int i = 0; i < 3; i++) r.BasicRemeshPass();       // (reuse of one instance: the floor is taken again from the bounds of each pass)
            Assert.Equal(0, BelowFloor(m));
            Assert.Equal("", Invariance.Difference(Run(1e-12), m));
        }

        // a hexagonal patch around the edge uv, and a far triangle that makes the floor (1e-12 of the squared diagonal) larger than the patch:
        // the collapse of uv to its midpoint keeps the triangles well shaped, and shrinks some of them
        static DMesh3 CollapsePatch()
        {
            var m = new DMesh3();
            Vector3d[] p = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0.5, 0.9, 0), new Vector3d(-0.5, 1.3, 0), new Vector3d(-1, 0, 0),
                new Vector3d(-0.5, -0.9, 0), new Vector3d(0.5, -0.9, 0), new Vector3d(1.5, -0.9, 0), new Vector3d(2, 0, 0), new Vector3d(1.5, 0.9, 0),
                new Vector3d(1e7, 0, 0), new Vector3d(1e7 + 10, 0, 0), new Vector3d(1e7, 10, 0) };
            foreach (var v in p) m.AppendVertex(v);
            int[] t = { 0,1,2, 0,2,3, 0,3,4, 0,4,5, 0,5,6, 1,0,6, 1,6,7, 1,7,8, 1,8,9, 1,9,2, 10,11,12 };
            for (int i = 0; i < t.Length; i += 3) m.AppendTriangle(t[i], t[i + 1], t[i + 2]);
            return m;
        }

        [Fact]
        public void CollapseBelowTheFloor_IsRefusedWithTheFloorOnly()
        {
            Func<double, int> trianglesAfter = rel => {
                DMesh3 m = CollapsePatch();
                var r = new Remesher(m) { MinTriangleAreaRelative = rel, MinTriangleQuality = 0.2, KeepNarrowGaps = false };
                r.EnableSplits = false; r.EnableFlips = false; r.EnableSmoothing = false;
                r.MinEdgeLength = 2.5; r.MaxEdgeLength = 100;
                // only the edge uv is short enough to collapse: the field asks for a tiny length everywhere else
                r.TargetEdgeLengthF = v => v.Distance(new Vector3d(0.5, 0, 0)) < 1e-7 ? 100 : 1e-9;
                r.BasicRemeshPass();
                return m.TriangleCount;
            };
            Assert.Equal(9, trianglesAfter(0));
            Assert.Equal(11, trianglesAfter(1e-12));
        }

        // (the floor is taken from the bounds of each pass: here the mesh grows by 1000 between two passes of one instance)
        [Fact]
        public void TheFloorIsTakenAgainInEveryPass()
        {
            DMesh3 m = Bipyramid(1e-3);
            var r = FlipsOnly(m, 1e-12);
            r.EnableFlips = false;
            r.BasicRemeshPass();
            MeshTransforms.Scale(m, 1000);
            r.EnableFlips = true;
            for (int i = 0; i < 3; i++) r.BasicRemeshPass();
            Assert.Equal(0, BelowFloor(m));
        }

        // what the floored procedure does: the later reruns have the floor, a larger floor of the caller stays, a defect of the first result is
        // allowed in the repeat, and the report names the remesher that made the mesh
        [Theory]
        [InlineData(0.0, false)]
        [InlineData(1e-10, false)]
        [InlineData(0.0, true)]
        public void GuardedRemesh_FlooredProcedure_RerunsWithTheFloor(double callersFloor, bool bothHaveADefect)
        {
            DMesh3 m = Bipyramid();
            var calls = new List<(double, bool)>();
            Action<Remesher> run = r => {
                calls.Add((r.MinTriangleAreaRelative, r.PreventSelfIntersections));
                double floor = r.MinTriangleAreaRelative;
                if (callersFloor > 0 && floor == callersFloor && calls.Count == 1) r.MinTriangleAreaRelative = 0;
                Passes(r);
                if (bothHaveADefect) r.Mesh.ReverseTriOrientation(0);
                if (calls.Count == 2) r.Mesh.SetVertex(0, new Vector3d(0, 0, -3));      // (the unguarded floored run ends with crossings)
                r.MinTriangleAreaRelative = floor;
            };
            // (a subclass: its rerun has the guard on everywhere, so there is work to count)
            var st = GuardedRemesh.Run(m, x => FlipsOnly(x, callersFloor, new SubclassedRemesher(x) { KeepNarrowGaps = false }), run, 0, 0, out long work, out GuardedRemeshReport report);
            Assert.Equal(GuardedRemeshStatus.GuardedRerun, st);      // (the status and the work are those of the floored procedure)
            Assert.True(work > 0);
            double used = Math.Max(callersFloor, 1e-12);
            Assert.Equal(new[] { (callersFloor, false), (used, false), (used, true) }, calls);
            Assert.True(report.AreaFloorUsed);
            Assert.Equal(0, BelowFloor(m));
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
        }

        // the rule on one quad (a, b the edge; c, d opposite): a new triangle below the floor refuses the flip unless it is not smaller than the smaller old one
        static bool Rejects(Vector3d a, Vector3d b, Vector3d c, Vector3d d, double floor)
        {
            var m = new DMesh3();
            int ia = m.AppendVertex(a), ib = m.AppendVertex(b), ic = m.AppendVertex(c), id = m.AppendVertex(d);
            m.AppendTriangle(ia, ib, ic); m.AppendTriangle(ib, ia, id);
            var r = new Remesher(m) { MinTriangleAreaRelative = 0, KeepNarrowGaps = false };
            r.MinCollapseTriangleArea = floor;
            return r.flip_area_rejects(ref a, ref b, ic, id);
        }

        [Fact]
        public void Rule_RefusesASmallerNewTriangleBelowTheFloor_NotOtherwise()
        {
            Vector3d a = new Vector3d(10, 0, 0), b = new Vector3d(0, 0, 0), c = new Vector3d(1e-7, 1e-7, 0), d = new Vector3d(1e-7, -1e-7, 0);
            // the new triangle (c, d, b) has area 1e-14, the old ones 5e-7: below the floor and smaller -> refused
            Assert.True(Rejects(a, b, c, d, 1e-10));
            // the floor below the new area: accepted
            Assert.False(Rejects(a, b, c, d, 1e-15));
            // an ordinary quad: accepted
            Assert.False(Rejects(new Vector3d(0, 0, 0), new Vector3d(2, 0, 0), new Vector3d(1, 1, 0), new Vector3d(1, -1, 0), 1e-10));
            // the tiny triangle at the other end of the edge (a)
            Assert.True(Rejects(b, a, c, d, 1e-10));
            // the old pair is already smaller than the new triangle (both below the floor): the flip does not make it worse, accepted
            Assert.False(Rejects(new Vector3d(0, 0, 0), new Vector3d(1e-7, 0, 0), new Vector3d(5e-8, 1e-9, 0), new Vector3d(5e-8, -1e-9, 0), 1e-10));
            // a NaN area never refuses
            Assert.False(Rejects(new Vector3d(0, 0, 0), new Vector3d(double.NaN, 0, 0), new Vector3d(1, 1, 0), new Vector3d(1, -1, 0), 1e-10));
        }
    }
}
