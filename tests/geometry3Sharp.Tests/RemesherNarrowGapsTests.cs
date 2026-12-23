using System;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.KeepNarrowGaps (#2229): smoothing in the tangent plane, collapses and flips that do not bend the surface </summary>
    public class RemesherNarrowGapsTests
    {
        static DMesh3 Sphere(double radius, bool cavity)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = 10 }.Generate().MakeDMesh();
            if (cavity) m.ReverseOrientation();
            return m;
        }

        // a ball of radius 2 with a hollow of radius 1 and in it, at a distance of gap, a ball
        static DMesh3 BallInHollow(double gap)
        {
            DMesh3 m = Sphere(2, false);
            var edit = new MeshEditor(m);
            edit.AppendMesh(Sphere(1, true)); edit.AppendMesh(Sphere(1 - gap, false));
            return m;
        }

        static DMesh3 GridBox() => new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.7, 0.5)) /* half sizes: volume 2.8 */, EdgeVertices = 9, NoSharedVertices = false }.Generate().MakeDMesh();

        static DMesh3 Run(DMesh3 input, double edge, bool keep, int passes = 7, bool parallel = false, Action<Remesher> set = null)
        {
            var m = new DMesh3(input);
            var r = new Remesher(m) { KeepNarrowGaps = keep, SmoothSpeedT = 0.5, EnableParallelSmooth = parallel, EnableParallelProjection = parallel };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            r.SetTargetEdgeLength(edge);
            set?.Invoke(r);
            for (int k = 0; k < passes; ++k) r.BasicRemeshPass();
            return m;
        }

        static double Volume(DMesh3 m) => MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;

        // of 2000 points in the middle of the gap, those that lie inside the result
        static int Filled(DMesh3 m, double gap)
        {
            var tree = new DMeshAABBTree3(m, true);
            tree.FastWindingNumber(Vector3d.Zero);
            int filled = 0;
            for (int k = 0; k < 2000; ++k) {
                double z = 1 - (2 * k + 1) / 2000.0, a = k * 2.399963229728653, s = Math.Sqrt(1 - z * z);
                if (tree.FastWindingNumber((1 - gap / 2) * new Vector3d(s * Math.Cos(a), s * Math.Sin(a), z)) > 0.5) filled++;
            }
            return filled;
        }

        // Guide claim: remeshing-and-deformation#remesher
        [Fact]
        public void DefaultIsOn() => Assert.True(new Remesher(new DMesh3()).KeepNarrowGaps);

        // Guide claim: remeshing-and-deformation#remesher
        [Theory]
        [InlineData(0.05, 0.4)]
        [InlineData(0.03, 0.3)]
        public void NarrowGap_StaysOpen(double gap, double edge)
        {
            DMesh3 input = BallInHollow(gap), without = Run(input, edge, false), with = Run(input, edge, true);
            Assert.Equal(0, Filled(input, gap));
            int a = Filled(without, gap), b = Filled(with, gap);
            Assert.True(b < 0.5 * a, $"{b} filled points, {a} without; {with.TriangleCount} triangles, {without.TriangleCount} without");
            Assert.True(with.IsClosed() && with.Vertices().All(p => p.IsFinite));
            Assert.Equal(new Index2i(2, 1), Remesher.ClosedComponentSigns(with));
        }

        // a box without constraints, projection and the quality guard (which refuses turns above 70 degrees): only KeepNarrowGaps protects its edges
        [Fact]
        public void Collapses_DoNotCutTheEdgesOfABox()
        {
            void OnlyCollapses(Remesher r) { r.MinTriangleQuality = 0; r.EnableFlips = r.EnableSplits = r.EnableSmoothing = false; r.SetProjectionTarget(null); }
            DMesh3 input = GridBox(), without = Run(input, 0.4, false, 3, false, OnlyCollapses), with = Run(input, 0.4, true, 3, false, OnlyCollapses);
            Assert.True(Volume(without) < 0.95 * 2.8);
            Assert.Equal(2.8, Volume(with), 12);
            Assert.True(with.TriangleCount < 0.5 * input.TriangleCount, $"{with.TriangleCount} of {input.TriangleCount}");
            Assert.True(with.IsClosed() && with.CheckValidity(eFailMode: FailMode.ReturnOnly));
            foreach (Vector3d p in with.Vertices())         // (a collapse keeps one of the two vertices)
                Assert.Contains(input.Vertices(), q => q == p);
        }

        // a strip in the plane with the vertex V = 1 (0, 0, 0) beside W = 0 (0.1, 0, 0); the far triangle of V turns by the angle about the y axis if V moves up
        [Theory]
        [InlineData(19, false)]
        [InlineData(21, true)]
        [InlineData(-19, false)]
        [InlineData(-21, true)]
        public void CollapseTurnsATriangle_AboveTwentyDegrees(double degrees, bool turns)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(0.1, 0, 0)); m.AppendVertex(Vector3d.Zero); m.AppendVertex(new Vector3d(-1, -1, 0)); m.AppendVertex(new Vector3d(-1, 1, 0)); m.AppendVertex(new Vector3d(0, 1, 0));
            m.AppendTriangle(1, 3, 2); m.AppendTriangle(1, 0, 4);       // the second one has both ends of the edge: it goes with the collapse
            var r = new Remesher(m);
            var p = new Vector3d(0, 0, Math.Tan(degrees * Math.PI / 180));
            Assert.Equal(turns, r.collapse_turns_triangle(1, 0, ref p));
            Assert.False(r.collapse_turns_triangle(0, 1, ref p));
        }

        // the edge V(0) W(1) along y with the triangle over C(2) flat and the one over D(3) bent up by the angle; the flip gives CDW and DCV, which lie between the
        // two if the quad is convex, and stand on edge if V lies at the line CD
        [Theory]
        [InlineData(0, 1.0, false)]
        [InlineData(30, 1.0, false)]        // (each new triangle is 21 degrees from an old one)
        [InlineData(60, 1.0, true)]         // (41)
        [InlineData(90, 1.0, true)]
        [InlineData(50, 0.05, true)]        // (one new triangle has its tip near the line CD: 77 degrees)
        [InlineData(0, 0.05, false)]
        public void FlipTurnsATriangle_AboveThirtyDegrees(double degrees, double tip, bool turns)
        {
            double a = degrees * Math.PI / 180;
            foreach (int e in new[] { 0, -400, 400 })
                foreach (bool turnedIds in new[] { false, true }) {
                    double s = Math.Pow(2, e);
                    int v = turnedIds ? 1 : 0, w = 1 - v;
                    var m = new DMesh3();
                    m.AppendVertex(Vector3d.Zero); m.AppendVertex(Vector3d.Zero);
                    m.SetVertex(v, s * new Vector3d(0, -tip, 0)); m.SetVertex(w, s * new Vector3d(0, 1, 0));
                    m.AppendVertex(s * new Vector3d(-1, 0, 0)); m.AppendVertex(s * new Vector3d(Math.Cos(a), 0, Math.Sin(a)));
                    int t0 = m.AppendTriangle(v, w, 2), t1 = m.AppendTriangle(w, v, 3);
                    var r = new Remesher(m);
                    Assert.Equal(turns, r.flip_turns_triangle(0, 1, 2, 3, t0));
                    Assert.Equal(turns, r.flip_turns_triangle(1, 0, 2, 3, t0));
                    Assert.Equal(turns, r.flip_turns_triangle(0, 1, 3, 2, t1));
                }
        }

        // a flat triangle has no direction: it neither allows nor forbids a flip
        [Fact]
        public void FlipOfFlatTriangles_IsJudgedByTheOtherOne()
        {
            bool turned(Vector3d c, Vector3d d)
            {
                var m = new DMesh3();
                m.AppendVertex(new Vector3d(0, -1, 0)); m.AppendVertex(new Vector3d(0, 1, 0)); m.AppendVertex(c); m.AppendVertex(d);
                m.AppendTriangle(0, 1, 2); m.AppendTriangle(1, 0, 3);
                return new Remesher(m).flip_turns_triangle(0, 1, 2, 3, 0);
            }
            Assert.False(turned(Vector3d.Zero, new Vector3d(1, 0, 0)));             // c on the edge: the flip removes the flat triangle
            Assert.False(turned(new Vector3d(-1, 0, 0), Vector3d.Zero));
            Assert.False(turned(new Vector3d(0, 0.5, 0), new Vector3d(0, -0.5, 0)));        // all flat
            Assert.True(turned(new Vector3d(0, 3, 0), new Vector3d(1, 0, 0)));      // the flat one beyond the end of the edge: one new triangle faces the other way
        }

        // a cone of 12 sides with its rim held: the collapses at the unheld side edges are refused, and before the rule for flips one of them was flipped across a corner
        // of the rim, so that the face beyond it was folded over (62 of 80 rotated cones crossed themselves)
        [Theory]
        [InlineData(12, 0.15)]
        [InlineData(12, 0.2)]
        [InlineData(24, 0.6)]
        public void HeldRimOfACone_NoCrossings(int slices, double factor)
        {
            DMesh3 cone = new ConeGenerator() { BaseRadius = 1f, Height = 2f, Slices = slices, NoSharedVertices = false }.Generate().MakeDMesh();
            double edge = factor * cone.EdgeIndices().Average(e => { Index2i ev = cone.GetEdgeV(e); return cone.GetVertex(ev.a).Distance(cone.GetVertex(ev.b)); });
            for (int k = 0; k < 6; ++k) {
                var input = new DMesh3(cone);
                var q = new Quaterniond(new Vector3d(1, 0.3 * k, 0.2).Normalized, 50 * k);
                if (k > 0) MeshTransforms.Rotate(input, Vector3d.Zero, q);
                DMesh3 m = Run(input, edge, true, 7, false, r => { r.MinTriangleQuality = 0.2; MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30); });
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                Assert.InRange(Volume(m) / Volume(input), slices == 24 ? 0.85 : 0.97, 1.001);      // (0.6: a few triangles per side)
            }
        }

        // a short edge across the ridge of a roof (90 degrees): refused whichever id the ridge vertex has, also if the other end is fixed
        [Theory]
        [InlineData(false, true)]
        [InlineData(true, true)]
        [InlineData(false, false)]
        [InlineData(true, false)]
        public void CollapseOverARidge_IsRefusedFromBothSides(bool turnedIds, bool isFixed)
        {
            var m = new DMesh3();
            // ridge along y through (0, y, 0), slopes down to both sides; S on the left slope, 0.64 beside the ridge vertex R
            var ps = new[] { new Vector3d(0, 0, 0), new Vector3d(-0.45, 0, -0.45), new Vector3d(0, -1, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, -1), new Vector3d(1, 0, -1) };
            int[] id = turnedIds ? new[] { 1, 0, 2, 3, 4, 5 } : new[] { 0, 1, 2, 3, 4, 5 };     // id[k]: the vertex id of point k
            for (int k = 0; k < 6; ++k) m.AppendVertex(ps[Array.IndexOf(id, k)]);
            void tri(int a, int b, int c) => m.AppendTriangle(id[a], id[b], id[c]);
            tri(0, 2, 5); tri(0, 5, 3); tri(1, 2, 0); tri(1, 0, 3); tri(1, 4, 2); tri(1, 3, 4);
            foreach (bool keep in new[] { false, true }) {
                var c = new DMesh3(m);
                var r = new Remesher(c) { KeepNarrowGaps = keep, MinTriangleQuality = 0, EnableFlips = false, EnableSplits = false, EnableSmoothing = false };
                r.MinEdgeLength = 0.7; r.MaxEdgeLength = 10;
                r.SetExternalConstraints(new MeshConstraints());
                if (isFixed) r.Constraints.SetOrUpdateVertexConstraint(id[1], VertexConstraint.Pinned);
                r.BasicRemeshPass();
                bool ridgeCut = !c.Vertices().Any(p => p.Length < 1e-12);
                if (!keep) Assert.Equal(5, c.VertexCount);
                else Assert.False(ridgeCut, "the ridge vertex is gone");
            }
        }

        [Theory]
        [InlineData(Remesher.SmoothTypes.Uniform)]
        [InlineData(Remesher.SmoothTypes.Cotan)]
        [InlineData(Remesher.SmoothTypes.MeanValue)]
        public void Smoothing_StaysInTheTangentPlane(Remesher.SmoothTypes type)
        {
            void OnlySmoothing(Remesher r) { r.EnableFlips = r.EnableSplits = r.EnableCollapses = false; r.SmoothType = type; r.SetProjectionTarget(null); }
            DMesh3 input = Sphere(1, false), without = Run(input, 0.4, false, 1, false, OnlySmoothing), with = Run(input, 0.4, true, 1, false, OnlySmoothing);
            double moved = 0;
            Func<DMesh3, int, double, Vector3d> weights = type == Remesher.SmoothTypes.Uniform ? MeshUtil.UniformSmooth
                : type == Remesher.SmoothTypes.Cotan ? MeshUtil.CotanSmooth : (Func<DMesh3, int, double, Vector3d>)MeshUtil.MeanValueSmooth;
            foreach (int v in input.VertexIndices()) {
                Assert.Equal(weights(input, v, 0.5), without.GetVertex(v));
                Vector3d p = input.GetVertex(v), n = MeshNormals.QuickCompute(input, v), move = without.GetVertex(v) - p;
                Assert.True((with.GetVertex(v) - (p + move - n.Dot(move) * n)).Length < 1e-14);
                moved = Math.Max(moved, (with.GetVertex(v) - p).Length);
            }
            Assert.True(moved > 1e-4);
            Assert.True(1 - Volume(with) / Volume(input) < 0.2 * (1 - Volume(without) / Volume(input)));
        }

        [Fact]
        public void CustomSmoothF_IsUsedAsItIs()
        {
            void Shift(Remesher r) { r.EnableFlips = r.EnableSplits = r.EnableCollapses = false; r.SetProjectionTarget(null); r.CustomSmoothF = (m, v, t) => 0.5 * m.GetVertex(v); r.MinTriangleQuality = 0; r.PreventNormalFlips = false; }
            Assert.Equal(Volume(Sphere(1, false)) / 8, Volume(Run(Sphere(1, false), 0.4, true, 1, false, Shift)), 12);
        }

        [Fact]
        public void ParallelEqualsSerial_RepeatedRuns()
        {
            DMesh3 input = BallInHollow(0.05), a = Run(input, 0.3, true);
            Assert.Equal("", Invariance.Difference(a, Run(input, 0.3, true)));
            Assert.Equal("", Invariance.Difference(a, Run(input, 0.3, true, parallel: true)));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameResultUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = BallInHollow(0.05), a = Run(input, 0.3, true);
            DMesh3 b = Invariance.MappedBack(Run(Invariance.Transformed(input, s), s.ApplyLength(0.3), true), s);
            if (s.IsExact) {
                Assert.Equal("", Invariance.Difference(a, b));
                return;
            }
            Assert.True(b.IsClosed() && Invariance.AllFinite(b));
            Assert.InRange(b.TriangleCount, 0.95 * a.TriangleCount, 1.05 * a.TriangleCount);
            Assert.InRange(Volume(b), 0.99 * Volume(a), 1.01 * Volume(a));
            Assert.True(Filled(b, 0.05) <= Filled(Run(input, 0.3, false), 0.05), s.Name);
        }
    }
}
