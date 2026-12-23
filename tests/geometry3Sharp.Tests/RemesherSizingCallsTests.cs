using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Remesher.TargetEdgeLengthF is asked only where its value can decide something (#3470): fewer calls, the same mesh bit for bit </summary>
    public class RemesherSizingCallsTests
    {
        // a bumpy closed ring: the curvature and with it the field vary
        static DMesh3 Ring(int n = 24)
        {
            var m = new DMesh3();
            for (int i = 0; i < 2 * n; ++i)
                for (int j = 0; j < n; ++j) {
                    double u = Math.PI * i / n, v = 2 * Math.PI * j / n, r = 0.3 + 0.1 * Math.Sin(3 * u);
                    m.AppendVertex(new Vector3d((1 + r * Math.Cos(v)) * Math.Cos(u), (1 + r * Math.Cos(v)) * Math.Sin(u), r * Math.Sin(v)));
                }
            int id(int i, int j) => (i % (2 * n)) * n + j % n;
            for (int i = 0; i < 2 * n; ++i)
                for (int j = 0; j < n; ++j) {
                    m.AppendTriangle(id(i, j), id(i + 1, j), id(i + 1, j + 1));
                    m.AppendTriangle(id(i, j), id(i + 1, j + 1), id(i, j + 1));
                }
            return m;
        }

        static DMesh3 Box()
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.7, 0.5, 0.2)), EdgeVertices = 9, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 Open()
        {
            DMesh3 m = Ring();
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).x > 0.6) m.RemoveTriangle(t);
            return m;
        }

        static DMesh3 Remesh(DMesh3 input, double edge, Func<Vector3d, double> field, bool askAlways, Action<Remesher> set = null, int passes = 5)
        {
            var mesh = new DMesh3(input);
            var r = new Remesher(mesh) { SmoothSpeedT = 0.5, TargetEdgeLengthF = field, AskSizingForEveryEdge = askAlways };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.SetTargetEdgeLength(edge);
            set?.Invoke(r);
            for (int k = 0; k < passes; ++k) r.BasicRemeshPass();
            return mesh;
        }

        public static IEnumerable<object[]> Settings() => new[] {
            "default", "one sweep", "quality", "quality, one sweep", "no collapses", "no splits", "no flips", "guard", "global length in between"
        }.Select(s => new object[] { s });

        [Theory]
        [MemberData(nameof(Settings))]
        public void SameMeshAsWhenAskedForEveryEdge(string setting)
        {
            double edge = setting == "global length in between" ? 0.09 : 0.16;
            Action<Remesher> set = r => {
                r.SeparateSweeps = !setting.Contains("one sweep");
                if (setting.StartsWith("quality")) r.MinTriangleQuality = 0.2;
                r.EnableCollapses = setting != "no collapses"; r.EnableSplits = setting != "no splits"; r.EnableFlips = setting != "no flips";
                r.PreventSelfIntersections = setting == "guard";
            };
            foreach (DMesh3 input in new[] { Ring(), Box(), Open() }) {
                Func<Vector3d, double> curvature = RemeshSizing.FromCurvature(input, 0.05 * edge, 0.2 * edge), thickness = RemeshSizing.FromWallThickness(input, 0.4);
                // (the last ones: values that are none, and a field with places without a value)
                foreach (var field in new[] { curvature, thickness, p => 0.06 + 0.1 * Math.Abs(p.x), p => p.x > 0 ? 0.05 : (p.y > 0 ? double.NaN : 0), p => p.z > 0 ? double.PositiveInfinity : 0.07 })
                    Assert.Equal("", Invariance.Difference(Remesh(input, edge, field, true, set), Remesh(input, edge, field, false, set)));
            }
        }

        static DMesh3 Cone(int slices, double height)
        {
            var m = new DMesh3();
            int top = m.AppendVertex(new Vector3d(0, 0, height)), bottom = m.AppendVertex(Vector3d.Zero);
            for (int i = 0; i < slices; ++i) m.AppendVertex(new Vector3d(Math.Cos(2 * Math.PI * i / slices), Math.Sin(2 * Math.PI * i / slices), 0));
            for (int i = 0; i < slices; ++i) {
                int a = 2 + i, b = 2 + (i + 1) % slices;
                m.AppendTriangle(top, a, b); m.AppendTriangle(bottom, b, a);
            }
            return m;
        }

        /// <summary> with MinTriangleQuality a flip at a feature needs the length too: it is let through where the mesh is much coarser than the target </summary>
        [Fact]
        public void FlipsAtFeatures_OnCoarseCones()
        {
            for (int slices = 8; slices <= 32; slices += 4)
                foreach (double height in new[] { 0.3, 1, 3 })
                    foreach (double length in new[] { 0.05, 0.15 })
                        for (int passes = 1; passes <= 3; ++passes) {
                            DMesh3 input = Cone(slices, height);
                            Action<Remesher> set = r => { r.MinTriangleQuality = 0.2; r.EnableSplits = false; };
                            Assert.Equal("", Invariance.Difference(Remesh(input, 0.7, p => length, true, set, passes), Remesh(input, 0.7, p => length, false, set, passes)));
                        }
        }

        /// <summary> at most one call per edge and pass where it was three, and none for a field that cannot shorten anything </summary>
        [Fact]
        public void FewerCalls()
        {
            DMesh3 input = Ring(48);
            long count(double edge, Func<Vector3d, double> field, bool always, out DMesh3 mesh) {
                long calls = 0;
                mesh = Remesh(input, edge, p => { calls++; return field(p); }, always);
                return calls;
            }
            long countSplits(DMesh3 mesh, double edge) {
                // (every edge is longer than the split length, and no second round: the halves of an edge are longer too)
                long calls = 0;
                Remesh(mesh, edge, p => { calls++; return 1; }, false, r => { r.EnableCollapses = r.EnableFlips = false; r.SetTargetEdgeLength(edge); }, 1);
                return calls;
            }
            Func<Vector3d, double> curvature = RemeshSizing.FromCurvature(input, 0.008, 0.03);
            long before = count(0.16, curvature, true, out DMesh3 a), after = count(0.16, curvature, false, out DMesh3 b);
            Assert.Equal("", Invariance.Difference(a, b));
            Assert.True(before > 50000 && after < 0.7 * before, $"{before} {after}");

            // edges that the global length splits anyway are not asked for: on a coarse box only those that a split leaves
            DMesh3 box = Box();
            Assert.Equal(0, countSplits(box, 0.01));
            Assert.Equal(box.EdgeCount, countSplits(box, 1));

            // the same field without a wrapper: its shortest length is known, which spares the short edges
            Assert.Equal("", Invariance.Difference(a, Remesh(input, 0.16, curvature, false)));
            Assert.Equal(0, RemeshSizing.ShortestOf(p => 1));
            Assert.Equal(0, RemeshSizing.ShortestOf(null));
            Assert.Equal(0, RemeshSizing.ShortestOf(curvature + (p => 0.001)));      // (value and target of a combined delegate are those of the last one)
        }

        class FieldSwitcher : Remesher
        {
            public Func<Vector3d, double> Next;
            public int AtSplit;
            int splits;
            public FieldSwitcher(DMesh3 m) : base(m) { }
            protected override void OnEdgeSplit(int edgeID, int va, int vb, DMesh3.EdgeSplitInfo splitInfo)
            {
                if (++splits == AtSplit) TargetEdgeLengthF = Next;
                base.OnEdgeSplit(edgeID, va, vb, splitInfo);
            }
        }

        /// <summary> neither a value nor the shortest length of a field outlives it: another field for the next pass, the same delegate with other values, or another field within a pass </summary>
        [Theory]
        [InlineData("next pass")]
        [InlineData("next pass, unchanged mesh")]
        [InlineData("same delegate")]
        [InlineData("within a pass")]
        public void AnotherField(string change)
        {
            DMesh3 input = Ring();
            DMesh3 run(bool askAlways, bool second) {
                var mesh = new DMesh3(input);
                Func<Vector3d, double> coarse = RemeshSizing.FromCurvature(input, 0.05, 0.12), fine = p => 0.04;
                double value = 0.12;
                var r = new FieldSwitcher(mesh) { SmoothSpeedT = 0.5, AskSizingForEveryEdge = askAlways, TargetEdgeLengthF = coarse, Next = fine };
                r.SetTargetEdgeLength(0.15);
                if (change == "next pass, unchanged mesh") r.EnableSmoothing = r.EnableCollapses = r.EnableFlips = false;      // (the edges keep their midpoints)
                if (change == "same delegate") { r.TargetEdgeLengthF = p => value; r.EnableSmoothing = false; }
                if (change == "within a pass" && second) r.AtSplit = 20;
                r.BasicRemeshPass();
                if (second && change.StartsWith("next pass")) r.TargetEdgeLengthF = fine;
                if (second) value = 0.04;
                if (change != "within a pass") r.BasicRemeshPass();
                return mesh;
            }
            DMesh3 changed = run(false, true);
            Assert.Equal("", Invariance.Difference(run(true, true), changed));
            Assert.True(changed.TriangleCount > 1.3 * run(false, false).TriangleCount);      // (the change matters)
        }

        /// <summary> no value of the field is below the length it states, also off the surface </summary>
        [Fact]
        public void ShortestLengthHolds()
        {
            var random = new Random(3);
            foreach (DMesh3 input in new[] { Ring(), Box(), Open() })
                foreach (var field in new[] { RemeshSizing.FromCurvature(input, 0.008, 0.001), RemeshSizing.FromCurvature(input, 0.008, 0.05), RemeshSizing.FromWallThickness(input, 0.7) }) {
                    double shortest = RemeshSizing.ShortestOf(field), least = double.PositiveInfinity;
                    Assert.True(shortest > 0 || input.TriangleIndices().All(t => double.IsNaN(field(input.GetTriCentroid(t)))));
                    for (int k = 0; k < 3000; ++k) {
                        double value = field(new Vector3d(3 * random.NextDouble() - 1.5, 3 * random.NextDouble() - 1.5, random.NextDouble() - 0.5));
                        if (value < least) least = value;
                    }
                    foreach (int v in input.VertexIndices())
                        if (field(input.GetVertex(v)) < least) least = field(input.GetVertex(v));
                    Assert.True(least >= shortest && (double.IsInfinity(least) || shortest >= 0.999 * least), $"{shortest} {least}");
                }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameAsAskedAlways_UnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Invariance.Transformed(Ring(), s);
            double edge = s.ApplyLength(0.16);
            var field = RemeshSizing.FromCurvature(input, 0.05 * edge, 0.2 * edge);
            DMesh3 mesh = Remesh(input, edge, field, false);
            Assert.Equal("", Invariance.Difference(Remesh(input, edge, field, true), mesh));
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                Assert.Equal("", Invariance.Difference(Invariance.Transformed(Remesh(Ring(), 0.16, RemeshSizing.FromCurvature(Ring(), 0.05 * 0.16, 0.2 * 0.16), false), s), mesh));
        }
    }
}
