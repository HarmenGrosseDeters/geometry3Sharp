using System;
using System.Collections.Generic;
using System.Linq;
using gs;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Remesher.PartsLost and the worst ratios (#4689): a small part that is eaten beside a large one. Checked against the volume and area of the triangle groups
    /// (one per part of the input), which splits, collapses and flips keep
    /// </summary>
    public class RemesherPartLossTests
    {
        static DMesh3 Box(Vector3d center, Vector3d size, int n)
        {
            var g = new GridBox3Generator() { Box = new Box3d(center, 0.5 * size), EdgeVertices = n, NoSharedVertices = true };
            DMesh3 m = g.Generate().MakeDMesh();
            new MergeCoincidentEdges(m).Apply();
            Assert.True(m.IsClosed());
            return m;
        }

        // an open strip, bent to half a ring
        static DMesh3 HalfRing(Vector3d center, double inner, double outer, int n)
        {
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i) {
                double a = Math.PI * i / n;
                m.AppendVertex(center + inner * new Vector3d(Math.Cos(a), Math.Sin(a), 0));
                m.AppendVertex(center + outer * new Vector3d(Math.Cos(a), Math.Sin(a), 0));
            }
            for (int i = 0; i < n; ++i) {
                m.AppendTriangle(2 * i, 2 * i + 1, 2 * i + 2);
                m.AppendTriangle(2 * i + 1, 2 * i + 3, 2 * i + 2);
            }
            return m;
        }

        static DMesh3 Sheet(Vector3d center, double size, int n)
        {
            DMesh3 m = new GriddedRectGenerator() { Width = (float)size, Height = (float)size, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        // the parts as one mesh, part i in triangle group i
        static DMesh3 Together(params DMesh3[] parts)
        {
            var all = new DMesh3();
            all.EnableTriangleGroups();
            for (int i = 0; i < parts.Length; ++i) {
                new MeshEditor(all).AppendMesh(parts[i], out int[] vertices);
                foreach (int t in parts[i].TriangleIndices()) {
                    Index3i v = parts[i].GetTriangle(t);
                    all.SetTriangleGroup(all.FindTriangle(vertices[v.a], vertices[v.b], vertices[v.c]), i);
                }
            }
            return all;
        }

        // a block, a thin plate that is eaten from its rim, a cavity, a sheet, a half ring, and small dense balls whose vertex ids come free
        static DMesh3 Scene()
        {
            var parts = new List<DMesh3>() { Box(Vector3d.Zero, new Vector3d(2, 2, 2), 9), Box(new Vector3d(3, 0, 0), new Vector3d(1, 1, 0.02), 13), Sheet(new Vector3d(0, 0, 3), 2, 9), HalfRing(new Vector3d(3, 0, 3), 0.2, 0.3, 12) };
            DMesh3 cavity = Box(Vector3d.Zero, new Vector3d(1, 1, 1), 5);
            cavity.ReverseOrientation();
            parts.Add(cavity);
            for (int i = 0; i < 6; ++i) {
                DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 0.1 + 0.05 * i, EdgeVertices = 8 }.Generate().MakeDMesh();
                MeshTransforms.Translate(ball, new Vector3d(i, 4, 0));
                parts.Add(ball);
            }
            return Together(parts.ToArray());
        }

        // per group: closed, volume (x) and area (y)
        static (bool Closed, Vector2d VolumeArea)[] Measure(DMesh3 m, int groups)
        {
            var lists = new List<int>[groups];
            var closed = new bool[groups];
            for (int i = 0; i < groups; ++i) { lists[i] = new List<int>(); closed[i] = true; }
            foreach (int t in m.TriangleIndices()) {
                int g = m.GetTriangleGroup(t);
                lists[g].Add(t);
                closed[g] &= m.IsBoundaryTriangle(t) == false;
            }
            var result = new (bool, Vector2d)[groups];
            for (int i = 0; i < groups; ++i)
                result[i] = (closed[i], MeshMeasurements.VolumeArea(m, lists[i], m.GetVertex));
            return result;
        }

        static void AssertMeasured(DMesh3 input, DMesh3 result, Remesher r, int groups)
        {
            var before = Measure(input, groups);
            var after = Measure(result, groups);
            int lost = 0;
            double volume = 1, area = 1;
            for (int i = 0; i < groups; ++i) {
                double ratio = before[i].Closed ? after[i].VolumeArea.x / before[i].VolumeArea.x : after[i].VolumeArea.y / before[i].VolumeArea.y;
                if (Math.Abs(ratio - 1) > RemeshLoss.MaxVolumeChange) lost++;
                if (before[i].Closed) { if (Math.Abs(ratio - 1) > Math.Abs(volume - 1)) volume = ratio; }
                else if (Math.Abs(ratio - 1) > Math.Abs(area - 1)) area = ratio;
            }
            Assert.Equal(lost, r.PartsLost);
            Assert.Equal(volume, r.WorstPartVolumeRatio, 9);
            Assert.Equal(area, r.WorstPartAreaRatio, 9);
        }

        static T Setup<T>(T r, double edge) where T : Remesher
        {
            r.SmoothSpeedT = 0.5;
            r.KeepNarrowGaps = false;       // (so that the plate is eaten)
            r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(r.Mesh)));
            r.SetTargetEdgeLength(edge);
            return r;
        }

        static void Passes(Remesher r, int n) { for (int k = 0; k < n; ++k) r.BasicRemeshPass(); }

        const int SceneParts = 11;

        [Theory]
        [InlineData(0.1, false)]
        [InlineData(0.2, false)]
        [InlineData(0.4, false)]
        [InlineData(0.2, true)]
        public void EachPartIsMeasured_AfterEachPass(double edge, bool checkedPasses)
        {
            DMesh3 input = Scene(), m = new DMesh3(input);
            Remesher r = Setup(new Remesher(m), edge);
            r.PreventSelfIntersections = r.CheckedPasses = checkedPasses;
            Assert.Equal(0, r.PartsLost);
            Assert.True(double.IsNaN(r.WorstPartVolumeRatio) && double.IsNaN(r.WorstPartAreaRatio));
            for (int k = 0; k < 6; ++k) {
                Passes(r, 1);
                AssertMeasured(input, m, r, SceneParts);
            }
            Assert.True(r.PartsLost > 0);
            Assert.False(r.LostVolume);         // (the numbers for the whole mesh do not show it)
            Assert.Equal(0, r.PartsNotMeasured);
        }

        // a block of 12 triangles is split into thousands, with the vertex ids that the collapses of a dense ball set free: they must count for the block
        [Fact]
        public void ReusedVertexIds_BelongToTheNewPart()
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 0.3, EdgeVertices = 25 }.Generate().MakeDMesh();
            DMesh3 input = Together(ball, Box(new Vector3d(4, 0, 0), new Vector3d(3, 3, 3), 2)), m = new DMesh3(input);
            Remesher r = Setup(new Remesher(m), 0.2);
            for (int k = 0; k < 6; ++k) {
                Passes(r, 1);
                var a = Measure(input, 2); var b = Measure(m, 2);
                double first = b[0].VolumeArea.x / a[0].VolumeArea.x, second = b[1].VolumeArea.x / a[1].VolumeArea.x;
                Assert.Equal(Math.Abs(first - 1) > Math.Abs(second - 1) ? first : second, r.WorstPartVolumeRatio, 9);
                Assert.Equal(0, r.PartsLost);
            }
        }

        // blocks in a row that share a corner vertex: a collapse there can leave a vertex of one block in the next one
        [Theory]
        [InlineData(0.4)]
        [InlineData(0.7)]
        [InlineData(1.0)]
        public void PartsThatShareAVertex(double edge)
        {
            const int Blocks = 12;
            var input = new DMesh3();
            input.EnableTriangleGroups();
            var ids = new Dictionary<Vector3d, int>();
            for (int i = 0; i < Blocks; ++i) {
                DMesh3 block = Box((i + 0.5) * Vector3d.One, Vector3d.One, 5);
                var map = new int[block.MaxVertexID];
                foreach (int v in block.VertexIndices()) {
                    Vector3d p = block.GetVertex(v);
                    var key = new Vector3d(Math.Round(p.x, 3), Math.Round(p.y, 3), Math.Round(p.z, 3));
                    if (ids.TryGetValue(key, out map[v]) == false)
                        ids[key] = map[v] = input.AppendVertex(key);
                }
                foreach (Index3i t in block.Triangles())
                    input.AppendTriangle(map[t.a], map[t.b], map[t.c], i);
            }
            DMesh3 m = new DMesh3(input);
            Remesher r = Setup(new Remesher(m), edge);
            var before = Measure(input, Blocks);
            for (int k = 0; k < 6; ++k) {
                Passes(r, 1);
                var after = Measure(m, Blocks);
                double worst = 1;
                for (int i = 0; i < Blocks; ++i) {
                    double ratio = after[i].VolumeArea.x / before[i].VolumeArea.x;
                    if (Math.Abs(ratio - 1) > Math.Abs(worst - 1)) worst = ratio;
                }
                Assert.Equal(worst, r.WorstPartVolumeRatio, 9);
            }
        }

        [Fact]
        public void OnlyOpenParts()
        {
            DMesh3 input = Together(Sheet(Vector3d.Zero, 2, 9), HalfRing(new Vector3d(3, 0, 0), 0.05, 0.1, 12)), m = new DMesh3(input);
            Remesher r = Setup(new Remesher(m), 0.3);
            r.KeepOpenBorders = false;
            for (int k = 0; k < 4; ++k) {
                Passes(r, 1);
                Assert.True(double.IsNaN(r.WorstPartVolumeRatio));
                var a = Measure(input, 2); var b = Measure(m, 2);
                double sheet = b[0].VolumeArea.y / a[0].VolumeArea.y, ring = b[1].VolumeArea.y / a[1].VolumeArea.y;
                Assert.Equal(Math.Abs(ring - 1) > Math.Abs(sheet - 1) ? ring : sheet, r.WorstPartAreaRatio, 9);
                Assert.Equal((Math.Abs(ring - 1) > 0.25 ? 1 : 0) + (Math.Abs(sheet - 1) > 0.25 ? 1 : 0), r.PartsLost);
            }
            Assert.True(r.PartsLost > 0);
        }

        [Fact]
        public void NothingLost_IsZero()
        {
            DMesh3 input = Scene(), m = new DMesh3(input);
            Remesher r = Setup(new Remesher(m), 0.05);
            r.KeepNarrowGaps = true;
            MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            Passes(r, 2);
            Assert.Equal(0, r.PartsLost);
            Assert.InRange(r.WorstPartVolumeRatio, 0.9, 1.1);
            Assert.InRange(r.WorstPartAreaRatio, 0.9, 1.1);
        }

        // its split passes and the projection at the end change the mesh outside of the guarded passes, in a second run also between them
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RemesherPro(bool sharpEdges)
        {
            DMesh3 input = Scene(), m = new DMesh3(input);
            RemesherPro r = Setup(new RemesherPro(m), 0.3);
            foreach (double edge in new[] { 0.3, 0.2 }) {
                r.SetTargetEdgeLength(edge);
                if (sharpEdges) r.SharpEdgeReprojectionRemesh(5, 3);
                else r.FastestRemesh(6);
                AssertMeasured(input, m, r, SceneParts);
            }
            Assert.True(r.PartsLost > 0);
        }

        // one part turns inside out: held, or the pass undone if it is the only one, the numbers are those of the mesh that is there
        [Fact]
        public void HeldPartsAndUndonePasses()
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh(), input = Together(ball, Box(new Vector3d(4, 0, 0), new Vector3d(1, 1, 0.02), 13));
            DMesh3 m = new DMesh3(input);
            Remesher r = Setup(new Remesher(m), 0.1);
            r.SmoothSpeedT = 1; r.MinTriangleQuality = 0; r.SetProjectionTarget(null);
            r.CustomSmoothF = (mesh, v, t) => mesh.GetVertex(v).x < 2 ? -0.5 * mesh.GetVertex(v) : MeshUtil.UniformSmooth(mesh, v, 0.5);
            for (int k = 0; k < 5; ++k) {
                Passes(r, 1);
                AssertClosed(input, m, r);
            }
            Assert.Equal((1, 1), (r.InvertingPartsHeld, r.PartsLost));

            DMesh3 alone = Together(ball);
            Remesher u = Setup(new Remesher(alone), 0.1);
            u.SmoothSpeedT = 1; u.MinTriangleQuality = 0; u.SetProjectionTarget(null); u.CustomSmoothF = r.CustomSmoothF;
            Passes(u, 2);
            Assert.Equal(2, u.InvertingPassesRejected);
            Assert.Equal(1.0, u.WorstPartVolumeRatio);
            Assert.Equal(0, u.PartsLost);

            static void AssertClosed(DMesh3 a, DMesh3 b, Remesher q)
            {
                double plate = Measure(b, 2)[1].VolumeArea.x / Measure(a, 2)[1].VolumeArea.x, first = Measure(b, 2)[0].VolumeArea.x / Measure(a, 2)[0].VolumeArea.x;
                Assert.Equal(Math.Abs(plate - 1) > Math.Abs(first - 1) ? plate : first, q.WorstPartVolumeRatio, 9);
            }
        }

        // what is lost stays counted when the caller changes the mesh afterwards, also when the ids change
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ChangeByTheCaller_KeepsWhatWasLost(bool compact)
        {
            DMesh3 m = Scene();
            Remesher r = Setup(new Remesher(m), 0.2);
            Passes(r, 6);
            int lost = r.PartsLost;
            double volume = r.WorstPartVolumeRatio;
            Assert.True(lost > 0);
            if (compact) m.CompactInPlace();
            else MeshTransforms.Scale(m, 0.5);
            Assert.Equal((lost, volume), (r.PartsLost, r.WorstPartVolumeRatio));
            Assert.False(double.IsNaN(r.OpenAreaRatio));      // (reading it measures the changed mesh, which must not count as a pass)
            r.SetTargetEdgeLength(1e-3); r.EnableSplits = r.EnableSmoothing = false; r.SetProjectionTarget(null);
            Passes(r, 1);           // (does nothing)
            Assert.Equal((lost, volume), (r.PartsLost, r.WorstPartVolumeRatio));
        }

        // new normals, colors or groups between the passes move nothing: a part that loses a little in each pass is still counted
        [Fact]
        public void NewNormalsBetweenPasses_ChangeNothing()
        {
            DMesh3 a = Scene(), b = new DMesh3(a);
            Remesher r = Setup(new Remesher(a), 0.2), q = Setup(new Remesher(b), 0.2);
            for (int k = 0; k < 6; ++k) {
                Passes(r, 1);
                Passes(q, 1);
                MeshNormals.QuickCompute(b);
                b.SetTriangleGroup(b.TriangleIndices().First(), b.GetTriangleGroup(b.TriangleIndices().First()));
                Assert.Equal((r.PartsLost, r.WorstPartVolumeRatio, r.WorstPartAreaRatio, r.PartsNotMeasured), (q.PartsLost, q.WorstPartVolumeRatio, q.WorstPartAreaRatio, q.PartsNotMeasured));
            }
            Assert.True(r.PartsLost > 0);
        }

        // a change of size by the caller is no loss, also where split passes or the projection at the end of RemesherPro come first; a part without a volume is counted once
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void ScaledByTheCaller_IsNoLoss(int first)
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One, 5), flat = Box(Vector3d.Zero, Vector3d.One, 4);
            MeshTransforms.PerVertexTransform(flat, v => new Vector3d(v.x + 3, v.y, 0.3 * v.x + 0.7 * v.y));
            new MeshEditor(m).AppendMesh(flat);
            var r = new RemesherPro(m) { EnableSmoothing = false };
            r.SetTargetEdgeLength(0.25);
            r.RemeshIteration();
            Assert.Equal((0, 1), (r.PartsLost, r.PartsNotMeasured));
            for (int k = 0; k < 2; ++k) {
                MeshTransforms.Scale(m, 0.5);
                r.SetTargetEdgeLength(0.125 * Math.Pow(0.5, k));
                r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
                if (first == 1) r.FastSplitIteration();
                if (first == 2) r.SharpEdgeReprojectionRemesh(0, 1, false);
                r.RemeshIteration();
                Assert.Equal((0, 1), (r.PartsLost, r.PartsNotMeasured));
                Assert.InRange(r.WorstPartVolumeRatio, 0.9, 1.1);
            }
        }

        // the projection at the end of SharpEdgeReprojectionRemesh moves a mesh without a closed part too. This part grows: that is a change as well
        [Fact]
        public void OpenPartThatGrowsInTheLastProjection()
        {
            DMesh3 m = Sheet(Vector3d.Zero, 1, 13);
            m.EnableTriangleGroups();
            foreach (int t in m.TriangleIndices()) m.SetTriangleGroup(t, 0);
            DMesh3 input = new DMesh3(m);
            var r = new RemesherPro(m) { EnableSmoothing = false, KeepOpenBorders = false };
            r.SetTargetEdgeLength(0.1);
            r.SetProjectionTarget(new Scaled() { Factor = 1.2 });
            r.ProjectionMode = Remesher.TargetProjectionMode.NoProjection;
            r.SharpEdgeReprojectionRemesh(1, 3, false);
            double ratio = Measure(m, 1)[0].VolumeArea.y / Measure(input, 1)[0].VolumeArea.y;
            Assert.True(ratio > 1.25, ratio.ToString());
            Assert.Equal(ratio, r.WorstPartAreaRatio, 9);
            Assert.Equal(r.OpenAreaRatio, r.WorstPartAreaRatio, 9);
            Assert.Equal(1, r.PartsLost);
        }

        sealed class Scaled : IOrientedProjectionTarget
        {
            public double Factor;
            public Vector3d Project(Vector3d p, int id = -1) => Factor * p;
            public Vector3d Project(Vector3d p, out Vector3d normal, int id = -1) { normal = Vector3d.AxisY; return Factor * p; }
        }

        // CheckedPasses repeats a pass from the state before it: what was lost before such a change is added once
        [Fact]
        public void ChangeByTheCaller_BeforeARepeatedPass()
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 0.06, EdgeVertices = 8 }.Generate().MakeDMesh();
            DMesh3 m = Together(Box(new Vector3d(3, 0, 0), new Vector3d(1, 1, 0.02), 13), ball);
            Remesher r = Setup(new Remesher(m), 0.1);
            r.PreventSelfIntersections = r.CheckedPasses = true;
            int lost = 0;
            bool repeatedWithLoss = false;
            for (int k = 0; k < 8; ++k) {
                MeshTransforms.Translate(m, Vector3d.AxisY);
                r.SetProjectionTarget(MeshProjectionTarget.Auto(new DMesh3(m)));
                var before = Measure(m, 2);
                int lostBefore = lost, repeated = r.PassesRepeated;
                Passes(r, 1);
                var after = Measure(m, 2);
                for (int i = 0; i < 2; ++i)
                    if (Math.Abs(after[i].VolumeArea.x / before[i].VolumeArea.x - 1) > RemeshLoss.MaxVolumeChange) lost++;
                Assert.Equal(lost, r.PartsLost);
                repeatedWithLoss |= lostBefore > 0 && r.PassesRepeated > repeated;
            }
            Assert.True(repeatedWithLoss);
        }

        [Fact]
        public void CancelledPass_KeepsTheNumbersOfTheLastFullOne()
        {
            foreach (bool checkedPasses in new[] { false, true }) {
                DMesh3 input = Scene(), m = new DMesh3(input);
                Remesher r = Setup(new Remesher(m), 0.2);
                r.PreventSelfIntersections = r.CheckedPasses = checkedPasses;
                Passes(r, 6);
                var before = (r.PartsLost, r.WorstPartVolumeRatio, r.WorstPartAreaRatio);
                int asked = 0;
                r.Progress = new ProgressCancel(() => ++asked > 20);
                Passes(r, 1);
                Assert.True(asked > 20);
                Assert.Equal(before, (r.PartsLost, r.WorstPartVolumeRatio, r.WorstPartAreaRatio));
                r.Progress = null;
                Passes(r, 1);
                Assert.True(r.PartsLost >= before.PartsLost);
                if (checkedPasses)      // (the cancelled pass was undone)
                    AssertMeasured(input, m, r, SceneParts);
            }
        }

        // parts that nothing can be said about are counted apart: a closed one without a volume, and one without a vertex of its own
        [Fact]
        public void PartsNotMeasured_AndSwitchedOff()
        {
            var m = new DMesh3(Box(Vector3d.Zero, Vector3d.One, 4));
            DMesh3 flat = Box(Vector3d.Zero, Vector3d.One, 4);
            MeshTransforms.PerVertexTransform(flat, v => new Vector3d(v.x + 3, v.y, 0.3 * v.x + 0.7 * v.y));
            new MeshEditor(m).AppendMesh(flat);
            Remesher r = Setup(new Remesher(m), 0.3);
            r.SetProjectionTarget(null); r.EnableSmoothing = false;
            Passes(r, 1);
            Assert.Equal(1, r.PartsNotMeasured);
            Assert.False(double.IsNaN(r.WorstPartVolumeRatio));

            // a small tetrahedron between four others: all its vertices are theirs too, so nothing can be told to come from it. Between three it has one of its own
            foreach (int others in new[] { 4, 3 }) {
                var tets = new DMesh3();
                Vector3d[] corner = { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) };
                void add(int a, int b, int c, int d) { tets.AppendTriangle(a, c, b); tets.AppendTriangle(a, b, d); tets.AppendTriangle(b, c, d); tets.AppendTriangle(c, a, d); }
                foreach (Vector3d p in corner) tets.AppendVertex(p);
                add(0, 1, 2, 3);
                for (int c = 0; c < others; ++c) {
                    int n = tets.MaxVertexID;
                    for (int k = 1; k < 4; ++k) tets.AppendVertex(corner[c] + 3 * (corner[c] - 0.25 * Vector3d.One) + corner[k]);
                    add(c, n, n + 1, n + 2);
                }
                Remesher t4 = new Remesher(tets) { EnableSmoothing = false, EnableCollapses = false, EnableFlips = false };
                t4.SetTargetEdgeLength(others == 3 ? 10 : 1);       // (10: nothing is split)
                Passes(t4, 2);
                Assert.Equal((0, others == 4 ? 1 : 0), (t4.PartsLost, t4.PartsNotMeasured));
                Assert.Equal(1.0, t4.WorstPartVolumeRatio, 9);
            }

            Remesher off = Setup(new Remesher(Scene()), 0.2);
            off.RejectInvertingPasses = false;
            Passes(off, 6);
            Assert.Equal((0, 0), (off.PartsLost, off.PartsNotMeasured));
            Assert.True(double.IsNaN(off.WorstPartVolumeRatio) && double.IsNaN(off.WorstPartAreaRatio));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void SameUnderSimilarity(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Scene(), b = Invariance.Transformed(a, s);
            Remesher r = Setup(new Remesher(a), 0.2), q = Setup(new Remesher(b), s.ApplyLength(0.2));
            Passes(r, 5); Passes(q, 5);
            Assert.True(r.PartsLost > 0);
            if (s.IsExact)
                Assert.Equal((r.PartsLost, r.WorstPartVolumeRatio, r.WorstPartAreaRatio), (q.PartsLost, q.WorstPartVolumeRatio, q.WorstPartAreaRatio));
            else {
                Assert.Equal(r.PartsLost, q.PartsLost);
                Assert.Equal(r.WorstPartVolumeRatio, q.WorstPartVolumeRatio, 1);
            }
        }
    }
}
