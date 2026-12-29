using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using g3;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using Tree = g3.ExactMeshBoolean.AntipodalTree;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The groups of loops in the tree of the open winding (#4548, docs/internal/design/EXACT_BOOLEAN_ANTIPODAL_HIERARCHICAL.md section 4c): an open mesh of many loose patches has
    /// thousands of boundary loops, and each was visited for every piece. What the tree says must stay within its bound of the full sum, and the boolean must stay the same mesh
    /// </summary>
    [Collection("AntipodalLibmPerturbation")]
    public class AntipodalTreeLoopGroupTests
    {
        const double Grid = 1048576;

        // small loops of 3 to 9 corners all over a ball or a flat plate, on the grid as in the boolean; open: a few chains without an end too
        static Vector3d[] Loops(Random r, int count, bool plate, int open = 0)
        {
            var segs = new List<Vector3d>();
            Func<Vector3d, Vector3d> grid = p => new Vector3d(Math.Round(p.x * Grid), Math.Round(p.y * Grid), Math.Round(p.z * Grid));
            for (int l = 0; l < count + open; ++l) {
                Vector3d c = plate ? new Vector3d(r.NextDouble() * 2 - 1, r.NextDouble() * 2 - 1, 0) : ExactMeshBooleanTestsAntipodalTree.RandomUnit(r);
                Vector3d n = plate ? Vector3d.AxisZ : c, u = n.Cross(new Vector3d(.3, .5, .7)).Normalized, v = n.Cross(u);
                int k = 3 + r.Next(7);
                double size = 0.01 + 0.04 * r.NextDouble(), turn = 6 * r.NextDouble();
                Vector3d[] at = Enumerable.Range(0, k).Select(i => grid(c + size * (Math.Cos(turn + 6.283185307179586 * i / k) * u + Math.Sin(turn + 6.283185307179586 * i / k) * v) + 0.1 * size * r.NextDouble() * n)).ToArray();
                for (int i = 0; i < (l < count ? k : k - 1); ++i) {
                    segs.Add(at[i]);
                    segs.Add(at[(i + 1) % k]);
                }
            }
            return segs.ToArray();
        }

        // the loops (root nodes of chains) below a node
        static List<int> Below(Tree t, int k)
        {
            var found = new List<int>();
            var stack = new Stack<int>();
            stack.Push(k);
            while (stack.Count > 0) {
                int n = stack.Pop();
                if (t.Group[n]) {
                    stack.Push(t.Right[n]);
                    stack.Push(t.Left[n]);
                } else
                    found.Add(n);
            }
            return found;
        }

        static Vector3d Centre(Tree t, int k) { return new Vector3d(t.Cx[k], t.Cy[k], t.Cz[k]); }

        /// <summary> one root above all loops, every loop below it once; an open chain is a root of its own; a single loop gets no group </summary>
        [Fact]
        public void EveryLoop_IsInTheGroupsOnce()
        {
            Vector3d[] g = Loops(new Random(4548), 300, false, 4);
            Tree t = Tree.Build(g);
            Assert.Equal(5, t.Roots.Length);
            Assert.Equal(1, t.Roots.Count(k => t.Group[k]));
            List<int> loops = Below(t, t.Roots.Single(k => t.Group[k]));
            Assert.Equal(300, loops.Count);
            // (every segment is below one root)
            int[] all = loops.Concat(t.Roots.Where(k => t.Group[k] == false)).SelectMany(k => Enumerable.Range(t.Lo[k], t.Hi[k] - t.Lo[k])).OrderBy(q => q).ToArray();
            Assert.Equal(Enumerable.Range(0, g.Length / 2), all);
            Assert.DoesNotContain(true, Tree.Build(Loops(new Random(1), 1, false, 3)).Group);
            // (a chain that ends straight above its start is open)
            foreach (Vector3d up in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }) {
                Vector3d p = new Vector3d(9, 9, 9) * Grid, q = p + new Vector3d(1, 2, 3) * 1024;
                t = Tree.Build(g.Concat(new[] { p, q, q, p + 512 * up }).ToArray());
                Assert.Equal(6, t.Roots.Length);
            }
        }

        /// <summary> one small loop at the rim of its group and 40 tiny ones that hold the centre near 0: the whole area sits at the largest distance, and the value is off by 0.56 to 0.97 of
        /// its bound (from the review of PR 4589: with half the remainder, or d instead of d - r, the value is outside) </summary>
        [Fact]
        public void TheRemainder_IsNearlyReached()
        {
            var segs = new List<Vector3d>();
            Action<double, double, double> loop = (x, y, h) => {
                Vector3d[] c = { new Vector3d(x, y - h, -h), new Vector3d(x, y + h, -h), new Vector3d(x, y + h, h), new Vector3d(x, y - h, h) };
                for (int i = 0; i < 4; ++i) { segs.Add(c[i] * Grid); segs.Add(c[(i + 1) % 4] * Grid); }
            };
            loop(1, 0, 1.0 / 64);
            for (int i = 0; i < 40; ++i)
                loop(0, (i - 19.5) / 1024, 1.0 / 16384);
            Vector3d[] g = segs.ToArray();
            Tree t = Tree.Build(g);
            foreach (double d in new[] { 3.0, 4, 10, 100 }) {
                var p = new Vector3d(d * Grid, 0, 0);
                var x1 = new Vector3d(0, 0.6, 0.8);
                Assert.Equal(0, ExactMeshBoolean.antipodal_value(p, p.x, x1, 0, g, out double wf, out double bf, out _, 0, 0, 1e-6));
                Assert.Equal(0, ExactMeshBoolean.antipodal_tree_value(p, p.x, x1, 0, g, t, 0.35, 0, 0, out double wh, out double bh, out _));
                Assert.InRange(Math.Abs(wh - wf) / (bh + bf), 0.5, 1);
            }
        }

        /// <summary> what a group stores bounds its loops: the ball, the areas, the lengths, the moment; and halves are halves, so the tree is not deep </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AGroup_BoundsItsLoops(bool plate)
        {
            Vector3d[] g = Loops(new Random(77), 200, plate);
            Tree t = Tree.Build(g);
            int groups = 0;
            for (int k = 0; k < t.R.Length; ++k) {
                if (t.Group[k] == false)
                    continue;
                ++groups;
                List<int> loops = Below(t, k);
                Vector3d c = Centre(t, k);
                double far = 0, moment = 0, area = 0, length = 0, l1 = 0;
                int count = 0;
                foreach (int l in loops) {
                    double own = (Centre(t, l) - c).Length;
                    for (int q = t.Lo[l]; q < t.Hi[l]; ++q)
                        own = Math.Max(own, (g[t.Seg[q]] - c).Length);
                    far = Math.Max(far, own);
                    moment += t.AAbs[l] * own;
                    area += t.AAbs[l];
                    length += t.Len[l];
                    l1 = Math.Max(l1, t.M1[l]);
                    count += t.Hi[l] - t.Lo[l];
                }
                Assert.InRange(t.R[k], far, far * (1 + 1e-12));
                Assert.InRange(t.Mom[k], moment, moment * (1 + 1e-12));
                Assert.InRange(t.AAbs[k], area, area * (1 + 1e-12));
                Assert.InRange(t.Len[k], length, length * (1 + 1e-12));
                Assert.Equal(l1, t.M1[k]);
                Assert.Equal(count, t.Hi[k] - t.Lo[k]);
                Assert.InRange(Below(t, t.Left[k]).Count - Below(t, t.Right[k]).Count, -1, 0);
            }
            Assert.Equal(199, groups);
        }

        /// <summary> the vector area of a group against the exact one (about any point: the loops are closed), within its error </summary>
        [Fact]
        public void TheVectorArea_IsWithinItsError()
        {
            Vector3d[] g = Loops(new Random(5), 400, false);
            Tree t = Tree.Build(g);
            for (int k = 0; k < t.R.Length; ++k) {
                if (t.Group[k] == false)
                    continue;
                var twice = new BigInteger[3];
                foreach (int l in Below(t, k))
                    for (int q = t.Lo[l]; q < t.Hi[l]; ++q) {
                        BigInteger[] a = Whole(g[t.Seg[q]]), b = Whole(g[t.Seg[q] + 1]);
                        for (int i = 0; i < 3; ++i)
                            twice[i] += a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3];
                    }
                double[] va = { t.Vx[k], t.Vy[k], t.Vz[k] };
                for (int i = 0; i < 3; ++i)
                    Assert.InRange(Math.Abs(va[i] - (double)twice[i] / 2), 0, t.VaErr[k]);
            }
        }

        static BigInteger[] Whole(Vector3d p) { return new[] { new BigInteger(p.x), new BigInteger(p.y), new BigInteger(p.z) }; }

        /// <summary> the value within its bound of the full sum, and where the tree decides, the same side of the threshold; also at the opening angle of 0.6, where groups carry more of the sum </summary>
        [Theory]
        [InlineData(false, 0.35)]
        [InlineData(true, 0.35)]
        [InlineData(false, 0.6)]
        [InlineData(true, 0.6)]
        public void TheValue_IsWithinItsBoundOfTheFullSum(bool plate, double theta)
        {
            var r = new Random(4549);
            int admitted = 0, decided = 0;
            double worst = 0;
            for (int trial = 0; trial < 6; ++trial) {
                Vector3d[] g = Loops(r, 150 + r.Next(300), plate, trial % 2 * 3);
                Tree t = Tree.Build(g);
                for (int q = 0; q < 200; ++q) {
                    Vector3d p = (q % 4 != 3 ? new Vector3d(r.NextDouble() * 5 - 2.5, r.NextDouble() * 5 - 2.5, r.NextDouble() * 3 - 1.5) * Grid
                        : g[2 * r.Next(g.Length / 2)] + ExactMeshBooleanTestsAntipodalTree.RandomUnit(r) * (Math.Pow(10, -1 - 3 * r.NextDouble()) * Grid));
                    Vector3d x1 = ExactMeshBooleanTestsAntipodalTree.RandomUnit(r);
                    double pm = Math.Abs(p.x) + Math.Abs(p.y) + Math.Abs(p.z);
                    int sf = ExactMeshBoolean.antipodal_value(p, pm, x1, 0, g, out double wf, out double bf, out _, 0, 0, 1e-6);
                    int sh = ExactMeshBoolean.antipodal_tree_value(p, pm, x1, 0, g, t, theta, 0, 0, out double wh, out double bh, out double fb);
                    if (sh != 0 || fb > 0.999e-6)
                        continue;
                    ++admitted;
                    Assert.Equal(0, sf);
                    Assert.True(bf <= fb, $"full bound {bf} above {fb}");
                    Assert.True(Math.Abs(wh - wf) <= bh + bf, $"tree {wh} +- {bh}, full {wf} +- {bf}");
                    worst = Math.Max(worst, Math.Abs(wh - wf) / (bh + bf));
                    if (ExactMeshBoolean.tree_decides(wh, bh, fb)) {
                        Assert.Equal(Math.Ceiling(wf - 0.5), Math.Ceiling(wh - 0.5));
                        ++decided;
                    }
                }
            }
            Assert.True(admitted > 300 && decided > 300, $"{admitted} admitted, {decided} decided");
            // (the bound is no idle one: some values use a part of it)
            Assert.True(worst > 0.001, $"worst {worst}");
        }

        /// <summary> loops whose areas add up on one side: the remainder is then as large as it gets, and the moment must hold it. Against the full sum with the bound of the roundings alone </summary>
        [Fact]
        public void TheRemainder_HoldsForLoopsAtTheRimOfTheirGroup()
        {
            double worst = 0;
            foreach (double d in new[] { 40.0, 80, 200, 1000 }) {
                // two loops at +-1 along x, seen along x, equal in area and direction
                var segs = new List<Vector3d>();
                foreach (double at in new[] { -1.0, 1.0 }) {
                    Vector3d[] c = { new Vector3d(at, -.5, -.5), new Vector3d(at, .5, -.5), new Vector3d(at, .5, .5), new Vector3d(at, -.5, .5) };
                    for (int i = 0; i < 4; ++i) { segs.Add(c[i] * Grid); segs.Add(c[(i + 1) % 4] * Grid); }
                }
                Vector3d[] g = segs.ToArray();
                Tree t = Tree.Build(g);
                var p = new Vector3d(d * Grid, 0, 0);
                var x1 = new Vector3d(0, 0.6, 0.8);
                Assert.Equal(0, ExactMeshBoolean.antipodal_value(p, p.x, x1, 0, g, out double wf, out double bf, out _, 0, 0, 1e-6));
                Assert.Equal(0, ExactMeshBoolean.antipodal_tree_value(p, p.x, x1, 0, g, t, 0.35, 0, 0, out double wh, out double bh, out _));
                Assert.InRange(Math.Abs(wh - wf), 0, bh + bf);
                worst = Math.Max(worst, Math.Abs(wh - wf) / bh);
            }
            Assert.True(worst > 0.01, "worst " + worst);
        }

        /// <summary> a loose patch per triangle, each shrunk a little: as many loops as triangles </summary>
        internal static DMesh3 Loose(int edgeVertices, double shrink)
        {
            DMesh3 ball = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = edgeVertices }.Generate().MakeDMesh(), m = new DMesh3();
            foreach (int t in ball.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                ball.GetTriVertices(t, ref a, ref b, ref c);
                Vector3d mid = (a + b + c) / 3;
                m.AppendTriangle(m.AppendVertex(mid + (a - mid) * shrink), m.AppendVertex(mid + (b - mid) * shrink), m.AppendVertex(mid + (c - mid) * shrink));
            }
            return m;
        }

        static ExactMeshBoolean Run(double scale, bool tree, bool verify = false)
        {
            DMesh3 a = Loose(10, 0.97), b = Loose(9, 0.96);
            MeshTransforms.Translate(b, new Vector3d(0.6, 0.3, 0.2));
            foreach (DMesh3 m in new[] { a, b })
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, m.GetVertex(v) * scale);
            var op = new ExactMeshBoolean(a, b, Ops.Union) { AllowOpenMeshes = true, AntipodalHierarchical = tree, VerifyTracedOpenWinding = verify };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.Result.TriangleCount > 0 && op.Result.CheckValidity(eFailMode: FailMode.ReturnOnly) && Invariance.AllFinite(op.Result));
            return op;
        }

        /// <summary> the boolean of two balls of loose triangles: the same mesh as with the full sum, on one thread, again on one instance, and at 2^k scales </summary>
        [Fact]
        public void ABooleanOfLoosePatches_IsTheSame()
        {
            ExactMeshBoolean full = Run(1, false), on = Run(1, true, true);
            Assert.Equal("", Invariance.Difference(full.Result, on.Result));
            Assert.Equal(full.Counts["antipodal_undecided"], on.Counts["antipodal_undecided"]);
            // (the tree decides most: without the groups' bound it would hand over to the full sum)
            Assert.True(on.Counts["antipodal_hierarchical"] > 4 * on.Counts["antipodal_hierarchical_fallbacks"], on.Counts["antipodal_hierarchical"] + " by the tree, " + on.Counts["antipodal_hierarchical_fallbacks"] + " not");
        }

        /// <summary> an open box with a knot in an open box inside a ball of loose triangles: the seeds of the early cull see the loose triangles from a distance where the tree's bound decides how far a seed reaches </summary>
        static ExactMeshBoolean RunCull(double scale, bool tree)
        {
            ExactMeshBooleanTestsOpenRegionCull.BuildR1Scene(true, out DMesh3 a, out DMesh3 b);
            DMesh3 loose = Loose(5, 0.3);
            Vector3d c = b.CachedBounds.Center;
            double r = 2.64 * b.CachedBounds.DiagonalLength / 2;
            b = new DMesh3(b);
            foreach (int t in loose.TriangleIndices()) {
                Index3i q = loose.GetTriangle(t);
                b.AppendTriangle(b.AppendVertex(c + r * loose.GetVertex(q.a)), b.AppendVertex(c + r * loose.GetVertex(q.b)), b.AppendVertex(c + r * loose.GetVertex(q.c)));
            }
            foreach (DMesh3 m in new[] { a, b })
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, m.GetVertex(v) * scale);
            var op = new ExactMeshBoolean(a, b, Ops.Union) { AllowOpenMeshes = true, AntipodalHierarchical = tree, AntipodalTreeMinSegments = 4 };
            Assert.True(op.Compute(), op.Error);
            Assert.True(op.Result.CheckValidity(eFailMode: FailMode.ReturnOnly) && Invariance.AllFinite(op.Result));
            return op;
        }

        /// <summary> which triangles are dropped before the cut does not depend on the tree (with the tree's bound 64 instead of 119 were, and on a web model the result had other triangles, #4548) </summary>
        [Fact]
        public void TheEarlyCull_DoesNotDependOnTheTree()
        {
            ExactMeshBoolean full = RunCull(1, false), on = RunCull(1, true);
            Assert.True(on.Counts["antipodal_hierarchical"] > 0);
            Assert.True(full.OpenRegionCulled > 64, "culled " + full.OpenRegionCulled);
            Assert.Equal(full.OpenRegionCulled, on.OpenRegionCulled);
            Assert.Equal(full.OpenRegionCullEvaluations, on.OpenRegionCullEvaluations);
            Assert.Equal("", Invariance.Difference(full.Result, on.Result));
            foreach (double s in new[] { 1024.0, 1.0 / 4096 }) {
                ExactMeshBoolean scaled = RunCull(s, true);
                Assert.Equal(on.OpenRegionCulled, scaled.OpenRegionCulled);
                Assert.Equal("", BooleanFuzzCheck.SameBits(on.Result, scaled.Result, s));
            }
        }

        /// <summary> the limit on a node's remainder follows the number of segments </summary>
        [Fact]
        public void TheLimitOnTheRemainder_FollowsTheNumberOfSegments()
        {
            Assert.Equal(1e-2, Tree.Build(Triangles(Tree.ManySegments / 3 - 1)).MaxRemainder);
            Assert.Equal(3e-3, Tree.Build(Triangles(Tree.ManySegments / 3)).MaxRemainder);
        }

        static Vector3d[] Triangles(int count)
        {
            var segs = new List<Vector3d>();
            for (int i = 0; i < count; ++i) {
                Vector3d[] c = { new Vector3d(100 * i, 0, 0), new Vector3d(100 * i + 20, 0, 0), new Vector3d(100 * i + 10, 30, 0) };
                for (int k = 0; k < 3; ++k) { segs.Add(c[k]); segs.Add(c[(k + 1) % 3]); }
            }
            return segs.ToArray();
        }

        /// <summary> on one thread, again on one instance and at 2^k scales: the same mesh, and the tree decides the same evaluations </summary>
        [Fact]
        public void ABooleanOfLoosePatches_Repeats()
        {
            ExactMeshBoolean on = Run(1, true);
            DMesh3 first = on.Result;
            Assert.True(on.Compute());
            Assert.Equal("", Invariance.Difference(first, on.Result));
            gParallel.SerialOnThisThread = true;
            try {
                Assert.Equal("", Invariance.Difference(first, Run(1, true).Result));
            } finally {
                gParallel.SerialOnThisThread = false;
            }
            foreach (double s in new[] { 1024.0, 1.0 / 4096 }) {
                ExactMeshBoolean scaled = Run(s, true);
                Assert.Equal(on.Counts["antipodal_hierarchical"], scaled.Counts["antipodal_hierarchical"]);
                Assert.Equal("", BooleanFuzzCheck.SameBits(first, scaled.Result, s));
            }
        }

        /// <summary> loops with equal centres along the axis of the cut are ordered by their id: halves of a grid of equal loops are the same whatever a sort does with ties </summary>
        [Fact]
        public void TheGroups_DoNotDependOnTheOrderOfTheSort()
        {
            var segs = new List<Vector3d>();
            for (int i = 0; i < 5; ++i)
                for (int j = 0; j < 31; ++j) {
                    Vector3d[] c = { new Vector3d(100 * i, 90 * j, 0), new Vector3d(100 * i + 20, 90 * j, 0), new Vector3d(100 * i + 10, 90 * j + 30, 0) };
                    for (int k = 0; k < 3; ++k) { segs.Add(c[k]); segs.Add(c[(k + 1) % 3]); }
                }
            Tree t = Tree.Build(segs.ToArray());
            for (int k = 0; k < t.R.Length; ++k) {
                if (t.Group[k] == false)
                    continue;
                List<int> low = Below(t, t.Left[k]), high = Below(t, t.Right[k]);
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int l in low.Concat(high))
                    box.Contain(Centre(t, l));
                double[] key = box.Width >= box.Height ? t.Cx : t.Cy;
                Assert.All(low, x => Assert.All(high, y => Assert.True(key[x] < key[y] || (key[x] == key[y] && x < y))));
            }
        }
    }
}
