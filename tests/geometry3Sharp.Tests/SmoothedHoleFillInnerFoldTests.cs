using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4329: the remeshing can leave a triangle folded over its neighbours inside the fill. The crossing test saw it or not, depending on the last digits of the corners
    public class SmoothedHoleFillInnerFoldTests
    {
        static void Box(DMesh3 m, Vector3d center, Vector3d extents)
        {
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(center, extents) }.Generate().MakeDMesh());
        }

        // a tube of 12 sides, closed below, with a box on its open rim. seed: the corners are moved by at most one last digit
        static DMesh3 Tube(int rows, int seed)
        {
            const int n = 12;
            var random = new Random(seed);
            double Moved(double x) => seed == 0 ? x : x * (1 + random.Next(-1, 2) * 2.3e-16);
            double[] c = Enumerable.Range(0, n).Select(i => Moved(Math.Cos(2 * Math.PI * i / n))).ToArray(), s = Enumerable.Range(0, n).Select(i => Moved(Math.Sin(2 * Math.PI * i / n))).ToArray();
            var m = new DMesh3();
            for (int k = 0; k < rows; ++k)
                for (int i = 0; i < n; ++i) m.AppendVertex(new Vector3d(c[i], s[i], -0.5 * k));
            int bottom = m.AppendVertex(new Vector3d(0, 0, -0.5 * (rows - 1)));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                for (int k = 0; k < (rows - 1) * n; k += n) {
                    m.AppendTriangle(k + i, k + n + i, k + n + j);
                    m.AppendTriangle(k + i, k + n + j, k + j);
                }
                m.AppendTriangle(bottom, (rows - 1) * n + j, (rows - 1) * n + i);
            }
            Box(m, new Vector3d(0, 0, 1), new Vector3d(2, 2, 1));
            return m;
        }

        static SmoothedHoleFill Fill(DMesh3 m, double scale = 1) => new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = 0.2 * scale };

        static double Bend(DMesh3 m, int e)
        {
            Index2i t = m.GetEdgeT(e);
            return Vector3d.AngleD(m.GetTriNormal(t.a), m.GetTriNormal(t.b));
        }

        static double SharpestBend(DMesh3 m, IEnumerable<int> tris)
        {
            var fill = new HashSet<int>(tris);
            return m.EdgeIndices().Where(e => { Index2i t = m.GetEdgeT(e); return fill.Contains(t.a) && fill.Contains(t.b); }).Max(e => Bend(m, e));
        }

        [Theory]
        [InlineData(8)] [InlineData(5)]
        public void TheLastDigitsDoNotDecide_AndNothingIsFolded(int rows)
        {
            for (int seed = 0; seed < 12; ++seed) {
                DMesh3 m = Tube(rows, seed);
                SmoothedHoleFill f = Fill(m);
                Assert.True(f.Apply(), $"seed {seed}");
                Assert.True(SharpestBend(m, f.FillTriangles) < 170, $"seed {seed}: {SharpestBend(m, f.FillTriangles)}");
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            }
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Tube(5, 0), b = Invariance.Transformed(a, s);
            SmoothedHoleFill fa = Fill(a), fb = Fill(b, s.Scale);
            Assert.True(fa.Apply());
            Assert.True(fb.Apply());
            Assert.True(SharpestBend(b, fb.FillTriangles) < 170);
            if (!s.IsExact) return;
            Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
            foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
        }

        // a cup of three rows of n corners with a jagged rim. narrow: 0.3 times as deep as wide
        static DMesh3 JaggedCup(int n, int seed, double jag, bool narrow)
        {
            var random = new Random(seed);
            double Part() => random.NextDouble() - 0.5;
            var rim = new List<Vector3d>();
            for (int i = 0; i < n; ++i) {
                double angle = 2 * Math.PI * (i + 0.8 * Part()) / n, r = 1 + jag * Part();
                rim.Add(new Vector3d(Math.Round(r * Math.Cos(angle), 2), Math.Round(r * Math.Sin(angle) * (narrow ? 0.3 : 1), 2), Math.Round(jag * Part(), 2)));
            }
            var m = new DMesh3();
            for (int k = 0; k < 3; ++k)
                foreach (Vector3d p in rim) m.AppendVertex(new Vector3d((1 + 0.1 * k) * p.x, (1 + 0.1 * k) * p.y, p.z - 0.5 * k));
            int bottom = m.AppendVertex(new Vector3d(0, 0, -1.5));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                for (int k = 0; k < 2 * n; k += n) {
                    m.AppendTriangle(k + i, k + n + i, k + n + j);
                    m.AppendTriangle(k + i, k + n + j, k + j);
                }
                m.AppendTriangle(bottom, 2 * n + j, 2 * n + i);
            }
            return m;
        }

        // the first six: the fill made with the asked length had up to 30 folds. The next three: the coarse fill was fine, the refined
        // one had 3 to 12 folds. The last two: the refined one was thrown away for its folds, and one 1.6 and 2.7 times too coarse returned
        [Theory]
        [InlineData(6, 14, 0.6, 0.15, false)] [InlineData(6, 18, 0.2, 0.4, true)] [InlineData(6, 18, 0.6, 0.15, true)] [InlineData(6, 24, 1, 0.4, true)]
        [InlineData(6, 22, 0.2, 0.15, false)] [InlineData(6, 43, 0.6, 0.4, true)]
        [InlineData(8, 28, 1.6, 0.2, true)] [InlineData(8, 28, 1.6, 0.3, true)] [InlineData(5, 55, 1.6, 0.3, false)]
        [InlineData(5, 31, 1, 0.3, true)] [InlineData(5, 9, 1.6, 0.3, true)]
        public void AJaggedRim_GetsAFillWithoutFolds(int n, int seed, double jag, double length, bool narrow)
        {
            DMesh3 m = JaggedCup(n, seed, jag, narrow);
            var f = new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = length };
            Assert.True(f.Apply());
            Assert.True(SharpestBend(m, f.FillTriangles) < 170, $"{SharpestBend(m, f.FillTriangles)}");
            Assert.True(f.FillEdgeLength < 1.5 * length);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // the triangles A E C, E B C, and over them A B D with A C B folded back under it: C lies inside A B D, at the given height. A flip of A B puts it right
        static DMesh3 Folded(double height, out int[] fill, double cx = 0, double cy = 0.4, bool foldedEdgeFirst = false)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(-2, 0, 0)), b = m.AppendVertex(new Vector3d(2, 0, 0)), d = m.AppendVertex(new Vector3d(0, 3, 0)),
                c = m.AppendVertex(new Vector3d(cx, cy, height)), e = m.AppendVertex(new Vector3d(0, -2, 0));
            if (foldedEdgeFirst) fill = new[] { m.AppendTriangle(a, b, d), m.AppendTriangle(a, c, b), m.AppendTriangle(a, e, c), m.AppendTriangle(e, b, c) };
            else fill = new[] { m.AppendTriangle(a, e, c), m.AppendTriangle(e, b, c), m.AppendTriangle(a, b, d), m.AppendTriangle(a, c, b) };
            Assert.DoesNotContain(-1, fill);
            return m;
        }

        [Theory]
        [InlineData(0)] [InlineData(0.01)] [InlineData(-0.01)]
        public void AFold_IsTurned(double height)
        {
            DMesh3 m = Folded(height, out int[] fill);
            Assert.True(SharpestBend(m, fill) > 170);
            Assert.Single(SmoothedHoleFill.Unfold(m, fill));
            Assert.True(SharpestBend(m, fill) < 10);
            Assert.True(m.FindEdge(2, 3) >= 0 && m.FindEdge(0, 1) < 0);
            Assert.Empty(SmoothedHoleFill.Unfold(m, fill));
        }

        // (the flip of A B cures the other two folds: A C could be flipped too, but stays)
        [Fact]
        public void NoMoreEdgesThanNeeded_AreTurned()
        {
            DMesh3 m = Folded(0, out int[] fill, 0.3, 0.4, true);
            Assert.Single(SmoothedHoleFill.Unfold(m, fill));
            Assert.True(m.FindEdge(0, 3) >= 0 && m.FindEdge(1, 3) >= 0 && m.FindEdge(2, 3) >= 0);
        }

        // two triangles A B C and B A D with C and D on the same side: only a move of A would unfold them
        [Fact]
        public void ACornerAtAnOpening_DoesNotMove()
        {
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(-1, 0, 0), new Vector3d(1, 0, 0), new Vector3d(2, 1, 0), new Vector3d(-2, 1, 0) }) m.AppendVertex(p);
            int[] fill = { m.AppendTriangle(0, 1, 2), m.AppendTriangle(1, 0, 3) };
            Assert.True(SharpestBend(m, fill) > 170);
            Vector3d[] before = m.Vertices().ToArray();
            Assert.Empty(SmoothedHoleFill.Unfold(m, fill));
            Assert.Equal(before, m.Vertices());
        }

        [Fact]
        public void OnlyFoldsInsideTheFill_AreTurned()
        {
            DMesh3 m = Folded(0, out int[] fill);
            Assert.Empty(SmoothedHoleFill.Unfold(m, fill.Take(3).ToArray()));      // (the folded triangle belongs to the mesh around)
            int[] inner = { fill[0], fill[1], fill[3] };                           // (now the other triangle at the folded edge does: C moves, the edge stays)
            Assert.Single(SmoothedHoleFill.Unfold(m, inner));
            Assert.True(SharpestBend(m, inner) < 10 && m.FindEdge(0, 1) >= 0);
            m = Folded(0.2, out fill);                                             // (a sharp bend of 153 degrees is no fold)
            Assert.InRange(SharpestBend(m, fill), 140, 165);
            Assert.Empty(SmoothedHoleFill.Unfold(m, fill));
        }

        static string[] Corners(DMesh3 m)
        {
            return m.TriangleIndices().Select(t => {
                Index3i c = m.GetTriangle(t);
                while (c.a > c.b || c.a > c.c) c = new Index3i(c.b, c.c, c.a);
                return $"{c.a} {c.b} {c.c}";
            }).OrderBy(x => x, StringComparer.Ordinal).ToArray();
        }

        // C on a side of A B D: a flip would leave a triangle without an area. C belongs to the mesh around the fill, so it doesn't move
        [Theory]
        [InlineData(1, 1.5)] [InlineData(-1, 1.5)]
        public void AFoldThatNothingCures_StaysAsItIs(double x, double y)
        {
            DMesh3 m = Folded(0, out int[] fill, x, y), before = new DMesh3(m);
            fill = new[] { fill[2], fill[3] };
            Assert.True(SharpestBend(m, fill) > 170);
            Assert.Empty(SmoothedHoleFill.Unfold(m, fill));
            Assert.True(m.FindEdge(0, 1) >= 0);
            Assert.Equal(Corners(before), Corners(m));
            Assert.Equal(before.Vertices(), m.Vertices());
        }

        // C outside of A B D: the flip leaves one fold less, and can be undone
        [Theory]
        [InlineData(2.5)] [InlineData(-2.5)]
        public void AFoldThatOnlyGetsSmaller_IsTurnedToo(double x)
        {
            DMesh3 m = Folded(0, out int[] fill, x), before = new DMesh3(m);
            fill = new[] { fill[2], fill[3] };
            int folds = m.EdgeIndices().Count(e => !m.IsBoundaryEdge(e) && Bend(m, e) > 170);
            Stack<Action> undo = SmoothedHoleFill.Unfold(m, fill);
            Assert.Single(undo);
            Assert.InRange(m.EdgeIndices().Count(e => !m.IsBoundaryEdge(e) && Bend(m, e) > 170), 1, folds - 1);
            undo.Pop()();
            Assert.Equal(Corners(before), Corners(m));
        }

        // a square with a corner V inside the fill, which lies a little outside of the square: two triangles are folded, and flips only fold others
        static DMesh3 Pleat(out int[] fill, out int v)
        {
            var m = new DMesh3();
            for (int i = 0; i < 4; ++i) m.AppendVertex(new Vector3d(i == 1 || i == 2 ? 2 : 0, i < 2 ? 0 : 2, 0));
            int w = v = m.AppendVertex(new Vector3d(-0.1, 1, 0));
            fill = Enumerable.Range(0, 4).Select(i => m.AppendTriangle(i, (i + 1) % 4, w)).ToArray();
            return m;
        }

        [Fact]
        public void ACornerBeyondItsNeighbours_MovesBetweenThem()
        {
            DMesh3 m = Pleat(out int[] fill, out int v);
            Assert.True(SharpestBend(m, fill) > 170);
            string[] before = Corners(m);
            Stack<Action> undo = SmoothedHoleFill.Unfold(m, fill);
            Assert.Single(undo);
            Assert.True(SharpestBend(m, fill) < 1);
            Assert.True(m.GetVertex(v).Distance(new Vector3d(1, 1, 0)) < 1e-12);
            Assert.Equal(before, Corners(m));
            undo.Pop()();
            Assert.Equal(new Vector3d(-0.1, 1, 0), m.GetVertex(v));
        }

        // an angle bracket with a corner V beyond it: the average of its corners lies outside too, and so V stays
        [Fact]
        public void AMoveThatDoesNotHelp_IsTakenBack()
        {
            var m = new DMesh3();
            foreach (var p in new[] { new Vector2d(0, 0), new Vector2d(4, 0), new Vector2d(4, 1), new Vector2d(1, 1), new Vector2d(1, 4), new Vector2d(0, 4), new Vector2d(-0.5, -0.5) })
                m.AppendVertex(new Vector3d(p.x, p.y, 0));
            int[] fill = Enumerable.Range(0, 6).Select(i => m.AppendTriangle(i, (i + 1) % 6, 6)).ToArray();
            Assert.True(SharpestBend(m, fill) > 170);
            SmoothedHoleFill.Unfold(m, fill);
            Assert.True(SharpestBend(m, fill) > 170);
            Assert.Equal(new Vector3d(-0.5, -0.5, 0), m.GetVertex(6));
        }

        [Fact]
        public void ACornerOfTheMeshAround_DoesNotMove()
        {
            DMesh3 m = Pleat(out int[] fill, out int v);
            Assert.Empty(SmoothedHoleFill.Unfold(m, new[] { fill[0], fill[2], fill[3] }));
            Assert.Equal(new Vector3d(-0.1, 1, 0), m.GetVertex(v));
        }

        // the turned triangles rise to C, through a small box over the flat one: the fold stays then
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void AFlipThatCutsAnotherBody_IsTakenBack(bool body)
        {
            DMesh3 m = Folded(0.006, out int[] fill);
            if (body) Box(m, new Vector3d(0, 1, 0.0044), new Vector3d(0.02, 0.02, 0.002));
            Assert.True(SmoothedHoleFill.FillIsSound(m, fill));
            var f = new SmoothedHoleFill(m, null) { FillTriangles = fill };
            f.unfold_taken_fill();
            Assert.Equal(body, m.FindEdge(0, 1) >= 0);
            Assert.True(SmoothedHoleFill.FillIsSound(m, fill));
        }

        // flat fills where the first flip, and in the other one the first move, leaves fewer folds, but makes one that was not there: that one is mended too
        [Theory]
        [InlineData("4,0 1,4 -3,2 -3,-2 1,-4 2,2 3,4 1,-3", "0,1,5 1,2,5 2,3,7 3,4,5 4,0,5 3,5,6 5,2,6 3,6,7 6,2,7")]
        [InlineData("4,0 1,4 -3,2 -3,-2 1,-4 2,-3 4,-1 3,3", "0,1,5 1,2,5 2,3,7 3,4,5 4,0,5 3,5,6 5,2,6 3,6,7 6,2,7")]
        public void AFoldMadeOnTheWay_IsPutRightToo(string corners, string triangles)
        {
            DMesh3 m = Flat(corners, triangles, out int[] fill);
            Assert.True(SharpestBend(m, fill) > 170);
            SmoothedHoleFill.Unfold(m, fill);
            Assert.True(SharpestBend(m, fill) < 1);
        }

        static DMesh3 Flat(string corners, string triangles, out int[] fill)
        {
            static int[] Numbers(string x) => x.Split(',').Select(int.Parse).ToArray();
            var m = new DMesh3();
            foreach (int[] p in corners.Split(' ').Select(Numbers)) m.AppendVertex(new Vector3d(p[0], p[1], 0));
            fill = triangles.Split(' ').Select(Numbers).Select(t => m.AppendTriangle(t[0], t[1], t[2])).ToArray();
            return m;
        }

        // three steps mend it, but a triangle stands through the fill: all of them are taken back, the last one first
        [Fact]
        public void SeveralSteps_AreTakenBackInTurn()
        {
            DMesh3 m = Flat("4,0 1,4 -3,2 -3,-2 1,-4 2,2 3,4 1,-3", "0,1,5 1,2,5 2,3,7 3,4,5 4,0,5 3,5,6 5,2,6 3,6,7 6,2,7", out int[] fill);
            m.AppendTriangle(m.AppendVertex(new Vector3d(0, -0.2, -1)), m.AppendVertex(new Vector3d(0.1, 0.3, 1)), m.AppendVertex(new Vector3d(-0.2, 0.2, 1)));
            string[] before = Corners(m);
            Vector3d[] at = m.Vertices().ToArray();
            Assert.True(SmoothedHoleFill.Unfold(new DMesh3(m), fill).Count > 1);
            new SmoothedHoleFill(m, null) { FillTriangles = fill }.unfold_taken_fill();
            Assert.Equal(before, Corners(m));
            Assert.Equal(at, m.Vertices());
        }

        // a fill that is only taken because it was mended has no fold and no triangle without a real area left
        [Theory]
        [InlineData(0, 0.4, false, true)]           // a flip puts it right
        [InlineData(0, 0.4, false, false, 0.2)]     // no fold: there is nothing to mend, the fill was declined for another reason
        [InlineData(1, 1.5, false, false)]          // nothing helps
        [InlineData(2.5, 0.4, false, false)]        // one fold less, but one is left
        [InlineData(-0.9992, 1.4994, false, true)] [InlineData(-0.9992, 1.4994, true, false)]      // a thin triangle is left, too small for a large mesh
        public void ADeclinedFill_IsTakenOnlyWithoutFolds(double x, double y, bool large, bool taken, double height = 0)
        {
            DMesh3 m = Folded(height, out int[] fill, x, y);
            if (x > 0) fill = new[] { fill[2], fill[3] };
            if (large) Box(m, new Vector3d(1e5, 0, 0), new Vector3d(1000, 1000, 1000));
            Assert.Equal(taken, new SmoothedHoleFill(m, null) { FillTriangles = fill }.unfold_declined_fill());
        }

        // a thin wedge along y with its sharp edge at x = 0, and a hole across that edge in the middle
        static DMesh3 Wedge(double degrees, int n, double hole)
        {
            double h = Math.Tan(degrees * Math.PI / 360);
            var m = new DMesh3();
            var id = new int[n + 1, 2 * n + 1, 2];
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= 2 * n; ++j)
                    for (int side = 0; side < 2; ++side)
                        id[i, j, side] = i == 0 && side == 1 ? id[0, j, 0] : m.AppendVertex(new Vector3d((double)i / n, (double)j / n, (side == 0 ? h : -h) * i / n));
            void Triangle(int a, int b, int c, bool turned)
            {
                if (a != b && b != c && c != a) m.AppendTriangle(a, turned ? c : b, turned ? b : c);
            }
            void Quad(int a, int b, int c, int d, bool turned) { Triangle(a, b, c, turned); Triangle(a, c, d, turned); }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < 2 * n; ++j)
                    for (int side = 0; side < 2; ++side)
                        if (((i + 0.5) / n) * ((i + 0.5) / n) + ((j + 0.5) / n - 1) * ((j + 0.5) / n - 1) >= hole * hole)
                            Quad(id[i, j, side], id[i + 1, j, side], id[i + 1, j + 1, side], id[i, j + 1, side], side == 1);
            for (int j = 0; j < 2 * n; ++j) Quad(id[n, j, 0], id[n, j, 1], id[n, j + 1, 1], id[n, j + 1, 0], false);
            for (int i = 0; i < n; ++i) {
                Quad(id[i, 0, 0], id[i + 1, 0, 0], id[i + 1, 0, 1], id[i, 0, 1], true);
                Quad(id[i, 2 * n, 0], id[i + 1, 2 * n, 0], id[i + 1, 2 * n, 1], id[i, 2 * n, 1], false);
            }
            return m;
        }

        // the sharp edge of a thin part bends by almost 180 degrees too, but nothing is folded there
        [Theory]
        [InlineData(2)] [InlineData(5)] [InlineData(8)]
        public void TheSharpEdgeOfAWedge_IsNoFold(double degrees)
        {
            DMesh3 m = Wedge(degrees, 6, 0.4);
            Assert.Single(new MeshBoundaryLoops(m));
            var fill = new HashSet<int>();
            foreach (int e in m.EdgeIndices().Where(e => !m.IsBoundaryEdge(e) && Bend(m, e) > 170)) { fill.Add(m.GetEdgeT(e).a); fill.Add(m.GetEdgeT(e).b); }
            Assert.True(fill.Count >= 4);
            string[] before = Corners(m);
            Vector3d[] at = m.Vertices().ToArray();
            var f = new SmoothedHoleFill(m, null) { FillTriangles = fill.ToArray() };
            f.unfold_taken_fill();
            Assert.Equal(before, Corners(m));
            Assert.Equal(at, m.Vertices());
        }

        // the fill that remeshes the surroundings is folded, and mended it would be sound, but it has rounded the sharp edge off: 81 to 91 % of the volume of the
        // whole wedge were left. The fill inside the hole, which comes next, is the better one
        [Theory]
        [InlineData(15, 10, 0.5, 0.91)] [InlineData(21, 12, 0.4, 0.95)] [InlineData(21, 12, 0.5, 0.92)]
        public void AFoldedFill_IsNotMendedWhereABetterOneFollows(double degrees, int n, double hole, double volume)
        {
            DMesh3 m = Wedge(degrees, n, hole);
            var f = new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = 0.5 / n, KeepSurroundings = false };
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            double whole = 2 * Math.Tan(degrees * Math.PI / 360), left = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            Assert.InRange(left / whole, volume, 1);
        }

        // no other fill is allowed to follow: the mended one is better than none
        [Fact]
        public void AFoldedFill_IsMendedWhereNoneFollows()
        {
            DMesh3 m = Wedge(21, 12, 0.4);
            var f = new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = 0.5 / 12, KeepSurroundings = false, FallBackToConstrained = false };
            Assert.True(f.Apply());
            Assert.True(SharpestBend(m, f.FillTriangles) < 179);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // without its folds the fill of a very thin wedge still cuts itself: a mended fill is judged again
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void AMendedFillThatCutsItself_IsNotTaken(bool fallBack)
        {
            DMesh3 m = Wedge(0.5, 6, 0.3);
            var f = new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = 0.5 / 6, KeepSurroundings = false, FallBackToConstrained = fallBack };
            Assert.True(f.Apply() || !fallBack);
            Assert.Equal(!f.FillTriangles.Any(), MeshRobustRepair.NotCleanReason(m) != "");
        }

        // C a thousandth inside of the side A D: the flip leaves a thin triangle there. That is one without a real area where the mesh is very large
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void AFlipThatLeavesATinyTriangle_IsTakenBack(bool large)
        {
            DMesh3 m = Folded(0, out int[] fill, -1 + 0.0008, 1.5 - 0.0006);
            if (large) Box(m, new Vector3d(1e5, 0, 0), new Vector3d(1000, 1000, 1000));
            var f = new SmoothedHoleFill(m, null) { FillTriangles = fill };
            f.unfold_taken_fill();
            Assert.Equal(large, m.FindEdge(0, 1) >= 0);
        }
    }
}
