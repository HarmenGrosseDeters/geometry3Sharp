using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: with a TargetEdgeLength far below the edges of the rim almost every fill was declined, and a coarser one (up to the bare triangulation) returned
    // without a word. Now a coarse fill is made first and refined in place, and FillEdgeLength tells the length that was reached
    public class SmoothedHoleFillFineLengthTests
    {
        const double R = 0.35;
        static readonly Vector3d C = new Vector3d(0.95, 0.17, -0.17).Normalized;

        // a ball with waves on it, and the same with a hole
        static DMesh3 Waves()
        {
            DMesh3 full = new Sphere3Generator_NormalizedCube { EdgeVertices = 30, Radius = 1 }.Generate().MakeDMesh();
            foreach (int v in full.VertexIndices()) {
                Vector3d p = full.GetVertex(v);
                full.SetVertex(v, p * (1 + 0.02 * Math.Sin(8 * p.x + 1) * Math.Cos(8 * p.y + 2) * Math.Sin(8 * p.z - 1)));
            }
            return full;
        }

        static DMesh3 Holed()
        {
            DMesh3 m = Waves();
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).Distance(C) < R) m.RemoveTriangle(t, true, false);
            return m;
        }

        static DMesh3 Box()
        {
            var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 0.3)), EdgeVertices = 8, NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        static EdgeLoop Hole(DMesh3 m) => Assert.Single(new MeshBoundaryLoops(m));

        static double Rim(DMesh3 m) { EdgeLoop l = Hole(m); return l.Edges.Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))); }

        static SmoothedHoleFill Fill(DMesh3 m, double factor) => new SmoothedHoleFill(m, Hole(m)) { TargetEdgeLength = factor * Rim(m) };

        static double InnerEdges(DMesh3 m, int[] tris)
        {
            var set = new HashSet<int>(tris);
            return tris.SelectMany(t => { Index3i e = m.GetTriEdges(t); return new[] { e.a, e.b, e.c }; }).Distinct()
                .Where(e => { Index2i t = m.GetEdgeT(e); return set.Contains(t.a) && set.Contains(t.b); })
                .Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b, Similarity s)
        {
            Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void AFineLength_IsReached_OnTheSurfaceThatWasThere(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 full = Waves(), a = Holed(), m = Invariance.Transformed(a, s);
            int before = m.TriangleCount;
            SmoothedHoleFill f = Fill(m, 0.25);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");     // (3 times it before)
            Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-9 * f.TargetEdgeLength + 1e-9);
            Assert.Equal(before + f.FillTriangles.Length, m.TriangleCount);
            var fill = new HashSet<int>(f.FillTriangles);
            Assert.Equal(f.FillTriangles.SelectMany(t => m.GetTriangle(t).array).Distinct().Where(v => m.VtxTrianglesItr(v).All(fill.Contains)).OrderBy(v => v), f.FillVertices.OrderBy(v => v));
            Assert.False(f.SurroundingsRemeshed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            var tree = new DMeshAABBTree3(m, true);
            double far = full.VertexIndices().Select(v => full.GetVertex(v)).Where(p => p.Distance(C) < R)
                .Max(p => Math.Sqrt(MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(s.Apply(p)), s.Apply(p)).DistanceSquared));
            Assert.True(far < 0.03 * 2 * R * s.Scale, $"{far / (2 * R * s.Scale)}");
            if (s.IsExact) {
                Assert.True(Fill(a, 0.25).Apply());
                AssertSameMesh(a, m, s);
            }
        }

        // the short edges make the triangles finer, not the shape
        [Fact]
        public void TheFineFill_LiesOnTheCoarseOne()
        {
            DMesh3 m = Holed(), coarse = Holed();
            SmoothedHoleFill f = Fill(m, 0.25), c = Fill(coarse, 0.75);
            Assert.True(f.Apply());
            Assert.True(c.Apply());
            var tree = new DMeshAABBTree3(coarse, true);
            double off = f.FillVertices.Max(v => Math.Sqrt(MeshQueries.TriangleDistance(coarse, tree.FindNearestTriangle(m.GetVertex(v)), m.GetVertex(v)).DistanceSquared));
            Assert.True(off < 1e-9, $"{off}");
            // and its triangles are about equilateral (1: all are)
            double q = f.FillTriangles.Average(t => {
                Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), d = m.GetTriVertex(t, 2);
                return 4 * Math.Sqrt(3) * m.GetTriArea(t) / (a.DistanceSquared(b) + b.DistanceSquared(d) + d.DistanceSquared(a));
            });
            Assert.True(q > 0.94, $"{q}");      // (0.952)
        }

        // four edges around a hole of one cell in a flat or a curved face, 1.2 to 10 times as long as asked, also a cell four times as long as wide
        [Theory]
        [InlineData(true, 0.8)] [InlineData(true, 0.5)] [InlineData(true, 0.25)] [InlineData(true, 0.1)]
        [InlineData(false, 0.8)] [InlineData(false, 0.5)] [InlineData(false, 0.25)] [InlineData(false, 0.1)]
        [InlineData(true, 0.5, 4)] [InlineData(true, 0.25, 4)]
        public void AHoleOfFourEdges_GetsTheAskedLengthToo(bool flat, double factor, double stretch = 1)
        {
            // (as if the asked length had failed directly: the first way of the refinement splits so few triangles not at all)
            DMesh3 m = flat ? Box() : Waves();
            int t0 = m.TriangleIndices().First(t => !flat || (m.GetTriCentroid(t).z > 0.299 && m.GetTriCentroid(t).Length < 0.5)), longest = -1;
            for (int j = 0; j < 3; ++j) {
                int e = m.GetTriEdge(t0, j);
                if (longest < 0 || m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)) > m.GetEdgePoint(longest, 0).Distance(m.GetEdgePoint(longest, 1))) longest = e;
            }
            Index2i pair = m.GetEdgeT(longest);
            m.RemoveTriangle(pair.a, true, false); m.RemoveTriangle(pair.b, true, false);
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(stretch * p.x, p.y, p.z)); }
            Assert.Equal(4, Hole(m).VertexCount);
            SmoothedHoleFill f = Fill(m, factor);
            f.SmallFill = 0;
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // narrow holes with corners on straight stretches of the rim: the first way of the refinement gives flat triangles there; another one is taken if it has none, or else the coarse fill (found by the review)
        [Theory]
        [InlineData(5, 1, 3, 5, 0.1, 0.5, true)] [InlineData(5, 3, 3, 5, 0.05, 0.15, false)] [InlineData(5, 3, 3, 5, 0.1, 0.15, true)] [InlineData(5, 1, 2, 5, 0.05, 0.25, false)] [InlineData(5, 1, 2, 5, 0.1, 0.25, true)] [InlineData(5, 1, 3, 5, 0.05, 0.25, false)] [InlineData(6, 1, 3, 1, 0.05, 0.25, true)]
        public void ANarrowHole_GetsNoFlatTriangles(int corners, int nx, int ny, double sx, double sy, double factor, bool reached)
        {
            var g = new GridBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = corners, NoSharedVertices = false };
            g.Generate();
            DMesh3 m = g.MakeDMesh();
            double c = 1.0 / (corners - 1);
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d p = m.GetTriCentroid(t);
                if (p.z > 0.999 && p.x > c && p.x < (1 + nx) * c && p.y > c && p.y < (1 + ny) * c) m.RemoveTriangle(t, true, false);
            }
            foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); m.SetVertex(v, new Vector3d(sx * p.x, sy * p.y, p.z)); }
            Assert.Equal(2 * (nx + ny), Hole(m).VertexCount);
            SmoothedHoleFill f = Fill(m, factor);
            Assert.True(f.Apply());
            Assert.Equal(reached, f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);     // (no way without flat triangles: the coarse fill stays)
            Assert.Equal(0, f.FlatTriangleCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // a caller who wants no remeshing gets none
        [Fact]
        public void WithoutRemeshing_NothingIsRefined()
        {
            DMesh3 m = Holed();
            SmoothedHoleFill f = Fill(m, 0.25);
            f.RemeshBeforeSmooth = f.RemeshAfterSmooth = false;
            int n = f.FillLoop.VertexCount;
            Assert.True(f.Apply());
            Assert.True(f.FillTriangles.Length <= n, $"{f.FillTriangles.Length}");
        }

        // a small fill is made at the asked length at once: that costs little, and it follows a curved surface better than a refined coarse one
        [Theory]
        [InlineData(0.5, 1, true)] [InlineData(0.12, 3, false)]
        public void OnlyASmallFill_IsTriedAtTheAskedLengthFirst(double factor, int cells, bool direct)
        {
            DMesh3 m = Box();
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > 0.299 && Math.Abs(c.x) < cells / 7.0 && Math.Abs(c.y) < cells / 7.0) m.RemoveTriangle(t, true, false);
            }
            SmoothedHoleFill f = Fill(m, factor);
            f.ConstrainToHoleInterior = f.DeclineRefinedForTests = true;
            Assert.True(f.Apply());
            Assert.Equal(1, f.AttemptCount);
            Assert.Equal(direct, f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
        }

        // where the refined fill is not sound the coarse one stays, the same mesh as for a caller who asks for the coarse length
        [Fact]
        public void WithoutASoundRefinedFill_TheCoarseOneStays_AndItsLengthIsTold()
        {
            DMesh3 m = Holed(), coarse = Holed();
            SmoothedHoleFill f = Fill(m, 0.25), c = Fill(coarse, 0.75);
            f.DeclineRefinedForTests = f.ConstrainToHoleInterior = c.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.True(c.Apply());
            Assert.False(f.RestoreIncomplete);
            AssertSameMesh(coarse, m, Similarity.Identity);
            Assert.Equal(c.FillTriangles.OrderBy(t => t), f.FillTriangles.OrderBy(t => t));
            Assert.Equal(c.FillVertices.OrderBy(v => v), f.FillVertices.OrderBy(v => v));
            Assert.Equal(c.FillEdgeLength, f.FillEdgeLength);
            Assert.True(f.FillEdgeLength > 2 * f.TargetEdgeLength);
            Assert.True(f.MostTriangles > 5 * f.FillTriangles.Length);      // (the refined ones were made)
            Assert.Equal("", m.CheckValidity(eFailMode: FailMode.ReturnOnly) ? "" : "not valid");
        }

        // a cup whose flat opening is a rectangle 2 x 2 height; its first sides are single edges, the others have n edges each. far: a body that far away. bend: two opposite corners are raised
        static DMesh3 Cup(double height, int single, int n, double far = 0, double bend = 0)
        {
            Vector2d[] corners = { new Vector2d(-1, -height), new Vector2d(1, -height), new Vector2d(1, height), new Vector2d(-1, height) };
            var rim = new List<Vector3d>();
            for (int k = 0; k < 4; ++k)
                for (int i = 0; i < (k < single ? 1 : n); ++i) {
                    double along = (double)i / n;
                    Vector2d p = corners[k] + along * (corners[(k + 1) % 4] - corners[k]);
                    rim.Add(new Vector3d(p.x, p.y, bend * (k % 2 == 0 ? along : 1 - along)));
                }
            var m = new DMesh3();
            for (int k = 0; k < 3; ++k)
                foreach (Vector3d p in rim) m.AppendVertex(new Vector3d((1 + 0.1 * k) * p.x, (1 + 0.1 * k) * p.y, p.z - 0.5 * k));
            int bottom = m.AppendVertex(new Vector3d(0, 0, -1.5));
            for (int i = 0; i < rim.Count; ++i) {
                int j = (i + 1) % rim.Count;
                for (int k = 0; k < 2 * rim.Count; k += rim.Count) {
                    m.AppendTriangle(k + i, k + rim.Count + i, k + rim.Count + j);
                    m.AppendTriangle(k + i, k + rim.Count + j, k + j);
                }
                m.AppendTriangle(bottom, 2 * rim.Count + j, 2 * rim.Count + i);
            }
            if (far > 0) new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(far, 0, 0), 0.05 * far * Vector3d.One) }.Generate().MakeDMesh());
            return m;
        }

        static double[] Qualities(DMesh3 m, SmoothedHoleFill f)
        {
            return f.FillTriangles.Select(t => {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                m.GetTriVertices(t, ref a, ref b, ref c);
                return Remesher.TriangleQuality(ref a, ref b, ref c);
            }).ToArray();
        }

        static SmoothedHoleFill FillCup(DMesh3 m, double factor)
        {
            SmoothedHoleFill f = Fill(m, factor);
            f.ConstrainToHoleInterior = true;
            return f;
        }

        // edges of the rim up to 47 times as long as asked: the triangles beside them got flatter with every pass, 5 to 26 % of the fill below a quality of 0.01 (#4081)
        [Theory]
        [InlineData(1, 1, 10, 0.5)] [InlineData(1, 1, 20, 0.7)] [InlineData(1, 2, 20, 0.5)] [InlineData(1, 3, 40, 0.5)]
        [InlineData(0.3, 1, 20, 0.5)] [InlineData(0.3, 2, 20, 0.7)] [InlineData(0.3, 3, 20, 0.5)]
        public void BesideLongEdgesOfTheRim_NoTriangleIsFlat(double height, int single, int n, double factor)
        {
            DMesh3 m = Cup(height, single, n);
            SmoothedHoleFill f = FillCup(m, factor);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            double[] quality = Qualities(m, f);
            Assert.True(quality.Min() > 0.01, $"{quality.Min()}");
            Assert.True(quality.Count(q => q < 0.2) <= 0.06 * quality.Length, $"{quality.Count(q => q < 0.2)} of {quality.Length}");
            Assert.Equal(4 * height, f.FillTriangles.Sum(t => m.GetTriArea(t)), 1e-6);
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void BesideLongEdgesOfTheRim_InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Cup(0.3, 2, 20), m = Invariance.Transformed(a, s);
            SmoothedHoleFill f = FillCup(m, 0.5);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.True(Qualities(m, f).Min() > 0.01);
            if (s.IsExact) {
                Assert.True(FillCup(a, 0.5).Apply());
                AssertSameMesh(a, m, s);
            }
        }

        // where a small hole gets a fill without a flat triangle the other ways, that one is taken: with edges that grow towards the rim it would be another
        [Theory]
        [InlineData(0.6, 2, 4, 0.7, 0.4)] [InlineData(0.3, 0, 6, 0.5, 0.4)] [InlineData(0.3, 0, 3, 0.5, 0)]
        public void ASmallFillWithoutFlatTriangles_IsMadeWithoutGrowingEdges(double height, int single, int n, double factor, double bend)
        {
            DMesh3 m = Cup(height, single, n, 0, bend), other = new DMesh3(m);
            SmoothedHoleFill f = FillCup(m, factor), growing = FillCup(other, factor);
            growing.OthersFirst = 0;
            Assert.True(f.Apply() && growing.Apply());
            Assert.True(f.FillTriangles.Length < f.OthersFirst);
            Assert.True(Qualities(m, f).Min() > 0.05 && Qualities(other, growing).Min() > 0.05);
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.False(f.FillTriangles.Length == growing.FillTriangles.Length && m.Vertices().SequenceEqual(other.Vertices()));
        }

        // the third of the other ways leaves triangles below a quality of 0.003 here: it is asked for flat triangles, too
        [Theory]
        [InlineData(0)] [InlineData(0.4)]
        public void ASmallFillWithFlatTrianglesInEachOtherWay_GetsGrowingEdges(double bend)
        {
            DMesh3 m = Cup(1, 1, 6, 0, bend);
            SmoothedHoleFill f = FillCup(m, 0.5);
            Assert.True(f.Apply());
            Assert.True(Qualities(m, f).Min() > 0.01, $"{Qualities(m, f).Min()}");
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
        }

        // about 1,700 triangles: the growing edges come first, although the other ways leave no flat triangle either
        [Fact]
        public void AFillAboveTheLimit_IsMadeWithGrowingEdges()
        {
            DMesh3[] m = { Cup(1, 0, 6, 0, 0.4), Cup(1, 0, 6, 0, 0.4), Cup(1, 0, 6, 0, 0.4) };
            SmoothedHoleFill[] f = m.Select(x => FillCup(x, 0.3)).ToArray();
            f[1].OthersFirst = 0;
            f[2].OthersFirst = 4000;
            foreach (SmoothedHoleFill x in f) Assert.True(x.Apply());
            Assert.InRange(f[0].FillTriangles.Length, 1000, 2000);
            Assert.True(Qualities(m[2], f[2]).Min() > 0.01);
            Assert.Equal(m[1].Vertices(), m[0].Vertices());
            Assert.NotEqual(m[2].Vertices(), m[0].Vertices());
        }

        // in a slot beside a long edge good triangles have to be 4 to 6 times as long as asked: the asked length comes first
        [Theory]
        [InlineData(10)] [InlineData(20)]
        public void ASlot_GetsTheAskedLength(int n)
        {
            DMesh3 m = Cup(0.08, 1, n);
            SmoothedHoleFill f = FillCup(m, 0.5);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // where the flat triangles of that fill are too small for the size of the mesh, the good ones are taken: longer than asked, but far finer than the coarse fill
        [Fact]
        public void ASlot_WhereFlatTrianglesDoNotCount_GetsTheFinestGoodFill()
        {
            DMesh3 m = Cup(0.08, 1, 20, 5000);
            SmoothedHoleFill f = FillCup(m, 0.5);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength > 1.2 * f.TargetEdgeLength && f.FillEdgeLength < 5 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-9);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // a bent slot, filled without smoothing: the short edges must follow the creases of the coarse fill
        [Fact]
        public void ABentSlot_KeepsItsCreases()
        {
            DMesh3 m = Cup(0.08, 2, 20, 0, 0.6), coarse = new DMesh3(m);
            SmoothedHoleFill f = FillCup(m, 0.5);
            f.EnableLaplacianSmooth = false;
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            var liepa = new LiepaHoleFill(coarse, Hole(coarse));
            Assert.True(liepa.Apply());
            var fill = new DMesh3(new DSubmesh3(m, f.FillTriangles).SubMesh);
            var tree = new DMeshAABBTree3(fill, true);
            double farthest = liepa.FillTriangles.Max(t => {
                Vector3d p = coarse.GetTriCentroid(t);
                return Math.Sqrt(MeshQueries.TriangleDistance(fill, tree.FindNearestTriangle(p), p).DistanceSquared);
            });
            Assert.True(farthest < 0.5 * f.TargetEdgeLength, $"{farthest / f.TargetEdgeLength}");
        }

        // and where no fill of the asked length is sound, one with longer edges beside the long edge of the rim (the coarse fill: 28 to 42 times too coarse)
        [Theory]
        [InlineData(1, 0, 0.2)] [InlineData(2, 5000, 0.2)]
        public void ABentSlot_WithoutASoundFillOfThatLength_GetsAFinerOne(int single, double far, double bend)
        {
            DMesh3 m = Cup(0.08, single, 20, far, bend);
            SmoothedHoleFill f = FillCup(m, 0.5);
            f.EnableLaplacianSmooth = false;
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength > 1.2 * f.TargetEdgeLength && f.FillEdgeLength < 3 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        // a horn whose flat, wavy rim of N edges has more points close behind two of its corners. A box over the opening stops the smooth fill, so the flat one is
        // refined, and a body far away makes the area below which a triangle counts as degenerate large next to the short edges
        static DMesh3 HornWithClosePoints(int N, double close, double far, int points = 2)
        {
            var angles = new List<double>();
            for (int i = 0; i < N; ++i) {
                double t = 2 * Math.PI * i / N;
                angles.Add(t);
                for (int k = 1; k <= points && i % (N / 2) == 1; ++k) angles.Add(t + (k == 1 ? 1 : 1.1 * k) * close);
            }
            int n = angles.Count, rings = 4;
            var m = new DMesh3();
            for (int k = 0; k < rings; ++k)
                foreach (double t in angles) {
                    double r = (1 + 0.1 * Math.Sin(7 * t)) * (1 + 0.02 * k);
                    m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), -k));
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -rings));
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                for (int k = 0; k + 1 < rings; ++k) {
                    m.AppendTriangle(k * n + i, (k + 1) * n + i, (k + 1) * n + j);
                    m.AppendTriangle(k * n + i, (k + 1) * n + j, k * n + j);
                }
                m.AppendTriangle(bottom, (rings - 1) * n + j, (rings - 1) * n + i);
            }
            foreach (Box3d box in new[] { new Box3d(new Vector3d(0.2, 0.1, 0.8), new Vector3d(3, 3, 0.1)), new Box3d(new Vector3d(far, 0, 0), 0.05 * far * Vector3d.One) })
                new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = box }.Generate().MakeDMesh());
            return m;
        }

        static SmoothedHoleFill FillHorn(DMesh3 m, double factor)
        {
            SmoothedHoleFill f = Fill(m, factor);
            f.ConstrainToHoleInterior = true;
            f.TrialTriangles = 10;
            return f;
        }

        // one or a few triangles without a real area in the fine fill: they are turned, where the whole fill was thrown away and came back 10 to 16 times too coarse (#4081)
        [Theory]
        [InlineData(24, 0.0006, 5000, 0.5, 2)] [InlineData(24, 0.0001, 2000, 0.5, 2)] [InlineData(40, 0.00015, 2000, 0.5, 2)] [InlineData(36, 0.0012, 5000, 0.4, 2)]
        [InlineData(16, 0.0006, 5000, 0.5, 4)] [InlineData(36, 0.0003, 2000, 0.4, 7)] [InlineData(14, 0.0009, 8000, 0.6, 5)]        // (several side by side)
        public void TinyTrianglesAtClosePointsOfTheRim_DoNotCostTheFineFill(int N, double close, double far, double factor, int points)
        {
            DMesh3 m = HornWithClosePoints(N, close, far, points);
            SmoothedHoleFill f = FillHorn(m, factor);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-9);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            foreach (int t in f.FillTriangles)          // (still the flat fill)
                foreach (int v in m.GetTriangle(t).array) Assert.True(Math.Abs(m.GetVertex(v).z) < 1e-6);
            Assert.Equal(m.TriangleCount, m.TriangleIndices().Count());
            Assert.Equal("", m.CheckValidity(eFailMode: FailMode.ReturnOnly) ? "" : "not valid");
        }

        // edges of the rim so short that no triangle of the asked size beside them has a real area: the coarse fill stays, and tells its length
        [Fact]
        public void WhereNoFineTriangleHasARealArea_TheCoarseFillStays()
        {
            DMesh3 m = HornWithClosePoints(24, 0.0001, 5000);
            SmoothedHoleFill f = FillHorn(m, 0.5);
            Assert.True(f.Apply());
            Assert.False(f.RestoreIncomplete);
            Assert.True(f.FillEdgeLength > 5 * f.TargetEdgeLength);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void TinyTriangles_InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = HornWithClosePoints(24, 0.0006, 5000), m = Invariance.Transformed(a, s);
            SmoothedHoleFill f = FillHorn(m, 0.5);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            if (s.IsExact) {
                Assert.True(FillHorn(a, 0.5).Apply());
                AssertSameMesh(a, m, s);
            }
        }

        // two triangles, one below the limit, which a body far away makes large. Turning their edge lifts it by 0.19: right through a small body above it, if there is one
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void AFlipThatCutsAnotherBody_IsNotSound(bool body)
        {
            var m = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(2, -0.2, 0.2), new Vector3d(4, 0, 0), new Vector3d(2, 3, 0) }) m.AppendVertex(v);
            int[] fill = { m.AppendTriangle(0, 1, 2), m.AppendTriangle(0, 2, 3) };
            var boxes = new List<Box3d> { new Box3d(new Vector3d(7.75e5, 0, 0), 1000 * Vector3d.One) };
            if (body) boxes.Add(new Box3d(new Vector3d(2, 0, 0.175), new Vector3d(0.02, 0.02, 0.125)));
            foreach (Box3d box in boxes) new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = box }.Generate().MakeDMesh());
            Assert.True(SmoothedHoleFill.FillIsSound(m, fill));
            Assert.Equal(!body, new SmoothedHoleFill(m, null).flip_tiny(fill));
            Assert.True(m.FindEdge(1, 3) >= 0);
        }

        // a mesh that has a triangle without a real area already gets the fine fill as before, with its own tiny ones: nothing is turned there
        [Fact]
        public void WhereTheMeshHasTinyTrianglesAlready_TheFineFillIsTakenAsItIs()
        {
            DMesh3 m = HornWithClosePoints(24, 0.0001, 2000);
            new MeshEditor(m).AppendMesh(new TrivialBox3Generator { Box = new Box3d(new Vector3d(0, 0, 9), 1e-6 * Vector3d.One) }.Generate().MakeDMesh());
            SmoothedHoleFill f = FillHorn(m, 0.5);
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength, $"{f.FillEdgeLength / f.TargetEdgeLength}");
            double least = 1e-12 * m.GetBounds().DiagonalLength * m.GetBounds().DiagonalLength;
            Assert.Contains(f.FillTriangles, t => m.GetTriArea(t) < least);
        }

        // slivers in a flat grid, one of which can be flipped only after another one was. The grid is bent by a hair, which gives them an area above the limit: they are slivers all the same
        [Theory]
        [InlineData(0, 2, 25, 30, 49, 44)] [InlineData(0, 2, 25, 29, 32, 28)] [InlineData(0, 3, 30, 45, 44, 61, 46)]
        [InlineData(2e-7, 2, 25, 30, 49, 44)] [InlineData(2e-7, 2, 25, 29, 32, 28)] [InlineData(-2e-7, 2, 25, 30, 49, 44)] [InlineData(-2e-7, 3, 30, 45, 44, 61, 46)]
        public void Slivers_AreTinyToo(double bend, int slivers, params int[] edges)
        {
            const int N = 5;
            var m = new DMesh3();
            var tris = new List<int>();         // (all but the outermost cells)
            for (int y = 0; y <= N; ++y)
                for (int x = 0; x <= N; ++x) m.AppendVertex(new Vector3d(x + bend * y * y, y + bend * x * x, 0));
            for (int y = 0; y < N; ++y)
                for (int x = 0; x < N; ++x) {
                    int v = y * (N + 1) + x, t = m.AppendTriangle(v, v + 1, v + N + 2), u = m.AppendTriangle(v, v + N + 2, v + N + 1);
                    if (x > 0 && y > 0 && x < N - 1 && y < N - 1) tris.AddRange(new[] { t, u });
                }
            foreach (int e in edges) Assert.Equal(MeshResult.Ok, m.FlipEdge(e, out _));
            int[] fill = tris.ToArray();
            Assert.Equal(slivers, SmoothedHoleFill.CountSlivers(m, fill));
            Assert.True(new SmoothedHoleFill(m, null).flip_tiny(fill));
            Assert.False(SmoothedHoleFill.HasSliver(m, fill));
            Assert.Equal(9, fill.Sum(t => m.GetTriArea(t)), 4);
            Assert.All(fill, t => Assert.True(m.GetTriNormal(t).z > 0.99));
        }

        // spikes of other bodies end closely under every corner of the coarse fill: the coarse one passes them, a refined one, which cuts the corners, does not
        [Fact]
        public void ARefinedFillThatCutsAnotherBody_IsNotTaken()
        {
            DMesh3 plain = Holed(), m = Holed();
            SmoothedHoleFill c = Fill(plain, 0.75);
            c.ConstrainToHoleInterior = true;
            Assert.True(c.Apply());
            double h = 0.1 * c.FillEdgeLength;
            foreach (int v in c.FillVertices) {
                Vector3d n = MeshNormals.QuickCompute(plain, v), x = n.UnitCross(Vector3d.AxisZ), y = n.Cross(x), tip = plain.GetVertex(v) - 1e-3 * h * n, foot = tip - h * n;
                int p = m.AppendVertex(tip), p0 = m.AppendVertex(foot + 0.1 * h * x), p1 = m.AppendVertex(foot + 0.1 * h * y), p2 = m.AppendVertex(foot - 0.1 * h * (x + y));
                m.AppendTriangle(p, p0, p1); m.AppendTriangle(p, p1, p2); m.AppendTriangle(p, p2, p0); m.AppendTriangle(p0, p2, p1);
            }
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            SmoothedHoleFill f = Fill(m, 0.25);
            f.ConstrainToHoleInterior = true;
            Assert.True(f.Apply());
            Assert.Equal(c.FillEdgeLength, f.FillEdgeLength, 1e-9);
            Assert.True(f.MostTriangles > 5 * f.FillTriangles.Length);
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(m));
            Assert.True(m.IsClosed());
        }

        [Theory]
        [InlineData("default")] [InlineData("constrained")] [InlineData("surroundings")] [InlineData("faired")] [InlineData("own remesher")]
        public void TheLengthIsTold_InEveryMode(string mode)
        {
            DMesh3 m = Holed();
            SmoothedHoleFill f = Fill(m, 1);
            if (mode == "constrained") f.ConstrainToHoleInterior = true;
            if (mode == "surroundings") f.KeepSurroundings = false;
            if (mode == "faired") f.RefineAndFair = true;
            if (mode == "own remesher") f.ConfigureRemesherF = (r, first) => { };
            Assert.True(double.IsNaN(f.FillEdgeLength));
            Assert.True(f.Apply());
            Assert.Equal(mode == "faired", f.RefinedAndFaired);
            Assert.Equal(mode == "surroundings", f.SurroundingsRemeshed);
            Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-12);
            Assert.InRange(f.FillEdgeLength, 0.5 * f.TargetEdgeLength, 1.5 * f.TargetEdgeLength);
        }

        // the remeshed surroundings can reach another opening: its rim is not inside the fill, although no other triangle is on its other side
        [Fact]
        public void TheRimOfAnotherOpening_DoesNotCount()
        {
            DMesh3 plain = Holed();
            var rim = new HashSet<int>(Hole(plain).Vertices);
            var near = new HashSet<int>(rim.SelectMany(v => plain.VtxVerticesItr(v)));
            int reached = 0;
            foreach (int beside in plain.TriangleIndices().Where(t => plain.GetTriangle(t).array.All(v => near.Contains(v) && !rim.Contains(v)) || plain.GetTriangle(t).array.Count(near.Contains) == 2 && !plain.GetTriangle(t).array.Any(rim.Contains)).Take(12)) {
                DMesh3 m = Holed();
                SmoothedHoleFill f = Fill(m, 1);
                m.RemoveTriangle(beside, true, false);
                f.KeepSurroundings = f.FallBackToConstrained = false;
                if (!f.Apply()) continue;
                if (f.FillTriangles.Any(m.IsBoundaryTriangle)) reached++;
                Assert.Equal(InnerEdges(m, f.FillTriangles), f.FillEdgeLength, 1e-12);
            }
            Assert.True(reached > 0);
        }

        // a caller who sets up the remeshing keeps the attempt with the length they asked for
        [Fact]
        public void WithAnOwnRemesher_TheAskedLengthIsTriedFirst()
        {
            DMesh3 m = Holed();
            SmoothedHoleFill f = Fill(m, 0.25);
            var asked = new List<double>();
            f.ConfigureRemesherF = (r, first) => { if (first) asked.Add(r.MaxEdgeLength); };
            f.Apply();
            var r0 = new Remesher(new DMesh3()); r0.SetTargetEdgeLength(f.TargetEdgeLength);
            Assert.Equal(r0.MaxEdgeLength, asked[0]);
        }

        [Fact]
        public void OneTriangle_AndAFailedFill_HaveNoLength()
        {
            DMesh3 m = Waves();
            int removed = m.TriangleIndices().First();
            m.RemoveTriangle(removed, true, false);
            var f = new SmoothedHoleFill(m, Hole(m)) { TargetEdgeLength = 0.01 };
            Assert.True(f.Apply());
            Assert.Single(f.FillTriangles);
            Assert.True(double.IsNaN(f.FillEdgeLength));

            DMesh3 h = Holed();
            SmoothedHoleFill g = Fill(h, 1);
            Assert.True(g.Apply());
            Assert.False(double.IsNaN(g.FillEdgeLength));
            g.FillLoop = null;
            Assert.False(g.Apply());        // (closed now)
            Assert.True(double.IsNaN(g.FillEdgeLength));
        }

        [Fact]
        public void TheSameInstance_Twice()
        {
            DMesh3 m = Holed(), n = Holed();
            SmoothedHoleFill f = Fill(m, 0.25);
            Assert.True(f.Apply());
            double length = f.FillEdgeLength, area = f.FillTriangles.Sum(t => m.GetTriArea(t));
            int count = f.FillTriangles.Length;
            f.Mesh = n; f.FillLoop = Hole(n);
            Assert.True(f.Apply());
            Assert.Equal(count, f.FillTriangles.Length);
            Assert.Equal(length, f.FillEdgeLength);
            Assert.Equal(area, f.FillTriangles.Sum(t => n.GetTriArea(t)));
            AssertSameMesh(m, n, Similarity.Identity);
        }

        // without the smoothing the fill of a flat hole stays in its plane, also with short edges
        [Fact]
        public void AFlatHole_WithoutSmoothing_StaysFlat()
        {
            DMesh3 m = Box();
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > 0.299 && Math.Abs(c.x) < 0.71 && Math.Abs(c.y) < 0.71) m.RemoveTriangle(t, true, false);
            }
            SmoothedHoleFill f = Fill(m, 0.2);
            f.EnableLaplacianSmooth = false;
            Assert.True(f.Apply());
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
            Assert.All(f.FillVertices, v => Assert.Equal(0.3, m.GetVertex(v).z, 1e-9));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
        }

        [Fact]
        public void AutoHoleFill_PassesTheLengthOn()
        {
            DMesh3 m = Holed(), open = new DMesh3(m);
            var f = new AutoHoleFill(m, Hole(m)) { TargetEdgeLength = 0.25 * Rim(m), SkipMinimal = true, LiepaMaxLoopVertices = 3 };
            Assert.True(double.IsNaN(f.FillEdgeLength));
            Assert.True(f.Apply());
            Assert.Equal("smoothed", f.UsedFill);
            Assert.Equal(InnerEdges(m, m.TriangleIndices().Where(t => !open.IsTriangle(t)).ToArray()), f.FillEdgeLength, 1e-12);
            Assert.True(f.FillEdgeLength <= 1.2 * f.TargetEdgeLength);
            DMesh3 n = Holed();
            f.Mesh = n; f.FillLoop = Hole(n); f.SkipMinimal = false;
            Assert.True(f.Apply());
            Assert.Equal("minimal", f.UsedFill);
            Assert.True(double.IsNaN(f.FillEdgeLength));
        }
    }
}
