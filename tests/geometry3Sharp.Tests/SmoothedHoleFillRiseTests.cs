using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: a smooth fill can bulge far out of its hole, and nothing told the caller. FillRise does, relative to the size of the hole
    public class SmoothedHoleFillRiseTests
    {
        const int N = 32;

        // a closed ring of walls around a round hole of radius 1 at z = 0 (or with a wavy rim), sloping by 'steep' over 0.1 in each ring: the
        // smooth fill goes on with the slope, so it rises for steep > 0 and sinks for steep < 0
        static DMesh3 Horn(double steep, double wave = 0)
        {
            const int rings = 4;
            var m = new DMesh3();
            for (int k = 0; k < rings; ++k)
                for (int i = 0; i < N; ++i) {
                    double t = 2 * Math.PI * i / N, r = 1 + 0.1 * k;
                    m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), wave * Math.Cos(2 * t) - steep * k));
                }
            for (int k = 0; k + 1 < rings; ++k)
                for (int i = 0; i < N; ++i) {
                    int j = (i + 1) % N;
                    m.AppendTriangle(k * N + i, (k + 1) * N + i, (k + 1) * N + j);
                    m.AppendTriangle(k * N + i, (k + 1) * N + j, k * N + j);
                }
            // (closed far below)
            int bottom = m.AppendVertex(new Vector3d(0, 0, -20));
            for (int i = 0; i < N; ++i)
                m.AppendTriangle(bottom, (rings - 1) * N + (i + 1) % N, (rings - 1) * N + i);
            return m;
        }

        static EdgeLoop Hole(DMesh3 m) => Assert.Single(new MeshBoundaryLoops(m));

        static SmoothedHoleFill Fill(DMesh3 m)
        {
            EdgeLoop l = Hole(m);
            return new SmoothedHoleFill(m, l) { TargetEdgeLength = l.Edges.Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1))) };
        }

        static IEnumerable<double> Heights(DMesh3 m, SmoothedHoleFill f) => f.FillTriangles.SelectMany(t => m.GetTriangle(t).array).Select(v => m.GetVertex(v).z);

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [InlineData(0.1, 0.05, 0.4)] [InlineData(0.4, 0.4, 5)] [InlineData(-0.1, 0.05, 0.4)] [InlineData(-0.4, 0.4, 5)]
        public void TheRise_IsTheHeightBeyondTheRim_OverTheSizeOfTheHole(double steep, double least, double most)
        {
            DMesh3 m = Horn(steep);
            SmoothedHoleFill f = Fill(m);
            Assert.True(double.IsNaN(f.FillRise));
            Assert.True(f.Apply());
            double far = steep > 0 ? Heights(m, f).Max() : -Heights(m, f).Min();
            Assert.Equal(far / 2, f.FillRise, 1e-9);        // (the hole has the diameter 2)
            Assert.InRange(f.FillRise, least, most);
        }

        // the rim itself goes up and down by 0.3: only what is above its highest or below its lowest vertex counts
        [Theory]
        [InlineData(0.4)] [InlineData(-0.4)] [InlineData(0)]
        public void AnUnevenRim_CountsWithItsOwnHeights(double steep)
        {
            DMesh3 m = Horn(steep, 0.3);
            EdgeLoop l = Hole(m);
            double top = l.Vertices.Max(v => m.GetVertex(v).z), low = l.Vertices.Min(v => m.GetVertex(v).z), radius = l.Vertices.Max(v => m.GetVertex(v).Length);
            Assert.Equal(0.6, top - low, 1e-9);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            double want = Math.Max(0, Math.Max(Heights(m, f).Max() - top, low - Heights(m, f).Min())) / (2 * radius);
            Assert.Equal(want, f.FillRise, 1e-9);
            Assert.True(steep == 0 ? f.FillRise == 0 : f.FillRise > 0.1, $"{f.FillRise}");
        }

        [Theory]
        [MemberData(nameof(Frames))]
        public void TheRise_IsTheSameInEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Horn(0.2, 0.1), b = Invariance.Transformed(a, s);
            SmoothedHoleFill f = Fill(a), g = Fill(b);
            Assert.True(f.Apply() && g.Apply());
            Assert.True(f.FillRise > 0.1);
            if (s.IsExact) Assert.Equal(f.FillRise, g.FillRise);
            else Assert.Equal(f.FillRise, g.FillRise, 1e-3);     // (the remeshing differs in the last digits, so the fill does)
        }

        [Fact]
        public void AFlatFill_ABareOne_AndOneTriangle_DoNotRise()
        {
            DMesh3 m = Horn(0.4);
            SmoothedHoleFill f = Fill(m);
            f.EnableLaplacianSmooth = false;
            Assert.True(f.Apply());
            Assert.Equal(0, f.FillRise, 1e-12);

            DMesh3 one = Horn(0.4);
            Assert.True(Fill(one).Apply());
            one.RemoveTriangle(one.TriangleIndices().First(), true, false);
            SmoothedHoleFill g = Fill(one);
            Assert.True(g.Apply());
            Assert.Single(g.FillTriangles);
            Assert.Equal(0, g.FillRise, 1e-12);
        }

        [Fact]
        public void WithTheSurroundingsRemeshed_AndAfterAFailure_ThereIsNoRise()
        {
            DMesh3 m = Horn(0.1), n = Horn(0.1);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            double first = f.FillRise;
            Assert.True(first > 0);
            // the same instance on the same hole again
            f.Mesh = n; f.FillLoop = Hole(n);
            Assert.True(f.Apply());
            Assert.Equal(first, f.FillRise);
            f.FillLoop = null;
            Assert.False(f.Apply());        // (closed now)
            Assert.True(double.IsNaN(f.FillRise));

            DMesh3 ball = new Sphere3Generator_NormalizedCube { EdgeVertices = 20, Radius = 1 }.Generate().MakeDMesh();
            foreach (int t in ball.TriangleIndices().ToArray())
                if (ball.GetTriCentroid(t).Distance(new Vector3d(0.95, 0.17, -0.17).Normalized) < 0.35) ball.RemoveTriangle(t, true, false);
            SmoothedHoleFill g = Fill(ball);
            g.KeepSurroundings = false;
            Assert.True(g.Apply());
            Assert.True(g.SurroundingsRemeshed);
            Assert.True(double.IsNaN(g.FillRise));
        }

        [Fact]
        public void AutoHoleFill_PassesTheRiseOn()
        {
            DMesh3 m = Horn(0.2), alone = Horn(0.2);
            SmoothedHoleFill s = Fill(alone);
            s.ConstrainToHoleInterior = true;
            Assert.True(s.Apply());
            var f = new AutoHoleFill(m, Hole(m)) { TargetEdgeLength = s.TargetEdgeLength, SkipMinimal = true, LiepaMaxLoopVertices = 3 };
            Assert.True(double.IsNaN(f.FillRise));
            Assert.True(f.Apply());
            Assert.Equal("smoothed", f.UsedFill);
            Assert.Equal(s.FillRise, f.FillRise);
            DMesh3 n = Horn(0.2);
            f.Mesh = n; f.FillLoop = Hole(n); f.SkipMinimal = false;
            Assert.True(f.Apply());
            Assert.Equal("minimal", f.UsedFill);
            Assert.True(double.IsNaN(f.FillRise));
        }
    }
}
