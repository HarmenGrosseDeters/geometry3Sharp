using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: the smoothing can swell a fill to many times its area. The remeshing then makes tens of thousands to millions of triangles, and the
    // check declines the fill; that was repeated with every edge length
    public class SmoothedHoleFillBlownUpTests
    {
        const int N0 = 64;

        // a horn, closed at the bottom and open at the top, whose wall rises 'steep' over 0.02 in each ring: the smoothed fill rises far above the
        // hole. With a lid (a box of its own above the hole) the fill runs into it. gentle: so many rings at the hole rise 0.05 only
        static DMesh3 Horn(double steep, bool lid, int N = N0, int gentle = 0)
        {
            int rings = 4 + gentle;
            double Depth(int k) => 0.05 * Math.Min(k, gentle) + steep * Math.Max(0, k - gentle);
            var m = new DMesh3();
            for (int k = 0; k < rings; ++k)
                for (int i = 0; i < N; ++i) {
                    double t = 2 * Math.PI * i / N, r = 1 + 0.02 * k;
                    m.AppendVertex(new Vector3d(r * Math.Cos(t), r * Math.Sin(t), -Depth(k)));
                }
            for (int k = 0; k + 1 < rings; ++k)
                for (int i = 0; i < N; ++i) {
                    int j = (i + 1) % N;
                    m.AppendTriangle(k * N + i, (k + 1) * N + i, (k + 1) * N + j);
                    m.AppendTriangle(k * N + i, (k + 1) * N + j, k * N + j);
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -Depth(rings - 1)));
            for (int i = 0; i < N; ++i)
                m.AppendTriangle(bottom, (rings - 1) * N + (i + 1) % N, (rings - 1) * N + i);
            if (lid) {
                var g = new GridBox3Generator { Box = new Box3d(new Vector3d(0.2, 0.1, 1.5), new Vector3d(3, 3, 0.1)), EdgeVertices = 3, NoSharedVertices = false };
                g.Generate();
                new MeshEditor(m).AppendMesh(g.MakeDMesh());
            }
            return m;
        }

        static SmoothedHoleFill Fill(DMesh3 m)
        {
            EdgeLoop l = Assert.Single(new MeshBoundaryLoops(m));
            return new SmoothedHoleFill(m, l) { TargetEdgeLength = l.Vertices.Select((v, i) => m.GetVertex(v).Distance(m.GetVertex(l.Vertices[(i + 1) % l.Vertices.Length]))).Average() };
        }

        static IEnumerable<string> Triples(DMesh3 m, IEnumerable<int> tris) => tris.Select(t => m.GetTriangle(t)).Select(t => string.Join(" ", new[] { t.a, t.b, t.c }.OrderBy(x => x))).OrderBy(x => x);

        [Fact]
        public void AFillThatRunsFarThroughTheMesh_IsDeclinedOnce_AndTheBareTriangulationTaken()
        {
            DMesh3 m = Horn(2, true), bare = Horn(2, true);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);        // (7 before, with 180,000 triangles made for nothing)
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Empty(f.FillVertices);
            Assert.False(f.SurroundingsRemeshed);
            var liepa = new LiepaHoleFill(bare, new MeshBoundaryLoops(bare)[0]);
            Assert.True(liepa.Apply(), liepa.FailureReason);
            Assert.Equal(Triples(bare, bare.TriangleIndices()), Triples(m, m.TriangleIndices()));
        }

        // a fill that swells as much but is in nobody's way is what the caller asked for: it stays
        [Fact]
        public void AFillThatRisesFar_ButMeetsNothing_Stays()
        {
            DMesh3 m = Horn(2, false);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(1, f.AttemptCount);
            Assert.True(f.FillTriangles.Length > 10000);
            Assert.True(m.IsClosed());
            Assert.True(f.FillTriangles.Max(t => m.GetTriCentroid(t).z) > 3);
        }

        // (22 s to 60 s before, all seven attempts)
        [Fact]
        public void AFillThatRisesFartherStill_IsDeclinedOnce_AlsoIfItMeetsNothing()
        {
            DMesh3 m = Horn(8, false);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.Equal(N0 - 2, f.FillTriangles.Length);
        }

        // the fill that also remeshes the surroundings ends as early; without another way to fill the hole the mesh is put back
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void WithTheSurroundings_ItIsDeclinedToo(bool fallBack)
        {
            DMesh3 m = Horn(2, true, N0, 2), before = Horn(2, true, N0, 2);
            SmoothedHoleFill f = Fill(m);
            f.KeepSurroundings = false;
            f.FallBackToConstrained = fallBack;
            Assert.Equal(fallBack, f.Apply());
            Assert.Equal(fallBack, f.ConstrainedFallbackUsed);
            Assert.False(f.RestoreIncomplete);
            Assert.Equal(fallBack ? 2 : 1, f.AttemptCount);
            Assert.True(f.MostTriangles < 10000, $"{f.MostTriangles}");
            if (fallBack) { Assert.Equal("", MeshRobustRepair.NotCleanReason(m)); return; }
            Assert.Equal(Triples(before, before.TriangleIndices()), Triples(m, m.TriangleIndices()));
            foreach (int v in before.VertexIndices()) Assert.Equal(before.GetVertex(v), m.GetVertex(v));
        }

        // a small one is remeshed and checked as before (no time to save); the second case passes 10,000 triangles with the third length only
        [Theory]
        [InlineData(1, N0, 7)] [InlineData(2, 44, 4)]
        public void AFillOfFewTriangles_IsStillTried(double steep, int n, int attempts)
        {
            DMesh3 m = Horn(steep, true, n);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            Assert.Equal(attempts, f.AttemptCount);
        }

        [Fact]
        public void TheSameInstance_Twice()
        {
            DMesh3 m = Horn(2, true);
            SmoothedHoleFill f = Fill(m);
            Assert.True(f.Apply());
            List<string> first = Triples(m, f.FillTriangles).ToList();
            foreach (int t in f.FillTriangles) m.RemoveTriangle(t, false, false);
            f.FillLoop = new MeshBoundaryLoops(m)[0];
            Assert.True(f.Apply());
            Assert.Equal(2, f.AttemptCount);
            Assert.Equal(first, Triples(m, f.FillTriangles));
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void EveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Horn(2, true), b = Invariance.Transformed(a, s);
            SmoothedHoleFill fa = Fill(a), fb = Fill(b);
            Assert.True(fa.Apply());
            Assert.True(fb.Apply());
            Assert.Equal(2, fb.AttemptCount);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
            if (s.IsExact) {
                Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
                foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
            }
        }
    }
}
