using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MaxRetryWork (#2809): the opt-in deterministic work cap of the failure tiers, and the reuse of identical remeshed copies </summary>
    public class QuadRemesherWorkCapTests
    {
        static QuadRemesher Run(DMesh3 m, double edge, long cap, bool parallel = true, bool reuse = true, bool ladder = false)
        {
            var q = new QuadRemesher(m) { TargetEdgeLength = edge, RetryFinerScales = true, RetryAdaptedEdge = true, RetryAlignCreases = ladder, MaxRetryWork = cap, Parallel = parallel, ReuseCopies = reuse };
            q.Compute();
            return q;
        }

        static bool SameVertices(DMesh3 a, DMesh3 b)
        {
            if (a == null || b == null) return a == b;
            if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount) return false;
            foreach (int v in a.VertexIndices()) { if (!b.IsVertex(v)) return false; Vector3d p = a.GetVertex(v), q = b.GetVertex(v); if (p.x != q.x || p.y != q.y || p.z != q.z) return false; }
            foreach (int t in a.TriangleIndices()) { if (!b.IsTriangle(t) || a.GetTriangle(t) != b.GetTriangle(t)) return false; }
            return true;
        }

        [Fact]
        public void TheCapIsOffByDefault() => Assert.Equal(0L, new QuadRemesher(QuadRemesherAdaptedEdgeTests.Slab(4.0, 16)).MaxRetryWork);

        // work is counted with and without a cap; a cap that is not reached changes nothing, bit for bit
        [Fact]
        public void UnreachedCap_IsTheSameBitForBit()
        {
            DMesh3 m = QuadRemesherAdaptedEdgeTests.Slab(2.0, 24);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher off = Run(new DMesh3(m), edge, 0);
            Assert.True(off.WorkUsed > m.TriangleCount, "work " + off.WorkUsed);
            Assert.False(off.RetryCapReached);
            QuadRemesher big = Run(new DMesh3(m), edge, 100 * off.WorkUsed);   // (the size estimate of a copy is an upper bound, so well above the work used)
            Assert.False(big.RetryCapReached);
            Assert.Equal(off.WorkUsed, big.WorkUsed);
            Assert.Equal(QuadRemesherAdaptedEdgeTests.HashOf(off), QuadRemesherAdaptedEdgeTests.HashOf(big));
            Assert.Equal(off.Status, big.Status);
        }

        // a cap of the first run's work stops every failure tier: the refused default result stays, no tier starts, the work is the first run's
        [Fact]
        public void ReachedCap_StopsTheTiers()
        {
            DMesh3 m = QuadRemesherAdaptedEdgeTests.Slab(2.0, 24);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher free = Run(new DMesh3(m), edge, 0);
            Assert.Equal(QuadRemeshStatus.Success, free.Status);   // (a failure tier closes the uncapped run)
            QuadRemesher capped = Run(new DMesh3(m), edge, 1);
            Assert.True(capped.RetryCapReached);
            Assert.Equal(QuadRemeshStatus.NoFaces, capped.Status);
            Assert.Equal(0.0, capped.AdaptedEdgeLength);
            Assert.Equal(1.0, capped.FinerScale);
            Assert.False(capped.RemeshedRun);
            Assert.True(capped.WorkUsed < free.WorkUsed, capped.WorkUsed + " vs " + free.WorkUsed);
            // (a cap just above the first run's work lets a tier start, but its remeshed copy, whose size estimate does not fit, is not made)
            QuadRemesher tight = Run(new DMesh3(m), edge, capped.WorkUsed + 1);
            Assert.True(tight.RetryCapReached);
            Assert.Equal(0, tight.CopiesMade);
            Assert.False(tight.RemeshedRun);
            // (a cap between the two: the work stays within the cap plus the one run that started below it)
            long mid = capped.WorkUsed + (free.WorkUsed - capped.WorkUsed) / 2;
            QuadRemesher part = Run(new DMesh3(m), edge, mid);
            Assert.True(part.RetryCapReached || part.Status == QuadRemeshStatus.Success);
            // (a tier that is skipped for its size may leave room for a cheaper later one, so the work may differ from the uncapped run's; it is deterministic)
            Assert.Equal(part.WorkUsed, Run(new DMesh3(m), edge, mid).WorkUsed);
        }

        // reuse (Compute twice), determinism, serial equals parallel
        [Fact]
        public void CappedRun_IsReusableDeterministicAndSerialEqualsParallel()
        {
            DMesh3 m = QuadRemesherAdaptedEdgeTests.Slab(2.0, 24);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher first = Run(new DMesh3(m), edge, 1);
            long w = first.WorkUsed; ulong h = QuadRemesherAdaptedEdgeTests.HashOf(first);
            first.Compute();
            Assert.Equal(w, first.WorkUsed);
            Assert.Equal(h, QuadRemesherAdaptedEdgeTests.HashOf(first));
            Assert.Equal(w, Run(new DMesh3(m), edge, 1, parallel: false).WorkUsed);
            Assert.Equal(h, QuadRemesherAdaptedEdgeTests.HashOf(Run(new DMesh3(m), edge, 1, parallel: false)));
            // (a second Compute() starts its work count again)
            QuadRemesher free = Run(new DMesh3(m), edge, 0);
            long wf = free.WorkUsed; free.Compute();
            Assert.Equal(wf, free.WorkUsed);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        // the work is a count of triangles, the same at every 2^k scale
        [Theory, MemberData(nameof(Frames))]
        public void Work_IsInvariantUnderSimilarities(string frame)
        {
            Similarity sim = Similarity.ByName(frame);
            DMesh3 m = QuadRemesherAdaptedEdgeTests.Slab(2.0, 24);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher b = Run(new DMesh3(m), edge, 0);
            QuadRemesher q = Run(Invariance.Transformed(m, sim), sim.Scale * edge, 0);
            if (sim.IsExact) Assert.Equal(b.WorkUsed, q.WorkUsed);
        }

        // two copies with the same feature edges (a box: every angle below 90 degrees pins the same edges) are one copy, bit for bit as made again
        [Fact]
        public void IdenticalFeatureSets_ReuseTheCopy_BitForBit()
        {
            DMesh3 m = QuadRemesherAdaptedEdgeTests.Slab(10.0, 12);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            var q = new QuadRemesher(m) { TargetEdgeLength = edge };
            DMesh3 a = q.MakeCopy(m, edge, 60);
            DMesh3 b = q.MakeCopy(m, edge, 45);
            Assert.NotNull(a);
            Assert.Equal(1, q.CopiesMade);
            Assert.Equal(1, q.CopiesReused);
            Assert.True(SameVertices(a, b));
            Assert.False(ReferenceEquals(a, b));
            Assert.True(SameVertices(b, QuadRemesher.RemeshedCopy(m, edge, 45)), "the reused copy is the copy made again");
            // (the copy is the caller's own: changing it does not change a later reuse)
            b.SetVertex(b.VertexIndices().First(), new Vector3d(1e9, 0, 0));
            Assert.True(SameVertices(q.MakeCopy(m, edge, 30), QuadRemesher.RemeshedCopy(m, edge, 30)));
        }

        // other feature sets, another edge or no features are other copies
        [Fact]
        public void OtherFeatureSets_AreOtherCopies()
        {
            DMesh3 m = QuadRemesherAdaptedEdgeTests.Slab(10.0, 12);
            double edge = 0.1 * m.GetBounds().DiagonalLength;
            var q = new QuadRemesher(m) { TargetEdgeLength = edge };
            DMesh3 withFeatures = q.MakeCopy(m, edge, 60);
            DMesh3 noFeatureEdges = q.MakeCopy(m, edge, 100);   // (the box edges are 90 degrees: no feature at 100)
            DMesh3 plain = q.MakeCopy(m, edge, -1);
            DMesh3 finer = q.MakeCopy(m, 0.8 * edge, 60);
            Assert.Equal(4, q.CopiesMade);
            Assert.Equal(0, q.CopiesReused);
            Assert.True(SameVertices(noFeatureEdges, QuadRemesher.RemeshedCopy(m, edge, 100)));
            Assert.True(SameVertices(plain, QuadRemesher.RemeshedCopy(m, edge, -1)));
            Assert.True(SameVertices(finer, QuadRemesher.RemeshedCopy(m, 0.8 * edge, 60)));
            Assert.True(SameVertices(withFeatures, QuadRemesher.RemeshedCopy(m, edge, 60)));
        }

        // the results with copy reuse switched off are the same as with it
        [Fact]
        public void ReuseOff_GivesTheSameResult()
        {
            DMesh3 m = QuadRemesherAdaptedEdgeTests.Slab(2.0, 24);
            double edge = 0.04 * m.GetBounds().DiagonalLength;
            QuadRemesher on = Run(new DMesh3(m), edge, 0, ladder: true);
            QuadRemesher off = Run(new DMesh3(m), edge, 0, reuse: false, ladder: true);
            Assert.Equal(QuadRemesherAdaptedEdgeTests.HashOf(off), QuadRemesherAdaptedEdgeTests.HashOf(on));
            Assert.Equal(off.WorkUsed >= on.WorkUsed, true);
            Assert.Equal(0, off.CopiesReused);
        }
    }
}
