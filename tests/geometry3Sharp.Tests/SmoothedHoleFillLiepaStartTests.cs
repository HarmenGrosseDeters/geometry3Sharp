using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #2749: the attempts of SmoothedHoleFill from the triangulation of LiepaHoleFill (what a user sees: SmoothedHoleFillLiepaStartBaseTests)
    public class SmoothedHoleFillLiepaStartTests
    {
        static SmoothedHoleFill Fill(DMesh3 m, EdgeLoop l, bool inner, bool liepa = true)
            => new SmoothedHoleFill(m, l) { TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(l), ConstrainToHoleInterior = inner, startFromLiepa = liepa };

        static void SameMesh(DMesh3 a, DMesh3 b, Func<Vector3d, Vector3d> map = null)
        {
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            foreach (int t in a.TriangleIndices()) Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
            foreach (int v in a.VertexIndices()) Assert.Equal(map == null ? a.GetVertex(v) : map(a.GetVertex(v)), b.GetVertex(v));
        }

        // three edge lengths from the fan (the target is the mean edge, one of the factors), then the same three, then the triangulation itself
        [Theory]
        [InlineData(10, 4)] [InlineData(44, 5)] [InlineData(94, 6)] [InlineData(4, 7)] [InlineData(1147, 7)]
        public void TheAttempts_ComeInOrder(int seed, int attempts)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop l), old = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop lo);
            SmoothedHoleFill f0 = Fill(old, lo, true, false);
            Assert.False(f0.Apply());
            Assert.Equal(3, f0.AttemptCount);
            SmoothedHoleFill f = Fill(m, l, true);
            Assert.True(f.Apply());
            Assert.Equal(attempts, f.AttemptCount);
            if (attempts == 7) {        // the same triangles as LiepaHoleFill makes, no new vertex
                DMesh3 q = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop lq);
                Assert.True(new LiepaHoleFill(q, lq).Apply());
                Assert.Equal(Triples(q, q.TriangleIndices()), Triples(m, m.TriangleIndices()));
                Assert.Empty(f.FillVertices);
            } else
                Assert.NotEmpty(f.FillTriangles);
        }

        static IEnumerable<string> Triples(DMesh3 m, IEnumerable<int> tris) => tris.Select(t => m.GetTriangle(t)).Select(t => {
            int k = t.a < t.b && t.a < t.c ? 0 : t.b < t.c ? 1 : 2;     // (the smallest id first, orientation kept)
            return t[k] + "," + t[(k + 1) % 3] + "," + t[(k + 2) % 3];
        }).OrderBy(x => x, StringComparer.Ordinal).ToList();

        // where a fan is sound nothing changes: the same triangles under the same ids
        [Fact]
        public void AHoleThatTheFanFills_IsFilledAsBefore()
        {
            int same = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3 a = Try(seed, false, out bool ok);
                if (!ok) continue;
                SameMesh(a, Try(seed, true, out bool ok2));
                Assert.True(ok2);
                ++same;
            }
            Assert.True(same > 20, "same " + same);
        }

        static DMesh3 Try(int seed, bool liepa, out bool ok)
        {
            DMesh3 m;
            EdgeLoop l;
            ok = false;
            try { m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out l); } catch (Exception) { return null; }    // (the removed triangles left no single hole)
            ok = Fill(m, l, true, liepa).Apply();
            return m;
        }

        public static IEnumerable<object[]> Frames() => Similarity.All().SelectMany(s => new[] { new object[] { s.Name, 10, true }, new object[] { s.Name, 4, true }, new object[] { s.Name, 1010, false }, new object[] { s.Name, 73, false } });

        [Theory]
        [MemberData(nameof(Frames))]
        public void IsInvariantUnderSimilarities(string name, int seed, bool inner)
        {
            Similarity s = Similarity.All().First(x => x.Name == name);
            DMesh3 a = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop la), b = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop lb);
            double edge = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(la);
            foreach (int v in b.VertexIndices().ToList()) b.SetVertex(v, s.Apply(b.GetVertex(v)));
            Assert.True(Fill(a, la, inner).Apply());
            Assert.True(new SmoothedHoleFill(b, lb) { TargetEdgeLength = s.ApplyLength(edge), ConstrainToHoleInterior = inner }.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
            if (s.Name.StartsWith("scale 2^") || s.Name == "identity") SameMesh(a, b, s.Apply);
        }

        // one instance used for two holes: the triangulation of the first is not used for the second. And a repeated run gives the same mesh
        [Fact]
        public void AnInstanceUsedAgain_FillsTheNewHole()
        {
            DMesh3 a = SmoothedHoleFillUnevenHoleTests.UnevenBox(4, out EdgeLoop la), b = SmoothedHoleFillUnevenHoleTests.UnevenBox(1147, out EdgeLoop lb), b2 = SmoothedHoleFillUnevenHoleTests.UnevenBox(1147, out EdgeLoop lb2);
            SmoothedHoleFill f = Fill(a, la, true);
            Assert.True(f.Apply());
            f.Mesh = b; f.FillLoop = lb; f.TargetEdgeLength = SmoothedHoleFillLiepaStartBaseTests.MeanEdge(lb);
            Assert.True(f.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b, true));
            Assert.True(Fill(b2, lb2, true).Apply());
            SameMesh(b2, b);
        }

        // the default fill of a thin part: replaced by the inner fill, and put back exactly when that one is declined
        [Theory]
        [InlineData(73)] [InlineData(1057)] [InlineData(2129)]
        public void AnUncheckedDefaultFill_IsReplaced_OrKeptWhereNothingElseIsPossible(int seed)
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop l);
            SmoothedHoleFill f = Fill(m, l, false);
            Assert.True(f.Apply());
            Assert.True(f.ConstrainedFallbackUsed);
            Assert.False(f.VolumeGuardRetried);

            DMesh3 off = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop lo), kept = SmoothedHoleFillUnevenHoleTests.UnevenBox(seed, out EdgeLoop lk);
            SmoothedHoleFill f0 = Fill(off, lo, false); f0.FallBackToConstrained = false; f0.VolumeGuard = 0;
            Assert.True(f0.Apply());            // the old behaviour
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(off, true));
            SmoothedHoleFill f1 = Fill(kept, lk, false); f1.DeclineConstrainedForTests = true;
            Assert.True(f1.Apply());
            Assert.False(f1.ConstrainedFallbackUsed);
            SameMesh(off, kept);
        }

        // with an offset the inner fill is no replacement (its extrusion is not checked): the fill stays as it was
        [Fact]
        public void WithAnOffset_TheFillIsNotReplaced()
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(130, out EdgeLoop l), old = SmoothedHoleFillUnevenHoleTests.UnevenBox(130, out EdgeLoop lo);
            SmoothedHoleFill f = Fill(m, l, false), f0 = Fill(old, lo, false);
            foreach (SmoothedHoleFill x in new[] { f, f0 }) { x.OffsetDistance = 0.001; x.OffsetDirection = Vector3d.AxisZ; }
            f0.FallBackToConstrained = false;
            Assert.True(f0.Apply());
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(old, true));     // (it has a reason to be replaced)
            Assert.True(f.Apply());
            Assert.False(f.ConstrainedFallbackUsed);
            SameMesh(old, m);
        }

        // a ConfigureRemesherF that changes the mesh outside its region: the fill cannot be undone completely, so it is not tried
        [Fact]
        public void AFillThatReachedBeyondTheRecord_IsKept()
        {
            DMesh3 m = SmoothedHoleFillUnevenHoleTests.UnevenBox(2129, out EdgeLoop l);
            SmoothedHoleFill f = Fill(m, l, false);
            int newIds = 0;
            f.ConfigureRemesherF = (r, first) => { if (!first) newIds += SmoothedHoleFillVolumeGuardTests.PokeAround(m, ((RegionRemesher)r).CurrentBaseTriangles); };
            Assert.True(f.Apply());
            Assert.True(newIds > 0);
            Assert.NotEqual("", MeshRobustRepair.NotCleanReason(m, true));       // (it has a reason to be replaced)
            Assert.False(f.ConstrainedFallbackUsed);
            Assert.False(f.RestoreIncomplete);
            Assert.True(m.IsClosed());
        }
    }
}
