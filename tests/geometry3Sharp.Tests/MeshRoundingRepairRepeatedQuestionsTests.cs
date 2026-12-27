using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// What a rounding repair is not asked twice: the side of a part (MeshRoundingRepair.no_corner_stays), and the whole rounding of a mesh that was rounded before
    /// (MeshRobustRepairResolves.Round). The answers are the same as if asked anew, bit for bit
    /// </summary>
    public class MeshRoundingRepairRepeatedQuestionsTests
    {
        static MeshRoundingRepair Rounded(DMesh3 m, bool anew)
        {
            MeshRoundingRepair.AskPartsAnewOnThisThread = anew;
            try {
                var r = new MeshRoundingRepair(new DMesh3(m)) { MaxPairTests = 20000 };
                r.Apply();
                return r;
            } finally {
                MeshRoundingRepair.AskPartsAnewOnThisThread = false;
            }
        }

        // a box of n x n squares per side, some of its corners moved by a little: folds and crossings to repair
        static DMesh3 Rough(Random r, Vector3d centre, double half, int n, double move)
        {
            DMesh3 m = MeshRobustRepairResolvesTests.Box(centre, half, n);
            foreach (int v in m.VertexIndices())
                if (r.Next(3) == 0)
                    m.SetVertex(v, m.GetVertex(v) + move * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
            return m;
        }

        // rough boxes, and small parts on their walls, stored once, twice or inside out as well: all corners of a copy lie on the other one
        static DMesh3 Scene(int seed)
        {
            var r = new Random(seed);
            var parts = new List<DMesh3> { Rough(r, Vector3d.Zero, 1, 2, 1e-9) };
            for (int i = 0; i < 6; ++i) {
                var at = new Vector3d(r.Next(-2, 3), r.Next(-2, 3), 2) / 2;
                DMesh3 small = Rough(r, at, r.Next(2) == 0 ? 0.125 : 1e-9 * (1 + r.Next(8)), 2, r.Next(2) * 1e-10);
                parts.Add(small);
                if (r.Next(2) == 0) parts.Add(new DMesh3(small));
                if (r.Next(4) == 0) parts.Add(MeshRobustRepairResolvesTests.Reversed(small));
            }
            return MeshRobustRepairResolvesTests.Joined(parts.ToArray());
        }

        [Fact]
        public void TheSideOfAPart_IsTheSameAsAskedAnew()
        {
            long rays = 0, raysAnew = 0, judged = 0, judgedAnew = 0, refused = 0;
            for (int seed = 0; seed < 60; ++seed) {
                DMesh3 m = Scene(seed);
                MeshRoundingRepair anew = Rounded(m, true), now = Rounded(m, false);
                Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(anew.Mesh), MeshRoundingRepairPartnerListsTests.Hash(now.Mesh));
                Assert.Equal((anew.Evaluations, anew.PartJumpsRefused, anew.RemainingIntersections, anew.ExactPairTests), (now.Evaluations, now.PartJumpsRefused, now.RemainingIntersections, now.ExactPairTests));
                rays += now.PartRays; raysAnew += anew.PartRays;
                judged += now.CornersJudged; judgedAnew += anew.CornersJudged;
                refused += now.PartJumpsRefused;
            }
            string all = $"rays {rays} of {raysAnew}, corners {judged} of {judgedAnew}, refused {refused}";
            Assert.True(3 * judged < 2 * judgedAnew && 2 * rays < raysAnew && refused > 0, all);
        }

        // #4338: a part above the limit is not judged. Its vertices are not counted again for every proposed edit beside it
        [Fact]
        public void ThatAPartIsTooLarge_IsNotCountedAgain()
        {
            long counted = 0, countedAnew = 0;
            foreach (Similarity s in Similarity.All()) {
                var r = new Random(3);
                // (1,538 vertices, and small parts on one of its walls)
                var parts = new List<DMesh3> { Rough(r, Vector3d.Zero, 1, 16, 1e-12) };
                for (int i = 0; i < 40; ++i)
                    parts.Add(Rough(r, new Vector3d(1, (i % 7 - 3) / 4.0, (i / 7 - 3) / 4.0), 1e-9 * (1 + i % 3), 2, 1e-9));
                DMesh3 m = Invariance.Transformed(MeshRobustRepairResolvesTests.Joined(parts.ToArray()), s);
                MeshRoundingRepair anew = Rounded(m, true), now = Rounded(m, false);
                Assert.Equal(MeshRoundingRepairPartnerListsTests.Hash(anew.Mesh), MeshRoundingRepairPartnerListsTests.Hash(now.Mesh));
                Assert.Equal((anew.Evaluations, anew.PartJumpsRefused, anew.RemainingIntersections, anew.ExactPairTests), (now.Evaluations, now.PartJumpsRefused, now.RemainingIntersections, now.ExactPairTests));
                Assert.True(now.Collapses > 100, s.Name);
                counted += now.PartVerticesCounted; countedAnew += anew.PartVerticesCounted;
            }
            Assert.True(countedAnew > 100000 && 3 * counted < countedAnew, $"counted {counted} of {countedAnew}");
        }

        // two boxes that touch at a corner, their vertices there a rounding apart, crossed by the corner of a third one
        static DMesh3 Touching()
        {
            var r = new Random(5);
            return MeshRobustRepairResolvesTests.Joined(Rough(r, Vector3d.Zero, 1, 3, 1e-9), Rough(r, new Vector3d(1.5, 0.3, 0.2), 1, 3, 1e-9));
        }

        static string Key(DMesh3 m) { return MeshRobustRepairResolves.Key(m); }

        [Fact]
        public void ARoundingOfTheSameMesh_RunsOnce()
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 m = Invariance.Transformed(Touching(), s);
                var expected = new MeshRoundingRepair(new DMesh3(m));
                expected.Apply();
                Assert.NotEqual(Key(m), Key(expected.Mesh));

                var kept = new MeshRobustRepairResolves();
                for (int k = 0; k < 3; ++k) {
                    DMesh3 given = new DMesh3(m);
                    MeshRoundingRepair r = kept.Round(new MeshRoundingRepair(given), null);
                    Assert.Equal((k + 1, k), (kept.RoundingsAsked, kept.RoundingHits));
                    Assert.Equal(Key(expected.Mesh), Key(r.Mesh));
                    Assert.Equal((expected.Moves, expected.Flips, expected.Collapses, expected.RemainingIntersections, expected.VolumeAfter), (r.Moves, r.Flips, r.Collapses, r.RemainingIntersections, r.VolumeAfter));
                    // (what the caller does to its result stays there)
                    r.Mesh.SetVertex(r.Mesh.VertexIndices().First(), new Vector3d(7, 7, 7));
                    r.AbsoluteTolerance = 5;
                }
                // another setting is another question
                foreach (Func<DMesh3, MeshRoundingRepair> other in new Func<DMesh3, MeshRoundingRepair>[] {
                    g => new MeshRoundingRepair(g) { MaxDisplacement = 2e-5 }, g => new MeshRoundingRepair(g) { UlpFactor = 3 }, g => new MeshRoundingRepair(g) { AbsoluteTolerance = 1e-3 },
                    g => new MeshRoundingRepair(g) { MaxPairTests = 7 }, g => new MeshRoundingRepair(g) { PairTestsDefectScale = 0.125 }, g => new MeshRoundingRepair(g) { PairTestsMaxGrowth = 1.5 } }) {
                    int hits = kept.RoundingHits;
                    kept.Round(other(new DMesh3(m)), null);
                    Assert.Equal(hits, kept.RoundingHits);
                }
                foreach (List<int> separated in new[] { new List<int>(), new List<int> { 1 }, new List<int> { 2 } }) {
                    int hits = kept.RoundingHits;
                    kept.Round(new MeshRoundingRepair(new DMesh3(m)), separated);
                    Assert.Equal(hits, kept.RoundingHits);
                }
            }
        }

        // a mesh that the rounding leaves as it is: the caller's own mesh comes back
        [Fact]
        public void ACleanMesh_IsNotCopied()
        {
            DMesh3 m = MeshRobustRepairResolvesTests.Box(Vector3d.Zero, 1, 3);
            var kept = new MeshRobustRepairResolves();
            for (int k = 0; k < 2; ++k) {
                DMesh3 given = new DMesh3(m);
                Assert.Same(given, kept.Round(new MeshRoundingRepair(given), null).Mesh);
                Assert.Equal(Key(m), Key(given));
            }
            Assert.Equal(1, kept.RoundingHits);
        }

        [Fact]
        public void TheKeySet_IsASet()
        {
            var r = new Random(1);
            var set = new MeshRoundingRepair.KeySet();
            for (int round = 0; round < 200; ++round) {
                set.Clear();
                var expected = new HashSet<long>();
                int n = r.Next(5) == 0 ? 500 : r.Next(20);
                for (int i = 0; i < n; ++i) {
                    long key = ((long)r.Next(-3, 40) << 32) | (uint)r.Next(-20, 20);
                    Assert.Equal(expected.Contains(key), set.Contains(key));
                    Assert.Equal(expected.Add(key), set.Add(key));
                    Assert.Equal(expected.Count, set.Count);
                }
                Assert.All(expected, key => Assert.True(set.Contains(key)));
            }
        }
    }
}
