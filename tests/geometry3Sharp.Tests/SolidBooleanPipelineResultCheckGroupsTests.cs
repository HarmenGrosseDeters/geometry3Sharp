using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Check = gs.SolidBooleanPipeline.ResultCheck;

namespace geometry3Sharp.Tests
{
    /// <summary> how the result check of SolidBooleanPipeline joins the parts of a file whose boxes meet: a file with every triangle apart has as many parts as triangles </summary>
    public class SolidBooleanPipelineResultCheckGroupsTests
    {
        static Check.Group Of(int name, AxisAlignedBox3d box) => new Check.Group { Box = box, Reach = box, Triangles = 1, Parts = new List<List<int>> { new List<int> { name } } };

        // the same groups, with their parts in the same order (the random points of the check follow it), as with a list that is copied at each step
        [Fact]
        public void Groups_HaveTheirPartsInTheOrderOfCopiedLists()
        {
            int large = 0;
            for (int seed = 0; seed < 200; ++seed) {
                var rnd = new Random(seed);
                var boxes = new List<Check.Group>();
                double size = 0.02 + 0.3 * rnd.NextDouble();
                for (int i = 0; i < 60; ++i) {
                    var min = new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble());
                    boxes.Add(Of(i, new AxisAlignedBox3d(min, min + size * rnd.NextDouble() * Vector3d.One)));
                }
                long limit = seed % 4 == 0 ? 300 : 1000000;
                string expected = Names(Copied(boxes, limit)), joined = Names(Check.Merged(boxes, limit));
                Assert.Equal(expected, joined);
                Assert.All(boxes, b => Assert.Single(b.Parts));     // (the groups given stay as they are)
                large += Check.Merged(boxes, limit).Max(g => g.Parts.Count) > 5 ? 1 : 0;
            }
            Assert.InRange(large, 50, 200);
        }

        static string Names(List<Check.Group> groups) => string.Join(" | ", groups.Select(g => g.Triangles + ":" + string.Join(",", g.Parts.Select(p => p[0])) + "@" + g.Box + g.Reach));

        // what Check.Merged has to give, written with a copy of all parts for every box that is added
        static List<Check.Group> Copied(List<Check.Group> groups, long tests)
        {
            for (int before = int.MaxValue; groups.Count < before && tests > 0 || before == int.MaxValue; ) {
                before = groups.Count;
                List<Check.Group> done = new List<Check.Group>(), active = new List<Check.Group>();
                var order = new List<Check.Group>(groups);
                order.Sort((a, b) => a.Reach.Min.CompareTo(b.Reach.Min));
                foreach (Check.Group next in order) {
                    var g = new Check.Group { Box = next.Box, Reach = next.Reach, Triangles = next.Triangles, Parts = new List<List<int>>(next.Parts) };
                    foreach (Check.Group h in active.ToList())
                        if (tests-- <= 0 || h.Reach.Intersects(g.Reach)) {
                            g.Box.Contain(h.Box);
                            g.Reach.Contain(h.Reach);
                            g.Triangles += h.Triangles;
                            g.Parts.AddRange(h.Parts);
                            active.Remove(h);
                        } else if (h.Reach.Max.x < next.Reach.Min.x) {
                            done.Add(h);
                            active.Remove(h);
                        }
                    active.Add(g);
                }
                done.AddRange(active);
                groups = done;
            }
            return groups;
        }

        // a surface of n loose triangles is one group that grows by one part at a time. Copied at each step that was 8 n^2 / 2 bytes, 40 s for two files with 95,000 triangles
        [Fact]
        public void ALongRowOfLooseParts_IsJoinedInMemoryThatGrowsWithTheirNumber()
        {
            const int n = 20000;
            var row = new List<Check.Group>();
            for (int i = 0; i < n; ++i)
                row.Add(Of(i, new AxisAlignedBox3d(new Vector3d(i, 0, 0), new Vector3d(i + 1.5, 1, 1))));
            long before = GC.GetAllocatedBytesForCurrentThread();
            List<Check.Group> one = Check.Merged(row, long.MaxValue);
            long used = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(n, Assert.Single(one).Parts.Count);
            Assert.Equal(n, one[0].Triangles);
            Assert.True(used < 2000L * n, used + " bytes");
        }
    }
}
