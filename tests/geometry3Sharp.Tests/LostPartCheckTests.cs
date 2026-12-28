using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // MeshRepairMetrics.LosesAPartOrCavity stops at the first lost part, and at each part as soon as its answer is certain (#2429): the same answer as with every part and every point asked
    public class LostPartCheckTests
    {
        // the check as it was: every part, up to 64 points in each, every winding number in full
        static bool EveryPartAsked(MeshRepairMetrics.SolidReference reading, MeshRepairMetrics.SolidReference result)
        {
            DMesh3 mesh = reading.Mesh;
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var parts = comps.Components.Select(c => {
                AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
                foreach (int t in c.Indices) b.Contain(mesh.GetTriBounds(t));
                return new KeyValuePair<double, int[]>(MeshRobustRepairLostParts.diagonal(b), c.Indices);
            }).ToList();
            double min = MeshRepairMetrics.MinComponentDiagonal * parts.Max(p => p.Key);
            parts = parts.Where(p => p.Key > 0 && p.Key >= min).OrderByDescending(p => p.Key).Take(1000).ToList();
            bool any = false;
            for (int k = 0; k < parts.Count; ++k) {
                var part = new DMesh3();
                var map = new Dictionary<int, int>();
                Func<int, int> vertex = v => map.TryGetValue(v, out int m) ? m : map[v] = part.AppendVertex(mesh.GetVertex(v));
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                foreach (int t in parts[k].Value) {
                    Index3i tri = mesh.GetTriangle(t);
                    part.AppendTriangle(vertex(tri.a), vertex(tri.b), vertex(tri.c));
                    box.Contain(mesh.GetTriBounds(t));
                }
                var own = new DMeshAABBTree3(part, true);
                var rnd = new Random(1 + 7919 * k);
                int inside = 0, covered = 0;
                for (int tries = 0; tries < 2048 && inside < 64; ++tries) {
                    var p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    double all = reading.Winding(p), without = all - reading.Counted(parts[k].Value[0], own.FastWindingNumber(p));
                    bool solid = all >= 0.75 && without <= 0.25;
                    if (solid == false && !(all <= 0.25 && without >= 0.75)) continue;
                    inside++;
                    if (result.Inside(p) == solid) covered++;
                }
                any |= inside >= 8 && 2 * covered < inside;
            }
            return any;
        }

        static DMesh3 Box(Vector3d center, double half) { return Box(center, half * Vector3d.One); }
        static DMesh3 Box(Vector3d center, Vector3d half)
        {
            DMesh3 m = new TrivialBox3Generator() { NoSharedVertices = false, Box = new Box3d(center, half) }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        static DMesh3 Together(IEnumerable<DMesh3> meshes)
        {
            var r = new DMesh3();
            foreach (DMesh3 m in meshes) MeshEditor.Append(r, m);
            return r;
        }
        // a body with parts beside it, across its wall and inside it: whole, open, or turned, as the wall of a cavity. The result has most of them, some smaller
        static void Scene(int seed, out DMesh3 input, out DMesh3 result)
        {
            var rnd = new Random(seed);
            var all = new List<DMesh3> { Box(Vector3d.Zero, 1) };
            var kept = new List<DMesh3> { Box(Vector3d.Zero, 1) };
            for (int i = 4 + rnd.Next(12); i > 0; --i) {
                var c = new Vector3d(2.4 * rnd.NextDouble() - 1.2, 2.4 * rnd.NextDouble() - 1.2, 2.4 * rnd.NextDouble() - 1.2);
                double half = 0.05 + 0.3 * rnd.NextDouble();
                DMesh3 part = Box(c, half), smaller = Box(c, half * (rnd.Next(3) == 0 ? 0.77 + 0.05 * rnd.NextDouble() : 1));
                if (rnd.Next(3) == 0) { part.ReverseOrientation(); smaller.ReverseOrientation(); }
                if (rnd.Next(3) == 0) part.RemoveTriangle(rnd.Next(12));
                all.Add(part);
                if (rnd.Next(25) > 0) kept.Add(smaller);
            }
            input = Together(all);
            result = Together(kept);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SameAnswerAsWithEveryPartAsked(bool nonzero)
        {
            int lost = 0, kept = 0;
            for (int seed = 0; seed < 60; ++seed) {
                Scene(seed, out DMesh3 input, out DMesh3 result);
                var reading = MeshRepairMetrics.SolidReference.Unoriented(input);
                if (nonzero) reading = reading.Nonzero();
                var solid = MeshRepairMetrics.SolidReference.Unoriented(result);
                bool expected = EveryPartAsked(reading, solid);
                Assert.True(expected == MeshRepairMetrics.LosesAPartOrCavity(reading, solid), "seed " + seed);
                if (expected) ++lost; else ++kept;
            }
            Assert.True(lost >= 10 && kept >= 3, lost + " lost, " + kept + " kept");
        }

        [Fact]
        public void SameAnswer_InEveryFrame()
        {
            for (int seed = 100; seed < 106; ++seed) {
                Scene(seed, out DMesh3 input, out DMesh3 result);
                foreach (Similarity s in Similarity.All()) {
                    var reading = MeshRepairMetrics.SolidReference.Unoriented(Invariance.Transformed(input, s));
                    var solid = MeshRepairMetrics.SolidReference.Unoriented(Invariance.Transformed(result, s));
                    Assert.True(EveryPartAsked(reading, solid) == MeshRepairMetrics.LosesAPartOrCavity(reading, solid), "seed " + seed + " " + s);
                }
            }
        }

        // a disk in the plane z = 3 that goes round its centre that often: a point on it has half that winding number
        static DMesh3 Disk(int rounds)
        {
            var m = new DMesh3();
            int n = 8 * rounds, c = m.AppendVertex(new Vector3d(0, 0, 3));
            for (int i = 0; i < n; ++i)
                m.AppendVertex(new Vector3d(Math.Cos(0.25 * Math.PI * i), Math.Sin(0.25 * Math.PI * i), 3));
            for (int i = 0; i < n; ++i)
                m.AppendTriangle(c, 1 + i, 1 + (i + 1) % n);
            return m;
        }

        // (#4433) a sheet has nothing to lose, whether it lies in a coordinate plane or not, and beside or in a body. A plate, however thin, is a part, and so is a sheet that covers itself
        [Fact]
        public void ASheet_HasNothingToLose_InEveryFrame()
        {
            DMesh3 body = Box(Vector3d.Zero, 1), plate = Box(new Vector3d(0, 0, 3), new Vector3d(1, 1, 0.02)), half = Box(new Vector3d(0, 0, 3), 2);
            half.RemoveTriangle(0);
            foreach (Similarity s in Similarity.All()) {
                Func<DMesh3[], MeshRepairMetrics.SolidReference> solid = m => MeshRepairMetrics.SolidReference.Unoriented(Invariance.Transformed(Together(m), s));
                foreach (bool turned in new[] { false, true }) {
                    DMesh3 sheet = Disk(1), twice = Disk(2);
                    if (turned) {
                        sheet.ReverseOrientation();
                        twice.ReverseOrientation();
                    }
                    Assert.False(MeshRepairMetrics.LosesAPartOrCavity(solid(new[] { body, sheet }), solid(new[] { body })), "beside " + s + " " + turned);
                    Assert.False(MeshRepairMetrics.LosesAPartOrCavity(solid(new[] { body, half, sheet }), solid(new[] { body, half })), "in an open one " + s + " " + turned);
                    Assert.True(EveryPartAsked(solid(new[] { body, twice }), solid(new[] { body })) == MeshRepairMetrics.LosesAPartOrCavity(solid(new[] { body, twice }), solid(new[] { body })), "twice " + s + " " + turned);
                }
                Assert.True(MeshRepairMetrics.LosesAPartOrCavity(solid(new[] { body, plate }), solid(new[] { body })), "plate " + s);
            }
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(MeshRepairMetrics.SolidReference.Unoriented(Together(new[] { body, Disk(2) })), MeshRepairMetrics.SolidReference.Unoriented(body)));
        }

        // (the whole file is not asked at the points of a sheet: hundreds of them took half of the time of a repair)
        [Theory]
        [InlineData(1, 0, false)]
        [InlineData(1, 1, false)]
        [InlineData(1, 2, false)]
        [InlineData(2, 0, true)]
        [InlineData(2, 1, true)]
        [InlineData(2, 2, true)]
        public void TheWhole_IsAskedOnlyWhereASheetCoversItself(int rounds, int axis, bool asked)
        {
            DMesh3 sheet = Disk(rounds);
            foreach (int v in sheet.VertexIndices()) {
                Vector3d p = sheet.GetVertex(v);
                sheet.SetVertex(v, axis == 0 ? new Vector3d(p.z, p.x, p.y) : axis == 1 ? new Vector3d(p.y, p.z, p.x) : p);
            }
            var reading = MeshRepairMetrics.SolidReference.Unoriented(sheet);
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(reading, reading));
            sheet.SetVertex(0, sheet.GetVertex(0));     // (from here on each question to its tree throws)
            if (asked)
                Assert.ThrowsAny<Exception>(() => MeshRepairMetrics.LosesAPartOrCavity(reading, reading));
            else
                Assert.False(MeshRepairMetrics.LosesAPartOrCavity(reading, reading));
        }

        // the result keeps a share of the points by their order: the answer turns at half of them, wherever the check stops
        [Fact]
        public void AboutHalfCovered()
        {
            int lost = 0;
            for (int step = 0; step < 41; ++step) {
                double share = 0.2 + 0.015 * step;
                var c = new Vector3d(0.01 * step, 0, 0);
                var reading = MeshRepairMetrics.SolidReference.Unoriented(Together(new[] { Box(c, 1) }));
                var solid = new MeshRepairMetrics.SolidReference(reading.Mesh, p => p.x - c.x < 2 * share - 1);
                bool expected = EveryPartAsked(reading, solid);
                Assert.Equal(expected, MeshRepairMetrics.LosesAPartOrCavity(reading, solid));
                if (expected) ++lost;
            }
            Assert.InRange(lost, 5, 36);
        }

        [Fact]
        public void ALostPart_EndsTheCheck()
        {
            // 300 parts, all lost: 33 points decide one of them, and only those under way at that moment are asked besides it
            var parts = new List<DMesh3>();
            for (int i = 0; i < 300; ++i)
                parts.Add(Box(new Vector3d(3 * (i % 20), 3 * (i / 20), 0), 1));
            int asked = 0;
            var nothing = new MeshRepairMetrics.SolidReference(new DMesh3(), p => { Interlocked.Increment(ref asked); return false; });
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(MeshRepairMetrics.SolidReference.Unoriented(Together(parts)), nothing));
            Assert.InRange(asked, 33, 3300);      // (9,900 without the stop)
        }

        // the first points are not covered, all others are: 32 of 64 keep the part, 31 do not
        [Theory]
        [InlineData(32, false)]
        [InlineData(33, true)]
        public void ExactlyHalf_IsKept(int missed, bool lost)
        {
            int asked = 0;
            var late = new MeshRepairMetrics.SolidReference(new DMesh3(), p => Interlocked.Increment(ref asked) > missed);
            Assert.Equal(lost, MeshRepairMetrics.LosesAPartOrCavity(MeshRepairMetrics.SolidReference.Unoriented(Box(Vector3d.Zero, 1)), late));
        }

        [Fact]
        public void AKeptPart_NeedsHalfOfItsPoints()
        {
            int asked = 0;
            var all = new MeshRepairMetrics.SolidReference(new DMesh3(), p => { Interlocked.Increment(ref asked); return true; });
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(MeshRepairMetrics.SolidReference.Unoriented(Box(Vector3d.Zero, 1)), all));
            Assert.Equal(32, asked);
        }

        // a part that adds exactly one half decides
        [Fact]
        public void HalfByThePart_Counts()
        {
            var reading = MeshRepairMetrics.SolidReference.Unoriented(Box(Vector3d.Zero, 1));
            double w = reading.Winding(Vector3d.Zero);
            Assert.Equal(1, reading.SolidByPart(Vector3d.Zero, 0.5, w, w - 0.5));
            Assert.Equal(0, reading.SolidByPart(Vector3d.Zero, 0.4, 0.75, 0.25));
        }

        // a thin plate across its box: of the 2048 points tried only 8 (7) lie in it
        [Theory]
        [InlineData(8, true)]
        [InlineData(7, false)]
        public void EightPointsAreEnough(int points, bool lost)
        {
            for (int k = 0; k < 4000; ++k) {
                DMesh3 part = Box(Vector3d.Zero, new Vector3d(1, 1, 0.0004 + 0.000004 * k));
                MeshTransforms.Rotate(part, Vector3d.Zero, new Quaterniond(new Vector3d(1, 1, 0).Normalized, 45));
                int asked = 0;
                var nothing = new MeshRepairMetrics.SolidReference(new DMesh3(), p => { Interlocked.Increment(ref asked); return false; });
                bool answer = MeshRepairMetrics.LosesAPartOrCavity(MeshRepairMetrics.SolidReference.Unoriented(part), nothing);
                if (asked == points) {
                    Assert.Equal(lost, answer);
                    return;
                }
            }
            Assert.Fail("no plate with " + points + " points");
        }
    }
}
