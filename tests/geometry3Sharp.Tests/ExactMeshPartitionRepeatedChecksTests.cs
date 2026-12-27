using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The checks of a rounded partition run again after each repair step. What they remember, and the tree that finds the walls ahead of a point, must not
    /// change an answer (#3982).
    /// </summary>
    public class ExactMeshPartitionRepeatedChecksTests
    {
        sealed class Audited
        {
            public List<int> Degenerate;
            public List<Index2i> Crossing;
            public List<ExactMeshPartition.SharedThreeHit> Double;

            public static Audited Of(Vector3d[] pos, Index3i[] tris, ExactMeshPartition.CrossingMemory memory)
            {
                var a = new Audited();
                ExactMeshPartition.audit_global(pos, tris, new int[tris.Length], new List<Index2i> { new Index2i(0, 1) }, new int[pos.Length], new[] { 10.0 }, memory,
                    out a.Degenerate, out a.Crossing, out a.Double);
                return a;
            }
        }

        // a net of triangles over a square, with loose triangles through it
        static void Net(Random r, int n, int loose, out Vector3d[] pos, out Index3i[] tris)
        {
            var p = new List<Vector3d>();
            var t = new List<Index3i>();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j) p.Add(new Vector3d(i, j, r.Next(-1, 2)));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int a = i * (n + 1) + j;
                    t.Add(new Index3i(a, a + n + 1, a + 1));
                    t.Add(new Index3i(a + 1, a + n + 1, a + n + 2));
                }
            for (int k = 0; k < loose; ++k) {
                var at = new Vector3d(r.Next(n), r.Next(n), 0);
                t.Add(new Index3i(p.Count, p.Count + 1, p.Count + 2));
                for (int c = 0; c < 3; ++c) p.Add(at + new Vector3d(r.Next(3), r.Next(3), r.Next(-1, 2)));
            }
            pos = p.ToArray();
            tris = t.ToArray();
        }

        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        [InlineData(4)]
        public void AnAuditThatRemembersTheLastOne_FindsTheSame(int seed)
        {
            var r = new Random(seed);
            Net(r, 9, 12, out Vector3d[] pos, out Index3i[] tris);
            var memory = new ExactMeshPartition.CrossingMemory();
            int before = -1, changes = 0;
            for (int step = 0; step < 150; ++step) {
                Audited fresh = Audited.Of(pos, tris, null), again = Audited.Of(pos, tris, memory);
                Assert.Equal(fresh.Degenerate, again.Degenerate);
                Assert.Equal(fresh.Crossing, again.Crossing);
                Assert.Equal(fresh.Double.Select(x => new Index2i(x.Tri1, x.Tri2)), again.Double.Select(x => new Index2i(x.Tri1, x.Tri2)));
                if (before >= 0 && fresh.Crossing.Count != before) ++changes;
                before = fresh.Crossing.Count;

                // the arrays are changed in place, as the repairs do
                int what = r.Next(6);
                int v = r.Next(pos.Length);
                if (what < 3) pos[v] += new Vector3d(r.Next(-1, 2), r.Next(-1, 2), r.Next(-1, 2));
                else if (what == 3) {        // a corner takes the place of another one in all triangles
                    int w = tris[r.Next(tris.Length)].a;
                    tris = tris.Select(t => new Index3i(t.a == v ? w : t.a, t.b == v ? w : t.b, t.c == v ? w : t.c)).Where(t => t.a != t.b && t.b != t.c && t.c != t.a).ToArray();
                } else if (what == 4) {      // a double triangle, turned or not
                    Index3i t = tris[r.Next(tris.Length)];
                    tris = tris.Concat(new[] { r.Next(2) == 0 ? new Index3i(t.b, t.a, t.c) : t }).ToArray();
                } else {                     // another order, and one triangle fewer
                    tris = tris.Skip(1).Reverse().ToArray();
                }
            }
            Assert.True(changes > 20, changes + " changes");
        }

        [Fact]
        public void ATriangleThatGetsAnotherCorner_IsNew_ThoughNoCornerMoves()
        {
            Vector3d[] pos = { new Vector3d(0, 0, 0), new Vector3d(4, 0, 0), new Vector3d(0, -4, 0), new Vector3d(0, 4, 0), new Vector3d(1, 1, -1), new Vector3d(1, 1, 1), new Vector3d(9, 9, 0) };
            var through = new Index3i(4, 5, 6);
            var memory = new ExactMeshPartition.CrossingMemory();
            Assert.Empty(Audited.Of(pos, new[] { new Index3i(0, 1, 2), through }, memory).Crossing);
            Assert.Single(Audited.Of(pos, new[] { new Index3i(0, 1, 3), through }, memory).Crossing);
            Assert.Empty(Audited.Of(pos, new[] { new Index3i(0, 1, 2), through }, memory).Crossing);
        }

        [Fact]
        public void AnAuditThatRemembersTheLastOne_TestsOnlyWhatIsNearAChange()
        {
            Net(new Random(5), 40, 0, out Vector3d[] pos, out Index3i[] tris);
            var memory = new ExactMeshPartition.CrossingMemory();
            Assert.Empty(Audited.Of(pos, tris, memory).Crossing);
            Assert.Equal(tris.Length, memory.Tested);
            Audited.Of(pos, tris, memory);
            Assert.Equal(0, memory.Tested);
            pos[20 * 41 + 20].z += 0.25;
            Audited.Of(pos, tris, memory);
            Assert.InRange(memory.Tested, 6, 40);
            for (int i = 0; i < pos.Length; ++i) pos[i].z += 0.25;
            Audited.Of(pos, tris, memory);
            Assert.Equal(tris.Length, memory.Tested);
        }

        static DMesh3 Fan(double tip, params int[] second)
        {
            var m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(0, 0, tip), new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(-1, 0, 0), new Vector3d(-1, -1, 0) }) m.AppendVertex(p);
            m.AppendTriangle(0, 1, 2);
            if (second.Length == 0) m.AppendTriangle(0, 2, 3);
            if (second.Length == 3) m.AppendTriangle(second[0], second[1], second[2]);
            return m;
        }

        [Fact]
        public void ARepairedSheet_IsTakenAgainOnlyForTheSameInput()
        {
            bool[] free = new bool[5], tipFixed = { true, false, false, false, false };
            ExactMeshPartition.SheetRepair Of(double tip) => new ExactMeshPartition.SheetRepair(Fan(tip), free, 0.5, 0);
            var repairs = new ExactMeshPartition.SheetRepairs();
            repairs.Start();
            Assert.Null(repairs.Find(Fan(0), free, 0.5, 0));
            for (int i = 0; i < 5; ++i) repairs.Add(Of(i));
            Assert.Null(repairs.Find(Fan(0), free, 0.5, 0));     // (this rounding's own ones are for the next)

            repairs.Start();
            DMesh3 turned = Fan(0, 2, 3, 0), smaller = Fan(0, -1), otherCorner = Fan(0, 0, 2, 4), other = Fan(0);
            other.SetVertex(3, new Vector3d(-1, 0, 1e-300));
            Assert.Null(repairs.Find(turned, free, 0.5, 0));
            Assert.Null(repairs.Find(smaller, free, 0.5, 0));
            Assert.Null(repairs.Find(other, free, 0.5, 0));
            Assert.Null(repairs.Find(otherCorner, free, 0.5, 0));
            Assert.Null(repairs.Find(Fan(0), tipFixed, 0.5, 0));
            Assert.Null(repairs.Find(Fan(0), free, 0.25, 0));
            Assert.Null(repairs.Find(Fan(0), free, 0.5, 1e-9));
            Assert.True(repairs.Find(Fan(1), free, 0.5, 0).IsFor(Fan(1), free, 0.5, 0));     // sheet 0 was left out
            Assert.Null(repairs.Find(Fan(9), free, 0.5, 0));                                  // a new one
            Assert.NotNull(repairs.Find(Fan(3), free, 0.5, 0));
            Assert.Equal(2, repairs.Reused);

            repairs.Start();        // the ones taken again are there the next time too, the others are gone
            Assert.NotNull(repairs.Find(Fan(1), free, 0.5, 0));
            Assert.Null(repairs.Find(Fan(4), free, 0.5, 0));
            Assert.NotNull(repairs.Find(Fan(3), free, 0.5, 0));
        }

        [Theory]
        [InlineData(1001886, false)]
        [InlineData(1001382, false)]
        [InlineData(1001382, true)]
        [InlineData(37, false)]
        [InlineData(48, true)]
        public void APartitionThatRoundsAgain_IsTheSameWithTheSheetsItRepairedBefore(int seed, bool provenance)
        {
            // a thin cell between two boxes is given to one of them, then all is rounded again; a third box has nothing to do with it
            DMesh3[] inputs = ExactMeshPartitionCavityGateTests.GrazingTetScene(seed);
            var far = new DMesh3(inputs[0]);
            MeshTransforms.Translate(far, new Vector3d(50, 0, 0));
            ExactMeshPartition Of(bool without)
            {
                var p = new ExactMeshPartition(inputs.Concat(new[] { far }).Select(m => new DMesh3(m)).ToArray()) {
                    Rule = PartitionMaterialRule.HighestIndexWins, AbsorbThinCells = true, TrackFaceProvenance = provenance, WithoutSheetReuseForTest = without
                };
                Assert.True(p.Compute(), p.Error);
                return p;
            }
            ExactMeshPartition with = Of(false), all = Of(true);
            Assert.Single(with.AbsorbedCells);
            Assert.InRange(with.SheetsTakenAgain, 1, 100);
            Assert.Equal(0, all.SheetsTakenAgain);
            Assert.True(with.RoundingClean);
            Assert.Equal(all.Complex.VertexIndices().Select(v => all.Complex.GetVertex(v)), with.Complex.VertexIndices().Select(v => with.Complex.GetVertex(v)));
            Assert.Equal(all.Complex.TriangleIndices().Select(t => all.Complex.GetTriangle(t)), with.Complex.TriangleIndices().Select(t => with.Complex.GetTriangle(t)));
            Assert.Equal(all.Counts.OrderBy(c => c.Key), with.Counts.OrderBy(c => c.Key));
            if (provenance) Assert.Equal(all.ResultProvenance, with.ResultProvenance);
        }

        [Fact]
        public void TheWallsAheadOfAPoint_AreTheSameWithATree()
        {
            var r = new Random(7);
            Net(r, 9, 300, out Vector3d[] pos, out Index3i[] tris);
            foreach (Vector3d scale in new[] { new Vector3d(1, 1, 1), new Vector3d(-1, 1, 1) }) {
                Vector3d[] at = pos.Select(p => p * scale).ToArray();
                var walls = new ExactMeshPartition.ShellWalls(at, tris.ToList());
                Assert.Equal(tris.SelectMany(t => new[] { t.a, t.b, t.c }).Distinct().OrderBy(x => x), walls.Corners.OrderBy(x => x));
                for (int k = 0; k < 250; ++k) {      // (a tree is made after some questions)
                    var about = new AxisAlignedBox3d(new Vector3d(r.Next(-1, 11), r.Next(-1, 11), r.Next(-2, 3)) * scale);
                    if (k % 2 == 0) about.Contain(about.Min + new Vector3d(r.Next(2), r.Next(2), 0.5 * r.Next(3)));
                    List<int> expected = Enumerable.Range(0, tris.Length).Where(i => {
                        var box = new AxisAlignedBox3d(at[tris[i].a]);
                        box.Contain(at[tris[i].b]);
                        box.Contain(at[tris[i].c]);
                        return box.Max.x >= about.Min.x && box.Max.y >= about.Min.y && box.Min.y <= about.Max.y && box.Max.z >= about.Min.z && box.Min.z <= about.Max.z;
                    }).ToList();
                    Assert.Equal(expected, walls.AheadOf(about).OrderBy(i => i));
                }
                Assert.True(walls.HasTree);
            }
        }

        // the solid angle of a triangle seen from p, by 4 pi
        static double Turns(Vector3d p, Vector3d a, Vector3d b, Vector3d c)
        {
            a -= p; b -= p; c -= p;
            return Math.Atan2(a.Dot(b.Cross(c)), a.Length * b.Length * c.Length + a.Dot(b) * c.Length + b.Dot(c) * a.Length + c.Dot(a) * b.Length) / (2 * Math.PI);
        }

        [Fact]
        public void AShellThatTouchesAnotherOneAtAllCorners_IsInsideByTheMiddleOfATriangle()
        {
            // tetrahedra between some corners: one of them against all others together, by the windings around the middle of its first triangle
            var r = new Random(3);
            int inside = 0, asked = 0;
            for (int scene = 0; scene < 4000; ++scene) {
                var pos = new Vector3d[7];
                for (int i = 0; i < pos.Length; ++i) pos[i] = new Vector3d(r.Next(-6, 7), r.Next(-6, 7), r.Next(-6, 7));
                List<Index3i> Tetrahedron()
                {
                    int[] v = Enumerable.Range(0, pos.Length).OrderBy(_ => r.Next()).Take(4).ToArray();
                    return new List<Index3i> { new Index3i(v[0], v[2], v[1]), new Index3i(v[0], v[1], v[3]), new Index3i(v[1], v[2], v[3]), new Index3i(v[2], v[0], v[3]) };
                }
                List<Index3i> inner = Tetrahedron(), outer = Enumerable.Range(0, 3).SelectMany(_ => Tetrahedron()).ToList();
                var corners = new HashSet<int>(outer.SelectMany(t => new[] { t.a, t.b, t.c }));
                if (!inner.All(t => corners.Contains(t.a) && corners.Contains(t.b) && corners.Contains(t.c))) continue;
                Vector3d middle = (pos[inner[0].a] + pos[inner[0].b] + pos[inner[0].c]) / 3;
                // (not where the middle is in a wall or in its plane)
                if (outer.Any(t => Math.Abs((pos[t.b] - pos[t.a]).Cross(pos[t.c] - pos[t.a]).Dot(middle - pos[t.a])) < 1e-6)) continue;
                double turns = outer.Sum(t => Turns(middle, pos[t.a], pos[t.b], pos[t.c]));
                Assert.Equal(Math.Round(turns), turns, 6);
                bool expected = (int)Math.Round(turns) % 2 != 0;
                var walls = new ExactMeshPartition.ShellWalls(pos, outer);
                var box = AxisAlignedBox3d.Empty;
                foreach (Vector3d p in pos) box.Contain(p);
                var exact = new ExactMeshPartition.ExactComplexFans(pos.Select(p => ExactPoint3.FromInteger((int)p.x, (int)p.y, (int)p.z)).ToArray(), new Index3i[0], new int[0], new List<Index2i>());
                Assert.Equal(expected, exact.shell_is_inside(inner, walls, pos));
                Assert.Equal(expected, ExactMeshPartition.shell_is_inside_other_exact(pos, inner, walls, box));
                ++asked;
                if (expected) ++inside;
            }
            Assert.True(asked > 500 && inside > 50, asked + " asked, " + inside + " inside");
        }

        [Fact]
        public void ARepairedSheet_KeepsWhatTheRepairSays()
        {
            DMesh3 sheet = Fan(0);
            var repair = new MeshRoundingRepair(sheet) { AbsoluteTolerance = 0.125 };
            repair.Apply();
            Assert.True(repair.MaxLength > 0);
            var kept = new ExactMeshPartition.SheetRepair(sheet, new bool[5], 0, 0.125);
            kept.Take(repair, true);
            Assert.Same(sheet, kept.Repaired);
            Assert.Equal((true, false, false, repair.MaxLength), (kept.Clean, kept.OutsideRange, kept.ScaleNotFinite, kept.MaxLength));

            DMesh3 far = Fan(0);
            far.SetVertex(1, new Vector3d(Math.Pow(2, 300), 0, 0));
            repair = new MeshRoundingRepair(far);
            bool clean = repair.Apply();
            kept.Take(repair, clean);
            Assert.Equal((false, repair.OutsideRange, repair.ScaleNotFinite), (kept.Clean, kept.OutsideRange, kept.ScaleNotFinite));
            Assert.True(kept.OutsideRange);
        }

        [Fact]
        public void AfterCompute_NothingIsRememberedOfTheRoundings()
        {
            DMesh3[] graze = ExactMeshPartitionCavityGateTests.GrazingTetScene(1001382);
            void Check(ExactMeshPartition p, PartitionStatus status, bool clean)
            {
                p.Compute();
                Assert.Equal((status, clean), (p.Status, p.RoundingClean));
                Assert.Null(p.crossingMemory);
                Assert.Null(p.sheetRepairs);
            }
            Check(new ExactMeshPartition(graze) { AbsorbThinCells = true, Rule = PartitionMaterialRule.HighestIndexWins }, PartitionStatus.Success, true);
            Check(new ExactMeshPartition(new[] { new DMesh3() }), PartitionStatus.Success, true);
            Check(new ExactMeshPartition((IReadOnlyList<DMesh3>)null), PartitionStatus.InvalidInput, false);
            DMesh3[] stays = ExactMeshPartitionCavityGateTests.GrazingTetScene(1001886);
            foreach (bool strict in new[] { false, true })
                Check(new ExactMeshPartition(stays) { AbsorbThinCells = false, StrictRounding = strict, Rule = PartitionMaterialRule.HighestIndexWins },
                    strict ? PartitionStatus.RoundingNotClean : PartitionStatus.Success, false);
        }

        // seen from outside the class: two input faces lie closer together than the rounding moves, so only the length of its steps tells which one is meant.
        // (chosen scenes: in others of this kind a face thinner than the rounding can name the triangle on its other side)
        [Theory]
        [InlineData(32)]
        [InlineData(65)]
        public void AFaceOfTheResult_LiesOnTheInputTriangleItNames_AndFacesTheSameWay(int seed)
        {
            DMesh3[] inputs = ExactMeshPartitionCavityGateTests.GrazingTetScene(seed);
            foreach (PartitionMaterialRule rule in new[] { PartitionMaterialRule.HighestIndexWins, PartitionMaterialRule.LowestIndexWins }) {
                var p = new ExactMeshPartition(inputs) { Rule = rule, AbsorbThinCells = true, TrackFaceProvenance = true };
                Assert.True(p.Compute(), p.Error);
                foreach (int t in p.Complex.TriangleIndices()) {
                    Index3i f = p.Complex.GetTriangle(t);
                    Vector3d a = p.Complex.GetVertex(f.a), b = p.Complex.GetVertex(f.b), c = p.Complex.GetVertex(f.c);
                    TriangleProvenance from = p.ResultProvenance[t];
                    Vector3d x = Vector3d.Zero, y = Vector3d.Zero, z = Vector3d.Zero;
                    inputs[from.MeshIndex].GetTriVertices(from.SourceTriangle, ref x, ref y, ref z);
                    Vector3d outward = (y - x).Cross(z - x) * (from.Reversed ? -1 : 1);
                    Assert.True((b - a).Cross(c - a).Dot(outward) > 0, "face " + t + " looks away from the triangle it names");
                    double distance = new DistPoint3Triangle3(x + (a - x + (b - x) + (c - x)) / 3, new Triangle3d(x, y, z)).Get();
                    Assert.True(distance <= 1e-7, "face " + t + " lies " + distance + " from the triangle it names");
                }
            }
        }
    }
}
