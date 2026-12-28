using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Small parts with cracks beside a far larger one (#4386): the lengths of the repair go by the large part, so most triangles of the small one were deleted as loose ones and the rest was
    /// closed flat. The result was accepted without a mark, or refused as lacking a part. Each is now repaired by itself and put in the place of what was left of it.
    /// </summary>
    public class MeshRobustRepairFlatPartsTests
    {
        static readonly Vector3d Half = new Vector3d(1, 0.6, 0.4);

        static DMesh3 Box(int n) { return new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, Half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh(); }

        // the triangles of m, scaled and moved, each with corners of its own that are off by up to crack in every direction
        static void AppendCracked(DMesh3 to, DMesh3 m, double scale, Vector3d at, double crack, Random rnd)
        {
            foreach (int t in m.TriangleIndices()) {
                var id = new int[3];
                for (int j = 0; j < 3; ++j)
                    id[j] = to.AppendVertex(at + scale * m.GetTriVertex(t, j) + crack * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1));
                to.AppendTriangle(id[0], id[1], id[2]);
            }
        }

        static DMesh3 Scene(int seed, double distance, double size, double crack, int n = 2, double largeCrack = 1e-6, bool ball = false)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            AppendCracked(m, Box(2), 1, Vector3d.Zero, largeCrack, rnd);
            if (ball) {
                DMesh3 b = new Sphere3Generator_NormalizedCube() { Radius = 0.12, EdgeVertices = 4 }.Generate().MakeDMesh();
                MeshTransforms.Translate(b, new Vector3d(0.1, 0.1, 0.02));
                MeshEditor.Append(m, b);
            }
            AppendCracked(m, Box(n), size, new Vector3d(distance, 0, 0), crack, rnd);
            return m;
        }

        // of 200 places in the box, those where m is solid once
        static int Solid(DMesh3 m, Vector3d at, double size)
        {
            var tree = new DMeshAABBTree3(m, true);
            var rnd = new Random(1);
            return Enumerable.Range(0, 200).Count(i => Math.Abs(tree.WindingNumber(at + 0.97 * size * Half * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1)) - 1) < 0.1);
        }

        static void AssertBothBoxes(MeshRobustRepair repair, double distance, double size)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            Assert.True(repair.Mesh.IsCompact || repair.LostPartsPutBack == 0);
            Assert.Equal(200, Solid(repair.Mesh, Vector3d.Zero, 1));
            Assert.Equal(200, Solid(repair.Mesh, new Vector3d(distance, 0, 0), size));
        }

        // cured: in some of these scenes master accepted a flat small box, without a mark. What it refuses stays refused, and what was right stays as it was, bit for bit
        [Theory]
        [InlineData(100, 0.05, 2e-6, 2, false, true)]
        [InlineData(100, 0.05, 2e-6, 4, false, true)]
        [InlineData(100, 0.05, 2e-6, 2, true, true)]
        [InlineData(100, 0.02, 2e-6, 3, true, true)]
        [InlineData(100, 0.2, 2e-6, 2, false, true)]
        [InlineData(100, 0.005, 2e-6, 2, false, true)]
        [InlineData(100, 0.05, 1e-5, 2, false, false)]
        [InlineData(100, 0.05, 1e-4, 2, false, false)]
        [InlineData(100, 0.5, 2e-6, 2, false, false)]
        [InlineData(3, 0.05, 2e-6, 2, false, false)]
        [InlineData(10, 0.2, 1e-5, 3, false, false)]
        [InlineData(1000, 0.05, 1e-5, 2, true, false)]
        [InlineData(10000, 0.05, 1e-5, 2, false, false)]
        public void ASmallCrackedPart_IsNeverAcceptedFlat(double distance, double size, double crack, int n, bool ball, bool cured)
        {
            int flat = 0;
            for (int seed = 0; seed < 21; ++seed) {
                DMesh3 m = Scene(seed, distance, size, crack, n, 1e-6, ball);
                var repair = new MeshRobustRepair(new DMesh3(m));
                var old = new MeshRobustRepair(m) { NoFlatPartsReplaced = true };
                bool ok = old.Apply();
                Assert.Equal(ok, repair.Apply());
                if (ok)
                    AssertBothBoxes(repair, distance, size);
                if (ok && Solid(old.Mesh, new Vector3d(distance, 0, 0), size) < 200) {
                    ++flat;
                    Assert.Equal(1, repair.LostPartsPutBack);
                } else {
                    Assert.Equal(old.ResultReason, repair.ResultReason);
                    Assert.Equal(old.LostPartsPutBack, repair.LostPartsPutBack);
                    Assert.Equal(old.ResultLosses, repair.ResultLosses);
                    Assert.True(old.Mesh.IsSameMesh(repair.Mesh, true, true));
                }
            }
            Assert.Equal(cured, flat > 0);
        }

        // the cracks can also cut the part in two, and one piece stays, solid
        [Fact]
        public void AHalfThatIsLeft_IsReplacedToo()
        {
            var at = new Vector3d(100, 0, 0);
            DMesh3 half = At(Box(2), 0.05, at);
            foreach (int v in half.VertexIndices())
                half.SetVertex(v, new Vector3d(Math.Min(half.GetVertex(v).x, 100.02), half.GetVertex(v).y, half.GetVertex(v).z));
            MeshRobustRepair repair = Making(Join(Box(2), At(Box(3), 0.05, at)), Join(Box(2), half), new List<string>());
            Assert.True(repair.Apply(), repair.ResultReason);
            AssertBothBoxes(repair, 100, 0.05);
            Assert.Equal(1, repair.LostPartsPutBack);
        }

        [Fact]
        public void SeveralFlatParts_AllComeBack()
        {
            Vector3d a = new Vector3d(100, 0, 0), b = new Vector3d(0, 100, 0), c = new Vector3d(0, 0, 100);
            MeshRobustRepair repair = Making(Join(Box(2), At(Box(3), 0.05, a), At(Box(3), 0.02, b), At(Box(3), 0.1, c)), Join(Box(2), At(Box(2), 0.05, a, true), At(Box(2), 0.02, b, true), At(Box(2), 0.1, c, true)), new List<string>());
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal(3, repair.LostPartsPutBack);
            AssertBothBoxes(repair, 100, 0.05);
            Assert.Equal(200, Solid(repair.Mesh, b, 0.02));
            Assert.Equal(200, Solid(repair.Mesh, c, 0.1));
        }

        // scenes that were accepted with one to four things wrong, half of them without a mark; in the last five a body counted as lost is back with its part and must not be counted any more: with
        // RepairLostSurface that mark started a wrap whose result was wrong
        [Theory]
        [InlineData(307, 1)]
        [InlineData(464, 1)]
        [InlineData(910, 1)]
        [InlineData(16, 1)]
        [InlineData(1318, 2)]
        [InlineData(412, 1, true)]
        [InlineData(632, 1, true)]
        [InlineData(1055, 1, true)]
        [InlineData(1124, 2, true)]
        [InlineData(1211, 2, true)]
        public void AWrongResult_BecomesRight(int seed, int parts, bool body = false)
        {
            var solids = new List<Box3d>();
            var holes = new List<Box3d>();
            DMesh3 m = RandomScene(seed, solids, holes);
            var old = new MeshRobustRepair(new DMesh3(m)) { NoFlatPartsReplaced = true };
            Assert.True(old.Apply());
            Assert.Equal(body, old.BodiesLost > 0);
            Assert.False(IsRight(old.Mesh, solids, holes));
            foreach (bool repairLostSurface in body ? new[] { false, true } : new[] { false }) {
                var repair = new MeshRobustRepair(new DMesh3(m)) { RepairLostSurface = repairLostSurface };
                Assert.True(repair.Apply(), repair.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
                Assert.True(IsRight(repair.Mesh, solids, holes));
                Assert.Equal(parts, repair.LostPartsPutBack);
                Assert.Equal(0, repair.BodiesLost);
                Assert.Equal(MeshRobustRepair.Losses.None, repair.ResultLosses);
                Assert.True(repair.Mesh.IsCompact);
            }
        }

        static bool IsRight(DMesh3 m, List<Box3d> solids, List<Box3d> holes)
        {
            var tree = new DMeshAABBTree3(m, true);
            var rnd = new Random(1);
            int wrong = 0;
            foreach (Box3d near in solids.Concat(holes))
                for (int i = 0; i < 100; ++i) {
                    Vector3d p = near.Center + 1.5 * near.Extent * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1);
                    if (solids.Concat(holes).Any(b => In(b, p, 1.06) && In(b, p, 0.94) == false))
                        continue;
                    double solid = solids.Any(b => In(b, p, 1)) && holes.Any(b => In(b, p, 1)) == false ? 1 : 0;
                    if (Math.Abs(tree.WindingNumber(p) - solid) > 0.1)
                        ++wrong;
                }
            return wrong == 0;
        }

        // a large box and one to three small things with cracks far away, of every size: a box, a hollow one, pairs that touch at a side or a corner, overlap or stand apart by a little, a box inside out
        // and one stored twice with different cracks. A model that is refused can lack several of them: that a flat one could be cured must not hide the others
        [Theory]
        [InlineData(615)]
        [InlineData(710)]
        [InlineData(228)]
        [InlineData(372)]
        [InlineData(395)]
        [InlineData(85)]
        public void ARefusal_StaysOne(int seed)
        {
            DMesh3 m = RandomScene(seed, new List<Box3d>(), new List<Box3d>());
            var old = new MeshRobustRepair(new DMesh3(m)) { NoFlatPartsReplaced = true };
            Assert.False(old.Apply());
            var repair = new MeshRobustRepair(m);
            Assert.False(repair.Apply());
            Assert.Equal(old.ResultReason, repair.ResultReason);
            Assert.Equal(old.ResultLosses, repair.ResultLosses);
            Assert.True(old.Mesh.IsSameMesh(repair.Mesh, true, true));
        }

        static bool In(Box3d b, Vector3d p, double scale)
        {
            Vector3d d = p - b.Center;
            return Math.Abs(d.x) < scale * b.Extent.x && Math.Abs(d.y) < scale * b.Extent.y && Math.Abs(d.z) < scale * b.Extent.z;
        }

        static DMesh3 RandomScene(int seed, List<Box3d> solids, List<Box3d> holes)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            Func<double> crack = () => Math.Pow(10, -6.5 + 3.5 * rnd.NextDouble());
            Action<Vector3d, Vector3d, int, double, bool, List<Box3d>> add = (at, half, n, cracks, inward, to) => {
                DMesh3 box = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, half), EdgeVertices = n, NoSharedVertices = false }.Generate().MakeDMesh();
                if (inward)
                    box.ReverseOrientation();
                foreach (int t in box.TriangleIndices()) {
                    rnd.NextDouble();
                    var one = new DMesh3();
                    one.AppendTriangle(one.AppendVertex(box.GetTriVertex(t, 0)), one.AppendVertex(box.GetTriVertex(t, 1)), one.AppendVertex(box.GetTriVertex(t, 2)));
                    AppendCracked(m, one, 1, at, cracks, rnd);
                }
                to.Add(new Box3d(at, half));
            };
            add(Vector3d.Zero, Half, 2, crack(), false, solids);
            int count = 1 + rnd.Next(3);
            for (int i = 0; i < count; ++i) {
                double distance = 30 * Math.Pow(10, rnd.NextDouble());
                Vector3d at = distance * new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5).Normalized;
                double size = 0.02 * Math.Pow(20, rnd.NextDouble()), first = crack() * (rnd.Next(2) == 0 ? 1 : size);
                int n = 2 + rnd.Next(3), kind = rnd.Next(8);
                Vector3d half = size * Half, half2 = half * (0.5 + 0.5 * rnd.NextDouble());
                double other = rnd.Next(2) == 0 ? first : 0;
                add(at, half, n, first, kind == 5, solids);
                if (kind == 1)
                    add(at, 0.5 * half, 2, other, true, holes);
                else if (kind == 6)
                    add(at, half, n, other, false, solids);
                else if (kind == 2 || kind == 3 || kind == 4 || kind == 7) {
                    Vector3d by = kind == 3 ? half * new Vector3d(1.1, 0.2, 0.1) : kind == 4 ? half + half2 : new Vector3d((kind == 7 ? 1.02 : 1) * (half.x + half2.x), 0, 0);
                    add(at + by, half2, 2, other, false, solids);
                }
            }
            return m;
        }

        // the box around two parts that touch can hold a third that touches neither
        [Fact]
        public void PartsInTheBoxOfOthers_AreJoinedWithThem()
        {
            Func<double, double, double, double, int, MeshRobustRepairLostParts.Part> part = (x, y, w, h, t) => new MeshRobustRepairLostParts.Part() {
                Bounds = new AxisAlignedBox3d(x, y, 0, x + w, y + h, 1), Triangles = new List<int>() { t } };
            var parts = new List<MeshRobustRepairLostParts.Part>() { part(0, 0, 3, 1, 0), part(2, 2, 0.5, 0.5, 1), part(0, 0.5, 1, 2.5, 2), part(9, 0, 1, 1, 3) };
            List<KeyValuePair<AxisAlignedBox3d, List<int>>> joined = MeshRobustRepair.nested_parts(parts);
            Assert.Equal(2, joined.Count);
            Assert.Equal(new[] { 0, 1, 2 }, joined[0].Value.OrderBy(t => t));
            Assert.Equal(new[] { 3 }, joined[1].Value);
        }

        // a small part with a hollow space keeps it
        [Theory]
        [InlineData(2e-6)]
        [InlineData(3e-6)]
        public void ASmallPartWithAHollowSpace_KeepsIt(double crack)
        {
            DMesh3 m = Scene(3, 100, 0.05, 2e-6, 4), wall = Box(2);
            wall.ReverseOrientation();
            AppendCracked(m, wall, 0.03, new Vector3d(100, 0, 0), crack, new Random(8));
            var repair = new MeshRobustRepair(m);
            Assert.True(repair.Apply(), repair.ResultReason);
            var tree = new DMeshAABBTree3(repair.Mesh, true);
            Assert.InRange(tree.WindingNumber(new Vector3d(100, 0, 0)), -0.01, 0.01);
            Assert.InRange(tree.WindingNumber(new Vector3d(100, 0.04 * 0.6, 0)), 0.99, 1.01);
            Assert.InRange(tree.WindingNumber(new Vector3d(100.04, 0, 0)), 0.99, 1.01);
            Assert.Equal(1, repair.LostPartsPutBack);
        }

        // what is no solid stays as it was: a sheet, a sheet in two layers, a box without its large sides or without one of them
        [Theory]
        [InlineData("sheet", 2e-6)]
        [InlineData("two layers", 0)]
        [InlineData("open box", 2e-6)]
        [InlineData("open box", 1e-5)]
        [InlineData("no lid", 2e-6)]
        [InlineData("no lid", 1e-5)]
        [InlineData("no end", 2e-6)]
        [InlineData("no end", 1e-5)]
        public void ASmallPartThatIsNoSolid_StaysAsItWas(string kind, double crack)
        {
            for (int seed = 0; seed < 5; ++seed) {
                DMesh3[] made = { null, null };
                string[] reasons = { null, null };
                for (int k = 0; k < 2; ++k) {
                    DMesh3 part = Box(3);
                    if (kind == "sheet")
                        MeshEditor.RemoveTriangles(part, part.TriangleIndices().Where(t => part.GetTriNormal(t).z < 0.5).ToList());
                    else if (kind == "two layers")
                        foreach (int v in part.VertexIndices())
                            part.SetVertex(v, part.GetVertex(v) * new Vector3d(1, 1, 0));
                    else if (kind == "no end")
                        MeshEditor.RemoveTriangles(part, part.TriangleIndices().Where(t => part.GetTriNormal(t).x > 0.5).ToList());
                    else
                        MeshEditor.RemoveTriangles(part, part.TriangleIndices().Where(t => part.GetTriNormal(t).z > 0.5 || (kind == "open box" && part.GetTriNormal(t).z < -0.5)).ToList());
                    var m = new DMesh3();
                    var rnd = new Random(seed);
                    AppendCracked(m, Box(2), 1, Vector3d.Zero, 1e-6, rnd);
                    AppendCracked(m, part, 0.05, new Vector3d(100, 0, 0), crack, rnd);
                    var repair = new MeshRobustRepair(m) { NoFlatPartsReplaced = k == 1 };
                    reasons[k] = repair.Apply() + repair.ResultReason;
                    Assert.Equal(0, repair.LostPartsPutBack);
                    made[k] = repair.Mesh;
                }
                Assert.Equal(reasons[1], reasons[0]);
                Assert.True(made[0].IsSameMesh(made[1], true, true));
            }
        }

        // a result that has grown around the part, whose surface is then too far away to count: nothing is put inside of it
        [Fact]
        public void ASolidAroundThePart_StaysAsItWas()
        {
            DMesh3 m = Scene(3, 100, 0.05, 1e-5), large = Box(2), around = Box(2);
            MeshTransforms.Scale(around, 0.2);
            MeshTransforms.Translate(around, new Vector3d(100, 0, 0));
            MeshEditor.Append(large, around);
            var repair = new MeshRobustRepair(m) { RepairF = _ => new DMesh3(large), ExactResolve = false, AlphaWrapFallback = false, NewSurfaceFallback = false };
            Assert.False(repair.Apply());
            Assert.Contains("part of the input is lost", repair.ResultReason);
            Assert.Equal(0, repair.LostPartsPutBack);
            Assert.Equal(24, repair.Mesh.TriangleCount);
        }

        static DMesh3 At(DMesh3 m, double scale, Vector3d at, bool flat = false)
        {
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, at + scale * m.GetVertex(v) * new Vector3d(1, 1, flat ? 1e-3 : 1));
            return m;
        }
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        // a repair whose stages make this of the input; counts what it asks of single parts
        static MeshRobustRepair Making(DMesh3 input, DMesh3 made, List<string> steps)
        {
            return new MeshRobustRepair(input) { RepairF = _ => new DMesh3(made), PassThroughCleanParts = false, ExactResolve = false, AlphaWrapFallback = false, NewSurfaceFallback = false, MarkLostSurface = false,
                CompletionTestHook = (step, m) => steps.Add(step) };
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AFlatRemnant_IsReplaced_AlsoOfAPartThatIsInsideOut(bool insideOut)
        {
            var at = new Vector3d(100, 0, 0);
            DMesh3 part = At(Box(3), 0.05, at);
            if (insideOut)
                part.ReverseOrientation();
            var steps = new List<string>();
            MeshRobustRepair repair = Making(Join(Box(2), part), Join(Box(2), At(Box(2), 0.05, at, true)), steps);
            Assert.True(repair.Apply(), repair.ResultReason);
            AssertBothBoxes(repair, 100, 0.05);
            Assert.Equal(1, repair.LostPartsPutBack);
        }

        // three copies have three times the volume of the solid, but all of its places; a hollow box with thin walls that came back a little smaller lacks the places, but has
        // most of the volume
        [Theory]
        [InlineData(3, 1)]
        [InlineData(1, 0.92)]
        public void AResultWithTheVolumeOrThePlacesOfThePart_StaysAsItWas(int copies, double size)
        {
            var at = new Vector3d(100, 0, 0);
            DMesh3 wall = Box(2), input = Box(2), made = Join(Box(2), At(Box(2), 0.05 * size, at));
            wall.ReverseOrientation();
            for (int i = 0; i < copies; ++i)
                MeshEditor.Append(input, At(Box(3), 0.05, at));
            if (size < 1) {
                MeshEditor.Append(input, At(new DMesh3(wall), 0.05 * 0.9, at));
                MeshEditor.Append(made, At(new DMesh3(wall), 0.05 * 0.82, at));
            }
            var steps = new List<string>();
            MeshRobustRepair repair = Making(input, made, steps);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.DoesNotContain("flat", steps);
            Assert.Equal(0, repair.LostPartsPutBack);
            Assert.Equal(made.TriangleCount, repair.Mesh.TriangleCount);
        }

        // one part is flat and one is gone: the refusal for the second stands or falls as without the first, and only if the second comes back the first does too
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void AFlatPartAndALostOne(bool clean)
        {
            Vector3d at = new Vector3d(100, 0, 0), lost = new Vector3d(0, 100, 0);
            DMesh3 input = Join(Box(2), At(Box(3), 0.05, at), At(Box(3), 0.05, lost));
            MeshRobustRepair repair = Making(input, Join(Box(2), At(Box(2), 0.05, at, true)), new List<string>());
            repair.NoBodiesPutBack = true;
            if (clean == false)
                repair.CompletionTestHook = (step, m) => {
                    if (step == "whole")
                        m.RemoveTriangle(0);
                };
            Assert.Equal(clean, repair.Apply());
            Assert.Equal(clean ? 2 : 0, repair.LostPartsPutBack);
            Assert.False(repair.NoFlatPartsReplaced);
            if (clean) {
                AssertBothBoxes(repair, 100, 0.05);
                Assert.Equal(200, Solid(repair.Mesh, lost, 0.05));
            } else {
                Assert.Contains("part of the input is lost", repair.ResultReason);
                Assert.Equal(24, repair.Mesh.TriangleCount);
            }
        }

        // a small hole besides the cracks
        [Fact]
        public void ASmallPartWithAHole_ComesBackClosed()
        {
            for (int seed = 0; seed < 5; ++seed) {
                DMesh3 part = Box(5), m = new DMesh3();
                MeshEditor.RemoveTriangles(part, part.TriangleIndices().Where(t => part.GetTriNormal(t).z > 0.5).Take(6).ToList());
                var rnd = new Random(seed);
                AppendCracked(m, Box(2), 1, Vector3d.Zero, 1e-6, rnd);
                AppendCracked(m, part, 0.05, new Vector3d(100, 0, 0), 2e-6, rnd);
                var repair = new MeshRobustRepair(m);
                Assert.True(repair.Apply(), repair.ResultReason);
                AssertBothBoxes(repair, 100, 0.05);
            }
        }

        // the part repaired by itself must have the solid of the part, stay in its place, and be clean with the rest
        [Theory]
        [InlineData(0.2)]
        [InlineData(3)]
        [InlineData(0)]
        public void ARepairedPartThatDoesNotFit_IsNotTaken(double scale)
        {
            var old = new MeshRobustRepair(Scene(3, 100, 0.05, 2e-6)) { NoFlatPartsReplaced = true };
            old.Apply();
            var repair = new MeshRobustRepair(Scene(3, 100, 0.05, 2e-6));
            int asked = 0;
            repair.CompletionTestHook = (step, m) => {
                if (step != "flat")
                    return;
                ++asked;
                Vector3d c = MeshRepairMetrics.TriangleBounds(m).Center;
                if (scale == 0)
                    m.RemoveTriangle(0);
                else foreach (int v in m.VertexIndices())
                    m.SetVertex(v, c + scale * (m.GetVertex(v) - c));
            };
            repair.Apply();
            Assert.True(asked > 0);
            Assert.Equal(0, repair.LostPartsPutBack);
            Assert.True(old.Mesh.IsSameMesh(repair.Mesh, true, true));
        }

        // three thin bars that meet in a corner, with small parts between them: all boxes together are one, so the "part" is the whole input, and its repair must not repair it by itself again
        // (without an end, a stack overflow)
        [Fact]
        public void SmallPartsBetweenTheBarsOfAFrame_AreNotRepairedForEver()
        {
            for (int seed = 0; seed < 8; ++seed) {
                var rnd = new Random(seed);
                var m = new DMesh3();
                const double D = 26, r = 0.04;
                foreach (Vector3d axis in new[] { Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ }) {
                    double length = axis.z > 0 ? 3 : D / 2;
                    var bar = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, r * Vector3d.One + (length - r) * axis), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();
                    AppendCracked(m, bar, 1, length * axis, 4e-5, rnd);
                }
                for (int i = 0; i < 6; ++i)
                    AppendCracked(m, Box(3), 0.09, new Vector3d((0.1 + 0.8 * rnd.NextDouble()) * D, (0.1 + 0.8 * rnd.NextDouble()) * D, 1 + 4 * rnd.NextDouble()), 5.5e-4, rnd);
                var repair = new MeshRobustRepair(m);
                if (repair.Apply())
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(repair.Mesh));
            }
        }

        // a result with vertex normals has those of the part too, not the (0,1,0) that a new vertex gets by default (#4360)
        [Fact]
        public void TheVertexNormalsOfThePart_AreItsOwn()
        {
            var repair = new MeshRobustRepair(Scene(7, 100, 0.05, 2e-6, ball: true));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal(1, repair.LostPartsPutBack);
            Assert.True(repair.Mesh.HasVertexNormals);
            foreach (int t in repair.Mesh.TriangleIndices()) {
                Index3i tri = repair.Mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j)
                    Assert.True(repair.Mesh.GetTriNormal(t).Dot(repair.Mesh.GetVertexNormal(tri[j])) > 0.1, "triangle " + t);
            }
        }

        [Fact]
        public void ASmallPartStoredTwice_ComesBackAsASolid()
        {
            for (int seed = 0; seed < 10; ++seed) {
                DMesh3 m = Scene(seed, 100, 0.05, 2e-6);
                foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).x > 50).ToList())
                    m.AppendTriangle(m.AppendVertex(m.GetTriVertex(t, 0)), m.AppendVertex(m.GetTriVertex(t, 1)), m.AppendVertex(m.GetTriVertex(t, 2)));
                var repair = new MeshRobustRepair(m);
                Assert.True(repair.Apply(), repair.ResultReason);
                AssertBothBoxes(repair, 100, 0.05);
            }
        }

        [Fact]
        public void Twice_AndAgain_IsTheSame()
        {
            DMesh3 m = Scene(3, 100, 0.05, 2e-6);
            var repair = new MeshRobustRepair(new DMesh3(m));
            Assert.True(repair.Apply(), repair.ResultReason);
            DMesh3 first = new DMesh3(repair.Mesh);
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.Equal(0, repair.LostPartsPutBack);
            AssertBothBoxes(repair, 100, 0.05);
            repair = new MeshRobustRepair(new DMesh3(m));
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.True(first.IsSameMesh(repair.Mesh, true, true));
        }

        public static IEnumerable<object[]> Names() { return Similarity.Names(); }

        [Theory]
        [MemberData(nameof(Names))]
        public void InEveryFrame(string name)
        {
            Similarity s = Similarity.All().First(x => x.Name == name);
            foreach (int seed in new[] { 3, 4 }) {
                DMesh3 m = Scene(seed, 100, 0.05, 2e-6, 4);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, s.Apply(m.GetVertex(v)));
                var repair = new MeshRobustRepair(m);
                Assert.True(repair.Apply(), repair.ResultReason);
                // (there the cracks are below the merge distance, which goes by the resolution of the coordinates)
                Assert.Equal(s == Similarity.RotatedUtmMillimetre ? 0 : 1, repair.LostPartsPutBack);
                foreach (int v in repair.Mesh.VertexIndices())
                    repair.Mesh.SetVertex(v, s.Inverse(repair.Mesh.GetVertex(v)));
                Assert.Equal(200, Solid(repair.Mesh, Vector3d.Zero, 1));
                Assert.Equal(200, Solid(repair.Mesh, new Vector3d(100, 0, 0), 0.05));
                if (name.Contains("2^")) {
                    var plain = new MeshRobustRepair(Scene(seed, 100, 0.05, 2e-6, 4));
                    Assert.True(plain.Apply(), plain.ResultReason);
                    Assert.True(plain.Mesh.IsSameMesh(repair.Mesh, true, true));
                }
            }
        }

        [Fact]
        public void ACancelIsACancel()
        {
            // (as before, a cancel after the last stage is no longer seen; what is accepted then has the part)
            int asked = 0;
            Assert.True(new MeshRobustRepair(Scene(3, 100, 0.05, 2e-6)) { CancelF = () => { asked++; return false; } }.Apply());
            for (int stop = 0; stop < asked; ++stop) {
                int n = 0;
                var repair = new MeshRobustRepair(Scene(3, 100, 0.05, 2e-6)) { CancelF = () => ++n > stop };
                if (repair.Apply())
                    AssertBothBoxes(repair, 100, 0.05);
            }
        }

        // a repaired part that is larger than the part could meet what lies beside it: not taken
        [Theory]
        [InlineData(1.0, 1)]
        [InlineData(1.02, 0)]
        public void ARepairedPartOutsideOfItsBox_IsNotTaken(double scale, int replaced)
        {
            int made = 0;
            var repair = new MeshRobustRepair(Scene(3, 100, 0.05, 2e-6));
            repair.CompletionTestHook = (name, part) => {
                if (name != "flat")
                    return;
                ++made;
                Vector3d center = part.GetBounds().Center;      // (the part is in the working frame of the repair)
                foreach (int v in part.VertexIndices())
                    part.SetVertex(v, center + scale * (part.GetVertex(v) - center));
            };
            Assert.True(repair.Apply(), repair.ResultReason);
            Assert.True(made > 0);
            Assert.Equal(replaced, repair.LostPartsPutBack);
        }

        // (review of PR 4393) a box stored twice beside a hollow one, both flat: that the hollow one can be cured must not turn a refusal into a result with the other one flat
        [Fact]
        public void ARefusalStays_WhereAnotherPartIsFlat()
        {
            int refused = 0;
            for (int seed = 0; seed < 12; ++seed) {
                var rnd = new Random(seed);
                var m = new DMesh3();
                MeshEditor.Append(m, Box(2));
                DMesh3 inner = Box(2);
                inner.ReverseOrientation();
                for (int copy = 0; copy < 2; ++copy)
                    AppendCracked(m, Box(4), 0.071, new Vector3d(100, 0, 0), 0.071 * 4.4e-5, rnd);
                AppendCracked(m, Box(3), 0.064, new Vector3d(0, 100, 0), 0.064 * 4.4e-5, rnd);
                AppendCracked(m, inner, 0.064 * 0.13, new Vector3d(0, 100, 0), 0.064 * 4.4e-5, rnd);
                bool without = new MeshRobustRepair(new DMesh3(m)) { NoFlatPartsReplaced = true }.Apply();
                Assert.Equal(without, new MeshRobustRepair(m).Apply());
                refused += without ? 0 : 1;
            }
            Assert.True(refused > 0);
        }
    }
}
