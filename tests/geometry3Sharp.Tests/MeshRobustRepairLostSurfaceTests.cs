using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.RepairLostSurface (#3248): a clean result that lost surface is replaced by an attempt that keeps it, only if no solid is lost and no empty
    /// space is filled; every other result stays bit for bit.
    /// </summary>
    public class MeshRobustRepairLostSurfaceTests
    {
        readonly ITestOutputHelper o;
        public MeshRobustRepairLostSurfaceTests(ITestOutputHelper output) { o = output; }

        static DMesh3 Box(Vector3d min, Vector3d max) { return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh(); }

        static void Quad(DMesh3 m, Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            int i = m.AppendVertex(a), j = m.AppendVertex(b), k = m.AppendVertex(c), l = m.AppendVertex(d);
            m.AppendTriangle(i, j, k);
            m.AppendTriangle(i, k, l);
        }

        // an open sheet through the face x = 1 of a unit cube, from 0.1 inside to 0.5 outside: the exact result cuts it off
        internal static DMesh3 BlockWithSheet()
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            Quad(m, new Vector3d(0.9, 0.5, 0), new Vector3d(1.5, 0.5, 0), new Vector3d(1.5, 0.5, 1), new Vector3d(0.9, 0.5, 1));
            return m;
        }

        // four walls around [0,1]^2 x [0,0.6], open at the bottom, with a lid that is a single sheet
        static DMesh3 BoxWithSheetLid()
        {
            const double t = 0.1, h = 0.6;
            DMesh3 m = Box(new Vector3d(0, 0, 0), new Vector3d(1, t, h));
            MeshEditor.Append(m, Box(new Vector3d(0, 1 - t, 0), new Vector3d(1, 1, h)));
            MeshEditor.Append(m, Box(new Vector3d(0, t / 2, 0), new Vector3d(t, 1 - t / 2, h)));
            MeshEditor.Append(m, Box(new Vector3d(1 - t, t / 2, 0), new Vector3d(1, 1 - t / 2, h)));
            Quad(m, new Vector3d(0, 0, h + 0.01), new Vector3d(1, 0, h + 0.01), new Vector3d(1, 1, h + 0.01), new Vector3d(0, 1, h + 0.01));
            return m;
        }

        // the same beside a cube with a closed hollow, wound as one
        static DMesh3 BlockWithSheetAndHollowCube()
        {
            DMesh3 m = BlockWithSheet();
            MeshEditor.Append(m, Box(new Vector3d(2, 0, 0), new Vector3d(2.6, 0.6, 0.6)));
            DMesh3 hollow = Box(new Vector3d(2.1, 0.1, 0.1), new Vector3d(2.5, 0.5, 0.5));
            hollow.ReverseOrientation(true);
            MeshEditor.Append(m, hollow);
            return m;
        }

        static MeshRobustRepair Run(DMesh3 mesh, bool option, Action<MeshRobustRepair> configure = null)
        {
            var r = new MeshRobustRepair(new DMesh3(mesh)) { RepairLostSurface = option, MarkLostSurface = true, MaxLostSurfaceShare = 1, WrapRelativeAlpha = 80, WrapRelativeOffset = 1200 };
            configure?.Invoke(r);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        static string Bits(DMesh3 m, double scale = 1)
        {
            return string.Join(";", m.VertexIndices().Select(v => {
                Vector3d p = m.GetVertex(v) * scale;
                return BitConverter.DoubleToInt64Bits(p.x) + "," + BitConverter.DoubleToInt64Bits(p.y) + "," + BitConverter.DoubleToInt64Bits(p.z);
            })) + "|" + string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t).ToString()));
        }

        static bool Inside(DMesh3 m, Vector3d p) { return new DMeshAABBTree3(m, true).WindingNumber(p) > 0.5; }

        static double DistanceSquaredTo(DMesh3 m, Vector3d p)
        {
            var tree = new DMeshAABBTree3(m, true);
            return MeshQueries.TriangleDistance(m, tree.FindNearestTriangle(p), p).DistanceSquared;
        }

        [Fact]
        public void Sheet_IsKept_WithTheOption_AndLostWithoutIt()
        {
            DMesh3 m = BlockWithSheet();
            Vector3d onSheet = new Vector3d(1.3, 0.5, 0.5);
            var off = Run(m, false);
            Assert.NotEqual(MeshRobustRepair.Losses.None, off.ResultLosses);
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, off.LostSurfaceAttempt);
            Assert.True(DistanceSquaredTo(off.Mesh, onSheet) > 0.05);

            var on = Run(m, true);
            o.WriteLine($"{off.ResultPath} {off.LostSurfaceShare} -> {on.ResultPath} {on.LostSurfaceShare} {on.Mesh.TriangleCount} triangles");
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.WrapOfInput, on.LostSurfaceAttempt);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, on.ResultPath);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, on.ResultLosses);       // (kept as a thin plate)
            Assert.True(on.LostSurfaceShare < 0.001);
            Assert.True(DistanceSquaredTo(on.Mesh, onSheet) < 1e-4);
            Assert.True(Inside(on.Mesh, new Vector3d(0.5, 0.5, 0.5)), "the block is solid");
            Assert.False(Inside(on.Mesh, new Vector3d(1.3, 0.3, 0.5)), "the space beside the sheet stays empty");
        }

        [Fact]
        public void ACancelDuringTheAttempts_LeavesTheFirstResult()
        {
            DMesh3 m = BlockWithSheet();
            var off = Run(m, false);
            var on = Run(m, true, r => r.CancelF = () => r.PhaseMilliseconds.ContainsKey("lost_surface"));
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, on.LostSurfaceAttempt);
            Assert.Equal(off.ResultLosses, on.ResultLosses);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        [Fact]
        public void AStoredHollow_IsNotFilled()
        {
            DMesh3 m = BlockWithSheetAndHollowCube();
            Vector3d inHollow = new Vector3d(2.3, 0.3, 0.3);
            var off = Run(m, false);
            Assert.NotEqual(MeshRobustRepair.Losses.None, off.ResultLosses);
            Assert.False(Inside(off.Mesh, inHollow));
            var on = Run(m, true);
            o.WriteLine($"{on.LostSurfaceAttempt} {on.ResultPath}");
            Assert.False(Inside(on.Mesh, inHollow), "the hollow is filled");
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, on.LostSurfaceAttempt);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        [Fact]
        public void AResultThatLostNothing_StaysBitForBit()
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            MeshEditor.Append(m, Box(new Vector3d(0.5, 0.5, 0.5), new Vector3d(1.5, 1.5, 1.5)));
            var off = Run(m, false);
            var on = Run(m, true);
            Assert.Equal(MeshRobustRepair.Losses.None, on.ResultLosses);
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, on.LostSurfaceAttempt);
            Assert.False(on.PhaseMilliseconds.ContainsKey("lost_surface.attempts"));
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        [Fact]
        public void ReversedInput_GivesTheSameSolid()
        {
            DMesh3 m = BlockWithSheet(), reversed = new DMesh3(m);
            reversed.ReverseOrientation(false);
            var a = Run(m, true);
            var b = Run(reversed, true, r => r.CheckInsideOut = true);
            Assert.Equal(a.LostSurfaceAttempt, b.LostSurfaceAttempt);
            Assert.Equal(a.ResultLosses, b.ResultLosses);
            double va = MeshMeasurements.VolumeArea(a.Mesh, a.Mesh.TriangleIndices(), a.Mesh.GetVertex).x, vb = MeshMeasurements.VolumeArea(b.Mesh, b.Mesh.TriangleIndices(), b.Mesh.GetVertex).x;
            Assert.True(va > 0 && Math.Abs(va - vb) < 0.01 * va, $"{va} {vb}");
        }

        [Fact]
        public void ComputedAgain_AndOnOneInstance_GivesTheSameMesh()
        {
            DMesh3 m = BlockWithSheet();
            var first = Run(m, true);
            string bits = Bits(first.Mesh);
            Assert.Equal(bits, Bits(Run(m, true, r => r.WrapMaxThreads = 1).Mesh));
            first.Mesh = new DMesh3(m);
            Assert.True(first.Apply());
            Assert.Equal(bits, Bits(first.Mesh));
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.WrapOfInput, first.LostSurfaceAttempt);
            // (a run that lost nothing resets the report)
            first.Mesh = Box(Vector3d.Zero, Vector3d.One);
            Assert.True(first.Apply());
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, first.LostSurfaceAttempt);
        }

        public static IEnumerable<object[]> Frames => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void EveryFrame_KeepsTheSheet(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = BlockWithSheet();
            var plain = Run(m, true);
            var moved = new DMesh3(m);
            foreach (int v in moved.VertexIndices())
                moved.SetVertex(v, s.Apply(m.GetVertex(v)));
            var r = Run(moved, true);
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.WrapOfInput, r.LostSurfaceAttempt);
            Assert.True(r.LostSurfaceShare < 0.001);
            if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                Assert.Equal(Bits(plain.Mesh), Bits(r.Mesh, 1 / s.Scale));
        }

        static MeshRobustRepair.ShapeLoss Loss(double lost, double missing, double filled, double added)
        {
            return new MeshRobustRepair.ShapeLoss() { LostSurface = lost, MissingSolid = missing, FilledSpace = filled, AddedSurface = added };
        }

        [Fact]
        public void AnAttemptCounts_OnlyIfNothingElseIsWorse()
        {
            var today = Loss(0.2, 0.02, 0.02, 0.02);
            Assert.True(Loss(0.1, 0.03, 0.03, 0.03).Improves(today));
            Assert.False(Loss(0.11, 0, 0, 0).Improves(today));
            Assert.False(Loss(0, 0.031, 0, 0).Improves(today));
            Assert.False(Loss(0, 0, 0.031, 0).Improves(today));
            Assert.False(Loss(0, 0, 0, 0.031).Improves(today));
        }

        static MeshRobustRepairFilledSpace Space(DMesh3 given) { return MeshRobustRepairFilledSpace.Of(given, MeshRobustRepair.OrientedReference(given) ?? given); }

        [Fact]
        public void FilledSpace_IsNotTheOverlapWithAPartThatIsInsideOut()
        {
            // the winding numbers 1 and -1 cancel where the two overlap, and every ray from there crosses both: it reads like a hollow in the file as given
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One), other = Box(new Vector3d(0.5, 0.1, 0.1), new Vector3d(1.5, 0.9, 0.9)), union = new DMesh3(m);
            MeshEditor.Append(union, other);
            other.ReverseOrientation(true);
            MeshEditor.Append(m, other);
            Assert.True(new MeshRobustRepairFilledSpace(m, m).FilledShare(union) > 0.1);
            Assert.Equal(0.0, Space(m).FilledShare(union));
        }

        [Theory]
        [InlineData("volume differs from the input; input: not closed (winding number)", true)]
        [InlineData("not closed (winding number); input: volume differs from the input", true)]
        [InlineData("too many self-intersections; input: not closed (winding number)", false)]
        [InlineData("degenerate triangles", false)]
        public void AResolveThatFailedBeforeTheVolumeCheck_IsNotTriedAgain(string reason, bool again)
        {
            Assert.Equal(again, MeshRobustRepair.refused_by_volume(reason));
        }

        static DMesh3 Tube(double inner, bool plugged)
        {
            DMesh3 outside = new CappedCylinderGenerator() { BaseRadius = 1, TopRadius = 1, Height = 4, Slices = 32 }.Generate().MakeDMesh();
            DMesh3 bore = new CappedCylinderGenerator() { BaseRadius = (float)inner, TopRadius = (float)inner, Height = 3, Slices = 32 }.Generate().MakeDMesh();
            MeshTransforms.Translate(bore, 0, 2, 0);
            if (plugged)
                return outside;
            var cut = new ExactMeshBoolean(outside, bore, ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute());
            return cut.Result;
        }

        [Fact]
        public void BuriedShare_SeesABoreThatIsFilled()
        {
            DMesh3 given = Tube(0.2, false), filled = Tube(0.2, true);
            var space = new MeshRobustRepairFilledSpace(given, given);
            double wall = 2 * Math.PI * 0.2 * 2 + Math.PI * 0.04, share = wall / MeshMeasurements.AreaT(given, given.TriangleIndices());
            double buried = space.BuriedShare(filled);
            Assert.InRange(buried, 0.9 * share, 1.05 * share);
            Assert.Equal(buried, space.BuriedShare(filled));
            Assert.Equal(0, space.BuriedShare(new DMesh3(given)));
            // the filled bore is a small part of the solid, which the points of the grid hardly see
            Assert.True(space.FilledShare(filled) < 0.5 * buried);
            foreach (double k in new[] { 1 / 64.0, 1024 }) {
                DMesh3 g = new DMesh3(given), f = new DMesh3(filled);
                MeshTransforms.Scale(g, k); MeshTransforms.Scale(f, k);
                Assert.Equal(buried, new MeshRobustRepairFilledSpace(g, g).BuriedShare(f));
            }
        }

        static DMesh3 Box(double size, double x, bool open = false)
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x, 0, 0), 0.5 * size * Vector3d.One) }.Generate().MakeDMesh();
            if (open)
                foreach (int t in new List<int>(box.TriangleIndices()))
                    if (box.GetTriNormal(t).y > 0.9)
                        box.RemoveTriangle(t);
            return box;
        }
        static DMesh3 Together(params DMesh3[] parts)
        {
            var all = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(all, p);
            return all;
        }
        static bool Keeps(DMesh3 given, DMesh3 first, DMesh3 other)
        {
            return new MeshRobustRepairKeptSurface(new MeshRobustRepairFilledSpace(given, given), first, 0.01).Keeps(other);
        }

        [Fact]
        public void ASmallHole_BesideALargePart_IsKept()
        {
            // (the walls of the hole are less than 1 % of the surface, so no share sees them)
            DMesh3 large = Box(6, 10), drilled = Tube(0.03, false), given = Together(large, drilled), filled = Together(large, Tube(0.03, true));
            Assert.True(new MeshRobustRepairFilledSpace(given, given).BuriedShare(filled) < 0.01);
            Assert.False(Keeps(given, given, filled));
            foreach (double k in new[] { 1 / 64.0, 1024 }) {
                DMesh3 g = new DMesh3(given), f = new DMesh3(filled);
                MeshTransforms.Scale(g, k); MeshTransforms.Scale(f, k);
                Assert.False(Keeps(g, g, f));
                Assert.True(Keeps(g, g, g));
            }
            // a hole that the first result has filled already is not its to keep, and neither is a part that it lacks
            Assert.True(Keeps(given, filled, filled));
            Assert.True(Keeps(given, large, filled));
            Assert.False(Keeps(given, given, large));
        }

        [Fact]
        public void ASmallSolid_BesideALargePart_IsNotEmptied()
        {
            DMesh3 large = Box(6, 10), given = Together(large, Box(2, 0, true)), solid = Together(large, Box(2, 0));
            // an open box as a wrap leaves it: a thin wall along its surface
            DMesh3 outside = Box(2, 0, true), inside = new DMesh3(outside);
            MeshTransforms.Scale(inside, 0.99);
            inside.ReverseOrientation();
            DMesh3 emptied = Together(large, outside, inside);
            Assert.False(Keeps(given, solid, emptied));
            Assert.True(Keeps(given, solid, solid));
            // a blob that is on the input in one place only has little to keep
            DMesh3 blob = Together(large, Box(2.6, -0.3));
            Assert.True(Keeps(given, blob, emptied));
        }

        // a fine wrap gets through a hole into a thin plate and leaves a skin: the plate is thinner than the usual depth of the points behind the surface
        [Theory]
        [InlineData(300, 0.02)]
        [InlineData(600, 0.01)]
        [InlineData(900, 0.007)]
        public void AThinPlateThatIsEmptied_IsNotKept(double relativeAlpha, double thickness)
        {
            DMesh3 plate = Box(Vector3d.Zero, new Vector3d(2, 1, thickness)), inside = Box(new Vector3d(0.001, 0.001, 0.001), new Vector3d(1.999, 0.999, thickness - 0.001));
            DMesh3 skin = new DMesh3(plate);
            inside.ReverseOrientation();
            MeshEditor.Append(skin, inside);
            var kept = new MeshRobustRepairKeptSurface(MeshRobustRepairFilledSpace.Of(plate, plate), plate, 3 / relativeAlpha);
            Assert.True(kept.Keeps(plate));
            Assert.False(kept.Keeps(skin));
        }

        // half of the small box's triangles are turned: the winding numbers of the input say nothing about it, only how often a ray crosses it
        [Fact]
        public void ASmallSolid_WithTrianglesTurnedBothWays_IsNotEmptied()
        {
            DMesh3 block = Box(1, 0), small = Box(0.1, 2), turned = new DMesh3();
            foreach (int t in small.TriangleIndices()) {
                Index3i v = small.GetTriangle(t);
                int a = turned.AppendVertex(small.GetVertex(v.a)), b = turned.AppendVertex(small.GetVertex(v.b)), c = turned.AppendVertex(small.GetVertex(v.c));
                turned.AppendTriangle(a, t % 2 == 0 ? b : c, t % 2 == 0 ? c : b);
            }
            DMesh3 given = Together(block, turned), first = Together(block, small);
            Vector3d wall = 0.004 * Vector3d.One, min = small.CachedBounds.Min, max = small.CachedBounds.Max;
            DMesh3 inside = Box(min + wall, max - wall);
            inside.ReverseOrientation();
            // (asked twice: the rays are shot once per point)
            var kept = new MeshRobustRepairKeptSurface(new MeshRobustRepairFilledSpace(given, given), first, 0.01);
            for (int i = 0; i < 2; ++i) {
                Assert.True(kept.Keeps(first));
                Assert.False(kept.Keeps(Together(first, inside)));     // (the surface is all there, the solid is not)
            }
        }

        // every ray leaves a box that is stored twice by an even number of triangles: there the winding number says that it is solid
        [Fact]
        public void ASmallSolid_StoredTwice_IsNotEmptied()
        {
            DMesh3 block = Box(1, 0), small = Box(0.1, 2), first = Together(block, small), given = Together(block, small, small);
            Vector3d wall = 0.004 * Vector3d.One, min = small.CachedBounds.Min, max = small.CachedBounds.Max;
            DMesh3 inside = Box(min + wall, max - wall);
            inside.ReverseOrientation();
            Assert.True(Keeps(given, first, first));
            Assert.False(Keeps(given, first, Together(first, inside)));
        }

        // the same through Apply(): the exact result brings the plate back, but has only two thirds of the box that the first result has whole
        [Fact]
        public void ASmallBox_WithTrianglesTurnedBothWays_IsNotEmptiedByAnAttempt()
        {
            DMesh3 small = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0, -0.4145, 0.143), 0.143 * Vector3d.One) }.Generate().MakeDMesh(), turned = new DMesh3();
            foreach (int t in small.TriangleIndices()) {
                Index3i v = small.GetTriangle(t);
                bool turn = (2948 >> t & 1) != 0;
                int a = turned.AppendVertex(small.GetVertex(v.a)), b = turned.AppendVertex(small.GetVertex(v.b)), c = turned.AppendVertex(small.GetVertex(v.c));
                turned.AppendTriangle(a, turn ? c : b, turn ? b : c);
            }
            DMesh3 m = Together(turned, WithoutFaces(Box(new Vector3d(0.05, 0.51, 0), new Vector3d(0.72, 1.18, 1.15)), -Vector3d.AxisZ),
                WithoutFaces(Box(new Vector3d(1.32, 0.05, 0), new Vector3d(2.03, 0.76, 0.82)), Vector3d.AxisX, Vector3d.AxisY),
                Box(new Vector3d(-1, 0, 0.41), new Vector3d(1.04, 0.74, 0.415)));
            m.ReverseOrientation();
            double Solid(DMesh3 r)
            {
                var tree = new DMeshAABBTree3(r, true);
                int n = 0;
                for (int i = 0; i < 1000; ++i)
                    if (tree.WindingNumber(new Vector3d(0, -0.4145, 0.143) + 0.14 * new Vector3d(-0.9 + 0.2 * (i % 10), -0.9 + 0.2 * (i / 10 % 10), -0.9 + 0.2 * (i / 100))) > 0.5)
                        n++;
                return n / 1000.0;
            }
            Assert.True(Solid(Run(m, false).Mesh) > 0.95);
            Assert.True(Solid(Run(m, true).Mesh) > 0.8);
        }

        [Fact]
        public void AHollowSmallerThanTheDistance_IsKept()
        {
            // (its wall is nearer than 1 % of the diagonal to the outside: only the space in front of the wall tells)
            DMesh3 large = Box(6, 10), hollow = Box(0.2, 0), body = Box(0.4, 0);
            hollow.ReverseOrientation();
            DMesh3 given = Together(large, body, hollow), filled = Together(large, body);
            Assert.False(Keeps(given, given, filled));
            Assert.True(Keeps(given, given, given));
            Assert.True(Keeps(given, filled, given));
        }

        [Fact]
        public void AWallInsideAnotherBody_IsNotToKeep()
        {
            // the first result lacks the second body, so its own wall inside that body is on the input but has no empty space in front
            DMesh3 a = Box(2, 0), b = Box(1.6, 1);
            Assert.True(Keeps(Together(a, b), a, ExactMeshBoolean.Union(new[] { a, b })));
        }

        [Fact]
        public void TheBetterAttempt_Wins()
        {
            var today = new MeshRobustRepair.ShapeLoss() { LostSurface = 0.4 };
            var good = new MeshRobustRepair.ShapeLoss() { LostSurface = 0.01 };
            var fair = new MeshRobustRepair.ShapeLoss() { LostSurface = 0.1 };
            var bad = new MeshRobustRepair.ShapeLoss() { LostSurface = 0.3 };
            Assert.True(fair.Wins(today, null));
            Assert.True(good.Wins(today, fair));
            Assert.False(fair.Wins(today, good));
            Assert.False(bad.Wins(today, null));
            // the lost surface itself must be halved, not only its sum with the buried
            today.LostSurface = today.BuriedSurface = 0.1;
            Assert.False(new MeshRobustRepair.ShapeLoss() { LostSurface = 0.09 }.Improves(today));
        }

        static DMesh3 WithoutFaces(DMesh3 box, params Vector3d[] normals)
        {
            foreach (int t in new List<int>(box.TriangleIndices()))
                if (normals.Any(n => box.GetTriNormal(t).Dot(n) > 0.9))
                    box.RemoveTriangle(t);
            return new DMesh3(box, true);
        }

        [Fact]
        public void AThinPlate_IsKept_FromTheExactResult()
        {
            // the open boxes make the volume check refuse the exact result, and the grid of the solidify loses the plate
            DMesh3 m = Together(WithoutFaces(Box(new Vector3d(0.05, 0.51, 0), new Vector3d(0.72, 1.18, 1.15)), -Vector3d.AxisZ),
                WithoutFaces(Box(new Vector3d(1.32, 0.05, 0), new Vector3d(2.03, 0.76, 0.82)), Vector3d.AxisX, Vector3d.AxisY),
                Box(new Vector3d(-1, 0, 0.41), new Vector3d(1.04, 0.74, 0.415)));
            // (without the finer cells, which keep the plate)
            var off = Run(m, false, r => r.RefineLostPlaces = false);
            Assert.True(off.UsedSolidify);
            Assert.NotEqual(MeshRobustRepair.Losses.None, off.ResultLosses);
            var on = Run(m, true, r => r.RefineLostPlaces = false);
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.WithoutVolumeCheck, on.LostSurfaceAttempt);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, on.ResultPath);
            Assert.Equal(MeshRobustRepair.Losses.None, on.ResultLosses);
            Assert.False(on.UsedSolidify);
            Assert.True(on.UsedExactResolve);
            Assert.True(Inside(on.Mesh, new Vector3d(-0.7, 0.3, 0.4125)));
            Assert.True(on.Mesh.TriangleCount < 1000);
        }

        [Fact]
        public void ABoxWithASlit_IsNotEmptied()
        {
            // the first alpha passes the slit and leaves the box empty, twice the alpha does not
            DMesh3 box = WithoutFaces(Box(new Vector3d(2, 0, 0), new Vector3d(3, 1, 1)), Vector3d.AxisZ);
            Quad(box, new Vector3d(2, 0, 1), new Vector3d(2.93, 0, 1), new Vector3d(2.93, 1, 1), new Vector3d(2, 1, 1));
            Quad(box, new Vector3d(2.93, 0, 1), new Vector3d(3, 0, 1), new Vector3d(3, 0.35, 1), new Vector3d(2.93, 0.35, 1));
            Quad(box, new Vector3d(2.93, 0.65, 1), new Vector3d(3, 0.65, 1), new Vector3d(3, 1, 1), new Vector3d(2.93, 1, 1));
            DMesh3 block = Box(Vector3d.Zero, Vector3d.One);
            Quad(block, new Vector3d(1, 0.5, 0), new Vector3d(1.5, 0.5, 0), new Vector3d(1.5, 0.5, 1), new Vector3d(1, 0.5, 1));
            var on = Run(Together(block, box), true, r => { r.WrapRelativeAlpha = 130; r.WrapRelativeOffset = 1950; });
            o.WriteLine($"{on.LostSurfaceAttempt} alpha x{on.WrapAlphaEscalation} {on.ResultLosses}");
            Assert.True(Inside(on.Mesh, new Vector3d(2.5, 0.5, 0.5)));
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.WrapOfInput, on.LostSurfaceAttempt);
            Assert.Equal(2, on.WrapAlphaEscalation);
            Assert.Equal(2 * on.WrapRelativeOffset / on.WrapRelativeAlpha, on.AlphaWrap.UsedOffset > 0 ? on.AlphaWrap.UsedAlpha / on.AlphaWrap.UsedOffset : 0, 6);
        }

        [Fact]
        public void TheGapsBetweenSheets_AreMarkedWhereTheyAreFilled()
        {
            DMesh3 m = BlockWithSheet();
            foreach (double y in new[] { 0.508, 0.516 })
                Quad(m, new Vector3d(0.9, y, 1), new Vector3d(1.5, y, 1), new Vector3d(1.5, y, 0), new Vector3d(0.9, y, 0));
            var on = Run(m, true);
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.WrapOfInput, on.LostSurfaceAttempt);
            Assert.True(Inside(on.Mesh, new Vector3d(1.3, 0.504, 0.5)));
            Assert.Equal(MeshRobustRepair.Losses.NarrowSpace, on.ResultLosses);
        }

        [Fact]
        public void ADrillHole_BesideTheSheet_IsNotFilled()
        {
            // the wrap closes the hole (narrower than its alpha), whose wall is under 1 % of the surface: the first result stays
            DMesh3 block = Box(new Vector3d(2, 0, 0), new Vector3d(3, 1, 1));
            DMesh3 drill = new CappedCylinderGenerator() { BaseRadius = 0.012f, TopRadius = 0.012f, Height = 0.8f, Slices = 8 }.Generate().MakeDMesh();
            MeshTransforms.Translate(drill, 2.5, 0.5, 0.5);
            var cut = new ExactMeshBoolean(block, drill, ExactMeshBoolean.Operations.Difference);
            Assert.True(cut.Compute());
            DMesh3 m = Together(BlockWithSheet(), cut.Result);
            var off = Run(m, false);
            var on = Run(m, true);
            Assert.NotEqual(MeshRobustRepair.Losses.None, off.ResultLosses);
            Assert.False(Inside(on.Mesh, new Vector3d(2.5, 0.7, 0.5)));
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, on.LostSurfaceAttempt);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        [Fact]
        public void SurfaceThatOnlyMoved_IsKept()
        {
            DMesh3 a = Box(2, 0), grown = Box(2.03, 0), far = Box(2.5, 0);      // (0.4 % and 7 % of the diagonal at the sides)
            Assert.True(Keeps(a, a, grown));
            Assert.False(Keeps(a, a, far));
            Assert.False(Keeps(a, a, new DMesh3()));
            // a first result that is not on the input has nothing to keep
            Assert.True(Keeps(a, far, a));
        }

        [Fact]
        public void BuriedShare_IsNotSurfaceThatIsGone()
        {
            DMesh3 a = Tube(0.2, true), far = new DMesh3(a);
            MeshTransforms.Translate(far, 5, 0, 0);
            DMesh3 both = new DMesh3(a);
            MeshEditor.Append(both, far);
            Assert.Equal(0, new MeshRobustRepairFilledSpace(both, both).BuriedShare(a));
        }

        [Fact]
        public void BuriedShare_IsNotTheWallBetweenOverlappingBodies()
        {
            DMesh3 a = Tube(0.2, true), b = new DMesh3(a);
            MeshTransforms.Translate(b, 0.7, 0.5, 0);
            DMesh3 both = new DMesh3(a);
            MeshEditor.Append(both, b);
            // a sheet inside the body as well
            int v0 = both.AppendVertex(new Vector3d(-0.3, 1, -0.3)), v1 = both.AppendVertex(new Vector3d(0.3, 1, -0.3)), v2 = both.AppendVertex(new Vector3d(0, 1, 0.3));
            both.AppendTriangle(v0, v1, v2);
            DMesh3 union = ExactMeshBoolean.Union(new[] { a, b });
            Assert.Equal(0, new MeshRobustRepairFilledSpace(both, both).BuriedShare(union));
        }

        [Fact]
        public void Improves_CountsABuriedWallAsLost()
        {
            var today = new MeshRobustRepair.ShapeLoss() { LostSurface = 0.009 };
            Assert.True(new MeshRobustRepair.ShapeLoss() { LostSurface = 0, BuriedSurface = 0.004 }.Improves(today));
            Assert.False(new MeshRobustRepair.ShapeLoss() { LostSurface = 0, BuriedSurface = 0.006 }.Improves(today));
            today.LostSurface = 0.5;
            Assert.True(new MeshRobustRepair.ShapeLoss() { LostSurface = 0, BuriedSurface = 0.009 }.Improves(today));
            Assert.False(new MeshRobustRepair.ShapeLoss() { LostSurface = 0, BuriedSurface = 0.011 }.Improves(today));
        }

        [Fact]
        public void LostArea_WithoutTheOutsideShare_IsTheSameOtherwise()
        {
            DMesh3 a = BlockWithSheet(), b = new Sphere3Generator_NormalizedCube() { Radius = 0.6, EdgeVertices = 12 }.Generate().MakeDMesh();
            var full = MeshRobustRepairLostArea.Measure(a, b, 0.01);
            var part = MeshRobustRepairLostArea.Measure(a, b, 0.01, outsideArea: false);
            Assert.True(full.LostOutsideArea > 0 && full.LostArea > 0);
            Assert.Equal(0, part.LostOutsideArea);
            Assert.Equal(full.LostArea, part.LostArea);
            Assert.Equal(full.MaxDistance, part.MaxDistance);
            Assert.Equal(full.LostTriangles, part.LostTriangles);
        }

        [Fact]
        public void FilledSpace_SeesAHollowAndARoom_ButNoWallThickness()
        {
            DMesh3 outer = Box(Vector3d.Zero, Vector3d.One), hollow = Box(new Vector3d(0.2, 0.2, 0.2), new Vector3d(0.8, 0.8, 0.8));
            DMesh3 body = new DMesh3(outer), inner = new DMesh3(hollow);
            inner.ReverseOrientation(true);
            MeshEditor.Append(body, inner);
            var space = Space(body);
            Assert.Equal(0.0, space.FilledShare(body));
            Assert.InRange(space.FilledShare(outer), 0.18, 0.24);       // 0.216 of the cube
            // hollow wound along with the body: the file does not say that it is empty
            DMesh3 along = new DMesh3(outer);
            MeshEditor.Append(along, hollow);
            Assert.Equal(0.0, Space(along).FilledShare(outer));
            // a room without a floor, filled by a block; the lid gets a thickness of its own
            DMesh3 room = BoxWithSheetLid();
            var roomSpace = Space(room);
            Assert.True(roomSpace.FilledShare(Box(Vector3d.Zero, new Vector3d(1, 1, 0.61))) > 0.25);      // (just below the sheet its own winding number is up to 1/2)
            Assert.Equal(0.0, roomSpace.FilledShare(Box(new Vector3d(0, 0, 0.606), new Vector3d(1, 1, 0.614))));
        }

        // a hollow box whose wall is thinner than a cell of the old sample grid, beside a small solid block: the first result has lost the box, an attempt brings back
        // both sides of its wall with nothing between them. The surface is all there and all that the first result has right is kept, so only the missing solid tells
        [Theory]
        [InlineData(0.02)]
        [InlineData(0.005)]
        public void AThinWall_LeftHollowByAnAttempt_IsMissingSolid(double wall)
        {
            DMesh3 Shell(double outer, double inner)        // (the space between two concentric boxes)
            {
                DMesh3 hollow = Box(new Vector3d(inner), new Vector3d(1 - inner));
                hollow.ReverseOrientation();
                return Together(Box(new Vector3d(outer), new Vector3d(1 - outer)), hollow);
            }
            DMesh3 block = Box(new Vector3d(1.1, 0.4, 0.4), new Vector3d(1.3, 0.6, 0.6));
            DMesh3 given = Together(Shell(0, wall), block);
            DMesh3 skins = Together(Shell(0, 0.05 * wall), Shell(0.95 * wall, wall), block);
            DMesh3 reference = MeshRobustRepair.OrientedReference(given) ?? given;
            double solid = 1 - Math.Pow(1 - 2 * wall, 3), share = solid / (solid + 0.2 * 0.2 * 0.2);
            double missing = MeshRobustRepairWrapVolume.MissingShare(given, reference, skins);
            Assert.InRange(missing, share - 0.06, share + 0.06);        // (asked in the middle of the wall: the skins do not count as solid)
            Assert.True(missing > MeshRobustRepairWrapVolume.MaxMissingShare);
            Assert.Equal(0.0, MeshRobustRepairWrapVolume.MissingShare(given, reference, given));
            Assert.True(Keeps(given, block, skins));        // (the rule that protects the first result does not see it)
        }

        // a box without its top is closed with a flat lid: 1 of 6 faces is new. The same number in every frame, and again on the same instance
        [Fact]
        public void AddedSurface_IsTheLidOfAnOpenBox_InEveryFrame()
        {
            DMesh3 open = Box(Vector3d.Zero, Vector3d.One);
            MeshEditor.RemoveTriangles(open, open.TriangleIndices().Where(t => open.GetTriNormal(t).z > 0.9).ToArray());
            double first = double.NaN;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(open, sim)) { MeasureAddedSurface = true };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.InRange(r.AddedSurfaceShare, 0.14, 1 / 6.0 + 1e-6);
                if (double.IsNaN(first))
                    first = r.AddedSurfaceShare;
                if (sim.IsExact)
                    Assert.Equal(first, r.AddedSurfaceShare);
                Assert.True(r.MeasureAddedSurface);
                // (the closed box adds nothing)
                Assert.True(r.Apply());
                Assert.Equal(0.0, r.AddedSurfaceShare);
                r.MeasureAddedSurface = false;
                Assert.True(r.Apply());
                Assert.True(double.IsNaN(r.AddedSurfaceShare));
            }
        }

        // the resolves that an Apply() keeps are gone before the attempts start: the same result as without keeping any
        [Fact]
        public void KeptResolves_DoNotChangeWhatTheOptionTakes()
        {
            MeshRobustRepair kept = Run(BlockWithSheet(), true), again;
            MeshRobustRepair.DisableApplyCacheOnThisThread = true;
            try {
                again = Run(BlockWithSheet(), true);
            } finally {
                MeshRobustRepair.DisableApplyCacheOnThisThread = false;
            }
            Assert.NotEqual(MeshRobustRepair.LostSurfaceAttempts.None, kept.LostSurfaceAttempt);
            Assert.Equal(again.LostSurfaceAttempt, kept.LostSurfaceAttempt);
            Assert.Equal(Bits(again.Mesh), Bits(kept.Mesh));
            Assert.Equal(again.ResultLosses, kept.ResultLosses);
        }

        // measured on the result that the option took, and it changes no result
        [Fact]
        public void AddedSurface_IsThatOfTheReplacement_AndChangesNothing()
        {
            MeshRobustRepair without = Run(BlockWithSheet(), true), r = Run(BlockWithSheet(), true, x => x.MeasureAddedSurface = true);
            Assert.NotEqual(MeshRobustRepair.LostSurfaceAttempts.None, r.LostSurfaceAttempt);
            Assert.Equal(Bits(without.Mesh), Bits(r.Mesh));
            Assert.True(double.IsNaN(without.AddedSurfaceShare));
            // (the number alone repairs nothing, also where surface is marked as lost)
            MeshRobustRepair marked = Run(BlockWithSheet(), false), measured = Run(BlockWithSheet(), false, x => x.MeasureAddedSurface = true);
            Assert.True(measured.LostSurfaceShare > 0.05 && measured.AddedSurfaceShare >= 0);
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, measured.LostSurfaceAttempt);
            Assert.Equal(Bits(marked.Mesh), Bits(measured.Mesh));
            DMesh3 given = BlockWithSheet();
            double tolerance = MeshRobustRepair.AddedSurfaceTolerance * given.GetBounds().DiagonalLength;
            foreach (bool parallel in new[] { false, true }) {
                var report = MeshRobustRepairLostArea.Measure(r.Mesh, given, tolerance, parallel, outsideArea: false);
                Assert.Equal(report.LostArea / report.InputArea, r.AddedSurfaceShare, 12);
            }
        }

        // the report describes the result that was taken, not the first one
        [Fact]
        public void TheReport_IsThatOfTheReplacement()
        {
            DMesh3 input = BlockWithSheet();
            MeshEditor.Append(input, Box(new Vector3d(2, 0, 0), new Vector3d(3, 1, 1)));       // clean, passes through in the first result
            var off = new MeshRobustRepair(new DMesh3(input)) { MeasureLostArea = true, MeasureResultVolumeIoU = true, MarkLostSurface = true };
            var on = new MeshRobustRepair(new DMesh3(input)) { MeasureLostArea = true, MeasureResultVolumeIoU = true, RepairLostSurface = true };
            Assert.True(off.Apply());
            Assert.True(on.Apply());
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.WrapOfInput, on.LostSurfaceAttempt);
            Assert.Equal(12, off.PassedThroughTriangles);
            Assert.Equal(0, on.PassedThroughTriangles);         // the clean box was wrapped as well
            Assert.NotNull(on.AlphaWrap);
            Assert.NotEmpty(off.LostTriangleIds);
            Assert.Empty(on.LostTriangleIds);
            Assert.True(on.LostArea < off.LostArea, on.LostArea + " " + off.LostArea);
            Assert.True(off.LostOpenSurfaceShare > 0 && on.LostOpenSurfaceShare == 0, off.LostOpenSurfaceShare + " " + on.LostOpenSurfaceShare);
            Assert.True(off.ResultVolumeIoU > 0.9999 && on.ResultVolumeIoU < 0.9999, off.ResultVolumeIoU + " " + on.ResultVolumeIoU);
        }
    }
}
