using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Small parts with cracks beside a far larger one (#4386): the lengths of the repair go by the large part, so most triangles of the small one can be deleted as loose ones, and the rest is closed
    /// flat. The result was accepted without a mark. MeshRobustRepair.PartsChanged counts such parts now.
    /// </summary>
    public class MeshRobustRepairShrunkPartsTests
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

        [Theory]
        [InlineData(100, 0.05, 2e-6, 2, false, true)]
        [InlineData(100, 0.05, 2e-6, 4, false, true)]
        [InlineData(100, 0.02, 4e-6, 3, true, true)]
        [InlineData(100, 0.2, 2e-6, 2, false, true)]
        [InlineData(100, 0.005, 2e-6, 2, false, true)]
        [InlineData(100, 0.5, 2e-6, 2, false, false)]
        [InlineData(3, 0.05, 2e-6, 2, false, false)]
        [InlineData(10000, 0.05, 1e-5, 2, false, false)]
        public void ASmallCrackedPart_IsMarkedWhereItIsFlat(double distance, double size, double crack, int n, bool ball, bool some)
        {
            int flat = 0;
            for (int seed = 0; seed < 12; ++seed) {
                var repair = new MeshRobustRepair(Scene(seed, distance, size, crack, n, 1e-6, ball));
                if (repair.Apply() == false) {
                    Assert.Equal(-1, repair.PartsChanged);
                    continue;
                }
                int shrunk = Solid(repair.Mesh, new Vector3d(distance, 0, 0), size) < 200 ? 1 : 0;
                flat += shrunk;
                Assert.Equal(shrunk, repair.PartsChanged);
                // (a larger part is seen by the marks for lost surface too: one mark is enough)
                bool surface = (repair.ResultLosses & MeshRobustRepair.Losses.OuterSurface) != 0;
                Assert.Equal(shrunk == 1 && surface == false ? MeshRobustRepair.Losses.Body : MeshRobustRepair.Losses.None, repair.ResultLosses & ~MeshRobustRepair.Losses.OuterSurface);
            }
            Assert.Equal(some, flat > 0);
        }

        static int Shrunk(DMesh3 given, DMesh3 result, Func<bool> cancelF = null) => MeshRobustRepair.shrunk_parts(given, result, cancelF ?? (() => false))?.Count ?? -1;

        static readonly Vector3d Far = new Vector3d(100, 0, 0);

        [Fact]
        public void AFlatRemnant_IsCountedInEveryFrame()
        {
            foreach (bool insideOut in new[] { false, true }) {
                DMesh3 part = At(Box(3), 0.05, Far), other = At(Box(2), 0.02, -Far);
                if (insideOut)
                    part.ReverseOrientation();
                DMesh3 given = Join(Box(2), part, other), flat = Join(Box(2), At(Box(2), 0.05, Far, true), other), both = Join(Box(2), At(Box(2), 0.05, Far, true), At(Box(2), 0.02, -Far, true));
                foreach (Similarity s in Similarity.All()) {
                    Assert.Equal(1, Shrunk(Invariance.Transformed(given, s), Invariance.Transformed(flat, s)));
                    Assert.Equal(2, Shrunk(Invariance.Transformed(given, s), Invariance.Transformed(both, s)));
                    Assert.Equal(0, Shrunk(Invariance.Transformed(given, s), Invariance.Transformed(Join(Box(2), At(Box(2), 0.05, Far), other), s)));
                }
            }
        }

        // a part that is a little smaller, or of which most is left, is no remnant; half of it is one
        [Theory]
        [InlineData(1.0, 0)]
        [InlineData(0.8, 0)]
        [InlineData(0.7, 1)]
        [InlineData(0.5, 1)]
        public void AShareOfThePart_IsCountedBelowThreeQuarters(double share, int shrunk)
        {
            DMesh3 left = At(Box(2), 0.05, Far);
            foreach (int v in left.VertexIndices())
                left.SetVertex(v, new Vector3d(Math.Min(left.GetVertex(v).x, 100 + 0.05 * (2 * share - 1)), left.GetVertex(v).y, left.GetVertex(v).z));
            Assert.Equal(shrunk, Shrunk(Join(Box(2), At(Box(3), 0.05, Far)), Join(Box(2), left)));
        }

        // Three copies have three times the volume of the solid, but all of its places. A hollow box with thin walls that came back a little smaller lacks the places, but has most of the volume.
        // In walls thinner still, hardly any place of the box lies: the points in the middle of the walls decide
        [Theory]
        [InlineData(3, 1, 1)]
        [InlineData(1, 0.92, 0.9)]
        [InlineData(3, 1, 0.98)]
        public void AResultWithTheVolumeOrThePlacesOfThePart_IsNotMarked(int copies, double size, double hollow)
        {
            DMesh3 wall = Box(2), given = Box(2), made = Join(Box(2), At(Box(2), 0.05 * size, Far));
            wall.ReverseOrientation();
            for (int i = 0; i < copies; ++i) {
                MeshEditor.Append(given, At(Box(3), 0.05, Far));
                if (hollow < 1)
                    MeshEditor.Append(given, At(new DMesh3(wall), 0.05 * hollow, Far));
            }
            if (hollow < 1)
                MeshEditor.Append(made, At(new DMesh3(wall), 0.05 * (hollow - (1 - size)), Far));
            Assert.Equal(0, Shrunk(given, made));
        }

        // sheets and bowls are no solids: what a repair makes of them can have any volume
        [Theory]
        [InlineData("sheet")]
        [InlineData("open box")]
        [InlineData("no lid")]
        public void APartThatIsNoSolid_IsNotMarked(string kind)
        {
            DMesh3 part = Box(3);
            MeshEditor.RemoveTriangles(part, part.TriangleIndices().Where(t => kind == "sheet" ? part.GetTriNormal(t).z < 0.5 : part.GetTriNormal(t).z > 0.5 || (kind == "open box" && part.GetTriNormal(t).z < -0.5)).ToList());
            Assert.Equal(0, Shrunk(Join(Box(2), At(part, 0.05, Far)), Join(Box(2), At(Box(2), 0.05, Far, true))));
        }

        // another body of the result crosses the box of the part: which of its triangles belong to the part is not known
        [Fact]
        public void WhereAnotherPartOfTheResultCrossesTheBox_NothingIsSaid()
        {
            DMesh3 given = Join(Box(2), At(Box(3), 0.05, Far)), flat = Join(Box(2), At(Box(2), 0.05, Far, true));
            Assert.Equal(1, Shrunk(given, flat));
            Assert.Equal(0, Shrunk(given, Join(flat, At(Box(2), 0.05, Far + new Vector3d(0.05, 0, 0)))));
        }

        // 400 clean boxes as loose triangles: far more than 4096 pieces, but few parts, as their corners lie at the same places
        [Fact]
        public void AFileOfManyLooseTriangles_IsAskedToo()
        {
            var rnd = new Random(100);
            DMesh3 given = Scene(100, 100, 0.05, 2e-6), clean = new DMesh3();
            for (int i = 0; i < 400; ++i)
                AppendCracked(clean, Box(2), 0.05, new Vector3d(-10 - i % 20, 5 + i / 20, 0), 0, rnd);
            DMesh3 result = Join(Box(2), At(Box(2), 0.05, new Vector3d(100, 0, 0), true));
            Assert.Equal(1, Shrunk(given, result));
            MeshEditor.Append(given, clean);
            MeshEditor.Append(result, clean);
            Assert.True(given.TriangleCount > 4096);
            double whole = 0.05 * 2 * Half.Length;
            Assert.Equal(400, MeshRobustRepairLostParts.Parts(given, true, out _).Count(p => Math.Abs(p.Bounds.DiagonalLength - whole) < 1e-9));
            Assert.Equal(1, Shrunk(given, result));
        }
        // ... and with more than 4096 pieces that share no corner nothing is measured, which is not "none"
        [Fact]
        public void TooManyPieces_AreNotMeasured()
        {
            var m = new DMesh3();
            for (int i = 0; i < 4097; ++i)
                AppendCracked(m, new DSubmesh3(Box(2), new[] { 0 }).SubMesh, 0.1, new Vector3d(i % 64, i / 64, 0), 0, new Random(1));
            Assert.Equal(-1, Shrunk(m, m));
            m.RemoveTriangle(0);
            Assert.Equal(0, Shrunk(m, m));
        }
        // a wrap of the file as it is makes a solid around its surfaces: nothing is said about its parts
        [Fact]
        public void AWrapOfTheFile_IsNotAsked()
        {
            var sheets = new DMesh3();      // two wavy sheets, one above the other: their boxes do not meet
            foreach (double z in new[] { 0, 2.5 }) {
                DMesh3 sheet = new GriddedRectGenerator() { EdgeVertices = 13, Width = 10, Height = 10, IndicesMap = new Index2i(1, 2) }.Generate().MakeDMesh();
                foreach (int v in sheet.VertexIndices()) {
                    Vector3d p = sheet.GetVertex(v);
                    sheet.SetVertex(v, new Vector3d(p.x, p.y, z + Math.Sin(p.x) * Math.Cos(0.7 * p.y)));
                }
                MeshEditor.Append(sheets, sheet);
            }
            var r = new MeshRobustRepair(sheets) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles, SurfaceWrapAlpha = 0.02, SurfaceWrapOffset = 0.005 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.NotEqual("", r.InputWrapReason);
            Assert.Equal(-1, r.PartsChanged);
        }

        [Fact]
        public void ACancelledCount_SaysNothing()
        {
            Assert.Equal(-1, Shrunk(Join(Box(2), At(Box(3), 0.05, Far)), Join(Box(2), At(Box(2), 0.05, Far, true)), () => true));
        }

        // a thin plate that is gone is found by both checks and counts once; a flat box, a filled gap and a plate that got shorter count beside it
        [Fact]
        public void EachChangedPart_CountsOnce()
        {
            DMesh3 Slab(double x, double length)
            {
                DMesh3 m = Box(3);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, new Vector3d(x, 0, 0) + m.GetVertex(v) / Half * new Vector3d(0.5 * length, 1e-3, 0.4) + 0.5 * length * Vector3d.AxisX);
                return m;
            }
            DMesh3 Turned(DMesh3 m) { m.ReverseOrientation(); return m; }
            MeshRobustRepair Run(DMesh3 given, DMesh3 made)
            {
                var r = new MeshRobustRepair(given) { RepairF = _ => new DMesh3(made), ExactResolve = false, MinVolumeIoU = 0, PassThroughCleanParts = false, CheckLostComponents = false, AlphaWrapFallback = false, MaxLostSurfaceShare = 1 };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.Repair, r.ResultPath);
                return r;
            }
            DMesh3 body = Slab(-0.5, 1);
            foreach (int v in body.VertexIndices())
                body.SetVertex(v, body.GetVertex(v) * new Vector3d(1, 1000, 2.5));
            DMesh3 gap = Turned(Slab(-0.4, 0.8)), shortGap = Turned(Slab(-0.4, 0.5));
            MeshRobustRepair one = Run(Join(body, Slab(3, 1)), body);
            Assert.Equal((1, MeshRobustRepair.Losses.OuterSurface), (one.PartsChanged, one.ResultLosses));
            MeshRobustRepair all = Run(Join(body, gap, Slab(3, 1), Slab(6, 1), At(Box(3), 0.05, Far)), Join(body, shortGap, Slab(6, 0.9), At(Box(2), 0.05, Far, true)));
            Assert.Equal(4, all.PartsChanged);
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface | MeshRobustRepair.Losses.NarrowSpace, all.ResultLosses & ~MeshRobustRepair.Losses.DividedSpace);
        }

        // the wrap moves all surface by its offset: points in the middle of a thin part say nothing there, so only remnants are asked
        [Fact]
        public void AfterTheWrap_ThinPartsAreNotAsked()
        {
            var r = new MeshRobustRepair(Join(Box(2), At(Box(2), 0.5, new Vector3d(0.7, 0.1, 0.1)))) {
                RepairF = m => new DMesh3(m), PassThroughCleanParts = false, ExactResolve = false, SkipSolidifyForTests = true, WrapRelativeAlpha = 12, WrapRelativeOffset = 120, SimplifyAlphaWrap = false, NoClusterRepair = true
            };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.Equal((0, true, false), (r.PartsChanged, r.PhaseMilliseconds.ContainsKey("shrunk_parts"), r.PhaseMilliseconds.ContainsKey("thin_parts")));
        }

        [Fact]
        public void TheCount_IsNoZero_WhereACheckSaidNothing()
        {
            AxisAlignedBox3d a = new AxisAlignedBox3d(0, 0, 0, 1, 1, 1), inA = new AxisAlignedBox3d(0, 0, 0, 1, 1, 0.01), other = new AxisAlignedBox3d(3, 0, 0, 4, 1, 0.01);
            List<AxisAlignedBox3d> Of(params AxisAlignedBox3d[] boxes) => new List<AxisAlignedBox3d>(boxes);
            Assert.Equal(0, MeshRobustRepair.changed_parts(true, Of(), 0, Of()));
            Assert.Equal(-1, MeshRobustRepair.changed_parts(false, Of(), 0, Of()));
            Assert.Equal(-1, MeshRobustRepair.changed_parts(true, Of(), 0, null));
            Assert.Equal(1, MeshRobustRepair.changed_parts(false, Of(), 0, Of(a)));
            Assert.Equal(3, MeshRobustRepair.changed_parts(true, Of(inA, other), 1, null));
            Assert.Equal(3, MeshRobustRepair.changed_parts(true, Of(inA, other), 1, Of(a)));
        }

        // the mark changes no mesh and starts no attempt; off with MarkLostSurface, and the same in a second run of the instance
        [Fact]
        public void TheMark_ChangesNothingElse()
        {
            int marked = 0;
            for (int seed = 0; seed < 12; ++seed) {
                DMesh3 m = Scene(seed, 100, 0.05, 2e-6);
                var off = new MeshRobustRepair(new DMesh3(m)) { MarkLostSurface = false };
                var on = new MeshRobustRepair(new DMesh3(m)) { RepairLostSurface = true };
                Assert.Equal(off.Apply(), on.Apply());
                Assert.True(off.Mesh.IsSameMesh(on.Mesh, true, true));
                Assert.Equal(-1, off.PartsChanged);
                Assert.Equal(MeshRobustRepair.Losses.None, off.ResultLosses);
                marked += Math.Max(0, on.PartsChanged);
                if (on.PartsChanged > 0) {
                    on.Mesh = Join(Box(2), At(Box(2), 0.05, Far));
                    Assert.True(on.Apply());
                    Assert.True(on.PartsChanged <= 0);
                    Assert.Equal(MeshRobustRepair.Losses.None, on.ResultLosses);
                }
            }
            Assert.True(marked > 0);
        }

        // one or more of up to three small things came out flat, in other scenes than those above
        [Theory]
        [InlineData(307, 1)]
        [InlineData(464, 1)]
        [InlineData(910, 1)]
        [InlineData(16, 1)]
        [InlineData(1318, 2)]
        public void AWrongResultOfARandomScene_IsMarked(int seed, int parts)
        {
            var solids = new List<Box3d>();
            var holes = new List<Box3d>();
            var repair = new MeshRobustRepair(RandomScene(seed, solids, holes));
            Assert.True(repair.Apply());
            Assert.False(IsRight(repair.Mesh, solids, holes));
            Assert.Equal(parts, repair.PartsChanged);
        }

        [Fact]
        public void ARightResultOfARandomScene_IsNotMarked()
        {
            int right = 0;
            for (int seed = 0; seed < 25; ++seed) {
                var solids = new List<Box3d>();
                var holes = new List<Box3d>();
                var repair = new MeshRobustRepair(RandomScene(seed, solids, holes));
                if (repair.Apply() == false || IsRight(repair.Mesh, solids, holes) == false)
                    continue;
                ++right;
                Assert.True(repair.PartsChanged <= 0, "seed " + seed);
            }
            Assert.True(right > 3, "right " + right);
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
    }
}
