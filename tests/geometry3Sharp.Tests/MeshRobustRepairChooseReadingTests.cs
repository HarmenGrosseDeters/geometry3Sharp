using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // ChooseReadingFirst (#3693): the reading of a file with triangles stored twice, or with three or more triangles at an edge, that gets the solidify is chosen before it runs
    public class MeshRobustRepairChooseReadingTests
    {
        static DMesh3 Box(Vector3d center, double half, int n)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(center, half * Vector3d.One), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }
        // a box with a hollow box in it, loose triangles, each stored twice with probability twice and missing with probability missing
        static DMesh3 HollowBox(int seed, double inner, int outerCells, int innerCells, double twice, double missing = 0)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            foreach (DMesh3 b in new[] { Box(Vector3d.Zero, 1, outerCells), Box(Vector3d.Zero, inner, innerCells) }) {
                if (m.TriangleCount > 0) b.ReverseOrientation();
                foreach (int t in b.TriangleIndices()) {
                    if (rnd.NextDouble() < missing) continue;
                    for (int q = rnd.NextDouble() < twice ? 2 : 1; q > 0; --q)
                        m.AppendTriangle(m.AppendVertex(b.GetTriVertex(t, 0)), m.AppendVertex(b.GetTriVertex(t, 1)), m.AppendVertex(b.GetTriVertex(t, 2)));
                }
            }
            return m;
        }
        static MeshRobustRepair Repair(DMesh3 input, bool choose = true)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { ChooseReadingFirst = choose, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            return r;
        }
        static string Bits(DMesh3 m)
        {
            return string.Join(";", m.VertexIndices().Select(v => m.GetVertex(v)).Select(p => BitConverter.DoubleToInt64Bits(p.x) + " " + BitConverter.DoubleToInt64Bits(p.y) + " " + BitConverter.DoubleToInt64Bits(p.z)))
                + "|" + string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t)));
        }

        static int Grids(MeshRobustRepair r) { return r.PhaseMilliseconds.Keys.Count(k => k == "solidify" || k == "full_solidify"); }
        // the second reading of this one is exact; the outer wall of Holes has gaps, and neither is
        static DMesh3 Exact(int seed = 1) { return HollowBox(seed, 0.6, 4, 3, 0.9); }
        static DMesh3 Holes(int seed = 1) { return HollowBox(seed, 0.6, 3, 3, 0.3, 0.15); }

        // the second reading is exact: no solidify at all (the kind of box of #3693, whose wrap took most of a minute and was thrown away)
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void ExactSecondReading_NeedsNoGrid(int seed)
        {
            MeshRobustRepair off = Repair(Exact(seed), false), on = Repair(Exact(seed));
            Assert.Equal(1, Grids(off));
            Assert.Equal(0, Grids(on));
            Assert.False(off.GridSavedByReading);
            Assert.True(on.UsedFullReading && on.GridSavedByReading);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, on.ResultPath);
            Assert.Equal(8 * (1 - 0.216), Invariance.Volume(on.Mesh), 6);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        // no reading is exact: one solidify instead of two, and the solid stays
        [Theory]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void NoExactReading_OneGrid(int seed)
        {
            MeshRobustRepair off = Repair(Holes(seed), false), on = Repair(Holes(seed));
            Assert.Equal(2, Grids(off));
            Assert.Equal(1, Grids(on));
            Assert.True(on.GridSavedByReading);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        // both readings come to the grid with solids as near to the input's: the first one gets it, as without the option. (The second one's result has a fifth of the solid wrong)
        [Fact]
        public void TheSameSolids_TheFirstReadingGoesOn()
        {
            DMesh3 m = MeshRobustRepairKeepExactTests.DamagedShapes(36, out _);
            Func<bool, MeshRobustRepair> run = (choose) => {
                var r = new MeshRobustRepair(new DMesh3(m)) { ChooseReadingFirst = choose, SolidifyResolution = 48, WrapRelativeAlpha = 20 };
                Assert.True(r.Apply(), r.ResultReason);
                return r;
            };
            MeshRobustRepair off = run(false), on = run(true);
            Assert.False(on.UsedFullReading);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        // every triangle twice: both readings are the same mesh, and nothing is chosen
        [Fact]
        public void SameReadings_ChooseNothing()
        {
            DMesh3 m = HollowBox(1, 0.6, 4, 3, 1.0);
            MeshRobustRepair off = Repair(m, false), on = Repair(m);
            Assert.False(on.GridSavedByReading);
            Assert.DoesNotContain(on.PhaseMilliseconds.Keys, k => k.EndsWith("choose"));      // (nor is the second reading repaired)
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        // copies of triangles a rounding apart: the edges are full, but both readings leave the copies out, so the second one is the same mesh and has nothing to choose
        [Theory]
        [InlineData(2)]
        [InlineData(8)]
        public void CopiesARoundingApart_ChooseNothing(int seed)
        {
            var rnd = new Random(seed);
            double missing = 0.02 + 0.25 * rnd.NextDouble();
            var m = new DMesh3();
            Action<DMesh3, int, Vector3d> add = (from, t, d) => m.AppendTriangle(m.AppendVertex(from.GetTriVertex(t, 0) + d), m.AppendVertex(from.GetTriVertex(t, 1) + d), m.AppendVertex(from.GetTriVertex(t, 2) + d));
            foreach (Vector3d center in new[] { Vector3d.Zero, new Vector3d(2, 2, 2) }) {
                DMesh3 box = Box(center, 1, 1 + seed % 4);
                foreach (int t in box.TriangleIndices())
                    if (rnd.NextDouble() >= missing) add(box, t, Vector3d.Zero);
            }
            var once = new DMesh3(m);
            foreach (int t in once.TriangleIndices().Where(t => t % 5 == 0)) add(once, t, 1e-11 * new Vector3d(1, 1, -1));
            MeshRobustRepair off = Repair(m, false), on = Repair(m);
            Assert.Equal(1, Grids(on));
            Assert.DoesNotContain(on.PhaseMilliseconds.Keys, k => k.EndsWith("choose"));
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        static MeshRobustRepair Damaged(int seed, bool choose, bool success)
        {
            var r = new MeshRobustRepair(MeshRobustRepairKeepExactTests.DamagedShapes(seed, out _)) { ChooseReadingFirst = choose, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.Equal(success, r.Apply());
            return r;
        }

        // the second reading's result is no better, and the first one's stands as without the option: it is refused (4); it lacks 18 % of the surface, the first one's 3 % (67)
        [Theory]
        [InlineData(4, false)]
        [InlineData(67, true)]
        public void NoBetterSecondReading_IsNotTaken(int seed, bool success)
        {
            MeshRobustRepair off = Damaged(seed, false, success), on = Damaged(seed, true, success);
            Assert.False(on.UsedFullReading);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        // both readings have the same solid, and the first one's result lacks a part that is inside out: only the second reading's repair can say that, and it refuses the result as without the option
        [Theory]
        [InlineData(25)]
        [InlineData(78)]
        public void APartInsideOutIsLost_RefusedAsWithoutTheOption(int seed)
        {
            MeshRobustRepair off = Damaged(seed, false, false), on = Damaged(seed, true, false);
            Assert.Equal(off.ResultReason, on.ResultReason);
            Assert.False(on.GridSavedByReading);
        }

        // both readings have the same solid, and the second one's result passes with more than 1 % lost: the first one's grid would show the same solid again
        [Fact]
        public void TheSameSolid_LacksMore_OneGrid()
        {
            MeshRobustRepair off = Damaged(101, false, true), on = Damaged(101, true, true);
            Assert.Equal(2, Grids(off));
            Assert.Equal(1, Grids(on));
            Assert.True(on.UsedFullReading && on.LostSurfaceShare > 0.01 && on.LostSurfaceShare < off.LostSurfaceShare);
        }

        // the first reading is refused, and the second one's exact result leaves a closed shell empty that runs the same way as the one around it: over a refusal that is not good enough, also where the refusal
        // is not known yet. (Before, the option let it pass without a mark: a sixth of the solid was wrong)
        [Fact]
        public void ShellsThatRunTheSameWay_RefusedAsWithoutTheOption()
        {
            DMesh3 m = NestedShells(657);
            Func<bool, MeshRobustRepair> run = (choose) => {
                var r = new MeshRobustRepair(new DMesh3(m)) { ChooseReadingFirst = choose, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
                Assert.False(r.Apply(), r.ResultPath.ToString());
                return r;
            };
            MeshRobustRepair off = run(false), on = run(true);
            Assert.Equal(off.ResultReason, on.ResultReason);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }
        // turned boxes that overlap, some with a hollow box and a core in them, loose triangles, some stored twice; a third of the shells runs the wrong way
        static DMesh3 NestedShells(int seed)
        {
            var rnd = new Random(seed);
            var m = new DMesh3();
            int bodies = 1 + rnd.Next(3);
            double twice = 0.3 * rnd.Next(2), missing = rnd.Next(3) == 0 ? 0.03 : 0;
            Matrix3d frame = Matrix3d.Identity;
            if (rnd.Next(2) == 0) {
                var axis = new Vector3d(rnd.NextDouble() + 0.1, rnd.NextDouble(), rnd.NextDouble());
                frame = Matrix3d.AxisAngleD(axis.Normalized, 360 * rnd.NextDouble());
            }
            double scale = rnd.Next(3) == 0 ? 1000 : 1;
            Vector3d center = Vector3d.Zero;
            for (int b = 0; b < bodies; ++b) {
                double half = 0.4 + 0.6 * rnd.NextDouble();
                var shells = new List<(double half, int n)>() { (half, 1 + rnd.Next(4)) };
                if (b > 0) center += new Vector3d(1.5 * rnd.NextDouble() + 0.3, rnd.NextDouble(), rnd.NextDouble());
                if (rnd.Next(2) == 0) {
                    double inner = half * (0.3 + 0.5 * rnd.NextDouble());
                    shells.Add((inner, 1 + rnd.Next(3)));
                    if (rnd.Next(3) == 0) shells.Add((0.5 * inner, 1 + rnd.Next(2)));
                }
                for (int k = 0; k < shells.Count; ++k) {
                    DMesh3 box = Box(Vector3d.Zero, shells[k].half, shells[k].n);
                    if (k == 1) box.ReverseOrientation();
                    if (rnd.Next(3) == 0) box.ReverseOrientation();
                    foreach (int t in box.TriangleIndices()) {
                        if (rnd.NextDouble() < missing) continue;
                        rnd.NextDouble();
                        for (int copies = rnd.NextDouble() < twice ? 2 : 1, i = 0; i < copies; ++i) {
                            if (i == 1) rnd.NextDouble();
                            m.AppendTriangle(m.AppendVertex(scale * (frame * (box.GetTriVertex(t, 0) + center))), m.AppendVertex(scale * (frame * (box.GetTriVertex(t, 1) + center))),
                                m.AppendVertex(scale * (frame * (box.GetTriVertex(t, 2) + center))));
                        }
                    }
                }
            }
            return m;
        }

        [Fact]
        public void Reuse_SameInstance_SameBits()
        {
            var r = new MeshRobustRepair(Exact()) { ChooseReadingFirst = true, SolidifyResolution = 32, WrapRelativeAlpha = 20 };
            Assert.True(r.Apply());
            string first = Bits(r.Mesh);
            Assert.True(r.GridSavedByReading);
            // a clean input next: the state of the first one is gone, the setting stays
            r.Mesh = Box(Vector3d.Zero, 1, 2);
            Assert.True(r.Apply());
            Assert.False(r.GridSavedByReading || r.UsedFullReading);
            r.Mesh = Exact();
            Assert.True(r.Apply());
            Assert.True(r.ChooseReadingFirst && r.GridSavedByReading);
            Assert.Equal(first, Bits(r.Mesh));
        }

        [Theory]
        [InlineData(false, 0)]
        [InlineData(false, 1)]
        [InlineData(false, 2)]
        [InlineData(true, 0)]
        [InlineData(true, 1)]
        [InlineData(true, 2)]
        public void SimilarityFrames(bool holes, int third)
        {
            DMesh3 m = holes ? Holes() : Exact();
            MeshRobustRepair reference = Repair(m);
            double volume = Invariance.Volume(reference.Mesh);
            foreach (Similarity s in Similarity.All().Where((_, i) => i % 3 == third)) {
                MeshRobustRepair r = Repair(Invariance.Transformed(m, s));
                if (s.IsExact)      // (turned, the first reading of Exact can be exact itself)
                    Assert.True(r.GridSavedByReading, s.ToString());
                double k = Math.Pow(s.Scale, 3);
                Assert.True(Math.Abs(Invariance.Volume(r.Mesh) / k - volume) < (holes ? 0.05 : 1e-6) * volume, s + ": " + Invariance.Volume(r.Mesh) / k + " / " + volume);
                if (s.IsExact)
                    Assert.Equal(Bits(Invariance.Transformed(reference.Mesh, s)), Bits(r.Mesh));
            }
        }

        // a cancel at any time ends the repair, also inside the second reading, and is not taken for a choice
        [Fact]
        public void Cancel_AtAnyTime()
        {
            int calls = 0;
            var whole = new MeshRobustRepair(Exact()) { ChooseReadingFirst = true, SolidifyResolution = 32, WrapRelativeAlpha = 20, CancelF = () => { System.Threading.Interlocked.Increment(ref calls); return false; } };
            Assert.True(whole.Apply());
            Assert.False(whole.CancelF());
            for (int i = 1; i <= 5; ++i) {
                int left = calls * i / 6;
                var r = new MeshRobustRepair(Exact()) { ChooseReadingFirst = true, SolidifyResolution = 32, WrapRelativeAlpha = 20, CancelF = () => System.Threading.Interlocked.Decrement(ref left) < 0 };
                Assert.False(r.Apply(), i + ": " + r.ResultPath);
                Assert.True(r.CancelF());
            }
        }
    }
}
