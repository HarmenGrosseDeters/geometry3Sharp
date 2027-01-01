using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.WrapInput by default after a refusal (#3248): a rough shell around the file with a named warning, what the wrap fills or empties is named, and results of the repair stay as they are </summary>
    public class MeshRobustRepairRefusedWrapTests
    {
        const MeshRobustRepair.Losses Filled = MeshRobustRepair.Losses.HollowSpaceFilled, Unclear = MeshRobustRepair.Losses.UnclearHollowSpace, Emptied = MeshRobustRepair.Losses.EnclosedSpace, Skin = MeshRobustRepair.Losses.ThickenedSurface;

        static DMesh3 Box(Vector3d min, Vector3d max, bool top, int n = 6, bool insideOut = false)
        {
            var m = new GridBox3Generator() { Box = new Box3d((min + max) / 2, (max - min) / 2), EdgeVertices = n + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            if (top == false)
                foreach (int t in m.TriangleIndices().ToArray())
                    if (Enumerable.Range(0, 3).All(i => m.GetVertex(m.GetTriangle(t)[i]).z == max.z)) m.RemoveTriangle(t);
            if (insideOut) m.ReverseOrientation();
            return new DMesh3(m, true);
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts) MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Sheet(double x0, double y0, double x1, double y1, double z)
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(x0, y0, z)); m.AppendVertex(new Vector3d(x1, y0, z)); m.AppendVertex(new Vector3d(x1, y1, z)); m.AppendVertex(new Vector3d(x0, y1, z));
            m.AppendTriangle(0, 1, 2); m.AppendTriangle(0, 2, 3);
            return m;
        }
        static DMesh3 Beside() => Sheet(1.3, -1, 3.3, 2, 0.5);
        static DMesh3 Through() => Sheet(-0.5, -0.5, 1.5, 1.5, 0.5);
        const double Skinless = 1e-4;
        static DMesh3 SheetAt(string where) => where == "beside" ? Beside() : where == "through" ? Through() : Sheet(-1, -1, 2, 2, -0.1);
        static DMesh3 Cube(double wall, bool insideOut = false) => Box(wall * Vector3d.One, (1 - wall) * Vector3d.One, true, 3, insideOut);
        static DMesh3 Torn(DMesh3 m, double share, int seed)
        {
            var rnd = new Random(seed);
            foreach (int t in m.TriangleIndices().ToArray())
                if (rnd.NextDouble() < share) m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        // (a coarser wrap takes a tenth of the time)
        static MeshRobustRepair Repair(DMesh3 input, MeshRobustRepair.InputWraps wraps = MeshRobustRepair.InputWraps.GridFilledSpaces, double alpha = 0.012, Action<MeshRobustRepair> set = null)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = wraps, SolidifyResolution = 48, WrapRelativeAlpha = 20, SurfaceWrapAlpha = alpha, SurfaceWrapOffset = 0.3 * alpha };
            set?.Invoke(r);
            Assert.Equal(r.Apply(), r.ResultReason == "");
            return r;
        }
        static string Bits(DMesh3 m) => string.Join(";", m.Vertices().Select(v => $"{v.x:R},{v.y:R},{v.z:R}")) + "|" + string.Join(";", m.Triangles());

        // the result is a clean solid that says what it is
        static void Shell(MeshRobustRepair r)
        {
            Assert.Equal("", r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh, true));
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.True(r.InputWrapReason != "", r.ResultPath + " " + r.ResultLosses);
            Assert.StartsWith("the result is a rough shell around the surfaces of the file, with some thickness and its narrow gaps closed, and not its repair: " + r.InputWrapReason, r.InputWrapWarning);
            Assert.True((r.ResultLosses & Skin) != 0);
            Assert.Equal((r.ResultLosses & Filled) != 0, r.InputWrapWarning.Contains("Hollow space of the file may be solid in it"));
            Assert.Equal((r.ResultLosses & Unclear) != 0, r.InputWrapWarning.Contains("An inner shell of the file may be the wall of a hollow space, and its inside may be solid in it"));
            Assert.Equal((r.ResultLosses & Emptied) != 0, r.InputWrapWarning.Contains("only an empty skin"));
            Assert.Equal("", r.NextStep);
        }

        // the exact result lacks the sheet, too much of the file: by default the wrap that SurfaceFilesAndFailures gives, None refuses as before
        [Theory]
        [InlineData("")] [InlineData("under")]
        public void ARefusalBecomesTheWrapOfTheFile(string where)
        {
            DMesh3 input = Joined(Cube(0), Through());
            if (where != "")
                MeshEditor.Append(input, SheetAt(where));
            MeshRobustRepair none = Repair(input, MeshRobustRepair.InputWraps.None);
            Assert.Equal(MeshRobustRepair.SurfaceLost, none.ResultReason);
            Assert.Equal("", none.InputWrapWarning);
            MeshRobustRepair r = Repair(input), option = Repair(input, MeshRobustRepair.InputWraps.SurfaceFilesAndFailures);
            Shell(r);
            Assert.Equal(MeshRobustRepair.SurfaceLost, r.InputWrapReason);
            Assert.Equal(Skin, r.ResultLosses);
            Assert.InRange(r.WrapMissingVolumeShare, 0, 0.01);
            Assert.InRange(r.LostSurfaceShare, 0, 0.01);
            Assert.True(none.GoneSurfaceShare > 0.1 && double.IsNaN(r.GoneSurfaceShare));       // (that of the refused result)
            Assert.Equal(Bits(option.Mesh), Bits(r.Mesh));
            Assert.Equal(option.ResultLosses, r.ResultLosses);
        }

        // SurfaceFiles has this step too, for a file that is mostly solid
        [Fact]
        public void SurfaceFilesWrapsARefusedSolid()
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Sheet(0.5, 0, 2, 1, 0.5)), MeshRobustRepair.InputWraps.SurfaceFiles, 0.03);
            Shell(r);
            Assert.Equal(MeshRobustRepair.SurfaceLost, r.InputWrapReason);
        }

        // a wrap sees a hollow body from outside only: it is filled, and that is named
        [Theory]
        [InlineData("beside", 0.2)] [InlineData("through", 0.2)] [InlineData("under", 0.2)] [InlineData("beside", 0.35)] [InlineData("through", 0.35)]
        public void AFilledHollowSpaceIsNamed(string where, double wall)
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Cube(wall, true), SheetAt(where)));
            Shell(r);
            Assert.Equal(Skin | Filled, r.ResultLosses);
            Assert.Equal(1, r.HollowSpacesFilled);
        }

        // a hollow cube of six walls that go into each other
        static DMesh3 Room(double wall, double into)
        {
            double a = wall - into, b = 1 - a;
            DMesh3 Wall(double x0, double y0, double z0, double x1, double y1, double z1) => Box(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1), true, 1);
            return Joined(Wall(0, 0, 0, 1, 1, wall), Wall(0, 0, 1 - wall, 1, 1, 1), Wall(0, 0, a, 1, wall, b), Wall(0, 1 - wall, a, 1, 1, b), Wall(0, a, a, wall, b, b), Wall(1 - wall, a, a, 1, b, b));
        }
        // the repair fills every hollow space, so that its result has no wall to count
        static void Fills(MeshRobustRepair r) { r.ExactResolve = false; r.RepairF = m => Cube(0); }

        // no part of the file is the wall of this hollow space; filled: nor has the refused result one
        [Theory]
        [InlineData(0.03, false, false)] [InlineData(0, false, false)] [InlineData(0.03, true, false)] [InlineData(0, true, true)] [InlineData(0.03, true, true)]
        public void AFilledRoomOfSixWallsIsNamed(double into, bool through, bool filled)
        {
            MeshRobustRepair r = Repair(Joined(Room(0.1, into), through ? Through() : Beside()), set: x => { if (filled) { Fills(x); x.MinVolumeIoU = 0; } });
            Shell(r);
            Assert.True((r.ResultLosses & Filled) != 0, r.ResultLosses.ToString());
        }

        [Theory]
        [InlineData("beside")] [InlineData("through")]
        public void AFilledHollowSpaceWithATornOrDoubledWallIsNamed(string where)
        {
            foreach (DMesh3 inner in new[] { new[] { Torn(Cube(0.2, true), 0.05, 1) }, new[] { Cube(0.2, true), Cube(0.2, true) } }.Select(p => Joined(p))) {
                MeshRobustRepair r = Repair(Joined(Cube(0), inner, SheetAt(where)));
                Shell(r);
                Assert.True((r.ResultLosses & Filled) != 0, r.ResultLosses.ToString());
            }
        }

        // 0.02 % of the solid: the wall may as well be a body stored inside out. Too small for the places: the walls are counted, in the file, in its bodies (a sheet through the space hides it there) and in the refused result
        [Theory]
        [InlineData("beside", true)] [InlineData("through", true)] [InlineData("room", false)] [InlineData("no sheet", true)]
        public void ATinyHollowSpaceIsUnclear(string where, bool filled)
        {
            DMesh3 input = where == "room" ? Joined(Room(0.47, 0.01), Through()) : Joined(Cube(0), Cube(0.47, true));
            if (where != "room" && where != "no sheet")
                MeshEditor.Append(input, SheetAt(where));
            MeshRobustRepair r = Repair(input, set: x => { if (filled) Fills(x); x.NoHollowsPutBack = where == "no sheet"; x.PassThroughCleanParts = where != "no sheet"; });
            Shell(r);
            Assert.Equal(Skin | Unclear, r.ResultLosses);
            Assert.Equal(1, r.HollowSpacesFilled);
        }

        // a body with a small hole is no sheet
        [Fact]
        public void AHollowSpaceInABodyWithAHoleIsCounted()
        {
            DMesh3 body = Cube(0);
            body.RemoveTriangle(0);
            Assert.Equal(1, Repair(Joined(body, Cube(0.47, true), Through()), alpha: 0.03, set: Fills).HollowSpacesFilled);
        }

        // two bodies or a hollow one? The file does not say, and the wrap would fill it: the refusal stays, with its reason
        [Theory]
        [InlineData("")] [InlineData("beside")] [InlineData("through")] [InlineData("under")]
        public void AnUnclearInnerShellStaysARefusal(string where)
        {
            DMesh3 input = Joined(Cube(0), Cube(0.05));
            if (where != "")
                MeshEditor.Append(input, SheetAt(where));
            MeshRobustRepair none = Repair(input, MeshRobustRepair.InputWraps.None), r = Repair(input);
            Assert.StartsWith(MeshRobustRepair.NestingAmbiguous, r.ResultReason);
            Assert.Equal(none.ResultReason, r.ResultReason);
            Assert.Equal("", r.InputWrapReason);
            Assert.Equal(none.ResultPath, r.ResultPath);
            Assert.Equal(Bits(none.Mesh), Bits(r.Mesh));
        }

        // the repair asks it only of a result that is good otherwise. Here the grid fills a tiny space in a body beside the two, and that is its reason
        [Fact]
        public void TheNestingIsAskedOfTheFile_WhereAnotherReasonCameFirst()
        {
            DMesh3 joined = Joined(Cube(0), Cube(0.05), Box(new Vector3d(1.2, 0, 0), new Vector3d(1.5, 0.3, 0.3), true, 1), Box(new Vector3d(1.34, 0.14, 0.14), new Vector3d(1.35, 0.15, 0.15), true, 1, true));
            Action<MeshRobustRepair> grid = x => { x.ExactResolve = x.PassThroughCleanParts = false; x.RepairF = m => new DMesh3(); x.NoHollowsPutBack = true; };
            // (also where every triangle has its own corners)
            var loose = new DMesh3();
            foreach (Index3i t in joined.Triangles())
                loose.AppendTriangle(loose.AppendVertex(joined.GetVertex(t.a)), loose.AppendVertex(joined.GetVertex(t.b)), loose.AppendVertex(joined.GetVertex(t.c)));
            foreach (DMesh3 input in new[] { joined, loose }) {
                MeshRobustRepair none = Repair(input, MeshRobustRepair.InputWraps.None, set: grid), r = Repair(input, set: grid);
                Assert.StartsWith(MeshRobustRepair.HollowFilled, none.ResultReason);
                Assert.Equal(MeshRobustRepair.NestingAmbiguous + "; " + none.ResultReason, r.ResultReason);
                Assert.Equal("", r.InputWrapReason);
            }
        }

        // (MinVolumeIoU = 0 turns the question off, here as in the repair)
        [Fact]
        public void WithoutTheVolumeCheck_TheNestingIsNotAsked()
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Cube(0.05), Through()), set: x => x.MinVolumeIoU = 0);
            Shell(r);
            Assert.Equal(Skin | Unclear, r.ResultLosses);
        }

        // a double wall, both sides outward, that does not refuse: small beside a large body, torn, or without its lid. The shell fills it, and no place tells (the file counts as solid twice there)
        [Theory]
        [InlineData("small", 0.005)] [InlineData("small", 0.1)] [InlineData("torn", 0.005)] [InlineData("torn", 0.05)] [InlineData("torn", 0.2)] [InlineData("lid", 0.02)] [InlineData("lid", 0.2)]
        public void AFilledDoubleWallIsUnclear(string how, double wall)
        {
            DMesh3 inner = how == "torn" ? Torn(Box(wall * Vector3d.One, (1 - wall) * Vector3d.One, true, 6), 0.05, 1) : how == "lid" ? Box(wall * Vector3d.One, (1 - wall) * Vector3d.One, false, 3) : Cube(wall);
            DMesh3 input = Joined(Cube(0), inner, Beside());
            if (how == "small")
                MeshEditor.Append(input, Joined(Box(new Vector3d(4, 0, 0), new Vector3d(6, 2, 2), true, 3), Sheet(3.5, -1, 6.5, 3, 1), Sheet(3.5, -1, 6.5, 3, 2.5)));
            Assert.NotEqual("", Repair(input, MeshRobustRepair.InputWraps.None).ResultReason);
            MeshRobustRepair r = Repair(input, alpha: how == "small" ? 0.02 : 0.03);
            Shell(r);
            Assert.True((r.ResultLosses & Unclear) != 0, r.ResultLosses.ToString());
            Assert.Equal(0, r.HollowSpacesFilled);
        }

        // (torn, with a sheet through both walls: only the file without its sheets shows it, not the refused result, which is asked after it; without two of its sides: only the file itself does)
        [Theory]
        [InlineData("torn")] [InlineData("sides")]
        public void AFilledDoubleWallIsUnclear_ByOneReadingOfTheFile(string how)
        {
            DMesh3 inner = how == "torn" ? Torn(Box(0.1 * Vector3d.One, 0.9 * Vector3d.One, true, 6), 0.05, 1) : Cube(0.1);
            if (how == "sides")
                foreach (int t in inner.TriangleIndices().ToArray())
                    if (inner.GetTriCentroid(t).z > 0.9 - 1e-9 || inner.GetTriCentroid(t).x > 0.9 - 1e-9) inner.RemoveTriangle(t);
            MeshRobustRepair r = Repair(Joined(Cube(0), inner, how == "torn" ? Through() : Beside()), alpha: 0.03);
            Shell(r);
            Assert.True((r.ResultLosses & Unclear) != 0, r.ResultLosses.ToString());
        }

        [Fact]
        public void SurfaceFilesAndFailuresNamesADoubleWall()
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Cube(0.05)), MeshRobustRepair.InputWraps.SurfaceFilesAndFailures, 0.03);
            Shell(r);
            Assert.Equal(Skin | Unclear, r.ResultLosses);
        }

        // (a cancel while the faults are counted: no success without the marks)
        [Theory]
        [InlineData(MeshRobustRepair.InputWraps.GridFilledSpaces)] [InlineData(MeshRobustRepair.InputWraps.SurfaceFilesAndFailures)]
        public void ACancelWhileTheFaultsAreCountedIsNoShell(MeshRobustRepair.InputWraps wraps)
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Cube(0.2, true), Beside()), wraps, 0.03, x => x.CancelF = () => x.PhaseMilliseconds.ContainsKey("surface.hollows"));
            Assert.Equal(("", ""), (r.InputWrapReason, r.InputWrapWarning));
            Assert.True(r.ResultReason != "" || r.CutShortByCancel, r.ResultPath + " " + r.ResultLosses);
        }
        [Fact]
        public void TheCountByPlacesStopsAtACancel()
        {
            int asked = 0;
            MeshRobustRepairWrapVolume.FilledByWrap(Cube(0), null, Cube(-0.01), Skinless, out _, false, cancelF: () => ++asked > 0);
            Assert.InRange(asked, 1, 3 * MeshRobustRepairWrapVolume.Grid);       // (once per slab, of both grids)
        }

        // a wrap that goes into a body and leaves a skin
        [Fact]
        public void AnEmptiedBodyIsNamed()
        {
            DMesh3 input = Joined(Box(Vector3d.Zero, Vector3d.One, false, 3), Beside());
            MeshRobustRepair r = Repair(input);
            Shell(r);
            Assert.True((r.ResultLosses & Emptied) != 0, $"{r.ResultLosses} {r.WrapMissingVolumeShare}");
            // (also a flat one, which is open on a side as wide as itself)
            MeshRobustRepair tray = Repair(Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 0.2), false, 3), Beside()), alpha: 0.03);
            Assert.True((tray.ResultLosses & Emptied) != 0, $"{tray.ResultLosses} {tray.WrapMissingVolumeShare}");
            // and a small one beside a large whole one, 3 % of the solid, with a sheet that disturbs its winding number
            MeshRobustRepair small = Repair(Joined(Cube(0), Box(new Vector3d(1.3, 0, 0), new Vector3d(1.6, 0.3, 0.3), false, 3), Through()), alpha: 0.02);
            Assert.True((small.ResultLosses & Emptied) != 0, $"{small.ResultLosses} {small.WrapMissingVolumeShare}");
            MeshRobustRepair refuses = Repair(input, set: x => x.RefuseWrapMissingVolume = true);
            Assert.NotEqual("", refuses.ResultReason);
            Assert.Equal("", refuses.InputWrapReason);
        }

        // the shell is measured like any other result
        [Fact]
        public void TheShellIsMeasured()
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Through()), alpha: 0.03, set: x => x.MeasureAddedSurface = x.MeasureFilledSpace = true);
            Shell(r);
            Assert.InRange(r.AddedSurfaceShare, 0, 1);
            Assert.InRange(r.FilledSpaceShare, 0, 1);
        }

        // a caller that wants no such surface keeps the refusal
        [Fact]
        public void SwitchesKeepTheRefusal()
        {
            DMesh3 input = Joined(Cube(0), Through());
            foreach (Action<MeshRobustRepair> set in new Action<MeshRobustRepair>[] { x => x.AlphaWrapFallback = false, x => x.NewSurfaceFallback = false, x => x.RefuseOpenSurfaces = true }) {
                MeshRobustRepair r = Repair(input, set: set);
                Assert.NotEqual("", r.ResultReason);
                Assert.Equal("", r.InputWrapReason);
                Assert.Equal("", r.InputWrapWarning);
            }
        }

        // a wrap too coarse for the parts: the refusal and its report stay
        [Fact]
        public void AWrapThatFailsLeavesTheRefusalAsItWas()
        {
            DMesh3 input = Joined(Cube(0), Through());
            MeshRobustRepair none = Repair(input, MeshRobustRepair.InputWraps.None);
            Assert.Equal(MeshRobustRepair.SurfaceLost, none.ResultReason);
            MeshRobustRepair r = Repair(input, alpha: 1);
            Assert.Equal(none.ResultReason, r.ResultReason);
            Assert.Equal("", r.InputWrapReason);
            Assert.Equal(none.ResultPath, r.ResultPath);
            Assert.Equal(none.ResultLosses, r.ResultLosses);
            Assert.Equal(none.LostSurfaceShare, r.LostSurfaceShare);
            Assert.Equal(none.HollowSpacesFilled, r.HollowSpacesFilled);
            Assert.Equal(Bits(none.Mesh), Bits(r.Mesh));
            Assert.Equal("", r.NextStep);
        }

        // cancelled at any time: no wrap, or one that was complete with its warning
        [Fact]
        public void ACancelledRepairIsNoWrap()
        {
            DMesh3 input = Joined(Cube(0), Cube(0.2, true), Beside());
            int all = 0;
            Repair(input, set: x => x.CancelF = () => { System.Threading.Interlocked.Increment(ref all); return false; });
            foreach (double at in new[] { 0.2, 0.6, 0.9, 0.99 }) {
                int n = 0;
                MeshRobustRepair r = Repair(input, set: x => x.CancelF = () => System.Threading.Interlocked.Increment(ref n) > at * all);
                if (r.ResultReason == "") {
                    Assert.True(r.CutShortByCancel && at > 0.9);
                    Assert.Contains("Hollow space", r.InputWrapWarning);
                } else
                    Assert.Equal("", r.InputWrapReason);
            }
        }

        // a result that the repair gives, clean or marked, is the same with and without the wrap of refusals
        [Fact]
        public void ResultsOfTheRepairStayAsTheyAre()
        {
            foreach (DMesh3 input in new[] { Cube(0), Joined(Cube(0), Cube(0.2, true)), Torn(Box(Vector3d.Zero, Vector3d.One, true, 6), 0.05, 1), Joined(Cube(0), Sheet(1.2, 0, 1.4, 0.2, 0.5)), Box(Vector3d.Zero, new Vector3d(1, 1, 0.2), false) }) {
                MeshRobustRepair none = Repair(input, MeshRobustRepair.InputWraps.None), r = Repair(input);
                Assert.Equal("", none.ResultReason);
                Assert.Equal("", r.InputWrapWarning);
                Assert.Equal(none.ResultLosses, r.ResultLosses);
                Assert.Equal(Bits(none.Mesh), Bits(r.Mesh));
            }
        }

        [Fact]
        public void RepeatedAndReusedRunsGiveTheSame()
        {
            DMesh3 input = Joined(Cube(0), Cube(0.2, true), Beside());
            MeshRobustRepair a = Repair(input), b = Repair(input);
            Assert.Equal(Bits(a.Mesh), Bits(b.Mesh));
            Assert.Equal(a.WrapMissingVolumeShare, b.WrapMissingVolumeShare);
            // a success after it has nothing of the wrap
            a.Mesh = Cube(0);
            Assert.True(a.Apply());
            Assert.Equal("", a.InputWrapWarning);
            Assert.Equal(MeshRobustRepair.Losses.None, a.ResultLosses);
            Assert.Equal(0, a.HollowSpacesFilled);
            Assert.True(double.IsNaN(a.WrapMissingVolumeShare));
        }

        [Fact]
        public void TheCountByPlacesIsTheSameInParallel()
        {
            DMesh3 bodies = Joined(Cube(0), Cube(0.2, true)), input = Joined(bodies, Through());
            double serial = MeshRobustRepairWrapVolume.FilledByWrap(input, bodies, Cube(-0.01), Skinless, out _, false);
            Assert.InRange(serial, 0.15, 0.21);      // (at most 0.6^3 of 1.02^3: near the sheet a place is not sure)
            Assert.Equal(serial, MeshRobustRepairWrapVolume.FilledByWrap(input, bodies, Cube(-0.01), Skinless, out _, true));
            Assert.True(MeshRobustRepairWrapVolume.FilledByWrap(input, null, Cube(-0.01), Skinless, out _) < serial);       // (the sheet hides places that the bodies alone show)
            Assert.Equal(0, MeshRobustRepairWrapVolume.FilledByWrap(input, bodies, bodies, Skinless, out _));
        }

        // faces in mixed directions: the winding number says empty, the crossings say solid
        [Fact]
        public void ABodyWithTurnedFacesIsNotFilled()
        {
            DMesh3 body = Cube(0), turned = new DMesh3();
            foreach (Index3i t in body.Triangles())
                turned.AppendTriangle(turned.AppendVertex(body.GetVertex(t.a)), turned.AppendVertex(body.GetVertex(turned.TriangleCount % 2 == 0 ? t.b : t.c)), turned.AppendVertex(body.GetVertex(turned.TriangleCount % 2 == 0 ? t.c : t.b)));
            Assert.Equal(0, MeshRobustRepairWrapVolume.FilledByWrap(turned, null, Cube(-0.01), Skinless, out _));
            Assert.Equal(0, MeshRobustRepairWrapVolume.FilledByWrap(Joined(turned, Through()), turned, Cube(-0.01), Skinless, out _));
        }

        // plates in a stack: the wrap closes the gaps between them, and says how much of the result that is
        static DMesh3 Stack(double gap)
        {
            var m = new DMesh3();
            for (int i = 0; i < 12; ++i)
                MeshEditor.Append(m, Box(new Vector3d(0, 0, i * (0.06 + gap)), new Vector3d(1, 1, i * (0.06 + gap) + 0.06), true, 1));
            return m;
        }
        [Theory]
        [InlineData(0.04, true)] [InlineData(0.004, false)] [InlineData(0.15, false)]
        public void HowMuchTheClosedGapsAreIsCounted(double gap, bool counted)
        {
            DMesh3 input = Joined(Stack(gap), Sheet(-1, -1, 2, 2, 0.03));      // (through the first plate)
            MeshRobustRepair r = Repair(input, set: x => { x.SurfaceWrapOffset = 0.1 * x.SurfaceWrapAlpha; x.MaxLostSurfaceShare = 0.01; });
            Shell(r);
            // (11 gaps of 0.04 beside 12 plates of 0.06, without the skin of 0.011 on each side: 0.17; narrower gaps are all skin, wider ones stay open)
            if (counted)
                Assert.InRange(r.InputWrapFilledShare, 0.12, 0.2);
            else
                Assert.InRange(r.InputWrapFilledShare, 0, 0.02);
            Assert.DoesNotContain("%", r.InputWrapWarning);
            r.Mesh = Cube(0);       // (the next input starts without it)
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.InputWrapFilledShare));
            Assert.Equal("", r.InputWrapWarning);
        }

        // a thin plate has few places on the usual grid: its share comes from a finer one, and that of a cube does not
        [Fact]
        public void AThinShellIsCountedOnAFinerGrid()
        {
            DMesh3 plates = Joined(Box(Vector3d.Zero, new Vector3d(1, 1, 0.005), true, 1), Box(new Vector3d(0, 0, 0.007), new Vector3d(1, 1, 0.012), true, 1), Box(new Vector3d(1, 1, 0.98), Vector3d.One, true, 1));
            MeshRobustRepairWrapVolume.FilledByWrap(plates, null, Box(Vector3d.Zero, new Vector3d(1, 1, 0.012), true, 1), Skinless, out double share);
            MeshRobustRepairWrapVolume.FilledByWrap(plates, null, Box(Vector3d.Zero, new Vector3d(1, 1, 0.012), true, 1), Skinless, out double fine, true, 2 * MeshRobustRepairWrapVolume.Grid);
            Assert.Equal(fine, share);
            MeshRobustRepairWrapVolume.FilledByWrap(Cube(0), null, Cube(-0.01), Skinless, out double cube);
            MeshRobustRepairWrapVolume.FilledByWrap(Cube(0), null, Cube(-0.01), Skinless, out double coarse, true, 2 * MeshRobustRepairWrapVolume.Grid);
            Assert.True(share > 0.05 && cube < 0.07 && coarse < 0.07, share + " " + cube + " " + coarse);
        }

        // the wider skin of a coarse wrap hides no filled space
        [Fact]
        public void TheSkinHidesNoFilledSpace()
        {
            DMesh3 input = Joined(Cube(0), Cube(0.2, true));
            double filled = MeshRobustRepairWrapVolume.FilledByWrap(input, null, Cube(-0.01), 0.1, out double withGaps), same = MeshRobustRepairWrapVolume.FilledByWrap(input, null, Cube(-0.01), Skinless, out double all);
            Assert.Equal(same, filled);
            Assert.True(withGaps > 0.01 && withGaps < filled && filled <= all);
        }

        // a crack is no space that one would miss
        [Fact]
        public void AThinSpaceIsNotNamed()
        {
            DMesh3 crack = Box(new Vector3d(0.3, 0.3, 0.5), new Vector3d(0.7, 0.7, 0.500005), true, 1, true);
            Assert.Equal(Skin, Repair(Joined(Cube(0), crack, Beside())).ResultLosses);
        }

        public static IEnumerable<object[]> Frames() { return Enumerable.Range(0, Similarity.All().Count()).Select(i => new object[] { i }); }

        [Theory]
        [MemberData(nameof(Frames))]
        public void ItIsTheSameInEveryFrame(int frame)
        {
            Similarity s = Similarity.All().ElementAt(frame);
            DMesh3 input = Joined(Cube(0), Cube(0.2, true), Through());
            MeshRobustRepair r = Repair(input, alpha: 0.033), q = Repair(Invariance.Transformed(input, s), alpha: 0.033);
            Shell(r);
            Assert.Equal(r.ResultLosses, q.ResultLosses);
            Assert.Equal(r.InputWrapWarning, q.InputWrapWarning);
            Assert.Equal(r.HollowSpacesFilled, q.HollowSpacesFilled);
            // (the wrap is as fine as the box of the file is large: a turned file has another share of filled space)
            if (s.IsExact)
                Assert.Equal(r.InputWrapFilledShare, q.InputWrapFilledShare);
            if (s.IsExact)
                Assert.Equal(Bits(r.Mesh), Bits(Invariance.MappedBack(q.Mesh, s)));
        }

        [Fact]
        public void SolidOpsPassesTheWarningOn()
        {
            MeshRobustRepair r = Repair(Joined(Cube(0), Cube(0.2, true), Beside()));
            Assert.Contains("Repair: " + r.InputWrapWarning + ".", SolidOps.CollectRepairWarnings(r));
        }

        // the result of the facade says by itself that it is no repair
        [Theory]
        [InlineData("solid")] [InlineData("mesh")]
        public void TheFacadeSaysThatItIsARoughShell(string facade)
        {
            var coarse = new SolidRepairFacadeOptions { WrapRelativeAlpha = 20 };
            DMesh3 file = Joined(Box(Vector3d.Zero, new Vector3d(1, 0.1, 0.1), true, 1), Sheet(0.3, -0.2, 0.7, 0.3, 0.05));
            GeometryResult<DMesh3> r = facade == "solid" ? SolidOps.Repair(file, coarse) : MeshOps.Repair(file, coarse);
            Assert.True(r.IsSuccess && r.IsRoughShell, r.Error);
            Assert.Equal(GeometryStatus.SuccessWithWarnings, r.Status);
            Assert.Contains(r.Warnings, w => w.Contains("rough shell") && w.Contains(MeshRobustRepair.SurfaceLost));
        }
        [Fact]
        public void ARepairIsNoRoughShell()
        {
            GeometryResult<DMesh3> repaired = SolidOps.Repair(Torn(Cube(0), 0.05, 1));
            Assert.True(repaired.IsSuccess && repaired.IsRoughShell == false);
            Assert.False(SolidOps.Repair(new DMesh3()).IsRoughShell);
            // (nor is a repair with warnings)
            GeometryResult<DMesh3> warned = SolidOps.Repair(Joined(Cube(0), Beside()), new SolidRepairFacadeOptions { WrapRelativeAlpha = 20 });
            Assert.Equal(GeometryStatus.SuccessWithWarnings, warned.Status);
            Assert.False(warned.IsRoughShell, string.Join(" | ", warned.Warnings));
        }
    }
}
