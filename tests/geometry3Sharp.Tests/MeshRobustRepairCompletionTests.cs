using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// The last step of a refused MeshRobustRepair (#1786): crossings of a solidify result are resolved, solids that the result lacks are put back; what it cannot complete is refused as before
    /// </summary>
    public class MeshRobustRepairCompletionTests
    {
        static DMesh3 Box(double x, double size) => Box(new Vector3d(x, 0, 0), 0.5 * size * Vector3d.One);
        static DMesh3 Box(Vector3d center, Vector3d half)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(center, half), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        static DMesh3 Ball(double x, double radius, int edge = 8)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edge }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, x, 0, 0);
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        static DMesh3 Reversed(DMesh3 m) { m = new DMesh3(m); m.ReverseOrientation(); return m; }
        static DMesh3 Holed(DMesh3 m, int triangles) { m = new DMesh3(m); foreach (int t in m.TriangleIndices().Take(triangles).ToList()) m.RemoveTriangle(t); return new DMesh3(m, true); }
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        static DMesh3 Soup(DMesh3 m)
        {
            var s = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                s.AppendTriangle(s.AppendVertex(m.GetVertex(v.a)), s.AppendVertex(m.GetVertex(v.b)), s.AppendVertex(m.GetVertex(v.c)));
            }
            return s;
        }
        static void Same(DMesh3 a, DMesh3 b) => Assert.Equal("", Invariance.Difference(a, b));

        // a repair whose stages keep only the unit ball of the input: the small solid beside it is lost
        static MeshRobustRepair Losing(DMesh3 input, bool completion = true) => new MeshRobustRepair(new DMesh3(input)) {
            RepairF = m => Ball(0, 1), PassThroughCleanParts = false, MinVolumeIoU = 0.9, MeasureResultVolumeIoU = true, MarkLostSurface = false, NoCompletion = completion == false
        };

        static void Complete(MeshRobustRepair r, double volume, double tolerance)
        {
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(1, Invariance.Volume(r.Mesh) / volume, tolerance);
            Assert.Empty(r.LostParts);
            Assert.False(r.LostPartsSearched);
            Assert.InRange(r.ResultVolumeIoU, 0.98, 1);
        }

        // the small part as the file can have it: clean, inside out, loose triangles, with a small hole, two solids that cross each other
        [Theory]
        [InlineData("clean")] [InlineData("inside out")] [InlineData("soup")] [InlineData("hole")] [InlineData("crossing")] [InlineData("hollow")]
        public void ALostSolid_IsPutBack(string kind)
        {
            DMesh3 part = Box(3, 0.2);
            double volume = 0.008;
            if (kind == "inside out") part = Reversed(part);
            if (kind == "soup") part = Soup(part);
            if (kind == "hole") part = Holed(Ball(3, 0.1), 2);
            if (kind == "hole") volume = Invariance.Volume(Ball(3, 0.1));
            if (kind == "crossing") { part = Join(part, Box(3.1, 0.2)); volume = 0.012; }
            if (kind == "hollow") { part = Join(part, Reversed(Box(3, 0.1))); volume = 0.007; }
            DMesh3 input = Join(Ball(0, 1), part);
            MeshRobustRepair before = Losing(input, false), r = Losing(input);
            Assert.False(before.Apply());
            Assert.NotEmpty(before.LostParts);
            Assert.Equal(0, before.LostPartsPutBack);
            Complete(r, Invariance.Volume(Ball(0, 1)) + volume, 1e-3);
            Assert.Equal(1, r.LostPartsPutBack);
            Assert.False(r.SolidifyResolved);
            // the rest of the result is as it was
            DMesh3 ball = before.Mesh;
            Assert.All(ball.VertexIndices(), v => Assert.Equal(ball.GetVertex(v), r.Mesh.GetVertex(v)));
            Assert.Equal(volume, new DSubmesh3(r.Mesh, r.Mesh.TriangleIndices().Where(t => r.Mesh.GetTriCentroid(t).x > 2)).SubMesh is DMesh3 s ? Invariance.Volume(s) : 0, 0.02 * volume);
        }

        // what is measured of the result is measured of the completed one, not of the refused one: the added surface is the lid over a hole in the ball, a smaller share with the box beside it
        [Fact]
        public void AddedSurfaceAndLostSurface_AreThoseOfTheCompletedResult()
        {
            DMesh3 input = Join(Holed(Ball(0, 1), 60), Box(3, 0.6)), ball = Ball(0, 1);
            MeshRobustRepair before = Losing(input, false), r = Losing(input), lost = Losing(input);
            before.MeasureAddedSurface = r.MeasureAddedSurface = lost.MeasureAddedSurface = true;
            r.MarkLostSurface = lost.MarkLostSurface = lost.RepairLostSurface = true;
            Assert.False(before.Apply());
            Assert.InRange(before.AddedSurfaceShare, 0.02, 0.2);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(1, r.LostPartsPutBack);
            double lid = before.AddedSurfaceShare * Invariance.Area(ball) / Invariance.Area(r.Mesh);
            Assert.InRange(r.AddedSurfaceShare / lid, 0.98, 1.02);
            Assert.Equal(0, r.LostSurfaceShare, 1e-3);
            // nothing is lost in the completed result, so no other attempt runs
            Assert.True(lost.Apply(), lost.ResultReason);
            Assert.Equal(MeshRobustRepair.LostSurfaceAttempts.None, lost.LostSurfaceAttempt);
            Assert.Equal(1, lost.LostPartsPutBack);
            Same(r.Mesh, lost.Mesh);
        }

        // the mark of the refused result (the box is lost) goes when the box is back, on every run, and stays when the completion comes to nothing
        [Fact]
        public void TheMarkOfTheRefusedResult_IsNotThatOfTheCompletedOne()
        {
            DMesh3 input = Join(Ball(0, 1), Box(3, 0.6));
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair before = Losing(input, false), r = Losing(input), failed = Losing(input);
                before.MarkLostSurface = r.MarkLostSurface = failed.MarkLostSurface = true;
                foreach (MeshRobustRepair m in new[] { before, r, failed }) {
                    m.Mesh = Invariance.Transformed(input, s);
                    m.RepairF = _ => Invariance.Transformed(Ball(0, 1), s);
                }
                failed.CompletionTestHook = (step, m) => { if (step == "whole") m.RemoveTriangle(0); };
                Assert.False(before.Apply());
                // (1e-3 in size at 5e6 from the origin, half of it counts as open: the step beside the surface is below the rounding there)
                Assert.True(before.ResultLosses.HasFlag(MeshRobustRepair.Losses.OuterSurface), s + " " + before.ResultLosses);
                Assert.False(failed.Apply());
                Assert.Equal((before.ResultLosses, before.LostSurfaceShare), (failed.ResultLosses, failed.LostSurfaceShare));
                for (int run = 0; run < 2; ++run) {
                    Assert.True(r.Apply(), s + ": " + r.ResultReason);
                    Assert.Equal(1, r.LostPartsPutBack);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                    Assert.Equal(MeshRobustRepair.Losses.None, r.ResultLosses);
                    r.Mesh = Invariance.Transformed(input, s);
                }
            }
        }

        [Fact]
        public void EveryLostSolid_IsPutBack()
        {
            DMesh3 input = Join(Ball(0, 1), Box(3, 0.2), Reversed(Box(4, 0.1)), Holed(Ball(5, 0.1), 1));
            MeshRobustRepair r = Losing(input);
            Complete(r, Invariance.Volume(Ball(0, 1)) + 0.009 + Invariance.Volume(Ball(5, 0.1)), 1e-3);
            Assert.Equal(3, r.LostPartsPutBack);
        }

        // the part of a small ball above y
        static DMesh3 Above(double y, double x = 3)
        {
            DMesh3 m = Ball(x, 0.1);
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).y < y).ToList())
                m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        // a sheet, a sheet in two layers, half a ball, the wall of a hollow space: no solid that could be put back. The outcome is the one without the step
        [Theory]
        [InlineData("sheet")] [InlineData("two layers")] [InlineData("half")]
        public void WhatIsNoSolid_StaysLost(string kind)
        {
            DMesh3 part = kind == "half" ? Above(0) : kind == "sheet" ? Above(0.07) : Join(Above(0), Reversed(Above(0)));
            DMesh3 input = Join(Ball(0, 1), part);
            MeshRobustRepair before = Losing(input, false), r = Losing(input);
            Assert.False(before.Apply());
            Assert.False(r.Apply());
            Assert.NotEmpty(before.LostParts);
            Assert.Equal(before.ResultReason, r.ResultReason);
            Assert.Equal(before.LostParts.Select(p => p.Bounds.ToString()), r.LostParts.Select(p => p.Bounds.ToString()));
            Assert.Equal(before.LostPartsSearched, r.LostPartsSearched);
            Assert.Equal(before.ResultPath, r.ResultPath);
            Assert.Equal(0, r.LostPartsPutBack);
            Same(before.Mesh, r.Mesh);
        }

        // refused for the sheet, but the solid beside it is back in the mesh that is left, and only the sheet is named
        [Fact]
        public void ASheetAndASolidLost_TheSolidIsBackInTheRefusedMesh()
        {
            MeshRobustRepair r = Losing(Join(Ball(0, 1), Above(0.07), Box(4, 0.2)));
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostFarOpenPart, r.ResultReason);
            Assert.Equal(1, r.LostPartsPutBack);
            Assert.True(Assert.Single(r.LostParts).Open);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(Invariance.Volume(Ball(0, 1)) + 0.008, Invariance.Volume(r.Mesh), 1e-9);
        }

        // the result has grown around the place of the part: a solid in it would be there twice
        [Fact]
        public void APartInsideTheResult_IsNotPutBack()
        {
            DMesh3 around = Box(3, 1), input = Join(Ball(0, 1), Box(3, 0.02));
            var r = new MeshRobustRepair(new DMesh3(input)) { RepairF = m => Join(Ball(0, 1), around), PassThroughCleanParts = false, MinVolumeIoU = 0.7 };
            Assert.False(r.Apply());
            Assert.Equal(0, r.LostPartsPutBack);
            Assert.Equal(MeshRobustRepair.LostSeparatePart, r.ResultReason);
        }

        // two crossing prisms, 1/300 of the scene: their intersection leaves triangles that are degenerate for the whole. They are collapsed, the part keeps its shape
        [Fact]
        public void APartWithTrianglesTooSmallForTheWhole_IsPutBackWithoutThem()
        {
            DMesh3 part = Join(Ball(20, 0.03, 5), Ball(20.0300001, 0.03, 5), Ball(20.015, 0.0300001, 5)), input = Join(Ball(0, 1), part);
            MeshRobustRepair r = Losing(input);
            var alone = new MeshRobustRepair(new DMesh3(part));
            Assert.True(alone.Apply(), alone.ResultReason);
            Assert.Equal(MeshRobustRepair.Defects.DegenerateTriangles, MeshRobustRepair.FindDefects(Join(Ball(0, 1), alone.Mesh)));
            Complete(r, Invariance.Volume(Ball(0, 1)) + Invariance.Volume(alone.Mesh), 1e-4);
            Assert.Equal(1, r.LostPartsPutBack);
        }

        // the settings that turn a check or a stage off turn the step off with it
        [Fact]
        public void WithoutVolumeChecks_NothingIsPutBack()
        {
            MeshRobustRepair r = Losing(Join(Ball(0, 1), Box(3, 0.2)));
            r.MinVolumeIoU = 0;
            Assert.True(r.Apply());
            Assert.Equal(0, r.LostPartsPutBack);
            Assert.Equal(Ball(0, 1).TriangleCount, r.Mesh.TriangleCount);
        }

        [Fact]
        public void EveryScale_GivesTheSame()
        {
            DMesh3 input = Join(Ball(0, 1), Join(Box(3, 0.2), Box(3.1, 0.2)), Holed(Ball(5, 0.1), 1));
            MeshRobustRepair b = Losing(input);
            Assert.True(b.Apply());
            foreach (Similarity s in Similarity.All()) {
                DMesh3 kept = Invariance.Transformed(Ball(0, 1), s);
                var r = Losing(Invariance.Transformed(input, s));
                // (the stand-in for the stages gets the mesh as given: a user function has no working frame)
                r.RepairF = m => new DMesh3(kept);
                Assert.True(r.Apply(), s + " " + r.ResultReason);
                Assert.Equal(2, r.LostPartsPutBack);
                Assert.Equal(1, Invariance.Volume(r.Mesh) / (Invariance.Volume(b.Mesh) * Math.Pow(s.Scale, 3)), 1e-6);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Same(b.Mesh, Invariance.MappedBack(r.Mesh, s));
            }
        }

        [Fact]
        public void OneInstanceTwice_AndTwoRuns_GiveTheSame()
        {
            DMesh3 input = Join(Ball(0, 1), Join(Box(3, 0.2), Box(3.1, 0.2)));
            MeshRobustRepair r = Losing(input), other = Losing(input);
            Assert.True(r.Apply());
            Assert.True(other.Apply());
            Same(r.Mesh, other.Mesh);
            DMesh3 first = r.Mesh;
            r.Mesh = new DMesh3(input);
            Assert.True(r.Apply());
            Same(first, r.Mesh);
            Assert.Equal(1, r.LostPartsPutBack);
            // and nothing of it is left for an input that needs no such step
            r.Mesh = Ball(0, 1);
            Assert.True(r.Apply());
            Assert.Equal(0, r.LostPartsPutBack);
            Assert.False(r.SolidifyResolved);
        }

        [Fact]
        public void ACancelAtAnyQuestion_IsFalse_WithTheRefusedMesh()
        {
            DMesh3 input = Join(Ball(0, 1), Join(Box(3, 0.2), Box(3.1, 0.2)));
            int before = 0, all = 0;
            MeshRobustRepair off = Losing(input, false), r = Losing(input);
            off.CancelF = () => { Interlocked.Increment(ref before); return false; };
            r.CancelF = () => { Interlocked.Increment(ref all); return false; };
            Assert.False(off.Apply());
            Assert.True(r.Apply());
            Assert.True(all > before + 3);
            for (int k = before; k < all; k += Math.Max(1, (all - before) / 12)) {
                int left = k;
                MeshRobustRepair c = Losing(input);
                c.CancelF = () => Interlocked.Decrement(ref left) < 0;
                Assert.False(c.Apply(), k + " of " + all);
                Same(off.Mesh, c.Mesh);
                Assert.Equal(0, c.LostPartsPutBack);
            }
        }

        // four thin plates, one with a hole, which the exact resolve refuses: the solidify's contour crosses itself (its own repair is off, MeshRobustRepairTests.WithUnrepairedContour)
        static DMesh3 Plates() { DMesh3 all = MeshRobustRepairTests.ThinPlates(6); return Holed(new DSubmesh3(all, all.TriangleIndices().Take(4 * 12)).SubMesh, 1); }
        static MeshRobustRepair Crossing(DMesh3 input, bool completion = true) => new MeshRobustRepair(new DMesh3(input)) {
            RepairF = m => new DMesh3(m), PassThroughCleanParts = false, AlphaWrapFallback = false, SolidifyResolution = 16, NoCompletion = completion == false
        };
        static bool Applied(MeshRobustRepair r) => MeshRobustRepairTests.WithUnrepairedContour(() => r.Apply());

        [Fact]
        public void TheCrossingsOfASolidify_AreResolved_InEveryFrame()
        {
            int resolved = 0;
            DMesh3 first = null;
            foreach (Similarity s in Similarity.All()) {
                DMesh3 input = Invariance.Transformed(Plates(), s);
                MeshRobustRepair before = Crossing(input, false), r = Crossing(input);
                bool ok = Applied(before);
                Assert.True(Applied(r), s + " " + r.ResultReason);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
                Assert.Equal(ok == false, r.SolidifyResolved);
                Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
                Assert.Equal("", r.SolidifyReason + r.ResultReason);
                if (ok)
                    continue;
                ++resolved;
                Assert.Equal("self-intersections", before.ResultReason);
                Assert.Equal(1, Invariance.Volume(r.Mesh) / Invariance.Volume(before.Mesh), 1e-2);
                // the surface away from the crossings is the same: most corners stay
                var corners = new HashSet<Vector3d>(r.Mesh.Vertices());
                Assert.True(before.Mesh.Vertices().Count(corners.Contains) > 0.9 * before.Mesh.VertexCount);
                Assert.InRange(r.Mesh.TriangleCount, 0.9 * before.Mesh.TriangleCount, 1.1 * before.Mesh.TriangleCount);
                if (first == null)
                    first = r.Mesh;
                else if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Same(first, Invariance.MappedBack(r.Mesh, s));
            }
            Assert.True(resolved >= 3, "refused without the step: " + resolved);
        }

        [Theory]
        [InlineData("exact resolve off")] [InlineData("too many pairs")] [InlineData("no round")]
        public void TheCrossingsStay_WhereTheResolveIsOff(string kind)
        {
            MeshRobustRepair before = Crossing(Plates(), false), r = Crossing(Plates());
            if (kind == "exact resolve off") r.ExactResolve = false;
            if (kind == "too many pairs") r.ExactResolveMaxPairs = 1;
            if (kind == "no round") r.ExactResolveRounds = 0;
            Assert.False(Applied(before));
            Assert.False(Applied(r));
            Assert.Equal("self-intersections", r.ResultReason);
            Assert.Equal("self-intersections", r.SolidifyReason);
            Assert.False(r.SolidifyResolved);
            Same(before.Mesh, r.Mesh);
        }

        // both at once: the solidify crosses itself and does not see a small solid beside the plates
        [Fact]
        public void CrossingsAndALostSolid_BothAreCompleted()
        {
            DMesh3 input = Join(Plates(), Box(2.5, 0.01));
            MeshRobustRepair before = Crossing(input, false), r = Crossing(input);
            before.SolidifyResolution = r.SolidifyResolution = 24;
            before.NoBodiesPutBack = r.NoBodiesPutBack = true;      // (that step would have the solid back before: TheStepForLostBodies_GivesTheSameResult)
            Assert.False(Applied(before));
            Assert.True(Applied(r), before.ResultReason + " / " + r.ResultReason);
            Assert.True(r.SolidifyResolved);
            Assert.Equal(1, r.LostPartsPutBack);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
        }

        // ---- the checks of what the step made, each with a fault put in after it

        static void Shrink(DMesh3 m, List<int> ids, double factor)
        {
            Vector3d c = Vector3d.Zero;
            foreach (int v in ids)
                c += m.GetVertex(v) / ids.Count;
            foreach (int v in ids)
                m.SetVertex(v, c + factor * (m.GetVertex(v) - c));
        }

        // each solid of these about its own centre
        static void ShrinkSolids(DMesh3 m, double factor, Func<ICollection<int>, bool> where = null)
        {
            var parts = new MeshConnectedComponents(m);
            parts.FindConnectedT();
            foreach (MeshConnectedComponents.Component part in parts.Components) {
                var corners = new HashSet<int>(part.Indices.SelectMany(t => m.GetTriangle(t).array));
                if (where == null || where(corners))
                    Shrink(m, corners.ToList(), factor);
            }
        }

        // the resolve may change the volume by 1 %, and that of a small part by a quarter
        [Theory]
        [InlineData("", 1, true)] [InlineData("all", 0.996, false)] [InlineData("all", 0.998, true)] [InlineData("small", 0.6, false)] [InlineData("small", 0.98, true)]
        public void AResolveThatChangesTheSolid_IsNotTaken(string what, double factor, bool taken)
        {
            DMesh3 input = Join(Plates(), Box(2.5, 0.1));
            MeshRobustRepair r = Crossing(input), before = Crossing(input, false);
            r.SolidifyResolution = before.SolidifyResolution = 40;
            Assert.False(Applied(before));
            r.CompletionTestHook = (step, m) => {
                if (step != "resolved" || what == "")
                    return;
                if (what == "all")
                    Shrink(m, m.VertexIndices().ToList(), factor);
                else
                    ShrinkSolids(m, factor, corners => corners.All(v => m.GetVertex(v).x > 2.2));
            };
            bool ok = Applied(r);
            Assert.True(taken == ok, r.ResultReason);
            Assert.Equal(taken, r.SolidifyResolved);
        }

        [Fact]
        public void APartThatLostItsShape_IsNotPutBack()
        {
            DMesh3 part = Join(Ball(20, 0.03, 5), Ball(20.0300001, 0.03, 5), Ball(20.015, 0.0300001, 5)), input = Join(Ball(0, 1), part);
            int asked = 0;
            MeshRobustRepair r = Losing(input);
            r.CompletionTestHook = (step, m) => { if (step == "part") { ++asked; Shrink(m, m.VertexIndices().ToList(), 0.9); } };
            Assert.False(r.Apply());
            Assert.True(asked > 0);
            Assert.Equal(0, r.LostPartsPutBack);
        }

        [Fact]
        public void AWholeThatIsNotClean_IsNotTaken()
        {
            MeshRobustRepair r = Losing(Join(Ball(0, 1), Box(3, 0.2))), before = Losing(Join(Ball(0, 1), Box(3, 0.2)), false);
            r.CompletionTestHook = (step, m) => m.RemoveTriangle(0);
            Assert.False(r.Apply());
            Assert.False(before.Apply());
            Assert.Equal(before.ResultReason, r.ResultReason);
            Same(before.Mesh, r.Mesh);
        }

        // the last question is asked after the solid is back and the sheet is refused: a cancel leaves the mesh of the refusal
        [Fact]
        public void ACancelBesideASheet_LeavesTheRefusedMesh()
        {
            DMesh3 input = Join(Ball(0, 1), Above(0.07), Box(4, 0.2));
            MeshRobustRepair off = Losing(input, false), all = Losing(input);
            int calls = 0, count = 0;
            all.CancelF = () => { ++calls; return false; };
            Assert.False(all.Apply());
            Assert.False(off.Apply());
            Assert.Equal(1, all.LostPartsPutBack);
            MeshRobustRepair r = Losing(input);
            r.CancelF = () => ++count >= calls;
            Assert.False(r.Apply());
            Assert.Equal(0, r.LostPartsPutBack);
            Same(off.Mesh, r.Mesh);
        }

        // two boxes with a common edge as loose triangles, and a small one that the grid does not see: both readings are refused for it. Completed, the first one lacks a box where the file is
        // inside out (its volume is 1), so the second one is the result. (The step for lost bodies has the small box back before the completion is asked, and the one for flat parts puts the lacking box back in
        // the first reading, so they are off here: TheStepForFlatParts_GivesTheSameSolid)
        static MeshRobustRepair TwoReadings(bool insideOut, bool completion = true, bool bodies = false, bool flatParts = false)
        {
            DMesh3 a = Box(Vector3d.Zero, 0.5 * Vector3d.One), b = Box(new Vector3d(1, 1, 0), 0.5 * Vector3d.One), input = Soup(Join(a, b, Box(6, 0.05)));
            if (insideOut)
                input.ReverseOrientation();
            return new MeshRobustRepair(input) { ExactResolve = false, AlphaWrapFallback = false, SolidifyResolution = 32, NoCompletion = completion == false, NoBodiesPutBack = bodies == false, NoFlatPartsReplaced = flatParts == false };
        }

        // (#4386) the box that the first reading lacks comes back by itself: the same solid as by the second reading
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void TheStepForFlatParts_GivesTheSameSolid(bool insideOut)
        {
            MeshRobustRepair without = TwoReadings(insideOut), r = TwoReadings(insideOut, flatParts: true);
            DMesh3 given = new DMesh3(r.Mesh);
            Assert.True(without.Apply(), without.ResultReason);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(without.ResultLosses, r.ResultLosses);
            Assert.InRange(Invariance.Volume(r.Mesh), 1.97, 2.01);
            var tree = new DMeshAABBTree3(r.Mesh, true);
            var rnd = new Random(1);
            for (int i = 0; i < 300; ++i) {
                Vector3d p = 0.45 * new Vector3d(2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1, 2 * rnd.NextDouble() - 1);
                Assert.True(tree.WindingNumber(p) > 0.5);
                Assert.True(tree.WindingNumber(p + new Vector3d(1, 1, 0)) > 0.5);
                Assert.True(tree.WindingNumber(p + new Vector3d(1, 0, 0)) < 0.5);
            }
            // (the small box, which the grid does not see)
            AxisAlignedBox3d bounds = r.Mesh.CachedBounds;
            Assert.True((bounds.Max - given.CachedBounds.Max).Length < 1e-3 && (bounds.Min - given.CachedBounds.Min).Length < 0.1, bounds + " " + given.CachedBounds);
        }

        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void OfTwoReadings_TheBetterOneIsCompleted(bool insideOut)
        {
            MeshRobustRepair before = TwoReadings(insideOut, false), r = TwoReadings(insideOut);
            Assert.False(before.Apply());
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.UsedFullReading);
            Assert.False(r.FullReading);
            Assert.Equal(1, r.LostPartsPutBack);
            Assert.InRange(Invariance.Volume(r.Mesh), 1.97, 2.01);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(before.ResolvesAsked, r.ResolvesAsked);
            // nothing of the second reading stays with the instance: again, the same outcome
            Assert.Null(typeof(MeshRobustRepair).GetField("resolves", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic).GetValue(r));
            DMesh3 first = r.Mesh;
            r.Mesh = TwoReadings(insideOut).Mesh;
            Assert.True(r.Apply());
            Same(first, r.Mesh);
            Assert.True(r.UsedFullReading);
        }

        // the step for lost bodies (#3513) comes before the completion: what it has back needs none, and the result is the same one
        [Theory]
        [InlineData(true)] [InlineData(false)]
        public void TheStepForLostBodies_GivesTheSameResult(bool insideOut)
        {
            MeshRobustRepair completed = TwoReadings(insideOut), back = TwoReadings(insideOut, bodies: true), alone = TwoReadings(insideOut, false, true);
            foreach (MeshRobustRepair r in new[] { completed, back, alone }) {
                Assert.True(r.Apply(), r.ResultReason);
                Assert.True(r.UsedFullReading);
                Assert.Equal(r == completed ? (0, 1) : (1, 0), (r.BodiesPutBack, r.LostPartsPutBack));
                Assert.InRange(Invariance.Volume(r.Mesh), 1.97, 2.01);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            }
            Assert.Equal(Invariance.Volume(completed.Mesh), Invariance.Volume(back.Mesh), 9);
        }

        [Fact]
        public void ACompletedReadingThatLacksABox_IsNotTaken()
        {
            MeshRobustRepair before = TwoReadings(true, false), r = TwoReadings(true);
            var volumes = new List<double>();
            r.CompletionTestHook = (step, m) => {
                if (step != "whole")
                    return;
                volumes.Add(Invariance.Volume(m));
                if (volumes.Count == 2)
                    m.RemoveTriangle(0);
            };
            Assert.False(before.Apply());
            Assert.False(r.Apply());
            Assert.Equal(2, volumes.Count);
            Assert.InRange(volumes[1] / volumes[0], 1.97, 2.01);      // (in the working frame)
            Assert.Equal(before.ResultReason, r.ResultReason);
            Same(before.Mesh, r.Mesh);
        }

        // the first reading of this file is good enough here, so the second one is only taken if it is better: here it is not
        [Fact]
        public void OfTwoReadings_AWorseSecondOne_IsNotTaken()
        {
            MeshRobustRepair r = TwoReadings(false);
            int count = 0;
            r.CompletionTestHook = (step, m) => {
                if (step == "whole")
                    ShrinkSolids(m, ++count == 1 ? 0.994 : 0.988);
            };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(2, count);
            Assert.False(r.UsedFullReading);
        }

        // the check of parts that lie far apart is asked again for the completed result
        [Fact]
        public void AFarPartThatTheCompletedResultLacks_Refuses()
        {
            // (the check is asked of an input with a triangle that is degenerate for the whole)
            DMesh3 ball = Ball(0, 1);
            Assert.Equal(MeshResult.Ok, ball.PokeTriangle(0, new Vector3d(0.5, 0.5, 1e-13), out _));
            DMesh3 input = Join(ball, Box(3, 0.02));
            MeshRobustRepair r = Losing(input), before = Losing(input, false), completed = Losing(input);
            foreach (MeshRobustRepair m in new[] { r, before, completed }) {
                m.ExactResolve = m.AlphaWrapFallback = false;
                m.NoClusterRepair = m.NoBodiesPutBack = true;
                m.SolidifyResolution = 16;
            }
            bool whole = false;
            r.CompletionTestHook = (step, m) => whole |= step == "whole";
            r.ForceLostPartForTests = _ => whole;
            Assert.True(completed.Apply(), completed.ResultReason);
            Assert.Equal(1, completed.LostPartsPutBack);
            Assert.False(before.Apply());
            Assert.False(r.Apply());
            Assert.True(whole);
            Assert.Equal(0, r.LostPartsPutBack);
            Same(before.Mesh, r.Mesh);
        }

        // an open box and the wall of the hollow space in it are both lost. The box is a solid again, the wall is none, whichever way it runs: the space stays lost, and that is refused
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void TheWallOfAHollowSpace_IsNoLostSolid(bool insideOut)
        {
            DMesh3 wall = Reversed(Ball(0, 0.15)), body = MeshRobustRepairNamedLostPartsTests.Unjoined(MeshRobustRepairNamedLostPartsTests.OpenBox(new Vector3d(3, 0, 0), 0));
            MeshTransforms.Translate(wall, new Vector3d(3.5, 0.5, 0.5));
            DMesh3 input = Join(Ball(0, 1), insideOut ? Reversed(Join(body, wall)) : Join(body, wall));
            MeshRobustRepair before = Losing(input, false), r = Losing(input);
            r.MinVolumeIoU = before.MinVolumeIoU = 0.5;
            Assert.False(before.Apply());
            Assert.Contains(before.LostParts, p => p.Hollow);
            DMesh3 whole = null;
            r.CompletionTestHook = (step, m) => whole = step == "whole" ? new DMesh3(m) : whole;
            Assert.False(r.Apply());
            var solids = new MeshConnectedComponents(whole);
            solids.FindConnectedT();
            Assert.Equal(2, solids.Count);
            Assert.Equal(0, r.LostPartsPutBack);
            Same(before.Mesh, r.Mesh);
        }
    }
}
