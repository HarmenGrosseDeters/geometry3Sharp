using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// MeshRobustRepair.RefineLostPlaces (#4098): a piece about as thick as a cell passes between the nodes of the grid step; the cells around it are refined, and what is still lost or filled gets a mark
    /// </summary>
    public class MeshRobustRepairGridPlacesTests
    {
        const MeshRobustRepair.Losses None = MeshRobustRepair.Losses.None, Outer = MeshRobustRepair.Losses.OuterSurface, Narrow = MeshRobustRepair.Losses.NarrowSpace;
        // (the scenes are about 1.7 wide: cells of about 0.05)
        const int Resolution = 32;

        static DMesh3 Box(Vector3d center, Vector3d extents, double turn = 0, Vector3d? axis = null)
        {
            var q = new Quaterniond((axis ?? new Vector3d(1, 2, 3)).Normalized, turn);
            return new TrivialBox3Generator() { Box = new Box3d(center, q * Vector3d.AxisX, q * Vector3d.AxisY, q * Vector3d.AxisZ, extents) }.Generate().MakeDMesh();
        }

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        // two boxes that cross (so the input is not clean), about 1.232 of solid
        static DMesh3 Body() { return Join(Box(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)), Box(new Vector3d(0.4, 0.1, 0.2), new Vector3d(0.4, 0.4, 0.4), 0.3)); }
        // a bar that sticks out of it in no direction of the grid
        static DMesh3 WithBar(double thick) { return Join(Body(), Box(new Vector3d(-0.5, 0.45, 0.5), new Vector3d(0.6, thick / 2, thick / 2), 1.1, new Vector3d(0.2, 1, 0.4))); }
        // two of them with a slit between them, which a third box crosses
        static DMesh3 WithSlit(double wide)
        {
            return Join(Box(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)), Box(new Vector3d(0.1, 0.2, 1 + wide), new Vector3d(0.35, 0.3, 0.5)), Box(new Vector3d(-0.4, 0, 0.7), new Vector3d(0.05, 0.4, 0.6), 0.1));
        }

        static MeshRobustRepair Repair(DMesh3 given, bool refine = true)
        {
            return new MeshRobustRepair(new DMesh3(given)) { ExactResolve = false, AlphaWrapFallback = false, SolidifyResolution = Resolution, RefineLostPlaces = refine };
        }

        static MeshRobustRepair Run(DMesh3 given, bool refine = true)
        {
            MeshRobustRepair r = Repair(given, refine);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, r.ResultPath);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            return r;
        }

        // the largest distance of the free end of the bar from the mesh (the other end lies in the body)
        static double FromEnds(DMesh3 given, DMesh3 result, int corners = 8)
        {
            DMeshAABBTree3 tree = new DMeshAABBTree3(result, true), ofGiven = new DMeshAABBTree3(given, true);
            return given.VertexIndices().Skip(given.VertexCount - corners).Where(v => ofGiven.WindingNumber(given.GetVertex(v)) < 0.5).Max(v => MeshQueries.NearestPointDistance(result, tree, given.GetVertex(v)));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AThinBarThatTheGridLoses_IsKept(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            DMesh3 given = Invariance.Transformed(WithBar(0.03), f);
            MeshRobustRepair without = Run(given, false), r = Run(given);
            // (the known case: without the step the whole bar is gone; in turned frames the grid meets a part of it)
            if (frame.StartsWith("rotated") == false)
                Assert.True(FromEnds(given, without.Mesh) > 0.2 * f.Scale);
            Assert.True(double.IsNaN(without.GridLostLength) && double.IsNaN(without.GridFilledLength));
            Assert.InRange(FromEnds(given, r.Mesh), 0, 0.02 * f.Scale);
            Assert.True(r.GridPlacesBefore > 30, r.GridPlacesBefore.ToString());
            Assert.Equal(0, r.GridPlacesAfter);
            Assert.Equal("", r.GridSecondReason);
            // (spots of less than a cell get no mark)
            Assert.InRange(r.GridLostLength, 0, 1.0 / Resolution);
            Assert.InRange(r.GridFilledLength, 0, 1.0 / Resolution);
            Assert.Equal(None, r.ResultLosses);
            if (f == Similarity.Pow2Small || f == Similarity.Pow2Large)
                Assert.Equal("", Invariance.Difference(Run(WithBar(0.03)).Mesh, Invariance.MappedBack(r.Mesh, f)));
        }

        [Fact]
        public void ASlitThatTheGridFills_IsOpen()
        {
            DMesh3 given = WithSlit(0.03);
            // (a point in the middle of the slit, near its rim)
            var inSlit = new Vector3d(0.42, 0.45, 0.515);
            Func<DMesh3, double> at = m => new DMeshAABBTree3(m, true).WindingNumber(inSlit);
            Assert.Equal(0.0, at(given), 6);
            MeshRobustRepair r = Run(given);
            Assert.True(r.GridPlacesBefore > 30 && r.GridPlacesAfter == 0, r.GridPlacesBefore + " " + r.GridPlacesAfter);
            Assert.Equal(0.0, at(r.Mesh), 6);
            Assert.Equal(None, r.ResultLosses);
        }

        // thinner than the finest cells: the first result stands, and the mark names what is gone, also where nothing else looks
        [Fact]
        public void ABarThatIsTooThin_IsMarked()
        {
            DMesh3 given = WithBar(0.004);
            MeshRobustRepair r = Run(given);
            Assert.Equal("loses too much too", r.GridSecondReason);
            Assert.True((r.ResultLosses & Outer) != 0);
            double diagonal = given.CachedBounds.DiagonalLength;
            Assert.InRange(r.GridLostLength * diagonal, 0.35, 0.6);
            Assert.Equal(0.0, r.GridFilledLength);
            Assert.InRange(r.GridLostDepth, 0.1, 0.3);
            Assert.Equal("", Invariance.Difference(Run(given, false).Mesh, r.Mesh));
            // (no mark, no search for it)
            MeshRobustRepair unmarked = Repair(given);
            unmarked.MarkLostSurface = false;
            Assert.True(unmarked.Apply());
            Assert.Equal(None, unmarked.ResultLosses & Outer);
            Assert.True(double.IsNaN(unmarked.GridLostLength));
        }

        // refused with the second grid: the repair asks with the first one too, so that nothing is refused for the second one alone
        [Fact]
        public void ARefusalWithTheSecondGrid_AsksTheFirstOne()
        {
            // (a hollow space much smaller than a cell, whose wall is not put back: refused with both)
            DMesh3 hollow = Box(new Vector3d(-0.2, -0.2, -0.2), new Vector3d(0.01, 0.01, 0.01));
            hollow.ReverseOrientation();
            DMesh3 given = Join(hollow, WithBar(0.03));
            MeshRobustRepair r = Repair(given), without = Repair(given, false);
            r.NoHollowsPutBack = without.NoHollowsPutBack = true;
            Assert.False(r.Apply());
            Assert.False(without.Apply());
            Assert.Equal(MeshRobustRepair.HollowFilled, without.ResultReason);
            Assert.Equal(without.ResultReason, r.ResultReason);
            Assert.Equal(r.ResultReason, r.GridSecondReason);
            // (the numbers are those of the first grid)
            Assert.True(r.GridPlacesBefore > 30, r.GridPlacesBefore.ToString());
            Assert.Equal(-1, r.GridPlacesAfter);
            Assert.Equal("", Invariance.Difference(without.Mesh, r.Mesh));
        }

        // a large open sheet that no solid can keep: refused, whatever the second grid would do
        [Theory]
        [InlineData(1.0, true)]
        [InlineData(0.2, false)]
        public void RefusedForALargeLoss_NoSecondGrid(double size, bool refused)
        {
            DMesh3 sheet = Box(Vector3d.Zero, new Vector3d(size, size, size));
            MeshEditor.RemoveTriangles(sheet, sheet.TriangleIndices().Where(t => sheet.GetTriNormal(t).z < 0.5).ToList());
            MeshTransforms.Translate(sheet, 0, 0, -1 - size);
            MeshRobustRepair r = Repair(Join(sheet, WithBar(0.03)));
            Assert.Equal(refused == false, r.Apply());
            // (asked before the slow search, and not a second time at the end)
            Assert.Equal(refused ? 1 : 0, r.GoneSharesReused);
            Assert.Equal(refused, double.IsNaN(r.LostSolidLength));
            Assert.Equal(refused ? MeshRobustRepair.SurfaceLost : "", r.ResultReason);
            if (refused)
                Assert.Equal(0, r.GridPlacesBefore);
            else
                Assert.True(r.GridPlacesBefore > 30, r.GridPlacesBefore.ToString());
            Assert.Equal(refused ? "refused anyway" : "", r.GridSecondReason);
            Assert.Equal(refused ? -1 : 0, r.GridPlacesAfter);
        }

        // the last question is about the second grid's result: the share of the first one is no answer
        [Fact]
        public void TheShareOfTheFirstGrid_IsNotThatOfTheSecond()
        {
            DMesh3 sheet = Box(Vector3d.Zero, new Vector3d(0.4, 0.4, 0.4));
            MeshEditor.RemoveTriangles(sheet, sheet.TriangleIndices().Where(t => sheet.GetTriNormal(t).z < 0.5).ToList());
            MeshTransforms.Translate(sheet, 0, 0, -1.4);
            DMesh3 given = Join(sheet, WithBar(0.03));
            MeshRobustRepair r = Repair(given), asked = Repair(given);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(0, r.GridPlacesAfter);
            Assert.Equal(0, r.GoneSharesReused);
            MeshRobustRepair.DisableApplyCacheOnThisThread = true;
            try {
                Assert.True(asked.Apply());
            } finally {
                MeshRobustRepair.DisableApplyCacheOnThisThread = false;
            }
            Assert.InRange(r.GoneSurfaceShare, 0.05, 0.1);
            Assert.Equal(asked.GoneSurfaceShare, r.GoneSurfaceShare);
        }

        [Fact]
        public void SameTriangles_AsksEveryPosition()
        {
            DMesh3 a = Box(Vector3d.Zero, Vector3d.One), moved = new DMesh3(a), without = new DMesh3(a);
            moved.SetVertex(3, moved.GetVertex(3) * (1 + 1e-15));
            without.RemoveTriangle(5);
            Assert.True(MeshRobustRepair.same_triangles(a, new DMesh3(a)));
            Assert.False(MeshRobustRepair.same_triangles(a, moved));
            Assert.False(MeshRobustRepair.same_triangles(a, without));
        }

        [Fact]
        public void NothingLost_NoSecondGrid()
        {
            MeshRobustRepair r = Run(Body()), without = Run(Body(), false);
            Assert.Equal(0, r.GridPlacesBefore);
            Assert.Equal(-1, r.GridPlacesAfter);
            Assert.Equal(0.0, r.GridLostLength);
            Assert.Equal("", Invariance.Difference(without.Mesh, r.Mesh));
        }

        // each cluster of a scene has a grid of its own
        [Theory]
        [InlineData(0.03, false)]
        [InlineData(0.004, true)]
        public void InClusters(double thick, bool marked)
        {
            DMesh3 far = WithBar(thick);
            MeshTransforms.Translate(far, new Vector3d(400, 3, 7));
            DMesh3 given = Join(Body(), far);
            MeshRobustRepair r = Run(given);
            Assert.Equal(2, r.ClusterCount);
            Assert.Equal(marked, (r.ResultLosses & Outer) != 0);
            Assert.Equal(marked, r.GridLostLength > 0);
            Assert.Equal(marked, FromEnds(given, r.Mesh) > 0.2);
        }

        [Fact]
        public void TheSameInstanceAgain()
        {
            DMesh3 given = WithBar(0.03);
            MeshRobustRepair once = Run(given), r = Repair(WithBar(0.004));
            Assert.True(r.Apply());
            Assert.True(r.GridLostLength > 0);
            r.Mesh = new DMesh3(given);
            Assert.True(r.Apply());
            Assert.Equal("", Invariance.Difference(once.Mesh, r.Mesh));
            Assert.Equal(0.0, r.GridLostLength);
            Assert.Equal(None, r.ResultLosses);
            // (no grid step: nothing measured)
            r.Mesh = Box(Vector3d.Zero, Vector3d.One);
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.GridLostLength) && double.IsNaN(r.GridFilledLength) && r.GridPlacesBefore == 0 && r.GridPlacesAfter == -1);
        }

        // cancelled in the search or in the second grid: false, never the first result as a success
        [Fact]
        public void Cancelled_NoSuccess()
        {
            DMesh3 given = WithBar(0.03);
            int calls = 0;
            MeshRobustRepair r = Repair(given);
            r.MarkLostSurface = false;
            r.CancelF = () => { System.Threading.Interlocked.Increment(ref calls); return false; };
            Assert.True(r.Apply());
            int inAll = calls;
            for (int at = 1; at <= inAll; at += Math.Max(1, inAll / 40)) {
                calls = 0;
                r = Repair(given);
                r.MarkLostSurface = false;
                r.CancelF = () => System.Threading.Interlocked.Increment(ref calls) >= at;
                bool ok = r.Apply();
                // (questions of parallel loops: their number can differ a little)
                Assert.False(ok && calls >= at && r.GridPlacesAfter != 0, at + " of " + inAll);
            }
        }

        static MeshRobustRepairGridPlaces Look(DMesh3 file, DMesh3 result, bool parallel = true)
        {
            var places = new MeshRobustRepairGridPlaces(file, 0.1);
            Assert.True(places.Look(result, () => false, parallel));
            return places;
        }

        static string Marks(MeshRobustRepairGridPlaces places, DMesh3 result)
        {
            var tree = new DMeshAABBTree3(result, true);
            return (places.Largest(result, tree, false, out _, out _) ? "lost " : "") + (places.Largest(result, tree, true, out _, out _) ? "filled" : "");
        }

        static readonly DMesh3 Cube = Box(Vector3d.Zero, Vector3d.One);

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void WhatCounts(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            Func<DMesh3, DMesh3, string> marks = (file, result) => {
                file = Invariance.Transformed(file, f);
                result = Invariance.Transformed(result, f);
                var places = new MeshRobustRepairGridPlaces(file, 0.1 * f.Scale);
                Assert.True(places.Look(result, () => false));
                return Marks(places, result);
            };
            // cells of 0.1; the result is the cube
            Assert.Equal("", marks(Cube, Cube));
            Assert.Equal("lost ", marks(Join(Cube, Box(new Vector3d(1.2, 0, 0), new Vector3d(0.3, 0.02, 0.02))), Cube));
            // (less than a quarter of a cell from the result)
            Assert.Equal("", marks(Join(Cube, Box(new Vector3d(1, 0, 0), new Vector3d(0.02, 0.2, 0.2))), Cube));
            // (inside a solid of the file: no bound of it)
            Assert.Equal("", marks(Join(Cube, Box(Vector3d.Zero, new Vector3d(0.3, 0.3, 0.3))), Cube));
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.3, 0.3, 0.3)), slit = Box(Vector3d.Zero, new Vector3d(0.3, 0.3, 0.02)), crack = Box(Vector3d.Zero, new Vector3d(0.3, 0.3, 0.008));
            foreach (DMesh3 h in new[] { hollow, slit, crack })
                h.ReverseOrientation();
            Assert.Equal("filled", marks(Join(Cube, hollow), Cube));
            Assert.Equal("filled", marks(Join(Cube, slit), Cube));
            Assert.Equal("", marks(Join(Cube, crack), Cube));
            // (two halves that nearly touch, much closer than such a ball is wide: it would lie inside the other one)
            DMesh3 halves = Join(Box(new Vector3d(0, 0, -0.50025), new Vector3d(1, 1, 0.5)), Box(new Vector3d(0, 0, 0.50025), new Vector3d(1, 1, 0.5)));
            Assert.Equal("", marks(halves, Cube));
            // (an open sheet bounds no solid)
            var sheet = new DMesh3(Cube);
            int a = sheet.AppendVertex(new Vector3d(1.5, 0, 0)), b = sheet.AppendVertex(new Vector3d(2, 0, 0)), c = sheet.AppendVertex(new Vector3d(2, 0.5, 0));
            sheet.AppendTriangle(a, b, c);
            Assert.Equal("", marks(sheet, Cube));
        }

        // Look asks every fourth sample first where the surface runs inside the solid: a plate through a small hollow space in the middle of it bounds the solid for a cell and a half only
        [Fact]
        public void AShortPieceBetweenTheSamplesThatAreAskedFirst()
        {
            DMesh3 hollow = Box(Vector3d.Zero, new Vector3d(0.08, 0.08, 0.08));
            hollow.ReverseOrientation();
            MeshRobustRepairGridPlaces places = Look(Join(Cube, hollow, Box(Vector3d.Zero, new Vector3d(0.8, 0.8, 0.03))), Cube);
            // (cells of 0.1, so samples about every 0.025 on both faces of the plate)
            int ofPlate = places.Points.Count(p => Math.Abs(Math.Abs(p.z) - 0.03) < 1e-9 && Math.Abs(p.x) < 0.079 && Math.Abs(p.y) < 0.079);
            Assert.InRange(ofPlate, 44, 52);
            Assert.DoesNotContain(places.Points, p => p.MaxAbs > 0.0801);
        }

        // a mark asks for a cell of depth or length; and the result as it is at the end is asked
        [Fact]
        public void TheLimitsOfTheMark()
        {
            // bars beside the cube, cells of 0.1
            Func<double, double, DMesh3> bar = (length, away) => Join(Cube, Box(new Vector3d(1 + away, 0, 0), new Vector3d(0.004, length / 2, 0.004)));
            Assert.Equal("", Marks(Look(bar(0.09, 0.035), Cube), Cube));
            Assert.Equal("lost ", Marks(Look(bar(0.16, 0.035), Cube), Cube));
            Assert.Equal("lost ", Marks(Look(bar(0.02, 0.11), Cube), Cube));
            Assert.Equal("", Marks(Look(bar(0.02, 0.09), Cube), Cube));
            MeshRobustRepairGridPlaces places = Look(bar(0.16, 0.035), Cube);
            places.Release();
            Assert.Equal("", Marks(places, bar(0.16, 0.035)));
            // two short ones far from each other are no long one
            Assert.Equal("", Marks(Look(Join(Cube, Box(new Vector3d(1.035, -0.5, 0), new Vector3d(0.004, 0.03, 0.004)), Box(new Vector3d(1.035, 0.5, 0), new Vector3d(0.004, 0.03, 0.004))), Cube), Cube));
        }

        // the second grid is for what would need a mark, and not for a small body or hollow space that later steps put back as the file has it
        [Fact]
        public void WhatTheSecondGridIsFor()
        {
            DMesh3 bar = Box(new Vector3d(1.2, 0, 0), new Vector3d(0.3, 0.02, 0.02)), body = Box(new Vector3d(2, 0, 0), new Vector3d(0.3, 0.02, 0.02)), hollow = Box(new Vector3d(0.1, 0.2, 0), new Vector3d(0.2, 0.2, 0.2)),
                pimple = Box(new Vector3d(1, 0, 0.5), new Vector3d(0.06, 0.02, 0.02));
            hollow.ReverseOrientation();
            MeshRobustRepairGridPlaces of(params DMesh3[] parts) => Look(Join(new[] { Cube }.Concat(parts).ToArray()), Cube);
            MeshRobustRepairGridPlaces places = of(bar);
            Assert.Equal(places.Points.Count, places.Sought.Count);
            Assert.Empty(places.Points.Except(places.Sought));
            foreach (DMesh3 whole in new[] { body, hollow, pimple }) {
                places = of(whole);
                Assert.NotEmpty(places.Points);
                Assert.Empty(places.Sought);
                Assert.Equal(of(bar).Sought.Count, of(bar, whole).Sought.Count);
            }
            // (what is not closed is no body that could be put back)
            var open = new DMesh3(body);
            open.RemoveTriangle(3);
            Assert.NotEmpty(of(open).Sought);
            // (gone with the first result, it does not count against the second)
            DMesh3 file = Join(Cube, bar, body), kept = new DMesh3(Cube);
            places = Look(file, kept);
            var second = new MeshRobustRepairGridPlaces(places);
            Assert.True(second.Look(Join(Cube, bar), () => false));
            Assert.NotEmpty(second.Points);
            Assert.Empty(second.Sought);
        }

        [Fact]
        public void ParallelEqualsSerial_AndTheShare()
        {
            DMesh3 file = Join(Cube, Box(new Vector3d(1.5, 0.1, 0.2), new Vector3d(0.3, 0.05, 0.05), 0.4)), hollow = Box(new Vector3d(0.1, 0, 0), new Vector3d(0.3, 0.3, 0.3), 0.7);
            hollow.ReverseOrientation();
            file = Join(file, hollow);
            for (int k = 0; k < 4; ++k)
                file = k < 3 ? Refined(file) : file;
            MeshRobustRepairGridPlaces serial = Look(file, Cube, false);
            Assert.True(serial.Points.Count > 200);
            for (int k = 0; k < 3; ++k) {
                MeshRobustRepairGridPlaces p = Look(file, Cube);
                Assert.Equal(serial.Points, p.Points);
                Assert.Equal(serial.Share, p.Share);
            }
            double lost = MeshMeasurements.AreaT(file, file.TriangleIndices()) - 24;
            // (not the strips along the inner edges of the hollow, where no ball fits)
            Assert.InRange(serial.Share, 0.9 * lost / (lost + 24), lost / (lost + 24));
            // the same file asked for a second result: as a new search
            var again = new MeshRobustRepairGridPlaces(serial);
            Assert.True(again.Look(file, () => false));
            Assert.Empty(again.Points);
            var third = new MeshRobustRepairGridPlaces(serial);
            Assert.True(third.Look(Box(new Vector3d(3, 0, 0), Vector3d.One), () => false));
            Assert.Equal(Look(file, Box(new Vector3d(3, 0, 0), Vector3d.One)).Points, third.Points);
        }

        static DMesh3 Refined(DMesh3 m)
        {
            var r = new DMesh3();
            var at = new Dictionary<Vector3d, int>();
            Func<Vector3d, int> v = p => at.TryGetValue(p, out int i) ? i : at[p] = r.AppendVertex(p);
            foreach (int t in m.TriangleIndices()) {
                Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2), ab = (a + b) / 2, bc = (b + c) / 2, ca = (c + a) / 2;
                foreach (Vector3d[] n in new[] { new[] { a, ab, ca }, new[] { ab, b, bc }, new[] { ca, bc, c }, new[] { ab, bc, ca } })
                    Assert.True(r.AppendTriangle(v(n[0]), v(n[1]), v(n[2])) >= 0);
            }
            return r;
        }

        [Fact]
        public void NewSurfaceFarFromBoth_IsSeen()
        {
            var places = new MeshRobustRepairGridPlaces(Cube, 0.1);
            DMesh3 lid = Join(Cube, Box(new Vector3d(1.5, 0, 0), new Vector3d(0.1, 0.1, 0.1)));
            Assert.False(places.AddsSurface(Cube, Cube));
            Assert.True(places.AddsSurface(Cube, lid));
            Assert.False(places.AddsSurface(lid, lid));     // (the first result had it)
            Assert.False(places.AddsSurface(Cube, Join(Cube, Box(new Vector3d(1.05, 0, 0), new Vector3d(0.03, 0.03, 0.03)))));
        }

        // places on the bar only (local cells); places everywhere: the local refinement gives up above half of the surface, and the whole grid is refined
        [Theory]
        [InlineData("none")]
        [InlineData("bar")]
        [InlineData("all")]
        public void TheGridAroundThePlaces(string places)
        {
            DMesh3 body = WithBar(0.03);
            var points = new List<Vector3d>();
            if (places != "none")
                foreach (int t in body.TriangleIndices().Skip(places == "bar" ? body.TriangleCount - 12 : 0))
                    for (double u = 0; u <= 1; u += 0.05)
                        for (double v = 0; v <= 1 - u; v += 0.05)
                            points.Add(body.GetTriBaryPoint(t, u, v, 1 - u - v));
            var s = new MeshWindingNumberSolidify(new DMesh3(body)) { GridResolution = Resolution, Adaptive = true, RefineAround = points };
            Assert.True(s.Compute());
            // (RefineFactor is 1 where the whole grid was refined)
            Assert.Equal(body.CachedBounds.DiagonalLength / Resolution / (places == "none" ? 1 : 4), s.UsedCellSize, 9);
            Assert.Equal(places == "bar" ? 4 : 1, s.RefineFactor);
            Assert.Equal(places == "none", FromEnds(body, s.Result) > 0.2);
        }
    }
}
