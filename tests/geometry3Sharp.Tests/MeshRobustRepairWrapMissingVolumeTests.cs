using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// RefuseWrapMissingVolume and the mark Losses.EnclosedSpace (#3494): an alpha wrap that passed openings wider than alpha covers both sides of the surface, and the solid is gone. A closed body beside it hides
    /// that from the thin-shell check. Small scenes with a coarse alpha; the solidify is made to fail, so that the wrap runs.
    /// </summary>
    public class MeshRobustRepairWrapMissingVolumeTests
    {
        const double Alpha = 40;

        /// <summary> a box of side 1 with hole x hole of its 10 x 10 cells removed in the middle of the top, and a closed box of side 0.6 beside it </summary>
        internal static DMesh3 Scene(int hole)
        {
            DMesh3 m = OpenBox(hole);
            MeshEditor.Append(m, Box(new Vector3d(1, 0, 0), 0.3, 4));
            return m;
        }

        /// <summary> the surface of a box of side 1 as n x n loose square plates per side with gaps of 15 % of a cell, and a closed box of side 0.6 beside it </summary>
        internal static DMesh3 Plates(int n)
        {
            var m = new DMesh3();
            for (int axis = 0; axis < 3; ++axis)
                for (int side = -1; side <= 1; side += 2)
                    for (int i = 0; i < n; ++i)
                        for (int j = 0; j < n; ++j) {
                            Vector3d normal = Vector3d.Zero, u = Vector3d.Zero;
                            normal[axis] = side;
                            u[(axis + 1) % 3] = 1;
                            Vector3d v = normal.Cross(u), c = 0.5 * normal + ((i + 0.5) / n - 0.5) * u + ((j + 0.5) / n - 0.5) * v;
                            double h = 0.425 / n;
                            int p = m.AppendVertex(c - h * u - h * v), q = m.AppendVertex(c + h * u - h * v), r = m.AppendVertex(c + h * u + h * v), s = m.AppendVertex(c - h * u + h * v);
                            m.AppendTriangle(p, q, r);
                            m.AppendTriangle(p, r, s);
                        }
            MeshEditor.Append(m, Box(new Vector3d(1, 0, 0), 0.3, 4));
            return m;
        }
        internal static DMesh3 Box(Vector3d c, double half, int cells)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(c, half * Vector3d.One), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        internal static MeshRobustRepair Repair(DMesh3 m, bool refuse, double relativeAlpha)
        {
            return new MeshRobustRepair(new DMesh3(m)) { RepairF = x => new DMesh3(x), ExactResolve = false, SolidifyResolution = 1, NoClusterRepair = true,
                WrapRelativeAlpha = relativeAlpha, WrapRelativeOffset = 10 * relativeAlpha, RefuseWrapMissingVolume = refuse,
                WrapInput = refuse ? MeshRobustRepair.InputWraps.None : MeshRobustRepair.InputWraps.GridFilledSpaces };      // (a refusal stays one)
        }

        static double[] Coordinates(DMesh3 m)
        {
            return m.TriangleIndices().SelectMany(t => { Index3i v = m.GetTriangle(t); return new[] { v.a, v.b, v.c }; })
                .SelectMany(v => { Vector3d p = m.GetVertex(v); return new[] { p.x, p.y, p.z }; }).ToArray();
        }

        static double Winding(DMesh3 m, Vector3d p) { return new DMeshAABBTree3(m, true).WindingNumber(p); }

        [Fact]
        public void ASkinBesideASolid_IsRefused_AndMarkedWithoutTheOption()
        {
            DMesh3 m = Scene(2);
            MeshRobustRepair off = Repair(m, false, Alpha);
            Assert.True(off.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, off.ResultPath);
            Assert.Equal("", off.ResultReason);
            Assert.Equal(MeshRobustRepair.Losses.EnclosedSpace, off.ResultLosses & MeshRobustRepair.Losses.EnclosedSpace);
            Assert.InRange(off.WrapMissingVolumeShare, 0.75, 0.9);
            Assert.InRange(Winding(off.Mesh, new Vector3d(0.2, 0.1, -0.1)), -0.01, 0.01);       // (the solid of the open box is gone)

            MeshRobustRepair on = Repair(m, true, Alpha);
            for (int run = 0; run < 2; ++run) {     // (and once more on the same instance)
                on.Mesh = new DMesh3(m);
                Assert.False(on.Apply());
                Assert.Equal(MeshRobustRepair.WrapMissingVolume, on.ResultReason);
                Assert.Equal(1, on.WrapAlphaEscalation);
                Assert.InRange(on.WrapMissingVolumeShare, 0.75, 0.9);       // (1 of 1.216)
                Assert.True(on.Mesh.TriangleCount > 0);
            }
            // an instance that refused one wrap and gets another input: nothing is left of the first
            on.Mesh = Scene(1);
            Assert.True(on.Apply());
            Assert.Equal("", on.ResultReason);
            Assert.Equal(0, on.WrapMissingVolumeShare);
        }

        [Fact]
        public void AWrapThatKeepsTheSolid_IsTheSameBitForBit()
        {
            DMesh3 m = Scene(1);
            MeshRobustRepair off = Repair(m, false, Alpha), on = Repair(m, true, Alpha);
            Assert.True(off.Apply());
            Assert.True(on.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, on.ResultPath);
            Assert.Equal(0, on.WrapMissingVolumeShare);
            Assert.Equal(0, off.WrapMissingVolumeShare);
            Assert.Equal(MeshRobustRepair.Losses.None, (on.ResultLosses | off.ResultLosses) & MeshRobustRepair.Losses.EnclosedSpace);
            Assert.Equal(Coordinates(off.Mesh), Coordinates(on.Mesh));
        }

        /// <summary> the mark changes neither the mesh nor the success; it goes with MarkLostSurface; an instance used again starts without it; and it is the same in every frame </summary>
        [Fact]
        public void TheMarkForEnclosedSpace_OnlyDescribesTheResult()
        {
            DMesh3 m = Scene(2);
            MeshRobustRepair marked = Repair(m, false, 32), unmarked = Repair(m, false, 32);
            unmarked.MarkLostSurface = false;
            Assert.True(unmarked.Apply());
            Assert.Equal(MeshRobustRepair.Losses.None, unmarked.ResultLosses);
            Assert.True(double.IsNaN(unmarked.WrapMissingVolumeShare));
            double share = double.NaN;
            for (int run = 0; run < 2; ++run) {
                marked.Mesh = new DMesh3(m);
                Assert.True(marked.Apply());
                Assert.True(marked.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
                Assert.Equal(Coordinates(unmarked.Mesh), Coordinates(marked.Mesh));
                if (run == 1)
                    Assert.Equal(share, marked.WrapMissingVolumeShare);
                share = marked.WrapMissingVolumeShare;
            }
            marked.Mesh = Box(Vector3d.Zero, 0.5, 2);
            Assert.True(marked.Apply());
            Assert.Equal(MeshRobustRepair.Losses.None, marked.ResultLosses);
            Assert.True(double.IsNaN(marked.WrapMissingVolumeShare));
        }

        [Theory]        // (split for the time: a wrap per frame)
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void TheMarkForEnclosedSpace_DoesNotDependOnTheFrame(int part)
        {
            DMesh3 m = Scene(2);
            MeshRobustRepair first = Repair(m, false, 32);
            Assert.True(first.Apply());
            foreach (Similarity s in Similarity.All().Where((_, i) => i % 4 == part)) {
                MeshRobustRepair r = Repair(Invariance.Transformed(m, s), false, 32);
                Assert.True(r.Apply());
                Assert.True(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
                if (s.IsExact)
                    Assert.Equal(first.WrapMissingVolumeShare, r.WrapMissingVolumeShare);
                else
                    Assert.InRange(r.WrapMissingVolumeShare, 0.7, 0.9);
            }
        }

        /// <summary> cancelled during the marks, the result is complete: a success without the mark </summary>
        [Fact]
        public void CancelledAtTheLastCall_IsASuccessWithoutTheMark()
        {
            MeshRobustRepair r = Repair(Scene(2), false, Alpha);
            bool measured = false;
            r.CancelF = () => measured |= r.PhaseMilliseconds.ContainsKey("thickened_surface");
            Assert.True(r.Apply());
            Assert.True(measured);
            Assert.True(double.IsNaN(r.WrapMissingVolumeShare));
            Assert.False(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
        }

        /// <summary> the gaps between the plates are wider than alpha, but not wider than twice alpha: the second wrap keeps the solid </summary>
        [Fact]
        public void ACoarserWrapThatKeepsTheSolid_IsTaken()
        {
            DMesh3 m = Plates(2);
            MeshRobustRepair off = Repair(m, false, 60);
            Assert.True(off.Apply());
            Assert.InRange(Winding(off.Mesh, new Vector3d(0.2, 0.1, -0.1)), -0.01, 0.01);
            MeshRobustRepair on = Repair(m, true, 60);
            Assert.True(on.Apply());
            Assert.Equal(2, on.WrapAlphaEscalation);
            Assert.Equal(0, on.WrapMissingVolumeShare);
            Assert.Equal("", on.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh, true));
            Assert.InRange(Winding(on.Mesh, new Vector3d(0.2, 0.1, -0.1)), 0.99, 1.01);
            Assert.InRange(Winding(on.Mesh, new Vector3d(1, 0.1, -0.1)), 0.99, 1.01);
        }

        /// <summary> what the wrap holds is read from the crossings of the lines with its surface: the same share, bit for bit, as with its winding number at every place, also where the wrap is
        /// inside out, stored twice, open or has touching parts, and the crossings do not tell </summary>
        [Fact]
        public void TheShareFromCrossings_IsTheShareFromWindingNumbers()
        {
            DMesh3 two = Box(Vector3d.Zero, 0.5, 4), body = Box(Vector3d.Zero, 0.4, 3), beside = Box(new Vector3d(1, 0, 0), 0.3, 4);
            MeshEditor.Append(two, beside);
            DMesh3 insideOut = new DMesh3(body), twice = new DMesh3(body), touching = new DMesh3(body), open = new DMesh3(body), hollow = new DMesh3(body), inner = Box(Vector3d.Zero, 0.2, 3);
            insideOut.ReverseOrientation();
            MeshEditor.Append(twice, body);
            MeshEditor.Append(touching, Box(new Vector3d(0.6, 0, 0), 0.2, 2));
            open.RemoveTriangle(0);
            inner.ReverseOrientation();
            MeshEditor.Append(hollow, inner);
            foreach (DMesh3 wrap in new[] { two, body, beside, insideOut, twice, touching, open, hollow }) {
                double share = MeshRobustRepairWrapVolume.MissingShare(two, two, wrap, grid: 16);
                Assert.Equal(MeshRobustRepairWrapVolume.MissingShare(two, two, wrap, grid: 16, crossings: false), share);
                Assert.True(ReferenceEquals(wrap, two) ? share == 0 : share > 0.1);
            }
            Assert.Equal(1, MeshRobustRepairWrapVolume.MissingShare(two, two, insideOut, grid: 16));
        }

        static double SameShare(DMesh3 given, DMesh3 wrap, int grid)
        {
            double share = MeshRobustRepairWrapVolume.MissingShare(given, given, wrap, grid: grid);
            Assert.Equal(MeshRobustRepairWrapVolume.MissingShare(given, given, wrap, grid: grid, crossings: false), share);
            Assert.Equal(share, MeshRobustRepairWrapVolume.MissingShare(given, given, wrap, false, grid));
            return share;
        }

        /// <summary> the wrap ends in the middle of the places on the lines, exactly: a side taken wrongly changes a whole layer of places, and here the refusal </summary>
        [Fact]
        public void AWrapThatEndsInTheMiddleOfPlaces_IsReadByTheWindingNumber()
        {
            DMesh3 given = Box(0.5 * Vector3d.One, 0.5, 1);
            for (int axis = 0; axis < 3; ++axis)
                foreach (double from in new[] { 1 / 16.0, 3 / 16.0 }) {
                    DMesh3 wrap = Box(0.5 * Vector3d.One, 0.5, 1);
                    foreach (int v in wrap.VertexIndices()) {
                        Vector3d p = wrap.GetVertex(v);
                        p[axis] = p[axis] < 0.5 ? from : 1;
                        wrap.SetVertex(v, p);
                    }
                    Assert.InRange(SameShare(given, wrap, 48), from - 0.03, from + 0.03);
                }
        }

        /// <summary> two bodies touch the only line along x with one corner each, from the side: the triangles at the corners go in and out in turn, but nothing between them is inside </summary>
        [Fact]
        public void ALineThroughCornersOfTheWrap_IsReadByTheWindingNumber()
        {
            DMesh3 given = Box(0.5 * Vector3d.One, 0.5, 1);
            var random = new Random(4202);
            for (int run = 0; run < 100; ++run) {
                var wrap = new DMesh3();
                foreach (double x in new[] { 0.1, 0.9 }) {
                    var p = new Vector3d[4];
                    p[0] = new Vector3d(x, 0.4142, 0.5772);
                    for (int i = 1; i < 4; ++i)
                        p[i] = p[0] + new Vector3d(0.6 * random.NextDouble() - 0.3, 0.05 + 0.35 * random.NextDouble(), 0.6 * random.NextDouble() - 0.3);
                    bool turned = (p[1] - p[0]).Cross(p[2] - p[0]).Dot(p[3] - p[0]) > 0;
                    int a = wrap.AppendVertex(p[0]), b = wrap.AppendVertex(p[turned ? 2 : 1]), c = wrap.AppendVertex(p[turned ? 1 : 2]), d = wrap.AppendVertex(p[3]);
                    wrap.AppendTriangle(a, b, c);
                    wrap.AppendTriangle(a, d, b);
                    wrap.AppendTriangle(b, d, c);
                    wrap.AppendTriangle(c, d, a);
                }
                SameShare(given, wrap, 1);
            }
        }

        /// <summary> a side of the wrap lies in the plane of the only line along an axis: the line meets the edges of the two end faces, in and out, and runs on the surface between them </summary>
        [Fact]
        public void ALineInASideOfTheWrap_IsReadByTheWindingNumber()
        {
            DMesh3 given = Box(0.5 * Vector3d.One, 0.5, 1);
            for (int axis = 0; axis < 3; ++axis)
                foreach (bool upper in new[] { false, true }) {
                    DMesh3 wrap = Box(0.5 * Vector3d.One, 0.6, 1);
                    foreach (int v in wrap.VertexIndices()) {
                        Vector3d p = wrap.GetVertex(v);
                        if (p[(axis + 1) % 3] > 0.5 == upper)
                            p[(axis + 1) % 3] = 0.4142;
                        wrap.SetVertex(v, p);
                    }
                    SameShare(given, wrap, 1);
                }
        }

        /// <summary> no crossings are used where the wrap is open or its triangles do not agree in orientation </summary>
        [Fact]
        public void AWrapThatIsNoSolid_IsReadByTheWindingNumber()
        {
            DMesh3 given = Box(0.5 * Vector3d.One, 0.5, 1), turned = Box(0.5 * Vector3d.One, 0.5, 1), tube = Box(0.5 * Vector3d.One, 0.5, 1);
            turned.ReverseTriOrientation(0);
            foreach (int t in tube.TriangleIndices().ToArray())
                if (Math.Abs(tube.GetTriNormal(t).z) > 0.9)
                    tube.RemoveTriangle(t);
            Assert.True(turned.IsClosed());
            Assert.InRange(SameShare(given, turned, 48), 0.05, 0.08);
            Assert.InRange(SameShare(given, tube, 16), 0.05, 0.09);
        }

        /// <summary> nothing is missing, and the only solid is a small box in one corner of a large open input: 0, not NaN; and without the box NaN </summary>
        [Fact]
        public void ASmallSolidInACorner_IsFound()
        {
            for (int corner = 0; corner < 2; ++corner) {
                DMesh3 m = Box((corner == 0 ? 0.02 : 0.98) * Vector3d.One, 0.02, 1), sheet = new DMesh3();
                Vector3d far = (corner == 0 ? 1 : 0) * Vector3d.One, inward = corner == 0 ? -Vector3d.One : Vector3d.One;
                foreach (DMesh3 to in new[] { m, sheet })
                    to.AppendTriangle(to.AppendVertex(far), to.AppendVertex(far + 0.001 * inward.x * Vector3d.AxisX), to.AppendVertex(far + 0.001 * inward.x * Vector3d.AxisY));
                Assert.Equal(0, SameShare(m, m, 32));
                Assert.Equal(0, SameShare(m, Box(0.5 * Vector3d.One, 0.6, 1), 32));
                Assert.True(double.IsNaN(SameShare(sheet, Box(0.5 * Vector3d.One, 0.6, 1), 8)));
            }
        }

        /// <summary> cancelled at any call: false, and not refused for the volume </summary>
        [Fact]
        public void Cancelled_AtAnyCall_IsFalse()
        {
            DMesh3 m = Scene(1);
            int calls = 0;
            MeshRobustRepair r = Repair(m, true, Alpha);
            r.CancelF = () => { ++calls; return false; };
            Assert.True(r.Apply());
            int all = calls;
            // (the number of calls differs by a few from run to run: parallel stages)
            foreach (int at in new[] { 1, all / 4, all / 2, 3 * all / 4 }) {
                calls = 0;
                r = Repair(m, true, Alpha);
                r.CancelF = () => ++calls >= at;
                Assert.False(r.Apply());
                Assert.NotEqual(MeshRobustRepair.WrapMissingVolume, r.ResultReason);
            }
        }

        /// <summary> the share itself, for results whose missing volume is known </summary>
        [Fact]
        public void TheShare_IsTheMissingVolume()
        {
            DMesh3 body = Box(Vector3d.Zero, 0.5, 2), small = Box(new Vector3d(2, 0, 0), 0.5, 2), two = new DMesh3(body);
            MeshEditor.Append(two, small);
            Assert.Equal(0, MeshRobustRepairWrapVolume.MissingShare(two, two, two));
            Assert.InRange(MeshRobustRepairWrapVolume.MissingShare(two, two, body), 0.45, 0.55);
            // the space between two walls that both run outward is solid; the space in a wall that runs inward is not, and does not count where the wrap has it empty
            DMesh3 nested = new DMesh3(body), hollow = new DMesh3(body), inner = Box(Vector3d.Zero, 0.4, 2);
            MeshEditor.Append(nested, inner);
            DMesh3 wall = new DMesh3(inner);
            wall.ReverseOrientation();
            MeshEditor.Append(hollow, wall);
            Assert.Equal(0, MeshRobustRepairWrapVolume.MissingShare(hollow, hollow, hollow));
            Assert.InRange(MeshRobustRepairWrapVolume.MissingShare(nested, nested, hollow), 0.45, 0.58);     // (0.8^3)
            // (the oriented reference has a hollow there: the two readings contradict each other, nothing is missing)
            Assert.Equal(0, MeshRobustRepairWrapVolume.MissingShare(nested, hollow, hollow));
            // stored inside out it is the same solid
            DMesh3 reversed = new DMesh3(two);
            reversed.ReverseOrientation();
            Assert.Equal(MeshRobustRepairWrapVolume.MissingShare(two, two, body), MeshRobustRepairWrapVolume.MissingShare(reversed, reversed, body));
            // no solid, no share: a sheet, a flat box, no triangles
            DMesh3 sheet = new DMesh3();
            sheet.AppendTriangle(sheet.AppendVertex(Vector3d.Zero), sheet.AppendVertex(Vector3d.AxisX), sheet.AppendVertex(new Vector3d(1, 1, 0.2)));
            Assert.True(double.IsNaN(MeshRobustRepairWrapVolume.MissingShare(sheet, sheet, body)));
            Assert.True(double.IsNaN(MeshRobustRepairWrapVolume.MissingShare(new DMesh3(), new DMesh3(), body)));
            Assert.True(double.IsNaN(MeshRobustRepairWrapVolume.MissingShare(body, body, new DMesh3())));
        }

        /// <summary> walls far thinner than the distance of the lines: a hollow box whose walls the skin covers on both sides, beside a closed box, in several directions </summary>
        [Theory]
        [InlineData(0.02)]
        [InlineData(0.005)]
        [InlineData(0.0005)]
        public void AThinWall_CountsWithItsVolume(double thickness)
        {
            DMesh3 m = Box(Vector3d.Zero, 0.5, 4), inner = Box(Vector3d.Zero, 0.5 - thickness, 4), solid = Box(new Vector3d(1, 0, 0), 0.1, 2);
            inner.ReverseOrientation();
            MeshEditor.Append(m, inner);
            double alone = MeshRobustRepairWrapVolume.MissingShare(m, m, solid);
            Assert.Equal(1, alone);
            MeshEditor.Append(m, solid);
            double wall = 1 - Math.Pow(1 - 2 * thickness, 3), expected = wall / (wall + 0.008);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 there = Invariance.Transformed(m, s);
                Assert.InRange(MeshRobustRepairWrapVolume.MissingShare(there, there, Invariance.Transformed(solid, s)), expected - 0.06, expected + 0.06);
                Assert.Equal(0, MeshRobustRepairWrapVolume.MissingShare(there, there, there));
            }
        }

        /// <summary> the same through the repair: the outer skin of a wall is open, the wrap goes in and empties the wall; twice the alpha does not fit in </summary>
        [Fact, Trait("Category", "Slow")]      // 6 s: two whole wraps, and a coarser alpha is not faster
        public void AWallThatTheWrapEmpties_IsWrappedCoarser()
        {
            DMesh3 m = Scene(2), inner = Box(Vector3d.Zero, 0.44, 10);
            inner.ReverseOrientation();
            MeshEditor.Append(m, inner);
            MeshRobustRepair off = Repair(m, false, 100), on = Repair(m, true, 100);
            off.SimplifyAlphaWrap = on.SimplifyAlphaWrap = false;
            Vector3d inWall = new Vector3d(0.47, 0.1, -0.1);
            Assert.True(off.Apply());
            Assert.InRange(Winding(off.Mesh, inWall), -0.01, 0.01);
            Assert.True(on.Apply());
            Assert.Equal(2, on.WrapAlphaEscalation);
            Assert.InRange(Winding(on.Mesh, inWall), 0.99, 1.01);
        }

        /// <summary> a cup of one sheet holds a solid by the winding number: a wrap that covers the sheet on both sides leaves it out, and is refused </summary>
        [Fact]
        public void ACupOfOneSheet_CountsAsSolid()
        {
            DMesh3 m = Scene(10);
            Assert.InRange(MeshRobustRepairWrapVolume.MissingShare(m, m, Box(new Vector3d(1, 0, 0), 0.3, 4)), 0.7, 0.85);
            MeshRobustRepair r = Repair(m, true, Alpha);
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.WrapMissingVolume, r.ResultReason);
        }

        /// <summary> between walls that run in mixed directions the winding number can be about 1 where no solid is: neither the oriented copy nor the rays agree, so nothing is missing there </summary>
        [Fact]
        public void BetweenMixedWalls_NothingIsMissing()
        {
            DMesh3 outer = Box(Vector3d.Zero, 0.5, 9), inner = Box(Vector3d.Zero, 0.4, 9), oriented = new DMesh3(outer), given = new DMesh3(outer), wall = new DMesh3(inner);
            wall.ReverseOrientation();
            MeshEditor.Append(oriented, wall);
            foreach (int t in inner.TriangleIndices().Where(t => t % 2 == 0).ToArray())
                inner.ReverseTriOrientation(t);
            MeshEditor.Append(given, inner);
            Assert.InRange(new DMeshAABBTree3(given, true).WindingNumber(new Vector3d(0.05, 0.03, 0.02)), 0.6, 1.4);
            Assert.InRange(MeshRobustRepairWrapVolume.MissingShare(given, oriented, oriented), 0, 0.02);    // (the oriented copy; some points close to the walls count)
            Assert.InRange(MeshRobustRepairWrapVolume.MissingShare(given, given, oriented), 0, 0.02);       // (the rays)
        }

        [Fact]
        public void TheShare_DoesNotDependOnTheFrame()
        {
            DMesh3 m = Scene(2);
            DMesh3 kept = Box(new Vector3d(1, 0, 0), 0.3, 4);
            double share = MeshRobustRepairWrapVolume.MissingShare(m, m, kept, grid: 24);
            foreach (Similarity s in Similarity.All()) {
                DMesh3 moved = Invariance.Transformed(m, s);
                double there = MeshRobustRepairWrapVolume.MissingShare(moved, moved, Invariance.Transformed(kept, s), grid: 24);
                if (s.IsExact)
                    Assert.Equal(share, there);
                else
                    Assert.InRange(there, share - 0.03, share + 0.03);      // (the cells of the box around a rotated scene are others)
            }
        }

        [Fact]
        public void TheRefusal_DoesNotDependOnTheFrame()
        {
            DMesh3 m = Scene(2);
            MeshRobustRepair first = Repair(m, true, Alpha);
            Assert.False(first.Apply());
            foreach (Similarity s in Similarity.All().Where(s => s.IsExact && s.Scale != 1).Take(1)) {
                MeshRobustRepair r = Repair(Invariance.Transformed(m, s), true, Alpha);
                Assert.False(r.Apply());
                Assert.Equal(first.WrapMissingVolumeShare, r.WrapMissingVolumeShare);
                Assert.Equal(Coordinates(first.Mesh).Select(x => s.Scale * x), Coordinates(r.Mesh));
            }
        }

        [Fact]
        public void TheShare_IsTheSame_InParallelAndInSeries()
        {
            DMesh3 m = Scene(3), kept = Box(new Vector3d(1, 0, 0), 0.3, 4);
            double share = MeshRobustRepairWrapVolume.MissingShare(m, m, kept, grid: 24);
            for (int i = 0; i < 3; ++i)
                Assert.Equal(share, MeshRobustRepairWrapVolume.MissingShare(m, m, kept, grid: 24));
            Assert.Equal(share, MeshRobustRepairWrapVolume.MissingShare(m, m, kept, false, 24));
        }

        /// <summary> the 12 bars of a frame along the edges of the box: lines at the same place of every cell pass all of them (review of PR 3559) </summary>
        [Theory]
        [InlineData(0.004)]
        [InlineData(0.016)]
        [InlineData(0.05)]
        public void BarsAlongTheAxes_AreSeen(double thick)
        {
            double h = thick / 2, lost = 0;
            DMesh3 kept = Box(new Vector3d(0.5, 0.5, 0.5), 0.02, 2), all = new DMesh3(kept);
            for (int axis = 0; axis < 3; ++axis)
                foreach (double a in new[] { h, 1 - h })
                    foreach (double b in new[] { h, 1 - h }) {
                        Vector3d half = h * Vector3d.One, at = Vector3d.Zero;
                        half[axis] = 0.5 - 1.5 * thick;
                        at[axis] = 0.5; at[(axis + 1) % 3] = a; at[(axis + 2) % 3] = b;
                        DMesh3 bar = Box(Vector3d.Zero, 1, 4);
                        MeshTransforms.Scale(bar, half, Vector3d.Zero);
                        MeshTransforms.Translate(bar, at);
                        lost += Invariance.Volume(bar);
                        MeshEditor.Append(all, bar);
                    }
            double truth = lost / (lost + Invariance.Volume(kept));
            Assert.InRange(MeshRobustRepairWrapVolume.MissingShare(all, all, kept), 0.7 * truth, 1);
        }

        [Fact]
        public void ASkinOfATenthOfTheSolid_IsRefused_AndTheNextInputStartsClean()
        {
            DMesh3 m = OpenBox(4);
            MeshEditor.Append(m, Box(new Vector3d(1.8, 0, 0), 1, 6));
            MeshRobustRepair r = Repair(m, true, 60);
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.WrapMissingVolume, r.ResultReason);
            Assert.InRange(r.WrapMissingVolumeShare, 0.06, 0.15);
            r.Mesh = Box(Vector3d.Zero, 0.5, 4);        // (needs no wrap)
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.WrapMissingVolumeShare));
        }

        /// <summary> a skin of 2 % of the solid: the number says so, the mark is for more than 5 % </summary>
        [Fact]
        public void ASmallSkin_IsMeasured_NotMarked()
        {
            DMesh3 m = OpenBox(4);
            MeshEditor.Append(m, Box(new Vector3d(1.8, 0, 0), 1.5, 6));
            MeshRobustRepair r = Repair(m, false, Alpha);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.InRange(r.WrapMissingVolumeShare, 0.01, 0.04);
            Assert.False(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
        }

        /// <summary> a somewhat larger skin, just above the 5 %: the mark </summary>
        [Fact]
        public void ASkinJustAboveTheLimit_IsMarked()
        {
            DMesh3 m = OpenBox(4);
            MeshEditor.Append(m, Box(new Vector3d(1.4, 0, 0), 1.1, 6));
            MeshRobustRepair r = Repair(m, false, Alpha);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.InRange(r.WrapMissingVolumeShare, 0.051, 0.08);
            Assert.True(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
        }

        /// <summary> a flat disc whose middle bulges up as a ball of radius 0.5 over a neck of radius 0.35, as a boulder in a scanned terrain, and a closed box beside it </summary>
        static DMesh3 Boulder(double rim)
        {
            const int n = 40, rings = 16;
            double neck = Math.Asin(0.7), height = 0.5 * Math.Cos(neck);
            var profile = new List<Vector2d>();
            for (double r = rim; r > 0.36; r -= 0.1)
                profile.Add(new Vector2d(r, 0));
            for (int i = 0; i < rings; ++i) {
                double a = (Math.PI - neck) * (rings - i) / rings;
                profile.Add(new Vector2d(0.5 * Math.Sin(a), height + 0.5 * Math.Cos(a)));
            }
            var m = new DMesh3();
            foreach (Vector2d p in profile)
                for (int j = 0; j < n; ++j)
                    m.AppendVertex(new Vector3d(p.x * Math.Cos(2 * Math.PI * j / n), p.x * Math.Sin(2 * Math.PI * j / n), p.y));
            int top = m.AppendVertex(new Vector3d(0, 0, height + 0.5));
            for (int i = 0; i < profile.Count; ++i)
                for (int j = 0; j < n; ++j) {
                    int a = i * n + j, b = i * n + (j + 1) % n;
                    m.AppendTriangle(a, b, i + 1 < profile.Count ? b + n : top);
                    if (i + 1 < profile.Count)
                        m.AppendTriangle(a, b + n, a + n);
                }
            MeshEditor.Append(m, Box(new Vector3d(rim + 0.5, 0, 0.3), 0.3, 3));
            return m;
        }

        /// <summary> what the relief of a surface closes in is empty in the result. Where more than half of the area is surface without a solid that was never a body, and ThickenedSurface says what the result is: only the number is set </summary>
        [Theory]
        [InlineData(0.8, true)]
        [InlineData(1.4, false)]
        public void AFileThatIsMostlySurface_HasTheNumberOnly(double rim, bool marked)
        {
            DMesh3 m = Boulder(rim);
            MeshRobustRepair r = Repair(m, false, m.CachedBounds.DiagonalLength / 0.08);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.InRange(r.WrapMissingVolumeShare, 0.55, 0.75);
            Assert.InRange(r.ThickenedSurfaceShare, marked ? 0.2 : 0.6, marked ? 0.45 : 0.85);
            Assert.True(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.ThickenedSurface));
            Assert.Equal(marked, r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
        }

        /// <summary> a body of loose plates is not taken for a file of flat sheets: a wrap that goes in between them is marked </summary>
        [Fact]
        public void ABodyOfLoosePlates_IsMarked()
        {
            MeshRobustRepair r = Repair(Plates(4), false, 100);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.WrapMissingVolumeShare > 0.7);
            Assert.True(r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
        }

        /// <summary> a body keeps its mark beside or on a sheet, however large: the sheet does not count, and does not hide it either. A whole body beside such a sheet gets none </summary>
        [Theory]
        [InlineData(3, 4)]
        [InlineData(4, 4)]
        [InlineData(4, 1)]
        public void ABodyOnALargeSheet_IsJudgedWithoutTheSheet(double side, int hole)
        {
            DMesh3 m = OpenBox(hole);
            MeshEditor.Append(m, Box(new Vector3d(1, 0, -0.2), 0.3, 3));
            MeshEditor.Append(m, Sheet(Vector3d.Zero, side));
            MeshRobustRepair r = Repair(m, false, m.CachedBounds.DiagonalLength / 0.055);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ThickenedSurfaceShare > MeshRobustRepairWrapVolume.MostlySheets, r.ThickenedSurfaceShare.ToString());
            Assert.True((hole == 4) == (r.WrapMissingVolumeShare > 0.3), r.WrapMissingVolumeShare + " " + r.ResultLosses);
            Assert.Equal(hole == 4, r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
        }

        /// <summary> the ground in tiles, none larger than the box: the box reads as a sheet beside them and is the largest, but alone it is none, so the tiles go. More tiles than rounds go in the last one </summary>
        [Theory]
        [InlineData(2, 4)]
        [InlineData(3, 4)]
        [InlineData(2, 1)]
        public void ABodyOnAGroundInTiles_IsJudgedWithoutThem(int tiles, int hole)
        {
            DMesh3 m = OpenBox(hole);
            MeshEditor.Append(m, Box(new Vector3d(1, 0, -0.2), 0.3, 3));
            double tile = 4.0 / tiles;
            for (int i = 0; i < tiles * tiles; ++i)
                MeshEditor.Append(m, Sheet(new Vector3d((i % tiles + 0.5) * tile - 2, (i / tiles + 0.5) * tile - 2, 0), tile - 0.02));
            MeshRobustRepair r = Repair(m, false, m.CachedBounds.DiagonalLength / 0.055);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ThickenedSurfaceShare > MeshRobustRepairWrapVolume.MostlySheets, r.ThickenedSurfaceShare.ToString());
            Assert.True((hole == 4) == (r.WrapMissingVolumeShare > 0.3), r.WrapMissingVolumeShare + " " + r.ResultLosses);
            Assert.Equal(hole == 4, r.ResultLosses.HasFlag(MeshRobustRepair.Losses.EnclosedSpace));
        }

        // a flat square just below the bodies above
        static DMesh3 Sheet(Vector3d at, double side)
        {
            DMesh3 sheet = Box(at, side / 2, (int)(5 * side));
            foreach (int t in sheet.TriangleIndices().ToArray())
                if (sheet.GetTriCentroid(t).z < at.z + side / 2 - 1e-9)
                    sheet.RemoveTriangle(t);
            MeshTransforms.Translate(sheet, 0, 0, -0.55 - side / 2);
            return sheet;
        }

        /// <summary> a body of loose plates on several sheets: the largest goes first, and the others are read again without it, until sheets are less than half. Sheets alone leave nothing to judge </summary>
        [Fact]
        public void PlatesOnSeveralSheets_AreReadWithoutThem()
        {
            DMesh3 plates = Plates(4), m = new DMesh3(plates), sheets = Sheet(Vector3d.Zero, 3);
            MeshEditor.Append(sheets, Sheet(new Vector3d(4, 0, 0), 2.8));
            MeshEditor.Append(sheets, Sheet(new Vector3d(-4, 0, 0.5), 2.6));
            MeshEditor.Append(m, sheets);
            DMesh3 rest = MeshRobustRepairThickened.WithoutSheets(m, m, null);
            Assert.Equal(plates.TriangleCount, rest.TriangleCount);
            Assert.Equal(plates.TriangleIndices().Sum(t => plates.GetTriArea(t)), rest.TriangleIndices().Sum(t => rest.GetTriArea(t)), 9);
            DMesh3 serial = MeshRobustRepairThickened.WithoutSheets(m, m, null, parallel: false);
            Assert.Equal(Coordinates(rest), Coordinates(serial));
            Assert.Equal(0, MeshRobustRepairThickened.WithoutSheets(sheets, sheets, null).TriangleCount);
            Assert.Null(MeshRobustRepairThickened.WithoutSheets(m, m, () => true));
            // (more sheets than rounds: the last round takes all that are left)
            for (int i = 0; i < 4; ++i)
                MeshEditor.Append(sheets, Sheet(new Vector3d(0, 4 + 2.8 * i, 0), 2.7));
            Assert.Equal(0, MeshRobustRepairThickened.WithoutSheets(sheets, sheets, null).TriangleCount);
        }

        /// <summary> parts repaired one by one: the share is the largest of theirs, not that of the attempt as a whole </summary>
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void PartsRepairedOneByOne_ReportTheWorstShare(bool turned)
        {
            // a skin of 2 % of the solid in the side of a large box; far away a box with a small opening, wrapped with all of its solid
            DMesh3 lost = OpenBox(4), whole = OpenBox(1);
            MeshEditor.Append(lost, Box(new Vector3d(1.8, 0, 0), 1.5, 6));
            MeshRobustRepair alone = Repair(lost, true, Alpha);
            Assert.True(alone.Apply(), alone.ResultReason);
            Assert.InRange(alone.WrapMissingVolumeShare, 0.01, 0.04);
            MeshTransforms.Translate(whole, 30, 0, 0);
            DMesh3 m = new DMesh3(turned ? whole : lost);
            MeshEditor.Append(m, turned ? lost : whole);
            MeshRobustRepair r = Repair(m, true, Alpha);
            r.NoClusterRepair = false;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(2, r.ClusterCount);
            Assert.Equal(alone.WrapMissingVolumeShare, r.WrapMissingVolumeShare, 3);
        }

        /// <summary> a box of side 1 with hole x hole of its 10 x 10 cells removed in the middle of the top </summary>
        static DMesh3 OpenBox(int hole)
        {
            DMesh3 m = Box(Vector3d.Zero, 0.5, 10);
            foreach (int t in m.TriangleIndices().ToArray()) {
                Vector3d c = m.GetTriCentroid(t);
                if (c.z > 0.499 && Math.Max(Math.Abs(c.x - 0.05 * (hole % 2)), Math.Abs(c.y - 0.05 * (hole % 2))) < 0.05 * hole)
                    m.RemoveTriangle(t);
            }
            return m;
        }
    }
}
