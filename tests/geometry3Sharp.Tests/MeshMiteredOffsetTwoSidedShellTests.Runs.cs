using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3278: the further runs of MeshMiteredOffset.DoubleSided after a refusal (sheet_tip_runs, plain_union_run). In a file of its own: these tests need members that the library did not have
    // before, and the others shall also compile against it (tools/new_tests_on_base.py)
    public partial class MeshMiteredOffsetTwoSidedShellTests
    {
        // sheets whose tip cut leaves a degenerate triangle in the rounding: master gave a Success with spikes of 2.91 d and 2.01 d, one cut distance alone gives a refusal. The run with the cut a
        // little farther out succeeds; where no tip is cut, or the first run succeeds, there is no such run
        [Fact]
        public void OpenSheet_ARefusedRoundingRunsAgainWithTheCutFartherOut()
        {
            var a = Star(new[] { 0, 0, 0, 2.6630470092236282, 0, 9.206065286272998E-07, 0.8802603902436762, 0.550823783595041, -0.9291930682722198, 0.8147734454944465, 1.123672433893397, -1.8955403373638626,
                -0.006546637623461525, 1.2147921551254919, -2.0492517587678996, -0.8112905626109459, 1.87865307702359, -3.1691273100490855, -0.5004147209630867, 0.33895094930611386, -0.5717832054877664,
                -1.6736696976196477, 0.00019693859322814913, 2.6037236133746488E-06, 0, 0, 0 }, closed: false);
            // narrow strips along the rim
            foreach ((int from, int to, Vector3d v) in new[] { (2, 1, new Vector3d(1.5989313807702954, 0.4495376225509795, -0.7514063221218565)), (3, 2, new Vector3d(0.8919970523995591, 0.8288843872319557, -1.3982578061803912)),
                (5, 4, new Vector3d(-0.225125114379985, 1.4084162412507704, -2.375878762185657)), (6, 5, new Vector3d(-0.7396701984003486, 1.4564114256078209, -2.456842296179747)),
                (7, 6, new Vector3d(-0.9720845141492945, 0.3167726620956879, -0.5374607091642466)), (1, 7, new Vector3d(-0.6045190590938482, 0.07048582501912551, -0.0013142553054408324)) })
                a.AppendTriangle(from, to, a.AppendVertex(v));
            MeshMiteredOffset op = Run(a, DoubleSided, 0.07921207926446672, 4);
            // (the creases to the steep triangle have a miter of 1.99 d, the corner where one ends at the rim 2.09 d)
            Assert.InRange(MaxDistance(op, a), 1.99, 2.1);
            Assert.InRange(op.SheetTipRuns, 1, 2);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
            Assert.InRange(op.SheetTipRuns, 1, 2);

            Assert.Equal(0, Run(Star(TipA, closed: false), DoubleSided, 0.051, 10).SheetTipRuns);
        }

        // Inward has a gap at the touching edge here (0.63 d) and refuses, and so does the exact shell: the plain union of both sides, which was all of DoubleSided before #3278, closes it
        [Fact]
        public void SolidsTouchingAlongAnEdge_WithAGapOfInward_StillSucceed()
        {
            DMesh3 m = TouchingPair(Star(new[] { 0, 0, 0, 2.6300041184900347, 0, -8.156651557363003E-11, 1.0425906794087276, 0.6544623207873913, -0.8097025311848787, 0.22423408623359148, 2.3888652134388435,
                -2.9555104227224627, -1.7867612529841432, 1.5148691021838943, -1.8742000986377727, -2.7349773118453427, -0.13801835257237693, 7.380673159429187E-10, 0.06749040508525929, -0.39759649772189815,
                -2.508076457077673 }, closed: true), 0, 2);
            const double d = 0.021730437222287232;
            Assert.False(new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = Inward, Distance = d }.Compute());
            MeshMiteredOffset op = Run(m, DoubleSided, d, 4);
            Assert.Equal(1, op.PlainUnionRuns);
            Assert.InRange(MaxDistance(op, m), 1.0, 4.1);
            Assert.Equal(0, Run(Star(TipA, closed: true), DoubleSided, 0.051, 10).PlainUnionRuns);
        }

        // d is about 1/1000 of the diagonal: the rounding of the exact shell, or of a sheet with cut tips, leaves a degenerate triangle. A cut 10 % farther out, or in the end the plain union of
        // both sides (all of DoubleSided before #3278), still succeeds
        [Theory]
        [InlineData("solid", 0, 1)]
        [InlineData("fan, cut farther out", 2, 0)]
        [InlineData("fan", 2, 1)]
        public void SmallDistance_ARefusedRoundingRunsAgain(string which, int tipRuns, int unionRuns)
        {
            int[] fan = { 0, 1, 3, 0, 3, 4, 0, 4, 2, 0, 5, 1, 0, 6, 5, 0, 2, 6 };
            (DMesh3 m, double miterLimit) = which switch {
                "solid" => (Triangles(new[] { 1.7932, 0, -0.0003, -2.6205, -0.011, 0.0004, 0, 0, 0, -3.6949, 9.7653, -0.0004 }, new[] { 0, 1, 2, 3, 1, 0, 1, 3, 2, 2, 3, 0 }), 4.0),
                "fan" => (Triangles(new[] { 0, 0, 0, 18.0543, 0, 0, -3.0293, 0, -0.0001, 16.2422, 0.3668, -0.8575, -3.1443, 0.3668, -0.8575, 19.0272, -0.3668, -0.8575, -2.2724, -0.3668, -0.8575 }, fan), 10.0),
                _ => (Triangles(new[] { 0, 0, 0, 12.0397, 0, 0, -1.0044, 0, -0.0001, 12.0649, 1.4894, -3.6658, -1.1751, 1.4894, -3.6658, 10.4952, -1.4894, -3.6658, -0.8024, -1.4894, -3.6658 }, fan), 4.0) };
            // each part alone has a finer rounding and needs no further run
            DMesh3 alone = m, sheet = WithFarSheet(new DMesh3());
            MeshMiteredOffset a = Run(alone, DoubleSided, 1, miterLimit), b = Run(sheet, DoubleSided, 1, miterLimit);
            Assert.Equal(0, a.SheetTipRuns + a.PlainUnionRuns);
            m = WithFarSheet(m);
            var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, MiterLimit = miterLimit };
            // (the rounding repair solves the solid since #3305: without passes it leaves the slivers in all but the last run)
            if (which == "solid")
                op.BooleanCreatedHook = b => { if (op.PlainUnionRuns == 0) b.FirstRepairMaxPassesForTests = 0; };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(tipRuns, op.SheetTipRuns);
            Assert.Equal(unionRuns, op.PlainUnionRuns);
            Assert.Equal(Invariance.Volume(a.Result) + Invariance.Volume(b.Result), Invariance.Volume(op.Result), 1e-2);
            Assert.Equal(Math.Max(MaxDistance(a, alone), MaxDistance(b, sheet)), MaxDistance(op, m), 1e-3);
            DMesh3 first = op.Result;
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", Invariance.Difference(first, op.Result) ?? "");
            op.SkipExtraRunsForTests = true;
            Assert.False(op.Compute());
            Assert.Equal(0, op.SheetTipRuns + op.PlainUnionRuns);
        }

        // (#1806) the runs with the tip cuts farther out and the plain union have other operands: they compute them, and hold nothing that no later run can use
        [Fact]
        public void SmallDistance_TheRunsWithOtherOperands_ReuseAndHoldNothing()
        {
            DMesh3 m = WithFarSheet(Triangles(new[] { 0, 0, 0, 18.0543, 0, 0, -3.0293, 0, -0.0001, 16.2422, 0.3668, -0.8575, -3.1443, 0.3668, -0.8575, 19.0272, -0.3668, -0.8575, -2.2724, -0.3668, -0.8575 },
                new[] { 0, 1, 3, 0, 3, 4, 0, 4, 2, 0, 5, 1, 0, 6, 5, 0, 2, 6 }));
            var held = new Dictionary<(int, int), int>();
            var op = new MeshMiteredOffset { Mesh = m, Mode = DoubleSided, Distance = 1, MiterLimit = 10 };
            op.BooleanCreatedHook = b => { if (op.ConflictRuns == 0 && !held.ContainsKey((op.SheetTipRuns, op.PlainUnionRuns))) held.Add((op.SheetTipRuns, op.PlainUnionRuns), op.keptBooleans.Count); };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal(1, op.PlainUnionRuns);
            Assert.Equal(1, held[(1, 0)]);
            Assert.Equal(1, held[(2, 0)]);
            Assert.Equal(0, held.Where(h => h.Key.Item2 == 1).Min(h => h.Value));
        }

        // a sheet that every run refuses reports the first refusal
        [Fact]
        public void SmallDistance_AllRunsRefuse_TheFirstRefusalStands()
        {
            DMesh3 m = WithFarSheet(Triangles(new[] { 0, 0, 0, 4.201, 0, 0, 0.0651, 2.7082, -0.0006, -2.7161, -0.0003, 0, -3.8227, -2.3279, -0.0008, 1.416, -9.7662, -0.0009 },
                new[] { 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5, 0, 5, 1 }));
            MeshMiteredOffset Refused(bool skip)
            {
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, SkipExtraRunsForTests = skip };
                Assert.False(op.Compute());
                Assert.Equal(MeshMiteredOffset.OffsetStatus.Failed, op.Status);
                Assert.Null(op.Result);
                return op;
            }
            MeshMiteredOffset first = Refused(true), all = Refused(false);
            Assert.Equal((0, 0), (first.SheetTipRuns, first.PlainUnionRuns));
            Assert.Equal((2, 1), (all.SheetTipRuns, all.PlainUnionRuns));
            Assert.Equal((first.Error, first.PolyhedraCount, first.Contacts, first.RoundingClean), (all.Error, all.PolyhedraCount, all.Contacts, all.RoundingClean));
        }

        // The inner surface is much smaller than the solid, and with it the area below which the boolean's rounding takes a triangle for degenerate. The shell is judged as a whole: a sliver that the
        // boolean of the inner surface left was refused only in the final check, and the last run gave the plain union, with its tips
        [Theory]
        [InlineData(1.2, new[] { 0, 0, 0, 5.51, 0, 0, 5.64, 6.63, -0, -11.52, 18.5, -0.01, -3.62, 0.02, 0, -2.33, -3.22, -0, 3.37, -8.14, -0, -0.54, 1.57, -3.58 },
            new[] { 1, 0, 2, 2, 7, 1, 2, 0, 3, 3, 7, 2, 3, 0, 4, 4, 7, 3, 4, 0, 5, 5, 7, 4, 5, 0, 6, 6, 7, 5, 6, 0, 1, 1, 7, 6 })]
        [InlineData(4.0, new[] { 0, 0, 0, 1.898, 0, 0, 10.495, 12.016, -0.002, -1.693, 6.684, -0, -15.44, 0, 0, -2.814, -0.937, -0, -0.436, -4.443, -0, 1.753, -1.972, -0, 0.238, -0.728, -2.701 },
            new[] { 0, 1, 2, 8, 2, 1, 0, 2, 3, 8, 3, 2, 0, 3, 4, 8, 4, 3, 0, 4, 5, 8, 5, 4, 0, 5, 6, 8, 6, 5, 0, 6, 7, 8, 7, 6, 0, 7, 1, 8, 1, 7 })]
        public void CoveredCutLines_ASliverOfTheSmallInnerSurface_DoesNotCostTheExactShell(double miterLimit, double[] xyz, int[] triangles)
        {
            DMesh3 m = Triangles(xyz, triangles);
            var all = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, MiterLimit = miterLimit, LeaveOutCoveredLines = false };
            var left = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = 1, MiterLimit = miterLimit, MinBoxOverlaps = 0, MinCrossings = 0 };
            foreach (MeshMiteredOffset op in new[] { all, left }) {
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Status + " " + op.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                Assert.Equal(0, op.PlainUnionRuns);
            }
            Assert.True(left.UsedCoveredLines);
            Assert.Equal(Invariance.Volume(all.Result), Invariance.Volume(left.Result), 1e-3);
        }

        // the distance check refuses the shell: where its two surfaces were computed apart, the last run follows, else the refusal has nothing to do with them and stands
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void CoveredCutLines_RefusedByTheDistanceCheck_HasALastRun(bool covers)
        {
            int calls = 0;
            var op = new MeshMiteredOffset { Mesh = Star(TipA, closed: true), Mode = DoubleSided, Distance = 0.051, MiterLimit = 10, LeaveOutCoveredLines = covers, MinBoxOverlaps = 0, MinCrossings = 0 };
            op.VerifyHook = (res, input, dw) => {
                if (calls++ == 0)
                    res.SetVertex(res.VertexIndices().First(), input.GetVertex(input.VertexIndices().First()) + 0.25 * dw * Vector3d.AxisZ);
            };
            Assert.Equal(covers, op.Compute());
            Assert.Equal((covers ? 1 : 0, covers ? 2 : 1), (op.PlainUnionRuns, calls));
            Assert.Equal(covers ? MeshMiteredOffset.OffsetStatus.Success : MeshMiteredOffset.OffsetStatus.Failed, op.Status);
        }

        // the final check finds a defect in both runs of the exact shell, with the joins at blades and without, and in the last run with them: the last run without them still gives its result
        [Fact]
        public void ADefectInTheFinalCheck_TheLastRunAlsoGoesWithoutBladeJoins()
        {
            DMesh3 m = MeshMiteredOffsetBladeJoinTests.Knife(5, out double d, out double miterLimit);
            MeshMiteredOffset WithDefects(int defects)
            {
                int calls = 0;
                var op = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = d, MiterLimit = miterLimit };
                op.VerifyHook = (res, input, dw) => {
                    if (calls++ < defects)
                        res.RemoveTriangle(res.TriangleIndices().First(), true, false);      // (a hole)
                };
                op.Compute();
                Assert.Equal(defects + (op.Status == MeshMiteredOffset.OffsetStatus.Success ? 1 : 0), calls);
                return op;
            }
            for (int defects = 0; defects < 5; ++defects) {
                MeshMiteredOffset op = WithDefects(defects);
                Assert.Equal(defects < 4 ? MeshMiteredOffset.OffsetStatus.Success : MeshMiteredOffset.OffsetStatus.Failed, op.Status);
                Assert.Equal((defects < 2 ? 0 : 1, Math.Min(defects, 3) % 2), (op.PlainUnionRuns, op.RunsWithoutBladeJoins));
            }
        }

        // a refusal that has nothing to do with the exact shell costs no further run
        [Fact]
        public void ARefusedSolid_HasNoLastRun()
        {
            var op = new MeshMiteredOffset { Mesh = Star(TipA, closed: true), Mode = DoubleSided, Distance = 0.051, ForceRefusedRunsForTests = 100 };
            Assert.False(op.Compute());
            Assert.Equal((MeshMiteredOffset.OffsetStatus.Failed, 0, 0), (op.Status, op.SheetTipRuns, op.PlainUnionRuns));
        }

        // a triangle that hangs on an edge of a flat tetrahedron: three faces meet there, so the whole part counts as open and its tips are cut. The cut can come closer to the input than
        // 0.95 d (0.94 d here); the last run then gives the result of master
        [Fact]
        public void SheetHangingOnAnEdgeOfASolid_IsNotLost()
        {
            DMesh3 m = Triangles(new[] { 5.889611, 0, 0.002224, -54.450454, -0.476281, -0.001346, 0, 0, 0, 0.379322, 1.240832, -0.00215 }, new[] { 1, 0, 2, 1, 3, 0, 3, 1, 2, 3, 2, 0 });
            MeshEditor.Append(m, Triangles(new[] { 5.889611, 0, 0.002224, -54.450454, -0.476281, -0.001346, -24.57695, 3.829254, 2.201 }, new[] { 1, 0, 2 }));
            var op = new MeshMiteredOffset { Mesh = m, Mode = DoubleSided, Distance = 1, MiterLimit = 2.7 };
            Assert.True(op.Compute(), op.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result));
            Assert.Equal(1, op.PlainUnionRuns);
        }
        // Where many polyhedra overlap the parts of the cut lines inside them are left out (docs/internal/design/MITERED_COVERED_CUT_LINES.md). That holds for one union of all polyhedra. Here the tip of an outer
        // corner that runs through the surface covers a part of the inner surface, so the two surfaces are computed apart: the same shell as with every line
        [Theory]
        [InlineData("tipA")]
        [InlineData("tipB")]
        [InlineData("saddle")]
        [InlineData("ridge")]
        [InlineData("solid and sheet")]
        [InlineData("tipA, inside out, and sheet")]
        [InlineData("tipB, inside out, and sheet")]
        [InlineData("saddle, inside out, and sheet")]
        [InlineData("ridge, inside out, and sheet")]
        [InlineData("sheet through a box")]
        [InlineData("cavity")]
        [InlineData("tipA, hollow")]
        [InlineData("saddle, hollow")]
        [InlineData("nothing left inside")]
        public void CoveredCutLines_TheSameShellAsWithEveryLine(string name)
        {
            double d = 0.1, miterLimit = 4;
            DMesh3 m;
            DMesh3 Box(double h) => new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, h * Vector3d.One) }.Generate().MakeDMesh();
            if (name == "solid and sheet") {
                m = WithFarSheet(Star(TipA, closed: true), 0.01);
                (d, miterLimit) = (0.051, 10);
            } else if (name.EndsWith(", inside out, and sheet")) {      // (the far sheet makes the outer surface much larger than the inner one: one tolerance for both)
                double[] xyz;
                (xyz, d, miterLimit) = Case(name.Substring(0, name.IndexOf(',')));
                m = Star(xyz, closed: true);
                m.ReverseOrientation();
                m = WithFarSheet(m, 0.01);
            } else if (name == "sheet through a box") {
                m = Box(1);
                if (Invariance.Volume(m) < 0) m.ReverseOrientation();
                MeshEditor.Append(m, Triangles(new[] { -0.5, 0, -1.5, 0.5, 0, -1.5, 0.5, 0.1, 1.5, -0.5, 0.1, 1.5 }, new[] { 0, 1, 2, 0, 2, 3 }));
            } else if (name == "cavity") {
                m = Box(1);
                if (Invariance.Volume(m) < 0) m.ReverseOrientation();
                DMesh3 hole = Box(0.5);
                if (Invariance.Volume(hole) > 0) hole.ReverseOrientation();
                MeshEditor.Append(m, hole);
            } else if (name.EndsWith(", hollow")) {      // (the two sides change places: here a corner outside covers a part of the inner surface)
                double[] xyz;
                (xyz, d, miterLimit) = Case(name.Substring(0, name.IndexOf(',')));
                DMesh3 hole = Star(xyz, closed: true);
                hole.ReverseOrientation();
                m = Box(2 * hole.CachedBounds.MaxDim);
                if (Invariance.Volume(m) < 0) m.ReverseOrientation();
                MeshEditor.Append(m, hole);
            } else if (name == "nothing left inside")
                m = Box(0.09);
            else {
                double[] xyz;
                (xyz, d, miterLimit) = Case(name);
                m = Star(xyz, closed: true);
            }
            var all = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = d, MiterLimit = miterLimit, LeaveOutCoveredLines = false };
            var left = new MeshMiteredOffset { Mesh = new DMesh3(m), Mode = DoubleSided, Distance = d, MiterLimit = miterLimit, MinBoxOverlaps = 0, MinCrossings = 0 };
            foreach (MeshMiteredOffset op in new[] { all, left }) {
                Assert.True(op.Compute() && op.Status == MeshMiteredOffset.OffsetStatus.Success, op.Status + " " + op.Error);
                Assert.True(op.Result.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(op.Result, checkSelfIntersections: true));
                Assert.Equal(0, op.PlainUnionRuns);
            }
            Assert.False(all.UsedCoveredLines);
            Assert.True(left.UsedCoveredLines);
            Assert.Equal(Invariance.Volume(all.Result) / (d * d * d), Invariance.Volume(left.Result) / (d * d * d), 1e-3);
            Assert.Equal(MaxDistance(all, m), MaxDistance(left, m), 1e-4);
            DMeshAABBTree3 a = new DMeshAABBTree3(all.Result, true), b = new DMeshAABBTree3(left.Result, true);
            var rnd = new Random(7);
            AxisAlignedBox3d box = all.Result.CachedBounds;
            for (int i = 0; i < 400; ++i) {
                Vector3d p = box.Min + new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()) * box.Diagonal;
                Assert.Equal(a.WindingNumber(p), b.WindingNumber(p), 1e-6);
            }
        }
    }
}
