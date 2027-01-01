using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #3248: MeshRobustRepair.ResolveOpenInputs: after every exact attempt was refused, the exact resolve once more with the nonzero winding rule and a volume
    /// check that judges only where the winding number of the open input decides
    /// </summary>
    public class MeshRobustRepairResolveOpenInputsTests
    {
        static DMesh3 Sheet(int n, int m, Func<double, Vector2d> section, double depth)
        {
            var mesh = new DMesh3();
            for (int i = 0; i <= n; ++i) {
                Vector2d p = section((double)i / n);
                for (int j = 0; j <= m; ++j)
                    mesh.AppendVertex(new Vector3d(p.x, depth * j / m, p.y));
            }
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < m; ++j) {
                    int a = i * (m + 1) + j, b = a + m + 1;
                    mesh.AppendTriangle(a, b, b + 1);
                    mesh.AppendTriangle(a, b + 1, a + 1);
                }
            return mesh;
        }

        // an open strip whose section is a figure eight (2 cos t, sin 2t), cut at the crossing and open at both ends: closed by its fill, one lobe has winding number 1,
        // the other -1
        const int Sections = 16;
        static Vector2d Eight(double s)
        {
            double t = Math.PI / 2 + 0.02 + (2 * Math.PI - 0.04) * s;
            return new Vector2d(2 * Math.Cos(t), Math.Sin(2 * t));
        }
        static DMesh3 FigureEight()
        {
            return Sheet(Sections, 2, Eight, 3);
        }
        // the volume of one lobe (the polygon of its half of the section)
        static double LobeVolume()
        {
            double area = 0;
            for (int i = 0; i < Sections / 2; ++i)
                area += Eight((double)i / Sections).Cross(Eight((i + 1.0) / Sections));
            area += Eight(0.5).Cross(Eight(0));
            return 3 * Math.Abs(area) / 2;
        }

        static DMesh3 Box(double cx, double half)
        {
            return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(cx, 0, 0), new Vector3d(half, half, half)) }.Generate().MakeDMesh();
        }
        static DMesh3 Reversed(DMesh3 m)
        {
            m.ReverseOrientation();
            return m;
        }
        static DMesh3 Joined(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        static MeshRepairMetrics.SolidReference Solid(DMesh3 m)
        {
            return MeshRepairMetrics.SolidReference.Unoriented(m);
        }

        static void AssertClean(MeshRobustRepair r)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.True(r.Mesh.IsClosed());
            Assert.True(Invariance.AllFinite(r.Mesh));
        }

        [Fact]
        public void BothLobesOfAPartThatCrossesItself_AreKept()
        {
            DMesh3 input = FigureEight();
            var on = new MeshRobustRepair(new DMesh3(input)) { ResolveOpenInputs = true, ResultVolumeSamples = 5000 };
            for (int run = 0; run < 2; ++run) {
                on.Mesh = new DMesh3(input);
                Assert.True(on.Apply());
                Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, on.ResultPath);
                Assert.True(on.ResolvedOpenInput);
                Assert.Equal("", on.ExactResolveReason);
                Assert.False(on.UsedSolidify || on.AcceptedAsGiven);
                AssertClean(on);
                Assert.InRange(Invariance.Volume(on.Mesh), 1.995 * LobeVolume(), 2.005 * LobeVolume());
                AxisAlignedBox3d box = on.Mesh.CachedBounds;
                Assert.InRange(box.Min.x, -2.0001, -1.99);
                Assert.InRange(box.Max.x, 1.99, 2.0001);
                Assert.InRange(on.RepairVolumeIoU, 0.99, 1);
                Assert.False(double.IsNaN(on.MeasuredVolumeIoU));     // (of this attempt's result too)
            }

            var off = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48, MaxLostSurfaceShare = 1 };
            Assert.False(off.ResolveOpenInputs);
            Assert.True(off.Apply());
            Assert.False(off.ResolvedOpenInput);
            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, off.ResultPath);
            // (one lobe only)
            Assert.InRange(Invariance.Volume(off.Mesh), 0.5 * LobeVolume(), 1.3 * LobeVolume());

            // the flag does not outlive its run
            on.Mesh = Box(0, 1);
            Assert.True(on.Apply());
            Assert.False(on.ResolvedOpenInput);
        }

        [Fact]
        public void InEveryFrame_TheSameResult()
        {
            DMesh3 input = FigureEight();
            DMesh3 first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim)) { ResolveOpenInputs = true };
                Assert.True(r.Apply(), sim.Name);
                Assert.True(r.ResolvedOpenInput, sim.Name + ": " + r.ResultPath);
                AssertClean(r);
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.InRange(Invariance.Volume(back), 1.995 * LobeVolume(), 2.005 * LobeVolume());
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        [Fact]
        public void AResultOfTheAttemptsBefore_IsUnchanged()
        {
            DMesh3 input = Joined(Box(0, 1), Box(1.3, 0.7));
            var off = new MeshRobustRepair(new DMesh3(input));
            var on = new MeshRobustRepair(new DMesh3(input)) { ResolveOpenInputs = true };
            Assert.True(off.Apply() && on.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, on.ResultPath);
            Assert.False(on.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        [Fact]
        public void AResultThatDiffersWhereTheInputDecides_IsRefused()
        {
            // an arched sheet: its hole fill lies on the sheet, so the resolve lacks the space under the arch
            DMesh3 input = Sheet(20, 8, (s) => new Vector2d(4 * s, Math.Sin(Math.PI * s)), 2);
            var off = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48 };
            var on = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48, ResolveOpenInputs = true };
            Assert.True(off.Apply() && on.Apply());
            Assert.False(on.ResolvedOpenInput);
            Assert.Equal(off.ResultPath, on.ResultPath);
            Assert.Equal(off.ExactResolveReason, on.ExactResolveReason);
            Assert.Equal("", Invariance.Difference(off.Mesh, on.Mesh));
        }

        [Fact]
        public void TheVolumeCheck_JudgesOnlyWhereTheWindingNumberDecides()
        {
            DMesh3 box = Box(0, 1);
            var open = new DMesh3(box);
            open.RemoveTriangle(0);
            open.RemoveTriangle(1);
            open = new DMesh3(open, true);
            // the missing side closed by a pyramid 0.3 deep: 5 % of the volume less than with a flat cap, all of it where the winding number of the open box is above 1/4 and below 3/4
            var dented = new DMesh3(open);
            Vector3d side = Vector3d.Zero;
            foreach (int v in box.GetTriangle(0).array) side += box.GetVertex(v);
            foreach (int v in box.GetTriangle(1).array) side += box.GetVertex(v);
            int k = side.MaxAbs == Math.Abs(side.x) ? 0 : side.MaxAbs == Math.Abs(side.y) ? 1 : 2;
            var apex = Vector3d.Zero;
            apex[k] = 0.7 * Math.Sign(side[k]);
            int top = dented.AppendVertex(apex);
            foreach (int e in System.Linq.Enumerable.ToArray(System.Linq.Enumerable.Where(open.EdgeIndices(), open.IsBoundaryEdge))) {
                Index2i ev = open.GetOrientedBoundaryEdgeV(e);
                dented.AppendTriangle(ev.b, ev.a, top);
            }
            Assert.True(dented.IsClosed());
            Assert.Equal(7.6, Invariance.Volume(dented), 9);
            foreach (double scale in new[] { 1.0, Math.Pow(2, 350), Math.Pow(2, -350) }) {
                MeshRepairMetrics.SolidReference At(DMesh3 m)
                {
                    var s = new DMesh3(m);
                    MeshTransforms.Scale(s, scale);
                    return Solid(s);
                }
                double iou;
                Assert.False(MeshRepairMetrics.VolumeIoUAtLeast(At(open), At(dented), 0.99, out iou));
                Assert.True(MeshRepairMetrics.DecidedVolumeIoUAtLeast(At(open).Nonzero(), At(dented), 0.99, out iou));
                Assert.InRange(iou, 0.99, 1);
                Assert.True(MeshRepairMetrics.DecidedVolumeIoUAtLeast(At(open).Nonzero(), At(box), 0.99, out iou));
                Assert.InRange(iou, 0.99, 1);
                // too much and too little space where it does decide
                Assert.False(MeshRepairMetrics.DecidedVolumeIoUAtLeast(At(open).Nonzero(), At(Joined(box, Box(4, 0.5))), 0.99, out iou));
                Assert.False(MeshRepairMetrics.DecidedVolumeIoUAtLeast(At(Joined(open, Box(4, 0.5))).Nonzero(), At(box), 0.99, out iou));
                // a closed mesh decides everywhere: 0.95 of the edge is 0.857 of the volume
                Assert.False(MeshRepairMetrics.DecidedVolumeIoUAtLeast(At(box).Nonzero(), At(Box(0, 0.95)), 0.99, out iou));
                // an inside-out part is solid
                Assert.True(MeshRepairMetrics.DecidedVolumeIoUAtLeast(At(Joined(box, Reversed(Box(4, 1)))).Nonzero(), At(Joined(box, Box(4, 1))), 0.99, out iou));
                Assert.False(MeshRepairMetrics.DecidedVolumeIoUAtLeast(At(Joined(box, Reversed(Box(4, 1)))).Nonzero(), At(box), 0.99, out iou));
                // (and in the check of all points)
                Assert.True(MeshRepairMetrics.VolumeIoUAtLeast(At(Joined(box, Reversed(Box(4, 1)))).Nonzero(), At(Joined(box, Box(4, 1))), 0.99, out iou));
            }
        }

        [Fact]
        public void WithTheNonzeroRule_AnInsideOutPartIsAPart_AndACavityACavity()
        {
            DMesh3 big = Box(0, 1), small = Box(4, 0.1);
            MeshRepairMetrics.SolidReference twoParts = Solid(Joined(big, Reversed(Box(4, 0.1)))), hollow = Solid(Joined(big, Reversed(Box(0, 0.1))));
            // the small part is 0.1 % of the volume: only the check of the parts sees it
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(twoParts, Solid(big)));
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(twoParts.Nonzero(), Solid(big)));
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(twoParts.Nonzero(), Solid(Joined(big, small))));
            Assert.True(MeshRepairMetrics.LosesAPartOrCavity(hollow.Nonzero(), Solid(big)));
            Assert.False(MeshRepairMetrics.LosesAPartOrCavity(hollow.Nonzero(), hollow));
            Assert.False(hollow.Nonzero().Inside(Vector3d.Zero));
            Assert.True(twoParts.Nonzero().Inside(new Vector3d(4, 0, 0)));
            Assert.False(twoParts.Inside(new Vector3d(4, 0, 0)));
        }

        [Fact]
        public void TheCheckOfTheResult_ReadsTheInputWithTheNonzeroRule()
        {
            DMesh3 big = Box(0, 1), hollow = Joined(big, Reversed(Box(0, 0.1)));
            string Check(DMesh3 input, DMesh3 result, out double iou) => new MeshRobustRepair(new DMesh3(input)).open_volume_check(input, result, out iou);
            Assert.Equal("", Check(big, big, out double same));
            Assert.InRange(same, 0.99, 1);
            Assert.Equal("volume differs from the input", Check(big, Box(0, 0.95), out double less));
            Assert.InRange(less, 0.7, 0.9);
            // 0.1 % of the volume each: the volume agrees, the part and the cavity decide
            Assert.Equal("parts of the input lost", Check(Joined(big, Box(4, 0.1)), big, out _));
            Assert.Equal("parts of the input lost", Check(hollow, big, out _));
            Assert.Equal("", Check(hollow, hollow, out _));
            // a sheet has no solid, so nothing agrees with it
            Assert.Equal("volume differs from the input", Check(Sheet(4, 4, (x) => new Vector2d(x, 0.3 * Math.Sin(Math.PI * x)), 1), Box(0, 0.1), out _));
        }

        [Fact]
        public void AFillThatCavesIntoEitherLobe_IsRefused()
        {
            // a lobe as a closed prism from y = near to 3
            DMesh3 Lobe(int from, double near)
            {
                int n = Sections / 2;
                DMesh3 m = Sheet(n, 1, (s) => Eight((from + n * s) / Sections), 3 - near);
                MeshTransforms.Translate(m, 0, near, 0);
                var mid = Vector3d.Zero;
                for (int i = 0; i <= n; ++i)
                    mid += m.GetVertex(2 * i) / (n + 1);
                m.AppendTriangle(2 * n, 0, 1);
                m.AppendTriangle(2 * n, 1, 2 * n + 1);
                int a = m.AppendVertex(mid), b = m.AppendVertex(new Vector3d(mid.x, 3, mid.z));
                foreach (int e in System.Linq.Enumerable.ToArray(System.Linq.Enumerable.Where(m.EdgeIndices(), m.IsBoundaryEdge))) {
                    Index2i ev = m.GetOrientedBoundaryEdgeV(e);
                    m.AppendTriangle(ev.b, ev.a, ev.a % 2 == 0 ? a : b);
                }
                Assert.True(m.IsClosed());
                return Invariance.Volume(m) < 0 ? Reversed(m) : m;
            }
            // the figure eight is open at y = 0: a lobe that starts at 0.3 only lacks 5 % of the solid, where the winding number does not decide (either sign)
            string Check(double first, double second) => new MeshRobustRepair(FigureEight()).open_volume_check(FigureEight(), Joined(Lobe(0, first), Lobe(Sections / 2, second)), out _);
            Assert.Equal("", Check(0, 0));
            Assert.Equal("volume differs from the input", Check(0.3, 0));
            Assert.Equal("volume differs from the input", Check(0, 0.3));
        }

        [Fact]
        public void AHoleFillThatCavesIn_IsRefused_OneThatBulgesOutIsNot()
        {
            // a box without its lid, closed by a pyramid with the tip below or above the hole. A flat lid is the true one
            DMesh3 box = Box(0, 1);
            int[] lid = System.Linq.Enumerable.ToArray(System.Linq.Enumerable.Where(box.TriangleIndices(), t => box.GetTriNormal(t).z > 0.9));
            var open = new DMesh3(box);
            foreach (int t in lid) open.RemoveTriangle(t);
            open = new DMesh3(open, true);
            DMesh3 Closed(double tip)
            {
                var m = new DMesh3(open);
                int top = m.AppendVertex(new Vector3d(0, 0, 1 + tip));
                foreach (int e in System.Linq.Enumerable.ToArray(System.Linq.Enumerable.Where(open.EdgeIndices(), open.IsBoundaryEdge))) {
                    Index2i ev = open.GetOrientedBoundaryEdgeV(e);
                    m.AppendTriangle(ev.b, ev.a, top);
                }
                Assert.True(m.IsClosed());
                return m;
            }
            // (the pyramid has 1/6 of its height as share of the volume)
            Assert.InRange(MeshRepairMetrics.MaxCutShare, 0.02, 0.04);
            foreach (double scale in new[] { 1.0, Math.Pow(2, 530), Math.Pow(2, -530) }) {
                bool Cuts(double tip)
                {
                    DMesh3 r = Closed(tip), o = new DMesh3(open);
                    MeshTransforms.Scale(r, scale);
                    MeshTransforms.Scale(o, scale);
                    return MeshRepairMetrics.CutsIntoTheSolid(Solid(o).Nonzero(), Solid(r));
                }
                Assert.False(Cuts(0));
                Assert.False(Cuts(0.3));
                Assert.False(Cuts(-0.08));
                Assert.True(Cuts(-0.3));
            }
            string Check(DMesh3 result) => new MeshRobustRepair(new DMesh3(open)).open_volume_check(open, result, out _);
            // an input without a solid decides nothing
            Assert.True(MeshRepairMetrics.CutsIntoTheSolid(Solid(Sheet(1, 1, (x) => new Vector2d(x, 0.1 * x), 1)).Nonzero(), Solid(box)));
            Assert.Equal("", Check(Closed(0)));
            Assert.Equal("", Check(Closed(0.3)));
            Assert.Equal("volume differs from the input", Check(Closed(-0.3)));
        }

        // the figure eight and, apart from it, a flat sheet: the resolve of both drops the sheet (it has no volume), which Apply() refuses at its end
        static DMesh3 FigureEightAndSheet()
        {
            return Joined(FigureEight(), Sheet(4, 4, (s) => new Vector2d(8 + 2 * s, 0), 2));
        }

        [Fact]
        public void AResultThatTheFinalCheckWouldRefuse_LeavesTheFallbackItsTurn()
        {
            // (with the option as without it a fallback keeps both: here the repair of each part alone, so the flag is that of a part)
            foreach (bool on in new[] { false, true }) {
                var r = new MeshRobustRepair(FigureEightAndSheet()) { ResolveOpenInputs = on, SolidifyResolution = 16, WrapRelativeAlpha = 10, MaxLostSurfaceShare = 1 };
                Assert.True(r.Apply(), on + " " + r.ResultReason);
                AssertClean(r);
                Assert.True(r.Mesh.CachedBounds.Min.x < 1 && r.Mesh.CachedBounds.Max.x > 9.5, on + " " + r.Mesh.CachedBounds);
                Assert.True(r.ClusterCount > 1);
                Assert.Equal(on, r.ResolvedOpenInput);
            }
        }

        [Fact]
        public void ARefusedResult_LeavesTheOutputsOfTheAttemptsBefore()
        {
            // (the scene above as a whole, without the repair by clusters: everything the caller sees is that without the option)
            MeshRobustRepair Run(bool on)
            {
                var r = new MeshRobustRepair(FigureEightAndSheet()) { WrapInput = MeshRobustRepair.InputWraps.None, ResolveOpenInputs = on, SolidifyResolution = 16, WrapRelativeAlpha = 10, NoClusterRepair = true };
                r.Apply();
                return r;
            }
            MeshRobustRepair with = Run(true), without = Run(false);
            Assert.False(with.ResolvedOpenInput);
            Assert.Equal(without.ResultPath, with.ResultPath);
            Assert.Equal(without.ResultReason, with.ResultReason);
            Assert.Equal(without.ExactResolveReason, with.ExactResolveReason);
            // (the diagnostics of the attempt before, not of the refused one)
            Assert.NotNull(without.ExactResolveRounding);
            foreach (System.Reflection.FieldInfo f in typeof(MeshRoundingRepair).GetFields())
                if (f.FieldType == typeof(int) || f.FieldType == typeof(long) || f.FieldType == typeof(bool))
                    Assert.Equal(f.Name + " " + f.GetValue(without.ExactResolveRounding), f.Name + " " + f.GetValue(with.ExactResolveRounding));
            Assert.Equal(without.RepairVolumeIoU, with.RepairVolumeIoU);
            Assert.Equal(without.ThinComponentsRemoved, with.ThinComponentsRemoved);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        [Fact]
        public void ARepairStageThatRuinsThePart_LeavesTheInputToResolve()
        {
            // the figure eight closed (its two ends and the cut at the crossing) and a repair stage that returns something else: the input itself is resolved
            DMesh3 input = FigureEight();
            int[] ends = { input.AppendVertex(Vector3d.Zero), input.AppendVertex(new Vector3d(0, 3, 0)) };
            for (int end = 0; end < 2; ++end)
                foreach (int e in System.Linq.Enumerable.ToArray(System.Linq.Enumerable.Where(input.EdgeIndices(), input.IsBoundaryEdge))) {
                    Index2i ev = input.GetOrientedBoundaryEdgeV(e);
                    if (Math.Abs(input.GetVertex(ev.a).y - 3 * end) < 1e-9 && Math.Abs(input.GetVertex(ev.b).y - 3 * end) < 1e-9)
                        input.AppendTriangle(ev.b, ev.a, ends[end]);
                }
            foreach (EdgeLoop loop in System.Linq.Enumerable.ToArray(new MeshBoundaryLoops(input)))
                Assert.True(new SimpleHoleFiller(input, loop).Fill());
            Assert.True(input.IsClosed());
            var r = new MeshRobustRepair(input) { ResolveOpenInputs = true, RepairF = (m) => Box(0, 0.1) };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ResolvedOpenInput && r.UsedInput, r.ResultPath + " " + r.ExactResolveReason);
            Assert.InRange(Invariance.Volume(r.Mesh), 1.98 * LobeVolume(), 2.02 * LobeVolume());
            var kept = new MeshRobustRepair(FigureEight()) { ResolveOpenInputs = true };
            Assert.True(kept.Apply() && kept.ResolvedOpenInput);
            Assert.False(kept.UsedInput);
        }

        [Fact]
        public void WithTheInputAsGiven_TheCheckReadsItToo()
        {
            var r = new MeshRobustRepair(FigureEight()) { ResolveOpenInputs = true, RawInputReference = true };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ResolvedOpenInput);
            Assert.InRange(Invariance.Volume(r.Mesh), 1.995 * LobeVolume(), 2.005 * LobeVolume());
        }

        [Fact]
        public void WithoutTheResolveOrItsVolumeCheck_TheOptionDoesNothing()
        {
            foreach (bool resolve in new[] { false, true }) {
                MeshRobustRepair Run(bool on)
                {
                    var r = new MeshRobustRepair(FigureEight()) { WrapInput = MeshRobustRepair.InputWraps.None, ResolveOpenInputs = on, ExactResolve = resolve, MinVolumeIoU = resolve ? 0 : 0.99, SolidifyResolution = 16 };
                    r.Apply();
                    return r;
                }
                MeshRobustRepair with = Run(true), without = Run(false);
                Assert.False(with.ResolvedOpenInput);
                Assert.Equal(without.ResultPath, with.ResultPath);
                Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
            }
        }

        // a large box and, reaching 0.1 into it, the figure eight, its lobe away from the box larger by the factor scale. Each lobe is below 0.1 % of the volume: every volume
        // check passes without it
        static DMesh3 BoxAndFigureEight(double scale)
        {
            return Joined(Box(13.9, 12), Sheet(Sections, 2, (s) => Eight(s) * (Eight(s).x > 0 ? 1 : scale), 3));
        }

        [Theory]
        [InlineData(1.2)]
        [InlineData(1.0)]       // (two equal lobes: their volumes cancel, and the resolve without the option drops the whole part as one without volume)
        public void AnAcceptedResultThatLostSurface_IsReplacedByTheOneThatKeepsIt(double scale)
        {
            double[] volume = new double[2], lost = new double[2];
            foreach (bool on in new[] { false, true }) {
                var r = new MeshRobustRepair(BoxAndFigureEight(scale)) { ResolveOpenInputs = on, MeasureLostArea = true, PassThroughCleanParts = false };
                Assert.True(r.Apply(), r.ResultReason);
                AssertClean(r);
                Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, r.ResultPath);
                Assert.Equal(on, r.ResolvedOpenInput);
                int i = on ? 1 : 0;
                volume[i] = (MeshMeasurements.VolumeArea(r.Mesh, r.Mesh.TriangleIndices(), r.Mesh.GetVertex).x - 24.0 * 24 * 24) / LobeVolume();
                lost[i] = r.LostOutsideShare;
            }
            // (without the option at most the larger lobe, with it both, but for the tip inside the box)
            Assert.InRange(volume[0], -1e-9, scale * scale * 1.01);
            Assert.InRange(volume[1] / (1 + scale * scale), 0.95, 1.01);
            Assert.True(lost[0] > MeshRobustRepair.OpenLostShare && lost[1] < 0.1 * lost[0], lost[0] + " " + lost[1]);
        }

        [Fact]
        public void AFlatSheetThatSticksOut_IsDroppedByBothRules()
        {
            // a double-sided flat sheet that sticks out of the box, exactly flat and turned (a sliver of a few units in the last place): no fin at the box, and a resolve
            // that lacks as much as the first does not replace it
            DMesh3 sheet = Sheet(4, 4, (s) => new Vector2d(24 + 4 * s, 5), 2), both = Joined(sheet, Reversed(new DMesh3(sheet)));
            Assert.True(new MergeCoincidentEdges(both).Apply());
            foreach (double angle in new[] { 0, 17.0 }) {
                DMesh3 Turned(DMesh3 m)
                {
                    var c = new DMesh3(m);
                    MeshTransforms.Rotate(c, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, angle));
                    return c;
                }
                MeshRobustRepair Run(DMesh3 m)
                {
                    var r = new MeshRobustRepair(Turned(m)) { ResolveOpenInputs = true, PassThroughCleanParts = false, MeasureLostArea = true };
                    Assert.True(r.Apply(), r.ResultReason);
                    AssertClean(r);
                    return r;
                }
                MeshRobustRepair alone = Run(BoxAndFigureEight(1.2)), with = Run(Joined(BoxAndFigureEight(1.2), both));
                Assert.True(with.ResolvedOpenInput && alone.ResolvedOpenInput);
                Assert.True(with.LostOutsideShare > MeshRobustRepair.OpenLostShare);
                Assert.Equal(Invariance.Volume(alone.Mesh), Invariance.Volume(with.Mesh), 6);
                Assert.Equal(alone.Mesh.CachedBounds.Max.x, with.Mesh.CachedBounds.Max.x, 6);
                DMesh3 open = Box(13.9, 12);
                open.RemoveTriangle(0);
                MeshRobustRepair box = Run(Joined(open, Box(1, 1), both));
                Assert.True(box.LostOutsideShare > MeshRobustRepair.OpenLostShare);
                Assert.False(box.ResolvedOpenInput);
            }
        }

        [Fact]
        public void InEveryFrame_TheSurfaceIsKept()
        {
            DMesh3 input = BoxAndFigureEight(1.2), first = null;
            foreach (Similarity sim in Similarity.All()) {
                var r = new MeshRobustRepair(Invariance.Transformed(input, sim)) { ResolveOpenInputs = true, PassThroughCleanParts = false };
                Assert.True(r.Apply(), sim.Name + ": " + r.ResultReason);
                Assert.True(r.ResolvedOpenInput, sim.Name + ": " + r.ResultPath);
                AssertClean(r);
                DMesh3 back = Invariance.MappedBack(r.Mesh, sim);
                Assert.InRange((Invariance.Volume(back) - 24.0 * 24 * 24) / LobeVolume() / 2.44, 0.95, 1.01);
                if (sim.IsExact) {
                    first = first ?? back;
                    Assert.Equal("", Invariance.Difference(first, back));
                }
            }
        }

        [Fact]
        public void AnAcceptedResultThatKeepsTheSurface_StaysAsItIs()
        {
            // (an open box and two that overlap: nothing outside is lost)
            DMesh3 input = Joined(Box(30, 12), Box(0, 1), Box(1, 1));
            foreach (int t in input.TriangleIndices()) {
                input.RemoveTriangle(t);
                break;
            }
            var without = new MeshRobustRepair(new DMesh3(input));
            var with = new MeshRobustRepair(new DMesh3(input)) { ResolveOpenInputs = true };
            Assert.True(without.Apply() && with.Apply());
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, with.ResultPath);
            Assert.False(with.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        static DMesh3 Bar(double x, double y, double z, double hx, double hy, double hz, bool inward)
        {
            DMesh3 m = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(x, y, z), new Vector3d(hx, hy, hz)) }.Generate().MakeDMesh();
            return inward ? Reversed(m) : m;
        }

        // a box of volume 8 with reversed boxes that overlap each other or its faces: where two overlap the sum of the winding numbers is -1, and the space is empty
        static DMesh3 BoxWith(string cavities, bool open, out double volume)
        {
            DMesh3 box = Box(0, 1);
            if (open)
                box.RemoveTriangle(0);
            DMesh3 a = Bar(0, 0, 0, 0.4, 0.4, 0.4, true);
            switch (cavities) {
                case "twice": volume = 8 - (2 * 0.512 - 0.75 * 0.77 * 0.78); return Joined(box, a, Bar(0.05, 0.03, 0.02, 0.4, 0.4, 0.4, true));
                case "crossing": volume = 8 - (2 * 0.512 - 0.5 * 0.7 * 0.8); return Joined(box, a, Bar(0.3, 0.1, 0, 0.4, 0.4, 0.4, true));
                case "drill": volume = 8 - 0.6 * 0.6 * 2; return Joined(box, Bar(0, 0, 0, 0.3, 0.3, 1.5, true));
                default: volume = 8 - 0.4 * 0.4 * 0.6; return Joined(box, Bar(0, 0, 0.8, 0.2, 0.2, 0.4, true));
            }
        }

        [Theory]
        [InlineData("twice", false)]
        [InlineData("crossing", false)]
        [InlineData("crossing", true)]
        [InlineData("drill", false)]
        [InlineData("out of a face", false)]
        public void CavitiesThatOverlap_StayEmpty(string cavities, bool open)
        {
            DMesh3 input = BoxWith(cavities, open, out double volume);
            MeshRobustRepair without = new MeshRobustRepair(new DMesh3(input)), with = new MeshRobustRepair(new DMesh3(input)) { ResolveOpenInputs = true };
            Assert.True(without.Apply() && with.Apply());
            AssertClean(with);
            Assert.Equal(volume, Invariance.Volume(with.Mesh), 9);
            Assert.False(with.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
            // the check of the result: the right one passes, one with the overlap filled does not
            string Check(DMesh3 result) => new MeshRobustRepair(new DMesh3(input)).open_volume_check(input, result, out _);
            Assert.Equal("", Check(with.Mesh));
            if (cavities == "crossing")
                Assert.NotEqual("", Check(Joined(with.Mesh, Bar(0.15, 0.05, 0, 0.24, 0.34, 0.39, false))));
        }

        [Fact]
        public void ACavityThatCrossesItself_IsEmptyInBothLobes_ABodyBesideIsKept()
        {
            // (the sum of the winding numbers is 0 in one lobe and 2 in the other)
            DMesh3 eight = FigureEight();
            MeshTransforms.Scale(eight, 0.3);
            Assert.True(new MeshAutoRepair(eight).Apply());
            DMesh3 turned = Reversed(new DMesh3(eight));
            foreach (DMesh3 wall in new[] { eight, turned }) {
                DMesh3 input = Joined(Box(0, 1), wall, Box(4, 0.5));
                var tree = new DMeshAABBTree3(input, true);
                var signs = MeshRobustRepairPartSigns.Judge(input, tree);
                Assert.Equal(new[] { 1, 1, -1 }, System.Linq.Enumerable.Select(signs, x => x.Sign));
                Assert.Equal(new[] { false, false, true }, System.Linq.Enumerable.Select(signs, x => x.RunsBothWays));
                MeshRepairMetrics.SolidReference solid = Solid(input).Nonzero();
                foreach (double x in new[] { -0.4, 0.4 }) {
                    Assert.False(solid.Inside(new Vector3d(x, 0.45, 0.01)));
                    Assert.False(solid.Inside(new Vector3d(4, 0.9, x)));
                }
                Assert.True(solid.Inside(new Vector3d(0, -0.5, 0)) && solid.Inside(new Vector3d(4, 0, 0)));
            }
        }

        [Fact]
        public void ASecondResolveThatKeepsTooLittleMore_LeavesResultAndOutputsAsTheyWere()
        {
            // the figure eight is about a third of the lost surface, two double sheets are the rest, which no resolve keeps
            DMesh3 sheet = Sheet(4, 4, (s) => new Vector2d(24 + 6 * s, 5), 6), both = Joined(sheet, Reversed(new DMesh3(sheet)));
            Assert.True(new MergeCoincidentEdges(both).Apply());
            DMesh3 input = Joined(BoxAndFigureEight(1.2), both);
            MeshRobustRepair Run(bool on, DMesh3 m)
            {
                var r = new MeshRobustRepair(new DMesh3(m)) { ResolveOpenInputs = on, PassThroughCleanParts = false, MeasureLostArea = true };
                Assert.True(r.Apply(), r.ResultReason);
                AssertClean(r);
                return r;
            }
            MeshRobustRepair with = Run(true, input), without = Run(false, input), alone = Run(false, BoxAndFigureEight(1.2));
            Assert.InRange(1 - alone.LostOutsideArea / without.LostOutsideArea, 0.5, 0.9);
            Assert.False(with.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
            Assert.True(without.ThinComponentsRemoved > 0 && without.ThinComponentsArea > 0);
            Assert.Equal(without.ThinComponentsRemoved, with.ThinComponentsRemoved);
            Assert.Equal(without.ThinComponentsArea, with.ThinComponentsArea);
            Assert.Equal(without.TopologyChanged, with.TopologyChanged);
            Assert.False(double.IsNaN(without.GenusBefore) || double.IsNaN(without.GenusAfter));
            Assert.Equal(without.GenusBefore, with.GenusBefore);
            Assert.Equal(without.GenusAfter, with.GenusAfter);
        }

        // a closed ring whose section crosses itself twice: the two outer lobes have winding number 1, the one between them -1
        static DMesh3 RingOfThreeLobes(double cx, double radius)
        {
            const int n = 24, k = 16;
            var m = new DMesh3();
            for (int a = 0; a < k; ++a)
                for (int i = 0; i < n; ++i) {
                    double t = 2 * Math.PI * (i + 0.5) / n, u = 2 * Math.PI * a / k, r = radius + 3 * Math.Cos(t) * Math.Abs(Math.Cos(t));
                    m.AppendVertex(new Vector3d(cx + r * Math.Cos(u), r * Math.Sin(u), 1.5 * Math.Sin(3 * t)));
                }
            for (int a = 0; a < k; ++a)
                for (int i = 0; i < n; ++i) {
                    int p = a * n + i, q = a * n + (i + 1) % n, r = ((a + 1) % k) * n + i, w = ((a + 1) % k) * n + (i + 1) % n;
                    m.AppendTriangle(p, q, w);
                    m.AppendTriangle(p, w, r);
                }
            return Invariance.Volume(m) < 0 ? Reversed(m) : m;
        }

        [Fact]
        public void ASecondResolveThatIsRefused_LeavesTopologyAndSeparationAsTheyWere()
        {
            // the first resolve keeps two rings of the three, drops the double sheet and separates two boxes that touch at a corner; the second would keep all three rings, which is not enough
            DMesh3 sheet = Sheet(4, 4, (s) => new Vector2d(60 + 12 * s, 5), 12), both = Joined(sheet, Reversed(new DMesh3(sheet)));
            Assert.True(new MergeCoincidentEdges(both).Apply());
            DMesh3 input = Joined(Box(13.9, 12), RingOfThreeLobes(40, 6), both, Bar(80, 0, 0, 1, 1, 1, false), Bar(82, 2, 2, 1, 1, 1, false));
            MeshRobustRepair Run(bool on)
            {
                var r = new MeshRobustRepair(new DMesh3(input)) { WrapInput = MeshRobustRepair.InputWraps.None, ResolveOpenInputs = on, PassThroughCleanParts = false };
                r.Apply();
                return r;
            }
            MeshRobustRepair with = Run(true), without = Run(false);
            Assert.True(with.ExactResolveRoundsUsed > without.ExactResolveRoundsUsed, "resolved again");
            Assert.False(with.ResolvedOpenInput);
            Assert.True(without.TopologyChanged);
            Assert.Equal(2, without.GenusAfter);
            Assert.NotNull(without.SeparatedRounding);
            Assert.Equal(without.TopologyChanged, with.TopologyChanged);
            Assert.Equal(without.GenusBefore, with.GenusBefore);
            Assert.Equal(without.GenusAfter, with.GenusAfter);
            // (that of the first resolve, without the third ring)
            Assert.Equal(Invariance.Volume(without.SeparatedRounding.Mesh), Invariance.Volume(with.SeparatedRounding.Mesh));
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        [Fact]
        public void AFarPartOfWhichHalfIsLost_RefusesTheSecondResolve()
        {
            // far apart, with a tiny triangle: Apply() asks the check for lost far parts at its end. The repair stage leaves about half of the small box, which the
            // checks of the volume accept
            DMesh3 part = Bar(20000, 0, 0, 0.2, 0.2, 0.2, false);
            Index3i tri = part.GetTriangle(0);
            Vector3d a = part.GetVertex(tri.a), b = part.GetVertex(tri.b), c = part.GetVertex(tri.c);
            Assert.Equal(MeshResult.Ok, part.PokeTriangle(0, out DMesh3.PokeTriangleInfo poke));
            part.SetVertex(poke.new_vid, a + 5e-4 * (b - a).Normalized + 1e-3 * (c - a).Normalized);
            DMesh3 input = Joined(FigureEight(), part);
            foreach (double kept in new[] { 0.53, 1.0 }) {
                var r = new MeshRobustRepair(new DMesh3(input)) { ResolveOpenInputs = true, NoClusterRepair = true, SolidifyResolution = 16, WrapRelativeAlpha = 10 };
                r.RepairF = (m) => {
                    DMesh3 eight = FigureEight();
                    new MeshAutoRepair(eight).Apply();
                    DMesh3 repaired = Joined(eight, Bar(20000, 0.2 - 0.2 * kept, 0, 0.2, 0.2 * kept, 0.2, false));
                    MeshTransforms.Scale(repaired, m.CachedBounds.Width / input.CachedBounds.Width);
                    return repaired;
                };
                Assert.Equal(kept == 1, r.Apply());
                Assert.Equal(kept == 1, r.ResolvedOpenInput);
                Assert.True(r.LostPartCallsRun > 0);
                // (refused here, not by Apply() at its end: the fallbacks had their turn)
                Assert.Equal(kept == 1, r.Solidify == null);
            }
        }

        [Fact]
        public void ALossBelowTheLimit_IsLeftAlone()
        {
            DMesh3 small = FigureEight();
            MeshTransforms.Scale(small, 0.2);
            MeshTransforms.Translate(small, new Vector3d(1.6, 0, 0));
            DMesh3 input = Joined(Box(13.9, 12), small);
            var without = new MeshRobustRepair(new DMesh3(input)) { PassThroughCleanParts = false, MeasureLostArea = true };
            var with = new MeshRobustRepair(new DMesh3(input)) { PassThroughCleanParts = false, ResolveOpenInputs = true };
            Assert.True(without.Apply() && with.Apply());
            Assert.InRange(without.LostOutsideShare, 1e-5, MeshRobustRepair.OpenLostShare);
            Assert.False(with.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(without.Mesh, with.Mesh));
        }

        [Fact]
        public void WithTheInputAsGiven_TheReadingOfTheLibraryDoesNotCount()
        {
            // the figure eight as loose triangles: as given it has no part that runs both ways, so a result with both lobes does not agree with it; the library's reading welds it
            DMesh3 eight = FigureEight(), loose = new DMesh3();
            foreach (int t in eight.TriangleIndices()) {
                Index3i tri = eight.GetTriangle(t);
                int a = loose.AppendVertex(eight.GetVertex(tri.a)), b = loose.AppendVertex(eight.GetVertex(tri.b)), c = loose.AppendVertex(eight.GetVertex(tri.c));
                loose.AppendTriangle(a, b, c);
            }
            foreach (bool asGiven in new[] { false, true }) {
                var r = new MeshRobustRepair(new DMesh3(loose)) { WrapInput = MeshRobustRepair.InputWraps.None, ResolveOpenInputs = true, RawInputReference = asGiven, SolidifyResolution = 16, WrapRelativeAlpha = 10 };
                r.Apply();
                Assert.Equal(asGiven == false, r.ResolvedOpenInput);
            }
        }

        [Fact]
        public void BesideAPartThatIsKept_CavitiesStayEmpty()
        {
            // the scene of a lost figure eight, and in the box two cavities that overlap and one that crosses itself: the resolve that replaces the first one leaves all of them empty
            DMesh3 cavity = FigureEight();
            Assert.True(new MeshAutoRepair(cavity).Apply());
            MeshTransforms.Translate(cavity, new Vector3d(14, 4, 0));
            foreach (bool turned in new[] { false, true }) {
                DMesh3 input = Joined(BoxAndFigureEight(1.2), Bar(14, -5, 0, 0.5, 0.5, 0.5, true), Bar(14.8, -5, 0.1, 0.5, 0.5, 0.5, true), turned ? Reversed(new DMesh3(cavity)) : cavity);
                var r = new MeshRobustRepair(input) { ResolveOpenInputs = true, PassThroughCleanParts = false };
                Assert.True(r.Apply(), r.ResultReason);
                Assert.True(r.ResolvedOpenInput);
                AssertClean(r);
                double empty = 2 - 0.2 * 1 * 0.9 + 2 * LobeVolume();
                Assert.InRange((Invariance.Volume(r.Mesh) - 24.0 * 24 * 24 + empty) / LobeVolume() / 2.44, 0.9, 1.05);
                // (where the two cavities overlap)
                Assert.InRange(Math.Abs(new DMeshAABBTree3(r.Mesh, true).WindingNumber(new Vector3d(14.4, -5, 0.05))), 0, 0.1);
            }
        }

        [Fact]
        public void APartThatCrossesItselfInACavity_IsNotLost()
        {
            // by its place it lies in the solid once the cavity around it is left out: a sign -1 took it for a cavity, and both lobes were lost with a volume IoU of 1
            DMesh3 eight = Sheet(Sections, 2, (s) => { Vector2d p = Eight(s); return new Vector2d(p.x > 0 ? 1.5 * p.x : p.x, p.y); }, 3);
            DMesh3 input = Joined(Bar(0, 1.5, 0, 6, 6, 6, false), Bar(0, 1.5, 0, 4, 4, 4, true), eight);
            var r = new MeshRobustRepair(input) { ResolveOpenInputs = true, PassThroughCleanParts = false, SolidifyResolution = 48 };
            Assert.True(r.Apply(), r.ResultReason);
            AssertClean(r);
            var tree = new DMeshAABBTree3(r.Mesh, true);
            Assert.True(Math.Abs(tree.WindingNumber(new Vector3d(-1.3, 1.5, 0.05))) > 0.5 || Math.Abs(tree.WindingNumber(new Vector3d(2, 1.5, 0.05))) > 0.5, "both lobes are lost");
        }

        [Fact]
        public void APartThatCrossesItselfAndSticksOutOfABody_IsRefused()
        {
            // most of it lies in the body: with the sign -1 the body was hollow there
            DMesh3 eight = Sheet(Sections, 2, (s) => { Vector2d p = Eight(s); return new Vector2d(p.x > 0 ? 1.5 * p.x : p.x, p.y); }, 3);
            DMesh3 input = Joined(Bar(-3, 1.5, 0, 5, 5, 5, false), eight);
            var r = new MeshRobustRepair(new DMesh3(input)) { ResolveOpenInputs = true, PassThroughCleanParts = false, SolidifyResolution = 48 };
            var off = new MeshRobustRepair(new DMesh3(input)) { PassThroughCleanParts = false, SolidifyResolution = 48 };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(off.Apply(), off.ResultReason);
            // (refused: the result without the option)
            Assert.False(r.ResolvedOpenInput);
            Assert.Equal("", Invariance.Difference(off.Mesh, r.Mesh));
            Assert.True(new DMeshAABBTree3(r.Mesh, true).WindingNumber(new Vector3d(-1.3, 1.5, 0.05)) > 0.5);
        }

        [Fact]
        public void ABodyModelledInsideAnother_IsNoCavity()
        {
            DMesh3 input = Joined(Box(0, 1), Box(0, 0.3));
            Assert.All(MeshRobustRepairPartSigns.Judge(input, new DMeshAABBTree3(input, true)), p => Assert.True(p.Sign == 1 && p.RunsBothWays == false));
            Assert.True(Solid(input).Nonzero().Inside(new Vector3d(0.01, 0.02, 0.03)));
        }
    }
}
