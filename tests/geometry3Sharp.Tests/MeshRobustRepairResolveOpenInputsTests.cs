using System;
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
            var on = new MeshRobustRepair(new DMesh3(input)) { ResolveOpenInputs = true };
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
            }

            var off = new MeshRobustRepair(new DMesh3(input)) { SolidifyResolution = 48 };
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
    }
}
