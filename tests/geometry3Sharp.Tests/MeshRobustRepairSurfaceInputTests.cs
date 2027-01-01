using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.WrapInput (#3248): a file that is mostly surfaces without thickness becomes a marked solid around them; every other file is repaired as without the option </summary>
    public class MeshRobustRepairSurfaceInputTests
    {
        static DMesh3 Box(Vector3d c, Vector3d half) { return new TrivialBox3Generator() { Box = new Box3d(c, half) }.Generate().MakeDMesh(); }

        // an open sheet of waves over 10 x 10
        static DMesh3 Wavy()
        {
            const int n = 12;
            var m = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    m.AppendVertex(new Vector3d(10.0 * i / n, 10.0 * j / n, Math.Sin(i * .8) * Math.Cos(j * .6)));
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    int a = i * (n + 1) + j;
                    m.AppendTriangle(a, a + n + 1, a + 1);
                    m.AppendTriangle(a + 1, a + n + 1, a + n + 2);
                }
            return m;
        }

        // every triangle with its own corners, every third one turned
        static DMesh3 Loose(DMesh3 m)
        {
            var s = new DMesh3();
            foreach (int t in m.TriangleIndices()) {
                int a = s.AppendVertex(m.GetTriVertex(t, 0)), b = s.AppendVertex(m.GetTriVertex(t, 1)), c = s.AppendVertex(m.GetTriVertex(t, 2));
                if (t % 3 == 0)
                    s.AppendTriangle(a, c, b);
                else
                    s.AppendTriangle(a, b, c);
            }
            return s;
        }

        static DMesh3 SphereWithHole()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh();
            foreach (int t in m.TriangleIndices().Where(t => m.GetTriCentroid(t).z > 0.95).ToList())
                m.RemoveTriangle(t, true, false);
            Assert.False(m.IsClosed());
            return m;
        }

        static DMesh3 Plus(DMesh3 a, DMesh3 b)
        {
            var m = new DMesh3(a);
            MeshEditor.Append(m, b);
            return m;
        }

        // (alpha 1 % and offset 0.25 %, for the time of the tests; TheFineSetting_KeepsNarrowGapsOpen has the real ones)
        static MeshRobustRepair Coarse(MeshRobustRepair r)
        {
            r.SurfaceWrapAlpha = 0.01;
            r.SurfaceWrapOffset = 0.0025;
            return r;
        }

        static MeshRobustRepair Run(DMesh3 m, bool on = true, Action<MeshRobustRepair> configure = null)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { WrapInput = on ? MeshRobustRepair.InputWraps.SurfaceFiles : MeshRobustRepair.InputWraps.None };
            Coarse(r);
            configure?.Invoke(r);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.True(r.Mesh.IsClosed());
            Assert.Equal(on, r.WrapInput != MeshRobustRepair.InputWraps.None);      // (as the caller set it)
            return r;
        }

        static double Volume(DMesh3 m) { return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x; }

        static DMesh3 Moved(DMesh3 mesh, Similarity f)
        {
            var m = new DMesh3(mesh);
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, f.Apply(m.GetVertex(v)));
            return m;
        }

        static bool Thickened(MeshRobustRepair r) { return (r.ResultLosses & MeshRobustRepair.Losses.ThickenedSurface) != 0; }

        static string Bits(DMesh3 m, double scale = 1)
        {
            return string.Join(";", m.VertexIndices().Select(v => {
                Vector3d p = scale * m.GetVertex(v);
                return BitConverter.DoubleToInt64Bits(p.x) + "," + BitConverter.DoubleToInt64Bits(p.y) + "," + BitConverter.DoubleToInt64Bits(p.z);
            })) + "|" + string.Join(";", m.TriangleIndices().Select(t => m.GetTriangle(t).ToString()));
        }

        // all of the sheet is inside the result, and the result reaches no farther than its stated thickness
        static void AssertAround(DMesh3 sheet, MeshRobustRepair r)
        {
            double diagonal = sheet.GetBounds().DiagonalLength;
            Assert.InRange(r.UsedSurfaceThickness, 0.0024 * diagonal, 0.0026 * diagonal);
            var solid = new DMeshAABBTree3(r.Mesh, true);
            foreach (int t in sheet.TriangleIndices())
                Assert.True(solid.WindingNumber(sheet.GetTriCentroid(t)) > 0.5, "the sheet is not inside");
            var tree = new DMeshAABBTree3(sheet, true);
            double farthest = 0;
            foreach (Vector3d v in r.Mesh.Vertices()) {
                tree.FindNearestTriangle(v, out double d2);
                farthest = Math.Max(farthest, Math.Sqrt(d2));
            }
            Assert.InRange(farthest, 0.9 * r.UsedSurfaceThickness, 1.5 * r.UsedSurfaceThickness);
        }

        [Fact]
        public void OpenSheet_IsWrapped_AndMarked()
        {
            DMesh3 sheet = Wavy();
            var r = Run(sheet);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            Assert.True(r.UsedAlphaWrap);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, r.ResultLosses);
            Assert.InRange(r.SurfaceInputSolidShare, 0, 0.05);
            Assert.InRange(r.LostSurfaceShare, 0, 1e-9);
            AssertAround(sheet, r);
            // without the option the grid keeps places where the sheet happens to be read as a solid
            var off = Run(sheet, false, (x) => x.MaxLostSurfaceShare = 1);
            Assert.True(off.LostSurfaceShare > 0.2);
            Assert.True(Thickened(off) && off.ThickenedSurfaceShare > 0.01);       // (what it keeps are plates)
            Assert.Equal("", off.InputWrapReason);
            Assert.True(double.IsNaN(off.SurfaceInputSolidShare));
            Assert.Equal(0, off.UsedSurfaceThickness);
        }

        [Fact]
        public void LooseTriangles_TurnedBothWays_AreReadTheSame()
        {
            DMesh3 sheet = Wavy();
            var r = Run(Loose(sheet));
            Assert.True(Thickened(r));
            AssertAround(sheet, r);
            // a sheet stored twice, once per side, is still a sheet
            DMesh3 back = Wavy();
            back.ReverseOrientation();
            Assert.True(Thickened(Run(Plus(sheet, back))));
            // a closed box as loose triangles is a solid
            var box = Run(Loose(Box(Vector3d.Zero, new Vector3d(1, 2, 3))));
            Assert.False(Thickened(box));
            Assert.Equal(1, box.SurfaceInputSolidShare);
        }

        public static IEnumerable<object[]> Solids()
        {
            yield return new object[] { "closed", Box(Vector3d.Zero, new Vector3d(1, 2, 3)) };
            yield return new object[] { "with a hole", SphereWithHole() };
            yield return new object[] { "with a loose sheet", Plus(Box(Vector3d.Zero, new Vector3d(1, 1, 1)), Tilted()) };
            DMesh3 inward = SphereWithHole();
            inward.ReverseOrientation();
            yield return new object[] { "inside out", inward };
            yield return new object[] { "loose triangles of a solid", Loose(SphereWithHole()) };
        }

        static DMesh3 Tilted()
        {
            var m = new DMesh3();
            m.AppendVertex(new Vector3d(1.5, -1.5, -1)); m.AppendVertex(new Vector3d(4.5, -1.5, -.5)); m.AppendVertex(new Vector3d(4.5, 1.5, 0)); m.AppendVertex(new Vector3d(1.5, 1.5, .5));
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(0, 2, 3);
            return m;
        }

        [Theory]
        [MemberData(nameof(Solids), DisableDiscoveryEnumeration = true)]
        public void Solids_AreRepairedAsWithoutTheOption(string name, DMesh3 m)
        {
            var on = Coarse(new MeshRobustRepair(new DMesh3(m)) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles });
            var off = Coarse(new MeshRobustRepair(new DMesh3(m)));      // (the default: the grid thickens the loose sheet to a blob, so both take the wrap there)
            Assert.Equal(off.Apply(), on.Apply());
            Assert.True(name != "" && Bits(off.Mesh) == Bits(on.Mesh));
            Assert.Equal(off.ResultLosses, on.ResultLosses);
            Assert.Equal(off.ResultPath, on.ResultPath);
            Assert.Equal(name == "with a loose sheet" ? MeshRobustRepair.InputWrapFilledSpace : "", on.InputWrapReason);
            Assert.Equal(off.UsedSurfaceThickness, on.UsedSurfaceThickness);
            if (m.IsClosed())
                Assert.True(double.IsNaN(on.SurfaceInputSolidShare));
            else
                Assert.InRange(on.SurfaceInputSolidShare, name == "with a loose sheet" ? 0.55 : 0.9, name == "with a loose sheet" ? 0.8 : 1);
        }

        [Fact]
        public void TheOptionStaysOn_WhereTheSecondReadingIsTaken()
        {
            // a box with loose copies of a third of its triangles
            DMesh3 box = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 2, 2)), EdgeVertices = 4, NoSharedVertices = false }.Generate().MakeDMesh(), m = new DMesh3(box);
            Assert.True(Volume(box) > 0);
            foreach (int tid in box.TriangleIndices().Where(t => t % 3 == 2)) {
                Index3i t = box.GetTriangle(tid);
                m.AppendTriangle(m.AppendVertex(box.GetVertex(t.a)), m.AppendVertex(box.GetVertex(t.c)), m.AppendVertex(box.GetVertex(t.b)));
            }
            var r = Run(m, true, x => x.KeepRepeatsForTests = true);     // (dropped, they leave nothing to read twice)
            Assert.True(r.UsedFullReading);
            Assert.False(Thickened(r));
            Assert.Equal(1, r.SurfaceInputSolidShare);      // (a copy counts once)
        }

        [Fact]
        public void SheetsFarApart_AreNotBuried()
        {
            DMesh3 far = Wavy();
            MeshTransforms.Translate(far, new Vector3d(300, 0, 0));
            DMesh3 m = Plus(Wavy(), far);
            var on = Coarse(new MeshRobustRepair(new DMesh3(m)) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles });
            var off = new MeshRobustRepair(new DMesh3(m));
            Assert.Equal(off.Apply(), on.Apply());
            Assert.InRange(on.SurfaceInputSolidShare, 0, 0.05);
            Assert.Equal("", on.InputWrapReason);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        [Fact]
        public void SheetWithASmallSolid_KeepsBoth()
        {
            DMesh3 box = Box(new Vector3d(5, 5, 4), new Vector3d(1, 1, 1));
            var r = Run(Plus(Wavy(), box), true, c => { c.MeasureLostArea = true; c.MeasureAddedSurface = true; });
            Assert.True(Thickened(r));
            Assert.Equal(0, r.LostOutsideShare);
            Assert.InRange(r.AddedSurfaceShare, 0, 0.01);
            Assert.True(new DMeshAABBTree3(r.Mesh, true).WindingNumber(new Vector3d(5, 5, 4)) > 0.5, "the box stays full");
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void EveryFrame_GivesTheSameSolid(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            DMesh3 sheet = Wavy(), moved = Moved(sheet, f);
            MeshRobustRepair r = Run(sheet), q = Run(moved);
            Assert.True(Thickened(q));
            Assert.Equal(r.SurfaceInputSolidShare, q.SurfaceInputSolidShare, 2);
            // (the thickness is a share of the bounding box, which a turned frame makes larger)
            Assert.Equal(0.0025, q.UsedSurfaceThickness / moved.GetBounds().DiagonalLength, 4);
            double thicker = q.UsedSurfaceThickness / (f.Scale * r.UsedSurfaceThickness);
            Assert.InRange(Volume(q.Mesh) / (f.Scale * f.Scale * f.Scale * thicker) / Volume(r.Mesh), 0.9, 1.1);
            if (f == Similarity.Pow2Small || f == Similarity.Pow2Large) {
                Assert.Equal(Bits(r.Mesh, f.Scale), Bits(q.Mesh));
                Assert.Equal(r.SurfaceInputSolidShare, q.SurfaceInputSolidShare);
                Assert.Equal(r.UsedSurfaceThickness * f.Scale, q.UsedSurfaceThickness);
            }
        }

        [Fact]
        public void SecondApply_AndSerial_GiveTheSame()
        {
            DMesh3 sheet = Wavy();
            var r = Run(sheet);
            string bits = Bits(r.Mesh);
            // the same instance again, first with a solid between: nothing of the sheet stays in its outputs
            r.Mesh = SphereWithHole();
            Assert.True(r.Apply());
            Assert.False(Thickened(r));
            Assert.Equal(0, r.UsedSurfaceThickness);
            r.Mesh = new DMesh3(sheet);
            Assert.True(r.Apply());
            Assert.Equal(bits, Bits(r.Mesh));
            Assert.True(Thickened(r));
            double share = r.SurfaceInputSolidShare;
            bool parallel = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                var s = Run(sheet);
                Assert.Equal(bits, Bits(s.Mesh));
                Assert.Equal(share, s.SurfaceInputSolidShare);
            } finally {
                gParallel.SerialOnThisThread = parallel;
            }
        }

        [Fact]
        public void Cancelled_IsFalse()
        {
            int calls = 0;
            var r = Coarse(new MeshRobustRepair(Wavy()) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles, CancelF = () => ++calls > 0 });
            Assert.False(r.Apply());
            Assert.False(Thickened(r));
            Assert.Equal(0, r.UsedSurfaceThickness);
        }

        // the yes at every question in turn: never false with a finished wrap in the outputs
        [Fact]
        public void CancelledLate_IsNotAFinishedResultWithFalse()
        {
            DMesh3 sheet = FlatSheets(0.015);
            int asked = 0;
            Assert.True(Coarse(new MeshRobustRepair(new DMesh3(sheet)) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles, CancelF = () => { System.Threading.Interlocked.Increment(ref asked); return false; } }).Apply());
            int last = 0;
            foreach (int back in new[] { 0, 1, 2, 3, 4, 5, 8, 20 }) {
                int calls = 0;
                var r = Coarse(new MeshRobustRepair(new DMesh3(sheet)) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles, CancelF = () => System.Threading.Interlocked.Increment(ref calls) >= asked - back });
                bool ok = r.Apply();
                last += ok ? 1 : 0;
                Assert.Equal(ok, Thickened(r));
                Assert.Equal(ok, r.UsedSurfaceThickness > 0);
                Assert.Equal(ok, r.ResultPath != MeshRobustRepair.ResultPaths.None);
            }
            Assert.True(last > 0, "no yes came after the wrap was finished");
        }

        // two flat sheets of 1 x 1 side by side, the gap a share of the diagonal: alpha is a radius, so the gap closes up to twice alpha
        static DMesh3 FlatSheets(double gap, double width = 1)
        {
            var m = new DMesh3();
            foreach (double x in new[] { 0, 1 + gap * Math.Sqrt(4 + width * width) }) {
                int a = m.AppendVertex(new Vector3d(x, 0, 0)), b = m.AppendVertex(new Vector3d(x + 1, 0, 0)), c = m.AppendVertex(new Vector3d(x + 1, width, 0)), d = m.AppendVertex(new Vector3d(x, width, 0));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            return m;
        }
        [Theory]
        [InlineData(0.015, 1)]
        [InlineData(0.03, 2)]
        public void GapsUpToTwiceAlpha_Close(double gap, int parts)
        {
            var r = Run(FlatSheets(gap));
            Assert.True(Thickened(r));
            var components = new MeshConnectedComponents(r.Mesh);
            components.FindConnectedT();
            Assert.Equal(parts, components.Count);
        }

        // surface that cannot be seen from outside does not count: a cube with a small hole, full of sheets that face each other in pairs
        [Fact]
        public void SheetsInsideASolid_DoNotMakeItASurface()
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)), EdgeVertices = 9 }.Generate().MakeDMesh();
            m.RemoveTriangle(0, true, false);
            for (int i = 0; i < 12; ++i) {
                double z = -0.8 + 0.14 * i;
                int a = m.AppendVertex(new Vector3d(-.9, -.9, z)), b = m.AppendVertex(new Vector3d(.9, -.9, z)), c = m.AppendVertex(new Vector3d(.9, .9, z)), d = m.AppendVertex(new Vector3d(-.9, .9, z));
                m.AppendTriangle(a, i % 2 == 0 ? b : c, i % 2 == 0 ? c : b);
                m.AppendTriangle(a, i % 2 == 0 ? c : d, i % 2 == 0 ? d : c);
            }
            Assert.InRange(MeshRobustRepairSurfaceInput.SolidShare(m, null), 0.8, 1);
        }

        // the wrap lacks nothing, so RepairLostSurface has nothing to do and does not start
        [Fact]
        public void WithRepairLostSurface_TheWrapStays()
        {
            DMesh3 sheet = Wavy();
            var r = Run(sheet, true, c => c.RepairLostSurface = true);
            Assert.Equal(Bits(Run(sheet).Mesh), Bits(r.Mesh));
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, r.ResultLosses);
            Assert.DoesNotContain(r.PhaseMilliseconds.Keys, k => k.StartsWith("lost_surface"));
        }

        // four walls 1 thick around 10 x 10, a roof of two single sheets, no floor: mostly solid, and the repair loses the edges of the roof
        static DMesh3 House(double x = 0)
        {
            var m = new DMesh3();
            foreach (Vector3d[] b in new[] { new[] { new Vector3d(0, 0, 0), new Vector3d(10, 1, 5) }, new[] { new Vector3d(0, 9, 0), new Vector3d(10, 10, 5) },
                                             new[] { new Vector3d(0, 1, 0), new Vector3d(1, 9, 5) }, new[] { new Vector3d(9, 1, 0), new Vector3d(10, 9, 5) } })
                MeshEditor.Append(m, Box(0.5 * (b[0] + b[1]) + x * Vector3d.AxisX, 0.5 * (b[1] - b[0])));
            foreach (double y in new[] { 0, 10 }) {
                int a = m.AppendVertex(new Vector3d(x, y, 5)), b = m.AppendVertex(new Vector3d(x + 10, y, 5)), c = m.AppendVertex(new Vector3d(x + 10, 5, 8)), d = m.AppendVertex(new Vector3d(x, 5, 8));
                m.AppendTriangle(a, y == 0 ? b : c, y == 0 ? c : b);
                m.AppendTriangle(a, y == 0 ? c : d, y == 0 ? d : c);
            }
            return m;
        }

        static MeshRobustRepair Failures(DMesh3 m, MeshRobustRepair.InputWraps wraps = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures)
        {
            return Coarse(new MeshRobustRepair(new DMesh3(m)) { WrapInput = wraps, MarkLostSurface = true });
        }

        // a repair whose stages keep only the first of two boxes, which the volume check refuses
        static MeshRobustRepair Refused(DMesh3 m, MeshRobustRepair.InputWraps wraps = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures)
        {
            MeshRobustRepair r = Failures(m, wraps);
            r.RepairF = given => FirstBox();
            r.MarkLostSurface = false;
            r.PassThroughCleanParts = false;
            r.NoCompletion = true;
            r.ExactResolve = r.AlphaWrapFallback = false;
            r.SolidifyResolution = 0;
            r.MinVolumeIoU = 0.9;
            r.MeasureResultVolumeIoU = true;
            return r;
        }
        static DMesh3 FirstBox()
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            if (Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        static DMesh3 TwoBoxes(double x = 3)
        {
            DMesh3 m = Plus(Box(Vector3d.Zero, Vector3d.One), Box(new Vector3d(x, 0, 0), Vector3d.One));
            if (Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }

        [Fact]
        public void ARepairThatLosesSurface_IsNoFileOfSurfaces()
        {
            DMesh3 house = House();
            MeshRobustRepair off = Failures(house, MeshRobustRepair.InputWraps.None), files = Failures(house, MeshRobustRepair.InputWraps.SurfaceFiles);
            Assert.True(off.Apply() && files.Apply());
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface | MeshRobustRepair.Losses.ThickenedSurface, off.ResultLosses);
            Assert.InRange(off.LostSurfaceShare, 0.01, 0.1);
            Assert.Equal("", off.InputWrapReason);
            // (the walls are solid)
            Assert.Equal(Bits(off.Mesh), Bits(files.Mesh));
            Assert.Equal(off.ResultLosses, files.ResultLosses);
        }

        [Fact]
        public void ARepairThatLosesSurface_IsReplacedByTheWrap()
        {
            MeshRobustRepair on = Failures(House());
            on.MeasureLostArea = on.MeasureAddedSurface = true;
            Assert.True(on.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            Assert.Equal(MeshRobustRepair.InputWrapLostSurface, on.InputWrapReason);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface | MeshRobustRepair.Losses.EnclosedSpace, on.ResultLosses);      // (a room behind a door: a hollow body as well as an emptied one)
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, on.ResultPath);
            Assert.True(on.UsedAlphaWrap && on.UsedSurfaceThickness > 0);
            Assert.InRange(on.LostSurfaceShare, 0, 1e-3);
            Assert.InRange(on.AddedSurfaceShare, 0, 0.01);          // (the grid closes floor and gables with false surface)
            Assert.Equal(0, on.LostOutsideShare);
            var solid = new DMeshAABBTree3(on.Mesh, true);
            Assert.True(solid.WindingNumber(new Vector3d(5, 2.5, 6.5)) > 0.5, "the roof is there");
            Assert.True(solid.WindingNumber(new Vector3d(5, 5, 3)) < 0.5, "the room is empty");
            Assert.True(solid.WindingNumber(new Vector3d(5, .5, 3)) > 0.5, "the wall is full");
        }

        [Fact]
        public void ARefusedRepair_IsReplacedByTheWrap_AndSaysWhy()
        {
            MeshRobustRepair off = Refused(TwoBoxes(), MeshRobustRepair.InputWraps.None), on = Refused(TwoBoxes());
            Assert.False(off.Apply());
            Assert.NotEqual("", off.ResultReason);
            Assert.Equal("", off.InputWrapReason);
            Assert.True(on.Apply());
            Assert.Equal("", on.ResultReason);
            Assert.Equal(off.ResultReason, on.InputWrapReason);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, on.ResultLosses);
            Assert.True(double.IsNaN(on.ResultVolumeIoU));
            Assert.Empty(on.LostParts);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            Assert.InRange(Volume(on.Mesh), 16, 17);
            // the setting is as the caller set it, and nothing stays for the next run
            Assert.Equal(MeshRobustRepair.InputWraps.SurfaceFilesAndFailures, on.WrapInput);
            string bits = Bits(on.Mesh);
            on.Mesh = FirstBox();
            Assert.True(on.Apply());
            Assert.Equal("", on.InputWrapReason);
            Assert.False(Thickened(on));
            Assert.Equal(0, on.UsedSurfaceThickness);
            on.Mesh = TwoBoxes();
            Assert.True(on.Apply());
            Assert.Equal(bits, Bits(on.Mesh));
        }

        // the measure of the lost surface runs for the option, also where the caller does not ask for the mark
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AReplacedLossyRepair_IsTheSameInEveryFrame_WithoutTheMark(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            DMesh3 m = MeshRobustRepairLostSurfaceTests.BlockWithSheet(), moved = Moved(m, f);
            MeshRobustRepair r = Failures(m), q = Failures(moved);
            r.MarkLostSurface = q.MarkLostSurface = false;
            Assert.True(r.Apply() && q.Apply(), q.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapLostSurface, q.InputWrapReason);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, q.ResultLosses);
            Assert.Equal(0.0025, q.UsedSurfaceThickness / moved.GetBounds().DiagonalLength, 6);
            Assert.InRange(Volume(q.Mesh) / (f.Scale * f.Scale * f.Scale) / Volume(r.Mesh), 0.98, 1.02);
            if (f == Similarity.Pow2Small || f == Similarity.Pow2Large) {
                Assert.Equal(Bits(r.Mesh, f.Scale), Bits(q.Mesh));
                Assert.Equal(r.UsedSurfaceThickness * f.Scale, q.UsedSurfaceThickness);
            }
        }

        // a refusal that names the lost part: the wrap has it, so the list is empty
        [Fact]
        public void TheLostPartsOfARefusal_AreGone()
        {
            DMesh3 small = FirstBox();
            MeshTransforms.Scale(small, 0.1);
            MeshTransforms.Translate(small, new Vector3d(2, 0, 0));
            DMesh3 m = Plus(FirstBox(), small);
            MeshRobustRepair off = Refused(m, MeshRobustRepair.InputWraps.None), on = Refused(m);
            Assert.False(off.Apply());
            Assert.True(off.LostPartsSearched && off.LostParts.Count == 1);
            Assert.True(on.Apply() && Thickened(on));
            Assert.True(on.LostPartsSearched == false && on.LostParts.Count == 0);
            Assert.True(new DMeshAABBTree3(on.Mesh, true).WindingNumber(new Vector3d(2, 0, 0)) > 0.5, "the small box is there");
        }

        // filled narrow space is no lost surface: the result that RepairLostSurface took stays, with its mark
        [Fact]
        public void NarrowSpaceAlone_IsNotWrapped()
        {
            DMesh3 m = MeshRobustRepairLostSurfaceTests.BlockWithSheet();
            foreach (double y in new[] { 0.508, 0.516 }) {
                int a = m.AppendVertex(new Vector3d(0.9, y, 1)), b = m.AppendVertex(new Vector3d(1.5, y, 1)), c = m.AppendVertex(new Vector3d(1.5, y, 0)), d = m.AppendVertex(new Vector3d(0.9, y, 0));
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            MeshRobustRepair off = Failures(m, MeshRobustRepair.InputWraps.None), on = Failures(m);
            foreach (MeshRobustRepair r in new[] { off, on }) {
                r.RepairLostSurface = true;
                r.WrapRelativeAlpha = 80;
                r.WrapRelativeOffset = 1200;
                Assert.True(r.Apply());
            }
            Assert.Equal(MeshRobustRepair.Losses.NarrowSpace, off.ResultLosses);
            Assert.Equal(MeshRobustRepair.Losses.NarrowSpace, on.ResultLosses);
            Assert.Equal(off.LostSurfaceAttempt, on.LostSurfaceAttempt);
            Assert.Equal("", on.InputWrapReason);
            Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        // nothing of the replaced repair stays in the outputs, also where a yes ends the last report
        [Fact]
        public void TheOutputs_AreThoseOfTheWrap()
        {
            DMesh3 m = MeshRobustRepairLostSurfaceTests.BlockWithSheet();
            MeshRobustRepair off = Failures(m, MeshRobustRepair.InputWraps.None), on = Failures(m), small = Failures(m);
            int asked = 0;
            on.CancelF = () => { System.Threading.Interlocked.Increment(ref asked); return false; };
            off.MeasureLostArea = on.MeasureLostArea = off.MeasureResultVolumeIoU = on.MeasureResultVolumeIoU = true;
            small.WrapMaxEstimatedTriangles = 1000;
            Assert.True(off.Apply() && on.Apply() && small.Apply());
            Assert.True(off.UsedExactResolve && !double.IsNaN(off.GenusBefore) && off.LostArea > 0.2);
            Assert.True(!on.UsedExactResolve && double.IsNaN(on.GenusBefore) && double.IsNaN(on.GenusAfter));
            Assert.InRange(on.LostArea, 0, 0.9 * off.LostArea);
            Assert.True(!double.IsNaN(off.ResultVolumeIoU) && double.IsNaN(on.ResultVolumeIoU));
            // (without the questions of the mark for lost pieces: they come when the result stands)
            asked -= MeshRobustRepairLostPiecesTests.Questions(m, on);
            Assert.InRange(on.AlphaWrapMinAngleDegrees, 0, 60);
            Assert.True(small.AlphaWrapCoarsening > 1 && small.AlphaWrapTriangles < on.AlphaWrapTriangles);
            bool replaced = false, refused = false, lostNaN = false;
            // Cancel before take_input_wrap runs (as soon as surface.wrap finishes): the wrap must not replace the repair.
            {
                MeshRobustRepair r = Failures(m);
                r.MeasureLostArea = true;
                r.CancelF = () => r.PhaseMilliseconds.ContainsKey("surface.wrap");
                r.Apply();
                Assert.Equal(r.InputWrapReason != "", Thickened(r));
                Assert.False(Thickened(r));
                Assert.Equal("", r.InputWrapReason);
                refused = true;
            }
            // Cancel inside surface.reports (after InputWrapReason is set): the wrap stays, and LostArea is either NaN (cancelled) or matches the uncancelled wrap.
            foreach (int extra in new[] { 0, 1, 2, 3 }) {
                int after = 0;
                MeshRobustRepair r = Failures(m);
                r.MeasureLostArea = true;
                r.CancelF = () => r.InputWrapReason != "" && System.Threading.Interlocked.Increment(ref after) > extra;
                r.Apply();
                Assert.Equal(r.InputWrapReason != "", Thickened(r));
                Assert.True(Thickened(r));
                replaced = true;
                Assert.True(double.IsNaN(r.LostArea) || r.LostArea == on.LostArea);
                Assert.Equal(double.IsNaN(r.LostArea), double.IsNaN(r.UsedLostAreaTolerance));
                if (double.IsNaN(r.LostArea))
                    lostNaN = true;
            }
            Assert.True(replaced && refused && lostNaN);
        }

        [Theory]
        [MemberData(nameof(Solids), DisableDiscoveryEnumeration = true)]
        public void ACleanRepair_StaysAsItIs(string name, DMesh3 m)
        {
            Assert.NotEqual("", name);
            MeshRobustRepair off = Failures(m, MeshRobustRepair.InputWraps.None), on = Failures(m);
            Assert.True(off.Apply() && on.Apply());
            Assert.Equal(off.ResultLosses == MeshRobustRepair.Losses.None, on.InputWrapReason == "");
            if (off.ResultLosses == MeshRobustRepair.Losses.None)
                Assert.Equal(Bits(off.Mesh), Bits(on.Mesh));
        }

        static DMesh3 GridBox(Vector3d c, double half, int cells, bool inward = false)
        {
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(c, half * Vector3d.One), EdgeVertices = cells + 1, NoSharedVertices = false }.Generate().MakeDMesh();
            if ((Volume(m) < 0) != inward)
                m.ReverseOrientation();
            return m;
        }
        static DMesh3 UprightSheet(double x0, double x1, double y, double z0, double z1)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(new Vector3d(x0, y, z0)), b = m.AppendVertex(new Vector3d(x1, y, z0)), c = m.AppendVertex(new Vector3d(x1, y, z1)), d = m.AppendVertex(new Vector3d(x0, y, z1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }
        static DMesh3 Without(DMesh3 m, Func<int, bool> gone)
        {
            foreach (int t in m.TriangleIndices().Where(gone).ToList())
                m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        // files whose repair fills hollow spaces, removes thin components, takes an attempt of RepairLostSurface or goes cluster by cluster, and is replaced by the wrap
        static MeshRobustRepair Replaced(string what, MeshRobustRepair.InputWraps wraps)
        {
            DMesh3 m;
            MeshRobustRepair r;
            switch (what) {
                case "hollows":
                    // (a small hollow and a gap at rounding level, both below the cells)
                    DMesh3 gap = Box(Vector3d.Zero, new Vector3d(2, 2, 0.45e-4));
                    if (Volume(gap) < 0)
                        gap.ReverseOrientation();
                    MeshTransforms.Rotate(gap, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 0.5).Normalized, 40));
                    gap.ReverseOrientation();
                    m = Plus(Plus(GridBox(Vector3d.Zero, 5, 3), GridBox(new Vector3d(-3.5, 0, 0), 0.05, 2, true)), Plus(gap, GridBox(new Vector3d(4.9, 0, 0), 1, 2)));
                    r = Failures(m, wraps);
                    r.ExactResolve = false;
                    r.SolidifyResolution = 48;
                    r.NoHollowsPutBack = true;
                    return r;
                case "thin components":
                    DMesh3 back = UprightSheet(1.7, 2.2, 0, 0, 0.5);
                    back.ReverseOrientation();
                    return Failures(Plus(Plus(MeshRobustRepairLostSurfaceTests.BlockWithSheet(), UprightSheet(1.7, 2.2, 0, 0, 0.5)), back), wraps);
                case "attempt":
                    // (the attempt gives the plate back, not the sheet)
                    DMesh3 a = Box(new Vector3d(0.385, 0.845, 0.575), new Vector3d(0.335, 0.335, 0.575)), b = Box(new Vector3d(1.675, 0.405, 0.41), new Vector3d(0.355, 0.355, 0.41));
                    m = Plus(Without(a, t => a.GetTriNormal(t).z < -0.9), Without(b, t => b.GetTriNormal(t).x > 0.9 || b.GetTriNormal(t).y > 0.9));
                    r = Failures(Plus(Plus(m, Box(new Vector3d(0.02, 0.37, 0.4125), new Vector3d(1.02, 0.37, 0.0025))), UprightSheet(-1, 0, 1, 0.6, 1.2)), wraps);
                    r.RepairLostSurface = true;
                    r.SolidifyResolution = 48;
                    r.WrapRelativeAlpha = 40;
                    r.WrapRelativeOffset = 400;
                    return r;
                default:
                    // (each plate with a column and a sheet that the grid loses)
                    m = MeshRobustRepairFarPartSolidifyTests.PlateScene(2);
                    AxisAlignedBox3d box = m.GetBounds();
                    foreach (double x in new[] { 0.0, 40.0 }) {
                        MeshEditor.Append(m, Box(new Vector3d(x, box.Center.y, 7), new Vector3d(1, 1, 7)));
                        MeshEditor.Append(m, UprightSheet(x + 0.5, x + 3, box.Center.y, 10, 13));
                    }
                    r = Failures(m, wraps);
                    r.ExactResolve = r.AlphaWrapFallback = false;
                    r.SolidifyResolution = 16;
                    return r;
            }
        }

        static string Value(System.Reflection.MemberInfo f, MeshRobustRepair r)
        {
            object v = f is System.Reflection.FieldInfo field ? field.GetValue(r) : ((System.Reflection.PropertyInfo)f).GetValue(r);
            return v is System.Collections.ICollection list ? list.Count + " entries" : Convert.ToString(v, System.Globalization.CultureInfo.InvariantCulture);
        }

        // every public output that the replaced repair has set is as in an instance that never ran, but for those of the wrap and those that tell of the way there
        [Theory]
        [InlineData("hollows", "HollowSpacesFilled ThinHollowSpacesFilled")]
        [InlineData("thin components", "ThinComponentsRemoved ThinComponentsArea")]
        [InlineData("attempt", "LostSurfaceAttempt")]
        [InlineData("clusters", "Clusters ClusterCount UnclearShellsFilled")]
        public void NoOutputOfAReplacedRepair_Stays(string what, string set)
        {
            MeshRobustRepair off = Replaced(what, MeshRobustRepair.InputWraps.None), on = Replaced(what, MeshRobustRepair.InputWraps.SurfaceFilesAndFailures), fresh = Replaced(what, MeshRobustRepair.InputWraps.None);
            bool wrapped = false;
            System.Threading.Tasks.Parallel.Invoke(() => off.Apply(), () => wrapped = on.Apply());
            Assert.True(wrapped, on.ResultReason);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, on.ResultLosses & ~(MeshRobustRepair.Losses.HollowSpaceFilled | MeshRobustRepair.Losses.UnclearHollowSpace | MeshRobustRepair.Losses.EnclosedSpace));
            Assert.NotEqual(MeshRobustRepair.InputWrapSurfaceFile, on.InputWrapReason);        // (wrapped after the repair)
            var ofTheWay = new HashSet<string> { "WrapInput", "PhaseMilliseconds", "FallbackReason", "RepairVolumeIoU", "Solidify", "SolidifyReason", "ComponentsFlippedByNesting", "ExactResolveRounding", "ExactResolveReason", "ExactResolveRoundsUsed",
                "ExactResolveSelfIntersections", "ExactRoundingEdits", "ResultPath", "ResultLosses", "LostSurfaceShare", "LostOpenSurfaceShare", "LostPieceLength", "FilledPieceLength",
                "HollowSpacesFilled", "WrapMissingVolumeShare" };      // (these two are asked of the wrap again)
            var left = new List<string>();
            var changed = new HashSet<string>();
            var flags = System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance;
            foreach (System.Reflection.MemberInfo f in typeof(MeshRobustRepair).GetFields(flags).Cast<System.Reflection.MemberInfo>().Concat(typeof(MeshRobustRepair).GetProperties(flags))) {
                if (Value(f, off) == Value(f, fresh))
                    continue;
                changed.Add(f.Name);
                if (Value(f, on) != Value(f, fresh) && ofTheWay.Contains(f.Name) == false)
                    left.Add(f.Name + " " + Value(f, off) + " " + Value(f, on));
            }
            Assert.All(set.Split(' '), name => Assert.Contains(name, changed));
            Assert.Equal("", string.Join(", ", left));
        }

        // an exact result that KeepExactOnLoss kept, with its mark for open space, is replaced like any other. (Such a result seldom loses enough to be replaced: the last step is called by hand)
        [Fact]
        public void NothingOfAKeptExactResult_Stays()
        {
            // a cube without a third of its triangles, with a fin at one edge
            var rnd = new Random(7);
            DMesh3 m = Without(GridBox(Vector3d.Zero, 1, 2), t => rnd.NextDouble() < 0.3);
            int a = m.AppendVertex(new Vector3d(1, 1, -1)), b = m.AppendVertex(new Vector3d(1, 1, 0)), c = m.AppendVertex(new Vector3d(1.6, 1.6, 0)), d = m.AppendVertex(new Vector3d(1.6, 1.6, -1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            MeshRobustRepair r = Failures(m);
            r.KeepExactOnLoss = true;
            r.SolidifyResolution = 48;
            r.WrapRelativeAlpha = 20;
            Assert.True(r.Apply(), r.ResultReason);
            Assert.True(r.ExactKeptOnLoss);
            Assert.Equal(MeshRobustRepair.Losses.OpenSpaceFilled, r.ResultLosses);
            var flags = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            Assert.Equal(true, typeof(MeshRobustRepair).GetField("filledOpenSpace", flags).GetValue(r));
            Assert.Equal(true, typeof(MeshRobustRepair).GetMethod("wrap_failed_input", flags).Invoke(r, new object[] { m, false }));
            Assert.False(r.ExactKeptOnLoss);
            Assert.Equal(false, typeof(MeshRobustRepair).GetField("filledOpenSpace", flags).GetValue(r));
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface | MeshRobustRepair.Losses.EnclosedSpace, r.ResultLosses);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
        }

        // a thin body that crosses the result cannot be put back: no surface is lost that counts, but the body is
        [Fact]
        public void ALostBodyAlone_IsReplacedByTheWrap()
        {
            DMesh3 shell = GridBox(Vector3d.Zero, 5, 20);
            shell = Plus(Without(shell, t => shell.GetTriCentroid(t).z > 4.99 && shell.GetTriCentroid(t).xy.LengthSquared < 2.25), GridBox(Vector3d.Zero, 4.2, 10, true));
            DMesh3 m = Plus(shell, Box(new Vector3d(3.8, 1.03, 1.07), new Vector3d(0.5, 0.4, 0.002)));
            MeshRobustRepair off = Failures(m, MeshRobustRepair.InputWraps.None), on = Failures(m);
            foreach (MeshRobustRepair r in new[] { off, on }) {
                r.RepairF = x => new DMesh3();
                r.ExactResolve = false;
                r.SolidifyResolution = 48;
                Assert.True(r.Apply(), r.ResultReason);
            }
            Assert.Equal(MeshRobustRepair.Losses.Body | MeshRobustRepair.Losses.OuterSurface, off.ResultLosses);
            Assert.Equal(MeshRobustRepair.InputWrapLostSurface, on.InputWrapReason);
            // (the wrap goes through the opening between the two walls, and the space within is closed to it)
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface | MeshRobustRepair.Losses.HollowSpaceFilled | MeshRobustRepair.Losses.EnclosedSpace, on.ResultLosses);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            Assert.True(new DMeshAABBTree3(on.Mesh, true).WindingNumber(new Vector3d(3.5, 1.03, 1.07)) > 0.5, "the plate is there");
        }

        // the second reading runs in a copy, which has to measure the loss as well
        [Theory]
        [InlineData(true)]
        [InlineData(false)]
        public void ALossOfTheSecondReading_IsReplaced_AlsoWithoutTheMark(bool mark)
        {
            DMesh3 box = GridBox(Vector3d.Zero, 2, 3), m = new DMesh3(box);
            foreach (int tid in box.TriangleIndices().Where(t => t % 3 == 2)) {
                Index3i t = box.GetTriangle(tid);
                m.AppendTriangle(m.AppendVertex(box.GetVertex(t.a)), m.AppendVertex(box.GetVertex(t.c)), m.AppendVertex(box.GetVertex(t.b)));
            }
            int a = m.AppendVertex(new Vector3d(4, -2, 0)), b = m.AppendVertex(new Vector3d(8, -2, 1.2)), c = m.AppendVertex(new Vector3d(8, 2, 0.4)), d = m.AppendVertex(new Vector3d(4, 2, 0.8));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            MeshRobustRepair off = Failures(m, MeshRobustRepair.InputWraps.None), on = Failures(m);
            off.MarkLostSurface = on.MarkLostSurface = mark;
            Assert.True(off.Apply() && on.Apply());
            Assert.True(off.UsedFullReading);
            Assert.Equal(mark ? MeshRobustRepair.Losses.OpenSurface | MeshRobustRepair.Losses.ThickenedSurface : MeshRobustRepair.Losses.None, off.ResultLosses);
            Assert.Equal(MeshRobustRepair.InputWrapLostSurface, on.InputWrapReason);
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, on.ResultLosses);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(on.Mesh));
            Assert.Equal(mark, on.MarkLostSurface);      // (as the caller set it)
            Assert.Equal(mark, off.MarkLostSurface);
        }

        [Fact]
        public void PartsFarApart_StayRefused()
        {
            MeshRobustRepair r = Refused(TwoBoxes(300));
            Assert.False(r.Apply());
            Assert.NotEqual("", r.ResultReason);
            Assert.Equal("", r.InputWrapReason);
            Assert.False(Thickened(r));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AReplacedRefusal_IsTheSameInEveryFrame(string frame)
        {
            Similarity f = Similarity.ByName(frame);
            MeshRobustRepair r = Refused(TwoBoxes()), q = Refused(Moved(TwoBoxes(), f));
            q.RepairF = given => Moved(FirstBox(), f);
            Assert.True(r.Apply() && q.Apply(), q.ResultReason);
            Assert.True(Thickened(r) && Thickened(q));
            Assert.Equal(r.InputWrapReason.Split(' ')[0], q.InputWrapReason.Split(' ')[0]);
            Assert.InRange(Volume(q.Mesh) / (f.Scale * f.Scale * f.Scale) / Volume(r.Mesh), 0.98, 1.02);
            if (f == Similarity.Pow2Small || f == Similarity.Pow2Large)
                Assert.Equal(Bits(r.Mesh, f.Scale), Bits(q.Mesh));
        }

        [Fact]
        public void AReplacedRefusal_IsTheSameInSerial()
        {
            MeshRobustRepair p = Refused(TwoBoxes()), s = Refused(TwoBoxes());
            Assert.True(p.Apply() && Thickened(p));
            bool parallel = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(s.Apply());
            } finally {
                gParallel.SerialOnThisThread = parallel;
            }
            Assert.Equal(Bits(p.Mesh), Bits(s.Mesh));
        }

        // a yes at any question: refused as without the option, or replaced with every output set
        [Fact]
        public void CancelledDuringTheWrap_TheRefusalStays()
        {
            int asked = 0;
            MeshRobustRepair whole = Refused(TwoBoxes());
            whole.CancelF = () => { System.Threading.Interlocked.Increment(ref asked); return false; };
            Assert.True(whole.Apply() && Thickened(whole));
            int refused = 0;
            foreach (int back in new[] { 0, 1, 2, 3, 5, 20, 100 }) {
                int calls = 0;
                MeshRobustRepair r = Refused(TwoBoxes());
                r.CancelF = () => System.Threading.Interlocked.Increment(ref calls) >= asked - back;
                bool ok = r.Apply();
                refused += ok ? 0 : 1;
                Assert.Equal(ok, Thickened(r));
                Assert.Equal(ok, r.InputWrapReason != "");
                Assert.Equal(ok, r.ResultReason == "");
            }
            Assert.True(refused > 0, "no yes came during the wrap");
        }

        // alpha 1/300 as it is without the tests' coarser one: gaps up to 0.7 % of the diagonal close
        [Theory]
        [InlineData(0.005, 1)]
        [InlineData(0.01, 2)]
        public void TheFineSetting_KeepsNarrowGapsOpen(double gap, int parts)
        {
            DMesh3 m = FlatSheets(gap, 0.1);
            var r = new MeshRobustRepair(new DMesh3(m)) { WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles };
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.InputWrapSurfaceFile, r.InputWrapReason);
            Assert.Equal(1.0 / 3000, r.UsedSurfaceThickness / m.GetBounds().DiagonalLength, 6);
            var components = new MeshConnectedComponents(r.Mesh);
            components.FindConnectedT();
            Assert.Equal(parts, components.Count);
        }

        [Fact]
        public void TheExample_SaysTheThickness()
        {
            DMesh3 m = g3.Examples.MeshRepairExample.RepairSurfaces(FlatSheets(0.05, 0.1), out double thickness);
            Assert.True(m.IsClosed() && thickness > 0);
            Assert.NotNull(g3.Examples.MeshRepairExample.RepairSurfaces(SphereWithHole(), out thickness));
            Assert.Equal(0, thickness);
        }
    }
}
