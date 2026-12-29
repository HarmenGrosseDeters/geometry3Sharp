using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> MeshRobustRepair.NextStep: names WrapInput where wide openings are the reason of a refusal or of lost surface, and only where the wrap can help. Text only </summary>
    public class MeshRobustRepairNextStepTests
    {
        const MeshRobustRepair.InputWraps All = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures;

        static DMesh3 Box(Vector3d min, Vector3d max) { return new TrivialBox3Generator() { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)) }.Generate().MakeDMesh(); }

        // a sheet of 1 x length on the unit box
        static DMesh3 BoxWithFin(double length)
        {
            DMesh3 m = Box(Vector3d.Zero, Vector3d.One);
            int a = m.AppendVertex(new Vector3d(0.9, 0.5, 0)), b = m.AppendVertex(new Vector3d(1 + length, 0.5, 0)), c = m.AppendVertex(new Vector3d(1 + length, 0.5, 1)), d = m.AppendVertex(new Vector3d(0.9, 0.5, 1));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        // (a coarse wrap, for the time of the tests)
        static MeshRobustRepair Repair(DMesh3 m, Action<MeshRobustRepair> configure = null)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { SurfaceWrapAlpha = 0.01, SurfaceWrapOffset = 0.0025 };
            configure?.Invoke(r);
            return r;
        }

        // a repair that gives the mesh `result`, with no other stage
        static MeshRobustRepair Gives(DMesh3 input, DMesh3 result, Action<MeshRobustRepair> configure = null)
        {
            return Repair(input, r => {
                r.RepairF = m => new DMesh3(result);
                r.ExactResolve = r.CheckLostComponents = r.PassThroughCleanParts = false;
                r.MinVolumeIoU = 0;
                configure?.Invoke(r);
            });
        }

        // 2: more than 10 % of the surface is gone, refused; 0.4: marked. The step it names then gives a result that lacks nothing
        [Theory]
        [InlineData(2, false)]
        [InlineData(0.4, true)]
        public void AnOpenSheet_NamesTheWrap_WhichThenWorks(double length, bool ok)
        {
            MeshRobustRepair r = Repair(BoxWithFin(length));
            Assert.Equal(ok, r.Apply());
            Assert.Equal(ok ? "" : MeshRobustRepair.SurfaceLost, r.ResultReason);
            Assert.Equal(MeshRobustRepair.Losses.OpenSurface, r.ResultLosses & MeshRobustRepair.Losses.OpenSurface);
            Assert.Equal(MeshRobustRepair.NextStepWrapInput, r.NextStep);
            Assert.Contains("WrapInput = InputWraps.SurfaceFilesAndFailures", r.NextStep);

            MeshRobustRepair wrap = Repair(BoxWithFin(length), c => c.WrapInput = All);
            Assert.True(wrap.Apply(), wrap.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wrap.Mesh));
            Assert.Equal(MeshRobustRepair.Losses.ThickenedSurface, wrap.ResultLosses);
            Assert.NotEqual("", wrap.InputWrapReason);
            Assert.Equal("", wrap.NextStep);
        }

        [Fact]
        public void Reuse_LeavesNothingOfTheFirst()
        {
            MeshRobustRepair r = Repair(BoxWithFin(2));
            Assert.False(r.Apply());
            Assert.NotEqual("", r.NextStep);
            r.Mesh = Box(Vector3d.Zero, Vector3d.One);
            Assert.True(r.Apply());
            Assert.Equal("", r.NextStep);
            r.Mesh = BoxWithFin(2);
            Assert.False(r.Apply());
            Assert.NotEqual("", r.NextStep);
            // a refusal before the first stage
            r.Mesh = Box(Vector3d.Zero, 1e150 * Vector3d.One);
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.OutsideRange, r.ResultReason);
            Assert.Equal("", r.NextStep);
        }

        [Theory]
        [InlineData("wrap on")]
        [InlineData("wrap off")]
        [InlineData("no wrap allowed")]
        [InlineData("no new surface allowed")]
        [InlineData("open surfaces refused")]
        [InlineData("nothing marked")]
        [InlineData("wrap does not fit")]
        public void NotNamed_WhereItIsOn_OrNotAllowed_OrCannotWork(string why)
        {
            DMesh3 input = BoxWithFin(0.4), box = Box(Vector3d.Zero, Vector3d.One);
            Assert.NotEqual("", Applied(Gives(input, box)).NextStep);
            if (why == "wrap does not fit")
                MeshEditor.Append(input, Box(new Vector3d(8, 0, 0), new Vector3d(9, 1, 1)));
            MeshRobustRepair r = Applied(Gives(input, box, c => {
                c.WrapInput = why == "wrap on" ? All : why == "wrap off" ? MeshRobustRepair.InputWraps.None : c.WrapInput;
                c.AlphaWrapFallback = why != "no wrap allowed";
                c.NewSurfaceFallback = why != "no new surface allowed";
                c.RefuseOpenSurfaces = why == "open surfaces refused";
                c.MarkLostSurface = why != "nothing marked";
            }));
            Assert.Equal("", r.NextStep);
        }

        static MeshRobustRepair Applied(MeshRobustRepair r)
        {
            r.Apply();
            return r;
        }

        // the wrap was tried before the repair and gave nothing: the same wrap again would not either
        [Fact]
        public void NotNamed_AfterAWrapThatFailed()
        {
            // (mostly surface, so SurfaceFiles wraps it before any repair)
            DMesh3 input = BoxWithFin(20), box = Box(Vector3d.Zero, Vector3d.One);
            MeshRobustRepair works = Applied(Gives(input, box, c => c.WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles));
            Assert.Equal(MeshRobustRepair.InputWrapSurfaceFile, works.InputWrapReason);
            Assert.Equal("", works.NextStep);
            // (a wrap of a sheet does not fail by itself: the answer is asked with the note that it did)
            const System.Reflection.BindingFlags flags = System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance;
            MeshRobustRepair r = Applied(Gives(input, box));
            object[] asked = { input, false, MeshRobustRepair.Losses.None };
            Assert.Equal(MeshRobustRepair.NextStepWrapInput, typeof(MeshRobustRepair).GetMethod("next_step", flags).Invoke(r, asked));
            typeof(MeshRobustRepair).GetField("wrapOfFileFailed", flags).SetValue(r, true);
            Assert.Equal("", typeof(MeshRobustRepair).GetMethod("next_step", flags).Invoke(r, asked));
            // nor is it named beside a wrap that was refused in its turn, or with the option on
            typeof(MeshRobustRepair).GetField("wrapOfFileFailed", flags).SetValue(r, false);
            typeof(MeshRobustRepair).GetProperty(nameof(MeshRobustRepair.InputWrapReason)).SetValue(r, MeshRobustRepair.InputWrapSurfaceFile);
            Assert.Equal("", typeof(MeshRobustRepair).GetMethod("next_step", flags).Invoke(r, asked));
            typeof(MeshRobustRepair).GetProperty(nameof(MeshRobustRepair.InputWrapReason)).SetValue(r, "");
            Assert.NotEqual("", typeof(MeshRobustRepair).GetMethod("next_step", flags).Invoke(r, asked));
            // (the note comes from the wrap that WrapInput tried: here one that is too coarse for the parts)
            MeshRobustRepair tried = Applied(Gives(input, box, c => { c.WrapInput = MeshRobustRepair.InputWraps.SurfaceFiles; c.SurfaceWrapAlpha = 1; }));
            Assert.Equal("", tried.InputWrapReason);
            Assert.Equal(true, typeof(MeshRobustRepair).GetField("wrapOfFileFailed", flags).GetValue(tried));
            r.WrapInput = All;
            Assert.Equal("", typeof(MeshRobustRepair).GetMethod("next_step", flags).Invoke(r, asked));
        }

        // a closed body that is lost, and a small hole beside it: no opening is the reason
        [Theory]
        [InlineData(0, false)]
        [InlineData(0.05, false)]
        [InlineData(0.6, true)]
        public void OnlyAWideOpening_IsNamed(double hole, bool named)
        {
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One), input = new DMesh3(box), small = Box(new Vector3d(2, 0, 0), new Vector3d(2.5, .5, .5));
            MeshEditor.Append(input, small);
            if (hole > 0) {
                // the top with a square hole in its middle
                foreach (int t in input.TriangleIndices().Where(t => input.GetTriCentroid(t).z > 0.99).ToList())
                    input.RemoveTriangle(t, true, false);
                var outer = new[] { new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1) };
                for (int i = 0; i < 4; ++i) {
                    Vector3d p = outer[i], q = outer[(i + 1) % 4], c = new Vector3d(.5, .5, 1);
                    int a = input.AppendVertex(p), b = input.AppendVertex(q), d = input.AppendVertex(c + hole * (q - c)), e = input.AppendVertex(c + hole * (p - c));
                    input.AppendTriangle(a, b, d);
                    input.AppendTriangle(a, d, e);
                }
            }
            MeshRobustRepair r = Applied(Gives(input, box, c => { c.MaxLostSurfaceShare = 1; c.NoLostPartCheck = true; }));
            Assert.Equal(MeshRobustRepair.Losses.OuterSurface, r.ResultLosses & MeshRobustRepair.Losses.OuterSurface);
            Assert.Equal(named ? MeshRobustRepair.NextStepWrapInput : "", r.NextStep);
        }

        // a closed box as loose triangles whose corners differ in the last digits: no opening, but nothing joins. The sentence names that cause too, and the wrap closes it
        [Fact]
        public void PartsThatDoNotJoinExactly_AreNamedAsSuch()
        {
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One), input = Loose(box);
            Assert.False(MeshRobustRepair.has_opening_wider_than(input, 0));
            var rnd = new Random(1);
            foreach (int v in input.VertexIndices())
                input.SetVertex(v, input.GetVertex(v) + 1e-12 * new Vector3d(rnd.NextDouble(), rnd.NextDouble(), rnd.NextDouble()));
            MeshEditor.Append(input, Box(new Vector3d(1.5, 0, 0), new Vector3d(2, .5, .5)));
            MeshRobustRepair r = Applied(Gives(input, box, c => { c.MaxLostSurfaceShare = 1; c.NoLostPartCheck = true; }));
            Assert.Equal(MeshRobustRepair.NextStepWrapInput, r.NextStep);
            Assert.Contains("parts that do not join exactly", r.NextStep);
            MeshRobustRepair wrap = Applied(Gives(input, box, c => { c.WrapInput = All; c.NoLostPartCheck = true; }));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wrap.Mesh));
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, wrap.ResultPath);
            Assert.InRange(Invariance.Volume(wrap.Mesh), 1.125, 1.2);
        }

        // two small loose discs beside a box and a small open one: none is wide, but the refusal itself says that an open part is lost
        [Fact]
        public void SmallLostSheets_NameTheWrap_WhichThenWorks()
        {
            DMesh3 input = Box(Vector3d.Zero, 2 * Vector3d.One), open = Box(new Vector3d(0, 0, 3), new Vector3d(.05, .05, 3.05));
            open.RemoveTriangle(0);
            MeshEditor.Append(input, open);
            foreach (double y in new[] { 0, 0.9 }) {
                int c = input.AppendVertex(new Vector3d(4, y, 0.4));
                int[] rim = Enumerable.Range(0, 12).Select(k => input.AppendVertex(new Vector3d(4 + 0.05 * Math.Cos(k * Math.PI / 6), y + 0.05 * Math.Sin(k * Math.PI / 6), 0.4))).ToArray();
                for (int k = 0; k < 12; ++k)
                    input.AppendTriangle(c, rim[k], rim[(k + 1) % 12]);
            }
            Assert.False(MeshRobustRepair.has_opening_wider_than(input, MeshRobustRepair.WideOpeningShare * input.GetBounds().DiagonalLength));
            MeshRobustRepair r = Repair(input);
            Assert.False(r.Apply());
            Assert.Equal(MeshRobustRepair.LostFarOpenPart, r.ResultReason);
            Assert.Equal(MeshRobustRepair.NextStepWrapInput, r.NextStep);
            MeshRobustRepair wrap = Repair(input, x => x.WrapInput = All);
            Assert.True(wrap.Apply(), wrap.ResultReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wrap.Mesh));
            Assert.Equal("", wrap.NextStep);
        }

        // the reasons that have nothing to do with openings, also where the file has one
        [Fact]
        public void ARefusalWithAnotherCause_NamesNothing()
        {
            // the grid fills the hollow space of a box, beside an open sheet
            DMesh3 input = Box(Vector3d.Zero, 3 * Vector3d.One), hollow = Box(Vector3d.One, 1.03 * Vector3d.One);
            hollow.ReverseOrientation();
            MeshEditor.Append(input, hollow);
            MeshEditor.Append(input, Sheet(new Vector3d(1, 4, 0), 1));
            MeshRobustRepair r = Applied(Repair(input, c => { c.RepairF = m => new DMesh3(); c.ExactResolve = false; c.SolidifyResolution = 48; c.NoHollowsPutBack = true; c.MaxLostSurfaceShare = 1; c.PassThroughCleanParts = false; }));
            Assert.Contains(MeshRobustRepair.HollowFilled, r.ResultReason);
            Assert.Equal("", r.NextStep);
        }

        [Fact]
        public void ACancel_NamesNothing()
        {
            int calls = 0;
            MeshRobustRepair r = Repair(BoxWithFin(2), c => c.CancelF = () => { ++calls; return false; });
            Assert.False(r.Apply());
            Assert.NotEqual("", r.NextStep);
            int all = calls;
            foreach (int at in new[] { 1, all / 4, all / 2, all - 1 }) {
                calls = 0;
                r = Repair(BoxWithFin(2), c => c.CancelF = () => ++calls >= at);
                r.Apply();
                Assert.Equal("", r.NextStep);
            }
        }

        static DMesh3 Sheet(Vector3d o, double width)
        {
            var m = new DMesh3();
            int a = m.AppendVertex(o), b = m.AppendVertex(o + new Vector3d(1, 0, 0)), c = m.AppendVertex(o + new Vector3d(1, width, 0)), d = m.AppendVertex(o + new Vector3d(0, width, 0));
            m.AppendTriangle(a, b, c);
            m.AppendTriangle(a, c, d);
            return m;
        }

        // every triangle with its own corners, every second one turned; with copies, each one three times, in different orders
        static DMesh3 Loose(DMesh3 m, bool copies = false)
        {
            var s = new DMesh3();
            foreach (int t in m.TriangleIndices())
                for (int copy = 0; copy < (copies ? 3 : 1); ++copy) {
                    int k = (t + copy) % 2;
                    s.AppendTriangle(s.AppendVertex(m.GetTriVertex(t, copy)), s.AppendVertex(m.GetTriVertex(t, (copy + 1 + k) % 3)), s.AppendVertex(m.GetTriVertex(t, (copy + 2 - k) % 3)));
                }
            return s;
        }

        // a strip of 1 x w has the width 4 w / (2 + 2 w)
        [Fact]
        public void TheWidthOfAnOpening()
        {
            foreach (double w in new[] { 1, 0.1, 0.01 }) {
                double width = 2 * w / (1 + w);
                Assert.True(MeshRobustRepair.has_opening_wider_than(Sheet(Vector3d.Zero, w), 0.999 * width));
                Assert.False(MeshRobustRepair.has_opening_wider_than(Sheet(Vector3d.Zero, w), 1.001 * width));
            }
            DMesh3 box = Box(Vector3d.Zero, Vector3d.One);
            Assert.False(MeshRobustRepair.has_opening_wider_than(box, 0));
            // loose, turned and doubled triangles are read the same, and the second of two openings is found too
            DMesh3 loose = Loose(Sheet(Vector3d.Zero, 1), true);
            Assert.Equal(6, loose.TriangleCount);
            Assert.True(MeshRobustRepair.has_opening_wider_than(loose, 0.999));
            Assert.False(MeshRobustRepair.has_opening_wider_than(loose, 1.001));
            // two boxes that share an edge, four triangles at it, have none
            DMesh3 touching = new DMesh3(box);
            MeshEditor.Append(touching, Box(new Vector3d(1, 1, 0), new Vector3d(2, 2, 1)));
            Assert.False(MeshRobustRepair.has_opening_wider_than(Loose(touching), 0));
            // nor a box with others along the four edges of its top
            foreach (Vector3d d in new[] { new Vector3d(1, 0, 1), new Vector3d(-1, 0, 1), new Vector3d(0, 1, 1), new Vector3d(0, -1, 1) })
                MeshEditor.Append(box, Box(d, d + Vector3d.One));
            Assert.False(MeshRobustRepair.has_opening_wider_than(Loose(box), 0));
            DMesh3 two = Sheet(new Vector3d(3, 0, 0), 0.01);
            MeshEditor.Append(two, Sheet(Vector3d.Zero, 1));
            Assert.True(MeshRobustRepair.has_opening_wider_than(two, 0.999));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void Invariance_TheSameText(string name)
        {
            Similarity f = Similarity.ByName(name);
            foreach (double length in new[] { 0.4, 2 }) {
                DMesh3 m = BoxWithFin(length);
                foreach (int v in m.VertexIndices())
                    m.SetVertex(v, f.Apply(m.GetVertex(v)));
                Assert.Equal(MeshRobustRepair.NextStepWrapInput, Applied(Gives(m, Transformed(Box(Vector3d.Zero, Vector3d.One), f))).NextStep);
            }
        }

        static DMesh3 Transformed(DMesh3 m, Similarity f)
        {
            foreach (int v in m.VertexIndices())
                m.SetVertex(v, f.Apply(m.GetVertex(v)));
            return m;
        }
    }
}
