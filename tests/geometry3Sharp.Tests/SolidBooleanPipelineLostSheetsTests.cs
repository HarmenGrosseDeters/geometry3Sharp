using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;

namespace geometry3Sharp.Tests
{
    /// <summary> RepairOnRefusal with an input whose repair is refused only for loose open sheets: a sheet is no part of a solid, so the repaired copy is used, always marked (#1786) </summary>
    public class SolidBooleanPipelineLostSheetsTests
    {
        static DMesh3 Box(double x, double size)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, 0, 0), 0.5 * size * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        // a flat sheet of 4 x 4 cells
        static DMesh3 Sheet(double x, double size = 0.4)
        {
            var m = new DMesh3();
            for (int i = 0; i < 25; ++i)
                m.AppendVertex(new Vector3d(x + size * (i % 5) / 4, size * (i / 5) / 4, 0.1));
            for (int i = 0; i < 16; ++i) {
                int v = i % 4 + 5 * (i / 4);
                m.AppendTriangle(v, v + 1, v + 6);
                m.AppendTriangle(v, v + 6, v + 5);
            }
            return m;
        }
        // a tube without its two ends
        static DMesh3 Tube(double x, double radius, double height)
        {
            var m = new DMesh3();
            for (int i = 0; i < 24; ++i)
                m.AppendVertex(new Vector3d(x + radius * Math.Cos(Math.PI * i / 6), radius * Math.Sin(Math.PI * i / 6), i < 12 ? 0 : height));
            for (int i = 0; i < 12; ++i) {
                int j = (i + 1) % 12;
                m.AppendTriangle(i, j, 12 + j);
                m.AppendTriangle(i, 12 + j, 12 + i);
            }
            return m;
        }
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }
        // a cube of side 2 without one triangle, and what is given beside it
        static DMesh3 Open(params DMesh3[] beside)
        {
            DMesh3 m = Box(0, 2);
            m.RemoveTriangle(3);
            return Join(new[] { m }.Concat(beside).ToArray());
        }
        static DMesh3 Tool() => Box(1, 1);
        static double Expected(Ops op) => op == Ops.Union ? 8.5 : op == Ops.Intersection ? 0.5 : 7.5;

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op, SolidBooleanRepairCache cache = null)
        {
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
            p.Compute();
            return p;
        }

        static void Marked(SolidBooleanPipeline p, double volume, int sheets, int input = 0, double volumeTolerance = 1e-6)
        {
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, p.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.Equal(1, Invariance.Volume(p.Result) / volume, volumeTolerance);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
            SolidBooleanInputRepair r = Assert.Single(p.Report.RepairedInputs);
            Assert.Equal(input, r.Index);
            Assert.Equal(sheets, r.OpenPartsLost);
            Assert.InRange(r.OpenPartsLostAreaShare, 1e-3, 0.1);
            Assert.Contains(p.Report.Route, s => s.Change.Contains("loose open parts left out: " + sheets));
        }

        [Fact]
        public void ALooseSheet_IsLeftOut_AndTheAnswerIsMarked()
        {
            foreach (Ops op in new[] { Ops.Union, Ops.Intersection, Ops.Difference }) {
                Marked(Run(Open(Sheet(5)), Tool(), op), Expected(op), 1);
                Marked(Run(Open(Sheet(5), Sheet(7, 0.3)), Tool(), op), Expected(op), 2);
            }
            // of the second input
            Marked(Run(Tool(), Open(Sheet(5)), Ops.Union), 8.5, 1, 1);
            // the same solid without the sheet: no mark for it
            SolidBooleanPipeline none = Run(Open(), Tool(), Ops.Union);
            Assert.True(none.Status == SolidBooleanPipeline.PipelineStatus.Success, none.Error);
            Assert.False(none.Report.RepairVolumeNotConfirmed);
            Assert.Equal(0, none.Report.RepairedInputs[0].OpenPartsLost);
            Assert.Equal(0, none.Report.RepairedInputs[0].OpenPartsLostAreaShare);
        }

        // a tube without its ends, 1.5 times as long as wide, or half as long: the long one can be a solid with two holes, and nobody knows. Refused, also beside a sheet; the short one is a band
        // (the repair would close it: a stand-in loses it, and the step that puts such parts back is off)
        [Fact]
        public void ALostPartThatMayBeASolid_IsRefused()
        {
            foreach (double height in new[] { 0.3, 0.05 })
                foreach (bool sheet in new[] { false, true }) {
                    DMesh3 tube = Tube(5, 0.1, height);
                    var p = new SolidBooleanPipeline(sheet ? Open(Sheet(7), tube) : Open(tube), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                    p.RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 12) return; r.RepairF = m => Box(0, 2); r.PassThroughCleanParts = false; r.NoFlatPartsReplaced = true; };
                    Assert.Equal(height < 0.1, p.Compute());
                    if (height < 0.1) {
                        Marked(p, 8.5, sheet ? 2 : 1);
                        continue;
                    }
                    Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, p.Status);
                    Assert.Contains(p.Report.Route, s => s.Change.Contains("MeshRobustRepair refused input 0"));
                }
        }

        // a sheet and a solid that the repair cannot put back, as its result has grown around it: a lost solid is no lost sheet
        [Fact]
        public void ASolidLostBesideASheet_IsRefused()
        {
            var p = new SolidBooleanPipeline(Open(Sheet(7), Box(5, 0.02)), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            p.RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 12) return; r.RepairF = m => Join(Box(0, 2), Box(5, 1)); r.PassThroughCleanParts = false; r.MinVolumeIoU = 0.5; };
            Assert.False(p.Compute());
            Assert.Contains(p.Report.Route, s => s.Change.Contains("MeshRobustRepair refused input 0 (" + MeshRobustRepair.LostFarOpenPart));
        }

        // the copy and the mark come from the cache too
        [Fact]
        public void FromTheCache_TheAnswerIsTheSame()
        {
            var cache = new SolidBooleanRepairCache();
            DMesh3 a = Open(Sheet(5)), tool = Tool();
            foreach (Ops op in new[] { Ops.Union, Ops.Difference, Ops.Union }) {
                SolidBooleanPipeline p = Run(a, tool, op, cache), fresh = Run(new DMesh3(a), Tool(), op);
                Marked(p, Expected(op), 1);
                Assert.Equal("", Invariance.Difference(fresh.Result, p.Result));
                Assert.Equal(fresh.Report.RepairedInputs[0].OpenPartsLostAreaShare, p.Report.RepairedInputs[0].OpenPartsLostAreaShare);
            }
            Assert.Equal(2, cache.Count);
        }

        [Fact]
        public void EveryFrame_AndASecondCompute_GiveTheSame()
        {
            DMesh3 a = Open(Sheet(5));
            SolidBooleanPipeline first = Run(a, Tool(), Ops.Difference);
            foreach (Similarity s in Similarity.All()) {
                SolidBooleanPipeline p = Run(Invariance.Transformed(a, s), Invariance.Transformed(Tool(), s), Ops.Difference);
                Marked(p, 7.5 * Math.Pow(s.Scale, 3), 1);
                if (s == Similarity.Pow2Small || s == Similarity.Pow2Large)
                    Assert.Equal("", Invariance.Difference(first.Result, Invariance.MappedBack(p.Result, s)));
            }
            DMesh3 result = first.Result;
            Assert.True(first.Compute());
            Marked(first, 7.5, 1);
            Assert.Equal("", Invariance.Difference(result, first.Result));
        }

        // a box stored as six walls that do not meet: each alone is a sheet, together they are a solid. Left out it would be missing in the answer
        static DMesh3 Walls(double x, double size, double gap, bool mixed)
        {
            DMesh3 box = Box(x, size);
            var walls = new DMesh3();
            foreach (int[] t in box.TriangleIndices().GroupBy(k => box.GetTriNormal(k)).Select(g => g.ToArray())) {
                DMesh3 wall = new DSubmesh3(box, t).SubMesh;
                Vector3d c = wall.CachedBounds.Center;
                foreach (int v in wall.VertexIndices())
                    wall.SetVertex(v, c + (1 - gap) * (wall.GetVertex(v) - c));
                if (mixed && walls.TriangleCount % 4 == 0)
                    wall.ReverseOrientation();
                MeshEditor.Append(walls, wall);
            }
            Assert.Equal(12, walls.TriangleCount);
            return walls;
        }

        [Theory]
        [InlineData(1e-4, false)] [InlineData(1e-2, false)] [InlineData(0.1, false)] [InlineData(1e-2, true)] [InlineData(0.1, true)]
        public void WallsThatTogetherBoundASolid_AreNoLooseSheets(double gap, bool mixed)
        {
            foreach (double size in new[] { 0.04, 0.4 }) {
                var p = new SolidBooleanPipeline(Open(Sheet(7), Walls(5, size, gap, mixed)), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                p.RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 12) return; r.RepairF = m => Box(0, 2); r.PassThroughCleanParts = false; r.NoFlatPartsReplaced = true; };
                Assert.False(p.Compute(), size + " " + p.Report.RepairVolumeNotConfirmed);
                Assert.Contains(p.Report.Route, s => s.Change.Contains("MeshRobustRepair refused input 0"));
            }
        }

        // the two above with the step that repairs a lost part by itself and puts it back: the solid is in the answer
        [Fact]
        public void ALostPartThatMayBeASolid_ComesBack()
        {
            foreach (bool tube in new[] { false, true }) {
                var p = new SolidBooleanPipeline(Open(Sheet(7), tube ? Tube(5, 0.1, 0.3) : Walls(5, 0.4, 1e-4, false)), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                p.RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 12) return; r.RepairF = m => Box(0, 2); r.PassThroughCleanParts = false; };
                Assert.True(p.Compute(), p.Error);
                Marked(p, 8.5 + (tube ? 3 * 0.1 * 0.1 * 0.3 : 0.4 * 0.4 * 0.4), 1, volumeTolerance: 1e-4);
            }
        }

        static bool Bounds(DMesh3 input, params DMesh3[] lost)
        {
            var parts = new List<MeshRobustRepair.LostPart>();
            DMesh3 all = Join(new[] { input }.Concat(lost).ToArray());
            int first = input.TriangleCount;
            foreach (DMesh3 m in lost) {
                parts.Add(new MeshRobustRepair.LostPart { Open = true, Bounds = m.CachedBounds, TriangleIds = Enumerable.Range(first, m.TriangleCount).ToList() });
                first += m.TriangleCount;
            }
            Assert.Equal(first, all.MaxTriangleID);
            return MeshRobustRepairLostSheets.BoundASolid(all, input, parts, () => false);
        }

        // a lost part is a group of surfaces whose boxes meet: a small solid on a much larger leaf is part of it, also where they share a corner or the solid is stored as loose triangles
        [Fact]
        public void ASmallSolidOnALargeLeaf_IsNoLooseSheet()
        {
            DMesh3 loose(DMesh3 m)
            {
                var s = new DMesh3();
                foreach (int t in m.TriangleIndices()) {
                    Index3i v = m.GetTriangle(t);
                    s.AppendTriangle(s.AppendVertex(m.GetVertex(v.a)), s.AppendVertex(m.GetVertex(v.b)), s.AppendVertex(m.GetVertex(v.c)));
                }
                return s;
            }
            DMesh3 body = Box(0, 2), solid = Box(5.2, 0.02);
            foreach (DMesh3 small in new[] { solid, loose(solid) }) {
                MeshTransforms.Translate(small, 0, 0.2, 0.1 + 0.0101);       // (just above the leaf)
                Assert.True(Bounds(body, Join(Sheet(5), small)));
                Assert.True(Bounds(body, Join(small, Sheet(5))));
                MeshTransforms.Translate(small, -0.21, -0.21, -0.0201);      // (beside it, a corner at a corner of the leaf)
                var corner = new Vector3d(5, 0, 0.1);
                foreach (int v in small.VertexIndices())
                    if (small.GetVertex(v).Distance(corner) < 1e-9)
                        small.SetVertex(v, corner);
                Assert.Contains(small.Vertices(), v => v == corner);
                Assert.True(Bounds(body, Join(Sheet(5), small)));
            }
            // six separate walls on it
            DMesh3 walls = Walls(5.2, 0.02, 0.01, false);
            MeshTransforms.Translate(walls, 0, 0.2, 0.1 + 0.0101);
            Assert.True(Bounds(body, Join(Sheet(5), walls)));
            Assert.False(Bounds(body, Join(Sheet(5), Sheet(5.2, 0.02))));
            // through the pipeline
            foreach (bool open in new[] { false, true }) {
                DMesh3 box = Box(5.2, 0.02);
                if (open)
                    box.RemoveTriangle(3);
                MeshTransforms.Translate(box, 0, 0.2, 0.1 + 0.0101);
                var p = new SolidBooleanPipeline(Open(Sheet(5), box), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
                p.RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 12) return; r.RepairF = m => Box(0, 2); r.PassThroughCleanParts = false; };
                bool ok = p.Compute();
                Assert.True(!ok || Invariance.Volume(p.Result) > 8.5 + 7e-6, "open " + open + ": the small box is missing");
            }
        }

        // a lost part is a group of pieces whose boxes meet: the solid on a leaf is asked too, though the largest triangles are those of the leaf
        [Theory]
        [InlineData("clean")] [InlineData("inside out")] [InlineData("soup")]
        public void ASmallSolidOnALeaf_IsNoLooseSheet(string kind)
        {
            foreach (double z in new[] { 0.101, 0.09, -0.101 }) {
                DMesh3 leaf = Sheet(4, 2.4), solid = Box(5, 0.2);
                MeshTransforms.Translate(leaf, -0.2, -1.2, z - leaf.CachedBounds.Center.z);
                if (kind == "inside out") solid.ReverseOrientation();
                if (kind == "soup") solid = MeshRobustRepairNamedLostPartsTests.Unjoined(solid);
                Assert.False(Bounds(Box(0, 2), leaf));
                Assert.True(Bounds(Box(0, 2), Join(leaf, solid)), z.ToString());
            }
        }

        // what the winding number alone, or the rays alone, would get wrong
        [Fact]
        public void LayersOfASheet_BoundNothing_AndShellsInEachOther_Do()
        {
            DMesh3 body = Box(0, 2);
            DMesh3 high(DMesh3 m, double z) { MeshTransforms.Translate(m, 0, 0, z); return m; }
            Assert.False(Bounds(body, Sheet(5)));
            // four layers of one sheet that run the same way: the winding number is 2 in size beside them
            Assert.False(Bounds(body, Enumerable.Range(0, 4).Select(k => high(Sheet(5), 1e-6 * k)).ToArray()));
            // two sheets with space between them are a flat box without its sides
            Assert.True(Bounds(body, Sheet(5), high(Sheet(5), 0.04)));
            Assert.True(Bounds(body, Walls(5, 0.4, 0.01, false)));
            Assert.True(Bounds(body, Walls(5, 0.4, 0.01, true)));
            // twice the same, a little smaller: the rays from inside both are even
            Assert.True(Bounds(body, Walls(5, 0.4, 0.01, false), Walls(5, 0.3999, 0.01, false)));
            // in the solid that is kept nothing is missing
            DMesh3 inside = Walls(0, 0.4, 0.01, false);
            Assert.False(Bounds(body, inside));
            // walls that nobody names as lost: missing in the result, or there and only a little smaller
            DMesh3 walls = Walls(5, 0.4, 0.01, false), sheet = Sheet(7), all = Join(sheet, walls, body);
            var named = new[] { new MeshRobustRepair.LostPart { Bounds = sheet.CachedBounds, TriangleIds = Enumerable.Range(0, 32).ToList() } };
            Assert.True(MeshRobustRepairLostSheets.BoundASolid(all, body, named, () => false));
            Assert.False(MeshRobustRepairLostSheets.BoundASolid(all, Join(body, Box(5, 0.39)), named, () => false));
            // a cancel is no permission
            Assert.True(MeshRobustRepairLostSheets.BoundASolid(Join(body, Sheet(5)), body, new[] { new MeshRobustRepair.LostPart { Bounds = Sheet(5).CachedBounds, TriangleIds = Enumerable.Range(12, 32).ToList() } }, () => true));
        }
    }
}
