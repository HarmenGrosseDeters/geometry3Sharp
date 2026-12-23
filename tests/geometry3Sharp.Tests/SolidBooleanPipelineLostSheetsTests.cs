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
            var p = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalCache = cache };
            p.Compute();
            return p;
        }

        static void Marked(SolidBooleanPipeline p, double volume, int sheets, int input = 0)
        {
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, p.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.Equal(1, Invariance.Volume(p.Result) / volume, 1e-6);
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

        // open by 0.25 to 0.45 of its area: it can be a solid with a large hole, and nobody knows which. Refused, also beside a sheet (the repair would close this one: a stand-in loses it)
        [Fact]
        public void ALostPartThatMayBeASolid_IsRefused()
        {
            DMesh3 tube = Tube(5, 0.1, 0.3);
            Assert.InRange(SolidBooleanPipeline.OpenShare(tube), 0.25, 0.45);
            foreach (double limit in new[] { 0.45, 0.2 })
                foreach (bool sheet in new[] { false, true }) {
                    var p = new SolidBooleanPipeline(sheet ? Open(Sheet(7), tube) : Open(tube), Tool(), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalMaxOpenShare = limit };
                    p.RobustRepairSetupForTests = r => { if (r.Mesh.TriangleCount == 12) return; r.RepairF = m => Box(0, 2); r.PassThroughCleanParts = false; };
                    Assert.Equal(limit < 0.3, p.Compute());
                    if (limit < 0.3) {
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
            var p = new SolidBooleanPipeline(Open(Sheet(7), Box(5, 0.02)), Tool(), Ops.Union) { RepairOnRefusal = true };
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
    }
}
