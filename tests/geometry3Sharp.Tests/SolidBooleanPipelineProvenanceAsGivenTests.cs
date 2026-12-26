using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // SolidBooleanPipeline.ResultProvenance is about the inputs as passed, also where a step of the pipeline changed the
    // meshes the boolean got (#3930 F04, F05)
    public class SolidBooleanPipelineProvenanceAsGivenTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))), NoSharedVertices = false }.Generate().MakeDMesh();

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        // an open square of 2 x 2 cells around the middle of the plane z = 2
        static DMesh3 Sheet(double half)
        {
            var m = new DMesh3();
            for (int y = 0; y <= 2; ++y)
                for (int x = 0; x <= 2; ++x)
                    m.AppendVertex(new Vector3d(2 + (x - 1) * half, 2 + (y - 1) * half, 2));
            for (int y = 0; y < 2; ++y)
                for (int x = 0; x < 2; ++x) {
                    int v = 3 * y + x;
                    m.AppendTriangle(v, v + 1, v + 4);
                    m.AppendTriangle(v, v + 4, v + 3);
                }
            return m;
        }

        // every entry names a triangle of the input, and Reversed says whether the result runs against it
        static int CheckEntries(SolidBooleanPipeline p, IReadOnlyList<DMesh3> inputs)
        {
            Assert.True(p.Status == SolidBooleanPipeline.PipelineStatus.Success, p.Error);
            int named = 0;
            foreach (int t in p.Result.TriangleIndices()) {
                TriangleProvenance s = p.ResultProvenance[t];
                if (s.IsValid == false)
                    continue;
                named++;
                Assert.True(inputs[s.MeshIndex].IsTriangle(s.SourceTriangle), t + " names triangle " + s.SourceTriangle + " of input " + s.MeshIndex);
                double dot = p.Result.GetTriNormal(t).Dot(inputs[s.MeshIndex].GetTriNormal(s.SourceTriangle));
                Assert.True(s.Reversed ? dot < -0.99 : dot > 0.99, t + ": Reversed " + s.Reversed + " at dot " + dot);
            }
            return named;
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SheetExtension_TheAddedStripNamesNothing(bool freeId)
        {
            DMesh3 sheet = Sheet(1.9);
            if (freeId) {
                // a free triangle id below the largest: the extension's strip takes it
                int a = sheet.AppendVertex(new Vector3d(9, 9, 9)), b = sheet.AppendVertex(new Vector3d(9, 9, 10)), c = sheet.AppendVertex(new Vector3d(9, 10, 9));
                int spare = sheet.AppendTriangle(a, b, c);
                int d = sheet.AppendVertex(new Vector3d(8, 8, 8)), e = sheet.AppendVertex(new Vector3d(8, 8, 9)), f = sheet.AppendVertex(new Vector3d(8, 9, 8));
                sheet.AppendTriangle(d, e, f);
                Assert.Equal(MeshResult.Ok, sheet.RemoveTriangle(spare));
                sheet.RemoveTriangle(spare + 1);
            }
            DMesh3[] inputs = { Box(0, 0, 0, 4, 4, 4), sheet };
            var p = new SolidBooleanPipeline(inputs, ExactMeshBoolean.Operations.Difference) {
                InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet },
                SheetExtension = SolidBooleanPipeline.SheetExtensionModes.StatedSheets,
                TrackFaceProvenance = true
            };
            p.Compute();
            int named = CheckEntries(p, inputs);
            // the strip reaches the faces of the box, so some triangles of the result name nothing, the others the box and the sheet
            Assert.InRange(named, 1, p.Result.TriangleCount - 1);
            Assert.Contains(p.Result.TriangleIndices(), t => p.ResultProvenance[t].MeshIndex == 1);
        }

        [Theory]
        [InlineData(10)]        // a part beside the body
        [InlineData(3)]         // a part that comes out of the body
        public void TurnedPart_ReversedIsAboutTheTriangleAsPassed(int at)
        {
            DMesh3 part = Box(at, 3, 3, at + 2.5, 3.5, 3.5);
            part.ReverseOrientation();
            DMesh3[] inputs = { Join(Box(0, 0, 0, 4, 4, 4), part), Box(5, 3, 2, 7, 4, 4) };
            var cache = new SolidBooleanRepairCache();
            for (int run = 0; run < 2; ++run) {
                var p = new SolidBooleanPipeline(inputs, ExactMeshBoolean.Operations.Union) { RepairOnRefusal = true, RepairOnRefusalCache = cache, TrackFaceProvenance = true };
                p.Compute();
                Assert.Single(p.Report.TurnedInputs);
                Assert.Equal(p.Result.TriangleCount, CheckEntries(p, inputs));
                // the turned part's triangles are in the result, and they say Reversed
                Assert.Contains(p.Result.TriangleIndices(), t => p.ResultProvenance[t].MeshIndex == 0 && p.ResultProvenance[t].SourceTriangle >= 12 && p.ResultProvenance[t].Reversed);
            }
        }
    }
}
