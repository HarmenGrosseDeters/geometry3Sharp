using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> An input whose triangles all have zero area is refused with a reason (NoArea); before, the alpha wrap made a thin rod around it and Apply() was true (#3838, owner 2026-12-24) </summary>
    public class MeshRobustRepairNoAreaTests
    {
        static DMesh3 Lines(string kind)
        {
            // (a slanted line: turned or moved, its corners are off it by rounding)
            Vector3d at(double t) => new Vector3d(1 + 0.3 * t, 2 - 0.7 * t, 0.1 * t);
            var m = new DMesh3();
            int V(double t) => m.AppendVertex(at(t));
            for (int i = 0; i < 4; ++i) V(i);
            m.AppendTriangle(0, 1, 2);
            if (kind == "two triangles")
                m.AppendTriangle(1, 3, 2);
            if (kind == "closed") {
                m.AppendTriangle(0, 3, 1);
                m.AppendTriangle(1, 3, 2);
                m.AppendTriangle(2, 3, 0);
            }
            if (kind == "two lines") {
                int a = m.AppendVertex(new Vector3d(0, 9, 0)), b = m.AppendVertex(new Vector3d(1, 9, 0)), c = m.AppendVertex(new Vector3d(1, 9, 0));
                m.AppendTriangle(a, b, c);
            }
            return m;
        }

        static DMesh3 Cube(Vector3d center) => new GridBox3Generator { Box = new Box3d(center, 0.5 * Vector3d.One), EdgeVertices = 2, NoSharedVertices = false }.Generate().MakeDMesh();

        static readonly string[] Kinds = { "one triangle", "two triangles", "closed", "two lines" };

        public static TheoryData<string, string> KindsAndFrames()
        {
            var d = new TheoryData<string, string>();
            foreach (string k in Kinds)
                foreach (Similarity s in Similarity.All())
                    d.Add(k, s.Name);
            return d;
        }

        [Theory, MemberData(nameof(KindsAndFrames))]
        public void WithoutArea_IsRefusedInEveryFrame_AndTwice(string kind, string frame)
        {
            DMesh3 m = Invariance.Transformed(Lines(kind), Similarity.ByName(frame));
            var r = new MeshRobustRepair(m) { MeasureFilledSpace = true };
            for (int run = 0; run < 2; ++run) {
                Assert.False(r.Apply());
                Assert.Equal(MeshRobustRepair.NoArea, r.ResultReason);
                Assert.Equal(MeshRobustRepair.ResultPaths.None, r.ResultPath);
                Assert.Same(m, r.Mesh);
            }
            // (nothing stays for the next input)
            r.Mesh = Invariance.Transformed(Cube(Vector3d.Zero), Similarity.ByName(frame));
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal("", r.ResultReason);
        }

        // a triangle that is thin, not flat, is a surface; and so is a file with one real triangle among flat ones
        [Theory]
        [InlineData(1e-3, false)] [InlineData(1e-9, false)] [InlineData(1e-13, false)] [InlineData(1e-16, true)]
        public void AThinTriangle_IsASurface(double height, bool refused)
        {
            var m = new DMesh3();
            m.AppendTriangle(m.AppendVertex(new Vector3d(0, 1, 0)), m.AppendVertex(new Vector3d(2, 1, 0)), m.AppendVertex(new Vector3d(1, 1, height)));
            var r = new MeshRobustRepair(m) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
            r.Apply();
            Assert.Equal(refused, r.ResultReason == MeshRobustRepair.NoArea);
        }

        // at every scale of the supported range (the square of an area overflows from about 2^280)
        [Theory]
        [InlineData(-190)] [InlineData(300)] [InlineData(380)]
        public void AtExtremeScales_TheAnswerIsTheSame(int power)
        {
            DMesh3 line = Invariance.Transformed(Lines("two triangles"), Similarity.ByName("rotated")), strip = new DMesh3();
            strip.AppendTriangle(strip.AppendVertex(new Vector3d(1, 2, 0)), strip.AppendVertex(new Vector3d(3, 2, 0)), strip.AppendVertex(new Vector3d(2, 2, 1e-3)));
            foreach (DMesh3 m in new[] { line, strip }) {
                MeshTransforms.Scale(m, Math.Pow(2, power));
                var r = new MeshRobustRepair(m) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
                r.Apply();
                Assert.Equal(m == line, r.ResultReason == MeshRobustRepair.NoArea);
            }
        }

        [Fact]
        public void FlatTrianglesBesideASolid_ChangeNothing()
        {
            DMesh3 m = Lines("closed");
            MeshEditor.Append(m, Cube(new Vector3d(20, 0, 0)));
            var r = new MeshRobustRepair(m) { WrapRelativeAlpha = 30, WrapRelativeOffset = 300 };
            r.Apply();
            Assert.NotEqual(MeshRobustRepair.NoArea, r.ResultReason);
        }

        // a boolean that repairs its inputs has no success from the invented rod either
        [Fact]
        public void TheBooleanPipeline_RefusesItToo()
        {
            var p = new SolidBooleanPipeline(new[] { Cube(Vector3d.Zero), Lines("one triangle") }, ExactMeshBoolean.Operations.Union) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust };
            Assert.False(p.Compute());
            Assert.True(p.Result == null || p.Result.TriangleCount == 0);
        }
    }
}
