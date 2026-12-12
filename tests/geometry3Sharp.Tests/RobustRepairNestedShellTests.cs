using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// #1566: a closed shell oriented outward inside another outward shell was read as a cavity (parity of nesting), the volume reference got the same
    /// flip, so the result was hollow with Apply() true and both IoUs 1. #2609 (owner, 2026-12-11): the repair now reads the shells by the nonzero rule
    /// (they merge into the union) and reports the shells the two readings treat differently (ComponentsFlippedByNesting); Apply() is false with
    /// ResultReason NestingAmbiguous only where the parity reading (a cavity) differs from the union by more than half of it (an inner shell of more than
    /// half of the volume: a hollow body whose inner wall has the wrong orientation). A real cavity (inner shell inward) is
    /// unchanged. The new public members are read by reflection, so that this file compiles against the base branch's library (the tests fail there).
    /// </summary>
    public class RobustRepairNestedShellTests
    {
        readonly ITestOutputHelper output;
        public RobustRepairNestedShellTests(ITestOutputHelper output) { this.output = output; }

        static DMesh3 Box(Vector3d c, double h)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(c, new Vector3d(h, h, h)), NoSharedVertices = false };
            g.Generate();
            return g.MakeDMesh();
        }

        // the outer cube (half size 1, volume 8) with an inner cube of the given half size; inward: the inner cube is reversed (a real cavity)
        static DMesh3 Nested(double inner, bool inward)
        {
            DMesh3 m = Box(new Vector3d(1, 1, 1), 1.0);
            DMesh3 n = Box(new Vector3d(1, 1, 1), inner);
            if (inward) n.ReverseOrientation(false);
            MeshEditor.Append(m, n);
            return m;
        }

        static MeshRobustRepair Run(DMesh3 input)
        {
            var r = new MeshRobustRepair(new DMesh3(input)) { MeasureResultVolumeIoU = true };
            r.Apply();
            return r;
        }

        static int Flipped(MeshRobustRepair r)
        {
            PropertyInfo p = typeof(MeshRobustRepair).GetProperty("ComponentsFlippedByNesting");
            Assert.True(p != null, "MeshRobustRepair.ComponentsFlippedByNesting does not exist");
            return (int)p.GetValue(r);
        }

        static string AmbiguousText()
        {
            FieldInfo f = typeof(MeshRobustRepair).GetField("NestingAmbiguous");
            Assert.True(f != null, "MeshRobustRepair.NestingAmbiguous does not exist");
            return (string)f.GetRawConstantValue();
        }

        public static IEnumerable<object[]> Sizes() { yield return new object[] { 0.2 }; yield return new object[] { 0.5 }; yield return new object[] { 0.8 }; }

        [Theory]
        [MemberData(nameof(Sizes))]
        public void OutwardInnerShell_IsReported_AndNotAcceptedAsACavity(double inner)
        {
            MeshRobustRepair r = Run(Nested(inner, false));
            double innerVolume = Math.Pow(2 * inner, 3), v = Invariance.Volume(r.Mesh);
            output.WriteLine(inner + ": reason='" + r.ResultReason + "' volume " + v + " flipped " + Flipped(r));
            Assert.Equal(1, Flipped(r));
            if (innerVolume / 8 > 0.5) {
                // the cavity reading differs from the union of the shells by more than half of it: not accepted silently
                Assert.StartsWith(AmbiguousText(), r.ResultReason);
            } else {
                // up to half of the volume: the shells merge (the nonzero rule), counted only; the result is the solid, not the hollow one
                Assert.Equal("", r.ResultReason);
                Assert.True(v > 8 - 1e-6 || Math.Abs(v - 8) < 1e-6 || v > 8 - innerVolume + 1e-6, "volume " + v);
                Assert.True(r.ResultVolumeIoU >= 0.99, "" + r.ResultVolumeIoU);
            }
        }

        [Theory]
        [MemberData(nameof(Sizes))]
        public void RealCavity_StaysAsItWas_NothingReported(double inner)
        {
            MeshRobustRepair r = Run(Nested(inner, true));
            Assert.Equal("", r.ResultReason);
            Assert.Equal(0, Flipped(r));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Mesh));
            Assert.Equal(8 - Math.Pow(2 * inner, 3), Invariance.Volume(r.Mesh), 6);
            Assert.True(r.ResultVolumeIoU >= 0.99, "" + r.ResultVolumeIoU);
        }

        [Fact]
        public void OutwardInnerShell_Reuse_SameResultTwice()
        {
            DMesh3 input = Nested(0.5, false);
            var r = new MeshRobustRepair(new DMesh3(input));
            bool a = r.Apply();
            string reason = r.ResultReason;
            int n = Flipped(r);
            r.Mesh = new DMesh3(input);
            bool b = r.Apply();
            Assert.Equal(a, b);
            Assert.Equal(reason, r.ResultReason);
            Assert.Equal(n, Flipped(r));
            Assert.Equal(1, n);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void OutwardInnerShell_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Nested(0.5, false);
            MeshRobustRepair id = Run(input);
            MeshRobustRepair r = Run(Invariance.Transformed(input, s));
            Assert.Equal(Flipped(id), Flipped(r));
            Assert.Equal(id.ResultReason, r.ResultReason);
            if (s.IsExact) {
                Assert.Equal(id.Mesh.VertexCount, r.Mesh.VertexCount);
                Assert.Equal(id.Mesh.TriangleCount, r.Mesh.TriangleCount);
                var a = id.Mesh.VertexIndices().ToArray();
                var b = r.Mesh.VertexIndices().ToArray();
                for (int i = 0; i < a.Length; ++i) {
                    Vector3d p = id.Mesh.GetVertex(a[i]), q = r.Mesh.GetVertex(b[i]) / s.Scale;
                    Assert.True(p.x == q.x && p.y == q.y && p.z == q.z, s.Name + ": vertex " + i);
                }
                Assert.Equal(BitConverter.DoubleToInt64Bits(id.ResultVolumeIoU), BitConverter.DoubleToInt64Bits(r.ResultVolumeIoU));
            }
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void RealCavity_Invariance(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 input = Nested(0.8, true);
            MeshRobustRepair id = Run(input);
            MeshRobustRepair r = Run(Invariance.Transformed(input, s));
            Assert.Equal(0, Flipped(r));
            Assert.Equal("", r.ResultReason);
            Assert.Equal(id.Mesh.TriangleCount, r.Mesh.TriangleCount);
            Assert.Equal(1.0, Invariance.Volume(r.Mesh) / (s.Scale * s.Scale * s.Scale) / Invariance.Volume(id.Mesh), 6);
        }

        // each triangle with its own vertices, every 3rd reversed (#1548) on the nested cubes (#1566): the orientation of each shell is lost, its
        // per component consistent orientation is the larger patch of its triangles
        static DMesh3 FlippedSoup(DMesh3 m)
        {
            var soup = new DMesh3();
            int i = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                int a = soup.AppendVertex(m.GetVertex(t.a)), b = soup.AppendVertex(m.GetVertex(t.b)), c = soup.AppendVertex(m.GetVertex(t.c));
                if (i++ % 3 == 2) soup.AppendTriangle(a, c, b);
                else soup.AppendTriangle(a, b, c);
            }
            return soup;
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(0.8)]
        public void FlippedSoupOfNestedCubes_OutwardInner_IsAmbiguousOnlyAboveHalf(double inner)
        {
            // the weld and the orientation of #1548 recover the outward shells, and #1566 sees their nesting: merged up to half of the volume
            MeshRobustRepair r = Run(FlippedSoup(Nested(inner, false)));
            Assert.Equal(1, Flipped(r));
            if (inner > 0.7)
                Assert.StartsWith(AmbiguousText(), r.ResultReason);
            else
                Assert.DoesNotContain(AmbiguousText(), r.ResultReason);      // (the soup has its own reasons, not the nesting)
        }

        [Theory]
        [InlineData(0.5)]
        [InlineData(0.8)]
        public void FlippedSoupOfNestedCubes_InwardInner_IsTheCavity(double inner)
        {
            MeshRobustRepair r = Run(FlippedSoup(Nested(inner, true)));
            Assert.Equal(0, Flipped(r));
            Assert.Equal("", r.ResultReason);
            Assert.Equal(8 - Math.Pow(2 * inner, 3), Invariance.Volume(r.Mesh), 6);
        }

        // the input is ambiguous (#2609: the inner shell is 51 % of the volume), so it is refused by every path, also where the result is the solid union
        // (the alpha wrap of the input), which the nonzero rule reads as the shells do; the result stays in Mesh
        [Fact]
        public void WrapResultThatFollowsTheUnion_IsRefusedWithTheInput()
        {
            var r = new MeshRobustRepair(Nested(0.8, false)) { RepairF = x => new DMesh3(), ExactResolve = false, SolidifyResolution = 4 };
            bool ok = r.Apply();
            Assert.Equal(1, Flipped(r));
            Assert.Contains(r.ResultPath, new[] { MeshRobustRepair.ResultPaths.AlphaWrap, MeshRobustRepair.ResultPaths.Solidify });
            Assert.True(Invariance.Volume(r.Mesh) > 7.9, "volume " + Invariance.Volume(r.Mesh));      // (solid: no cavity of volume 4.096)
            Assert.False(ok);
            Assert.StartsWith(AmbiguousText(), r.ResultReason);
        }

        [Fact]
        public void FallbackResult_OfAnAmbiguousInput_IsRefused_AndSolid()
        {
            var r = new MeshRobustRepair(Nested(0.8, false)) { RepairF = x => new DMesh3(), ExactResolve = false, SolidifyResolution = 64 };
            Assert.False(r.Apply());
            Assert.StartsWith(AmbiguousText(), r.ResultReason);
            Assert.Equal(8.0, Invariance.Volume(r.Mesh), 1);
        }
    }
}
