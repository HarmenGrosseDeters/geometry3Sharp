using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Ops = g3.ExactMeshBoolean.Operations;
using Modes = gs.SolidBooleanPipeline.InputRepairModes;

namespace geometry3Sharp.Tests
{
    // InputRepair (#1786): MeshAutoRepair orients every component outward. A hollow space of the input stays one, so a cut opens it
    public class SolidBooleanPipelineAutoRepairCavityTests
    {
        const double Cut = 5.03;

        static DMesh3 Box(double a, double b) => Box(new Vector3d(a, a, a), new Vector3d(b, b, b));
        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            DMesh3 m = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(min, max)), NoSharedVertices = false }.Generate().MakeDMesh();
            if (Invariance.Volume(m) < 0)
                m.ReverseOrientation();
            return m;
        }
        static DMesh3 Hollow(double a, double b) { DMesh3 m = Box(a, b); m.ReverseOrientation(); return m; }
        static DMesh3 Open(DMesh3 m) { m.RemoveTriangle(3); return m; }
        static DMesh3 Reversed(DMesh3 m) { m.ReverseOrientation(); return m; }
        static DMesh3 Tool() => Box(new Vector3d(Cut, -20, -20), new Vector3d(30, 30, 30));
        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        // every triangle stored so that its least corner (x, then y, then z) is the one at the place given
        static DMesh3 LeastCornerAt(DMesh3 m, int place)
        {
            var r = new DMesh3();
            foreach (int v in m.VertexIndices())
                r.AppendVertex(m.GetVertex(v));
            foreach (int t in m.TriangleIndices()) {
                Index3i c = m.GetTriangle(t);
                int least = Enumerable.Range(0, 3).OrderBy(k => m.GetVertex(c[k]).x).ThenBy(k => m.GetVertex(c[k]).y).ThenBy(k => m.GetVertex(c[k]).z).First();
                int first = (least - place + 3) % 3;
                r.AppendTriangle(c[first], c[(first + 1) % 3], c[(first + 2) % 3]);
            }
            return r;
        }

        // the cube 0..10 without the block 2..10 at its far corner
        static DMesh3 Corner()
        {
            var e = new ExactMeshBoolean(Box(0, 10), Box(new Vector3d(2, 2, -1), new Vector3d(11, 11, 11)), Ops.Difference);
            Assert.True(e.Compute());
            return e.Result;
        }

        static double Side(double a, double b) => (b - a) * (b - a) * Math.Max(0, Math.Min(b, Cut) - a);

        public static IEnumerable<object[]> Cases()
        {
            foreach (Modes mode in new[] { Modes.AutoRepair, Modes.AutoRepairThenRobust }) {
                yield return new object[] { mode, "hole in the outer shell", Join(Open(Box(0, 10)), Hollow(4, 6)), Side(0, 10) - Side(4, 6) };
                yield return new object[] { mode, "hole in the wall of the hollow space", Join(Box(0, 10), Open(Hollow(4, 6))), Side(0, 10) - Side(4, 6) };
                yield return new object[] { mode, "small", Join(Open(Box(0, 10)), Hollow(4.95, 5.08)), Side(0, 10) - Side(4.95, 5.08) };
                yield return new object[] { mode, "hollow space first in the file", Join(Hollow(4, 6), Open(Box(0, 10))), Side(0, 10) - Side(4, 6) };
                yield return new object[] { mode, "a body in the hollow space", Join(Open(Box(0, 10)), Hollow(2, 8), Box(4, 6)), Side(0, 10) - Side(2, 8) + Side(4, 6) };
                yield return new object[] { mode, "a hollow body in the hollow space", Join(Open(Box(0, 10)), Hollow(1, 9), Box(2, 8), Hollow(4, 6)), Side(0, 10) - Side(1, 9) + Side(2, 8) - Side(4, 6) };
                yield return new object[] { mode, "a body in the hollow space that faces inward", Join(Open(Box(0, 10)), Hollow(2, 8), Hollow(4, 6)), Side(0, 10) - Side(2, 8) + Side(4, 6) };
                yield return new object[] { mode, "an inward shell in two solids", Join(Open(Box(0, 10)), Box(2, 8), Hollow(4, 6)), Side(0, 10) };
                yield return new object[] { mode, "all turned inside out", Reversed(Join(Open(Box(0, 10)), Hollow(4, 6))), Side(0, 10) - Side(4, 6) };
                yield return new object[] { mode, "a second solid inside (nonzero rule)", Join(Open(Box(0, 10)), Box(4, 6)), Side(0, 10) };
                yield return new object[] { mode, "a solid beside that faces inward", Join(Open(Box(0, 10)), Hollow(-3, -1)), Side(0, 10) + Side(-3, -1) };
            }
        }

        [Theory]
        [MemberData(nameof(Cases))]
        public void ACut_OpensTheHollowSpace_AlsoWhenTheInputWasRepaired(Modes mode, string what, DMesh3 given, double volume)
        {
            foreach (Similarity s in Similarity.All()) {
                DMesh3 a = Invariance.Transformed(given, s), before = new DMesh3(a), b = Invariance.Transformed(Tool(), s);
                var p = new SolidBooleanPipeline(a, b, Ops.Difference) { InputRepair = mode };
                double scale = Math.Abs(Invariance.Volume(b)) / Math.Abs(Invariance.Volume(Tool()));
                for (int run = 0; run < 2; ++run) {
                    Assert.True(p.Compute(), what + ": " + p.Error);
                    Assert.Equal("MeshAutoRepair", p.Report.RepairedInputs.Single().Method);
                    double v = Invariance.Volume(p.Result) / scale;
                    Assert.True(Math.Abs(v - volume) < 1e-6 * volume, what + ": volume " + v + " instead of " + volume);
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
                }
                Assert.True(before.IsSameMesh(a, true));
            }
        }

        [Fact]
        public void TurnCavitiesBack_TurnsWhatRunsAgainstTheOutermostComponent()
        {
            DMesh3 outward = Join(Box(0, 10), Box(1, 9), Box(2, 8), Box(4, 6), Box(20, 21));
            Assert.Equal(2, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(1, 9), Box(2, 8), Hollow(4, 6), Hollow(20, 21)), outward));
            Assert.Equal(1000.0 - 512 + 216 - 8 + 1, Invariance.Volume(outward), 9);
            // nothing of the component is left as it was: no word about it
            outward = Join(Box(0, 10), Box(4, 6));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(4, 6.5)), outward));
            Assert.Equal(1008.0, Invariance.Volume(outward), 9);
            // the same beside a hollow space that is known, and around a known solid
            outward = Join(Box(0, 10), Box(4, 6), Box(1, 2));
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(4, 6.5), Hollow(1, 2)), outward));
            Assert.Equal(1007.0, Invariance.Volume(outward), 9);
            outward = Join(Box(0, 10), Box(4, 6), Box(20, 30), Box(22, 23));
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10.5), Box(4, 6), Box(20, 30), Hollow(22, 23)), outward));
            Assert.Equal(2007.0, Invariance.Volume(outward), 9);
            // which corner a triangle starts with does not matter
            for (int file = 0; file < 3; ++file)
                for (int copy = 0; copy < 3; ++copy) {
                    outward = Join(Box(0, 10), LeastCornerAt(Box(4, 6), copy));
                    Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), LeastCornerAt(Hollow(4, 6), file)), outward));
                    Assert.Equal(992.0, Invariance.Volume(outward), 9);
                }
            // two that cross: neither is the hollow space of the other
            var shifted = new Vector3d(5, 5, 5);
            outward = Join(Box(0, 10), Box(shifted, new Vector3d(9, 9, 13)), Box(new Vector3d(-1, -1, -1), new Vector3d(14, 14, 14)));
            DMesh3 inward = Join(Box(0, 10), Reversed(Box(shifted, new Vector3d(9, 9, 13))), Box(new Vector3d(-1, -1, -1), new Vector3d(14, 14, 14)));
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(inward, outward));
            outward = Join(Box(0, 10), Box(new Vector3d(1, 1, 5), new Vector3d(2, 2, 12)), Box(new Vector3d(20, 0, 0), new Vector3d(21, 1, 12)));
            inward = Join(Box(0, 10), Reversed(Box(new Vector3d(1, 1, 5), new Vector3d(2, 2, 12))), Box(new Vector3d(20, 0, 0), new Vector3d(21, 1, 12)));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(inward, outward));
            // the same body twice, once turned inward (a surface stored two-sided): nothing would be left of it
            outward = Join(Box(0, 10), Box(0, 10));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(0, 10)), outward));
            // (the winding number on the surface is 0.5 up to rounding, so many shapes)
            for (int i = 0; i < 300; ++i) {
                DMesh3 body = Box(-0.3, 1);
                MeshTransforms.Rotate(body, Vector3d.Zero, new Quaterniond(new Vector3d(1, 0.3 * i, 2).Normalized, 7.7 * i));
                outward = Join(body, body);
                Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(body, Reversed(new DMesh3(body))), outward));
            }
            // loose triangles in the solid that the repair closed: a sliver, no hollow space (9 of 12 triangles of a cube are exactly 3/4 of it)
            foreach (int kept in new[] { 2, 9 }) {
                DMesh3 loose = Hollow(4, 6);
                for (int t = kept; t < 12; ++t)
                    loose.RemoveTriangle(t);
                outward = Join(Box(0, 10), Box(4, 6));
                Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), new DMesh3(loose, true)), outward));
            }
            // a flat piece stored two-sided: closed, no volume but rounding errors
            for (int i = 0; i < 40; ++i) {
                var flat = new DMesh3();
                var turned = new Quaterniond(new Vector3d(1, 0.3 * i, 2).Normalized, 7.7 * i);
                foreach (Vector3d v in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(1, 1, 0), new Vector3d(0, 1, 0) })
                    flat.AppendVertex(new Vector3d(5, 5, 5) + turned * v);
                flat.AppendTriangle(0, 1, 2);
                flat.AppendTriangle(0, 2, 3);
                flat.AppendTriangle(1, 0, 3);
                flat.AppendTriangle(1, 3, 2);
                Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Reversed(new DMesh3(flat))), Join(Box(0, 10), flat)));
            }
            // a thin hollow space is one
            outward = Join(Box(0, 10), Box(new Vector3d(4, 4, 4), new Vector3d(6, 6, 4.00001)));
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Reversed(Box(new Vector3d(4, 4, 4), new Vector3d(6, 6, 4.00001)))), outward));
            // a hollow space in two solids makes one of them, and one in that hollow space none
            outward = Join(Box(0, 10), Box(1, 9), Box(2, 8), Box(3, 7));
            Assert.Equal(2, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Box(1, 9), Hollow(2, 8), Hollow(3, 7)), outward));
            Assert.True(Math.Abs(new DMeshAABBTree3(outward, true).WindingNumber(new Vector3d(5, 5, 5.1))) < 1e-9);
            // one that is no solid after the repair stays as the repair left it
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Box(4, 6)), Join(Box(0, 10), Hollow(4, 6))));
            // a component whose box lies in that of the corner, while it crosses the corner's face
            outward = Join(Corner(), Box(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3)));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Corner(), Reversed(Box(new Vector3d(1, 1, 1), new Vector3d(3, 3, 3)))), outward));
            // the box is around it, the solid is not: two bars that form a corner
            DMesh3 corner = Corner();
            outward = Join(corner, Box(4, 6));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(corner, Hollow(4, 6)), outward));
        }
    }
}
