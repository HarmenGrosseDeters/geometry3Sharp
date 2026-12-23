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
            int left;
            DMesh3 outward = Join(Box(0, 10), Box(1, 9), Box(2, 8), Box(4, 6), Box(20, 21));
            Assert.Equal(2, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(1, 9), Box(2, 8), Hollow(4, 6), Hollow(20, 21)), outward, out _));
            Assert.Equal(1000.0 - 512 + 216 - 8 + 1, Invariance.Volume(outward), 9);
            // nothing of the component is left as it was: no word about it
            outward = Join(Box(0, 10), Box(4, 6));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(4, 6.5)), outward, out _));
            Assert.Equal(1008.0, Invariance.Volume(outward), 9);
            // the same beside a hollow space that is known, and around a known solid
            outward = Join(Box(0, 10), Box(4, 6), Box(1, 2));
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(4, 6.5), Hollow(1, 2)), outward, out _));
            Assert.Equal(1007.0, Invariance.Volume(outward), 9);
            outward = Join(Box(0, 10), Box(4, 6), Box(20, 30), Box(22, 23));
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10.5), Box(4, 6), Box(20, 30), Hollow(22, 23)), outward, out _));
            Assert.Equal(2007.0, Invariance.Volume(outward), 9);
            // which corner a triangle starts with does not matter
            for (int file = 0; file < 3; ++file)
                for (int copy = 0; copy < 3; ++copy) {
                    outward = Join(Box(0, 10), LeastCornerAt(Box(4, 6), copy));
                    Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), LeastCornerAt(Hollow(4, 6), file)), outward, out _));
                    Assert.Equal(992.0, Invariance.Volume(outward), 9);
                }
            // two that cross: in it is a component of which most of the area is (a drilled hole, 5/7 of it here), else both are solids
            foreach (double top in new[] { 12, 17 }) {
                DMesh3 bar = Box(new Vector3d(1, 1, 5), new Vector3d(2, 2, top)), beside = Box(new Vector3d(20, 0, 0), new Vector3d(21, 1, top));
                outward = Join(Box(0, 10), bar, beside);
                Assert.Equal(top == 12 ? 1 : 0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Reversed(new DMesh3(bar)), beside), outward, out left));
                Assert.Equal(0, left);
            }
            // (by area: most triangles of this one are outside)
            DMesh3 drill = Box(new Vector3d(1, 1, 5), new Vector3d(2, 2, 12));
            for (int i = 0; i < 12; ++i)
                drill.PokeTriangle(drill.TriangleIndices().First(t => drill.GetTriCentroid(t).z == 12), out _);
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Reversed(new DMesh3(drill))), Join(Box(0, 10), drill), out _));
            // the same body twice, once turned inward (a surface stored two-sided): nothing would be left of it
            outward = Join(Box(0, 10), Box(0, 10));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Hollow(0, 10)), outward, out _));
            // (the winding number on the surface is 0.5 up to rounding, so many shapes)
            for (int i = 0; i < 300; ++i) {
                DMesh3 body = Box(-0.3, 1);
                MeshTransforms.Rotate(body, Vector3d.Zero, new Quaterniond(new Vector3d(1, 0.3 * i, 2).Normalized, 7.7 * i));
                outward = Join(body, body);
                Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(body, Reversed(new DMesh3(body))), outward, out _));
            }
            // a wall that lost triangles: a hollow space if more than half of it is left, else unclear
            for (int kept = 1; kept < 12; ++kept) {
                DMesh3 wall = Hollow(4, 6);
                for (int t = kept; t < 12; ++t)
                    wall.RemoveTriangle(t);
                outward = Join(Box(0, 10), Box(4, 6));
                Assert.Equal(kept > 6 ? 1 : 0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), new DMesh3(wall, true)), outward, out left));
                Assert.Equal(kept > 6 ? 0 : 1, left);
            }
            // two loose triangles that the repair closed to a sliver: no hollow space; with all four it is one, however thin
            foreach (double height in new[] { 1e-7, 1e-5, 1e-4 })
                foreach (int[] kept in new[] { new[] { 0, 1 }, new[] { 2, 3 }, new[] { 0, 1, 2, 3 } }) {
                    var sliver = new DMesh3();
                    foreach (Vector3d v in new[] { new Vector3d(4, 4, 5), new Vector3d(6, 4, 5), new Vector3d(6, 6, 5 + height), new Vector3d(4, 6, 5) })
                        sliver.AppendVertex(v);
                    foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 3, 2), new Index3i(1, 2, 3), new Index3i(0, 1, 3) })
                        sliver.AppendTriangle(t);
                    if (Invariance.Volume(sliver) < 0)
                        sliver.ReverseOrientation();
                    DMesh3 file = Reversed(new DMesh3(sliver));
                    for (int t = 0; t < 4; ++t)
                        if (!kept.Contains(t))
                            file.RemoveTriangle(t);
                    Assert.Equal(kept.Length == 4 ? 1 : 0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), new DMesh3(file, true)), Join(Box(0, 10), sliver), out left));
                    Assert.Equal(0, left);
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
                Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Reversed(new DMesh3(flat))), Join(Box(0, 10), flat), out _));
            }
            // a thin hollow space is one
            outward = Join(Box(0, 10), Box(new Vector3d(4, 4, 4), new Vector3d(6, 6, 4.00001)));
            Assert.Equal(1, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Reversed(Box(new Vector3d(4, 4, 4), new Vector3d(6, 6, 4.00001)))), outward, out _));
            // a hollow space in two solids makes one of them, and one in that hollow space none
            outward = Join(Box(0, 10), Box(1, 9), Box(2, 8), Box(3, 7));
            Assert.Equal(2, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Box(1, 9), Hollow(2, 8), Hollow(3, 7)), outward, out _));
            Assert.True(Math.Abs(new DMeshAABBTree3(outward, true).WindingNumber(new Vector3d(5, 5, 5.1))) < 1e-9);
            // one that is no solid after the repair stays as the repair left it
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(Box(0, 10), Box(4, 6)), Join(Box(0, 10), Hollow(4, 6)), out _));
            // the same with a box in that of the corner: 3/4 of its area is in the solid, or 1/7
            foreach (double min in new[] { 1, 1.7 }) {
                DMesh3 across = Box(new Vector3d(min, min, 1), new Vector3d(3, 3, 3));
                outward = Join(Corner(), across);
                Assert.Equal(min == 1 ? 1 : 0, SolidBooleanPipeline.TurnCavitiesBack(Join(Corner(), Reversed(new DMesh3(across))), outward, out _));
            }
            // the box is around it, the solid is not: two bars that form a corner
            DMesh3 corner = Corner();
            outward = Join(corner, Box(4, 6));
            Assert.Equal(0, SolidBooleanPipeline.TurnCavitiesBack(Join(corner, Hollow(4, 6)), outward, out _));
        }

        static double Volume(DMesh3 given)
        {
            var p = new SolidBooleanPipeline(given, Tool(), Ops.Difference) { InputRepair = Modes.AutoRepair };
            Assert.True(p.Compute(), p.Error);
            return Invariance.Volume(p.Result);
        }

        // every triangle with its own corners, each moved by about 1e-9 of the size: the repair welds them, so no triangle keeps its exact position
        [Theory]
        [InlineData(1e-8)]
        [InlineData(1e-7)]
        public void AFileWithRoundingCracks_KeepsItsHollowSpace(double shift)
        {
            DMesh3 whole = Join(Box(0, 10), Hollow(4, 6)), cracked = new DMesh3();
            var r = new Random(1);
            foreach (int t in whole.TriangleIndices()) {
                Index3i c = whole.GetTriangle(t);
                var v = new int[3];
                for (int k = 0; k < 3; ++k)
                    v[k] = cracked.AppendVertex(whole.GetVertex(c[k]) + shift * new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5));
                cracked.AppendTriangle(v[0], v[1], v[2]);
            }
            Assert.Equal(Side(0, 10) - Side(4, 6), Volume(cracked), 4);
        }

        [Fact]
        public void AHollowSpaceThatLostALargeFace_StaysOne()
        {
            Vector3d min = new Vector3d(2, 2, 4.7), max = new Vector3d(8, 8, 5.3);
            DMesh3 flat = Reversed(Box(min, max));
            foreach (int t in flat.TriangleIndices().Where(t => flat.GetTriNormal(t).z > 0.9).ToArray())
                flat.RemoveTriangle(t);
            Assert.Equal(10, flat.TriangleCount);
            Assert.Equal(Side(0, 10) - 6 * 0.6 * (Cut - 2), Volume(Join(Box(0, 10), flat)), 6);
        }

        [Fact]
        public void AHollowSpaceHalfFilledByAnInsert_StaysHalfEmpty()
        {
            DMesh3 insert = Box(new Vector3d(3, 3, 3), new Vector3d(5, 7, 7));
            Assert.Equal(Side(0, 10) - 16 * (Cut - 5), Volume(Join(Box(0, 10), Open(Hollow(3, 7)), insert)), 6);
        }

        // the same file without the missing triangle gives these volumes
        [Theory]
        [InlineData("drilled through", 4, 4, -1, 6, 6, 11)]
        [InlineData("open to one side", 4, 4, 5, 6, 6, 11)]
        [InlineData("flush with the outside", 4, 4, 8, 6, 6, 10)]
        [InlineData("in a corner", 0, 0, 0, 4, 4, 4)]
        public void AHollowSpaceThatReachesTheOutside_IsAsInTheClosedFile(string what, double x, double y, double z, double X, double Y, double Z)
        {
            DMesh3 hole = Reversed(Box(new Vector3d(x, y, z), new Vector3d(X, Y, Z)));
            double closed = Volume(Join(Box(0, 10), hole)), open = Volume(Join(Open(Box(0, 10)), hole));
            Assert.True(Math.Abs(open - closed) < 1e-6, what + ": " + open + " instead of " + closed);
        }

        // half of the wall is gone: nobody can say what it was. It is filled, and the report says so
        [Fact]
        public void AWallOfWhichHalfIsGone_IsNotFilledSilently()
        {
            // two of the four faces of a tetrahedron
            var wall = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(4, 4, 4), new Vector3d(6, 6, 4), new Vector3d(6, 4, 6), new Vector3d(4, 6, 6) })
                wall.AppendVertex(v);
            wall.AppendTriangle(0, 2, 1);
            wall.AppendTriangle(0, 1, 3);
            foreach (Modes mode in new[] { Modes.AutoRepair, Modes.AutoRepairThenRobust }) {
                var p = new SolidBooleanPipeline(Join(Box(0, 10), wall), Tool(), Ops.Difference) { InputRepair = mode };
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(1, p.Report.RepairedInputs.Single().UnclearHollowSpaces);
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.Contains("may be hollow spaces", p.Report.Route.Single(r => r.Name == "InputRepair").Change);
                p = new SolidBooleanPipeline(Join(Box(0, 10), Open(Hollow(4, 6))), Tool(), Ops.Difference) { InputRepair = mode };
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(0, p.Report.RepairedInputs.Single().UnclearHollowSpaces);
                Assert.False(p.Report.RepairVolumeNotConfirmed);
            }
        }

        // the insert has the walls of the hollow space; the triangle that it lost is there in the wall of the space, the other way round
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void AnInsertThatFillsAHollowSpace_AndLostATriangle_StaysSolid(bool twoBodies)
        {
            DMesh3 around = twoBodies ? Join(Box(0, 10), Box(1, 9)) : Box(0, 10);
            Assert.Equal(Side(0, 10), Volume(Join(around, Hollow(4, 6), Open(Box(4, 6)))), 6);
        }

        // two hollow spaces that cross: the closed file is refused (InsideOutInput), so the open one may not come out with both filled
        [Fact]
        public void TwoHollowSpacesThatCross_AreNotFilledSilently()
        {
            DMesh3 spaces = Join(Reversed(Box(new Vector3d(3, 4, 4), new Vector3d(7, 6, 6))), Reversed(Box(new Vector3d(4, 3, 4.3), new Vector3d(6, 7, 6.3))));
            var p = new SolidBooleanPipeline(Join(Open(Box(0, 10)), spaces), Tool(), Ops.Difference) { InputRepair = Modes.AutoRepair };
            Assert.True(p.Compute() == false || p.Report.RepairVolumeNotConfirmed || Invariance.Volume(p.Result) < Side(0, 10) - 1, "filled, volume " + (p.Result == null ? 0 : Invariance.Volume(p.Result)));
        }

        // walls that lie on each other: a solid that fills a hollow space exactly and has a hollow space itself (#3446). Each wall is there both ways. (Tool() leaves 503 of the full box and 498.88 with the space 4..6)
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(3)]
        public void AnInsertWithAHollowSpace_KeepsIt(int damaged)
        {
            DMesh3[] parts = { Box(0, 10), Hollow(3, 7), Box(3, 7), Hollow(4, 6) };
            parts[damaged] = Open(parts[damaged]);
            Assert.Equal(498.88, Volume(Join(parts)), 6);
            Array.Reverse(parts);
            Assert.Equal(498.88, Volume(Join(parts)), 6);
        }

        // a body stored twice and boxes stored more than once in it: only as many copies are turned as face inward in the file. The closed files count the same (503: solid, 498.88: hollow)
        [Theory]
        [InlineData(2, 1, 0, 503)]
        [InlineData(2, 2, 1, 503)]
        [InlineData(2, 2, 0, 498.88)]
        [InlineData(1, 2, 1, 498.88)]
        [InlineData(1, 1, 1, 503)]
        public void PartsStoredMoreThanOnce_AreTurnedAsOftenAsInTheFile(int bodies, int inward, int outward, double expected)
        {
            var parts = new List<DMesh3>();
            for (int i = 0; i < inward; ++i)
                parts.Add(Hollow(4, 6));
            for (int i = 0; i < outward; ++i)
                parts.Add(Box(4, 6));
            for (int i = 0; i < bodies; ++i)
                parts.Add(Box(0, 10));
            for (int first = 0; first < 2; ++first) {
                DMesh3 closed = Join(parts.ToArray());
                var p = new SolidBooleanPipeline(closed, Tool(), Ops.Difference);
                Assert.True(p.Compute(), p.Error);
                Assert.Equal(expected, Invariance.Volume(p.Result), 6);
                DMesh3[] open = parts.ToArray();
                open[first == 0 ? parts.Count - 1 : 0] = Open(Box(0, 10));
                Assert.Equal(expected, Volume(Join(open)), 6);
                parts.Reverse();
            }
        }

        // a box of n x n x height cells of side 2 / n, each with its own triangles
        static DMesh3 CellBox(int n, int height, bool inward)
        {
            var m = new DMesh3();
            var ids = new Dictionary<Vector3i, int>();
            Func<int[], int> corner = c => {
                var at = new Vector3i(c[0], c[1], c[2]);
                if (ids.TryGetValue(at, out int v) == false)
                    ids[at] = v = m.AppendVertex(2.0 / n * new Vector3d(c[0], c[1], c[2]));
                return v;
            };
            int[] size = { n, n, height };
            for (int axis = 0; axis < 3; ++axis)
                foreach (bool far in new[] { false, true }) {
                    int u = (axis + 1) % 3, w = (axis + 2) % 3;
                    for (int i = 0; i < size[u]; ++i)
                        for (int j = 0; j < size[w]; ++j) {
                            var q = new int[4];
                            for (int k = 0; k < 4; ++k) {
                                var c = new int[3];
                                c[axis] = far ? size[axis] : 0;
                                c[u] = i + (k == 1 || k == 2 ? 1 : 0);
                                c[w] = j + (k >= 2 ? 1 : 0);
                                q[k] = corner(c);
                            }
                            bool way = far != inward;
                            m.AppendTriangle(q[0], way ? q[1] : q[2], way ? q[2] : q[1]);
                            m.AppendTriangle(q[0], way ? q[2] : q[3], way ? q[3] : q[2]);
                        }
                }
            return m;
        }

        // a solid that fills a hollow space only in part, with most of its walls in common, in any order in the file: the rest stays hollow
        [Fact]
        public void InsertThatFillsMostOfAHollowSpace_LeavesTheRestHollow()
        {
            var body = new TrivialBox3Generator() { Box = new Box3d(Vector3d.One, 5 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
            if (MeshMeasurements.VolumeArea(body, body.TriangleIndices(), body.GetVertex).x < 0)
                body.ReverseOrientation();
            foreach (int height in new[] { 1, 3, 4 }) {
                DMesh3[] parts = { body, CellBox(4, 4, true), CellBox(4, height, false) };
                foreach (int[] order in new[] { new[] { 0, 1, 2 }, new[] { 0, 2, 1 }, new[] { 2, 1, 0 }, new[] { 1, 2, 0 } }) {
                    var file = new DMesh3();
                    foreach (int k in order)
                        MeshEditor.Append(file, parts[k]);
                    file.RemoveTriangle(0);
                    var far = new TrivialBox3Generator() { Box = new Box3d(100 * Vector3d.One, 0.5 * Vector3d.One), NoSharedVertices = false }.Generate().MakeDMesh();
                    var p = new SolidBooleanPipeline(file, far, ExactMeshBoolean.Operations.Union) { InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair };
                    Assert.True(p.Compute(), p.Error);
                    double volume = MeshMeasurements.VolumeArea(p.Result, p.Result.TriangleIndices(), p.Result.GetVertex).x;
                    Assert.Equal(1000 - 8 + 2.0 * height + 1, volume, 6);
                }
            }
        }

        // solids side by side in a body, each with its walls in common with the next: the one in the middle has no wall alone, and it is no hollow space
        [Theory]
        [InlineData(0)]
        [InlineData(13)]
        [InlineData(27)]
        public void ABlockOfSolidsWithCommonWalls_StaysSolid(int damaged)
        {
            var parts = new List<DMesh3>();
            for (int i = 0; i < 27; ++i) {
                parts.Add(CellBox(1, 1, false));
                MeshTransforms.Translate(parts[i], 2 * new Vector3d(1 + i % 3, 1 + i / 3 % 3, 1 + i / 9));
            }
            parts.Add(Box(0, 10));
            parts[damaged] = Open(parts[damaged]);
            Assert.Equal(503, Volume(Join(parts.ToArray())), 6);
            parts.Reverse();
            Assert.Equal(503, Volume(Join(parts.ToArray())), 6);
        }

        // hollow cells side by side in a body: a cell can share three or more of its six walls
        [Theory]
        [InlineData(3, 2, 1)]
        [InlineData(2, 2, 2)]
        [InlineData(3, 3, 3)]
        public void ABlockOfHollowCellsWithCommonWalls_StaysHollow(int nx, int ny, int nz)
        {
            var parts = new List<DMesh3>() { Box(0, 10) };
            for (int i = 0; i < nx * ny * nz; ++i) {
                parts.Add(CellBox(1, 1, true));
                MeshTransforms.Translate(parts[i + 1], 2 * new Vector3d(1 + i % nx, 1 + i / nx % ny, 1 + i / (nx * ny)));
            }
            // (what Tool() leaves of the cells: they begin at x = 2)
            double solid = 100 * Cut - 4 * ny * nz * Math.Min(2 * nx, Cut - 2);
            foreach (int damaged in new[] { 0, 1, nx * ny * nz }) {
                var file = parts.ToArray();
                file[damaged] = Open(file[damaged]);
                Assert.Equal(solid, Volume(Join(file)), 6);
                Array.Reverse(file);
                Assert.Equal(solid, Volume(Join(file)), 6);
            }
        }
    }
}
