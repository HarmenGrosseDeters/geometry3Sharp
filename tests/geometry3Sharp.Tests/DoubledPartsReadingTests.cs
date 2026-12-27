using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// ReadOneSide of MeshOffset, ExactMeshMinkowskiSum, SolidFracture and ExactMeshBoolean (#3729): solids stored with both sides of every triangle, which cancel to nothing in a winding number.
    /// SolidPlaneCut has tests of its own
    /// </summary>
    public class DoubledPartsReadingTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) }.Generate().MakeDMesh();

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                new MeshEditor(m).AppendMesh(p);
            return m;
        }

        static DMesh3 BothSides(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return Join(m, r);
        }

        static readonly DMesh3 First = Box(0, 0, 0, 2, 2, 2), Second = Box(4, 0, 0, 6, 2, 2);
        static DMesh3 Tool() => Box(0, 0, 0, 0.5, 0.5, 0.5);
        static List<Vector3d> Seeds() => new List<Vector3d> { new Vector3d(0.3, 0.5, 0.7), new Vector3d(1.6, 1.1, 0.4), new Vector3d(4.3, 0.6, 1.2), new Vector3d(5.5, 1.4, 1.1), new Vector3d(5, 0.4, 0.3) };

        // what an operation gives: the meshes of the result, the entry of the input, and the mesh it holds afterwards
        sealed class Outcome { public bool Ok; public string Status; public List<DMesh3> Meshes; public SolidBooleanDoubledInput Doubled; public DMesh3 Held; }

        static Outcome Run(string operation, DMesh3 m, bool readOneSide) => Run(operation, m, readOneSide, Similarity.Identity);

        static Outcome Run(string operation, DMesh3 m, bool readOneSide, Similarity f)
        {
            DMesh3 tool = Invariance.Transformed(Tool(), f);
            switch (operation) {
                case "offset": case "inset": {
                    var o = new MeshOffset(m, f.ApplyLength(operation == "offset" ? 0.2 : -0.2)) { ReadOneSide = readOneSide, RelativeCellSize = 0.5 };
                    bool ok = o.Compute();
                    return new Outcome { Ok = ok, Status = o.ResultStatus.ToString(), Meshes = new List<DMesh3> { o.Result }, Doubled = o.DoubledInput, Held = o.Mesh };
                }
                case "minkowski": case "minkowski, second": {
                    bool second = operation != "minkowski";
                    var o = new ExactMeshMinkowskiSum(second ? tool : m, second ? m : tool) { ReadOneSide = readOneSide };
                    bool ok = o.Compute();
                    Assert.Null(second ? o.DoubledInputA : o.DoubledInputB);
                    return new Outcome { Ok = ok, Status = o.Status.ToString(), Meshes = new List<DMesh3> { o.Result }, Doubled = second ? o.DoubledInputB : o.DoubledInputA, Held = second ? o.MeshB : o.MeshA };
                }
                case "boolean": case "boolean, list": {
                    ExactMeshBoolean o = operation == "boolean" ? new ExactMeshBoolean(m, tool, ExactMeshBoolean.Operations.Union) : new ExactMeshBoolean(new[] { tool, m }, ExactMeshBoolean.AtLeast(1));
                    o.ReadOneSide = readOneSide;
                    bool ok = o.Compute();
                    SolidBooleanDoubledInput d = o.DoubledInputs?.Single();
                    Assert.True(d == null || d.Index == (operation == "boolean" ? 0 : 1));
                    return new Outcome { Ok = ok, Status = o.Status.ToString(), Meshes = new List<DMesh3> { o.Result }, Doubled = d, Held = operation == "boolean" ? o.MeshA : o.Meshes[1] };
                }
                default: {
                    var o = new SolidFracture(m, Seeds().ConvertAll(f.Apply)) { ReadOneSide = readOneSide };
                    bool ok = o.Compute();
                    return new Outcome { Ok = ok, Status = o.Status.ToString(), Meshes = o.Pieces.Select(p => p.Mesh).ToList(), Doubled = o.DoubledInput, Held = o.Solid };
                }
            }
        }

        static double Volume(Outcome o) => o.Meshes.Sum(Invariance.Volume);

        static void AssertSame(Outcome a, Outcome b)
        {
            Assert.Equal((a.Ok, a.Status, a.Meshes.Count), (b.Ok, b.Status, b.Meshes.Count));
            for (int i = 0; i < a.Meshes.Count; ++i) {
                Assert.Equal(a.Meshes[i].VertexIndices().Select(a.Meshes[i].GetVertex), b.Meshes[i].VertexIndices().Select(b.Meshes[i].GetVertex));
                Assert.Equal(a.Meshes[i].TriangleIndices().Select(a.Meshes[i].GetTriangle), b.Meshes[i].TriangleIndices().Select(b.Meshes[i].GetTriangle));
            }
        }

        public static IEnumerable<object[]> Operations => new[] { "offset", "inset", "minkowski", "minkowski, second", "fracture", "boolean", "boolean, list" }.Select(o => new object[] { o });

        [Theory]
        [MemberData(nameof(Operations))]
        public void ADoubledSolid_CountsLikeThePlainOne_InEveryFrame(string operation)
        {
            foreach (Similarity f in Similarity.All())
                foreach (bool alone in operation.EndsWith("set") && f.Name != "identity" ? new[] { false } : new[] { false, true }) {
                    DMesh3 Of(DMesh3 second) => Invariance.Transformed(alone ? second : Join(First, second), f);
                    DMesh3 plain = Of(Second), file = Of(BothSides(Second)), before = new DMesh3(file);
                    Outcome want = Run(operation, plain, true, f), got = Run(operation, file, true, f);
                    Assert.Equal(want.Status, got.Status);
                    Assert.Equal((1, true, false), (got.Doubled.Parts, got.Doubled.ReadOneSide, got.Doubled.UnclearSides));
                    // (a turned box is no longer exactly convex, so the Minkowski sum refuses it there)
                    if (want.Ok == false && operation.StartsWith("minkowski") && f.Name.Contains("rotated"))
                        continue;
                    Assert.True(want.Ok && got.Ok, want.Status);
                    foreach (DMesh3 m in got.Meshes)
                        Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
                    Assert.InRange(Volume(got) / Volume(want), 1 - 1e-6, 1 + 1e-6);
                    Assert.Null(want.Doubled);
                    Assert.Same(file, got.Held);
                    Assert.True(before.IsSameMesh(file, true));
                }
        }

        // volumes are products of three lengths: beyond about 2^340 times the usual size (or below 2^-340) they are infinite (or 0), and the part was not seen (#3134)
        [Theory]
        [MemberData(nameof(Operations))]
        public void ADoubledSolid_CountsLikeThePlainOne_AtAnyScale(string operation)
        {
            DMesh3 plain = Join(First, Second), file = Join(First, BothSides(Second));
            foreach (int e in new[] { -500, -345, 300, 345, 500 }) {
                var f = new Similarity("2^" + e, Math.Pow(2, e), Matrix3d.Identity, Vector3d.Zero);
                Outcome want = Run(operation, Invariance.Transformed(plain, f), true, f), got = Run(operation, Invariance.Transformed(file, f), true, f);
                Assert.Equal((want.Ok, want.Status), (got.Ok, got.Status));
                Assert.Equal((1, true, false), (got.Doubled.Parts, got.Doubled.ReadOneSide, got.Doubled.UnclearSides));
                // (what an operation itself does at such a scale is not the matter here)
                if (want.Ok == false)
                    continue;
                foreach (Outcome o in new[] { want, got })
                    foreach (DMesh3 m in o.Meshes)
                        MeshRepairMetrics.ScaleVertices(m, Math.Pow(2, -e));
                Assert.InRange(Volume(got) / Volume(want), 1 - 1e-6, 1 + 1e-6);
            }
        }

        [Theory]
        [MemberData(nameof(Operations))]
        public void TheMeshAsGiven_LosesIt_AndNamesIt(string operation)
        {
            Outcome both = Run(operation, Join(First, Second), true), given = Run(operation, Join(First, BothSides(Second)), false);
            Assert.True(given.Ok);
            // (nothing is left of it; outward the offset is a shell of 0.2 on both sides of its surface)
            Assert.Equal(operation == "offset" ? Volume(both) - 1.6 * 1.6 * 1.6 : Volume(both) / 2, Volume(given), 1);
            // (the exact boolean does not look for such parts then)
            if (operation.StartsWith("boolean"))
                Assert.Null(given.Doubled);
            else
                Assert.Equal((1, false), (given.Doubled.Parts, given.Doubled.ReadOneSide));
        }

        [Theory]
        [MemberData(nameof(Operations))]
        public void WithoutADoubledPart_TheSwitchChangesNothing(string operation)
        {
            DMesh3 file = Join(First, Second);
            AssertSame(Run(operation, file, false), Run(operation, file, true));
        }

        [Theory]
        [MemberData(nameof(Operations))]
        public void AnOpenDoubledSolid_IsRefused(string operation)
        {
            DMesh3 open = new DMesh3(Second);
            open.RemoveTriangle(0);
            Outcome o = Run(operation, Join(First, BothSides(open)), true);
            Assert.False(o.Ok);
            Assert.Equal(1, o.Doubled.OpenParts);
        }

        static void AssertSame(DMesh3 a, DMesh3 b) { Assert.True(a.IsSameMesh(b, true)); }

        [Fact]
        public void ExactBoolean_SerialEqualsParallel_Repeated()
        {
            DMesh3 file = Join(First, BothSides(Second)), bar = Box(1, 1, 1, 5, 1.5, 1.5);
            var o = new ExactMeshBoolean(file, bar, ExactMeshBoolean.Operations.Difference) { TrackFaceProvenance = true };
            Assert.True(o.Compute());
            DMesh3 first = o.Result;
            Assert.Equal(16 - 0.5, Invariance.Volume(first), 12);
            // (the triangles of the result name those of the caller's mesh)
            Assert.All(o.ResultProvenance.Where(p => p.IsValid && p.MeshIndex == 0), p => Assert.True(file.IsTriangle(p.SourceTriangle)));
            Assert.True(o.Compute());
            AssertSame(first, o.Result);
            bool serial = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = true;
            try {
                Assert.True(o.Compute());
            } finally {
                gParallel.SerialOnThisThread = serial;
            }
            AssertSame(first, o.Result);
            // the entries are those of the last run
            o.ReadOneSide = false;
            Assert.True(o.Compute());
            Assert.Null(o.DoubledInputs);
            Assert.Equal(8 - 0.25, Invariance.Volume(o.Result), 12);
        }

        [Fact]
        public void ExactBoolean_OneAgainstMany_And_Expressions_ReadToo()
        {
            DMesh3 file = Join(First, BothSides(Second)), bar = Box(1, 1, 1, 5, 1.5, 1.5);
            foreach (DMesh3 a in new[] { file, Join(First, Second) }) {
                DMesh3[] cut = ExactMeshBoolean.IntersectEach(a, new[] { bar, BothSides(bar), Second }), left = ExactMeshBoolean.DifferenceEach(a, new[] { bar, BothSides(bar), Second });
                Assert.Equal(new[] { 0.5, 0.5, 8 }, cut.Select(m => Math.Round(Invariance.Volume(m), 9)));
                Assert.Equal(new[] { 15.5, 15.5, 8 }, left.Select(m => Math.Round(Invariance.Volume(m), 9)));
                var alone = new ExactMeshBoolean(a, BothSides(bar), ExactMeshBoolean.Operations.Intersection);
                Assert.True(alone.Compute());
                AssertSame(alone.Result, cut[1]);
                // with the switch off, one by one
                Assert.Equal(a == file ? 0.25 : 0.5, Invariance.Volume(ExactMeshBoolean.IntersectEach(a, new[] { bar }, b => b.ReadOneSide = false)[0]), 9);
            }
            Assert.Equal(16, Invariance.Volume(ExactMeshBoolean.Union(new[] { file, BothSides(Box(4.5, 0.5, 0.5, 5, 1, 1)) })), 9);
            Assert.Equal(15.5, Invariance.Volume(ExactMesh.FromDMesh(file).Difference(ExactMesh.FromDMesh(BothSides(bar))).Round()), 9);
        }

        [Fact]
        public void ExactBoolean_ASheet_IsUsedAsGiven()
        {
            // a closed box as a sheet stays what it is: the role is the caller's statement
            var o = new ExactMeshBoolean(First, BothSides(Second), ExactMeshBoolean.Operations.Difference) { Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet } };
            o.Compute();
            Assert.Null(o.DoubledInputs);
        }

        [Fact]
        public void ExactBoolean_WithTriangleWeights_UsesTheInputAsGiven()
        {
            // the weights say how often each triangle counts
            DMesh3 file = Join(First, BothSides(Second));
            var o = new ExactMeshBoolean(file, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union) { TriangleWeights = Enumerable.Repeat(1, file.MaxTriangleID).ToArray() };
            Assert.True(o.Compute(), o.Error);
            Assert.Null(o.DoubledInputs);
            Assert.Equal(8 + 1, Invariance.Volume(o.Result), 9);
        }

        [Fact]
        public void NoRepeats_IsRight()
        {
            Assert.True(DoubledParts.NoRepeats(new DMesh3()));
            Assert.True(DoubledParts.NoRepeats(Join(First, Second)));
            Assert.False(DoubledParts.NoRepeats(Join(First, First)));
            // -0 is the same place as 0
            DMesh3 twice = new DMesh3();
            foreach (double zero in new[] { 0.0, -0.0 }) {
                int v = twice.AppendVertex(new Vector3d(zero, 1, 2));
                twice.AppendVertex(new Vector3d(1, zero, 2));
                twice.AppendVertex(new Vector3d(1, 2, zero));
                twice.AppendTriangle(v, v + (1 / zero < 0 ? 2 : 1), v + (1 / zero < 0 ? 1 : 2));
            }
            Assert.False(DoubledParts.NoRepeats(twice));
            // the same corner coordinates in other places are other triangles
            DMesh3 m = new DMesh3();
            foreach (Vector3d p in new[] { new Vector3d(1, 2, 3), new Vector3d(4, 5, 6), new Vector3d(7, 8, 10), new Vector3d(3, 2, 1), new Vector3d(6, 5, 4), new Vector3d(10, 8, 7) })
                m.AppendVertex(p);
            m.AppendTriangle(0, 1, 2);
            m.AppendTriangle(3, 4, 5);
            Assert.True(DoubledParts.NoRepeats(m));
        }

        [Fact]
        public void Offset_ReadsOnce_ForItsRetries()
        {
            // the finer grid is another MeshOffset on the mesh as read
            DMesh3 file = Join(First, BothSides(Second));
            var o = new MeshOffset(file, 0.2) { FallbackToFinerCell = true };
            for (int run = 0; run < 2; ++run) {
                Assert.True(o.Compute());
                Assert.Equal(1, o.DoubledInput.Parts);
                Assert.Same(file, o.Mesh);
            }
            var plain = new MeshOffset(Join(First, Second), 0.2) { FallbackToFinerCell = true };
            Assert.True(plain.Compute());
            Assert.Equal(plain.FinerCellUsed, o.FinerCellUsed);
            Assert.Equal(Invariance.Volume(plain.Result), Invariance.Volume(o.Result), 9);
        }

        // (every hash table is small enough to have collisions: each doubled tetrahedron has to be found between the other triangles)
        [Fact]
        public void NoRepeats_FindsOneRepeatedTriangle_AmongMany()
        {
            DMesh3 many = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One), EdgeVertices = 14, NoSharedVertices = false }.Generate().MakeDMesh();
            Assert.True(DoubledParts.NoRepeats(many));
            foreach (int t in many.TriangleIndices().ToList()) {
                var m = new DMesh3(many);
                m.AppendTriangle(m.AppendVertex(m.GetTriVertex(t, 1)), m.AppendVertex(m.GetTriVertex(t, 0)), m.AppendVertex(m.GetTriVertex(t, 2)));
                Assert.False(DoubledParts.NoRepeats(m));
            }
        }

        [Fact]
        public void Resolve_TakesTheMeshAsGiven()
        {
            Assert.Equal(8, Invariance.Volume(ExactMeshBoolean.Resolve(Join(First, BothSides(Second)))), 9);
        }

        [Fact]
        public void ExactBoolean_ARebateOfCubes_StaysOne()
        {
            var o = new ExactMeshBoolean(Rebate(), Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(o.Compute(), o.Error);
            Assert.Equal(60 + 1, Invariance.Volume(o.Result), 9);
            Assert.Equal((true, false), (o.DoubledInputs[0].UnclearSides, o.DoubledInputs[0].ReadOneSide));
        }

        [Fact]
        public void IntersectEach_ReadsTheFirstMeshOnce_AndGivesTheSame()
        {
            DMesh3 a = Join(First, BothSides(Second));
            var bodies = new List<DMesh3> { Box(1, 1, 1, 5, 3, 3), Box(3, 0, 0, 4.5, 1, 1), Second };
            var readings = new List<DoubledPartsReading>();
            List<DMesh3> each = ExactMeshBoolean.IntersectEach(a, bodies, b => { lock (readings) readings.Add(b.FirstReading); }).ToList();
            Assert.Equal(3, readings.Count);
            Assert.Single(readings.Distinct());
            for (int i = 0; i < 3; ++i) {
                var one = new ExactMeshBoolean(a, bodies[i], ExactMeshBoolean.Operations.Intersection);
                Assert.True(one.Compute(), one.Error);
                Assert.Equal(Invariance.Volume(one.Result), Invariance.Volume(each[i]));
            }
            // one that takes its inputs as given does not get the read one
            each = ExactMeshBoolean.IntersectEach(a, bodies, b => b.ReadOneSide = false).ToList();
            Assert.Equal(1, Invariance.Volume(each[0]), 9);
            Assert.True(each[2] == null || each[2].TriangleCount == 0);
        }

        // a box of 4 x 4 x 4 cubes without the four along one edge, each stored as a cube inside out. The lids and the walls between the cubes cancel, as in solids with both sides. As given it is right,
        // so a guess must not change it
        static DMesh3 Rebate()
        {
            DMesh3 m = Cubes(0, 0, 0, 4, 4, 4);
            for (int x = 0; x < 4; ++x) {
                DMesh3 cube = Cubes(x, 3, 3, x + 1, 4, 4);
                cube.ReverseOrientation();
                m = Join(m, cube);
            }
            return m;
        }

        [Theory]
        [InlineData("offset")] [InlineData("inset")] [InlineData("minkowski")] [InlineData("minkowski, second")] [InlineData("fracture")]
        public void ARebateOfCubes_StaysOne(string operation)
        {
            Outcome read = Run(operation, Rebate(), true);
            if (operation.StartsWith("minkowski"))      // (takes no mesh that touches itself)
                Assert.Equal((false, Run(operation, Rebate(), false).Status), (read.Ok, read.Status));
            else {
                Assert.True(read.Ok, read.Status);
                AssertSame(Run(operation, Rebate(), false), read);
            }
            Assert.Equal((0, true, false), (read.Doubled.Parts, read.Doubled.UnclearSides, read.Doubled.ReadOneSide));
            if (operation == "fracture")
                Assert.Equal(60, Volume(read), 9);
        }

        [Fact]
        public void PlaneCut_ARebateOfCubes_StaysOne()
        {
            var cut = new SolidPlaneCut(Rebate(), new Vector3d(1.5, 0, 0), Vector3d.AxisX);
            Assert.True(cut.Compute());
            Assert.Equal(60, Invariance.Volume(cut.Kept) + (cut.Removed == null ? 37.5 : Invariance.Volume(cut.Removed)), 9);
            Assert.True(cut.DoubledInput.UnclearSides);
        }

        // a box with two triangles per unit square, with the same diagonal on both sides of a square
        static DMesh3 Cubes(int x0, int y0, int z0, int x1, int y1, int z1)
        {
            var m = new DMesh3();
            var ids = new Dictionary<Vector3d, int>();
            int[] lo = { x0, y0, z0 }, hi = { x1, y1, z1 };
            for (int axis = 0; axis < 3; ++axis) {
                int u = (axis + 1) % 3, v = (axis + 2) % 3;
                foreach (bool top in new[] { false, true })
                    for (int i = lo[u]; i < hi[u]; ++i)
                        for (int j = lo[v]; j < hi[v]; ++j) {
                            int At(int di, int dj)
                            {
                                var p = new Vector3d();
                                p[axis] = top ? hi[axis] : lo[axis];
                                p[u] = i + di;
                                p[v] = j + dj;
                                return ids.TryGetValue(p, out int id) ? id : ids[p] = m.AppendVertex(p);
                            }
                            int a = At(0, 0), b = At(1, 0), c = At(1, 1), d = At(0, 1);
                            m.AppendTriangle(a, top ? b : c, top ? c : b);
                            m.AppendTriangle(a, top ? c : d, top ? d : c);
                        }
            }
            return m;
        }

        [Fact]
        public void Offset_AsGiven_StaysAsGiven_OnTheCoarserGrid()
        {
            MeshOffset Of(DMesh3 m)
            {
                var o = new MeshOffset(m, 0.2) { ReadOneSide = false, RelativeCellSize = 0.02, AllowCoarserCell = true, MaxGridNodes = 500000 };
                Assert.True(o.Compute(), o.ResultStatus.ToString());
                Assert.True(o.CoarserCellUsed);
                return o;
            }
            // (without the inner part of the second solid)
            Assert.Equal(Invariance.Volume(Of(Join(First, Second)).Result) - 1.6 * 1.6 * 1.6, Invariance.Volume(Of(Join(First, BothSides(Second))).Result), 1);
        }

        [Fact]
        public void Minkowski_NamesTheSecondMeshAsTheSecond()
        {
            var o = new ExactMeshMinkowskiSum(Tool(), BothSides(Second));
            Assert.True(o.Compute());
            Assert.Equal(1, o.DoubledInputB.Index);
        }

        // (vertices that no triangle uses are dropped from a copy: it has to be a copy of the mesh as read)
        [Fact]
        public void Fracture_OfAFileWithALooseVertex_ReadsOneSideToo()
        {
            DMesh3 file = Join(First, BothSides(Second));
            file.AppendVertex(new Vector3d(1, 1, 1));
            Outcome want = Run("fracture", Join(First, Second), true), got = Run("fracture", file, true);
            Assert.True(got.Ok, got.Status);
            Assert.Equal(Volume(want), Volume(got), 9);
        }

        // (CutEach reads once for all its cuts; a cut it returned is an object like any other)
        [Fact]
        public void ACutOfCutEach_CanBeComputedAgain_WithAnotherMesh()
        {
            SolidPlaneCut cut = SolidPlaneCut.CutEach(Join(First, BothSides(Second)), new[] { new Vector3d(1, 1, 1) }, new[] { Vector3d.AxisZ })[0];
            Assert.Equal(1, cut.DoubledInput.Parts);
            cut.Mesh = First;
            Assert.True(cut.Compute());
            Assert.Null(cut.DoubledInput);
            Assert.Equal(4, Invariance.Volume(cut.Kept), 9);
        }

        static DMesh3 Reversed(DMesh3 m) { var r = new DMesh3(m); r.ReverseOrientation(); return r; }

        // a room cut out in two pieces, a cube in its middle and the rest around it, has the same triangles as a room with a solid in it that is stored with both sides: read as that solid, and named
        [Fact]
        public void ARoomCutOutInTwoPieces_IsNamedAsNested_InEveryOperation()
        {
            DMesh3 room = Cubes(1, 1, 1, 6, 6, 6), block = Cubes(3, 3, 3, 4, 4, 4);
            // (the rest of the room has the walls of the room, and those of the block the other way round)
            DMesh3 m = Join(Join(Cubes(0, 0, 0, 7, 7, 7), Reversed(room)), Join(block, Reversed(block)));
            double volume = 343 - 125 + 1;
            var o = new ExactMeshBoolean(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(o.Compute(), o.Error);
            Assert.Equal(volume + 1, Invariance.Volume(o.Result), 9);
            Assert.Equal((1, 1), (o.DoubledInputs[0].Parts, o.DoubledInputs[0].NestedParts));
            var cut = new SolidPlaneCut(m, new Vector3d(0, 0, 20), Vector3d.AxisZ);
            Assert.True(cut.Compute(), cut.Error);
            Assert.Equal(1, cut.DoubledInput.NestedParts);
        }

        // a cube that was cut out of a box of 4 x 4 x 4 cubes, filled and cut out again: the same triangles as a hollow cell that a solid with both sides fills exactly. At a corner of the box, and beside another cut cube
        [Theory]
        [InlineData(3, 3, 3, false)] [InlineData(1, 1, 1, true)]
        public void ExactBoolean_ACubeCutTwice_StaysEmpty(int x, int y, int z, bool beside)
        {
            DMesh3 cube = Cubes(x, y, z, x + 1, y + 1, z + 1), hole = new DMesh3(cube);
            hole.ReverseOrientation();
            DMesh3 m = Join(Join(Join(Cubes(0, 0, 0, 4, 4, 4), hole), cube), hole);
            if (beside) {
                DMesh3 next = Cubes(x + 1, y, z, x + 2, y + 1, z + 1);
                next.ReverseOrientation();
                m = Join(m, next);
            }
            var o = new ExactMeshBoolean(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(o.Compute(), o.Error);
            Assert.Equal(beside ? 63 : 64, Invariance.Volume(o.Result), 9);
            Assert.True(o.DoubledInputs[0].UnclearSides);
        }

        // a cube cut twice, over an edge beside one that was cut and filled: the file is right as given, and the mark says that it can be read in two ways
        [Fact]
        public void ExactBoolean_ACubeCutTwiceBesideAFilledOne_IsMarked()
        {
            DMesh3 a = Cubes(2, 1, 1, 3, 2, 2), b = Cubes(1, 2, 1, 2, 3, 2);
            DMesh3 m = Join(Join(Cubes(0, 0, 0, 4, 4, 4), Join(Reversed(a), a)), Join(Join(Reversed(b), b), Reversed(b)));
            var o = new ExactMeshBoolean(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(o.Compute(), o.Error);
            Assert.Equal(64, Invariance.Volume(o.Result), 9);
            Assert.True(o.DoubledInputs[0].UnclearSides);
        }

        // cells of a box cut out at random, some of them filled again: never another solid than as given
        [Fact]
        public void DoubledPartsReading_CutAndFilledCells_StayAsGiven()
        {
            for (int seed = 0; seed < 300; ++seed) {
                var random = new Random(seed);
                DMesh3 m = Cubes(0, 0, 0, 4, 4, 4);
                int solid = 64;
                double share = 0.05 + 0.6 * random.NextDouble();
                for (int c = 0; c < 64; ++c) {
                    if (random.NextDouble() > share)
                        continue;
                    int x = c % 4, y = c / 4 % 4, z = c / 16;
                    DMesh3 cube = Cubes(x, y, z, x + 1, y + 1, z + 1);
                    m = Join(m, Reversed(cube));
                    if (random.Next(2) == 0)
                        m = Join(m, cube);
                    else
                        solid--;
                }
                gs.DoubledParts d = gs.DoubledParts.Find(m, 0.45);
                double volume = Invariance.Volume(d == null ? m : d.OneSide(m));
                Assert.True(Math.Abs(volume - solid) < 1e-9, "seed " + seed + ": " + volume + " in place of " + solid);
            }
        }

        // a cube with both sides on a slab that is stored three times: their common wall is there five times, two of the five are the cube's own
        [Theory]
        [InlineData(1)] [InlineData(3)]
        public void ExactBoolean_ADoubledCubeOnASolidStoredThreeTimes_IsRead(int size)
        {
            DMesh3 slab = Cubes(0, 0, 0, size, size, 1), cube = Cubes(0, 0, 1, 1, 1, 2);
            DMesh3 m = Join(Join(Join(slab, Reversed(slab)), slab), Join(cube, Reversed(cube)));
            var o = new ExactMeshBoolean(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(o.Compute(), o.Error);
            Assert.Equal(size * size + 2, Invariance.Volume(o.Result), 9);
        }

        // a box of 4 x 4 x 4 cubes, some of them cut out as cubes inside out, and some of those filled again with a cube. A cut cube beside a filled one has walls that are there three times: two of the
        // three are the two sides of the filled cube, not of a solid in the cut one
        [Theory]
        [InlineData(3, 63)] [InlineData(1, 61)]
        public void ExactBoolean_ACutCubeBesideFilledOnes_StaysEmpty(int filled, double volume)
        {
            DMesh3 m = Cubes(0, 0, 0, 4, 4, 4);
            var cut = new[] { new Vector3i(3, 3, 2), new Vector3i(2, 3, 3), new Vector3i(3, 2, 3), new Vector3i(3, 3, 3) };
            for (int i = 0; i < cut.Length; ++i) {
                DMesh3 cube = Cubes(cut[i].x, cut[i].y, cut[i].z, cut[i].x + 1, cut[i].y + 1, cut[i].z + 1);
                if (i < filled)
                    m = Join(m, cube);
                cube = new DMesh3(cube);
                cube.ReverseOrientation();
                m = Join(m, cube);
            }
            var o = new ExactMeshBoolean(m, Box(10, 0, 0, 11, 1, 1), ExactMeshBoolean.Operations.Union);
            Assert.True(o.Compute(), o.Error);
            Assert.Equal(volume + 1, Invariance.Volume(o.Result), 9);
            Assert.True(o.DoubledInputs[0].UnclearSides);
        }

        // (IntersectEach reads its first mesh once: only for that mesh, and not for a later Compute() of an object that configure has kept)
        [Fact]
        public void IntersectEach_TheReadingIsForItsMeshOnly()
        {
            DMesh3 a = Join(First, BothSides(Second)), cutter = Box(-1, -1, -1, 9, 1, 9);
            ExactMeshBoolean kept = null;
            Assert.Equal(8, Invariance.Volume(ExactMeshBoolean.IntersectEach(a, new[] { cutter }, b => kept = b)[0]), 9);
            foreach (int v in a.VertexIndices())
                a.SetVertex(v, 0.5 * a.GetVertex(v));
            Assert.True(kept.Compute(), kept.Error);
            Assert.Equal(2, Invariance.Volume(kept.Result), 9);
            Assert.Equal(4, Invariance.Volume(ExactMeshBoolean.IntersectEach(a, new[] { cutter }, b => b.MeshA = First)[0]), 9);
        }

        [Fact]
        public void FractureSeeds_LieInADoubledSolid()
        {
            List<Vector3d> plain = SolidFracture.RandomSeeds(Second, 20, 3), both = SolidFracture.RandomSeeds(BothSides(Second), 20, 3);
            Assert.Equal(20, both.Count);
            Assert.Equal(plain, both);
            Assert.Equal(SolidFracture.ImpactSeeds(Second, new Vector3d(4, 0, 0), 3, 20, 3), SolidFracture.ImpactSeeds(BothSides(Second), new Vector3d(4, 0, 0), 3, 20, 3));
        }

        // two pyramids on one square with the corners r away from its middle, without small side faces
        static DMesh3 DoublePyramid(double r, double z, double height)
        {
            var m = new DMesh3();
            for (int i = 0; i < 4; ++i)
                m.AppendVertex(new Vector3d(i % 2 == 0 ? (1 - i) * r : 0, i % 2 == 1 ? (2 - i) * r : 0, z));
            int top = m.AppendVertex(new Vector3d(0, 0, z + height)), bottom = m.AppendVertex(new Vector3d(0, 0, z - height));
            for (int i = 0; i < 4; ++i) {
                m.AppendTriangle(i, (i + 1) % 4, top);
                m.AppendTriangle((i + 1) % 4, i, bottom);
            }
            return m;
        }

        /// <summary>
        /// a solid that is stored with both sides, thinner than the step from its triangles to the points at which the file is asked for it, between two plates: the points lay in the plates, and the
        /// solid counted as one that is there anyway (#3930)
        /// </summary>
        [Theory]
        [InlineData(1e-2)]
        [InlineData(2e-4)]
        [InlineData(1e-6)]
        public void AThinDoubledSolid_CloseToOthers_IsRead(double thickness)
        {
            double t = thickness;
            DMesh3 plates = Join(Box(-15, -15, -10, 15, 15, 0), Box(-15, -15, 3 * t, 15, 15, 10)), sheet = DoublePyramid(10, 1.5 * t, t / 2), probe = Box(-12, -12, 0.5 * t, 12, 12, 2.5 * t);
            foreach (Similarity f in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large, Similarity.Rotated }) {
                DMesh3 file = Invariance.Transformed(Join(plates, BothSides(sheet)), f);
                var o = new ExactMeshBoolean(file, Invariance.Transformed(probe, f), ExactMeshBoolean.Operations.Intersection);
                Assert.True(o.Compute(), f.Name);
                Assert.Single(o.DoubledInputs);
                double volume = 200.0 / 3 * t * f.Scale * f.Scale * f.Scale;
                Assert.InRange(Invariance.Volume(o.Result) / volume, 1 - 1e-6, 1 + 1e-6);
            }
        }

        /// <summary> the same for a solid thinner than the step to the points: the empty place lies between two thin layers that the body fills too, and only the search through all the gaps finds it </summary>
        [Theory]
        [InlineData(2e-4)]
        [InlineData(1e-6)]
        public void AThinDoubledSolid_PressedIntoASmallerHollow_IsRead(double t)
        {
            DMesh3 body = Join(Box(-15, -15, -10, 15, 15, 10), Reversed(DoublePyramid(10, 0, t / 2))), core = BothSides(DoublePyramid(10.1, 0, 1.01 * t / 2)), probe = Box(-1, -1, -1, 1, 1, 1);
            foreach (Similarity f in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large, Similarity.Rotated }) {
                var o = new ExactMeshBoolean(Invariance.Transformed(Join(body, core), f), Invariance.Transformed(probe, f), ExactMeshBoolean.Operations.Difference);
                Assert.True(o.Compute(), f.Name);
                Assert.Single(o.DoubledInputs);
            }
        }

        /// <summary> a thin solid stored with both sides just below the surface of a body: solid in the file. What is empty lies behind its own opposite wall, so the search stops there </summary>
        [Theory]
        [InlineData(2e-4)]
        [InlineData(1e-6)]
        public void AThinDoubledSolid_JustBelowASurface_IsNotMissing(double t)
        {
            DMesh3 body = Box(-15, -15, -10, 15, 15, 0), sheet = BothSides(DoublePyramid(10, -t, t / 2)), probe = Box(-12, -12, -1, 12, 12, 1);
            // (alone, the point one step away is empty; with a plate above, the gap between the two)
            foreach (DMesh3 file in new[] { Join(body, sheet), Join(Join(body, Box(-15, -15, t, 15, 15, 10)), sheet) })
                foreach (Similarity f in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large, Similarity.Rotated }) {
                    var o = new ExactMeshBoolean(Invariance.Transformed(file, f), Invariance.Transformed(probe, f), ExactMeshBoolean.Operations.Intersection);
                    Assert.True(o.Compute(), f.Name);
                    Assert.Equal(f.Name + ": 0", f.Name + ": " + (o.DoubledInputs?.Count ?? 0));
                }
        }

        /// <summary>
        /// a solid that is stored with both sides and pressed into a hollow that is a little too small for it: beside its walls lies a thin layer that the body fills too, and the empty place comes after
        /// it. Only the first gap was asked, so the solid was missing in the result
        /// </summary>
        [Theory]
        [InlineData(1e-4)]
        [InlineData(1e-6)]
        [InlineData(1e-8)]
        public void ADoubledSolid_PressedIntoASmallerHollow_IsRead(double over)
        {
            DMesh3 hollow = Box(1, 1, 1, 2, 2, 2);
            hollow.ReverseOrientation();
            DMesh3 body = Join(Box(0, 0, 0, 3, 3, 3), hollow), core = BothSides(Box(1 - over, 1 - over, 1 - over, 2 + over, 2 + over, 2 + over)), probe = Box(1.2, 1.3, 1.4, 1.7, 1.8, 1.6);
            foreach (Similarity f in new[] { Similarity.Identity, Similarity.Pow2Small, Similarity.Pow2Large, Similarity.Rotated }) {
                var o = new ExactMeshBoolean(Invariance.Transformed(Join(body, core), f), Invariance.Transformed(probe, f), ExactMeshBoolean.Operations.Intersection);
                Assert.True(o.Compute(), f.Name);
                Assert.Single(o.DoubledInputs);
                Assert.InRange(Invariance.Volume(o.Result) / (0.05 * f.Scale * f.Scale * f.Scale), 1 - 1e-6, 1 + 1e-6);
            }
        }

        /// <summary> two blocks that touch around a solid stored with both sides, one of its walls close to their joint: it is solid in the file, also where the turned corners leave a gap of a rounding there </summary>
        [Theory]
        [InlineData(3e-5)]
        [InlineData(1e-7)]
        public void ADoubledSolid_InTwoBlocksThatTouch_IsNotMissing(double below)
        {
            DMesh3 file = Join(Join(Box(0, 0, 0, 3.1, 3, 1.5), Box(-0.1, 0.1, 1.5, 2.9, 3, 3)), BothSides(Box(1, 1, 1.5 - below, 2, 2, 2))), probe = Box(1.2, 1.3, 1.4, 1.7, 1.8, 1.9);
            for (int seed = 0; seed < 20; ++seed) {
                var random = new Random(seed);
                var turn = new Quaterniond(new Vector3d(random.NextDouble() - 0.5, random.NextDouble() - 0.5, 1).Normalized, 360 * random.NextDouble());
                DMesh3 a = new DMesh3(file), b = new DMesh3(probe);
                foreach (DMesh3 m in new[] { a, b }) {
                    MeshTransforms.Rotate(m, Vector3d.Zero, turn);
                    MeshTransforms.Translate(m, new Vector3d(random.NextDouble(), random.NextDouble(), random.NextDouble()));
                }
                var o = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Intersection);
                Assert.True(o.Compute(), "seed " + seed);
                Assert.Equal("seed " + seed + ": 0", "seed " + seed + ": " + (o.DoubledInputs?.Count ?? 0));
                Assert.InRange(Invariance.Volume(o.Result), 0.125 * (1 - 1e-6), 0.125 * (1 + 1e-6));
            }
        }
    }
}
