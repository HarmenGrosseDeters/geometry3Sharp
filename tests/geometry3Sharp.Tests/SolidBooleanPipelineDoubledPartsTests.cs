using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;
using Modes = gs.SolidBooleanPipeline.DoubledPartsModes;
using Ops = g3.ExactMeshBoolean.Operations;
using PS = gs.SolidBooleanPipeline.PipelineStatus;

namespace geometry3Sharp.Tests
{
    /// <summary> SolidBooleanPipeline.DoubledPartsMode (#3729): solids stored with both sides of every triangle, which cancel to nothing in a winding number </summary>
    public class SolidBooleanPipelineDoubledPartsTests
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

        static DMesh3 Reversed(DMesh3 m)
        {
            var r = new DMesh3(m);
            r.ReverseOrientation();
            return r;
        }

        // mirrored in the plane x = 1, so the common face has the same diagonal
        static DMesh3 Mirrored(DMesh3 m)
        {
            var r = new DMesh3(m);
            foreach (int v in m.VertexIndices())
                r.SetVertex(v, new Vector3d(2 - m.GetVertex(v).x, m.GetVertex(v).y, m.GetVertex(v).z));
            return Reversed(r);
        }

        static DMesh3 BothSides(DMesh3 m) => Join(m, Reversed(m));

        static DMesh3 Without(DMesh3 m, params int[] triangles)
        {
            var r = new DMesh3(m);
            foreach (int t in triangles)
                r.RemoveTriangle(t);
            return r;
        }

        // [0, 4]^3 and [1, 3] x [1, 3] x [2, 6]: union 72, intersection 8, difference 56
        static DMesh3 Workpiece() => Box(0, 0, 0, 4, 4, 4);
        static DMesh3 Tool() => Box(1, 1, 2, 3, 3, 6);
        static double Expected(Ops op) => op == Ops.Union ? 72 : op == Ops.Intersection ? 8 : 56;
        static readonly Ops[] AllOps = { Ops.Union, Ops.Intersection, Ops.Difference };

        static SolidBooleanPipeline Run(DMesh3 a, DMesh3 b, Ops op, Modes mode, bool repair = false)
        {
            var p = new SolidBooleanPipeline(a, b, op) { DoubledPartsMode = mode, RepairOnRefusal = repair, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false };
            p.Compute();
            return p;
        }

        static void AssertSolid(SolidBooleanPipeline p, double volume, double tolerance)
        {
            Assert.True(p.Status == PS.Success, p.Status + ": " + p.Error);
            Assert.True(Invariance.AllFinite(p.Result));
            Assert.True(p.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(p.Result));
            Assert.True(Math.Abs(Invariance.Volume(p.Result) - volume) <= tolerance, "volume " + Invariance.Volume(p.Result) + ", expected " + volume);
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices().Select(a.GetVertex), b.VertexIndices().Select(b.GetVertex));
            Assert.Equal(a.TriangleIndices().Select(a.GetTriangle), b.TriangleIndices().Select(b.GetTriangle));
        }

        [Theory]
        [InlineData(0)] [InlineData(1)]
        public void ASolidWithBothSides_IsReadByOne(int which)
        {
            foreach (Ops op in AllOps)
                foreach (bool byRepair in new[] { false, true }) {
                    var inputs = new[] { Workpiece(), Tool() };
                    DMesh3 plain = inputs[which];
                    inputs[which] = BothSides(plain);
                    var before = new DMesh3(inputs[which]);
                    SolidBooleanPipeline p = Run(inputs[0], inputs[1], op, Modes.ReadOneSide, byRepair);
                    AssertSolid(p, Expected(op), 0);
                    // the exact boolean of the solid that the file shows: no repair, and the caller's meshes stay
                    Assert.Empty(p.Report.RepairedInputs);
                    Assert.False(p.Report.RepairVolumeNotConfirmed);
                    Assert.Same(inputs[which], p.Inputs[which]);
                    AssertSameMesh(before, inputs[which]);
                    Assert.Equal(24, p.Report.InputTriangles[which]);
                    SolidBooleanDoubledInput d = Assert.Single(p.Report.DoubledInputs);
                    Assert.Equal((which, 1, 0, 0, 12, true), (d.Index, d.Parts, d.OpenParts, d.NestedParts, d.Triangles, d.ReadOneSide));
                    Assert.Equal(Invariance.Volume(plain), d.Volume, 12);
                    Assert.Equal(new[] { "ReadOneSide" }, p.Report.Route.Select(s => s.Name));
                    Assert.Equal(which, p.Report.Route[0].Input);
                }
        }

        [Fact]
        public void Report_NamesTheInput_AndChangesNothingElse()
        {
            DMesh3 a = BothSides(Workpiece()), b = Tool();
            foreach (Ops op in AllOps) {
                SolidBooleanPipeline p = Run(a, b, op, Modes.Report);
                var raw = new ExactMeshBoolean(a, b, op) { ReadOneSide = false };
                Assert.True(raw.Compute());
                Assert.Equal(PS.Success, p.Status);
                AssertSameMesh(raw.Result, p.Result);
                SolidBooleanDoubledInput d = Assert.Single(p.Report.DoubledInputs);
                Assert.Equal((0, 1, false), (d.Index, d.Parts, d.ReadOneSide));
                Assert.Empty(p.Report.Route);
            }
        }

        // hollow cells side by side in a body (stored once, the walls between them with both sides), or pockets with partitions under a lid
        [Theory]
        [InlineData(3, 3, 3)] [InlineData(4, 3, 3)] [InlineData(5, 5, 1)] [InlineData(2, 2, 2)]
        public void HollowCellsWithCommonWalls_StayHollow(int nx, int ny, int nz)
        {
            var parts = new List<DMesh3> { Box(-1, -1, -1, 6, 6, 6) };
            for (int i = 0; i < nx * ny * nz; ++i) {
                int x = i % nx, y = i / nx % ny, z = i / (nx * ny);
                parts.Add(Reversed(Cells(new[] { new Vector3i(x, y, z) })));
            }
            foreach (bool backwards in new[] { false, true }) {
                DMesh3 file = Join(parts.ToArray());
                foreach (bool repair in new[] { false, true }) {
                    SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide, repair);
                    AssertSolid(p, 343 - nx * ny * nz + 1, 1e-9);
                    Assert.Empty(p.Report.DoubledInputs);
                    Assert.False(p.Report.RepairVolumeNotConfirmed);
                }
                parts.Reverse();
            }
            // with a doubled solid beside the body, only that one is read
            SolidBooleanPipeline q = Run(Join(Join(parts.ToArray()), BothSides(Box(8, 0, 0, 9, 1, 1))), Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
            AssertSolid(q, 343 - nx * ny * nz + 2, 1e-9);
            Assert.Equal(1, Assert.Single(q.Report.DoubledInputs).Parts);
        }

        [Fact]
        public void TheDefault_ReadsOneSide_WithTheSameResultInEveryFrame()
        {
            foreach (Ops op in AllOps)
                foreach (Similarity f in Similarity.All()) {
                    DMesh3 a = Invariance.Transformed(Workpiece(), f), b = Invariance.Transformed(Tool(), f);
                    SolidBooleanPipeline plain = new SolidBooleanPipeline(a, b, op), p = new SolidBooleanPipeline(a, BothSides(b), op);
                    Assert.True(plain.Compute(), plain.Status + ": " + plain.Error);
                    // twice on one instance
                    for (int run = 0; run < 2; ++run) {
                        Assert.True(p.Compute(), p.Status + ": " + p.Error);
                        AssertSameMesh(plain.Result, p.Result);
                        Assert.True(Assert.Single(p.Report.DoubledInputs).ReadOneSide);
                        Assert.False(p.Report.RepairVolumeNotConfirmed);
                    }
                }
        }

        [Fact]
        public void AnOpenDoubledSolid_IsRefusedAsOpen_AndDiagnoseSaysSo()
        {
            DMesh3 open = BothSides(Without(Tool(), 0));
            var p = new SolidBooleanPipeline(Workpiece(), open, Ops.Union) { RepairOnRefusal = false };
            Assert.False(p.Compute());
            Assert.Equal(PS.OpenInput, p.Status);
            Assert.False(p.Diagnose());
            Assert.Equal(PS.OpenInput, p.Status);
            Assert.Null(p.Result);
            Assert.Equal((1, true), (Assert.Single(p.Report.DoubledInputs).OpenParts, p.Report.DoubledInputs[0].ReadOneSide));
            Assert.Equal(open.TriangleCount, p.Report.InputTriangles[1]);
            Assert.Same(open, p.Inputs[1]);
            // as given the two sides cancel, also with a hole
            p.DoubledPartsMode = Modes.Report;
            Assert.True(p.Diagnose());
            Assert.False(Assert.Single(p.Report.DoubledInputs).ReadOneSide);
        }

        [Fact]
        public void Report_WithRepairOnRefusal_ReadsNothing_UnlessTheRepairDoes()
        {
            // no refusal: as given, so the doubled tool is nothing
            SolidBooleanPipeline given = Run(Workpiece(), BothSides(Tool()), Ops.Union, Modes.Report, true);
            AssertSolid(given, 64, 0);
            Assert.False(Assert.Single(given.Report.DoubledInputs).ReadOneSide);
            // a refusal for another reason: MeshRobustRepair reads the tool as a solid, and the result is marked
            SolidBooleanPipeline repaired = Run(Without(Workpiece(), 0), BothSides(Tool()), Ops.Union, Modes.Report, true);
            AssertSolid(repaired, 72, 1e-9);
            Assert.True(repaired.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void Refuse_FailsWithItsOwnStatus_AlsoOnAReusedInstance()
        {
            var p = new SolidBooleanPipeline(Workpiece(), Tool(), Ops.Union) { DoubledPartsMode = Modes.Refuse };
            Assert.True(p.Compute());
            Assert.Empty(p.Report.DoubledInputs);
            p.Inputs[1] = BothSides(Tool());
            Assert.False(p.Compute());
            Assert.Equal(PS.DoubledInput, p.Status);
            Assert.Null(p.Result);
            Assert.Contains("input 1", p.Error);
            Assert.Equal(1, Assert.Single(p.Report.DoubledInputs).Index);
            Assert.Equal("ReadOneSide", Assert.Single(p.Report.Remediations).ParameterDelta["DoubledPartsMode"]);
            // the check without a run says the same
            Assert.False(p.Diagnose());
            Assert.Equal(PS.DoubledInput, p.Status);
            p.DoubledPartsMode = Modes.Report;
            Assert.True(p.Diagnose());
            Assert.Equal(1, Assert.Single(p.Report.DoubledInputs).Index);
            p.DoubledPartsMode = Modes.Refuse;
            p.Inputs[1] = Tool();
            Assert.True(p.Compute());
            AssertSolid(p, 72, 0);
            Assert.Empty(p.Report.DoubledInputs);
        }

        [Fact]
        public void AStatedSheet_IsNotLookedAt()
        {
            var p = new SolidBooleanPipeline(Workpiece(), BothSides(Tool()), Ops.Difference) { DoubledPartsMode = Modes.Refuse, InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet } };
            p.Compute();
            Assert.NotEqual(PS.DoubledInput, p.Status);
            Assert.Empty(p.Report.DoubledInputs);
        }

        [Fact]
        public void OnlyTheDoubledPart_IsRead_TheOthersStay()
        {
            // a plain box, a doubled one beside it, and a doubled one that is stored four times
            DMesh3 a = Join(Workpiece(), BothSides(Box(10, 0, 0, 11, 1, 1)), BothSides(BothSides(Box(20, 0, 0, 22, 1, 1))));
            var p = new SolidBooleanPipeline(a, Tool(), Ops.Union) { DoubledPartsMode = Modes.ReadOneSide, TrackFaceProvenance = true };
            p.Compute();
            AssertSolid(p, 72 + 1 + 2, 0);
            SolidBooleanDoubledInput d = Assert.Single(p.Report.DoubledInputs);
            Assert.Equal((2, 12 + 36), (d.Parts, d.Triangles));
            // the triangles that stay keep their ids, so the provenance names those of the caller's mesh
            foreach (int t in p.Result.TriangleIndices()) {
                TriangleProvenance from = p.ResultProvenance[t];
                Assert.True(from.IsValid);
                Vector3d n = (from.MeshIndex == 0 ? a : p.Inputs[1]).GetTriNormal(from.SourceTriangle);
                Assert.Equal(1, n.Dot(p.Result.GetTriNormal(t)), 12);
            }
        }

        [Fact]
        public void SheetsWithBothSides_AndTouchingFaces_StayAsTheyAre()
        {
            DMesh3 leaf = Without(Box(6, 0, 0, 7, 1, 1), Enumerable.Range(2, 10).ToArray());
            Assert.Equal(2, leaf.TriangleCount);
            // two boxes whose common face is stored once for each: the face cancels, and it has to
            DMesh3 touching = Join(Box(0, 0, 0, 1, 1, 1), Mirrored(Box(0, 0, 0, 1, 1, 1)));
            Assert.True(MeshRobustRepairRepeats.HasEqualKeys(touching));
            // three faces around a corner of a box: it is bent, so it spans a volume with its boundary, but it holds nothing
            DMesh3 bent = Box(6, 0, 0, 7, 1, 1);
            bent = Without(bent, bent.TriangleIndices().Where(t => bent.GetTriNormal(t).Dot(Vector3d.One) < 0).ToArray());
            Assert.Equal(6, bent.TriangleCount);
            // a closed surface without volume: a rectangle of two layers
            DMesh3 flat = Box(6, 0, 0, 7, 1, 0);
            foreach (DMesh3 m in new[] { Join(Workpiece(), BothSides(leaf)), Join(Workpiece(), BothSides(bent)), touching, Join(Workpiece(), BothSides(flat)), Workpiece() }) {
                Assert.Null(DoubledParts.Find(m, SolidBooleanPipeline.DoubledMaxOpenShare));
                SolidBooleanPipeline read = Run(m, Tool(), Ops.Union, Modes.ReadOneSide), given = Run(m, Tool(), Ops.Union, Modes.Report);
                Assert.Empty(read.Report.DoubledInputs);
                Assert.Equal(given.Status, read.Status);
                AssertSameMesh(given.Result, read.Result);
            }
        }

        [Fact]
        public void SolidsThatShareAnEdge_AreReadEachByItself()
        {
            // side by side (they share the edge x = y = 4), and one in the corner of the other (they share an edge from inside, where the triangles around the edge nest)
            foreach (var (second, union) in new[] { (Box(4, 4, 0, 5, 5, 4), 64 + 4 + 8), (Box(0, 0, 0, 1, 1, 4), 64 + 8) }) {
                DMesh3 a = Join(BothSides(Workpiece()), BothSides(second));
                DoubledParts d = DoubledParts.Find(a, 0.45);
                Assert.Equal((2, 0, 0), (d.Parts, d.Open, d.NotOriented));
                SolidBooleanPipeline p = Run(a, Tool(), Ops.Union, Modes.ReadOneSide);
                Assert.True(p.Status == PS.Success, p.Status + ": " + p.Error);
                Assert.Equal(union, Invariance.Volume(p.Result), 9);
            }
        }

        [Fact]
        public void ASmallOpening_IsAnOpenInputAfterwards_AndRepaired()
        {
            // (a box without one face, 0.2; without one triangle; a tool open by more stays a sheet)
            DMesh3 open = Without(Tool(), 0, 1);
            Assert.True(SolidBooleanPipeline.OpenShare(open) < 0.45);
            SolidBooleanPipeline off = Run(Workpiece(), BothSides(open), Ops.Union, Modes.ReadOneSide);
            Assert.Equal(PS.OpenInput, off.Status);
            SolidBooleanPipeline on = Run(Workpiece(), BothSides(open), Ops.Union, Modes.ReadOneSide, true);
            AssertSolid(on, 72, 1e-9);
            Assert.Equal((1, 1), (on.Report.DoubledInputs[0].Parts, on.Report.DoubledInputs[0].OpenParts));
            Assert.Equal(new[] { "ReadOneSide", "Refused", "RepairOnRefusal" }, on.Report.Route.Select(s => s.Name));
            Assert.Equal(1, Assert.Single(on.Report.RepairedInputs).Index);
        }

        [Fact]
        public void ABodyWithAFin_IsRead_AlthoughTheFinSplitsIt()
        {
            // a fin along the whole girth would cut the surface; here it stands on the diagonal of the top, so its lower edge has three triangles
            DMesh3 body = Workpiece();
            int top = body.TriangleIndices().First(t => body.GetTriNormal(t).z > 0.5);
            Index3i tv = body.GetTriangle(top);
            int e = Enumerable.Range(0, 3).First(j => (body.GetVertex(tv[j]) - body.GetVertex(tv[(j + 1) % 3])).Length > 5);
            Vector3d p = body.GetVertex(tv[e]), q = body.GetVertex(tv[(e + 1) % 3]);
            var fin = new DMesh3();
            fin.AppendTriangle(fin.AppendVertex(p), fin.AppendVertex(q), fin.AppendVertex((p + q) / 2 + new Vector3d(0, 0, 0.5)));
            DMesh3 a = BothSides(Join(body, fin));
            DoubledParts d = DoubledParts.Find(a, 0.45);
            Assert.Equal((1, 0), (d.Parts, d.Open));
            Assert.Equal(64, d.Volume, 9);
            // the fin keeps both sides, so it is nothing, and the body is a solid
            AssertSolid(Run(a, Tool(), Ops.Union, Modes.ReadOneSide), 72, 0);
        }

        [Fact]
        public void ABoxWithTwoFinsOnEveryEdge_IsReadAsAWhole()
        {
            // every edge of the box has four triangles, so each face is a patch of its own: flat and open
            // (sameWay: the two fins of an edge lie in one plane, one on the other, so their order around the edge is not clear. Then the faces are read together, and marked)
            foreach (bool sameWay in new[] { false, true }) {
                DMesh3 body = Workpiece(), all = new DMesh3(body);
                Vector3d middle = new Vector3d(2, 2, 2);
                foreach (int e in body.EdgeIndices()) {
                    Index2i ev = body.GetEdgeV(e);
                    Vector3d p = body.GetVertex(ev.a), q = body.GetVertex(ev.b), c = (p + q) / 2;
                    if ((p - q).Length < 5)
                        foreach (double h in new[] { 0.1, 0.2 })
                            all.AppendTriangle(all.AppendVertex(p), all.AppendVertex(q), all.AppendVertex(c + (c - middle).Normalized * h + (sameWay || h < 0.15 ? Vector3d.Zero : (q - p).Cross(c - middle).Normalized * 0.1)));
                }
                Assert.Equal(36, all.TriangleCount);
                DMesh3 a = BothSides(all);
                DoubledParts d = DoubledParts.Find(a, 0.45);
                Assert.Equal((0, sameWay), (d.NotOriented, d.Unclear));
                if (sameWay) {
                    Assert.InRange(MeshWindingAt(d.OneSide(a), middle), 0.9, 1.1);
                    continue;
                }
                Assert.Equal((1, 0), (d.Parts, d.Open));
                Assert.Equal(64, d.Volume, 9);
                // the fins keep both sides and are nothing
                DMesh3 one = d.OneSide(a);
                Assert.Equal(12 + 2 * 24, one.TriangleCount);
                Assert.Equal(1, MeshWindingAt(one, middle), 9);
            }
        }

        static double MeshWindingAt(DMesh3 m, Vector3d p)
        {
            double w = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i v = m.GetTriangle(t);
                w += MathUtil.TriSolidAngle(m.GetVertex(v.a), m.GetVertex(v.b), m.GetVertex(v.c), ref p);
            }
            return w / (4 * Math.PI);
        }

        [Fact]
        public void PartsInsideOthers_AreCounted_AndReadAsSolids()
        {
            DMesh3 a = Join(BothSides(Workpiece()), BothSides(Box(1, 1, 1, 2, 2, 2)));
            SolidBooleanPipeline p = Run(a, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
            AssertSolid(p, 65, 0);
            Assert.Equal((2, 1), (p.Report.DoubledInputs[0].Parts, p.Report.DoubledInputs[0].NestedParts));
            // shut in between others: a cube in the hollow space of a block of the same size
            Vector3i[] shell = Block(3, 3, 3).Where(c => !(c.x == 1 && c.y == 1 && c.z == 1)).ToArray();
            DoubledParts shut = DoubledParts.Find(BothSides(Join(Cells(shell), Cells(new[] { new Vector3i(1, 1, 1) }))), 0.45);
            Assert.Equal((2, 1), (shut.Parts, shut.Nested));
            // beside each other: not nested
            Assert.Equal(0, DoubledParts.Find(Join(BothSides(Workpiece()), BothSides(Box(5, 1, 1, 6, 2, 2))), 0.45).Nested);
            // in the box of the other one, but not in it: a tetrahedron, and a box at its cut-off corner
            var tet = new DMesh3();
            foreach (Vector3d v in new[] { Vector3d.Zero, new Vector3d(4, 0, 0), new Vector3d(0, 4, 0), new Vector3d(0, 0, 4) })
                tet.AppendVertex(v);
            foreach (Index3i t in new[] { new Index3i(0, 2, 1), new Index3i(0, 1, 3), new Index3i(0, 3, 2), new Index3i(1, 2, 3) })
                tet.AppendTriangle(t);
            Assert.Equal(0, DoubledParts.Find(Join(BothSides(tet), BothSides(Box(3, 3, 3, 3.5, 3.5, 3.5))), 0.45).Nested);
        }

        [Fact]
        public void WhereTheRestIsInsideOut_ThePartsAreReadAlike()
        {
            // a doubled part inside a solid that is given inside out: read against it, it would be a hollow space after the repair turned the file
            DMesh3 a = Join(Reversed(Workpiece()), BothSides(Box(0.5, 0.5, 0.5, 1.5, 1.5, 1.5)));
            AssertSolid(Run(a, Tool(), Ops.Union, Modes.ReadOneSide, true), 72, 1e-9);
        }

        [Fact]
        public void TheCache_GivesTheSameResults_AndRepairsOnce()
        {
            DMesh3 a = Workpiece(), b = BothSides(Without(Tool(), 0));
            var cache = new SolidBooleanRepairCache();
            int repairs = 0;
            foreach (Ops op in AllOps) {
                var with = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache, RobustRepairSetupForTests = r => repairs++ };
                Assert.True(with.Compute(), with.Status + ": " + with.Error);
                SolidBooleanPipeline without = Run(a, b, op, Modes.ReadOneSide, true);
                AssertSameMesh(without.Result, with.Result);
                Assert.Equal(1, Assert.Single(with.Report.DoubledInputs).Parts);
            }
            // (both inputs are given to the repair, once)
            Assert.Equal(2, repairs);
            // another mesh in the same object is another input
            b.Copy(BothSides(Box(1, 1, 3, 3, 3, 6)));
            var changed = new SolidBooleanPipeline(a, b, Ops.Intersection) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
            Assert.True(changed.Compute());
            AssertSolid(changed, 4, 0);
            cache.Clear();
            Assert.Equal(0, cache.Count);
        }

        // the surface of a set of unit cells; a common face of two sets has the same triangles in both
        static DMesh3 Cells(IEnumerable<Vector3i> cells)
        {
            var set = new HashSet<Vector3i>(cells);
            var m = new DMesh3();
            var ids = new Dictionary<Vector3i, int>();
            int V(Vector3i p) => ids.TryGetValue(p, out int i) ? i : ids[p] = m.AppendVertex(new Vector3d(p.x, p.y, p.z));
            Vector3i Unit(int k) => new Vector3i(k % 3 == 0 ? 1 : 0, k % 3 == 1 ? 1 : 0, k % 3 == 2 ? 1 : 0);
            foreach (Vector3i c in set)
                for (int axis = 0; axis < 3; ++axis)
                    foreach (int side in new[] { 0, 1 }) {
                        Vector3i n = Unit(axis), u = Unit(axis + 1), v = Unit(axis + 2);
                        if (set.Contains(side == 1 ? c + n : c - n))
                            continue;
                        Vector3i p = side == 1 ? c + n : c;
                        int a = V(p), b = V(p + u), d = V(p + u + v), e = V(p + v);
                        foreach (Index3i t in new[] { new Index3i(a, b, d), new Index3i(a, d, e) }) {
                            Index3i q = side == 1 ? t : new Index3i(t.a, t.c, t.b);
                            if (m.AppendTriangle(q) < 0)      // (cells that share an edge only)
                                m.AppendTriangle(m.AppendVertex(m.GetVertex(q.a)), m.AppendVertex(m.GetVertex(q.b)), m.AppendVertex(m.GetVertex(q.c)));
                        }
                    }
            return m;
        }

        static IEnumerable<Vector3i> Block(int x, int y, int z)
            => from i in Enumerable.Range(0, x) from j in Enumerable.Range(0, y) from k in Enumerable.Range(0, z) select new Vector3i(i, j, k);

        [Fact]
        public void ASolidThatFillsItsHole_IsNotDoubled()
        {
            // the wall of the hole and the side of the bolt cancel, and they have to: a through hole, a blind one, and a closed hollow space
            foreach (Func<Vector3i, bool> hole in new Func<Vector3i, bool>[] { c => Ring(c.x) && Ring(c.y), c => Ring(c.x) && Ring(c.y) && c.z > 1, c => Ring(c.x) && Ring(c.y) && Ring(c.z) }) {
                DMesh3 file = Join(Cells(Block(5, 5, 5).Where(c => !hole(c))), Cells(Block(5, 5, 5).Where(hole)));
                Assert.True(MeshRobustRepairRepeats.HasEqualKeys(file));
                Assert.Null(DoubledParts.Find(file, 0.45));
                foreach (Modes mode in new[] { Modes.Report, Modes.Refuse, Modes.ReadOneSide }) {
                    SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, mode);
                    AssertSolid(p, 126, 0);
                    Assert.Empty(p.Report.DoubledInputs);
                }
                Assert.Empty(Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide, true).Report.RepairedInputs);
                // the same file with everything stored with both sides is empty as given, and read
                AssertSolid(Run(BothSides(file), Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide), 126, 0);
            }
            bool Ring(int i) => i >= 1 && i <= 3;
        }

        [Theory]
        [InlineData(0.3)]
        [InlineData(0.8)]
        [InlineData(0.97)]
        public void APartThatLooksOutOfAnotherSolid_IsRead(double inside)
        {
            // a plain box [0, 3]^3 and a doubled one of 2 x 1 x 1, of which this share lies in it
            double x = 3 - 2 * inside;
            DMesh3 file = Join(Box(0, 0, 0, 3, 3, 3), BothSides(Box(x, 1, 1, x + 2, 2, 2)));
            foreach (bool repair in new[] { false, true }) {
                SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide, repair);
                AssertSolid(p, 27 + 2 * (1 - inside) + 1, 1e-9);
                Assert.Equal(1, p.Report.DoubledInputs[0].Parts);
            }
        }

        [Fact]
        public void AFinelyMeshedInnerEnd_DoesNotHideTheOuterOne()
        {
            // a bar of 2 x 1 x 1, half of it in the box; its inner end is a grid of n x n squares, stored first, the rest of it is coarse
            const int n = 16;
            var bar = new DMesh3();
            for (int i = 0; i <= n; ++i)
                for (int j = 0; j <= n; ++j)
                    bar.AppendVertex(new Vector3d(2, 1 + j / (double)n, 1 + i / (double)n));
            int At(int i, int j) => i * (n + 1) + j;
            for (int i = 0; i < n; ++i)
                for (int j = 0; j < n; ++j) {
                    bar.AppendTriangle(At(i, j), At(i + 1, j + 1), At(i, j + 1));
                    bar.AppendTriangle(At(i, j), At(i + 1, j), At(i + 1, j + 1));
                }
            // the four long sides as fans from the outer corners, and the outer end
            int[] inner = { At(0, 0), At(0, n), At(n, n), At(n, 0) };
            int[] outer = { bar.AppendVertex(new Vector3d(4, 1, 1)), bar.AppendVertex(new Vector3d(4, 2, 1)), bar.AppendVertex(new Vector3d(4, 2, 2)), bar.AppendVertex(new Vector3d(4, 1, 2)) };
            Func<int, int>[] edge = { k => At(0, k), k => At(k, n), k => At(n, n - k), k => At(n - k, 0) };
            for (int s = 0; s < 4; ++s) {
                for (int k = 0; k < n; ++k)
                    bar.AppendTriangle(edge[s](k), edge[s](k + 1), outer[s]);
                bar.AppendTriangle(inner[(s + 1) % 4], outer[(s + 1) % 4], outer[s]);
            }
            bar.AppendTriangle(outer[0], outer[1], outer[2]);
            bar.AppendTriangle(outer[0], outer[2], outer[3]);
            Assert.True(bar.IsClosed());
            Assert.Equal(2, Invariance.Volume(bar), 12);
            foreach (bool repair in new[] { false, true }) {
                SolidBooleanPipeline p = Run(Join(Box(0, 0, 0, 3, 3, 3), BothSides(bar)), Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide, repair);
                AssertSolid(p, 27 + 1 + 1, 1e-9);
            }
        }

        [Fact]
        public void SolidsThatTouch_AreOneBody()
        {
            // two or three solids that fill a block, each stored with both sides: the walls between them have to go. The first three are those of the review of PR 3742
            var fillings = new List<int[]> { new[] { 0, 1, 1, 0, 0, 1, 1, 1 }, new[] { 0, 1, 0, 1, 0, 0, 1, 0 }, new[] { 1, 0, 0, 0, 0, 0, 0, 1 } };
            var random = new Random(3742);
            for (int i = 0; i < 40; ++i)
                fillings.Add(Enumerable.Range(0, i < 20 ? 8 : 27).Select(_ => random.Next(i % 2 + 2)).ToArray());
            foreach (int[] owner in fillings) {
                int size = owner.Length == 8 ? 2 : 3, k = 0;
                var cells = Block(size, size, size).Select(c => (Cell: c, Owner: owner[k++])).ToArray();
                DMesh3 file = BothSides(Join(cells.GroupBy(c => c.Owner).Select(g => Cells(g.Select(c => c.Cell))).ToArray()));
                DoubledParts d = DoubledParts.Find(file, 0.45);
                Assert.Equal((0, 0, false), (d.Open, d.NotOriented, d.Unclear));
                Assert.Equal(size * size * size, d.Volume, 9);
                AssertSolid(Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide), size * size * size + 1, 0);
            }
        }

        [Fact]
        public void AnOpenBodyWithWallsThatMeet_IsMarked()
        {
            // two chambers with a wall between them; one has no lid, or both
            DMesh3 two = Cells(Block(1, 1, 1)), second = Cells(new[] { new Vector3i(1, 0, 0) });
            DMesh3 Lidless(DMesh3 m) => Without(m, m.TriangleIndices().Where(t => m.GetTriNormal(t).z > 0.5).ToArray());
            DMesh3 a = Lidless(two), b = Lidless(second);
            b = Without(b, b.TriangleIndices().Where(t => b.GetTriNormal(t).x < -0.5).ToArray());
            DMesh3 file = BothSides(Join(a, b));
            DoubledParts d = DoubledParts.Find(file, 0.45);
            Assert.True(d.Unclear && d.Open > 0);
            SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide, true);
            Assert.True(p.Report.DoubledInputs[0].UnclearSides);
            Assert.Equal((PS.Success, true), (p.Status, p.Report.RepairVolumeNotConfirmed));
            var cache = new SolidBooleanRepairCache();
            for (int i = 0; i < 2; ++i) {
                var q = new SolidBooleanPipeline(file, Box(10, 0, 0, 11, 1, 1), Ops.Union) { RepairOnRefusal = true, RepairOnRefusalNewSurface = true, RepairOnRefusalRefuseNotConfirmed = false, RepairOnRefusalCache = cache };
                Assert.True(q.Compute());
                Assert.True(q.Report.RepairVolumeNotConfirmed && q.Report.DoubledInputs[0].UnclearSides);
            }
            // with one lid the closed chamber is a solid by itself
            DMesh3 closed = Without(second, second.TriangleIndices().Where(t => second.GetTriNormal(t).x < -0.5).ToArray());
            DoubledParts one = DoubledParts.Find(BothSides(Join(a, closed)), 0.45);
            Assert.Equal(1, one.Parts - one.Open);
        }

        [Fact]
        public void ADoubledSolidThatTouchesPlainOnes_IsNotLostInSilence()
        {
            // side by side with a plain cube: the common face is stored three times. The two are one body then
            DMesh3 plain = Cells(new[] { new Vector3i(1, 0, 0) }), beside = Join(BothSides(Cells(Block(1, 1, 1))), plain);
            AssertSolid(Run(beside, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide), 3, 0);
            // solids that fill a block, some with both sides, some plain, some cells left out. Right, or marked, or named as a part shut in between others (it can be a hollow space)
            var random = new Random(7);
            int right = 0;
            for (int i = 0; i < 60; ++i) {
                int size = i % 2 + 2, parts = i % 3 + 2;
                var both = Enumerable.Range(0, parts).Select(_ => random.Next(2) == 0).ToArray();
                var cells = Block(size, size, size).Select(c => (Cell: c, Owner: random.Next(parts + 1))).Where(c => c.Owner < parts).ToArray();
                DMesh3 file = Join(cells.GroupBy(c => c.Owner).Select(g => Cells(g.Select(c => c.Cell))).Select((m, k) => both[k] ? BothSides(m) : m).ToArray());
                SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide, true);
                Assert.Equal(PS.Success, p.Status);
                if (Math.Abs(Invariance.Volume(p.Result) - cells.Length - 1) < 1e-9)
                    right++;
                else
                    Assert.True(p.Report.RepairVolumeNotConfirmed || p.Report.DoubledInputs.Any(d => d.NestedParts > 0), "case " + i + ": volume " + Invariance.Volume(p.Result) + ", right " + (cells.Length + 1));
            }
            Assert.InRange(right, 20, 60);
        }

        [Fact]
        public void APocketWithALid_StaysHollow_AndIsNamed()
        {
            // a plain body with a pocket of one cell, and a lid with both sides on it: a pocket, or a solid in it whose other walls went
            DMesh3 body = Cells(Block(3, 3, 3).Where(c => !(c.x == 1 && c.y == 1 && c.z == 2)));
            DMesh3 lid = Cells(new[] { new Vector3i(1, 1, 2) });
            lid = Without(lid, lid.TriangleIndices().Where(t => lid.GetTriNormal(t).z < 0.5).ToArray());
            Assert.Equal(2, lid.TriangleCount);
            DMesh3 file = Join(body, BothSides(lid));
            foreach (Modes mode in new[] { Modes.Report, Modes.Refuse, Modes.ReadOneSide }) {
                SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, mode);
                AssertSolid(p, 26 + 1, 0);
                SolidBooleanDoubledInput d = Assert.Single(p.Report.DoubledInputs);
                Assert.Equal((0, true, false), (d.Parts, d.UnclearSides, d.ReadOneSide));
                // (in every mode: the lid is left out and can be worth the whole pocket, 1 of 27)
                Assert.True(p.Report.RepairVolumeNotConfirmed);
                Assert.InRange(p.Report.LeftOutVolumeShare, 0.99 / 27, 1.01 / 27);
                Assert.Empty(p.Report.Route);
            }
            Assert.True(new SolidBooleanPipeline(file, Tool(), Ops.Union) { DoubledPartsMode = Modes.Refuse }.Diagnose());
        }

        [Fact]
        public void AHollowSpaceWithAPartition_StaysHollow()
        {
            // a plain body with a hollow space of 2 x 1 x 1, and a partition with both sides in the middle of it
            DMesh3 body = Cells(Block(4, 3, 3).Where(c => !(c.y == 1 && c.z == 1 && (c.x == 1 || c.x == 2))));
            DMesh3 wall = Cells(new[] { new Vector3i(1, 1, 1) });
            wall = Without(wall, wall.TriangleIndices().Where(t => wall.GetTriNormal(t).x < 0.5).ToArray());
            Assert.Equal(2, wall.TriangleCount);
            DMesh3 file = Join(body, BothSides(wall));
            // (the partition says nothing about the two spaces, and their other walls are there once)
            SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
            AssertSolid(p, 34 + 1, 0);
            Assert.Empty(p.Report.DoubledInputs);
            Assert.False(p.Report.RepairVolumeNotConfirmed);
        }

        [Fact]
        public void RandomHollowCells_StayHollow()
        {
            // bodies with random hollow cells, each with its own walls. Behind the skin of the body (skin) the outer walls of a cell cancel with the skin, like those of a solid with both sides: such cells
            // stay as the file has them, and are marked
            var random = new Random(3729);
            for (int i = 0; i < 80; ++i) {
                bool skin = i % 4 == 3;
                int n = 2 + i % 3;
                Vector3i[] all = Block(n, n, n).ToArray(), hollow = all.Where(_ => random.NextDouble() < 0.3 + 0.7 * i / 80).Skip(1).ToArray();
                Vector3i[] body = skin ? all : Block(n + 2, n + 2, n + 2).Select(c => new Vector3i(c.x - 1, c.y - 1, c.z - 1)).ToArray();
                var parts = hollow.Select(c => Reversed(Cells(new[] { c }))).Append(Cells(body)).ToList();
                bool beside = i % 2 == 0;
                if (beside)
                    parts.Insert(random.Next(parts.Count), BothSides(Cells(new[] { new Vector3i(n + 1, 0, 0), new Vector3i(n + 1, 1, 0) })));
                DMesh3 file = Join(parts.ToArray());
                // (inside out as a whole: the same reading, turned)
                int sign = i % 5 == 0 ? -1 : 1;
                if (sign < 0)
                    file = Reversed(file);
                DoubledParts d = DoubledParts.Find(file, 0.45);
                double volume = sign * Invariance.Volume(d == null ? file : d.OneSide(file)), want = body.Length - hollow.Length + (beside ? 2 : 0);
                Assert.True(Math.Abs(volume - want) < 1e-9, "case " + i + ": volume " + volume + ", right " + want);
                if (skin == false)
                    Assert.False(d != null && d.Unclear, "case " + i + " is marked");
            }
        }

        [Fact]
        public void ARebateOfCubes_StaysOne_AndIsMarked()
        {
            // a box of 4 x 4 x 4 without the four cubes along one edge, each stored as a cube that is inside out: right as given, so a guess must not change it
            DMesh3 file = Join(Cells(Block(4, 4, 4)), Reversed(Join(Enumerable.Range(0, 4).Select(x => Cells(new[] { new Vector3i(x, 3, 3) })).ToArray())));
            foreach (bool repair in new[] { false, true }) {
                SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide, repair);
                AssertSolid(p, 60 + 1, 1e-9);
                SolidBooleanDoubledInput d = Assert.Single(p.Report.DoubledInputs);
                Assert.Equal((0, true, false), (d.Parts, d.UnclearSides, d.ReadOneSide));
                Assert.True(p.Report.RepairVolumeNotConfirmed);
            }
            // a clear part beside it is read
            DMesh3 with = Join(file, BothSides(Box(6, 0, 0, 7, 1, 1)));
            SolidBooleanPipeline q = Run(with, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
            AssertSolid(q, 60 + 1 + 1, 1e-9);
            Assert.Equal((1, true, true), (q.Report.DoubledInputs[0].Parts, q.Report.DoubledInputs[0].UnclearSides, q.Report.DoubledInputs[0].ReadOneSide));
        }

        // a room of 5 x 7 x 7 in a block of 7 x 9 x 9, cut out in pieces: a block in its middle and the rest around it, in one piece or in three slabs with walls between them. The same triangles are a room
        // with a solid in it that is stored with both sides. It is read as that solid, and the report says that it can be either
        [Theory]
        [InlineData(1, false, false)] [InlineData(3, false, false)] [InlineData(1, true, false)] [InlineData(3, true, false)] [InlineData(1, false, true)] [InlineData(3, true, true)]
        public void ARoomCutOutInPieces_IsNamedAsNested(int slabs, bool solid, bool notch)
        {
            Vector3i[] room = Block(5, 7, 7).ToArray(), all = Block(7, 9, 9).Select(c => new Vector3i(c.x - 1, c.y - 1, c.z - 1)).ToArray();
            // (a notch along one edge of the block, whose inner edge is an edge of the room: skin and room touch there)
            if (notch)
                all = all.Where(c => c.x < 5 || c.y < 7).ToArray();
            Func<Vector3i, bool> inBlock = c => Math.Max(Math.Abs(c.x - 2), Math.Max(Math.Abs(c.y - 3), Math.Abs(c.z - 3))) < (slabs == 1 ? 2 : 1);
            DMesh3 block = Cells(room.Where(inBlock));
            var parts = new List<DMesh3> { Cells(all), Reversed(block) };
            if (solid)
                parts.Add(block);
            for (int k = 0; k < slabs; ++k)
                parts.Add(Reversed(Cells(room.Where(c => (solid || inBlock(c) == false) && (slabs == 1 || (c.x + 2) / 3 == k)))));
            DMesh3 file = Join(parts.ToArray());
            foreach (bool inward in new[] { false, true })
                Assert.Equal((1, 1), Counts(inward ? Reversed(file) : file));
            var random = new Random(3729);
            for (int i = 0; i < 10; ++i)
                Assert.Equal((1, 1), Counts(Shuffled(file, random)));
            SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
            double volume = all.Length - room.Length + room.Count(inBlock) + 1;
            // (NotCleanReason calls a surface that touches itself along an edge a crossing, so it is asked without the notch only)
            if (notch == false)
                AssertSolid(p, volume, 1e-9);
            Assert.Equal(PS.Success, p.Status);
            Assert.Equal(volume, Invariance.Volume(p.Result), 9);
            Assert.Equal((1, 1, true), (p.Report.DoubledInputs[0].Parts, p.Report.DoubledInputs[0].NestedParts, p.Report.DoubledInputs[0].ReadOneSide));
        }

        // the same triangles in another order, and the corners too
        static DMesh3 Shuffled(DMesh3 m, Random random)
        {
            int[] order = m.VertexIndices().OrderBy(_ => random.Next()).ToArray(), to = new int[m.MaxVertexID];
            var s = new DMesh3();
            foreach (int vid in order)
                to[vid] = s.AppendVertex(m.GetVertex(vid));
            foreach (Index3i t in m.Triangles().OrderBy(_ => random.Next()).ToArray())
                s.AppendTriangle(to[t.a], to[t.b], to[t.c]);
            return s;
        }

        // a room that touches the skin of the block with up to a tenth of its walls (more of them set UnclearSides): where the two touch, the skin and the wall of the room cancel, and what is left is a pocket
        // with a lid that has both sides. The first case is a cube cut out by itself in a room of 6 x 3 x 3
        [Fact]
        public void ARoomAtTheSkinCutOutInPieces_IsNamed()
        {
            Vector3i[] all = Block(7, 7, 7).ToArray();
            DMesh3 cut(Vector3i[] room, Vector3i[] block, bool twice = true)
                => Join(Cells(all), Reversed(Cells(twice ? room.Except(block) : room)), twice ? Reversed(Cells(block)) : new DMesh3());
            Vector3i[] at_skin = Block(6, 3, 3).Select(c => c + new Vector3i(0, 3, 2)).ToArray(), one = { new Vector3i(3, 4, 3) };
            foreach (bool inward in new[] { false, true }) {
                DMesh3 file = cut(at_skin, one);
                DoubledParts d = DoubledParts.Find(inward ? Reversed(file) : file, 0.45);
                Assert.Equal((1, 1, false), (d.Parts, d.Nested, d.Unclear));
            }
            SolidBooleanPipeline p = Run(cut(at_skin, one), Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
            AssertSolid(p, 343 - 54 + 1 + 1, 1e-9);
            Assert.Equal(1, p.Report.DoubledInputs[0].NestedParts);
            // a part outside of the room is not in it, also where another part is
            Assert.Equal((2, 1), Counts(Join(cut(at_skin, one), BothSides(Box(10, 0, 0, 11, 1, 1)))));
            Assert.Equal((1, 0), Counts(Join(cut(at_skin, one, false), BothSides(Box(10, 0, 0, 11, 1, 1)))));

            // the block close to a wall between two pieces of a room, of which only the other one is at the skin
            var random = new Random(3786);
            Vector3i[] wide = Block(4, 5, 5).Select(c => c + new Vector3i(2, 1, 1)).ToArray(), near = { new Vector3i(3, 3, 3) };
            Vector3i[] narrow = Block(1, 5, 5).Select(c => c + new Vector3i(1, 1, 1)).Append(new Vector3i(0, 3, 3)).ToArray();
            DMesh3 pieces = Join(cut(wide, near), Reversed(Cells(narrow)));
            for (int i = 0; i < 30; ++i) {
                DoubledParts d = DoubledParts.Find(Shuffled(pieces, random), 0.45);
                Assert.Equal((1, 1, false), (d.Parts, d.Nested, d.Unclear));
            }

            // random rooms with a random block cut out by itself, the rest around it in one to four pieces. Half of the rooms have a cube beside them that reaches the skin: where the block comes back, the report says so
            int filled = 0, at_the_skin = 0;
            for (int i = 0; i < 400; ++i) {
                Vector3i size = new Vector3i(3 + random.Next(4), 3 + random.Next(4), 3 + random.Next(4)), from = new Vector3i(random.Next(8 - size.x), random.Next(8 - size.y), random.Next(8 - size.z));
                bool cube = i % 4 < 2;
                if (cube) {
                    size.x = Math.Min(size.x, 5);
                    from.x = 1;
                }
                Vector3i inner = new Vector3i(1 + random.Next(size.x - 2), 1 + random.Next(size.y - 2), 1 + random.Next(size.z - 2));
                Vector3i at = from + new Vector3i(1 + random.Next(size.x - inner.x - 1), 1 + random.Next(size.y - inner.y - 1), 1 + random.Next(size.z - inner.z - 1));
                Vector3i[] room = Block(size.x, size.y, size.z).Select(c => c + from).Concat(cube ? new[] { new Vector3i(0, from.y + random.Next(size.y), from.z + random.Next(size.z)) } : new Vector3i[0]).ToArray();
                Vector3i[] block = Block(inner.x, inner.y, inner.z).Select(c => c + at).ToArray();
                int x = i % 2 == 0 ? 0 : from.x + 1 + random.Next(size.x - 1), y = i % 3 < 2 ? 0 : from.y + 1 + random.Next(size.y - 1);
                DMesh3 file = Join(room.Except(block).GroupBy(c => (c.x < x, c.y < y)).Select(piece => Reversed(Cells(piece))).Prepend(Reversed(Cells(block))).Prepend(Cells(all)).ToArray());
                file = Shuffled(file, random);
                DoubledParts d = DoubledParts.Find(file, 0.45);
                double volume = Invariance.Volume(d == null ? file : d.OneSide(file)), right = 343 - room.Length;
                if (Math.Abs(volume - right) < 1e-6)
                    continue;
                filled++;
                at_the_skin += room.Any(c => c.x == 0 || c.y == 0 || c.z == 0 || c.x == 6 || c.y == 6 || c.z == 6) && d.Unclear == false ? 1 : 0;
                Assert.True(d.Nested > 0 || d.Unclear, "room " + i + ": volume " + volume + ", right " + right);
            }
            Assert.True(filled > 400 / 4 && at_the_skin > 400 / 100, "filled " + filled + ", at the skin " + at_the_skin);
        }

        // triangles whose three corners lie on a line, stored in both directions (a print model of Thingi10K has five of them beside its solid): they enclose nothing, turned in space neither, where the corners are
        // on the line up to rounding only
        [Fact]
        public void TrianglesWithoutArea_AreNoOpenSolid()
        {
            var random = new Random(339);
            for (int i = 0; i < 300; ++i) {
                var line = new DMesh3();
                for (int k = 0; k < 1 + i % 3; ++k) {
                    Vector3d at = new Vector3d(5 + k, random.NextDouble(), random.NextDouble()), along = new Vector3d(0, 0.4 * (1 + i % 2), 0);
                    line.AppendTriangle(line.AppendVertex(at), line.AppendVertex(at + along), line.AppendVertex(at + (i % 4 == 0 ? 1.5 : 2) * along));
                }
                DMesh3 file = Join(Box(0, 0, 0, 1, 1, 1), BothSides(line));
                if (i > 3) {
                    MeshTransforms.Rotate(file, Vector3d.Zero, Quaterniond.AxisAngleD(new Vector3d(random.NextDouble(), random.NextDouble(), 0.1).Normalized, 360 * random.NextDouble()));
                    MeshTransforms.Scale(file, Math.Pow(10, random.Next(7) - 3));
                }
                DoubledParts d = DoubledParts.Find(file, 0.45);
                Assert.True(d == null || d.Any == false, "case " + i);
            }
            // a thin rod is a solid
            Assert.Equal((1, 0), Counts(BothSides(Box(0, 0, 0, 1e-5, 1e-5, 1))));
        }

        [Fact]
        public void APartOutsideOfARoom_IsNotNested()
        {
            Vector3i[] all = Block(7, 7, 7).ToArray(), pocket = Block(3, 3, 5).Select(c => new Vector3i(c.x + 3, c.y + 3, c.z + 2)).ToArray();
            DMesh3 part = BothSides(Cells(new[] { new Vector3i(4, 4, 4) }));
            // in a pocket that is open to the outside, without a room and with one around two sides of it, whose box holds the part
            Assert.Equal((1, 0), Counts(Join(Cells(all.Except(pocket)), part)));
            DMesh3 angle = Cells(Block(6, 6, 6).Where(c => c.x > 0 && c.y > 0 && c.z > 0 && (c.x == 1 || c.y == 1)));
            Assert.Equal((1, 0), Counts(Join(Cells(all.Except(pocket)), Reversed(angle), part)));
        }

        // a doubled cube that fills a cut-out cell of a block: a solid of its own, not one nested in a hollow space
        [Fact]
        public void APartOnTheSkin_IsNotNested()
        {
            Assert.Equal((1, 0), Counts(Join(Cells(Block(3, 3, 3)), BothSides(Cells(new[] { new Vector3i(1, 1, 3) })))));
        }

        static (int, int) Counts(DMesh3 file) { DoubledParts d = DoubledParts.Find(file, 0.45); return (d.Parts, d.Nested); }

        // a cube that was cut out of a box of 4 x 4 x 4 cubes, filled and cut out again: the same triangles as a hollow cell that a solid with both sides fills exactly. In the box, at its corner, and beside
        // another cut cube
        [Theory]
        [InlineData(1, false)] [InlineData(3, false)] [InlineData(1, true)]
        public void ACubeCutTwice_StaysEmpty_AndIsMarked(int at, bool beside)
        {
            DMesh3 cube = Cells(new[] { new Vector3i(at, at, at) }), file = Join(Cells(Block(4, 4, 4)), Reversed(cube), cube, Reversed(cube));
            if (beside)
                file = Join(file, Reversed(Cells(new[] { new Vector3i(at + 1, at, at) })));
            SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
            AssertSolid(p, (beside ? 62 : 63) + 1, 1e-9);
            Assert.True(Assert.Single(p.Report.DoubledInputs).UnclearSides);
            Assert.True(p.Report.RepairVolumeNotConfirmed);
        }

        // a cube with both sides on a slab that is stored three times: their common wall is there five times, two of the five are the cube's own
        [Theory]
        [InlineData(1)] [InlineData(3)]
        public void ADoubledCubeOnASolidStoredThreeTimes_IsRead(int size)
        {
            DMesh3 slab = Cells(Block(size, size, 1)), file = Join(slab, BothSides(slab), BothSides(Cells(new[] { new Vector3i(0, 0, 1) })));
            DoubledParts d = DoubledParts.Find(file, 0.45);
            Assert.Equal(size * size + 1, Invariance.Volume(d.OneSide(file)), 9);
            Assert.False(d.Unclear);
        }

        // a box of 4 x 4 x 4 cubes, some of them cut out as cubes inside out, and some of those filled again with a cube. A cut cube beside a filled one has walls that are there three times: two of the
        // three are the two sides of the filled cube, not of a solid in the cut one
        [Theory]
        [InlineData(3, 63, 1)] [InlineData(1, 61, 1)] [InlineData(3, 63, -1)] [InlineData(1, 61, -1)]
        public void ACutCubeBesideFilledOnes_StaysEmpty(int filled, double volume, int sign)
        {
            DMesh3 file = Cells(Block(4, 4, 4));
            var cut = new[] { new Vector3i(3, 3, 2), new Vector3i(2, 3, 3), new Vector3i(3, 2, 3), new Vector3i(3, 3, 3) };
            for (int i = 0; i < cut.Length; ++i) {
                DMesh3 cube = Cells(new[] { cut[i] });
                file = i < filled ? Join(file, cube, Reversed(cube)) : Join(file, Reversed(cube));
            }
            if (sign < 0)
                file = Reversed(file);
            DoubledParts d = DoubledParts.Find(file, 0.45);
            Assert.Equal(sign * volume, Invariance.Volume(d.OneSide(file)), 9);
            Assert.True(d.Unclear);
            if (sign > 0) {
                SolidBooleanPipeline p = Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide);
                AssertSolid(p, volume + 1, 1e-9);
                Assert.True(p.Report.RepairVolumeNotConfirmed);
            }
        }

        [Theory]
        [InlineData(1, 1, false)] [InlineData(-1, 1, false)] [InlineData(1, -1, false)] [InlineData(-1, -1, false)] [InlineData(1, 1, true)] [InlineData(-1, 1, true)] [InlineData(1, -1, true)] [InlineData(-1, -1, true)]
        public void ABoxWithTwoWallsStoredOnce_IsRead(int x, int y, bool onceLast)
        {
            // two sides next to each other are there once, the other four with both sides: read by one side it is closed
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            int[] once = box.TriangleIndices().Where(t => x * box.GetTriNormal(t).x + y * box.GetTriNormal(t).y > 0.5).ToArray(), both = box.TriangleIndices().Except(once).ToArray();
            DMesh3 file = onceLast ? Join(BothSides(Without(box, once)), Without(box, both)) : Join(Without(box, both), BothSides(Without(box, once)));
            DoubledParts d = DoubledParts.Find(file, 0.45);
            Assert.Equal((1, 0, 8, false), (d.Parts, d.Open, d.Drop.Count, d.Unclear));
            AssertSolid(Run(file, Box(10, 0, 0, 11, 1, 1), Ops.Union, Modes.ReadOneSide), 2, 0);
            // in another order of the triangles the first one of a wall, which gives the wall its side, can face in or out
            var random = new Random(7);
            for (int i = 0; i < 10; ++i) {
                var mixed = new DMesh3();
                foreach (Index3i t in file.TriangleIndices().OrderBy(_ => random.Next()).Select(file.GetTriangle))
                    mixed.AppendTriangle(mixed.AppendVertex(file.GetVertex(t.a)), mixed.AppendVertex(file.GetVertex(t.b)), mixed.AppendVertex(file.GetVertex(t.c)));
                d = DoubledParts.Find(mixed, 0.45);
                Assert.Equal((1, 0, 8, false), (d.Parts, d.Open, d.Drop.Count, d.Unclear));
            }
            // inside out as a whole, with a larger plain box that says so
            DMesh3 inward = Reversed(Join(file, Box(20, 0, 0, 22, 2, 2)));
            d = DoubledParts.Find(inward, 0.45);
            Assert.Equal((1, 0, 8, false), (d.Parts, d.Open, d.Drop.Count, d.Unclear));
            Assert.Equal(-9, Invariance.Volume(d.OneSide(inward)), 9);
            // the same wall can be that of an inside-out solid next to it: then it cannot be right for both
            DMesh3 near = Cells(new[] { new Vector3i(1, 0, 0) });
            near.ReverseOrientation();
            DMesh3 first = Cells(Block(1, 1, 1));
            DMesh3 five = Without(first, first.TriangleIndices().Where(t => first.GetTriNormal(t).x > 0.5).ToArray());
            d = DoubledParts.Find(Join(BothSides(five), near, Box(20, 0, 0, 22, 2, 2)), 0.45);
            Assert.Equal((1, true), (d.Parts, d.Unclear));
        }

        [Fact]
        public void TwoFlatSheetsWithTheSameOutline_HoldNothing()
        {
            // the lid of an open box, twice, with the two diagonals: together they have no opening
            DMesh3 box = Box(0, 0, 0, 1, 1, 1);
            box = Without(box, box.TriangleIndices().Where(t => box.GetTriNormal(t).z > 0.5).ToArray());
            DMesh3 Sheet(params Index3i[] triangles)
            {
                var m = new DMesh3();
                foreach (Vector3d v in new[] { new Vector3d(0, 0, 1), new Vector3d(1, 0, 1), new Vector3d(1, 1, 1), new Vector3d(0, 1, 1) })
                    m.AppendVertex(v);
                foreach (Index3i t in triangles)
                    m.AppendTriangle(t);
                return m;
            }
            DMesh3 one = Sheet(new Index3i(0, 1, 2), new Index3i(0, 2, 3)), other = Sheet(new Index3i(0, 1, 3), new Index3i(1, 2, 3));
            Assert.Null(DoubledParts.Find(Join(box, BothSides(one), BothSides(other)), 0.45));
        }

        [Fact]
        public void TrianglesStoredTwiceTheSameWay_AreNotDoubled()
        {
            DMesh3 twice = Join(Tool(), Tool());
            Assert.True(MeshRobustRepairRepeats.HasEqualKeys(twice));
            Assert.Null(DoubledParts.Find(twice, 0.45));
            Assert.Null(DoubledParts.Find(Join(BothSides(Tool()), Tool()), 0.45));
        }

        [Fact]
        public void EveryFrame_GivesTheSameReading()
        {
            DMesh3 a = Join(Workpiece(), BothSides(Box(6, 0, 0, 7, 2, 1)), BothSides(Without(Box(8, 0, 0, 9, 1, 1), 0)));
            DoubledParts first = DoubledParts.Find(a, 0.45);
            Assert.Equal((2, 1), (first.Parts, first.Open));
            foreach (Similarity s in Similarity.All()) {
                DoubledParts d = DoubledParts.Find(Invariance.Transformed(a, s), 0.45);
                Assert.Equal(first.Drop, d.Drop);
                Assert.Equal((first.Parts, first.Open, first.NotOriented, first.Nested), (d.Parts, d.Open, d.NotOriented, d.Nested));
            }
            foreach (Similarity s in new[] { Similarity.Pow2Small, Similarity.Pow2Large })
                Assert.Equal(first.Volume * s.Scale * s.Scale * s.Scale, DoubledParts.Find(Invariance.Transformed(a, s), 0.45).Volume);
            // solids that touch each other and a plain one: which side of a wall is which follows from the order around its edges
            var cells = Block(3, 3, 3).Select((c, i) => (Cell: c, Owner: i * 5 % 7 % 3)).ToArray();
            DMesh3 Owned(int o) => Cells(cells.Where(c => c.Owner == o).Select(c => c.Cell));
            DMesh3 block = Join(BothSides(Join(Owned(0), Owned(1))), Owned(2));
            first = DoubledParts.Find(block, 0.45);
            Assert.True(first.Parts > 1 && first.Drop.Count > 0);
            foreach (Similarity s in Similarity.All()) {
                DoubledParts d = DoubledParts.Find(Invariance.Transformed(block, s), 0.45);
                Assert.Equal(first.Drop, d.Drop);
                Assert.Equal((first.Parts, first.Open, first.Nested, first.Unclear), (d.Parts, d.Open, d.Nested, d.Unclear));
            }
        }

        [Fact]
        public void AnyScale_GivesTheSameReading()
        {
            // (an open part, touching solids of which some are stored once, and a file that is inside out as a whole)
            DMesh3 parts = Join(Workpiece(), BothSides(Box(6, 0, 0, 7, 2, 1)), BothSides(Without(Box(8, 0, 0, 9, 1, 1), 0)));
            var cells = Block(3, 3, 3).Select((c, i) => (Cell: c, Owner: i * 5 % 7 % 3)).ToArray();
            DMesh3 Owned(int o) => Cells(cells.Where(c => c.Owner == o).Select(c => c.Cell));
            foreach (DMesh3 file in new[] { parts, Reversed(parts), Join(BothSides(Join(Owned(0), Owned(1))), Owned(2)) }) {
                DoubledParts first = DoubledParts.Find(file, 0.45);
                Assert.True(first.Parts > 0 && first.Drop.Count > 0);
                foreach (int e in new[] { -1040, -1000, -500, -345, -300, -101, -60, 60, 101, 300, 345, 500, 1000 }) {
                    var s = new Similarity("2^" + e, Math.Pow(2, e), Matrix3d.Identity, Vector3d.Zero);
                    DMesh3 m = Invariance.Transformed(file, s), before = new DMesh3(m);
                    DoubledParts d = DoubledParts.Find(m, 0.45);
                    Assert.True(d != null, s.Name);
                    Assert.Equal(first.Drop, d.Drop);
                    Assert.Equal((first.Parts, first.Open, first.NotOriented, first.Nested, first.Unclear), (d.Parts, d.Open, d.NotOriented, d.Nested, d.Unclear));
                    Assert.True(before.IsSameMesh(m, true));
                    // (in the units of the file, as far as a double holds them)
                    Assert.Equal(first.Volume * s.Scale * s.Scale * s.Scale, d.Volume);
                    Assert.Equal(first.Area * s.Scale * s.Scale, d.Area);
                }
            }
        }
    }
}
