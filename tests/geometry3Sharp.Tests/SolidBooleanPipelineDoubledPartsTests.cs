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
            var p = new SolidBooleanPipeline(a, b, op) { DoubledPartsMode = mode, RepairOnRefusal = repair };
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
                    SolidBooleanPipeline p = Run(inputs[0], inputs[1], op, byRepair ? Modes.Report : Modes.ReadOneSide, byRepair);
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
        public void TheDefault_NamesTheInput_AndChangesNothingElse()
        {
            DMesh3 a = BothSides(Workpiece()), b = Tool();
            foreach (Ops op in AllOps) {
                SolidBooleanPipeline p = Run(a, b, op, Modes.Report);
                var raw = new ExactMeshBoolean(a, b, op);
                Assert.True(raw.Compute());
                Assert.Equal(PS.Success, p.Status);
                AssertSameMesh(raw.Result, p.Result);
                SolidBooleanDoubledInput d = Assert.Single(p.Report.DoubledInputs);
                Assert.Equal((0, 1, false), (d.Index, d.Parts, d.ReadOneSide));
                Assert.Empty(p.Report.Route);
            }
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
            SolidBooleanPipeline on = Run(Workpiece(), BothSides(open), Ops.Union, Modes.Report, true);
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
            DMesh3 body = Workpiece(), all = new DMesh3(body);
            Vector3d middle = new Vector3d(2, 2, 2);
            foreach (int e in body.EdgeIndices()) {
                Index2i ev = body.GetEdgeV(e);
                Vector3d p = body.GetVertex(ev.a), q = body.GetVertex(ev.b), c = (p + q) / 2;
                if ((p - q).Length < 5)
                    foreach (double h in new[] { 0.1, 0.2 })
                        all.AppendTriangle(all.AppendVertex(p), all.AppendVertex(q), all.AppendVertex(c + (c - middle).Normalized * h));
            }
            Assert.Equal(36, all.TriangleCount);
            DMesh3 a = BothSides(all);
            DoubledParts d = DoubledParts.Find(a, 0.45);
            Assert.Equal(0, d.NotOriented);
            Assert.InRange(d.Volume, 63.999, 72);
            DMesh3 one = d.OneSide(a);
            Assert.Equal(36, one.TriangleCount);
            Assert.InRange(MeshWindingAt(one, middle), 0.9, 1.1);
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
            AssertSolid(Run(a, Tool(), Ops.Union, Modes.Report, true), 72, 1e-9);
        }

        [Fact]
        public void TheCache_GivesTheSameResults_AndRepairsOnce()
        {
            DMesh3 a = Workpiece(), b = BothSides(Without(Tool(), 0));
            var cache = new SolidBooleanRepairCache();
            int repairs = 0;
            foreach (Ops op in AllOps) {
                var with = new SolidBooleanPipeline(a, b, op) { RepairOnRefusal = true, RepairOnRefusalCache = cache, RobustRepairSetupForTests = r => repairs++ };
                Assert.True(with.Compute(), with.Status + ": " + with.Error);
                SolidBooleanPipeline without = Run(a, b, op, Modes.Report, true);
                AssertSameMesh(without.Result, with.Result);
                Assert.Equal(1, Assert.Single(with.Report.DoubledInputs).Parts);
            }
            // (both inputs are given to the repair, once)
            Assert.Equal(2, repairs);
            // another mesh in the same object is another input
            b.Copy(BothSides(Box(1, 1, 3, 3, 3, 6)));
            var changed = new SolidBooleanPipeline(a, b, Ops.Intersection) { RepairOnRefusal = true, RepairOnRefusalCache = cache };
            Assert.True(changed.Compute());
            AssertSolid(changed, 4, 0);
            cache.Clear();
            Assert.Equal(0, cache.Count);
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
        }
    }
}
