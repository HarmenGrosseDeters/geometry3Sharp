using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class SolidBooleanPipelineSourcesTests
    {
        static DMesh3 Sphere(Vector3d center, double radius, int n = 9)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 GridBox(Vector3d center, Vector3d extent, int cells = 4)
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(center, extent), EdgeVertices = cells + 1 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            return new DMesh3(box, true);
        }

        static DMesh3[] Spheres() => new[] { Sphere(Vector3d.Zero, 1), Sphere(new Vector3d(0.7, 0.31, 0.17), 0.9) };
        static DMesh3[] GridBoxes() => new[] { GridBox(Vector3d.Zero, Vector3d.One), GridBox(new Vector3d(1.1, 0.3, 0.2), Vector3d.One) };

        static SolidBooleanPipeline Run(DMesh3[] inputs, bool sources, Action<SolidBooleanPipeline> configure = null,
            ExactMeshBoolean.Operations op = ExactMeshBoolean.Operations.Union)
        {
            var p = new SolidBooleanPipeline(inputs, op) { TrackSources = sources };
            configure?.Invoke(p);
            p.Compute();
            return p;
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v), q = b.GetVertex(v);
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.x), BitConverter.DoubleToInt64Bits(q.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.y), BitConverter.DoubleToInt64Bits(q.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.z), BitConverter.DoubleToInt64Bits(q.z));
            }
            foreach (int t in a.TriangleIndices())
                Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
        }

        // the run with the map: the same result as without, and the judge accepts every claim against the inputs as passed
        static SolidBooleanPipeline Check(DMesh3[] inputs, Action<SolidBooleanPipeline> configure = null,
            ExactMeshBoolean.Operations op = ExactMeshBoolean.Operations.Union, bool slivers = false)
        {
            SolidBooleanPipeline without = Run(inputs, false, configure, op), with = Run(inputs, true, configure, op);
            Assert.Null(without.Sources);
            Assert.True(with.Status == SolidBooleanPipeline.PipelineStatus.Success, with.Error);
            AssertSameMesh(without.Result, with.Result);
            Assert.NotNull(with.Sources);
            Assert.Empty(SourceMapJudge.Faults(with.Result, SourceMapJudge.Claims(with.Sources), inputs, with.Sources.Tolerance, slivers));
            return with;
        }

        static bool Holds(DMesh3 m, int triangle, DMesh3 result, int t, double tolerance)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            m.GetTriVertices(triangle, ref a, ref b, ref c);
            Index3i f = result.GetTriangle(t);
            var source = new Triangle3d(a, b, c);
            return new[] { f.a, f.b, f.c }.All(v => new DistPoint3Triangle3(result.GetVertex(v), source).Compute().DistanceSquared <= tolerance * tolerance);
        }

        static int Count(SolidBooleanPipeline p, SourceKind kind) => p.Result.TriangleIndices().Count(t => p.Sources.Kind(t) == kind);

        [Theory]
        [InlineData(ExactMeshBoolean.Operations.Union)]
        [InlineData(ExactMeshBoolean.Operations.Difference)]
        public void WithoutReduction_EveryTriangleIsOnItsInput(ExactMeshBoolean.Operations op)
        {
            SolidBooleanPipeline p = Check(Spheres(), null, op);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On));
            Assert.True(p.Sources.Tolerance < 1e-9);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Reduction_ChangedTrianglesAreOnOnlyWhereAnInputTriangleHoldsThem(bool flat)
        {
            DMesh3[] inputs = flat ? GridBoxes() : Spheres();
            // (a low fraction moves every triangle of a curved surface, so nothing stays On there)
            SolidBooleanPipeline p = Check(inputs, x => x.TargetFraction = flat ? 0.4 : 0.85);
            Assert.True(p.Result.TriangleCount < 0.9 * p.Report.BooleanTriangles);
            Assert.True(Count(p, SourceKind.On) > 0);
            Assert.True(Count(p, SourceKind.Carried) > 0);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On) + Count(p, SourceKind.Carried));
            Assert.All(p.Result.TriangleIndices(), t => Assert.True(p.Sources.SourceCount(t) > 0));
            if (flat) {
                // every result triangle that one input triangle holds is called On, also where it is another one than before
                foreach (int t in p.Result.TriangleIndices())
                    if (inputs.Any(m => m.TriangleIndices().Any(i => Holds(m, i, p.Result, t, p.Sources.Tolerance + 1e-14))))
                        Assert.Equal(SourceKind.On, p.Sources.Kind(t));
                // a Carried triangle names a source at its new place, often one that was not its own before
                List<int> carried = p.Result.TriangleIndices().Where(t => p.Sources.Kind(t) == SourceKind.Carried).ToList();
                int under = carried.Count(t => {
                    TriangleProvenance s = p.Sources.Source(t, 0);
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    inputs[s.MeshIndex].GetTriVertices(s.SourceTriangle, ref a, ref b, ref c);
                    return new DistPoint3Triangle3(p.Result.GetTriCentroid(t), new Triangle3d(a, b, c)).Compute().DistanceSquared < 1e-18;
                });
                Assert.True(under * 3 > carried.Count, under + " of " + carried.Count);
                return;
            }
            // the judge rejects the Carried ones called On (on flat sides it need not: several input triangles may hold one together)
            SourceMapJudge.Claim[] claims = SourceMapJudge.Claims(p.Sources);
            foreach (int t in p.Result.TriangleIndices())
                if (claims[t].Kind == SourceKind.Carried)
                    claims[t].Kind = SourceKind.On;
            Assert.NotEmpty(SourceMapJudge.Faults(p.Result, claims, inputs, p.Sources.Tolerance, true));
        }

        [Fact]
        public void RepairedInput_ItsKeptTrianglesAreNamedAndTheFillIsUnknown()
        {
            DMesh3[] inputs = Spheres();
            int removed = inputs[0].TriangleIndices().OrderBy(t => inputs[0].GetTriCentroid(t).x).First();
            Vector3d hole = inputs[0].GetTriCentroid(removed);
            Assert.Equal(MeshResult.Ok, inputs[0].RemoveTriangle(removed, false));
            SolidBooleanPipeline p = Check(inputs, x => x.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair);
            Assert.Single(p.Report.RepairedInputs);
            int unknown = Count(p, SourceKind.Unknown);
            Assert.InRange(unknown, 1, 10);
            Assert.Equal(p.Result.TriangleCount - unknown, Count(p, SourceKind.On));
            Assert.All(p.Result.TriangleIndices().Where(t => p.Sources.Kind(t) == SourceKind.Unknown),
                t => Assert.True(p.Result.GetTriCentroid(t).Distance(hole) < 0.3));
        }

        [Fact]
        public void InputGrid_ClaimsHoldAgainstTheInputsAsPassed()
        {
            SolidBooleanPipeline p = Check(Spheres(), x => x.InputGrid = 1.0 / 1024, slivers: true);
            Assert.True(p.Report.InputSnappedVertices > 0);
            Assert.InRange(p.Sources.Tolerance, 1e-6, 2.0 / 1024);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On));
        }

        [Fact]
        public void EmptyResult_HasAnEmptyMap()
        {
            SolidBooleanPipeline p = Check(new[] { Sphere(Vector3d.Zero, 1), Sphere(new Vector3d(5, 0, 0), 1) }, null, ExactMeshBoolean.Operations.Intersection);
            Assert.Equal(0, p.Result.TriangleCount);
            Assert.Equal(0, p.Sources.MaxTriangleID);
        }

        [Fact]
        public void RefusedRun_HasNoMap_AndSwitchedOffAgain_Neither()
        {
            DMesh3 open = Sphere(Vector3d.Zero, 1);
            open.RemoveTriangle(0, false);
            var p = new SolidBooleanPipeline(Spheres(), ExactMeshBoolean.Operations.Union) { TrackSources = true };
            Assert.True(p.Compute());
            Assert.NotNull(p.Sources);
            p.Inputs = new List<DMesh3> { open, Sphere(new Vector3d(1, 0, 0), 1) };
            p.InputRepair = SolidBooleanPipeline.InputRepairModes.Refuse;
            p.RepairOnRefusal = false;
            Assert.False(p.Compute());
            Assert.Null(p.Sources);
            p.Inputs = Spheres().ToList();
            Assert.True(p.Compute());
            p.Diagnose();       // (it drops the result)
            Assert.Null(p.Sources);
            p.Inputs = Spheres().ToList();
            p.TrackSources = false;
            Assert.True(p.Compute());
            Assert.Null(p.Sources);
        }

        [Fact]
        public void BatchedUnion_IsUnknown()
        {
            DMesh3[] inputs = { Sphere(Vector3d.Zero, 1), Sphere(new Vector3d(0.7, 0, 0), 1), Sphere(new Vector3d(1.4, 0.1, 0), 1), Sphere(new Vector3d(2.1, 0, 0.1), 1) };
            // (also where the caller switches the merges' own map on: it speaks of the parts they merge, not of Inputs)
            SolidBooleanPipeline p = Check(inputs, x => { x.BatchUnion = SolidBooleanPipeline.BatchUnionModes.ForceBatched; x.ConfigureBoolean = b => b.TrackSources = true; });
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.Unknown));
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))), NoSharedVertices = false }.Generate().MakeDMesh();

        static DMesh3 Join(params DMesh3[] parts)
        {
            var m = new DMesh3();
            foreach (DMesh3 p in parts)
                MeshEditor.Append(m, p);
            return m;
        }

        // the orientation an On entry states is the one the input triangle has
        static void AssertOrientations(SolidBooleanPipeline p, DMesh3[] inputs)
        {
            foreach (int t in p.Result.TriangleIndices())
                for (int i = 0; p.Sources.Kind(t) == SourceKind.On && i < p.Sources.SourceCount(t); ++i) {
                    TriangleProvenance s = p.Sources.Source(t, i);
                    double dot = p.Result.GetTriNormal(t).Dot(inputs[s.MeshIndex].GetTriNormal(s.SourceTriangle));
                    Assert.True(s.Reversed ? dot < -0.99 : dot > 0.99, t + ": " + dot);
                }
        }

        [Fact]
        public void DoubledInput_NamesTheTrianglesOfTheFileAsPassed()
        {
            DMesh3 box = Box(0, 0, 0, 2, 2, 2), back = new DMesh3(box);
            back.ReverseOrientation();
            // (the reversed copy first, so that the side that is read has other ids than the same id)
            DMesh3[] inputs = { Join(back, box), Box(1, 1, 1, 3, 3, 3) };
            SolidBooleanPipeline p = Check(inputs);
            Assert.Equal(1, Assert.Single(p.Report.DoubledInputs).Parts);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On));
            AssertOrientations(p, inputs);
        }

        [Fact]
        public void RepairOnRefusal_NamesTheTrianglesOfTheInputsAsPassed()
        {
            DMesh3 open = Box(0, 0, 0, 10, 10, 10);
            open.RemoveTriangle(3);
            DMesh3[] inputs = { open, Box(5, -20, -20, 30, 30, 30) };
            SolidBooleanPipeline p = Check(inputs, x => x.RepairOnRefusal = true, ExactMeshBoolean.Operations.Difference);
            Assert.NotEmpty(p.Report.RepairedInputs);
            Assert.True(Count(p, SourceKind.On) > Count(p, SourceKind.Unknown));
            Assert.True(Count(p, SourceKind.Unknown) > 0);
        }

        [Fact]
        public void RepairOnRefusal_ThatKeepsTheFirstResult_KeepsItsMap()
        {
            // the first result is not clean, and the retry with "repaired" copies is another solid, so it is rejected
            Func<double, double, double, double, double, double, DMesh3> grid = (x0, y0, z0, x1, y1, z1) => new GridBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))), EdgeVertices = 9, NoSharedVertices = false }.Generate().MakeDMesh();
            DMesh3[] inputs = { grid(-2, -.3, -.3, 2, .3, .3), grid(-.3, -2, -.3, .3, 2, .3), grid(-.3, -.3, -2, .3, .3, 2), grid(1.4, 1.4, -.3, 2, 2, .3) };
            SolidBooleanPipeline p = Check(inputs, x => {
                x.TargetTriangleCount = 80;
                x.PreventSelfIntersections = false;
                x.MinTriangleQuality = 0;
                x.RepairOnRefusal = true;
                x.RobustRepairSetupForTests = r => {
                    r.PassThroughCleanParts = false;
                    r.MinVolumeIoU = 0;
                    if (r.Mesh.TriangleCount > 12)
                        r.RepairF = m => Box(m.CachedBounds.Min.x, m.CachedBounds.Min.y, m.CachedBounds.Min.z, m.CachedBounds.Max.x + 0.5, m.CachedBounds.Max.y, m.CachedBounds.Max.z);
                };
            }, slivers: true);
            Assert.Contains("the first result stays", p.Report.Route.Single(s => s.Name == "RepairOnRefusal").Change);
            Assert.True(Count(p, SourceKind.On) + Count(p, SourceKind.Carried) == p.Result.TriangleCount);
        }

        [Fact]
        public void SheetTool_NamesTheSheetAndTheSolid()
        {
            // a flat open square through the sphere, as the tool of a Difference
            var sheet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(-2, -2, 0.1), new Vector3d(2, -2, 0.1), new Vector3d(2, 2, 0.1), new Vector3d(-2, 2, 0.1) })
                sheet.AppendVertex(v);
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            DMesh3[] inputs = { Sphere(Vector3d.Zero, 1), sheet };
            SolidBooleanPipeline p = Check(inputs, null, ExactMeshBoolean.Operations.Difference);
            Assert.Contains(p.Report.Route, s => s.Name == "SheetRole");
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On));
            Assert.Contains(p.Result.TriangleIndices(), t => p.Sources.Source(t, 0).MeshIndex == 1);
            AssertOrientations(p, inputs);
        }

        [Fact]
        public void ExtendedSheet_TheStripIsUnknownAndEveryIdExists()
        {
            var sheet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0.1, 0.1, 2), new Vector3d(3.9, 0.1, 2), new Vector3d(3.9, 3.9, 2), new Vector3d(0.1, 3.9, 2) })
                sheet.AppendVertex(v);
            sheet.AppendTriangle(0, 1, 2);
            sheet.AppendTriangle(0, 2, 3);
            DMesh3[] inputs = { Box(0, 0, 0, 4, 4, 4), sheet };
            SolidBooleanPipeline p = Check(inputs, x => {
                x.InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
                x.SheetExtension = SolidBooleanPipeline.SheetExtensionModes.StatedSheets;
            }, ExactMeshBoolean.Operations.Difference);
            Assert.NotEmpty(p.Report.SheetExtensions);
            Assert.True(Count(p, SourceKind.Unknown) > 0);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On) + Count(p, SourceKind.Unknown));
            Assert.Contains(p.Result.TriangleIndices(), t => p.Sources.SourceCount(t) > 0 && p.Sources.Source(t, 0).MeshIndex == 1);
        }

        static DMesh3[] EdgeTouch(int n) => new[] { ReducerPairedContactsTests.Soup(ReducerPairedContactsTests.Box(Vector3d.Zero, n)), ReducerPairedContactsTests.Soup(ReducerPairedContactsTests.Box(new Vector3d(2, 2, 0), n)) };

        [Fact]
        public void PairPass_MapsTheResultOfTheSecondReduction()
        {
            SolidBooleanPipeline p = Check(EdgeTouch(16), x => { x.PairContactsMode = SolidBooleanPipeline.PairContactsModes.Auto; x.TargetFraction = 0.1; }, slivers: true);
            Assert.True(p.Report.PairPassKept);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On) + Count(p, SourceKind.Carried));
            // (the boxes meet in one line only, so also a Carried triangle has its box's triangles as sources)
            foreach (int t in p.Result.TriangleIndices()) {
                Vector3d c = p.Result.GetTriCentroid(t);
                int box = c.x + c.y < 2 ? 0 : 1;
                Assert.Equal(box, p.Sources.Source(t, 0).MeshIndex);
            }
        }

        [Fact]
        public void SeparatedSelfContacts_AreCarried()
        {
            // two square holes through a box that meet along an edge: the solid touches itself there
            DMesh3[] inputs = { Box(0, 0, 0, 8, 8, 8), Box(2, 2, -1, 4, 4, 9), Box(4, 4, -1, 6, 6, 9) };
            SolidBooleanPipeline p = Check(inputs, x => x.SeparateSelfContacts = 1e-3, ExactMeshBoolean.Operations.Difference);
            Assert.True(p.Report.SelfContactVerticesMoved > 0);
            Assert.True(Count(p, SourceKind.On) > 0);
            Assert.True(Count(p, SourceKind.Carried) > 0);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On) + Count(p, SourceKind.Carried));
        }

        [Fact]
        public void InsideOutInput_ThatIsTurned_IsNamedReversed()
        {
            // a body with a foot given inside out (ids 12..23): RepairOnRefusal turns the foot
            DMesh3 foot = Box(3, 3, 3, 5.5, 3.5, 3.5);
            foot.ReverseOrientation();
            DMesh3[] inputs = { Join(Box(0, 0, 0, 4, 4, 4), foot), Box(5, 3, 2, 7, 4, 4) };
            SolidBooleanPipeline p = Check(inputs, x => x.RepairOnRefusal = true);
            Assert.Single(p.Report.TurnedInputs);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On));
            Assert.All(p.Result.TriangleIndices(), t => {
                TriangleProvenance source = p.Sources.Source(t, 0);
                Assert.Equal(source.MeshIndex == 0 && source.SourceTriangle >= 12, source.Reversed);
            });
            AssertOrientations(p, inputs);
        }

        // moved: the repair also moves every vertex by less than the map's tolerance, so no corner position is kept.
        // spare: the input has one face twice, the other way round: 1 under a lower id than the face, 2 under the id that the
        // repair gives to the face
        [Theory]
        [InlineData(false, 0)]
        [InlineData(true, 0)]
        [InlineData(false, 1)]
        [InlineData(false, 2)]
        [InlineData(true, 2)]
        public void RepairThatRenumbersTriangles_NamesTheCallersIds(bool moved, int spare)
        {
            DMesh3 whole = Box(0, 0, 0, 2, 2, 2), open = new DMesh3(whole);
            open.RemoveTriangle(3);
            if (spare == 2) {
                // (face 0 is the repair's triangle 11, the id after the 11 that are left)
                open = new DMesh3(open, true);
                Index3i f = whole.GetTriangle(0);
                Assert.Equal(11, open.AppendTriangle(open.AppendVertex(open.GetVertex(f.a)), open.AppendVertex(open.GetVertex(f.c)),
                    open.AppendVertex(open.GetVertex(f.b))));
            }
            if (spare == 1) {
                var twice = new DMesh3();
                Index3i f = open.GetTriangle(0);
                int a = twice.AppendVertex(open.GetVertex(f.a)), b = twice.AppendVertex(open.GetVertex(f.b)), c = twice.AppendVertex(open.GetVertex(f.c));
                twice.AppendTriangle(a, c, b);
                int first = twice.MaxVertexID;
                foreach (int v in open.VertexIndices())
                    twice.AppendVertex(open.GetVertex(v));
                foreach (int t in open.TriangleIndices()) {
                    Index3i g = open.GetTriangle(t);
                    twice.AppendTriangle(first + g.a, first + g.b, first + g.c);
                }
                open = twice;
            }
            Vector3d step = moved ? new Vector3d(Math.Pow(2, -50), Math.Pow(2, -50), Math.Pow(2, -50)) : Vector3d.Zero;
            var renumbered = new DMesh3();
            foreach (int v in whole.VertexIndices())
                renumbered.AppendVertex(whole.GetVertex(v) + step);
            foreach (int t in whole.TriangleIndices().Reverse())
                renumbered.AppendTriangle(whole.GetTriangle(t));
            DMesh3[] inputs = { open, Box(1, 1, 1, 3, 3, 3) };
            // (moved: a merged triangle may list a neighbour that it covers only within the tolerance)
            SolidBooleanPipeline p = Check(inputs, x => {
                x.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                x.SkipAutoRepairForTests = true;
                x.RobustRepairSetupForTests = r => { r.PassThroughCleanParts = false; r.MinVolumeIoU = 0; r.RepairF = m => new DMesh3(renumbered); };
            }, slivers: moved);
            Assert.Single(p.Report.RepairedInputs);
            // the removed triangle's side is the fill; everything else is on a triangle the caller passed
            int unknown = Count(p, SourceKind.Unknown);
            Assert.InRange(unknown, 1, p.Result.TriangleCount / 4);
            Assert.Equal(p.Result.TriangleCount - unknown, Count(p, SourceKind.On));
            // the triangles that face the same way, also where another one holds the same place
            Assert.All(p.Result.TriangleIndices().SelectMany(t => Enumerable.Range(0, p.Sources.SourceCount(t)).Select(i => p.Sources.Source(t, i))),
                s => Assert.False(s.Reversed));
            // a kept triangle is found by its corners, without a search, unless the repair moved them
            if (moved)
                Assert.InRange(p.SourceSearchesForTests, 1, int.MaxValue);
            else
                Assert.InRange(p.SourceSearchesForTests, 0, unknown);
        }

        [Fact]
        public void RepairedLargeInputBesideASmallFirstOne_KeepsItsNames()
        {
            // (the tolerance comes from the largest coordinate of all inputs: the repair moves the far box by less than that,
            // but by far more than the near one's coordinates would allow)
            DMesh3 whole = Box(1000, 0, 0, 1002, 2, 2), open = new DMesh3(whole);
            open.RemoveTriangle(3);
            var moved = new DMesh3(whole);
            MeshTransforms.Translate(moved, new Vector3d(Math.Pow(2, -40), Math.Pow(2, -40), Math.Pow(2, -40)));
            SolidBooleanPipeline p = Check(new[] { Box(0, 0, 0, 1, 1, 1), open }, x => {
                x.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust;
                x.SkipAutoRepairForTests = true;
                x.RobustRepairSetupForTests = r => { r.PassThroughCleanParts = false; r.MinVolumeIoU = 0; r.RepairF = m => new DMesh3(moved); };
            }, slivers: true);
            Assert.Single(p.Report.RepairedInputs);
            Assert.InRange(Count(p, SourceKind.Unknown), 1, 2);
        }

        [Fact]
        public void ThinInputLeftOut_TheOtherInputsKeepTheirNumbers()
        {
            DMesh3[] inputs = { Box(5, 0, 0, 7, 2, 1e-4), Box(0, 0, 0, 2, 2, 2), Box(1, 1, 1, 3, 3, 3) };
            SolidBooleanPipeline p = Check(inputs, x => { x.MinThickness = 0.01; x.ThinInputs = SolidBooleanPipeline.ThinInputModes.TreatAsEmpty; });
            Assert.Single(p.Report.ThinInputs);
            Assert.Equal(p.Result.TriangleCount, Count(p, SourceKind.On));
            Assert.Equal(new[] { 1, 2 }, p.Result.TriangleIndices().Select(t => p.Sources.Source(t, 0).MeshIndex).Distinct().OrderBy(i => i));
        }

        // thin layers that the strict boolean refuses only for their thinness: the pipeline keeps the rounded mesh
        [Fact]
        public void ResultKeptForItsThinPartsOnly_HasItsMap()
        {
            SolidBooleanPipeline p = Check(SolidBooleanPipelineThinSolidTests.Layers().ToArray(), slivers: true);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, p.BooleanStatus);
            Assert.InRange(Count(p, SourceKind.Unknown), 0, p.Result.TriangleCount / 10);
        }

        [Fact]
        public void ReducedFillOfARepairedHole_StaysUnknown()
        {
            DMesh3 sphere = Sphere(Vector3d.Zero, 1);
            foreach (int t in sphere.TriangleIndices().Where(t => sphere.GetTriCentroid(t).x < -0.8).ToList())
                Assert.Equal(MeshResult.Ok, sphere.RemoveTriangle(t, true));
            DMesh3[] inputs = { sphere, Sphere(new Vector3d(0.7, 0.31, 0.17), 0.9) };
            SolidBooleanPipeline p = Check(inputs, x => { x.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair; x.TargetFraction = 0.25; });
            // the fill is a lid over the opening, inside the cap that was cut off: no input surface there
            List<int> lid = p.Result.TriangleIndices().Where(t => {
                Vector3d c = p.Result.GetTriCentroid(t);
                return c.x < -0.7 && c.y * c.y + c.z * c.z < 0.09;
            }).ToList();
            Assert.NotEmpty(lid);
            Assert.All(lid, t => Assert.Equal(SourceKind.Unknown, p.Sources.Kind(t)));
        }

        static string Text(SourceMap map)
        {
            return string.Join(";", Enumerable.Range(0, map.MaxTriangleID).Select(t => map.Kind(t) + ":" +
                string.Join(",", Enumerable.Range(0, map.SourceCount(t)).Select(i => map.Source(t, i)).Select(s => $"{s.MeshIndex}/{s.SourceTriangle}/{s.Reversed}"))));
        }

        [Fact]
        public void EveryFrame_TrueClaims_AndRepeatableAndScaleInvariant()
        {
            Action<SolidBooleanPipeline> reduce = x => x.TargetFraction = 0.5;
            SolidBooleanPipeline original = Run(Spheres(), true, reduce);
            Assert.Equal(Text(original.Sources), Text(Run(Spheres(), true, reduce).Sources));
            foreach (Similarity s in Similarity.All()) {
                DMesh3[] inputs = Spheres();
                foreach (DMesh3 m in inputs)
                    foreach (int v in m.VertexIndices().ToList())
                        m.SetVertex(v, s.Apply(m.GetVertex(v)));
                SolidBooleanPipeline p = Check(inputs, reduce, slivers: !s.IsExact);
                if (s.IsExact) {
                    Assert.Equal(Text(original.Sources), Text(p.Sources));
                    Assert.Equal(original.Sources.Tolerance * s.Scale, p.Sources.Tolerance);
                }
            }
        }
    }
}
