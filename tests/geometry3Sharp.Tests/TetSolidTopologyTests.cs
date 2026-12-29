using System;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // TetMeshFidelity.SolidTopology: parts, through holes and hollow spaces against the exact solid, also where faces of the input cross (#2964: 10 of 100 real models came back as Success with other ones)
    public class TetSolidTopologyTests
    {
        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
            new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x0, y0, z0, x1, y1, z1)) }.Generate().MakeDMesh();
        static DMesh3 Less(DMesh3 a, DMesh3 b)
        {
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference); Assert.True(op.Compute()); return op.Result;
        }
        static DMesh3 Turned(DMesh3 m) { var r = new DMesh3(m); r.ReverseOrientation(); return r; }
        static DMesh3 Together(params DMesh3[] parts) { var all = new DMesh3(); foreach (DMesh3 p in parts) MeshEditor.Append(all, p); return all; }

        // a plate 40 x 40 x 10 with a through hole of the given width, and a bar that crosses it
        static DMesh3 Plate(double hole) => Less(Box(0, 0, 0, 40, 40, 10), Box(10, 10, -1, 10 + hole, 10 + hole, 11));
        static DMesh3 Bar => Box(25, 25, -5, 32, 32, 15);
        // (the comparison is what is tested here, so it is only reported unless a test asks for more; the refusal by default: TetShapeLimitsDefaultTests)
        static MeshTetrahedralization Tets(DMesh3 m, Action<MeshTetrahedralization> set = null) { var t = new MeshTetrahedralization(m) { Method = MeshTetrahedralization.TetMethod.AlphaWrap, RequireSameSolid = false, MaxWholeDistance = 0 }; set?.Invoke(t); t.Compute(); return t; }
        static void AssertShape(TetMeshFidelity.ShapeCounts? s, int parts, int holes, int hollows)
        {
            Assert.True(s.HasValue); Assert.Equal((parts, holes, hollows), (s.Value.Parts, s.Value.ThroughHoles, s.Value.Hollows));
        }

        // the parts with a removed ball before each: gaps in the numbers of vertices, edges and triangles, as after a repair; otherwise Together(parts)
        static DMesh3 WithGaps(params DMesh3[] parts)
        {
            var all = new DMesh3(); DMesh3 ball = new Sphere3Generator_NormalizedCube { Radius = 5, EdgeVertices = 12 }.Generate().MakeDMesh(); MeshTransforms.Translate(ball, new Vector3d(-90, 0, 0));
            foreach (DMesh3 p in parts) { MeshEditor.Append(all, ball); MeshEditor.Append(all, p); }
            foreach (int t in all.TriangleIndices().Where(t => all.GetTriCentroid(t).x < -50).ToArray()) Assert.Equal(MeshResult.Ok, all.RemoveTriangle(t));
            Assert.False(all.IsCompactV); Assert.True(all.IsClosed()); Assert.Equal(Together(parts).Vertices(), new DMesh3(all, true).Vertices()); return all;
        }
        static string Said(MeshTetrahedralization.TetStatus status, TetMesh3 tets, TetMeshFidelity f) => string.Join(" | ", status, tets == null ? "" : string.Join(" ", tets.Vertices) + string.Join(" ", tets.Tets),
            f == null ? "" : string.Join(" | ", f.Topology, f.SolidTopology, f.InputShape, f.ResultShape, f.ShapeNote, f.VolumeError, f.SurfaceDistance, f.WholeSurfaceDistance));

        // #4549: a closed input with gaps in its numbers threw where the solid of its slightly moved surface is asked for. That question and every way to make the tets say the same as without the gaps
        public static System.Collections.Generic.IEnumerable<object[]> GapCases() =>
            from shape in new[] { "nearly touching", "filled hole", "bodies that lie on each other", "two that cross", "hollow" } from way in new[] { "moved", "default", "keep the surface", "tolerance", "fill", "no wrap" } select new object[] { shape, way };
        [Theory, MemberData(nameof(GapCases))]
        public void GapsInTheVertexNumbers_ChangeNothing(string shape, string way)
        {
            DMesh3[] parts = shape == "filled hole" ? new[] { Plate(0.8), Bar } : shape == "bodies that lie on each other" ? new[] { Box(0, 0, 0, 10, 10, 10), Box(10, 2, 2, 18, 8, 8) }
                : shape == "nearly touching" ? new[] { Box(0, 0, 0, 10, 10, 10), Box(10.001, 0, 0, 20, 10, 10) } : shape == "hollow" ? new[] { Box(0, 0, 0, 10, 10, 10), Turned(Box(3, 3, 3, 7, 7, 7)) } : new[] { Box(0, 0, 0, 10, 10, 10), Box(5, 3, 4, 16, 7, 8) };
            string said(DMesh3 m)
            {
                if (way == "moved") {
                    TetMeshFidelity.Shells least = default, most = default; least.Parts = least.Holes = least.Hollows = 99; Assert.True(TetMeshFidelity.counts_if_moved(m, m.GetBounds().DiagonalLength, null, ref least, ref most));
                    Assert.True(least.Parts > 0 && least.Parts <= most.Parts && most.Parts < 99); return string.Join(" ", least.Parts, most.Parts, least.Holes, most.Holes, least.Hollows, most.Hollows, most.ThinParts, most.ThinHollows);
                }
                if (way == "no wrap") { var e = new MeshEnvelopeTetrahedralization(m) { EdgeLength = 0.15 }; e.Compute(); Assert.NotNull(e.Result); return Said(e.Status, e.Result, e.Fidelity); }
                var t = new MeshTetrahedralization(m) { FidelityRetries = 0, KeepInputSurface = way == "keep the surface", SurfaceTolerance = way == "tolerance" ? 0.002 : 0, FillEnclosedCavities = way == "fill" }; t.Compute(); return Said(t.Status, t.Result, t.Fidelity);
            }
            Assert.Equal(said(Together(parts)), said(WithGaps(parts)));
        }

        // large inputs take the four moved solids one after the other, for the memory: the answer is that of the small ones
        [Theory, InlineData(20, true), InlineData(66, false)]
        public void MovedSolids_OfLargeInputs_AreCountedToo(int edge, bool beside)
        {
            DMesh3 ball(double x) { var g = new Sphere3Generator_NormalizedCube() { EdgeVertices = edge, Radius = 5 }; g.Generate(); DMesh3 b = g.MakeDMesh(); new MergeCoincidentEdges(b).Apply(); MeshTransforms.Translate(b, x, 0.1, 0.2); return new DMesh3(b, true); }
            DMesh3 m = Together(ball(0), ball(7), ball(20)); Assert.True(m.IsClosed()); Assert.Equal(beside, TetMeshFidelity.few_enough_beside(m.TriangleCount));
            TetMeshFidelity.Shells least = default, most = default; least.Parts = least.Holes = least.Hollows = 99;
            Assert.True(TetMeshFidelity.counts_if_moved(m, m.GetBounds().DiagonalLength, null, ref least, ref most));
            Assert.Equal((2, 2, 0, 0, 0, 0), (least.Parts, most.Parts, least.Holes, most.Holes, least.Hollows, most.Hollows));
        }

        [Fact]
        public void FilledHole_WhereFacesCross_IsReported()
        {
            MeshTetrahedralization t = Tets(Together(Plate(0.8), Bar));
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status);
            Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, t.Fidelity.Topology);
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, t.Fidelity.SolidTopology);
            AssertShape(t.Fidelity.InputShape, 1, 1, 0); AssertShape(t.Fidelity.ResultShape, 1, 0, 0);
            Assert.Equal("0 through holes instead of 1", t.Fidelity.ShapeNote);
        }

        [Fact]
        public void KeptHole_WhereFacesCross_IsTheSame()
        {
            MeshTetrahedralization t = Tets(Together(Plate(8), Bar));
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, t.Fidelity.SolidTopology); Assert.Null(t.Fidelity.ShapeNote);
            AssertShape(t.Fidelity.InputShape, 1, 1, 0); AssertShape(t.Fidelity.ResultShape, 1, 1, 0);
        }

        // two bodies of several crossing boxes each, 0.5 apart: the wrap joins them
        [Fact]
        public void JoinedParts_WhereFacesCross_AreReported()
        {
            DMesh3 input = Together(Box(0, 0, 0, 20, 40, 10), Box(5, 5, -5, 12, 12, 15), Box(20.5, 0, 0, 40, 40, 10), Box(28, 28, -5, 35, 35, 15));
            TetMeshFidelity f = Tets(input).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology);
            AssertShape(f.InputShape, 2, 0, 0); Assert.StartsWith("1 parts instead of 2", f.ShapeNote);
        }

        // the same numbers by chance: two bodies that cross are one, and a third is joined to them. Two shells in, two out would be Same without a look at the crossing
        [Fact]
        public void EqualNumbersOfShells_WhereFacesCross_AreNotTakenForTheSame()
        {
            DMesh3 input = Together(Plate(0.8), Box(25, 25, -5, 32, 32, 15)); var one = new MeshTetrahedralization(Box(0, 0, 0, 40, 40, 10)) { Method = MeshTetrahedralization.TetMethod.AlphaWrap }; Assert.True(one.Compute());
            var ring = Less(Box(60, 0, 0, 80, 20, 10), Box(65, 5, -1, 75, 15, 11)); DMesh3 both = Together(input, ring);
            // shells: three with two holes. The tets: made for three separate boxes with two holes elsewhere have the same Euler number, the solid has two parts
            MeshTetrahedralization t = Tets(Together(Plate(8), Box(60, 0, 0, 80, 20, 10), Less(Box(60, 40, 0, 80, 60, 10), Box(65, 45, -1, 75, 55, 11))));
            var f = TetMeshFidelity.Measure(t.Result, both); f.Judge(t.Result, both);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.Topology);
            f.CompareSolid(t.Result, both);
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("3 parts instead of 2", f.ShapeNote);
        }

        [Fact]
        public void OpenInput_CouldNotBeChecked()
        {
            DMesh3 plate = Plate(8); plate.RemoveTriangle(plate.TriangleIndices().First(t => plate.GetTriNormal(t).z > 0.9));
            TetMeshFidelity f = Tets(Together(plate, Bar), t => t.MaxVolumeError = 0).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, f.SolidTopology); Assert.Equal("the input is open", f.ShapeNote); Assert.Null(f.InputShape);
        }

        [Fact]
        public void NoFacesCross_IsTopology()
        {
            TetMeshFidelity f = Tets(Plate(8)).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.Topology); Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.SolidTopology); Assert.Null(f.InputShape);
        }

        // a hollow space between crossing walls: the wrap fills it, and no shell of the input is a cavity
        [Fact]
        public void FilledHollow_BetweenCrossingWalls_IsReported()
        {
            DMesh3 input = Together(Box(0, 0, 0, 40, 40, 17), Box(0, 0, 23, 40, 40, 40), Box(0, 0, 10, 17, 40, 30), Box(23, 0, 10, 40, 40, 30), Box(10, 0, 10, 30, 17, 30), Box(10, 23, 10, 30, 40, 30));
            // (a hollow of 6 x 6 x 6 in a cube of 40: 0.3 % of the volume)
            MeshTetrahedralization t = Tets(input);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, t.Status);
            AssertShape(t.Fidelity.InputShape, 1, 0, 1); Assert.Equal("0 hollow spaces instead of 1", t.Fidelity.ShapeNote);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, Tets(input, x => x.FillEnclosedCavities = true).Fidelity.SolidTopology);
        }

        // bodies stored inside out are bodies; two that touch along an edge may be joined there
        [Fact]
        public void InsideOut_AndTouching()
        {
            DMesh3 plate = Plate(8); plate.ReverseOrientation();
            var solid = new TetInputStructures(); DMesh3 input = Together(plate, Box(60, 0, 0, 80, 20, 10), Box(70, 10, -5, 75, 15, 15));
            TetMeshFidelity f = Tets(input).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.SolidTopology); AssertShape(f.InputShape, 2, 1, 0);

            TetMeshFidelity g = Tets(Together(Box(0, 0, 0, 20, 20, 20), Box(20, 20, 0, 40, 40, 20))).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, g.SolidTopology); Assert.Equal(1, g.ResultShape.Value.Parts); Assert.Equal(2, g.InputShape.Value.Parts);
        }

        // a body that stands on another one: no common vertex, and the exact solid keeps two shells. Joined is right; across a gap it is not
        [Theory]
        [InlineData(1e-12, false)]
        [InlineData(0.001, false)]
        [InlineData(0.1, true)]
        public void BodiesInContact_MayBeJoined(double gap, bool differs)
        {
            DMesh3 input = Together(Box(0, 0, 0, 40, 40, 10), Box(5, 5, -5, 12, 12, 5), Box(20, 20, 10 + gap, 30, 30, 20));
            TetMeshFidelity f = Tets(input, t => t.RequireSameTopology = false).Fidelity;
            Assert.Equal(1, f.ResultShape.Value.Parts); Assert.Equal(2, f.InputShape.Value.Parts);
            Assert.Equal(differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.Same, f.SolidTopology);
            Assert.Equal(differs ? "1 parts instead of 2" : null, f.ShapeNote);
        }

        // where parts touch, another number of holes can come from the contact: it is said, but it is no proof of a wrong result
        [Fact]
        public void OtherHoles_WherePartsTouch_CouldNotBeChecked()
        {
            // two bodies in contact and a filled hole
            TetMeshFidelity f = Tets(Together(Plate(0.8), Bar, Box(2, 25, 10.001, 12, 35, 20))).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, f.SolidTopology); Assert.Contains("can explain 0 through holes instead of 1", f.ShapeNote); AssertShape(f.InputShape, 2, 1, 0);
            // one body whose arms touch along an edge: a ring if they are joined there
            f = Tets(Together(Box(0, 0, -10, 40, 40, 0), Box(2, 2, -5, 10, 10, 10), Box(30, 30, -5, 38, 38, 10), Box(0, 0, 5, 20, 20, 20), Box(20, 20, 5, 40, 40, 20))).Fidelity;
            Assert.Equal(1, f.InputShape.Value.Parts); Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, f.SolidTopology); Assert.Contains("can explain 1 through holes instead of 0", f.ShapeNote);
        }

        // a plug that fills a hole up to a slit, held by a bar that crosses it and the plate: one body with through holes as narrow as the slit. Below 0.01 % of the diagonal (0.0075) their number means nothing
        [Theory, InlineData(0.001, false), InlineData(0.003, false), InlineData(0.02, true), InlineData(0.1, true)]
        public void Slits_CountOnlyIfTheyHaveAWidth(double slit, bool differs)
        {
            DMesh3 input = Together(Plate(8), Box(10 + slit, 10 + slit, 0, 18 - slit, 18 - slit, 10), Box(5, 12, -2, 25, 16, 12));
            foreach (bool soup in new[] { false, true }) {
                if (soup) { var apart = new DMesh3(); foreach (int t in input.TriangleIndices()) { Index3i i = input.GetTriangle(t); apart.AppendTriangle(apart.AppendVertex(input.GetVertex(i.a)), apart.AppendVertex(input.GetVertex(i.b)), apart.AppendVertex(input.GetVertex(i.c))); } input = apart; }
                TetMeshFidelity f = Tets(input).Fidelity;
                AssertShape(f.InputShape, 1, 2, 0); AssertShape(f.ResultShape, 1, 0, 0);
                Assert.Equal(differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.NotComparable, f.SolidTopology);
                Assert.Equal(differs ? "0 through holes instead of 2" : "the input has 0 to 2 through holes if its surface moves by 0.01 % of the diagonal, the tets have 0", f.ShapeNote);
            }
        }

        // slits, and a real hole that is filled: fewer holes than the input has in any case
        [Fact]
        public void AFilledHoleBesideSlits_IsReported()
        {
            DMesh3 plate = Less(Plate(8), Box(33, 33, -1, 33.8, 33.8, 11));
            TetMeshFidelity f = Tets(Together(plate, Box(10.001, 10.001, 0, 17.999, 17.999, 10), Box(5, 12, -2, 25, 16, 12))).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("0 through holes instead of 3", f.ShapeNote);
        }

        // what is smaller or thinner than the limits may be there or not, what is larger counts
        [Theory]
        [InlineData(0.3, 0.3, false, false)]       // (the diagonal is 60: 1 % is 0.6)
        [InlineData(1, 1, false, true)]
        [InlineData(10, 0.004, false, false)]      // (a sheet thinner than 0.01 %)
        [InlineData(10, 0.02, false, true)]
        [InlineData(10, 0.05, true, false)]        // (a hollow space thinner than 0.2 %)
        [InlineData(10, 0.3, true, true)]
        public void SmallAndThinBodies_AreNotMissed(double width, double thickness, bool hollow, bool differs)
        {
            DMesh3 input = Together(Box(0, 0, 0, 40, 40, 20), Box(5, 5, -5, 12, 12, 25)); TetMesh3 tets = Tets(input).Result;
            DMesh3 more = hollow ? Box(20, 20, 10, 20 + width, 20 + width, 10 + thickness) : Box(20, 20, 23, 20 + width, 20 + width, 23 + thickness);
            if (hollow) more.ReverseOrientation();
            DMesh3 all = Together(input, more); var f = TetMeshFidelity.Measure(tets, all); f.Judge(tets, all); f.CompareSolid(tets, all);
            Assert.Equal(differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.Same, f.SolidTopology);
        }

        static DMesh3 Soup(DMesh3 input)
        {
            var soup = new DMesh3();
            foreach (int t in input.TriangleIndices()) { Index3i v = input.GetTriangle(t); soup.AppendTriangle(soup.AppendVertex(input.GetVertex(v.a)), soup.AppendVertex(input.GetVertex(v.b)), soup.AppendVertex(input.GetVertex(v.c))); }
            return soup;
        }
        // a file without shared vertices is closed once equal positions are one
        [Fact]
        public void TriangleSoup_IsReadAsClosed()
        {
            TetMeshFidelity f = Tets(Soup(Together(Plate(8), Bar))).Fidelity;
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.SolidTopology); AssertShape(f.InputShape, 1, 1, 0);
        }

        [Fact]
        public void RequireSameSolid_Refuses_AndPassesWhatAFinerTryKeeps()
        {
            MeshTetrahedralization t = Tets(Together(Plate(0.8), Bar), x => { x.RequireSameSolid = true; x.FidelityRetries = 0; });
            Assert.Equal(MeshTetrahedralization.TetStatus.InputNotFollowed, t.Status); Assert.Contains("0 through holes instead of 1 (RequireSameSolid)", t.Error); Assert.NotNull(t.Result);
            void coarse(MeshTetrahedralization x) { x.RelativeAlpha = 40; x.RelativeOffset = 1000; x.FidelityRetries = 1; }
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, Tets(Together(Plate(2), Bar), coarse).Fidelity.SolidTopology);
            MeshTetrahedralization finer = Tets(Together(Plate(2), Bar), x => { coarse(x); x.RequireSameSolid = true; });
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, finer.Status); Assert.Equal(TetMeshFidelity.TopologyResult.Same, finer.Fidelity.SolidTopology); Assert.True(finer.Counts["fidelity_retries"] > 0);
        }

        // two boxes that cross and a third at a gap: the second try is too thick for the volume and bridges the gap, the third, made for the volume, has both right. Where it bridges the gap too, it is refused all the same,
        // and the third is kept: it misses one limit, the second two
        [Theory, InlineData(0.4, true), InlineData(0.3, false)]
        public void RequireSameSolid_DoesNotStopTheTryForTheVolume(double gap, bool open)
        {
            DMesh3 input = Together(Box(0, 0, 0, 6, 10, 3), Box(3, 3, 1, 8, 7, 2), Box(8 + gap, 0, 0, 12, 10, 3));
            MeshTetrahedralization coarse(int retries, bool same) => Tets(input, x => { x.RelativeAlpha = 20; x.RelativeOffset = 10; x.FidelityRetries = retries; x.RequireSameSolid = same; });
            MeshTetrahedralization second = coarse(2, true), without = coarse(3, false), with = coarse(3, true);
            Assert.Equal("1 parts instead of 2", second.Fidelity.ShapeNote); Assert.True(second.Fidelity.VolumeError > second.MaxVolumeError);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, without.Status); Assert.Equal(open ? TetMeshFidelity.TopologyResult.Same : TetMeshFidelity.TopologyResult.Different, without.Fidelity.SolidTopology);
            Assert.Equal(open ? MeshTetrahedralization.TetStatus.Success : MeshTetrahedralization.TetStatus.InputNotFollowed, with.Status); Assert.Equal(without.Result.Tets, with.Result.Tets); Assert.Equal(without.Result.Vertices, with.Result.Vertices);
            if (!open) { Assert.Contains("1 parts instead of 2 (RequireSameSolid)", with.Error); Assert.DoesNotContain("volume", with.Error); }
        }

        // a block with a slot that a narrower slit opens: closed in the first try (no hole: right by chance), a ring in the second, which misses the volume and the shape, and right in the third.
        // The first misses fewer limits than the second, but the third is made from the second
        [Fact]
        public void RequireSameSolid_TheTryForTheVolumeStartsFromTheSecond()
        {
            DMesh3 input = Together(Less(Less(Box(0, 0, 0, 12, 10, 3), Box(2, 3, -1, 3, 8, 4)), Box(2.2, 7, -1, 2.6, 11, 4)), Box(9, 3, -1, 11, 7, 4));
            MeshTetrahedralization coarse(int retries, bool same) => Tets(input, x => { x.RelativeAlpha = 20; x.RelativeOffset = 10; x.FidelityRetries = retries; x.RequireSameSolid = same; });
            MeshTetrahedralization two = coarse(2, true), without = coarse(3, false), with = coarse(3, true);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, two.Fidelity.SolidTopology); Assert.True(two.Fidelity.VolumeError > 0.3); Assert.True(coarse(2, false).Fidelity.VolumeError < 0.3);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, without.Status); Assert.Equal(MeshTetrahedralization.TetStatus.Success, with.Status); Assert.Equal(without.Result.Tets, with.Result.Tets);
        }

        [Fact]
        public void TheTetsAreTheSame_WithAndWithoutTheCheck_AndOnASecondRun()
        {
            DMesh3 input = Together(Plate(0.8), Bar); MeshTetrahedralization with = Tets(input), without = Tets(input, x => x.CheckCrossingInput = false);
            Assert.Equal(without.Result.Vertices, with.Result.Vertices); Assert.Equal(without.Result.Tets, with.Result.Tets); Assert.Equal(without.Status, with.Status);
            Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, without.Fidelity.SolidTopology); Assert.Null(without.Fidelity.ShapeNote);
            string note = with.Fidelity.ShapeNote; Assert.True(with.Compute()); Assert.Equal(note, with.Fidelity.ShapeNote); Assert.Equal(without.Result.Vertices, with.Result.Vertices);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void TheCountsDoNotDependOnTheFrame(string frame)
        {
            Similarity s = Similarity.ByName(frame); DMesh3 input = Together(Plate(0.8), Bar); TetMesh3 tets = Tets(input).Result;
            for (int i = 0; i < tets.Vertices.Count; ++i) tets.Vertices[i] = s.Apply(tets.Vertices[i]);
            DMesh3 moved = Invariance.Transformed(input, s); var f = TetMeshFidelity.Measure(tets, moved); f.Judge(tets, moved); f.CompareSolid(tets, moved);
            Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); AssertShape(f.InputShape, 1, 1, 0); AssertShape(f.ResultShape, 1, 0, 0);
        }

        [Fact]
        public void ACancelDuringTheCheck_IsCancelled()
        {
            DMesh3 input = Together(Plate(0.8), Bar); TetMesh3 tets = Tets(input).Result; var f = TetMeshFidelity.Measure(tets, input); f.Judge(tets, input);
            Assert.False(f.CompareSolid(tets, input, false, new TetInputStructures(), () => true)); Assert.Equal(TetMeshFidelity.TopologyResult.NotComparable, f.SolidTopology);
        }

        // the result of the wrap stays, as in a cancelled finer try; that within a tolerance does not, as in its other stages
        [Theory, InlineData(false, false), InlineData(false, true), InlineData(true, false), InlineData(true, true)]
        public void ACancelDuringTheCheck_EndsCompute(bool tolerance, bool require)
        {
            int asked = 0;
            MeshTetrahedralization tm = Tets(Together(Plate(0.8), Bar), t => {
                t.RequireSameSolid = require; if (tolerance) t.SurfaceTolerance = 0.002;
                t.CancelF = () => new System.Diagnostics.StackTrace().ToString().Contains("CompareSolid") && ++asked > 0; });
            Assert.Equal(1, asked); Assert.Equal(MeshTetrahedralization.TetStatus.Cancelled, tm.Status); Assert.Equal(tolerance, tm.Result == null); Assert.Equal(tolerance, tm.Targets == null);
        }

        // a shape of grid cells, without a boolean: a cell is there unless it is at an odd place along all axes with several cells. One axis with one cell: a frame with through holes; three with three: a hollow shell
        sealed class Cells
        {
            public double[] X, Y, Z; public bool InsideOut;
            static bool odd(double[] at, double x, ref bool several) { if (at.Length == 2) return true; several = true; int i = Array.FindLastIndex(at, a => a < x); return i % 2 == 1; }
            public bool Has(Vector3d p)
            {
                if (p.x < X[0] || p.x > X[X.Length - 1] || p.y < Y[0] || p.y > Y[Y.Length - 1] || p.z < Z[0] || p.z > Z[Z.Length - 1]) return false;
                bool several = false; return !(odd(X, p.x, ref several) & odd(Y, p.y, ref several) & odd(Z, p.z, ref several)) || !several;
            }
            public DMesh3 Mesh() { DMesh3 m = CellTets(this).ToSurfaceMesh(); Assert.True(m.IsClosed() && BooleanOracle.Volume(m) > 0); if (InsideOut) m.ReverseOrientation(); return m; }
        }
        static Cells Shape(double[] x, double[] y, double[] z, bool insideOut = false) => new Cells { X = x, Y = y, Z = z, InsideOut = insideOut };
        static double[] At(params double[] x) => x;
        // the tets of what the shapes cover together, six for each cell of their common grid
        static TetMesh3 CellTets(params Cells[] shapes)
        {
            double[] all(Func<Cells, double[]> of) => shapes.SelectMany(of).Distinct().OrderBy(a => a).ToArray(); double[] x = all(c => c.X), y = all(c => c.Y), z = all(c => c.Z);
            var m = new TetMesh3(); var at = new System.Collections.Generic.Dictionary<Index3i, int>();
            int vertex(Index3i i) { if (!at.TryGetValue(i, out int v)) { at[i] = v = m.Vertices.Count; m.Vertices.Add(new Vector3d(x[i.a], y[i.b], z[i.c])); } return v; }
            for (int i = 0; i + 1 < x.Length; ++i) for (int j = 0; j + 1 < y.Length; ++j) for (int k = 0; k + 1 < z.Length; ++k) {
                var middle = new Vector3d((x[i] + x[i + 1]) / 2, (y[j] + y[j + 1]) / 2, (z[k] + z[k + 1]) / 2); if (!shapes.Any(c => c.Has(middle))) continue;
                foreach (int[] order in new[] { new[] { 0, 1, 2 }, new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 0, 2, 1 }, new[] { 2, 1, 0 }, new[] { 1, 0, 2 } }) {
                    var corner = new Index3i(i, j, k); var v = new int[4]; v[0] = vertex(corner); for (int n = 0; n < 3; ++n) { corner[order[n]]++; v[n + 1] = vertex(corner); }
                    m.Tets.Add(new Index4i(v[0], v[1], v[2], v[3]));
                }
            }
            return Oriented(m);
        }
        static TetMesh3 Oriented(TetMesh3 m)       // (and with their boundary)
        {
            for (int t = 0; t < m.Tets.Count; ++t) { Index4i i = m.Tets[t]; Vector3d a = m.Vertices[i.a]; if ((m.Vertices[i.b] - a).Dot((m.Vertices[i.c] - a).Cross(m.Vertices[i.d] - a)) < 0) m.Tets[t] = new Index4i(i.a, i.c, i.b, i.d); }
            var once = new System.Collections.Generic.Dictionary<Index3i, Index3i>();
            foreach (Index4i i in m.Tets) foreach (Index3i f in new[] { new Index3i(i.a, i.c, i.b), new Index3i(i.a, i.b, i.d), new Index3i(i.a, i.d, i.c), new Index3i(i.b, i.c, i.d) }) {
                int[] v = { f.a, f.b, f.c }; Array.Sort(v); var key = new Index3i(v[0], v[1], v[2]); if (!once.Remove(key)) once[key] = f;
            }
            m.BoundaryTriangles.AddRange(once.OrderBy(f => f.Key.a).ThenBy(f => f.Key.b).ThenBy(f => f.Key.c).Select(f => f.Value)); return m;
        }
        // the tets of each shape, not joined where they touch
        static TetMesh3 SideBySide(params Cells[] shapes)
        {
            var m = new TetMesh3();
            foreach (Cells c in shapes) { TetMesh3 one = CellTets(c); int n = m.Vertices.Count; m.Vertices.AddRange(one.Vertices); foreach (Index4i t in one.Tets) m.Tets.Add(new Index4i(t.a + n, t.b + n, t.c + n, t.d + n)); }
            return Oriented(m);
        }
        static TetMeshFidelity Compared(TetMesh3 tets, DMesh3 input, bool hollowsFilled = false) { var f = TetMeshFidelity.Measure(tets, input); f.Judge(tets, input); f.CompareSolid(tets, input, hollowsFilled); return f; }
        static DMesh3 MeshOf(params Cells[] shapes) => Together(shapes.Select(c => c.Mesh()).ToArray());

        // no faces cross, but the input has a hollow space: a lost body, or the hollow filled, must not be the same because the sums over all shells are
        [Fact]
        public void ALostBody_OrAFilledHollow_IsNotHiddenByTheOther()
        {
            Cells shell = Shape(At(0, 1, 2, 3), At(0, 1, 2, 3), At(0, 1, 2, 3)), full = Shape(At(0, 3), At(0, 3), At(0, 3)), second = Shape(At(4, 5), At(4, 5), At(4, 5)); DMesh3 input = MeshOf(shell, second);
            TetMeshFidelity f = Compared(CellTets(shell, second), input); Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.SolidTopology); AssertShape(f.InputShape, 2, 0, 1);
            f = Compared(CellTets(shell), input); Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("1 parts instead of 2", f.ShapeNote);
            f = Compared(CellTets(full, second), input); Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("0 hollow spaces instead of 1", f.ShapeNote);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, Compared(CellTets(full, second), input, true).SolidTopology);
        }

        // #4374: two bodies that touch or nearly do may be one part of the tets, so a third one can be lost at the right number of parts. Also a hollow space that is filled while another one opens
        [Fact]
        public void ALostBody_IsNotHiddenByTwoThatTouch() { foreach (Similarity s in Similarity.All()) lost_beside_two(s); }
        static void lost_beside_two(Similarity s)
        {
            Cells left = Shape(At(0, 5), At(0, 10), At(0, 10)), both = Shape(At(0, 10), At(0, 10), At(0, 10)), plate = Shape(At(1.026, 1.206), At(1.71, 1.89), At(10.1, 10.118));
            foreach (double gap in new[] { 0, 0.00085 }) {
                Cells right = Shape(At(5 + gap, 10 + gap), At(0, 10), At(0, 10)); DMesh3 input = Invariance.Transformed(MeshOf(left, right, plate), s);
                TetMesh3 moved(TetMesh3 m) { for (int i = 0; i < m.Vertices.Count; ++i) m.Vertices[i] = s.Apply(m.Vertices[i]); return m; }
                foreach (TetMesh3 lost in new[] { SideBySide(left, right), CellTets(both) }) {
                    TetMeshFidelity f = Compared(moved(lost), input); Assert.True(f.SolidTopology == TetMeshFidelity.TopologyResult.Different, s + ", " + gap + ": " + f.SolidTopology);
                }
                TetMeshFidelity joined = Compared(moved(SideBySide(both, plate)), input), apart = Compared(moved(SideBySide(left, right, plate)), input);
                Assert.NotEqual(TetMeshFidelity.TopologyResult.Different, joined.SolidTopology); Assert.NotEqual(TetMeshFidelity.TopologyResult.Different, apart.SolidTopology);
            }
        }

        // boxes on a grid that touch each other in many ways: the tets of all of them are never different, and without any one of them they always are
        [Fact]
        public void AnyLostBody_AmongSeveralThatTouch_IsMissed()
        {
            int lost = 0;
            for (int seed = 0; seed < 40; ++seed) {
                var r = new Random(seed); var used = new System.Collections.Generic.HashSet<(int, int, int)>(); var boxes = new System.Collections.Generic.List<Cells>();
                while (boxes.Count < 4) {
                    int x = r.Next(3), y = r.Next(3), z = r.Next(2); if (!used.Add((x, y, z))) continue;
                    double w = r.Next(2) == 0 ? 10 : 2, h = r.Next(2) == 0 ? 10 : 0.5; boxes.Add(Shape(At(10 * x, 10 * x + w), At(10 * y, 10 * y + 10), At(10 * z, 10 * z + h), seed % 2 == 1));       // (full cells touch, the others only on one side; every second set is inside out)
                }
                DMesh3 input = MeshOf(boxes.ToArray()); TetMeshFidelity f = Compared(SideBySide(boxes.ToArray()), input); Assert.True(f.SolidTopology != TetMeshFidelity.TopologyResult.Different, seed + ": " + f.ShapeNote);
                for (int k = 0; k < boxes.Count; ++k, ++lost) {
                    f = Compared(SideBySide(boxes.Where((b, i) => i != k).ToArray()), input); Assert.True(f.SolidTopology == TetMeshFidelity.TopologyResult.Different, seed + " without " + k + ": " + f.SolidTopology);
                }
            }
            Assert.Equal(160, lost);
            // (also in a file without shared vertices)
            Cells one = Shape(At(0, 10), At(0, 10), At(0, 10)), next = Shape(At(10, 20), At(0, 10), At(0, 4)); Assert.Equal("lost 1 body of the input", Compared(CellTets(one), Soup(MeshOf(one, next))).ShapeNote);
        }

        // the numbers are right, but a hollow space is filled and another one opened; a part is lost and another one split off
        [Fact]
        public void TheRightNumber_OfOtherParts_IsDifferent()
        {
            Cells here = Shape(At(0, 1, 9, 20), At(0, 1, 9, 10), At(0, 1, 9, 10)), there = Shape(At(0, 11, 19, 20), At(0, 1, 9, 10), At(0, 1, 9, 10));
            TetMeshFidelity f = Compared(CellTets(here), MeshOf(there)); Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("filled 1 hollow space of the input", f.ShapeNote);
            f = Compared(CellTets(here), MeshOf(here)); Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.SolidTopology);
            f = Compared(CellTets(here), MeshOf(there), true); Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.SolidTopology);
            Cells bar = Shape(At(0, 20), At(0, 5), At(0, 5)), half = Shape(At(0, 9.99), At(0, 5), At(0, 5)), rest = Shape(At(10.01, 20), At(0, 5), At(0, 5)), box = Shape(At(0, 5), At(20, 25), At(0, 5));
            f = Compared(SideBySide(half, rest), MeshOf(bar, box)); Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("lost 1 part of the input", f.ShapeNote);
        }

        // what counts is the volume, not the surface: of a cube on a wide sheet, the cube alone is more than half, the sheet alone is not (the distance of the surfaces says that the sheet is gone)
        [Theory, InlineData(true), InlineData(false)]
        public void HalfOfABody_IsHalfOfItsVolume(bool cube)
        {
            Cells sheet = Shape(At(0, 40), At(0, 40), At(0, 0.3)), block = Shape(At(15, 25), At(15, 25), At(0, 10)), other = Shape(At(0, 5), At(0, 5), At(20, 25)); DMesh3 input = Together(CellTets(sheet, block).ToSurfaceMesh(), other.Mesh());
            TetMeshFidelity f = Compared(SideBySide(cube ? block : sheet, other), input);
            Assert.Equal(cube ? TetMeshFidelity.TopologyResult.Same : TetMeshFidelity.TopologyResult.Different, f.SolidTopology);
        }

        // two slabs that cross in the middle of a cube cover 7.8 % of it, and all of its three middle planes (review of PR 4387)
        [Fact]
        public void ALostBody_IsMissed_WhereOthersRunThroughItsMiddle()
        {
            Cells cube = Shape(At(0, 10), At(0, 10), At(0, 10)), one = Shape(At(4.8, 5.2), At(-5, 15), At(-5, 15)), two = Shape(At(-5, 15), At(4.8, 5.2), At(-5, 15)); DMesh3 input = MeshOf(cube, one, two);
            Assert.NotEqual(TetMeshFidelity.TopologyResult.Different, Compared(CellTets(cube, one, two), input).SolidTopology);
            TetMeshFidelity f = Compared(CellTets(one, two), input); Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("lost 1 body of the input", f.ShapeNote);
        }

        // the limit is a half, at every size
        [Theory, InlineData(3.5, true, 0), InlineData(6.5, false, 0), InlineData(3.5, true, -400), InlineData(6.5, false, -400), InlineData(3.5, true, 300), InlineData(6.5, false, 300)]
        public void ABodyOfWhichLessThanHalfIsThere_IsLost(double there, bool lost, int exponent)
        {
            double s = Math.Pow(2, exponent); DMesh3 input = MeshOf(Shape(At(0, 10), At(0, 5), At(0, 5)), Shape(At(0, 5), At(20, 25), At(0, 5))); TetMesh3 tets = SideBySide(Shape(At(0, there), At(0, 5), At(0, 5)), Shape(At(0, 5), At(20, 25), At(0, 5)));
            foreach (int v in input.VertexIndices()) input.SetVertex(v, s * input.GetVertex(v)); for (int i = 0; i < tets.Vertices.Count; ++i) tets.Vertices[i] *= s;
            TetMeshFidelity f = Compared(tets, input); Assert.Equal(lost ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.Same, f.SolidTopology); Assert.Equal(lost ? "lost 1 part of the input" : null, f.ShapeNote);
        }

        // places on the rim of a sheet have ways as long as the sheet: one of them must not outvote those on its faces (second review of PR 4387). Sheets of 0.5 % of the diagonal on a cube, of many sizes
        [Fact]
        public void ALostSheet_ThickerThanTheMargin_IsMissed()
        {
            var r = new Random(5);
            for (int k = 0; k < 40; ++k) {
                Cells cube = Shape(At(0, 10), At(0, 10), At(0, 10)), sheet = Shape(At(0, 2 + 8 * r.NextDouble()), At(0, 2 + 8 * r.NextDouble()), At(10, 10.087)); DMesh3 input = MeshOf(cube, sheet);
                Assert.NotEqual(TetMeshFidelity.TopologyResult.Different, Compared(CellTets(cube, sheet), input).SolidTopology);
                TetMeshFidelity f = Compared(CellTets(cube), input); Assert.True(f.SolidTopology == TetMeshFidelity.TopologyResult.Different, "sheet " + k); Assert.Equal("lost 1 body of the input", f.ShapeNote);
            }
        }

        [Fact]
        public void ACancelledSearchForLostBodies_SaysSo()
        {
            DMesh3 input = MeshOf(Shape(At(0, 10), At(0, 5), At(0, 5)), Shape(At(0, 5), At(20, 25), At(0, 5)));
            Assert.False(TetMeshFidelity.missing_shell(input, input, input, 30, true, () => true, out string missing)); Assert.Null(missing);
            Assert.True(TetMeshFidelity.missing_shell(input, input, input, 30, true, () => false, out missing)); Assert.Null(missing);
        }

        // a sheet of 0.05 % of the diagonal, moved by 0.1 % as a tolerance allows, lies nowhere in itself, and is there all the same
        [Theory, InlineData(0.04, false), InlineData(0.2, true)]
        public void AThinSheet_ThatMovedWithinTheTolerance_IsThere(double by, bool differs)
        {
            Cells box = Shape(At(0, 20), At(0, 20), At(0, 20)), sheet = Shape(At(0, 20), At(0, 20), At(25, 25.02)), moved = Shape(At(0, 20), At(0, 20), At(25 + by, 25.02 + by));
            Assert.Equal(differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.Same, Compared(SideBySide(box, moved), MeshOf(box, sheet)).SolidTopology);
        }

        // two cubes that lie on each other, overlap or are apart by less than twice 0.01 % of the diagonal (0.0049): one part or two
        [Theory, InlineData(0, false), InlineData(-1e-12, false), InlineData(1e-12, false), InlineData(-1e-3, false), InlineData(1e-3, false), InlineData(2.7e-3, false), InlineData(0.1, true), InlineData(-0.1, true)]
        public void BodiesThatLieOnEachOther_AreOnePartOrTwo(double gap, bool differs)
        {
            Cells one = Shape(At(0, 10), At(0, 10), At(0, 10)), other = Shape(At(10 + gap, 20), At(0, 10), At(0, 10)), both = Shape(At(0, 20), At(0, 10), At(0, 10)); DMesh3 input = MeshOf(one, other);
            TetMeshFidelity joined = Compared(CellTets(both), input), apart = Compared(SideBySide(one, Shape(At(10, 20), At(0, 10), At(0, 10))), input);
            Assert.Equal(differs && gap > 0, joined.SolidTopology == TetMeshFidelity.TopologyResult.Different); Assert.Equal(differs && gap < 0, apart.SolidTopology == TetMeshFidelity.TopologyResult.Different);
        }

        // right results that only one rule for contacts keeps from being marked (found by the review of PR 4135 among random shapes)
        [Fact]
        public void WhereBodiesTouch_TheExactShape_IsNotDifferent()
        {
            void right(TetMesh3 tets, DMesh3 input, bool filled = false) { TetMeshFidelity f = Compared(tets, input, filled); Assert.True(f.SolidTopology != TetMeshFidelity.TopologyResult.Different, f.ShapeNote); }
            // four bodies kept apart
            Cells[] a = { Shape(At(1, 3), At(4, 9), At(4, 7)), Shape(At(4, 10), At(7, 10), At(0, 4)), Shape(At(1, 4), At(9, 10), At(2, 7)), Shape(At(3, 4, 8, 9), At(2, 7), At(3, 8, 9, 10)) }; right(SideBySide(a), MeshOf(a));
            // a hollow space that contacts open, between bodies that are inside out
            Cells[] b = { Shape(At(13, 33), At(7, 20, 36, 40), At(23, 27, 30, 40), true), Shape(At(15, 22, 27, 38), At(8, 16, 24, 28), At(1, 10, 15, 28), true), Shape(At(19, 34), At(2, 19), At(11, 18)), Shape(At(5, 8), At(5, 12, 14, 18, 21, 31), At(3, 17, 31, 38)) };
            right(CellTets(b), MeshOf(b));
            // three frames with slits: 3 to 5 holes
            Cells[] c = { Shape(At(3, 5), At(0, 1, 2, 3, 4, 5), At(1, 2, 6, 9)), Shape(At(2, 3, 5, 8), At(4, 9), At(3, 4, 5, 10)), Shape(At(1, 3, 5, 8, 9, 10), At(4, 7, 8, 9), At(5, 9)) }; right(CellTets(c), MeshOf(c));
        }

        // a body fills the hollow space of another one, and a third one touches them: tets with the hollow space open are not the same
        [Fact]
        public void ALostInsert_IsNotTheSame_WhereAnotherBodyTouches()
        {
            Cells block = Shape(At(0, 20), At(0, 20), At(0, 20)), hollow = Shape(At(0, 5, 15, 20), At(0, 5, 15, 20), At(0, 5, 15, 20)), insert = Shape(At(4, 16), At(4, 16), At(4, 16)); Cells beside(double x) => Shape(At(x, 30), At(20, 30), At(0, 10)); DMesh3 input = MeshOf(hollow, insert, beside(20));
            TetMeshFidelity whole = Compared(CellTets(block, beside(21)), input), lost = Compared(SideBySide(hollow, beside(21)), input); Assert.Equal(0, whole.InputShape.Value.Hollows); Assert.Equal(TetMeshFidelity.TopologyResult.Same, whole.SolidTopology);
            Assert.Equal(1, lost.ResultShape.Value.Hollows); Assert.NotEqual(TetMeshFidelity.TopologyResult.Same, lost.SolidTopology); Assert.NotNull(lost.ShapeNote);
            lost = Compared(CellTets(hollow), MeshOf(hollow, insert)); Assert.Equal(TetMeshFidelity.TopologyResult.Different, lost.SolidTopology);        // (nothing touches: certain)
        }

        // a plate just thicker than 0.01 % of the diagonal (60) lies 0.0003 deep in a block, in the tets it is a part of its own. If the surface moves inward it is one, but a thin one
        [Fact]
        public void AThinPlateOnABlock_KeptApart_IsNotDifferent()
        {
            Cells block = Shape(At(0, 40), At(0, 40), At(0, 20)), given = Shape(At(10, 30), At(10, 30), At(19.9997, 20.0066)), made = Shape(At(10, 30), At(10, 30), At(20.001, 20.0083));
            TetMeshFidelity f = Compared(SideBySide(block, made), MeshOf(block, given)); AssertShape(f.InputShape, 1, 0, 0); AssertShape(f.ResultShape, 2, 0, 0); Assert.True(f.SolidTopology == TetMeshFidelity.TopologyResult.NotComparable, f.ShapeNote);
        }

        // two bodies nearly touch: one part or two. A third one that is lost is not explained by that, nor if it is a plate just thicker than 0.01 % of the diagonal (0.0038)
        [Theory, InlineData(5), InlineData(0.006)]
        public void ALostBody_BesideTwoThatNearlyTouch_IsDifferent(double thick)
        {
            Cells one = Shape(At(0, 10), At(0, 10), At(0, 10)), other = Shape(At(10.001, 20), At(0, 10), At(0, 10)), third = Shape(At(0, 20), At(0, 20), At(25, 25 + thick)), both = Shape(At(0, 20), At(0, 10), At(0, 10));
            TetMeshFidelity f = Compared(CellTets(both), MeshOf(one, other, third)); AssertShape(f.InputShape, 3, 0, 0); Assert.Equal(TetMeshFidelity.TopologyResult.Different, f.SolidTopology); Assert.Equal("1 parts instead of 3", f.ShapeNote);
        }

        // a body in a hollow space lies on its wall, or nearly (twice 0.01 % of the diagonal: 0.0139): one part or two. The wall is far from the outside
        [Theory, InlineData(1e-9, false), InlineData(3e-3, false), InlineData(0.01, false), InlineData(0.05, true)]
        public void ABodyOnTheWallOfAHollow_Joined_IsNotDifferent(double gap, bool differs)
        {
            Cells hollow = Shape(At(0, 10, 30, 40), At(0, 10, 30, 40), At(0, 10, 30, 40)); Cells insert(double from) => Shape(At(15, 25), At(15, 25), At(from, 20));
            TetMeshFidelity f = Compared(CellTets(hollow, insert(10)), MeshOf(hollow, insert(10 + gap))); AssertShape(f.InputShape, 2, 0, 1); AssertShape(f.ResultShape, 1, 0, 1);
            Assert.True(f.SolidTopology == (differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.NotComparable), f.ShapeNote);
        }

        // an octahedron just larger than 1 % of the diagonal is lost: its box shrinks by 0.035 % of it, not by 0.02 %, if the surface moves by 0.01 %
        [Theory, InlineData(0.01033, false), InlineData(0.0105, true)]
        public void ALostOctahedron_NearlyTooSmallToCount_IsNotDifferent(double share, bool differs)
        {
            Cells low = Shape(At(0, 40), At(0, 40), At(0, 10)), high = Shape(At(0, 40), At(0, 40), At(30, 40)); double r = 20 * share; var small = new DMesh3();
            for (int k = 0; k < 6; ++k) { var p = new Vector3d(20, 20, 20); p[k / 2] += k % 2 == 0 ? r : -r; small.AppendVertex(p); }
            foreach (int x in new[] { 0, 1 }) foreach (int y in new[] { 2, 3 }) foreach (int z in new[] { 4, 5 }) small.AppendTriangle(x, (x + y + z) % 2 == 0 ? y : z, (x + y + z) % 2 == 0 ? z : y);
            Assert.True(small.IsClosed() && BooleanOracle.Volume(small) > 0);
            TetMeshFidelity f = Compared(CellTets(low, high), Together(MeshOf(low, high), small)); AssertShape(f.InputShape, 3, 0, 0);
            Assert.True(f.SolidTopology == (differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.NotComparable), f.ShapeNote);
        }

        // a plate thinner than 0.03 % of the diagonal (0.0113) is lost: it is too thin to count if the surface moves by 0.01 %. A thicker one is not
        [Theory, InlineData(0.006, false), InlineData(0.0095, false), InlineData(0.02, true)]
        public void ALostPlate_NearlyTooThinToCount_IsNotDifferent(double thick, bool differs)
        {
            Cells one = Shape(At(0, 20), At(0, 20), At(0, 10)), plate = Shape(At(0, 20), At(0, 20), At(25, 25 + thick)); TetMeshFidelity f = Compared(CellTets(one), MeshOf(one, plate)); AssertShape(f.InputShape, 2, 0, 0);
            Assert.True(f.SolidTopology == (differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.NotComparable), f.ShapeNote);
        }

        // a lid lies on a pit, or 0.0016 % of the diagonal (64) above it: a hollow space or an open pit. The second pit is just thinner than 0.2 %, in the tets just thicker
        [Theory, InlineData(0, 10, false, false), InlineData(1e-3, 10, true, false), InlineData(1e-3, 0.125, true, false), InlineData(0.1, 10, true, true)]
        public void APitUnderALid_IsAHollowSpaceOrNone(double gap, double deep, bool closed, bool differs)
        {
            TetMesh3 under(double depth, params Cells[] more) => CellTets(more.Append(Shape(At(0, 10, 30, 40), At(0, 10, 30, 40), At(0, depth))).Append(Shape(At(0, 40), At(0, 40), At(-10, 0))).ToArray());
            Cells lid(double z) => Shape(At(0, 40), At(0, 40), At(z, 20)); double made = deep < 1 ? deep + 0.01 : deep;
            TetMeshFidelity f = Compared(under(made, lid(closed ? made : made + 1)), Together(under(deep).ToSurfaceMesh(), lid(deep + gap).Mesh()));
            AssertShape(f.InputShape, gap > 0 ? 2 : 1, 0, gap > 0 ? 0 : 1); AssertShape(f.ResultShape, closed ? 1 : 2, 0, closed ? 1 : 0);
            Assert.True(f.SolidTopology == (differs ? TetMeshFidelity.TopologyResult.Different : TetMeshFidelity.TopologyResult.NotComparable), f.ShapeNote);
        }

        // a hollow space that is a ring: filled where that is meant, its hole goes with it
        [Fact]
        public void AFilledRingShapedHollow_IsTheSame_IfItIsMeantToBeFilled()
        {
            Cells block = Shape(At(0, 20), At(0, 20), At(0, 20)); DMesh3 input = MeshOf(block, Shape(At(5, 8, 12, 15), At(5, 8, 12, 15), At(8, 12), true)); TetMeshFidelity f = Compared(CellTets(block), input, true);
            Assert.Equal(TetMeshFidelity.TopologyResult.Same, f.SolidTopology); AssertShape(f.InputShape, 1, 1, 1); Assert.Equal(TetMeshFidelity.TopologyResult.Different, Compared(CellTets(block), input).SolidTopology);
        }

        // a plate just thinner than 0.01 % of the diagonal (60), or a hollow space just thinner than 0.2 %, that is just thicker in the tets: a rounding of the limit, no other shape
        [Theory, InlineData(0.0055, 0.0065, false), InlineData(0.115, 0.125, true)]
        public void AThinBody_AcrossItsLimit_IsTheSame(double given, double made, bool hollow)
        {
            Cells block = Shape(At(0, 40), At(0, 40), At(0, 20)); Cells plate(double thick) => Shape(At(10, 30), At(10, 30), hollow ? At(10, 10 + thick) : At(23, 23 + thick), hollow); Cells around(double thick) => Shape(At(0, 10, 30, 40), At(0, 10, 30, 40), At(0, 10, 10 + thick, 20));
            TetMeshFidelity f = Compared(hollow ? CellTets(around(made)) : SideBySide(block, plate(made)), MeshOf(block, plate(given))); Assert.True(f.SolidTopology == TetMeshFidelity.TopologyResult.Same, f.ShapeNote);
            AssertShape(f.InputShape, 1, 0, 0); AssertShape(f.ResultShape, hollow ? 1 : 2, 0, hollow ? 1 : 0);
        }

        // a slit closes if the surface moves by 0.001 %, and two rings that are open by 0.015 % close if it moves by 0.01 %: 2, 0 and 2 holes. The tets have the slit filled and the rings open: right
        [Fact]
        public void SlitsAndRings_ThatCloseAtDifferentSteps_AreNotDifferent()
        {
            DMesh3 ring(double x) => Less(Less(Box(x, 0, 0, x + 20, 20, 5), Box(x + 5, 5, -1, x + 15, 15, 6)), Box(x + 14, 9, -1, x + 21, 9.012, 6)); double size = new AxisAlignedBox3d(0, 0, 0, 100, 40, 10).DiagonalLength; Assert.InRange(0.012 / size, 1e-4, 1.2e-4);
            DMesh3 input = Together(Plate(8), Box(10.0005, 10.0005, 0, 17.9995, 17.9995, 10), Box(12, 12, 1, 25, 16, 9), ring(50), ring(80)); Assert.Equal(size, input.GetBounds().DiagonalLength, 9);
            var tets = new MeshTetrahedralization(Together(Box(0, 0, 0, 40, 40, 10), ring(50), ring(80))) { KeepInputSurface = true }; Assert.True(tets.Compute(), tets.Error); TetMeshFidelity f = Compared(tets.Result, input);
            AssertShape(f.ResultShape, 3, 0, 0); Assert.Equal(3, f.InputShape.Value.Parts); Assert.True(f.SolidTopology == TetMeshFidelity.TopologyResult.NotComparable, f.ShapeNote + " " + f.InputShape); Assert.Contains("through holes if its surface moves", f.ShapeNote);
        }

        // some triangles turned over: the body is still one
        [Fact]
        public void TurnedTriangles_AreReadLikeTheOthers()
        {
            DMesh3 plate = Plate(8); int turned = 0; foreach (int t in plate.TriangleIndices().ToArray()) if (t % 9 == 0) { plate.ReverseTriOrientation(t); ++turned; } Assert.InRange(turned, 2, 6);
            TetMeshFidelity f = Compared(Tets(Together(Plate(8), Bar)).Result, Together(plate, Bar)); Assert.True(f.SolidTopology == TetMeshFidelity.TopologyResult.Same, f.ShapeNote); AssertShape(f.InputShape, 1, 1, 0);
        }

        // eight boxes in a row, 0.001 apart, a ninth far away, one hollow shell: 7 places where parts touch, in any order of the loops
        [Fact]
        public void PartsThatTouch_AreCounted_InAnyOrderOfTheLoops()
        {
            DMesh3 box(double x, double y, double size) => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(x, y, 0, x + size, y + size, size)) }.Generate().MakeDMesh();
            var m = new DMesh3(); for (int i = 0; i < 8; ++i) MeshEditor.Append(m, box((i * 3 % 8) * 1.001, 0, 1)); MeshEditor.Append(m, box(0, 5, 1));
            DMesh3 hollow = box(0.4, 5.4, 0.2); MeshTransforms.Translate(hollow, 0, 0, 0.4); hollow.ReverseOrientation(); MeshEditor.Append(m, hollow);
            // (four in a square touch at four or more places, but are joined by three)
            var square = new DMesh3(); for (int i = 0; i < 4; ++i) MeshEditor.Append(square, box((i & 1) * 1.001, (i >> 1) * 1.001, 1)); Assert.Equal(3, TetMeshFidelity.touching_parts(square, 0.0011));
            Assert.Equal(7, TetMeshFidelity.touching_parts(m, 0.0011)); Assert.Equal(0, TetMeshFidelity.touching_parts(m, 0.0009)); bool before = gParallel.SerialOnThisThread;
            try {
                gParallel.SerialOnThisThread = true;
                foreach (int order in new[] { 0, -1, 7 }) { gParallel.SerialOrderOnThisThread = order; Assert.Equal(7, TetMeshFidelity.touching_parts(m, 0.0011)); }
            }
            finally { gParallel.SerialOnThisThread = before; gParallel.SerialOrderOnThisThread = 0; }
        }
    }
}
