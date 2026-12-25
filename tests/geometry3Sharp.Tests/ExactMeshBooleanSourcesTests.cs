using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Claim = geometry3Sharp.Tests.SourceMapJudge.Claim;

namespace geometry3Sharp.Tests
{
    public class ExactMeshBooleanSourcesTests
    {
        const ExactMeshBoolean.Operations Union = ExactMeshBoolean.Operations.Union;
        const ExactMeshBoolean.Operations Difference = ExactMeshBoolean.Operations.Difference;
        const ExactMeshBoolean.Operations Intersection = ExactMeshBoolean.Operations.Intersection;

        static DMesh3 Sphere(Vector3d center, double radius, int n = 7)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        // a box with a grid of cells on each side: its flat sides are merged by the simplification
        static DMesh3 GridBox(Vector3d center, Vector3d extent, int cells = 4)
        {
            DMesh3 box = new GridBox3Generator { Box = new Box3d(center, extent), EdgeVertices = cells + 1 }.Generate().MakeDMesh();
            new MergeCoincidentEdges(box).Apply();
            return new DMesh3(box, true);
        }

        static DMesh3 Box(Vector3d min, Vector3d max)
        {
            return new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static DMesh3[] Spheres() => new[] { Sphere(Vector3d.Zero, 1), Sphere(new Vector3d(0.7, 0.31, 0.17), 0.9) };
        static DMesh3[] GridBoxes() => new[] { GridBox(Vector3d.Zero, Vector3d.One), GridBox(new Vector3d(1.1, 0.3, 0), Vector3d.One) };
        // two blocks that touch along an edge, joined below and above by a slab: the surface is connected around both ends
        // of the contact edge, so the union splits that edge at a new vertex. The slabs have grids, so their sides are merged
        static DMesh3[] EdgeContact() => new[] {
            Box(new Vector3d(-2, -2, -1), new Vector3d(0, 0, 1)), Box(new Vector3d(0, 0, -1), new Vector3d(2, 2, 1)),
            GridBox(new Vector3d(0, 0, -1.25), new Vector3d(2, 2, 0.5), 4), GridBox(new Vector3d(0, 0, 1.25), new Vector3d(2, 2, 0.5), 2) };

        // a sphere and the same sphere turned by 5e-3 degrees and moved by 1e-4: SafeRounding replaces triangles, and
        // some of them span several input triangles
        static DMesh3[] NearlyCoincidentSpheres() => SphereTwice(17,
            new Quaterniond(1.1237250818394548E-05, -3.718230819269272E-05, -1.987609176792082E-05, 0.9999999990480706), 1e-4);

        // the same with a move of 1e-8 and finer spheres: some rounded triangles lie on no single input triangle
        static DMesh3[] SpheresThatCarry() => SphereTwice(25,
            new Quaterniond(-2.0713268460032018E-09, 2.612892769167101E-09, 2.8144244901098337E-09, 1), 1e-8);

        static DMesh3[] SphereTwice(int n, Quaterniond turn, double move)
        {
            DMesh3 a = Sphere(Vector3d.Zero, 1, n);
            var b = new DMesh3(a, true);
            MeshTransforms.Rotate(b, Vector3d.Zero, turn);
            MeshTransforms.Translate(b, new Vector3d(move, 0, 0));
            return new[] { a, b };
        }

        // the same with a vertex inside every triangle of the blocks: the parts of a split edge cover different triangles
        // of a side, and some of those only touch them
        static DMesh3[] PokedEdgeContact()
        {
            DMesh3[] meshes = EdgeContact();
            foreach (DMesh3 m in meshes.Take(2))
                foreach (int t in m.TriangleIndices().ToList())
                    Assert.Equal(MeshResult.Ok, m.PokeTriangle(t, out _));
            return meshes;
        }

        static ExactMeshBoolean Run(DMesh3[] inputs, ExactMeshBoolean.Operations op, bool sources, Action<ExactMeshBoolean> configure = null)
        {
            var x = new ExactMeshBoolean(inputs, op) { TrackSources = sources };
            configure?.Invoke(x);
            x.Compute();
            return x;
        }

        static void AssertSameMesh(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.VertexCount, b.VertexCount);
            Assert.Equal(a.TriangleCount, b.TriangleCount);
            Assert.Equal(a.VertexIndices(), b.VertexIndices());
            Assert.Equal(a.TriangleIndices(), b.TriangleIndices());
            foreach (int v in a.VertexIndices()) {
                Vector3d p = a.GetVertex(v), q = b.GetVertex(v);
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.x), BitConverter.DoubleToInt64Bits(q.x));
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.y), BitConverter.DoubleToInt64Bits(q.y));
                Assert.Equal(BitConverter.DoubleToInt64Bits(p.z), BitConverter.DoubleToInt64Bits(q.z));
            }
            foreach (int t in a.TriangleIndices()) {
                Assert.Equal(a.GetTriangle(t), b.GetTriangle(t));
                if (a.HasTriangleGroups)
                    Assert.Equal(a.GetTriangleGroup(t), b.GetTriangleGroup(t));
            }
        }

        static string Text(SourceMap map)
        {
            return string.Join(";", Enumerable.Range(0, map.MaxTriangleID).Select(t => map.Kind(t) + ":" +
                string.Join(",", Enumerable.Range(0, map.SourceCount(t)).Select(i => map.Source(t, i)).Select(s => $"{s.MeshIndex}/{s.SourceTriangle}/{s.Reversed}"))));
        }

        // the run with the map: the same result as without, and the map holds what it says
        static ExactMeshBoolean Check(DMesh3[] inputs, ExactMeshBoolean.Operations op, Action<ExactMeshBoolean> configure = null,
            bool slivers = false)
        {
            ExactMeshBoolean without = Run(inputs, op, false, configure), with = Run(inputs, op, true, configure);
            Assert.Null(without.Sources);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, with.Status);
            AssertSameMesh(without.Result, with.Result);
            Assert.True(with.Result.TriangleCount > 0);
            Assert.NotNull(with.Sources);
            Assert.Empty(SourceMapJudge.Faults(with.Result, SourceMapJudge.Claims(with.Sources), inputs, with.Sources.Tolerance, slivers));
            // the stated tolerance is no more than the rounding's bound and the rounding of the coordinates
            double size = inputs.Max(m => m.GetBounds().Min.MaxAbs + m.GetBounds().Max.MaxAbs);
            Assert.InRange(with.Sources.Tolerance, 0, (with.Rounding?.MaxLength ?? 0) + size * Math.Pow(2, -47));
            return with;
        }

        static int Merged(SourceMap map) => Enumerable.Range(0, map.MaxTriangleID).Count(t => map.SourceCount(t) > 1);
        static int Count(SourceMap map, SourceKind kind, DMesh3 mesh) => mesh.TriangleIndices().Count(t => map.Kind(t) == kind);

        [Theory]
        [InlineData(Union)]
        [InlineData(Difference)]
        [InlineData(Intersection)]
        public void Spheres_EveryTriangleIsOnOneSource(ExactMeshBoolean.Operations op)
        {
            ExactMeshBoolean x = Check(Spheres(), op);
            // the corners are exact points rounded to doubles, so the map never states a tolerance of 0
            Assert.True(x.Sources.Tolerance >= Math.Pow(2, -52));
            Assert.Equal(x.Result.TriangleCount, Count(x.Sources, SourceKind.On, x.Result));
            Assert.Equal(0, Merged(x.Sources));
            foreach (int t in x.Result.TriangleIndices()) {
                Assert.Equal(1, x.Sources.SourceCount(t));
                if (op == Difference)
                    Assert.Equal(x.Sources.Primary(t).MeshIndex == 1, x.Sources.Primary(t).Reversed);
            }
        }

        [Theory]
        [InlineData(Union)]
        [InlineData(Difference)]
        [InlineData(Intersection)]
        public void FlatSides_MergedTrianglesListEverySource(ExactMeshBoolean.Operations op)
        {
            DMesh3[] inputs = GridBoxes();
            ExactMeshBoolean x = Check(inputs, op);
            Assert.Equal(x.Result.TriangleCount, Count(x.Sources, SourceKind.On, x.Result));
            Assert.True(Merged(x.Sources) > 0);
        }

        // one box with a grid of 4 x 4 cells a side, alone: the union merges each side into two triangles, and together
        // they list all 32 triangles of the side
        [Fact]
        public void OneGridBox_EachSideListsItsTriangles()
        {
            DMesh3 box = GridBox(Vector3d.Zero, Vector3d.One);
            ExactMeshBoolean x = Check(new[] { box, Box(new Vector3d(5, 5, 5), new Vector3d(6, 6, 6)) }, Union);
            var sides = new Dictionary<Vector3d, HashSet<int>>();
            foreach (int t in x.Result.TriangleIndices()) {
                if (x.Sources.Primary(t).MeshIndex != 0)
                    continue;
                Vector3d n = x.Result.GetTriNormal(t);
                var key = new Vector3d(Math.Round(n.x), Math.Round(n.y), Math.Round(n.z));
                if (!sides.ContainsKey(key))
                    sides[key] = new HashSet<int>();
                for (int i = 0; i < x.Sources.SourceCount(t); ++i)
                    sides[key].Add(x.Sources.Source(t, i).SourceTriangle);
            }
            Assert.Equal(6, sides.Count);
            Assert.All(sides.Values, s => Assert.Equal(32, s.Count));
            Assert.Equal(box.TriangleCount, sides.Values.SelectMany(s => s).Distinct().Count());
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void SplitContactEdge_EachPartListsOnlyItsSources(bool poked)
        {
            ExactMeshBoolean x = Check(poked ? PokedEdgeContact() : EdgeContact(), Union);
            Assert.True(x.SplitNonManifoldEdges > 0);
            Assert.True(Merged(x.Sources) > 0);
        }

        // one face of a tetrahedron lies in the side x = 0 of a box, and the triangle there is split at the shared edge: its
        // two parts list the same input triangles, as the doc of SourceMap says of split triangles
        [Fact]
        public void SplitTriangle_ItsPartsListTheSameSources()
        {
            var tet = new DMesh3();
            foreach (Vector3d v in new[] { new Vector3d(0, 0, 1), new Vector3d(0, -1.75, 0.5), new Vector3d(0, -1.75, -0.5), new Vector3d(-1, -1, 0) })
                tet.AppendVertex(v);
            foreach (Index3i f in new[] { new Index3i(0, 1, 2), new Index3i(0, 3, 1), new Index3i(1, 3, 2), new Index3i(2, 3, 0) })
                tet.AppendTriangle(f);
            if (Invariance.Volume(tet) < 0)
                tet.ReverseOrientation();
            DMesh3[] inputs = { tet, Box(new Vector3d(-2, -2, -1), new Vector3d(0, 0, 1)), Box(new Vector3d(0, 0, -1), new Vector3d(2, 2, 1)),
                Box(new Vector3d(-2, -2, -1.5), new Vector3d(2, 2, -1)), Box(new Vector3d(-2, -2, 1), new Vector3d(2, 2, 1.5)) };
            ExactMeshBoolean x = Check(inputs, Union);
            Assert.True(x.SplitNonManifoldEdges > 0);
            // the two parts are the only triangles that list the face of the tetrahedron and the whole side of the box
            List<int> parts = x.Result.TriangleIndices().Where(t => string.Join(",", Enumerable.Range(0, x.Sources.SourceCount(t))
                .Select(i => x.Sources.Source(t, i).MeshIndex + "/" + x.Sources.Source(t, i).SourceTriangle)) == "0/0,1/6,1/7").ToList();
            Assert.Equal(2, parts.Count);
            Index3i a = x.Result.GetTriangle(parts[0]), b = x.Result.GetTriangle(parts[1]);
            Assert.Equal(2, new[] { a.a, a.b, a.c }.Intersect(new[] { b.a, b.b, b.c }).Count());
        }

        [Fact]
        public void RoundingThatFails_LeavesNoMap()
        {
            ExactMeshBoolean x = Run(SpheresThatCarry(), Union, true, b => { b.StrictRounding = true; b.RoundingMaxDisplacement = 1e-300; });
            Assert.Equal(ExactMeshBoolean.BooleanStatus.RoundingNotClean, x.Status);
            Assert.Null(x.Sources);
        }

        // cancelled after the map was built (in the assembly), and after the rounding repair
        [Theory]
        [InlineData("assembly")]
        [InlineData("rounding")]
        public void CancelledRun_HasNoMap(string phase)
        {
            using (var cts = new CancellationTokenSource()) {
                ExactMeshBoolean x = Run(SpheresThatCarry(), Union, true, b => {
                    b.Cancellation = cts.Token;
                    b.PhaseNamesForTests = new CancelAtLap(phase, cts);
                });
                Assert.Equal(ExactMeshBoolean.BooleanStatus.Cancelled, x.Status);
                Assert.Null(x.Result);
                Assert.Null(x.Sources);
            }
        }

        // a nearly coincident copy whose repair moves one corner of a triangle far from its source
        [Fact]
        public void RoundingEdits_AreJudgedByAllThreeCorners()
        {
            DMesh3[] inputs = SphereTwice(16, new Quaterniond(6.727334700969294E-14, -9.260804913619466E-14, -5.131876395399049E-13, 1), 1.2050401868853499E-12);
            MeshTransforms.Translate(inputs[1], new Vector3d(0, 0.3 * 1.2050401868853499E-12, 0));
            Check(inputs, Union);
        }

        [Theory]
        [InlineData("groups")]
        [InlineData("provenance")]
        [InlineData("no simplification")]
        [InlineData("plain rounding")]
        [InlineData("three inputs")]
        [InlineData("flipped input")]
        public void OtherSettings_SameResultAndTrueClaims(string setting)
        {
            DMesh3[] inputs = GridBoxes();
            Action<ExactMeshBoolean> configure = null;
            int flipped = -1;
            switch (setting) {
                case "groups":
                    for (int i = 0; i < inputs.Length; ++i) {
                        inputs[i].EnableTriangleGroups(0);
                        foreach (int t in inputs[i].TriangleIndices())
                            inputs[i].SetTriangleGroup(t, 10 * i + (inputs[i].GetTriCentroid(t).y > 0.1 ? 2 : 1));
                    }
                    configure = x => x.PreserveTriangleGroups = true;
                    break;
                case "provenance": configure = x => x.TrackFaceProvenance = true; break;
                case "no simplification": configure = x => x.SimplifyFlatRegions = false; break;
                case "plain rounding": configure = x => x.SafeRounding = false; break;
                case "three inputs": inputs = new[] { inputs[0], inputs[1], GridBox(new Vector3d(0.4, 1.2, 0), Vector3d.One, 3) }; break;
                case "flipped input":
                    flipped = inputs[1].TriangleIndices().First(t => inputs[1].GetTriNormal(t).x > 0.9);
                    Assert.Equal(MeshResult.Ok, inputs[1].ReverseTriOrientation(flipped));
                    configure = x => x.Orientation = ExactMeshBoolean.OrientationModes.AreaMajority;
                    break;
            }
            ExactMeshBoolean run = Check(inputs, Union, configure);
            Assert.Equal(run.Result.TriangleCount, Count(run.Sources, SourceKind.On, run.Result));
            if (setting == "provenance") {
                Assert.Equal(0, Merged(run.Sources));
                foreach (int t in run.Result.TriangleIndices())
                    Assert.Equal(run.ResultProvenance[t], run.Sources.Primary(t));
            }
            if (setting == "flipped input") {
                // the one triangle that was turned in the input, and no other, is named as turned
                var turned = run.Result.TriangleIndices().SelectMany(t => Enumerable.Range(0, run.Sources.SourceCount(t)).Select(i => run.Sources.Source(t, i)))
                    .Where(p => p.Reversed).Distinct().ToList();
                Assert.Equal(new[] { new TriangleProvenance { MeshIndex = 1, SourceTriangle = flipped, Reversed = true } }, turned);
            }
        }

        // rounding edits replace triangles. A source taken over from the triangle it replaced can be a neighbour of the one
        // it lies on: TrackFaceProvenance names such a neighbour here, and the judge rejects it. The map says On only
        // where the listed triangle holds the result triangle
        [Fact]
        public void RoundingReplacedTriangles_NamedSourcesHoldThem()
        {
            DMesh3[] inputs = NearlyCoincidentSpheres();
            ExactMeshBoolean x = Check(inputs, Union);
            Assert.True(x.Counts["rounding_edits"] > 0);
            Assert.Equal(x.Result.TriangleCount, Count(x.Sources, SourceKind.On, x.Result));

            ExactMeshBoolean faces = Run(inputs, Union, false, b => b.TrackFaceProvenance = true);
            AssertSameMesh(x.Result, faces.Result);
            var claims = new Claim[faces.Result.MaxTriangleID];
            foreach (int t in faces.Result.TriangleIndices())
                claims[t] = new Claim { Kind = SourceKind.On, Sources = new List<TriangleProvenance> { faces.ResultProvenance[t] } };
            Assert.NotEmpty(SourceMapJudge.Faults(faces.Result, claims, inputs, x.Sources.Tolerance));
        }

        [Fact]
        public void RoundingReplacedTriangles_CarriedWhereNoSourceHoldsThem()
        {
            DMesh3[] inputs = SpheresThatCarry();
            ExactMeshBoolean x = Check(inputs, Union);
            int carried = Count(x.Sources, SourceKind.Carried, x.Result);
            Assert.InRange(carried, 1, 100);
            Assert.Equal(x.Result.TriangleCount - carried, Count(x.Sources, SourceKind.On, x.Result));
            // the judge rejects the Carried ones called On
            Claim[] claims = SourceMapJudge.Claims(x.Sources);
            foreach (int t in x.Result.TriangleIndices())
                if (claims[t].Kind == SourceKind.Carried) {
                    Assert.Equal(1, claims[t].Sources.Count);
                    claims[t].Kind = SourceKind.On;
                }
            Assert.NotEmpty(SourceMapJudge.Faults(x.Result, claims, inputs, x.Sources.Tolerance));
        }

        [Theory]
        [InlineData("swapped")]
        [InlineData("neighbour")]
        [InlineData("other input")]
        [InlineData("dropped from a list")]
        [InlineData("added to a list")]
        [InlineData("another input added")]
        [InlineData("unknown with a source")]
        public void Judge_FindsPlantedFaults(string fault)
        {
            DMesh3[] inputs = GridBoxes();
            ExactMeshBoolean x = Check(inputs, Union);
            Claim[] claims = SourceMapJudge.Claims(x.Sources);
            var tids = x.Result.TriangleIndices().ToList();
            int one = tids.First(t => claims[t].Sources.Count == 1 && claims[t].Sources[0].MeshIndex == 0);
            int many = tids.Where(t => claims[t].Sources.Count > 2).OrderByDescending(t => x.Result.GetTriArea(t)).First();
            TriangleProvenance s = claims[one].Sources[0];
            switch (fault) {
                case "swapped":
                    int far = tids.First(t => claims[t].Sources.Count == 1 && x.Result.GetTriCentroid(t).Distance(x.Result.GetTriCentroid(one)) > 1);
                    var keep = claims[one].Sources;
                    claims[one].Sources = claims[far].Sources;
                    claims[far].Sources = keep;
                    break;
                case "neighbour":
                    Index3i nbr = inputs[s.MeshIndex].GetTriNeighbourTris(s.SourceTriangle);
                    claims[one].Sources[0] = new TriangleProvenance { MeshIndex = s.MeshIndex, SourceTriangle = nbr.a };
                    break;
                case "other input":
                    claims[one].Sources[0] = new TriangleProvenance { MeshIndex = 1 - s.MeshIndex, SourceTriangle = s.SourceTriangle };
                    break;
                case "dropped from a list":
                    claims[many].Sources.RemoveAt(claims[many].Sources.Count / 2);
                    break;
                case "added to a list":
                    int m = claims[many].Sources[0].MeshIndex;
                    int extra = inputs[m].TriangleIndices().First(t => claims[many].Sources.All(q => q.MeshIndex != m || q.SourceTriangle != t));
                    claims[many].Sources.Add(new TriangleProvenance { MeshIndex = m, SourceTriangle = extra });
                    claims[many].Sources = claims[many].Sources.OrderBy(q => q.MeshIndex).ThenBy(q => q.SourceTriangle).ToList();
                    break;
                case "another input added":
                    claims[one].Sources.Add(new TriangleProvenance { MeshIndex = s.MeshIndex + 1, SourceTriangle = 0 });
                    break;
                case "unknown with a source":
                    claims[one].Kind = SourceKind.Unknown;
                    break;
            }
            Assert.NotEmpty(SourceMapJudge.Faults(x.Result, claims, inputs, x.Sources.Tolerance));
        }

        [Fact]
        public void Map_IsRepeatable_AndParallelEqualsSerial()
        {
            foreach (DMesh3[] inputs in new[] { GridBoxes(), SpheresThatCarry() }) {
                var x = new ExactMeshBoolean(inputs, Union) { TrackSources = true };
                Assert.True(x.Compute());
                string first = Text(x.Sources);
                double tolerance = x.Sources.Tolerance;
                Assert.True(x.Compute());
                Assert.Equal(first, Text(x.Sources));
                Assert.Equal(tolerance, x.Sources.Tolerance);
                gParallel.SerialOnThisThread = true;
                try {
                    Assert.True(x.Compute());
                } finally {
                    gParallel.SerialOnThisThread = false;
                }
                Assert.Equal(first, Text(x.Sources));
                Assert.Equal(tolerance, x.Sources.Tolerance);
                // switched off again, the instance holds no map
                x.TrackSources = false;
                Assert.True(x.Compute());
                Assert.Null(x.Sources);
            }
        }

        [Fact]
        public void RefusedRun_HasNoMap()
        {
            DMesh3 open = Sphere(Vector3d.Zero, 1);
            open.RemoveTriangle(0, false);
            var x = new ExactMeshBoolean(open, Sphere(new Vector3d(1, 0, 0), 1), Union) { TrackSources = true, AllowOpenMeshes = false };
            Assert.False(x.Compute());
            Assert.Null(x.Sources);
        }

        [Fact]
        public void EveryFrame_TrueClaims_AndTheScalesOfTwoTheSameMap()
        {
            foreach (var (make, op) in new (Func<DMesh3[]>, ExactMeshBoolean.Operations)[] { (GridBoxes, Difference), (EdgeContact, Union) }) {
                ExactMeshBoolean original = Run(make(), op, true);
                foreach (Similarity s in Similarity.All()) {
                    DMesh3[] inputs = make();
                    foreach (DMesh3 m in inputs)
                        foreach (int v in m.VertexIndices().ToList())
                            m.SetVertex(v, s.Apply(m.GetVertex(v)));
                    // (where the coordinates are rounded, a triangle that only touched can share a sliver in exact arithmetic)
                    ExactMeshBoolean x = Check(inputs, op, slivers: !s.IsExact);
                    Assert.Equal(x.Result.TriangleCount, Count(x.Sources, SourceKind.On, x.Result));
                    if (s.IsExact) {
                        Assert.Equal(Text(original.Sources), Text(x.Sources));
                        Assert.Equal(original.Sources.Tolerance * s.Scale, x.Sources.Tolerance);
                    }
                }
            }
        }

        [Fact]
        public void Map_OutOfRangeIds()
        {
            SourceMap map = Run(Spheres(), Union, true).Sources;
            Assert.Equal(SourceKind.Unknown, map.Kind(-1));
            Assert.Equal(SourceKind.Unknown, map.Kind(map.MaxTriangleID));
            Assert.Equal(0, map.SourceCount(map.MaxTriangleID));
            Assert.Equal(TriangleProvenance.None, map.Primary(-1));
            Assert.Throws<ArgumentOutOfRangeException>(() => map.Source(0, map.SourceCount(0)));
        }
    }
}
