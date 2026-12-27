using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> SourceTracker, SourceMap.Identity and Compose, SolidPlaneCut.TrackSources, judged by SourceMapJudge </summary>
    public class SourceTrackerTests
    {
        static DMesh3 Sphere(Vector3d center, double radius, int n = 9)
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube { Radius = radius, EdgeVertices = n }.Generate().MakeDMesh();
            MeshTransforms.Translate(m, center);
            return m;
        }

        static DMesh3 Box(double x0, double y0, double z0, double x1, double y1, double z1)
            => new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))), NoSharedVertices = false }.Generate().MakeDMesh();

        // a sphere with a cap removed: one boundary loop, and free triangle ids that a fill reuses
        static DMesh3 Holed()
        {
            DMesh3 sphere = Sphere(new Vector3d(0.1, 0.2, 0.3), 1);
            foreach (int t in sphere.TriangleIndices().Where(t => sphere.GetTriCentroid(t).z > 1.05).ToList())
                Assert.Equal(MeshResult.Ok, sphere.RemoveTriangle(t, true));
            return sphere;
        }

        static void Judge(DMesh3 result, SourceMap map, bool slivers, params DMesh3[] inputs)
            => Assert.Empty(SourceMapJudge.Faults(result, SourceMapJudge.Claims(map), inputs, map.Tolerance, slivers));

        static int Count(DMesh3 m, SourceMap map, SourceKind kind) => m.TriangleIndices().Count(t => map.Kind(t) == kind);

        static string Text(SourceMap map) => map.Tolerance.ToString("R") + ";" + string.Join(";", Enumerable.Range(0, map.MaxTriangleID).Select(t =>
            map.Kind(t) + ":" + string.Join(",", Enumerable.Range(0, map.SourceCount(t)).Select(i => map.Source(t, i)).Select(s => $"{s.MeshIndex}/{s.SourceTriangle}/{s.Reversed}"))));

        [Theory]
        [InlineData("simple")]
        [InlineData("minimal")]
        [InlineData("liepa")]
        [InlineData("smoothed")]
        public void HoleFill_KeptTrianglesAreNamedAndTheFillIsNew(string fill)
        {
            DMesh3 mesh = Holed(), before = new DMesh3(mesh);
            var tracker = new SourceTracker(mesh);
            EdgeLoop loop = new MeshBoundaryLoops(mesh).Loops.Single();
            var kept = new HashSet<int>(before.TriangleIndices());
            if (fill == "simple") {
                Assert.True(new SimpleHoleFiller(mesh, loop).Fill());
            } else if (fill == "minimal") {
                Assert.True(new MinimalHoleFill(mesh, loop).Apply());
            } else if (fill == "liepa") {
                Assert.True(new LiepaHoleFill(mesh, loop).Apply());
            } else {
                Assert.True(new SmoothedHoleFill(mesh, loop) { TargetEdgeLength = 0.2 }.Apply());
            }
            // the fill's triangles: those the input did not have, by their corners (a fill may give a removed id again)
            List<int> made = mesh.TriangleIndices().Where(t => !kept.Contains(t) || mesh.GetTriangle(t) != before.GetTriangle(t)).ToList();
            Assert.NotEmpty(made);
            SourceMap map = tracker.Trace(mesh, made);
            Judge(mesh, map, false, before);
            Assert.Equal(made.Count, Count(mesh, map, SourceKind.New));
            Assert.Equal(mesh.TriangleCount - made.Count, Count(mesh, map, SourceKind.On));
            Assert.All(mesh.TriangleIndices().Except(made), t => Assert.Equal(t, map.Primary(t).SourceTriangle));
            // without the list, the fill is on no input triangle
            SourceMap unlisted = tracker.Trace(mesh);
            Judge(mesh, unlisted, false, before);
            Assert.Equal(made.Count, Count(mesh, unlisted, SourceKind.Unknown));
        }

        [Fact]
        public void CompactCopy_AndRemovedParts_KeepTheirNames()
        {
            DMesh3 mesh = Holed();
            var tracker = new SourceTracker(mesh);
            DMesh3 compact = new DMesh3(mesh, true);
            Assert.NotEqual(mesh.MaxTriangleID, compact.MaxTriangleID);
            SourceMap map = tracker.Trace(compact);
            Judge(compact, map, false, mesh);
            Assert.Equal(compact.TriangleCount, Count(compact, map, SourceKind.On));
            Assert.Equal(mesh.TriangleIndices(), compact.TriangleIndices().Select(t => map.Primary(t).SourceTriangle));
        }

        [Fact]
        public void AppendedMeshes_AreToldApart_AndAReversedCopyIsReversed()
        {
            DMesh3 a = Box(0, 0, 0, 2, 2, 2), b = Box(5, 0, 0, 7, 2, 2);
            var tracker = new SourceTracker(a, b);
            var both = new DMesh3();
            var turned = new DMesh3(b);
            turned.ReverseOrientation();
            MeshEditor.Append(both, turned);
            MeshEditor.Append(both, a);
            SourceMap map = tracker.Trace(both);
            Assert.Equal(both.TriangleCount, Count(both, map, SourceKind.On));
            foreach (int t in both.TriangleIndices()) {
                TriangleProvenance p = map.Primary(t);
                Assert.Equal(t < b.TriangleCount ? 1 : 0, p.MeshIndex);
                Assert.Equal(t < b.TriangleCount, p.Reversed);
                Assert.Equal(t % 12, p.SourceTriangle);
            }
        }

        [Fact]
        public void EditsInPlace_DoNotReachTheTrackersCopy_AndMovedTrianglesAreUnknown()
        {
            DMesh3 mesh = Sphere(Vector3d.Zero, 1), before = new DMesh3(mesh);
            var tracker = new SourceTracker(mesh);
            foreach (int v in mesh.VertexIndices().ToList())
                if (mesh.GetVertex(v).z > 0.9)
                    mesh.SetVertex(v, mesh.GetVertex(v) * 1.01);
            SourceMap map = tracker.Trace(mesh);
            Judge(mesh, map, false, before);
            int moved = mesh.TriangleIndices().Count(t => { Index3i f = mesh.GetTriangle(t); return new[] { f.a, f.b, f.c }.Any(v => mesh.GetVertex(v) != before.GetVertex(v)); });
            Assert.True(moved > 0);
            Assert.Equal(moved, Count(mesh, map, SourceKind.Unknown));
        }

        // (the tolerance comes from the coordinates of the triangles: one that is huge or not finite must not reach it)
        [Theory]
        [InlineData(double.PositiveInfinity, false)]
        [InlineData(1e20, false)]
        [InlineData(double.PositiveInfinity, true)]
        public void ACoordinateFarOff_MakesNoClaimTrue(double x, bool inATriangle)
        {
            DMesh3 mesh = Sphere(Vector3d.Zero, 1);
            int far = mesh.AppendVertex(new Vector3d(x, 0, 0));
            if (inATriangle)
                mesh.AppendTriangle(far, mesh.AppendVertex(new Vector3d(3, 0, 0)), mesh.AppendVertex(new Vector3d(3, 1, 0)));
            var tracker = new SourceTracker(mesh);
            var moved = new DMesh3(mesh);
            foreach (int v in moved.VertexIndices().ToList())
                moved.SetVertex(v, moved.GetVertex(v) * 1.5);
            SourceMap map = tracker.Trace(moved);
            Assert.True(map.Tolerance < 1e-10);
            Assert.Equal(moved.TriangleCount, Count(moved, map, SourceKind.Unknown));
        }

        // parts of long thin triangles, split at points on their edges: the library's distance to such a triangle loses digits
        [Fact]
        public void PartsOfThinTriangles_AreOnThem()
        {
            var random = new Random(7);
            var thin = new DMesh3();
            var parts = new DMesh3();
            var parent = new List<int>();
            Vector3d Point() => new Vector3d(random.NextDouble() * 20 - 10, random.NextDouble() * 20 - 10, random.NextDouble() * 20 - 10);
            for (int i = 0; i < 200; ++i) {
                Vector3d a = Point(), b = Point(), c = a + (b - a) * (1e-3 * random.NextDouble()) + Point() * 2e-4;
                int tid = thin.AppendTriangle(thin.AppendVertex(a), thin.AppendVertex(b), thin.AppendVertex(c));
                Vector3d p = a + random.NextDouble() * (b - a), q = a + random.NextDouble() * (c - a);
                foreach (var f in new[] { (a, p, q), (p, b, c), (p, c, q) }) {
                    parts.AppendTriangle(parts.AppendVertex(f.Item1), parts.AppendVertex(f.Item2), parts.AppendVertex(f.Item3));
                    parent.Add(tid);
                }
            }
            SourceMap map = new SourceTracker(thin).Trace(parts);
            Assert.Equal(parts.TriangleCount, Count(parts, map, SourceKind.On));
            Assert.All(parts.TriangleIndices(), t => Assert.Equal(parent[t], map.Primary(t).SourceTriangle));
        }

        // a triangle whose corners lie on one line: rounding noise is its normal, and no point beyond its end is on it
        [Fact]
        public void FlatTriangle_APointBeyondItsEndIsNotOnIt()
        {
            var a = new Vector3d(0.2, 0.6, 0.7);
            var d = new Vector3d(1, 1, 1);
            var mesh = new DMesh3();
            mesh.AppendTriangle(mesh.AppendVertex(a), mesh.AppendVertex(a + d), mesh.AppendVertex(a + d * 0.7));
            var result = new DMesh3();
            result.AppendTriangle(result.AppendVertex(a), result.AppendVertex(a - d), result.AppendVertex(a + d));
            result.AppendTriangle(result.AppendVertex(a + d * 0.1), result.AppendVertex(a + d * 0.2), result.AppendVertex(a + d * 0.9));
            SourceMap map = new SourceTracker(mesh).Trace(result);
            Assert.Equal(SourceKind.Unknown, map.Kind(0));
            Assert.Equal(SourceKind.On, map.Kind(1));

            // an obtuse one, its third corner beyond the end of the first side: nothing above that end is on it
            var obtuse = new DMesh3();
            obtuse.AppendTriangle(obtuse.AppendVertex(Vector3d.Zero), obtuse.AppendVertex(new Vector3d(1, 0, 0)), obtuse.AppendVertex(new Vector3d(3, 1, 0)));
            var above = new DMesh3();
            above.AppendTriangle(above.AppendVertex(new Vector3d(1, 0.9, 0)), above.AppendVertex(new Vector3d(0.9, 0.8, 0)), above.AppendVertex(new Vector3d(1, 0.8, 0)));
            Assert.Equal(SourceKind.Unknown, new SourceTracker(obtuse).Trace(above).Kind(0));
        }

        // flat and nearly flat triangles of every width, with triangles beyond their ends, beside them and inside them,
        // also in tiny and huge coordinates: On only where it is true, and always for a triangle inside
        [Fact]
        public void ThinAndFlatTriangles_OnOnlyWhereTrue_AndAlwaysInside()
        {
            var kinds = new List<string>();
            foreach (double scale in new[] { 1.0, Math.Pow(2, -600), Math.Pow(2, 400) }) {
                var random = new Random(1);
                double Next() => random.NextDouble() * 2 - 1;
                Vector3d Direction() => new Vector3d(Next(), Next(), Next());
                var text = new System.Text.StringBuilder();
                for (int i = 0; i < 4000; ++i) {
                    Vector3d a = Direction(), d = i % 3 == 0 ? new Vector3d(1, 1, 1) * Next() : Direction();
                    double width = i % 8 == 0 ? 0 : Math.Pow(10, -17 + 2 * (i % 8 - 1) + 2 * random.NextDouble());
                    Vector3d aside = d.Cross(Direction()).Normalized;
                    // (the third corner also beyond an end, and the corners in every order: any side can be the longest)
                    Vector3d third = a + d * (random.NextDouble() * 3 - 1) + aside * (width * d.Length);
                    var input = new[] { a, a + d, third };
                    input = new[] { input[i / 32 % 3], input[(i / 32 + 1) % 3], input[(i / 32 + 2) % 3] };
                    int where = i / 8 % 4;
                    var corners = new Vector3d[3];
                    for (int k = 0; k < 3; ++k) {
                        double x = random.NextDouble(), y = random.NextDouble();
                        if (x + y > 1) {
                            x = 1 - x;
                            y = 1 - y;
                        }
                        corners[k] = where == 0 ? a + d * (random.NextDouble() * 4 - 2)                      // on the line
                            : where == 1 ? a + new Vector3d(d.x * x, d.y * y, d.z * random.NextDouble())     // in the box
                            : where == 2 ? a + d * x + aside * (Next() * Math.Pow(10, -random.Next(2, 16)))  // beside
                            : input[0] + (input[1] - input[0]) * x + (input[2] - input[0]) * y;              // inside
                    }
                    input = input.Select(v => v * scale).ToArray();
                    corners = corners.Select(v => v * scale).ToArray();
                    var mesh = new DMesh3();
                    var result = new DMesh3();
                    foreach (Vector3d v in input)
                        mesh.AppendVertex(v);
                    foreach (Vector3d v in corners)
                        result.AppendVertex(v);
                    mesh.AppendTriangle(0, 1, 2);
                    result.AppendTriangle(0, 1, 2);
                    SourceMap map = new SourceTracker(mesh).Trace(result);
                    text.Append(map.Kind(0) == SourceKind.On ? '1' : '0');
                    if (where == 3)
                        Assert.True(map.Kind(0) == SourceKind.On, $"case {i} at {scale}: inside, not On");
                    if (map.Kind(0) == SourceKind.On)
                        Assert.All(corners, c => Assert.True(ExactWithin.Triangle(c, input, 2 * map.Tolerance), $"case {i} at {scale}: not on"));
                }
                kinds.Add(text.ToString());
            }
            Assert.Equal(kinds[0], kinds[1]);
            Assert.Equal(kinds[0], kinds[2]);
        }

        // the tracker around both repairs: what a repair keeps is named, what it adds or rebuilds is not claimed
        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void Repairs_KeptTrianglesAreNamedAndOnlyTrueClaims(bool robust)
        {
            // a closed sphere, and one with a hole
            foreach (DMesh3 input in new[] { Sphere(new Vector3d(0.1, 0.2, 0.3), 1), Holed() }) {
                var tracker = new SourceTracker(input);
                DMesh3 result;
                if (robust) {
                    var repair = new MeshRobustRepair(new DMesh3(input));
                    Assert.True(repair.Apply(), repair.ResultReason);
                    result = repair.Mesh;
                } else {
                    var repair = new MeshAutoRepair(new DMesh3(input));
                    Assert.True(repair.Apply());
                    result = repair.Mesh;
                }
                SourceMap map = tracker.Trace(result);
                Judge(result, map, false, input);
                int on = Count(result, map, SourceKind.On), unknown = Count(result, map, SourceKind.Unknown);
                Assert.Equal(result.TriangleCount, on + unknown);
                if (input.IsClosed())
                    Assert.Equal(result.TriangleCount, on);
                else
                    Assert.True(unknown > 0);
                // (the robust repair may rebuild an open mesh, then little is named; the other keeps it and fills the hole)
                if (!robust)
                    Assert.True(on == input.TriangleCount);
            }
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void ReducerAndRemesher_MovedTrianglesAreUnknown(bool remesh)
        {
            DMesh3 input = Sphere(new Vector3d(0.1, 0.2, 0.3), 1), result = new DMesh3(input);
            var tracker = new SourceTracker(input);
            if (remesh) {
                var remesher = new Remesher(result);
                remesher.SetTargetEdgeLength(0.2);
                remesher.SetProjectionTarget(MeshProjectionTarget.Auto(input));
                for (int pass = 0; pass < 5; ++pass)
                    remesher.BasicRemeshPass();
            } else
                new Reducer(result).ReduceToTriangleCount(input.TriangleCount / 2);
            SourceMap map = tracker.Trace(result);
            Judge(result, map, false, input);
            Assert.True(Count(result, map, SourceKind.Unknown) > result.TriangleCount / 2);
        }

        [Fact]
        public void MeshPlaneCut_SplitPartsNameTheirTriangle_AndTheCapIsNew()
        {
            DMesh3 mesh = Sphere(Vector3d.Zero, 1), before = new DMesh3(mesh);
            var tracker = new SourceTracker(mesh);
            var cut = new MeshPlaneCut(mesh, new Vector3d(0, 0, 0.123), new Vector3d(0.1, 0.2, 1).Normalized);
            Assert.True(cut.Cut() && cut.FillHoles());
            List<int> cap = cut.LoopFillTriangles.SelectMany(t => t).ToList();
            SourceMap map = tracker.Trace(mesh, cap);
            Judge(mesh, map, false, before);
            Assert.Equal(cap.Count, Count(mesh, map, SourceKind.New));
            Assert.Equal(0, Count(mesh, map, SourceKind.Unknown));
        }

        [Fact]
        public void IdentityAndCompose_ChainOperationsBackToTheFirstInputs()
        {
            DMesh3 a = Sphere(Vector3d.Zero, 1), b = Sphere(new Vector3d(0.7, 0.31, 0.17), 0.9);
            var boolean = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) { TrackSources = true };
            Assert.True(boolean.Compute());
            var cut = new SolidPlaneCut(boolean.Result, new Vector3d(0, 0, 0.2), Vector3d.AxisZ) { TrackSources = true };
            Assert.True(cut.Compute(), cut.Error);
            SourceMap chained = cut.KeptSources.Compose(boolean.Sources);
            Judge(cut.Kept, chained, true, a, b);
            Assert.Equal(0, Count(cut.Kept, chained, SourceKind.Unknown));
            Assert.Equal(Count(cut.Kept, cut.KeptSources, SourceKind.New), Count(cut.Kept, chained, SourceKind.New));
            // the faces of b are turned by the difference
            Assert.Contains(cut.Kept.TriangleIndices(), t => chained.Primary(t).MeshIndex == 1 && chained.Primary(t).Reversed);

            // a chain that starts with a mesh itself
            SourceMap one = SourceMap.Identity(a, 1);
            Assert.All(a.TriangleIndices(), t => Assert.Equal(new TriangleProvenance { MeshIndex = 1, SourceTriangle = t }, one.Primary(t)));
            Assert.Equal(Text(one), Text(SourceMap.Identity(a).Compose(one)));
            Assert.Throws<ArgumentException>(() => chained.Compose(SourceMap.Identity(a)));
        }

        static SourceMap Map(double tolerance, params (SourceKind kind, (int mesh, int tri, bool reversed)[] sources)[] triangles)
        {
            var builder = new SourceMap.Builder(triangles.Length);
            for (int t = 0; t < triangles.Length; ++t)
                builder.Add(t, triangles[t].kind, triangles[t].sources.Select(s => new TriangleProvenance { MeshIndex = s.mesh, SourceTriangle = s.tri, Reversed = s.reversed }).ToList());
            return builder.Build(tolerance);
        }

        [Fact]
        public void Compose_SaysNoMoreThanEveryStepKnows()
        {
            var none = new (int, int, bool)[0];
            SourceMap earlier = Map(0.25,
                (SourceKind.On, new[] { (0, 5, true) }),
                (SourceKind.Carried, new[] { (0, 6, false) }),
                (SourceKind.New, none),
                (SourceKind.Unknown, none),
                (SourceKind.On, new[] { (0, 5, false), (0, 7, false) }));
            SourceMap now = Map(0.5,
                (SourceKind.On, new[] { (0, 0, true) }),                        // reversed twice
                (SourceKind.On, new[] { (0, 1, false) }),                       // carried before
                (SourceKind.Carried, new[] { (0, 0, false) }),                  // carried now
                (SourceKind.On, new[] { (0, 2, false) }),                       // new before
                (SourceKind.On, new[] { (0, 3, false) }),                       // unknown before
                (SourceKind.On, new[] { (0, 2, false), (0, 0, false) }),        // part new, part on an input
                (SourceKind.On, new[] { (0, 4, false), (0, 0, false) }),        // merged
                (SourceKind.New, none),
                (SourceKind.Unknown, none));
            SourceMap chain = now.Compose(earlier);
            Assert.Equal(0.75, chain.Tolerance);
            Assert.Equal("0.75;On:0/5/False;Carried:0/6/False;Carried:0/5/True;New:;Unknown:;Unknown:;On:0/5/False,0/5/True,0/7/False;New:;Unknown:", Text(chain));
        }

        static DMesh3[] CutInputs() => new[] { Sphere(new Vector3d(0.1, 0.2, 0.3), 1), Box(0, 0, 0, 2, 3, 4) };

        [Theory]
        [InlineData(0, false)]
        [InlineData(0, true)]
        [InlineData(1, false)]
        [InlineData(1, true)]
        public void SolidPlaneCut_BothHalvesNameTheMeshAndTheCutFaceIsNew(int input, bool exact)
        {
            DMesh3 mesh = CutInputs()[input];
            var normal = new Vector3d(0.3, 0.2, 1).Normalized;
            Vector3d origin = mesh.GetBounds().Center + new Vector3d(0.01, 0.02, 0.03);
            var plain = new SolidPlaneCut(mesh, origin, normal) { SkipFastPath = exact };
            var cut = new SolidPlaneCut(mesh, origin, normal) { SkipFastPath = exact, TrackSources = true };
            Assert.True(plain.Compute() && cut.Compute(), cut.Error);
            Assert.Equal(exact, cut.IsExact);
            Assert.Null(plain.KeptSources);
            foreach (var (half, other, map) in new[] { (cut.Kept, plain.Kept, cut.KeptSources), (cut.Removed, plain.Removed, cut.RemovedSources) }) {
                Assert.Equal(other.TriangleCount, half.TriangleCount);
                Assert.All(half.TriangleIndices(), t => Assert.Equal(other.GetTriangle(t), half.GetTriangle(t)));
                Assert.All(half.VertexIndices(), v => Assert.Equal(other.GetVertex(v), half.GetVertex(v)));
                Judge(half, map, false, mesh);
                Assert.Equal(0, Count(half, map, SourceKind.Unknown));
                // New: exactly the triangles in the plane
                Assert.All(half.TriangleIndices(), t => Assert.Equal(Math.Abs((half.GetTriCentroid(t) - origin).Dot(normal)) < 1e-9, map.Kind(t) == SourceKind.New));
                Assert.InRange(Count(half, map, SourceKind.New), 1, half.TriangleCount - 1);
            }
            // again on the same instance, and switched off
            string first = Text(cut.KeptSources);
            Assert.True(cut.Compute());
            Assert.Equal(first, Text(cut.KeptSources));
            cut.TrackSources = false;
            Assert.True(cut.Compute());
            Assert.Null(cut.KeptSources);
            Assert.Null(cut.RemovedSources);
        }

        [Fact]
        public void SolidPlaneCut_EmptyRefusedAndOneHalf()
        {
            DMesh3 mesh = Sphere(Vector3d.Zero, 1);
            var beside = new SolidPlaneCut(mesh, new Vector3d(0, 0, 5), Vector3d.AxisZ) { TrackSources = true };
            Assert.True(beside.Compute(), beside.Error);
            Assert.Equal(0, beside.Removed.TriangleCount);
            Assert.Equal(0, beside.RemovedSources.MaxTriangleID);
            Assert.Equal(beside.Kept.TriangleCount, Count(beside.Kept, beside.KeptSources, SourceKind.On));

            var one = new SolidPlaneCut(mesh, Vector3d.Zero, Vector3d.AxisZ) { TrackSources = true, ComputeRemoved = false };
            Assert.True(one.Compute(), one.Error);
            Assert.NotNull(one.KeptSources);
            Assert.Null(one.RemovedSources);

            DMesh3 open = new DMesh3(mesh);
            open.RemoveTriangle(0, false);
            one.Mesh = open;
            Assert.False(one.Compute());
            Assert.Null(one.KeptSources);
        }

        [Fact]
        public void SolidPlaneCut_SolidStoredWithBothSides_NamesTheSideThatFacesOut()
        {
            DMesh3 box = Box(0, 0, 0, 2, 2, 2), back = new DMesh3(box);
            back.ReverseOrientation();
            var mesh = new DMesh3();
            MeshEditor.Append(mesh, back);
            MeshEditor.Append(mesh, box);
            var cut = new SolidPlaneCut(mesh, new Vector3d(0, 0, 0.7), Vector3d.AxisZ) { TrackSources = true };
            Assert.True(cut.Compute(), cut.Error);
            Assert.NotNull(cut.DoubledInput);
            Judge(cut.Kept, cut.KeptSources, false, mesh);
            foreach (int t in cut.Kept.TriangleIndices().Where(t => cut.KeptSources.Kind(t) == SourceKind.On)) {
                TriangleProvenance p = cut.KeptSources.Primary(t);
                Assert.InRange(p.SourceTriangle, 12, 23);
                Assert.False(p.Reversed);
            }
        }

        [Fact]
        public void SolidPlaneCut_EveryFrame_TrueClaims_AndScaleInvariant()
        {
            var texts = new Dictionary<string, string>();
            foreach (Similarity s in Similarity.All()) {
                DMesh3 mesh = Invariance.Transformed(Sphere(new Vector3d(0.1, 0.2, 0.3), 1), s);
                var cut = new SolidPlaneCut(mesh, s.Apply(new Vector3d(0.1, 0.2, 0.41)), s.ApplyDirection(new Vector3d(0.3, 0.2, 1).Normalized)) { TrackSources = true };
                Assert.True(cut.Compute(), s.Name + ": " + cut.Error);
                Judge(cut.Kept, cut.KeptSources, false, mesh);
                Judge(cut.Removed, cut.RemovedSources, false, mesh);
                Assert.True(Count(cut.Kept, cut.KeptSources, SourceKind.Unknown) == 0, s.Name);
                texts[s.Name] = Text(cut.KeptSources).Substring(Text(cut.KeptSources).IndexOf(';'));
            }
            Assert.Equal(texts[Similarity.Identity.Name], texts[Similarity.Pow2Small.Name]);
            Assert.Equal(texts[Similarity.Identity.Name], texts[Similarity.Pow2Large.Name]);
        }
    }
}
