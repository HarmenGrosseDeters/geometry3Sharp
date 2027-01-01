using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using g3;
using g3.Examples;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Runs the examples in docs/examples (linked into this project) and checks the behaviour that
    /// docs/OPERATIONS.md and the examples' comments promise. Each example class needs a test here whose
    /// name starts with the class name, and a link from docs/OPERATIONS.md (see EveryExample_IsTestedAndLinked).
    /// </summary>
    public class DocExamplesTests
    {

        [Fact]
        public void EveryExample_IsTestedAndLinked()
        {
            Type[] examples = typeof(MeshIOExample).Assembly.GetTypes()
                .Where(t => t.Namespace == "g3.Examples" && t.IsClass && t.IsAbstract && t.IsSealed && t.IsPublic).ToArray();
            Assert.True(examples.Length >= 10, $"only {examples.Length} examples found");
            string[] tests = typeof(DocExamplesTests).GetMethods()
                .Where(m => m.GetCustomAttribute<FactAttribute>() != null).Select(m => m.Name).ToArray();
            string docsDir = FindDocsDir();
            string overview = File.ReadAllText(Path.Combine(docsDir, "OPERATIONS.md"));
            string[] files = Directory.GetFiles(Path.Combine(docsDir, "examples"), "*.cs").Select(Path.GetFileNameWithoutExtension).ToArray();
            foreach (Type t in examples) {
                Assert.True(tests.Any(n => n.StartsWith(t.Name + "_")), $"no test for {t.Name}");
                Assert.True(overview.Contains("examples/" + t.Name + ".cs"), $"docs/OPERATIONS.md does not link {t.Name}");
                Assert.Contains(t.Name, files);
            }
            Assert.Equal(files.Length, examples.Length);
        }

        [Fact]
        public void TerrainSlopeExample_PitWithCatchLineAndComposite()
        {
            var d = TerrainSlopeExample.Run();
            Assert.Equal(gs.TerrainSlopeDesign.Statuses.Success, d.Status);
            Assert.True(d.IsComplete);
            Assert.Single(d.CatchLines);
            Assert.True(d.CatchLines[0].Closed);
            Assert.True(d.CutVolume > 0 && d.FillVolume == 0);
            Assert.True(d.Composite.IsClosed() == false && d.Composite.TriangleCount > 800);
            Assert.True(d.MaxSlopeRatio <= 1);
            // the same at UTM in a local frame: local outputs, the origin near the pit, the same catch line count
            var u = TerrainSlopeExample.Run(atUtm: true);
            Assert.Equal(gs.TerrainSlopeDesign.Statuses.Success, u.Status);
            Assert.False(u.LocalFrameFallback);
            Assert.True(u.UsedOrigin.Distance(new Vector2d(632117.25, 5712043.5)) < 1, u.UsedOrigin.ToString());
            Assert.True(u.Composite.GetBounds().Max.xy.Length < 100);
            Assert.True(u.UsedMinFeatureSize < 1e-3 * 1.5e-2);
            Assert.Single(u.CatchLines);
        }

        [Fact]
        public void SheetQueryExample_FindsThreeLevelsUnderAnOverhang()
        {
            Assert.Equal(new[] { 0.75, 1.5, 2.25 }, SheetQueryExample.Run());
        }

        [Fact]
        public void QuadtreeQueriesExample_ReturnsInterpolatedHeight()
        {
            Assert.Equal(3.0, QuadtreeQueriesExample.Run(), 12);
        }

        [Fact]
        public void TerrainContoursAndProfileExample_ExtractsContoursAndProfile()
        {
            TerrainContours contours;
            TerrainProfile profile;
            TerrainContoursAndProfileExample.Run(out contours, out profile);
            Assert.Equal(TerrainContoursStatus.Ok, contours.Status);
            Assert.True(contours.Lines.Count >= 4);
            Assert.All(contours.Lines, l => Assert.All(l.Points, p => Assert.Equal(l.Level, p.z)));
            Assert.Equal(TerrainProfileStatus.Ok, profile.Status);
            Assert.Equal(16.0, profile.TotalLength, 12);
            Assert.NotEmpty(profile.Samples);
            Assert.Single(profile.Gaps); // single interior hole along y = 8
        }

        [Fact]
        public void MeshFingerprintExample_HashesCompactAndGappedMeshesEqually()
        {
            MeshFingerprintExample.Result r = MeshFingerprintExample.Run();
            Assert.Equal(32, r.GappedSha256.Length);
            Assert.Equal(r.GappedSha256, r.CompactSha256);
            ulong leFirst8 = ((ulong)r.GappedSha256[0])
                | ((ulong)r.GappedSha256[1] << 8)
                | ((ulong)r.GappedSha256[2] << 16)
                | ((ulong)r.GappedSha256[3] << 24)
                | ((ulong)r.GappedSha256[4] << 32)
                | ((ulong)r.GappedSha256[5] << 40)
                | ((ulong)r.GappedSha256[6] << 48)
                | ((ulong)r.GappedSha256[7] << 56);
            Assert.Equal(leFirst8, r.ShortId);
            Assert.NotEqual(r.ShortId, r.PerturbedShortId);
        }

        static string FindDocsDir()
        {
            for (DirectoryInfo dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent) {
                string docs = Path.Combine(dir.FullName, "docs");
                if (File.Exists(Path.Combine(docs, "OPERATIONS.md")))
                    return docs;
            }
            throw new DirectoryNotFoundException("docs/OPERATIONS.md not found above " + AppContext.BaseDirectory);
        }

        static DMesh3 Sphere(double radius, Vector3d center, int edgeVertices = 12)
        {
            DMesh3 mesh = new Sphere3Generator_NormalizedCube() { Radius = radius, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            MeshTransforms.Translate(mesh, center);
            return mesh;
        }

        /// <summary> flat n x n grid of quads over [0,size]^2 at z = 0, with an open boundary </summary>
        static DMesh3 Grid(int n, double size)
        {
            var mesh = new DMesh3();
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i)
                    mesh.AppendVertex(new Vector3d(size * i / n, size * j / n, 0));
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
                    mesh.AppendTriangle(a, b, d);
                    mesh.AppendTriangle(a, d, c);
                }
            return mesh;
        }

        static double AverageEdgeLength(DMesh3 mesh)
        {
            double min, max, avg;
            MeshQueries.EdgeLengthStats(mesh, out min, out max, out avg);
            return avg;
        }

        static double Volume(DMesh3 mesh)
        {
            return MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex).x;
        }


        [Fact]
        public void MeshConstructionExample_BuildsClosedMeshes()
        {
            DMesh3 tet = MeshConstructionExample.Tetrahedron();
            Assert.Equal(4, tet.TriangleCount);
            Assert.True(tet.IsClosed());
            Assert.True(tet.CheckValidity(false, FailMode.ReturnOnly));
            Assert.Equal(1.0 / 6.0, Volume(tet), 12);   // positive: outward orientation

            DMesh3 box = MeshConstructionExample.Box();
            Assert.True(box.IsClosed());
            Assert.Equal(6 * 4 * 4 * 2, box.TriangleCount);
            Assert.Equal(8.0, Volume(box), 9);
        }

        [Fact]
        public void MeshIOExample_RoundTripsPlyThreeMfGlb()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                Dictionary<string, DMesh3> meshes = MeshIOExample.Run(dir);
                DMesh3 reference = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 8 }.Generate().MakeDMesh();
                MeshTransforms.Translate(reference, new Vector3d(500000, 5000000, 30));
                foreach (string ext in new[] { "ply", "3mf", "glb" }) {
                    DMesh3 m = meshes[ext];
                    Assert.Equal(reference.TriangleCount, m.TriangleCount);
                    Assert.Equal(reference.VertexCount, m.VertexCount);
                    Assert.True(m.IsClosed(), ext);
                    // the large offset survives: PLY stores doubles, GLB stores float offsets from the node translation
                    double maxErr = 0;
                    AxisAlignedBox3d b0 = reference.CachedBounds, b1 = m.CachedBounds;
                    maxErr = Math.Max((b0.Min - b1.Min).Length, (b0.Max - b1.Max).Length);
                    Assert.True(maxErr < 1e-3, $"{ext}: bounds differ by {maxErr}");
                }
                Assert.True(meshes["ply"].HasVertexNormals);
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void MeshIOExample_Float32RoundTrip_RecentringKeepsPrecision()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                var (direct, recentred) = MeshIOExample.Float32RoundTrip(dir);
                // at 5e6 the float32 spacing is 0.5, so the direct round trip is off by far more than a recentred one
                Assert.True(direct > 0.1, $"direct error {direct}");
                Assert.True(recentred < 1e-5, $"recentred error {recentred}");
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void LazyExactMeshExample_ExactVolumeAndClean()
        {
            // the cube minus the part of the hole inside it: 1 - 0.25 * 0.25 * 1
            string error;
            DMesh3 result = LazyExactMeshExample.Run(out error);
            Assert.True(result != null, error);
            Assert.Null(error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            Assert.Equal(1 - 0.0625, Volume(result), 12);
        }

        [Fact]
        public void BooleanVolumeGradientExample_RealizedAndOtherOneSidedDerivative()
        {
            double[] r = g3.Examples.BooleanVolumeGradientExample.TouchingBoxes(out string error);
            Assert.True(r != null, error);
            Assert.Equal(1.25, r[0], 12);     // volume of the union
            Assert.Equal(0.25, r[1], 12);     // the realized branch: the union merges the touching boxes
            Assert.Equal(0.0, r[2], 12);      // the other branch: separated
        }

        [Fact]
        public void BooleanVolumeOptimizerExample_GrowsTheUnionToTheTargetVolume()
        {
            // (the optimizer's convergence, invariance, determinism and failures: BooleanVolumeOptimizerTests)
            var r = g3.Examples.BooleanVolumeOptimizerExample.GrowUnion();
            Assert.True(r.Reason == g3.Examples.BooleanVolumeOptimizerExample.StopReason.Converged, r.Error);
            Assert.Equal(1.3, r.Iterations[r.Iterations.Count - 1].Volume, 8);
            Assert.True(r.Final.IsClosed());
            Assert.Equal(1.3, Volume(r.Final), 6);
        }

        [Fact]
        public void BooleanAttributeTransferExample_GroupsProvenanceAndAttributesOnTheResult()
        {
            BooleanAttributeTransferExample.Output o = BooleanAttributeTransferExample.Run();
            Assert.NotNull(o);
            Assert.Equal(0, o.RefusedCorners);
            Assert.True(o.Result.HasTriangleGroups && o.Result.HasVertexUVs && o.Result.HasVertexNormals && o.Result.HasVertexColors);
            Assert.True(o.SplitVertices > 0);       // the creases of the boxes and the A/B interface split vertices
            bool fromA = false, fromB = false;
            foreach (int tid in o.Result.TriangleIndices()) {
                TriangleProvenance tp = o.Provenance[tid];
                Assert.True(tp.IsValid);
                int g = o.Result.GetTriangleGroup(tid);
                if (tp.MeshIndex == 0) { fromA = true; Assert.InRange(g, 10, 15); Assert.False(tp.Reversed); }
                else { fromB = true; Assert.InRange(g, 100, 105); Assert.True(tp.Reversed); }   // B's faces bound the cavity of the difference
                // a transferred normal has unit length (per-face normals of the boxes; the Reversed facets point into the cavity)
                Index3i tv = o.Result.GetTriangle(tid);
                for (int k = 0; k < 3; ++k)
                    Assert.InRange((double)o.Result.GetVertexNormal(tv[k]).Length, 0.999, 1.001);
            }
            Assert.True(fromA && fromB);
        }

        [Fact]
        public void SourceMapExample_EveryTriangleIsOnItsInputs()
        {
            SourceMapExample.Output o = SourceMapExample.Run();
            Assert.NotNull(o);
            Assert.All(o.Result.TriangleIndices(), tid => Assert.Equal(SourceKind.On, o.Sources.Kind(tid)));
            // every face of both boxes is partly outside the other or was cut: all 12 triangles of each are still used
            // or merged, except those inside the other box
            Assert.All(o.Used, used => Assert.InRange(used.Count, 6, 12));
            // the cut face is new, the rest is on the two boxes
            Assert.Contains(o.Cut.TriangleIndices(), tid => o.CutSources.Kind(tid) == SourceKind.New);
            Assert.All(o.Cut.TriangleIndices(), tid => Assert.Contains(o.CutSources.Kind(tid), new[] { SourceKind.On, SourceKind.New }));
            Assert.Equal(1, o.Filled.TriangleIndices().Count(tid => o.FilledSources.Kind(tid) == SourceKind.New));
            Assert.Equal(11, o.Filled.TriangleIndices().Count(tid => o.FilledSources.Kind(tid) == SourceKind.On));
        }

        [Fact]
        public void ExactMeshBooleanExample_ExactVolumesAndClosedResults()
        {
            // cube 1, bar 0.5 x 0.5 x 2 of which 0.25 lies inside the cube
            var expected = new Dictionary<ExactMeshBoolean.Operations, double> {
                { ExactMeshBoolean.Operations.Union, 1 + 0.5 - 0.25 },
                { ExactMeshBoolean.Operations.Intersection, 0.25 },
                { ExactMeshBoolean.Operations.Difference, 0.75 },
            };
            foreach (var kv in expected) {
                string error;
                DMesh3 result = ExactMeshBooleanExample.Run(kv.Key, out error);
                Assert.True(result != null, error);
                Assert.Null(error);
                Assert.True(result.IsClosed(), kv.Key.ToString());
                Assert.True(result.CheckValidity(true, FailMode.ReturnOnly));
                Assert.Equal(kv.Value, Volume(result), 12);
            }
        }

        [Fact]
        public void ExactMeshBooleanExample_WarmUpRunsEveryOperationSuccessfully()
        {
            Assert.True(ExactMeshBooleanExample.WarmUp());
        }

        [Fact]
        public void ExactMeshBooleanExample_NearlyCoincidentUnionIsClean()
        {
            bool clean;
            DMesh3 result = ExactMeshBooleanExample.NearlyCoincidentUnion(out clean);
            Assert.True(clean);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            Assert.Equal(1.0, Volume(result), 9);
        }

        [Fact]
        public void ExactMeshBooleanExample_AtLeastTwoOfThree()
        {
            ExactMeshBoolean.BooleanStatus status;
            DMesh3 result = ExactMeshBooleanExample.AtLeastTwoOfThree(out status);
            Assert.Equal(ExactMeshBoolean.BooleanStatus.Success, status);
            Assert.True(result.IsClosed());
            // x in [0.5, 1.5] is inside two of the boxes
            Assert.Equal(1.0, Volume(result), 12);
        }

        [Fact]
        public void UnionTreeExample_TreeAndOneCallAgreeInVolume()
        {
            List<DMesh3> balls = UnionTreeExample.MakeBalls();
            DMesh3 one = UnionTreeExample.UnionOneCall(balls);
            DMesh3 tree = UnionTreeExample.UnionTree(balls);
            Assert.NotNull(one);
            Assert.NotNull(tree);
            foreach (DMesh3 m in new[] { one, tree }) {
                Assert.True(m.IsClosed());
                Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            }
            Assert.True(Volume(one) > Volume(balls[0]) && Volume(one) < 8 * Volume(balls[0]));
            Assert.Equal(Volume(one), Volume(tree), 9);
            // 8 balls: the boxes of all overlap all 7 others, but a ball overlaps only 6 (the opposite corner is 1.3 * sqrt(3) = 2.25 > 2
            // away): the box degree over-counts
            Assert.Equal(7.0, UnionTreeExample.MeanBoxOverlapDegree(balls), 12);
            int ballPairs = 0;
            for (int i = 0; i < balls.Count; ++i)
                for (int j = i + 1; j < balls.Count; ++j)
                    if (balls[i].GetBounds().Center.Distance(balls[j].GetBounds().Center) < 2.0)
                        ++ballPairs;
            Assert.Equal(6.0, 2.0 * ballPairs / balls.Count, 12);
        }

        [Fact]
        public void WindingNumberSolidifyExample_ClosesAndUnitesBrokenInput()
        {
            DMesh3 result = WindingNumberSolidifyExample.Run();
            Assert.NotNull(result);
            Assert.True(result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            // the union of the two unit spheres, minus a few percent for the grid
            double h = (2 - 1.2) / 2, cap = Math.PI * h * h * (3 - h) / 3;
            double union = 2 * 4.0 / 3 * Math.PI - 2 * cap;
            Assert.InRange(Volume(result), 0.95 * union, 1.03 * union);
        }

        [Fact]
        public void MeshRepairExample_AutoRepairClosesHoles()
        {
            DMesh3 input = Sphere(1, Vector3d.Zero);
            foreach (int tid in input.TriangleIndices().Take(6).ToArray())
                input.RemoveTriangle(tid);
            int inputTriangles = input.TriangleCount;
            Assert.False(input.IsClosed());

            DMesh3 repaired = MeshRepairExample.AutoRepair(input);
            Assert.True(repaired.IsClosed());
            Assert.Equal(inputTriangles, input.TriangleCount);      // the example repairs a copy
            Assert.True(repaired.HasVertexNormals);
            Assert.InRange(Volume(repaired), 0.9 * 4.0 / 3 * Math.PI, 4.0 / 3 * Math.PI);
        }

        [Fact]
        public void MeshRepairExample_RobustRepairKeepsCleanInputAndResolvesOverlaps()
        {
            bool usedExact, usedSolidify;
            string reason;
            DMesh3 clean = Sphere(1, Vector3d.Zero);
            DMesh3 result = MeshRepairExample.RobustRepair(clean, out usedExact, out usedSolidify, out reason);
            Assert.False(usedExact);
            Assert.False(usedSolidify);
            Assert.Equal("", reason);
            Assert.Equal(clean.TriangleCount, result.TriangleCount);

            // overlapping spheres: self-intersecting, resolved exactly (no remeshing)
            DMesh3 overlapping = Sphere(1, Vector3d.Zero);
            MeshEditor.Append(overlapping, Sphere(1, new Vector3d(1.2, 0, 0)));
            result = MeshRepairExample.RobustRepair(overlapping, out usedExact, out usedSolidify, out reason);
            Assert.True(usedExact);
            Assert.False(usedSolidify);
            Assert.Equal("self-intersections", reason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
        }

        // an unwelded box soup: a clean solid whichever stage ends the repair (here the repair welds it; the wrap path with the
        // switches: VarifoldCreaseInputTests.RobustRepair_SharpFeaturesOnSoups_RunsTheVarifoldSource)
        [Fact]
        public void MeshRepairExample_RobustRepairKeepingCreases_GivesACleanSolid()
        {
            DMesh3 box = AlphaWrapFeaturePassTests.PolyCube(4, 3, 2, (x, y, z) => true);
            var soup = new DMesh3();
            foreach (int t in box.TriangleIndices()) {
                Index3i v = box.GetTriangle(t);
                int a = soup.AppendVertex(box.GetVertex(v.a)), b = soup.AppendVertex(box.GetVertex(v.b)), c = soup.AppendVertex(box.GetVertex(v.c));
                soup.AppendTriangle(a, b, c);
            }
            DMesh3 result = MeshRepairExample.RobustRepairKeepingCreases(soup, out bool wrapped, 60);
            Assert.NotNull(result);
            Assert.False(wrapped);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            Assert.InRange(Volume(result), 24 - 1e-9, 24 + 1e-9);
        }

        [Fact]
        public void MeshRepairExample_LostAreaShareIsTheWallOfABox()
        {
            // the unit box (area 6) and a slab through it from wall to wall: two interior faces of area 1 are lost, the box is the result
            DMesh3 input = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(.5, .5, .5), new Vector3d(.5, .5, .5)) }.Generate().MakeDMesh();
            MeshEditor.Append(input, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(.5, .5, .5), new Vector3d(.5, .05, .5)) }.Generate().MakeDMesh());
            int lost;
            double maxDistance;
            double share = MeshRepairExample.LostAreaShare(input, out lost, out maxDistance);
            Assert.Equal(2.0 / 8.4, share, 9);
            Assert.Equal(4, lost);
            Assert.InRange(maxDistance, 0.4, 0.4501);
            Assert.Equal(0.0, MeshRepairExample.LostAreaShare(Sphere(1, Vector3d.Zero), out lost, out maxDistance));
        }

        static DMesh3 Repaired(DMesh3 input)
        {
            var repair = new MeshRobustRepair(new DMesh3(input));
            Assert.True(repair.Apply());
            return repair.Mesh;
        }

        [Fact]
        public void MeshRepairExample_RepairKeepingWalls_LeavesARightResultAlone()
        {
            bool triedAgain, stillLost;
            DMesh3 input = Sphere(1, Vector3d.Zero);
            DMesh3 result = MeshRepairExample.RepairKeepingWalls(input, out triedAgain, out stillLost);
            Assert.NotNull(result);
            Assert.False(triedAgain);
            Assert.False(stillLost);
            Assert.Equal("", Invariance.Difference(Repaired(input), result));
        }

        [Fact]
        public void MeshRepairExample_RepairAndCheckWalls_MarksAnOpenSheetThatIsLost()
        {
            // a unit box with an open sheet through its top face, half of it outside: the box is the result
            DMesh3 input = MeshRobustRepairLostOutsideTests.BoxWithSheetThroughTop();
            bool wallLost, sheetLost;
            double lostShare;
            DMesh3 result = MeshRepairExample.RepairAndCheckWalls(input, out wallLost, out sheetLost, out lostShare);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            Assert.InRange(Volume(result), 1 - 1e-9, 1 + 1e-9);
            Assert.True(sheetLost && !wallLost);
            Assert.InRange(lostShare, 0.05, 0.056);
            MeshRepairExample.RepairAndCheckWalls(Sphere(1, Vector3d.Zero), out wallLost, out sheetLost, out lostShare);
            Assert.False(wallLost || sheetLost);
            Assert.Equal(0.0, lostShare);
        }

        [Fact]
        public void HoleFillExample_FillsAllHoles()
        {
            DMesh3 mesh = Sphere(1, Vector3d.Zero);
            // two separate holes
            mesh.RemoveTriangle(mesh.TriangleIndices().First());
            Vector3d far = new Vector3d(0, 0, -1);
            mesh.RemoveTriangle(mesh.TriangleIndices().OrderBy(t => mesh.GetTriCentroid(t).Distance(far)).First());
            Assert.Equal(2, new MeshBoundaryLoops(mesh).Count);

            Assert.Equal(0, HoleFillExample.Run(mesh));
            Assert.True(mesh.IsClosed());
            Assert.True(mesh.CheckValidity(false, FailMode.ReturnOnly));

            // Curved sphere-cap hole filled via HoleFillExample.RunBiharmonic
            DMesh3 cap = Sphere(1, Vector3d.Zero, 16);
            foreach (int t in cap.TriangleIndices().ToList())
                if (cap.GetTriCentroid(t).Normalized.z > 0.75)
                    cap.RemoveTriangle(t, true, false);
            Assert.Equal(1, new MeshBoundaryLoops(cap).Count);

            Assert.Equal(0, HoleFillExample.RunBiharmonic(cap));
            Assert.True(cap.IsClosed());
            Assert.True(cap.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(Invariance.AllFinite(cap));
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(cap));
            Assert.All(cap.VertexIndices(), v => Assert.InRange(cap.GetVertex(v).Length, 0.96, 1.04));
        }

        [Fact]
        public void RepairMetricsExample_ReportsDefects()
        {
            RepairMetricsExample.Report clean = RepairMetricsExample.Check(Sphere(1, Vector3d.Zero));
            Assert.True(clean.Closed);
            Assert.Equal(0, clean.BoundaryEdges);
            Assert.Equal(0, clean.SelfIntersections);
            Assert.Equal(0, clean.FoldedEdges);
            Assert.Equal("", clean.NotCleanReason);

            DMesh3 overlapping = Sphere(1, Vector3d.Zero);
            MeshEditor.Append(overlapping, Sphere(1, new Vector3d(1.2, 0, 0)));
            RepairMetricsExample.Report bad = RepairMetricsExample.Check(overlapping);
            Assert.True(bad.Closed);
            Assert.True(bad.SelfIntersections > 0);
            Assert.NotEqual("", bad.NotCleanReason);

            DMesh3 open = Grid(4, 1);
            Assert.Equal(16, RepairMetricsExample.Check(open).BoundaryEdges);
            Assert.False(RepairMetricsExample.Check(open).Closed);

            DMesh3 s = Sphere(1, Vector3d.Zero);
            Assert.InRange(RepairMetricsExample.VolumeIoU(s, new DMesh3(s)), 0.999, 1.0);
            Assert.InRange(RepairMetricsExample.VolumeIoU(s, Sphere(0.5, Vector3d.Zero)), 0.1, 0.14);   // (0.5)^3 = 0.125
        }

        [Fact]
        public void FidelityMetricsExample_SeesWhatHausdorffMisses()
        {
            // the same sphere with a reversed cap: Hausdorff 0, but a share of reversed normals
            DMesh3 s = Sphere(1, Vector3d.Zero);
            DMesh3 flipped = new DMesh3(s);
            foreach (int tid in flipped.TriangleIndices().ToArray())
                if (flipped.GetTriCentroid(tid).z > 0.5) flipped.ReverseTriOrientation(tid);
            FidelityMetricsExample.Report r = FidelityMetricsExample.Compare(s, flipped);
            Assert.Equal(1.0, r.FScore);
            Assert.InRange(r.Reversed, 0.15, 0.35);
            Assert.Equal(MeshTopologySummary.Changes.None, r.TopologyChanges);
            Assert.True(r.MinAngle1Percent > 20);
            // the reversed cap encloses nothing of its own: the solid is the sphere's less the cap; its mean curvature
            // has the other sign there (H * size -2 instead of 2 on about a quarter of the surface)
            Assert.InRange(r.OuterVolumeIoU, 0.5, 0.99);
            Assert.InRange(r.MeanCurvatureError, 0.5, 1.5);
            Assert.True(FidelityMetricsExample.Compare(s, new DMesh3(s)).MeanCurvatureError < 1e-9);
            // a box against a sphere: its sharp edges are lost
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, 0.6 * Vector3d.One) }.Generate().MakeDMesh();
            FidelityMetricsExample.Report lost = FidelityMetricsExample.Compare(box, s);
            Assert.True(double.IsPositiveInfinity(lost.EdgeChamfer));
            Assert.Equal(0.0, lost.EdgeRecall);
            Assert.True(lost.FScore < 0.5);
            Assert.InRange(lost.OuterVolumeIoU, 0.3, 0.9);
            Assert.Null(FidelityMetricsExample.Compare(box, new DMesh3()));
        }

        [Fact]
        public void RemeshExample_ReachesTargetEdgeLengthAndKeepsBoundary()
        {
            DMesh3 mesh = Grid(10, 10);     // edge length 1 (diagonals 1.41)
            var boundary = mesh.VertexIndices().Where(mesh.IsBoundaryVertex).ToDictionary(v => v, v => mesh.GetVertex(v));
            RemeshExample.Run(mesh, 0.5);
            Assert.InRange(AverageEdgeLength(mesh), 0.4, 0.6);
            Assert.True(mesh.TriangleCount > 2 * 200);
            foreach (var kv in boundary)
                Assert.Equal(kv.Value, mesh.GetVertex(kv.Key));     // fixed boundary edges: unchanged
            Assert.All(mesh.VertexIndices(), v => Assert.Equal(0, mesh.GetVertex(v).z, 9));   // projected onto the plane

            DMesh3 sphere = Sphere(1, Vector3d.Zero);
            RemeshExample.Run(sphere, 0.1);
            Assert.True(sphere.IsClosed());
            Assert.InRange(AverageEdgeLength(sphere), 0.08, 0.12);
            Assert.All(sphere.VertexIndices(), v => Assert.InRange(sphere.GetVertex(v).Length, 0.97, 1.01));
        }

        [Fact]
        public void RemeshCertificateExample_ResultInBand_CertificateHolds()
        {
            DMesh3 cyl = new CappedCylinderGenerator() { BaseRadius = 0.5f, TopRadius = 0.5f, Height = 1, Slices = 24, NoSharedVertices = false }.Generate().MakeDMesh();
            DMesh3 m = new DMesh3(cyl);
            double band = 0.005, d = band * cyl.CachedBounds.DiagonalLength;
            RemeshCertificate c = RemeshCertificateExample.Run(m, 0.12, band);
            Assert.True(m.TriangleCount > cyl.TriangleCount);
            Assert.True(c.HausdorffResultToInput <= d * (1 + 1e-9), $"{c.HausdorffResultToInput / d}");
            Assert.True(c.Closed && c.Manifold && c.SelfIntersectingPairs == 0 && c.NestingPreserved);
            Assert.Equal(MeshTopologySummary.Changes.None, c.TopologyChanges);
            Assert.Equal(c.HausdorffInputToResult <= d, c.WithinBand);
        }

        [Fact]
        public void CurvatureSizingExample_FinerOnTheRoundEdges_Clean()
        {
            // a box with rounded edges: cube grid points p -> clamp(p, -a, a) + r normalize(p - clamp(p, -a, a))
            Vector3d a = new Vector3d(0.8, 0.5, 0.25);
            double r = 0.25;
            DMesh3 m = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, a + new Vector3d(r, r, r)), EdgeVertices = 11, NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                var c = new Vector3d(Math.Max(-a.x, Math.Min(a.x, p.x)), Math.Max(-a.y, Math.Min(a.y, p.y)), Math.Max(-a.z, Math.Min(a.z, p.z)));
                if ((p - c).Length > 0) m.SetVertex(v, c + r * (p - c).Normalized);
            }
            DMesh3 input = new DMesh3(m), plain = new DMesh3(m);
            double target = 0.08 * input.CachedBounds.DiagonalLength;
            CurvatureSizingExample.Run(m, target, 1e-3, walls: true);
            // the same remesh without the fields
            var rem = new Remesher(plain) { MinTriangleQuality = 0 };
            rem.SetTargetEdgeLength(target);
            rem.SetProjectionTarget(MeshProjectionTarget.Auto(input));
            MeshConstraintUtil.PreserveBoundaryAndFeatures(rem, 30);
            rem.ApplySafePreset();
            for (int pass = 0; pass < 10; ++pass) rem.BasicRemeshPass();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(RemeshCertificate.Compute(input, m).Passed);
            // finer than the same remesh without the fields (the round edges are refined, the flat faces keep the target)
            Assert.True(m.TriangleCount > plain.TriangleCount, $"{m.TriangleCount} {plain.TriangleCount}");
        }

        [Fact]
        public void RemeshQualityExample_NeverLowersTheMinAngle_StaysInBand()
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 0.6, 0.3)), NoSharedVertices = false }.Generate().MakeDMesh();
            DMesh3 m = new DMesh3(box);
            RemeshQualityResult r = RemeshQualityExample.Run(m, 0.15);
            Assert.Equal(RemeshQualityStatus.Improved, r.Status);
            Assert.True(r.MinAngleAfter >= r.MinAngleBefore && r.Worst1PercentAfter > r.Worst1PercentBefore, $"{r.Worst1PercentBefore} -> {r.Worst1PercentAfter}");
            Assert.True(r.StartWithinBand && r.ResultWithinBand);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            var hd = new MeshHausdorffDistance(m, box) { Symmetric = false, Tolerance = 0.01 * r.CertifiedBand };
            Assert.True(hd.Compute() && hd.UpperBound <= 1.01 * r.CertifiedBand);
        }

        [Fact]
        public void SimplificationExample_ReducesToCountAndRespectsMaxDeviation()
        {
            DMesh3 mesh = Sphere(1, Vector3d.Zero, 20);
            SimplificationExample.ToTriangleCount(mesh, 500);
            Assert.True(mesh.TriangleCount <= 500);
            Assert.True(mesh.TriangleCount > 400);
            Assert.True(mesh.IsClosed());
            Assert.Equal(0, MeshRepairMetrics.SelfIntersections(mesh));

            DMesh3 original = Sphere(1, Vector3d.Zero, 20);
            DMesh3 reduced = new DMesh3(original);
            SimplificationExample.WithMaxDeviation(reduced, 0.01);
            Assert.True(reduced.TriangleCount < original.TriangleCount / 2);
            var h = new MeshHausdorffDistance(reduced, original) { Symmetric = false, Tolerance = 1e-5 };
            Assert.True(h.Compute());
            Assert.True(h.LowerBound <= 0.01 + 1e-9, $"deviation {h.LowerBound}");
        }

        [Fact]
        public void SmoothingExample_RemovesNoiseAndKeepsBoundary()
        {
            foreach (bool laplacian in new[] { false, true }) {
                DMesh3 mesh = Grid(20, 1);
                var rand = new Random(1);
                foreach (int vid in mesh.VertexIndices().ToArray())
                    if (!mesh.IsBoundaryVertex(vid))
                        mesh.SetVertex(vid, mesh.GetVertex(vid) + new Vector3d(0, 0, 0.02 * (rand.NextDouble() - 0.5)));
                var boundary = mesh.VertexIndices().Where(mesh.IsBoundaryVertex).ToDictionary(v => v, v => mesh.GetVertex(v));
                double before = mesh.VertexIndices().Max(v => Math.Abs(mesh.GetVertex(v).z));

                if (laplacian)
                    Assert.True(SmoothingExample.Laplacian(mesh, 0.01));
                else
                    SmoothingExample.Iterative(mesh);

                double after = mesh.VertexIndices().Max(v => Math.Abs(mesh.GetVertex(v).z));
                Assert.True(after < 0.5 * before, $"laplacian={laplacian}: {before} -> {after}");
                foreach (var kv in boundary)
                    Assert.Equal(kv.Value, mesh.GetVertex(kv.Key));
            }
        }

        // z = height on [x0, x1] x [y0, y1], nx x ny cells, normals up; cells with keep == false are left out
        static DMesh3 SweptCutSheet(double x0, double y0, double x1, double y1, int nx, int ny, double height, Func<double, double, bool> keep = null)
        {
            var m = new DMesh3();
            var id = new Dictionary<(int, int), int>();
            int vertex(int i, int j)
            {
                if (id.TryGetValue((i, j), out int v) == false)
                    id[(i, j)] = v = m.AppendVertex(new Vector3d(x0 + (x1 - x0) * i / nx, y0 + (y1 - y0) * j / ny, height));
                return v;
            }
            for (int i = 0; i < nx; ++i)
                for (int j = 0; j < ny; ++j) {
                    if (keep != null && keep(x0 + (x1 - x0) * (i + 0.5) / nx, y0 + (y1 - y0) * (j + 0.5) / ny) == false)
                        continue;
                    int a = vertex(i, j), b = vertex(i + 1, j), c = vertex(i + 1, j + 1), d = vertex(i, j + 1);
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            return m;
        }

        static DMesh3 SweptCutCube()
        {
            return new TrivialBox3Generator() { Box = new Box3d(new Vector3d(2, 2, 2), new Vector3d(2, 2, 2)), NoSharedVertices = false }.Generate().MakeDMesh();
        }

        static void AssertSweptCut(ExactMeshBoolean op, double volume)
        {
            Assert.NotNull(op);
            Assert.True(op.Status == ExactMeshBoolean.BooleanStatus.Success, op.Status + " " + op.Error);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(op.Result));
            Assert.Equal(volume, Volume(op.Result), 9);
        }

        [Fact]
        public void SheetExtensionExample_ShortRimIsContinued_DeepRimIsDiagnosedAndRefused()
        {
            // the cube [0,4]^3 and the sheet z = 2 (normals up), wider than the cube in y and ending 0.1 short of the face x = 4 (1.3 % of the diagonal)
            SheetExtensionExample.Outcome shortRim = SheetExtensionExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 3.9, 5, 1, 5, 2));
            Assert.Equal(ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece, shortRim.PlainRefusal);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.Success, shortRim.Status);
            Assert.Single(shortRim.Diagnosis.Runs);
            Assert.Equal(4.0, shortRim.Diagnosis.InsideLength, 9);
            Assert.InRange(shortRim.Diagnosis.MaxDepthRelative, 0.0129, 0.0135);
            Assert.True(shortRim.ExtendedSheet.TriangleCount > 2);
            Assert.NotNull(shortRim.Cut);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(shortRim.Cut));
            Assert.Equal(32, Volume(shortRim.Cut), 9);          // the upper half, as the sheet that crosses fully
            // the same sheet ending in the middle of the cube is too deep (50 % of the diagonal): diagnosed, not extended, nothing cut
            SheetExtensionExample.Outcome deep = SheetExtensionExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 2, 5, 1, 1, 2));
            Assert.Equal(ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece, deep.PlainRefusal);
            Assert.True(deep.Diagnosis.Runs[0].NoExitWithinLimit);
            Assert.True(deep.Diagnosis.MaxDepthRelative > 0.2);
            Assert.Null(deep.ExtendedSheet);
            Assert.Null(deep.Cut);
            // a sheet that cuts as it is is cut as it is
            SheetExtensionExample.Outcome plain = SheetExtensionExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 5, 5, 1, 1, 2));
            Assert.Equal(ExactMeshBoolean.SheetRefusal.None, plain.PlainRefusal);
            Assert.Null(plain.Diagnosis);
            Assert.Equal(32, Volume(plain.Cut), 9);
        }

        [Fact]
        public void SheetExtensionExample_InThePipeline_ContinuesAShortStatedSheet_AndReportsIt()
        {
            SolidBooleanPipeline p = SheetExtensionExample.RunInPipeline(SweptCutCube(), SweptCutSheet(-1, -1, 3.9, 5, 1, 5, 2));
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, p.Status);
            Assert.Equal(SolidBooleanResultKind.Solid, p.Report.ResultKind);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(p.Result));
            Assert.Equal(32, Volume(p.Result), 9);
            SolidBooleanSheetExtension e = Assert.Single(p.Report.SheetExtensions);
            Assert.True(e.Applied);
            Assert.True(e.InResult);
            Assert.True(e.AddedArea > 0);
            Assert.Equal("SheetExtension", Assert.Single(p.Report.Route).Name);
            // too deep: refused as without the option
            SolidBooleanPipeline deep = SheetExtensionExample.RunInPipeline(SweptCutCube(), SweptCutSheet(-1, -1, 2, 5, 1, 1, 2));
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.BooleanFailed, deep.Status);
            Assert.Equal(MeshSheetExtension.ExtensionStatus.DepthAboveLimit, Assert.Single(deep.Report.SheetExtensions).Status);
        }

        [Fact]
        public void SweptCutExample_FullCrossing_Step_Pillar_AndPocket()
        {
            Vector3d down = -Vector3d.AxisZ;
            // a sheet that crosses fully: the lower half is removed, the upper half stays (not the mirror image)
            ExactMeshBoolean half = SweptCutExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 5, 5, 1, 1, 1), down);
            AssertSweptCut(half, 48);
            Assert.All(half.Result.VertexIndices(), v => Assert.True(half.Result.GetVertex(v).z >= 1));
            AssertSweptCut(SweptCutExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 5, 5, 1, 1, 2), down), 32);     // the guide's first row
            // a sheet that ends inside (x up to 2): a step
            AssertSweptCut(SweptCutExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 2, 5, 1, 1, 2), down), 48);
            // a sheet with a hole [1,3]^2 inside the cube: a pillar under the hole stays
            ExactMeshBoolean pillar = SweptCutExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 5, 5, 6, 6, 2, (x, y) => !(x > 1 && x < 3 && y > 1 && y < 3)), down);
            AssertSweptCut(pillar, 40);
            // a disc wholly inside: a blind pocket from the bottom
            AssertSweptCut(SweptCutExample.Run(SweptCutCube(), SweptCutSheet(1, 1, 3, 3, 1, 1, 2), down), 56);
            // the inputs are not modified
            DMesh3 cube = SweptCutCube(), sheet = SweptCutSheet(-1, -1, 5, 5, 1, 1, 2);
            SweptCutExample.Run(cube, sheet, down);
            Assert.Equal(12, cube.TriangleCount);
            Assert.Equal(2, sheet.TriangleCount);
        }

        [Fact]
        public void SweptCutExample_ASheetThatDoesNotFaceAwayFromTheDirection_IsRefused()
        {
            DMesh3 sheet = SweptCutSheet(-1, -1, 5, 5, 1, 1, 2);
            Assert.Null(SweptCutExample.Run(SweptCutCube(), sheet, Vector3d.AxisZ));        // the direction of the normals
            Assert.Null(SweptCutExample.Run(SweptCutCube(), sheet, Vector3d.AxisX));        // parallel to the sheet
            // one triangle flipped
            var flipped = new DMesh3(sheet);
            flipped.ReverseTriOrientation(0);
            Assert.Null(SweptCutExample.Run(SweptCutCube(), flipped, -Vector3d.AxisZ));
            // an oblique direction is fine: the tool leans, the cut is the same where the sheet crosses fully
            AssertSweptCut(SweptCutExample.Run(SweptCutCube(), SweptCutSheet(-8, -8, 12, 12, 1, 1, 2), new Vector3d(1, 0, -1)), 32);
        }

        [Fact]
        public void SweptCutExample_StackedParts_AreVisibleInSelfIntersectingPairs()
        {
            // z = 1 everywhere and a second part z = 3 over [1,3]^2: both face away, their prisms overlap
            DMesh3 sheet = SweptCutSheet(-1, -1, 5, 5, 1, 1, 1);
            MeshEditor.Append(sheet, SweptCutSheet(1, 1, 3, 3, 1, 1, 3));
            ExactMeshBoolean op = SweptCutExample.Run(SweptCutCube(), sheet, -Vector3d.AxisZ);
            Assert.True(op.SelfIntersectingPairs > 0);
            AssertSweptCut(op, 64 - 16 - 8);        // the union of the two prisms
            // a single sheet: none
            Assert.Equal(0, SweptCutExample.Run(SweptCutCube(), SweptCutSheet(-1, -1, 5, 5, 1, 1, 1), -Vector3d.AxisZ).SelfIntersectingPairs);
        }

        [Fact]
        public void SweptCutExample_Invariance_OverSimilarities()
        {
            DMesh3 cube = SweptCutCube(), sheet = SweptCutSheet(-1, -1, 2, 5, 3, 3, 2);
            ExactMeshBoolean r0 = SweptCutExample.Run(cube, sheet, -Vector3d.AxisZ);
            AssertSweptCut(r0, 48);
            foreach (Similarity s in Similarity.All()) {
                ExactMeshBoolean r = SweptCutExample.Run(Invariance.Transformed(cube, s), Invariance.Transformed(sheet, s), s.ApplyDirection(-Vector3d.AxisZ));
                Assert.True(r != null && r.Status == ExactMeshBoolean.BooleanStatus.Success, s.Name);
                Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(r.Result));
                if (s.IsExact)
                    Assert.Equal("", Invariance.Difference(Invariance.Transformed(r0.Result, s), r.Result));
                else {
                    double expected = 48 * s.Scale * s.Scale * s.Scale;
                    Assert.True(Math.Abs(Volume(r.Result) - expected) <= 1e-6 * expected, s.Name + ": the volume " + Volume(r.Result) + " of " + expected);
                }
            }
        }

        [Fact]
        public void PlaneCutExample_CutsAndCaps()
        {
            DMesh3 mesh = Sphere(1, Vector3d.Zero);
            MeshPlaneCut cut = PlaneCutExample.Run(mesh, Vector3d.Zero, Vector3d.AxisZ);
            Assert.Single(cut.CutLoops);
            Assert.False(cut.CutLoopsFailed);
            Assert.All(mesh.VertexIndices(), v => Assert.True(mesh.GetVertex(v).z < 1e-8));   // +Z side removed
            Assert.True(mesh.IsClosed());
            Assert.InRange(Volume(mesh), 0.95 * 2.0 / 3 * Math.PI, 1.0 * 2.0 / 3 * Math.PI);  // half sphere
        }

        [Fact]
        public void SolidPlaneCutExample_GivesTwoSolids()
        {
            DMesh3 sphere = Sphere(1, Vector3d.Zero);
            SolidPlaneCut cut = SolidPlaneCutExample.Run(sphere, new Vector3d(0, 0, 0.3), Vector3d.AxisZ);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Kept));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cut.Removed));
            Assert.True(Volume(cut.Kept) > Volume(cut.Removed));
            Assert.Equal(Volume(sphere), Volume(cut.Kept) + Volume(cut.Removed), 6);
            sphere.RemoveTriangle(0);
            Assert.Throws<InvalidOperationException>(() => SolidPlaneCutExample.Run(sphere, Vector3d.Zero, Vector3d.AxisZ));
        }

        // #3922: the pieces of oblique planes fit bit for bit, and their exact union is the solid without a wall inside
        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void CutSolidByPlanesExample_ThePiecesFitAndJoinAgain(string frame)
        {
            Similarity s = Similarity.ByName(frame);
            DMesh3 solid = Invariance.Transformed(Torus(2, 0.7, 20, 10), s);
            Vector3d[] origins = new[] { new Vector3d(0.1, 0.05, 0.02), new Vector3d(-0.2, 0.3, 0.1), new Vector3d(0.3, -0.4, 0.05) }.Select(s.Apply).ToArray();
            Vector3d[] normals = new[] { new Vector3d(1, 0.3, 0.2), new Vector3d(-0.2, 1, 0.4), new Vector3d(0.3, 0.8, -0.3) }.Select(n => s.ApplyDirection(n.Normalized)).ToArray();

            // the second plane cuts the part below the first one, the third plane the part above
            List<DMesh3> tree = CutSolidByPlanesExample.Run(solid, origins, normals, above => above[0] ? (above[2] ? 1 : 2) : (above[1] ? 3 : 4));
            Assert.Equal(4, tree.Count);
            List<DMesh3> all = CutSolidByPlanesExample.Run(solid, origins, normals);
            Assert.InRange(all.Count, 5, 8);
            foreach (List<DMesh3> pieces in new[] { tree, all }) {
                Assert.All(pieces, p => Assert.Equal("", MeshRobustRepair.NotCleanReason(p)));
                Assert.Equal(1, pieces.Sum(Volume) / Volume(solid), 6);

                // a triangle that no other piece has reversed, bit for bit, is on the surface of the solid
                var reversed = new HashSet<(Vector3d, Vector3d, Vector3d)>();
                foreach (DMesh3 p in pieces)
                    foreach (int tid in p.TriangleIndices())
                        for (int j = 0; j < 3; ++j)
                            reversed.Add((p.GetTriVertex(tid, j), p.GetTriVertex(tid, (j + 2) % 3), p.GetTriVertex(tid, (j + 1) % 3)));
                double outside = pieces.Sum(p => p.TriangleIndices().Where(t => !reversed.Contains((p.GetTriVertex(t, 0), p.GetTriVertex(t, 1), p.GetTriVertex(t, 2)))).Sum(p.GetTriArea));
                Assert.Equal(1, outside / solid.TriangleIndices().Sum(solid.GetTriArea), 5);

                var union = new ExactMeshBoolean(pieces.ToArray(), ExactMeshBoolean.Operations.Union);
                Assert.True(union.Compute(), union.Error);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(union.Result));
                Assert.Equal(1, union.Result.TriangleIndices().Sum(union.Result.GetTriArea) / solid.TriangleIndices().Sum(solid.GetTriArea), 5);
            }
        }

        // each plane alone: piece 1 is below it, piece 2 above it, also for a plane that misses the solid
        [Fact]
        public void CutSolidByPlanesExample_ThePiecesAreOnTheirSidesOfThePlanes()
        {
            DMesh3 solid = Torus(2, 0.7, 20, 10);
            Vector3d[] origins = { new Vector3d(0.1, 0.05, 0.02), new Vector3d(-0.2, 30, 0.1), new Vector3d(-1.7, 1.6, 0.3), new Vector3d(500, 0, 0), new Vector3d(-500, 0, 0) };
            Vector3d[] normals = { new Vector3d(1, 0.3, 0.2).Normalized, Vector3d.AxisX, new Vector3d(-0.3, -0.8, 0.3).Normalized, Vector3d.AxisX, Vector3d.AxisX };
            for (int i = 0; i < origins.Length; ++i) {
                double[] volumes = new double[2];
                foreach (int side in new[] { 0, 1 }) {
                    List<DMesh3> only = CutSolidByPlanesExample.Run(solid, origins, normals, above => above[i] == (side == 1) ? 1 : 0);
                    foreach (DMesh3 piece in only) {
                        Assert.All(piece.Vertices(), v => Assert.True((side == 1 ? 1 : -1) * (v - origins[i]).Dot(normals[i]) > -1e-9));
                        volumes[side] += Volume(piece);
                    }
                }
                Assert.Equal(Volume(solid), volumes[0] + volumes[1], 6);
                if (i < 3)
                    Assert.True(Math.Min(volumes[0], volumes[1]) > 0.1);
                else
                    Assert.Equal(0, volumes[i == 3 ? 1 : 0]);
            }
        }

        // normals of any length, and a plane across an axis given by its height alone, far from the origin of the coordinates
        [Fact]
        public void CutSolidByPlanesExample_TakesAnyNormalAndAHeightAlone()
        {
            var center = new Vector3d(632000.5, 5712000.5, 100.5);
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(center, new Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = false }.Generate().MakeDMesh();
            foreach (double length in new[] { 1, 1e-200, 1e200, 7.0 }) {
                List<DMesh3> pieces = CutSolidByPlanesExample.Run(box, new[] { new Vector3d(center.x, 0, 0) }, new[] { new Vector3d(length, 0, 0) });
                Assert.Equal(2, pieces.Count);
                Assert.Equal(center.x, pieces[0].CachedBounds.Max.x, 8);
                Assert.Equal(center.x, pieces[1].CachedBounds.Min.x, 8);
            }
        }

        [Fact]
        public void CutSolidByPlanesExample_RefusesWhatIsNoPlaneOrNoSolid()
        {
            DMesh3 solid = Torus(2, 0.7, 20, 10);
            void Refused<T>(DMesh3 mesh, Vector3d origin, Vector3d normal) where T : Exception
            {
                Assert.Throws<T>(() => CutSolidByPlanesExample.Run(mesh, new[] { origin }, new[] { normal }));
            }
            foreach (Vector3d normal in new[] { Vector3d.Zero, new Vector3d(double.NaN, 0, 1), new Vector3d(0, 0, double.PositiveInfinity) })
                Refused<ArgumentException>(solid, Vector3d.Zero, normal);
            Refused<ArgumentException>(solid, new Vector3d(0, double.PositiveInfinity, 0), Vector3d.AxisZ);
            Refused<ArgumentException>(solid, new Vector3d(1e15, 0, 0), Vector3d.AxisZ);
            Refused<ArgumentException>(new DMesh3(), Vector3d.Zero, Vector3d.AxisZ);
            // (three planes through one point inside, whose pieces are not clean after the rounding)
            DMesh3 box = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.5, 0.5, 0.5), new Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = false }.Generate().MakeDMesh();
            Vector3d inside = new Vector3d(0.5, 0.5, 0.5);
            Assert.Throws<InvalidOperationException>(() => CutSolidByPlanesExample.Run(box, new[] { inside, inside, inside },
                new[] { new Vector3d(1, 0.3, 0.2), new Vector3d(-0.2, 1, 0.4), new Vector3d(0.1, -0.3, 1) }, w => w[0] ^ w[1] ^ w[2] ? 1 : 2));
            var inward = new DMesh3(solid);
            inward.ReverseOrientation();
            Refused<ArgumentException>(inward, Vector3d.Zero, Vector3d.AxisZ);
            solid.RemoveTriangle(0);
            Refused<InvalidOperationException>(solid, Vector3d.Zero, Vector3d.AxisZ);
        }

        static DMesh3 Torus(double R, double r, int nu, int nv)
        {
            var mesh = new DMesh3();
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    double u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv;
                    mesh.AppendVertex(new Vector3d((R + r * Math.Cos(v)) * Math.Cos(u), (R + r * Math.Cos(v)) * Math.Sin(u), r * Math.Sin(v)));
                }
            for (int i = 0; i < nu; ++i)
                for (int j = 0; j < nv; ++j) {
                    int a = i * nv + j, b = ((i + 1) % nu) * nv + j, c = ((i + 1) % nu) * nv + (j + 1) % nv, d = i * nv + (j + 1) % nv;
                    mesh.AppendTriangle(a, b, c);
                    mesh.AppendTriangle(a, c, d);
                }
            return mesh;
        }

        [Fact]
        public void UVAtlasExample_TorusAtlas_DiscCut_CubeCones()
        {
            // the atlas of a torus: overlap-free (exact test), charts within the limits, UVs in the unit square
            DMesh3 torus = Torus(2, 0.7, 48, 20);
            UVAtlasGenerator atlas = UVAtlasExample.Run(torus);
            Assert.Equal(UVAtlasStatus.Success, atlas.Status);
            Assert.Equal(torus.TriangleCount, atlas.AtlasMesh.TriangleCount);
            Assert.True(atlas.AtlasMesh.HasVertexUVs);
            Assert.True(UVOverlap.Compute(atlas.AtlasMesh).IsInjective);
            Assert.True(atlas.Distortion.MeanAreaDistortion < 0.25);
            Assert.True(MeshDiscCut.IsDiscs(atlas.AtlasMesh, out string why), why);
            foreach (int v in atlas.AtlasMesh.VertexIndices()) {
                Vector2f uv = atlas.AtlasMesh.GetVertexUV(v);
                Assert.InRange(uv.x, 0, 1);
                Assert.InRange(uv.y, 0, 1);
            }

            // the torus cut into one disc: Euler characteristic 1, one boundary loop
            DMesh3 disc;
            ParameterizationResult r = UVAtlasExample.CutAndFlatten(torus, out disc);
            Assert.True(r.Succeeded, r.Error);
            Assert.Equal(1, disc.VertexCount - disc.EdgeCount + disc.TriangleCount);
            Assert.Equal(1, new MeshBoundaryLoops(disc).Count);

            // the cube: eight cones at the corners, unfolded without distortion
            DMesh3 cube = new GridBox3Generator() { EdgeVertices = 5 }.Generate().MakeDMesh();
            ConeFlattening cones = UVAtlasExample.Cones(cube);
            Assert.True(cones.Result.Succeeded, cones.Result.Error);
            Assert.Equal(8, cones.ConeVertices.Count);
            Assert.True(cones.Result.Distortion.MaxAreaDistortion < 1e-6);
            Assert.True(UVOverlap.Compute(cones.CutMesh, cones.Result.UV).IsInjective);
        }

        [Fact]
        public void MeasurementsExample_MeasuresBoxAndTorusGenus()
        {
            MeasurementsExample.Result box = MeasurementsExample.Run(MeshConstructionExample.Box());
            Assert.Equal(8.0, box.Volume, 9);
            Assert.Equal(24.0, box.Area, 9);
            Assert.Equal(new Vector3d(-1, -1, -1), box.Bounds.Min);
            Assert.Equal(new Vector3d(1, 1, 1), box.Bounds.Max);
            Assert.Equal(0.5, box.MinEdge, 9);
            Assert.Equal(0, box.Genus);

            DMesh3 open = Grid(2, 1);
            Assert.Equal(-1, MeasurementsExample.Run(open).Genus);
        }

        [Fact]
        public void SpatialQueriesExample_NearestRayInside()
        {
            DMesh3 sphere = Sphere(1, Vector3d.Zero, 20);
            SpatialQueriesExample.Result r = SpatialQueriesExample.Run(sphere, new Vector3d(3, 0, 0));
            Assert.Equal(2.0, r.Distance, 2);
            Assert.True(r.NearestPoint.Distance(new Vector3d(1, 0, 0)) < 0.01);
            Assert.True(r.RayHit.Distance(new Vector3d(1, 0, 0)) < 0.01);
            Assert.True(r.CenterInside);
            Assert.False(r.FarPointInside);
            Assert.Equal(1.0, r.CenterWinding, 6);

            // the winding number still says "inside" for a mesh with a hole
            DMesh3 open = Sphere(1, Vector3d.Zero, 20);
            open.RemoveTriangle(open.TriangleIndices().First());
            Assert.InRange(SpatialQueriesExample.Run(open, new Vector3d(3, 0, 0)).CenterWinding, 0.95, 1.0);
        }

        [Fact]
        public void PointQueriesExample_FindsNearest()
        {
            var points = new List<Vector3d> { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 2, 0) };
            Assert.Equal(1, PointQueriesExample.NearestInRadius(points, new Vector3d(0.9, 0.1, 0), 0.5));
            Assert.Equal(-1, PointQueriesExample.NearestInRadius(points, new Vector3d(5, 5, 5), 0.5));

            DMesh3 box = MeshConstructionExample.Box();
            int vid = PointQueriesExample.NearestVertex(box, new Vector3d(1.2, 1.1, 1.3));
            Assert.Equal(new Vector3d(1, 1, 1), box.GetVertex(vid));
        }

        [Fact]
        public void OffsetSurfaceExample_OffsetsSphere()
        {
            DMesh3 sphere = Sphere(1, Vector3d.Zero, 20);
            DMesh3 offset = OffsetSurfaceExample.Run(sphere, 0.25, 0.05);
            Assert.True(offset.IsClosed());
            Assert.All(offset.VertexIndices(), v => Assert.InRange(offset.GetVertex(v).Length, 1.25 - 0.03, 1.25 + 0.03));
            Assert.True(Volume(offset) > 0);

            DMesh3 inset = OffsetSurfaceExample.Run(sphere, -0.25, 0.05);
            Assert.All(inset.VertexIndices(), v => Assert.InRange(inset.GetVertex(v).Length, 0.75 - 0.03, 0.75 + 0.03));
        }

        [Fact]
        public void DistancesExample_HausdorffAndGeodesic()
        {
            double lower, upper;
            Assert.True(DistancesExample.Hausdorff(Sphere(1, Vector3d.Zero), Sphere(1.5, Vector3d.Zero), out lower, out upper));
            Assert.True(lower <= upper && upper - lower <= 1e-4 + 1e-12);
            Assert.InRange(lower, 0.49, 0.51);       // concentric spheres: about r2 - r1

            DMesh3 plane = Grid(40, 10);
            int source = 20 * 41 + 20;                // center vertex (5,5,0); near an open boundary the heat method is less accurate
            Vector3d c = plane.GetVertex(source);
            List<Vector3d> path;
            double[] d = DistancesExample.Geodesic(plane, source, out path);
            Assert.NotNull(d);
            Assert.Equal(0, d[source], 9);
            // on a plane the geodesic distance is the euclidean one: about 2% plus half the mean edge length,
            // near the open boundary 2% plus one mean edge length
            double h = AverageEdgeLength(plane);
            foreach (int vid in plane.VertexIndices()) {
                Vector3d p = plane.GetVertex(vid);
                bool nearBoundary = Math.Min(Math.Min(p.x, p.y), Math.Min(10 - p.x, 10 - p.y)) < 1;
                double exact = p.Distance(c);
                Assert.True(Math.Abs(d[vid] - exact) < 0.02 * exact + (nearBoundary ? h : 0.5 * h), $"{p}: {d[vid]} vs {exact}");
            }
            Assert.True(path.Count >= 2);
            Assert.True(path[path.Count - 1].Distance(c) < 1e-9);    // the path ends at the source vertex
            Assert.InRange(path[0].Distance(c), 7.0, 7.08);          // and starts at the farthest vertex, a corner
        }

        [Fact]
        public void IntrinsicTriangulationExample_RefinedLaplacianGeodesicAndOverlay()
        {
            // 169 degree triangles, boundary edges opposite them
            DMesh3 mesh = IntrinsicGeodesicsTests.ObtusePlane(10, 100, 1.0, 0.05);
            IntrinsicTriangulation T;
            IntrinsicRefinementResult result;
            SymmetricSparseMatrix L = IntrinsicTriangulationExample.RefinedLaplacian(mesh, out T, out result);
            Assert.Equal(IntrinsicRefinementStatus.Success, result.Status);
            Assert.True(T.VertexCount > mesh.VertexCount);
            foreach (var kv in L.NonZeros())
                if (kv.Key.a != kv.Key.b) Assert.True(kv.Value <= 1e-9);     // no negative cotan weights

            int source = IntrinsicGeodesicsTests.NearestVertex(mesh, new Vector3d(5, 2.5, 0));
            Vector3d c = mesh.GetVertex(source);
            double[] d = IntrinsicTriangulationExample.RefinedGeodesic(mesh, source, out result);
            Assert.Equal(IntrinsicRefinementStatus.Success, result.Status);
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = mesh.GetVertex(vid);
                if (p.x >= 1 && p.x <= 9) Assert.True(Math.Abs(d[vid] - p.Distance(c)) < 0.15, $"{p}: {d[vid]}");
            }

            CommonSubdivisionStatus status;
            DMesh3 overlay = IntrinsicTriangulationExample.CommonSubdivision(T, out status);
            Assert.Equal(CommonSubdivisionStatus.Success, status);
            Assert.Equal(MeshMeasurements.AreaT(mesh, mesh.TriangleIndices()), MeshMeasurements.AreaT(overlay, overlay.TriangleIndices()), 9);

            // from integer coordinates: flips and boundary splits only
            DMesh3 exact = IntrinsicTriangulationExample.DelaunayCommonSubdivision(mesh, out status);
            Assert.Equal(CommonSubdivisionStatus.Success, status);
            Assert.True(exact.TriangleCount > mesh.TriangleCount);
            Assert.Equal(MeshMeasurements.AreaT(mesh, mesh.TriangleIndices()), MeshMeasurements.AreaT(exact, exact.TriangleIndices()), 9);
        }

        [Fact]
        public void IntrinsicTriangulationExample_GeodesicPathIsStraightOnAPlane()
        {
            // on a plane of 169 degree triangles the geodesic is the straight segment
            DMesh3 mesh = IntrinsicGeodesicsTests.ObtusePlane(10, 100, 1.0, 0.05);
            int a = IntrinsicGeodesicsTests.NearestVertex(mesh, new Vector3d(1, 0.5, 0));
            int b = IntrinsicGeodesicsTests.NearestVertex(mesh, new Vector3d(9, 4.5, 0));
            double length;
            List<Vector3d> path = IntrinsicTriangulationExample.GeodesicPath(mesh, a, b, out length);
            Assert.NotNull(path);
            Vector3d pa = mesh.GetVertex(a), pb = mesh.GetVertex(b);
            Assert.True(Math.Abs(length - pa.Distance(pb)) < 1e-9, $"{length} vs {pa.Distance(pb)}");
            var line = new Segment3d(pa, pb);
            foreach (Vector3d p in path) Assert.True(line.DistanceSquared(p) < 1e-18);
        }

        [Fact]
        public void AlphaWrapExample_WrapsOpenSoupAndKeepsPassageOpen()
        {
            MeshAlphaWrap.WrapStatus status;
            DMesh3 wrapped = AlphaWrapExample.WrapOpenSoup(out status);
            Assert.Equal(MeshAlphaWrap.WrapStatus.Success, status);
            Assert.NotNull(wrapped);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(wrapped));
            Assert.True(Volume(wrapped) > 0);

            PassageWrap pw = AlphaWrapExample.WrapWithOpenPassage();
            Assert.Equal(PassageWrap.PassageStatus.Success, pw.Status);
            Assert.True(pw.AllPassed);
            Assert.NotNull(pw.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(pw.Result));
            Assert.Single(pw.PinResults);
            Assert.True(pw.PinResults[0].ClearanceLow >= 0.35);
        }

        [Fact]
        public void AlphaWrapExample_WrapAndFit_FollowsTheInnerCorner()
        {
            MeshAlphaWrap.FitToInputReport report = AlphaWrapExample.WrapAndFit(out DMesh3 input, out DMesh3 result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result));
            Assert.False(report.KeptPlainWrap);
            Assert.True(report.FittedMeanDistance < 0.1 * report.WrapMeanDistance);
            double v = MeshMeasurements.VolumeArea(input, input.TriangleIndices(), input.GetVertex).x;
            Assert.Equal(12, v, 9);
            Assert.InRange(MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x, 0.995 * v, 1.005 * v);
        }

        [Fact]
        public void SolidBooleanPipelineExample_CutsWithAnOpenSheet()
        {
            SolidBooleanPipeline pipeline = SolidBooleanPipelineExample.CutWithAnOpenSheet();
            Assert.True(pipeline.Status == SolidBooleanPipeline.PipelineStatus.Success, pipeline.Status + " " + pipeline.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(pipeline.Result));
            Assert.Equal(0.5, MeshMeasurements.VolumeArea(pipeline.Result, pipeline.Result.TriangleIndices(), pipeline.Result.GetVertex).x, 12);
            Assert.Single(pipeline.Report.Route);
            Assert.Equal("SheetRole", pipeline.Report.Route[0].Name);
        }

        [Fact]
        public void SolidBooleanPipelineExample_CutsWithAFlushSheetOnTheGrid()
        {
            SolidBooleanPipeline pipeline = SolidBooleanPipelineExample.CutWithAFlushSheetOnTheGrid();
            Assert.True(pipeline.Status == SolidBooleanPipeline.PipelineStatus.Success, pipeline.Status + " " + pipeline.Error);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(pipeline.Result));
            Assert.True(pipeline.Result.IsClosed());
            Assert.Equal(0.5, MeshMeasurements.VolumeArea(pipeline.Result, pipeline.Result.TriangleIndices(), pipeline.Result.GetVertex).x, 12);
            Assert.Equal(new[] { "SheetRole", "Grid", "SheetRole" }, pipeline.Report.Route.Select(s => s.Name).ToArray());
            Assert.Equal(1.0 / (1L << 40), pipeline.Report.Route[1].Grid);
        }

        [Fact]
        public void SolidBooleanPipelineExample_RefusesAnInventedLid()
        {
            SolidBooleanPipeline pipeline = SolidBooleanPipelineExample.RefuseAnInventedLid();
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.VerificationFailed, pipeline.Status);
            Assert.Null(pipeline.Result);
            Assert.Contains("NoInventedSurface", pipeline.Error);
            Assert.Equal(1.0 / 30, pipeline.Report.InventedSurfaceShare, 12);
            Assert.Equal("Verification", pipeline.Report.Route[pipeline.Report.Route.Count - 1].Name);
            Assert.Equal(0.0, pipeline.Report.RoundingVolumeChange);
        }

        [Fact]
        public void SolidBooleanPipelineExample_ReadsTheResultKind()
        {
            DMesh3 a = new GridBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.5, 0.5)), EdgeVertices = 6 }.Generate().MakeDMesh();
            Func<double, DMesh3> b = into => new GridBox3Generator() { Box = new Box3d(new Vector3d(0.85 - into, 0.1, 0.2), new Vector3d(0.35, 0.3, 0.3)), EdgeVertices = 6 }.Generate().MakeDMesh();
            var I = ExactMeshBoolean.Operations.Intersection;
            Assert.Equal("empty: the exact result is empty", SolidBooleanPipelineExample.ReadTheResultKind(new SolidBooleanPipeline(a, b(0), I)));
            string removed = SolidBooleanPipelineExample.ReadTheResultKind(new SolidBooleanPipeline(a, b(1e-12), I));
            Assert.StartsWith("empty after the rounding removed 1 component(s) of volume ", removed);
            // a union of a box with a second input that overlaps itself: a clean solid, and the input is named
            DMesh3 twice = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            MeshEditor.Append(twice, new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.8, 0, 0), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh());
            Assert.Equal("a clean solid; input(s) 1 overlap themselves or are inside out",
                SolidBooleanPipelineExample.ReadTheResultKind(new SolidBooleanPipeline(new DMesh3(a), twice, ExactMeshBoolean.Operations.Union)));
            // a failed run says why and has no kind
            DMesh3 open = new TrivialBox3Generator() { Box = new Box3d(new Vector3d(0.5, 0, 0), new Vector3d(0.5, 0.5, 0.5)) }.Generate().MakeDMesh();
            open.RemoveTriangle(0);
            var failing = new SolidBooleanPipeline(a, open, ExactMeshBoolean.Operations.Union) { RepairOnRefusal = false };
            Assert.StartsWith("OpenInput: ", SolidBooleanPipelineExample.ReadTheResultKind(failing));
            Assert.Equal(SolidBooleanResultKind.None, failing.Report.ResultKind);
        }

        [Fact]
        public void SolidBooleanPipelineExample_UnionsAndImprintsCleanly()
        {
            SolidBooleanPipeline pipeline = SolidBooleanPipelineExample.UnionAndReduce();
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipeline.Status);
            Assert.NotNull(pipeline.Result);
            Assert.Equal("", pipeline.Report.NotCleanReason);
            Assert.True(pipeline.Result.TriangleCount < pipeline.Report.BooleanTriangles);
            // two 2x2x2 cubes (volume 8 each) shifted by 0.8 along X -> overlap 1.2x2x2 = 4.8 -> union 11.2
            Assert.Equal(11.2, Volume(pipeline.Result), 3);

            ExactMeshImprint imprint = SolidBooleanPipelineExample.ImprintBox();
            Assert.Equal(ExactMeshImprint.ImprintStatus.Success, imprint.Status);
            Assert.True(imprint.RoundingClean);
            Assert.NotNull(imprint.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(imprint.Result));
            Assert.NotEmpty(imprint.CurveEdges);
            Assert.Equal(8.0, Volume(imprint.Result), 9);
        }

        [Fact]
        public void SolidBooleanDiagnoseExample_DiagnosesAndRemediates()
        {
            var (diag, repaired) = SolidBooleanDiagnoseExample.DiagnoseAndRepairOpenInput();
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, diag.Status);
            Assert.Null(diag.Result);
            Assert.Equal(2, diag.Report.InputDiagnostics.Count);
            Assert.True(diag.Report.InputDiagnostics[0].Closed);
            Assert.False(diag.Report.InputDiagnostics[1].Closed);
            Assert.Equal(4, diag.Report.InputDiagnostics[1].BoundaryEdgeCount);
            Assert.Equal(1, diag.Report.InputDiagnostics[1].BoundaryLoopCount);
            Assert.Contains(diag.Report.Remediations, r => r.ActionId == "set_input_repair_auto"
                && r.Risk == RemediationRiskClass.IntentDependent
                && r.RequiresIntentConfirmation
                && r.TargetInput == 1);

            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, repaired.Status);
            Assert.NotNull(repaired.Result);
            Assert.True(repaired.Result.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(repaired.Result));
            Assert.Equal(12.0, Volume(repaired.Result), 9);

            SolidBooleanPipeline nanRefusal = SolidBooleanDiagnoseExample.RefuseNonFiniteVertex();
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.InvalidInput, nanRefusal.Status);
            Assert.Null(nanRefusal.Result);
            Assert.Contains(nanRefusal.Report.Remediations, r => r.ActionId == "fix_non_finite_coordinates"
                && r.Risk == RemediationRiskClass.InspectOnly
                && r.TargetInput == 1);
        }

        [Fact]
        public void TetMeshExample_BuildsValidTetMeshWithMarkersAndGmshExport()
        {
            TetMeshMarkers markers;
            string mshText;
            MeshTetrahedralization tet = TetMeshExample.Run(out markers, out mshText);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tet.Status);
            Assert.NotNull(tet.Result);
            Assert.True(tet.Result.Tets.Count > 0);
            Assert.Null(TetMeshQuality.NotValidReason(tet.Result));
            Assert.NotNull(markers);
            Assert.Equal(1, markers.RegionCount);
            Assert.Contains("$MeshFormat", mshText);
            Assert.Contains("$Elements", mshText);
        }

        [Fact]
        public void TetKeepSurfaceExample_FillsThePlateItself()
        {
            TetMesh3 tets = TetKeepSurfaceExample.Run(out double drift);
            Assert.NotNull(tets);
            Assert.Null(TetMeshQuality.NotValidReason(tets));
            Assert.InRange(System.Math.Abs(drift), 0, 1e-12);
        }

        [Fact]
        public void TetSurfaceToleranceExample_FillsTheBallWithinTheTolerance()
        {
            TetMesh3 tets = TetSurfaceToleranceExample.Run(out bool usedFallback);
            Assert.NotNull(tets); Assert.False(usedFallback);
            Assert.Null(TetMeshQuality.NotValidReason(tets));
            Assert.InRange(tets.Tets.Count, 1, 5000);
        }

        [Fact]
        public void EnvelopeTetExample_FillsTheBallAndLeavesTheHollowEmpty()
        {
            TetMesh3 tets = EnvelopeTetExample.Run(out string why);
            Assert.True(tets != null, why);
            Assert.Null(TetMeshQuality.NotValidReason(tets));
            // (a ball of radius 10 less one of radius 6: 3284; the meshes have a little less)
            double volume = 0; foreach (Index4i t in tets.Tets) volume += System.Math.Abs((tets.Vertices[t.b] - tets.Vertices[t.a]).Dot((tets.Vertices[t.c] - tets.Vertices[t.a]).Cross(tets.Vertices[t.d] - tets.Vertices[t.a]))) / 6;
            Assert.InRange(volume, 3000, 3300);
            Assert.InRange(tets.Tets.Count, 1, 10000);
        }

        [Fact]
        public void VolumetricUntanglerExample_UntanglesTangledTetGrid()
        {
            VolumetricUntangleResult res = VolumetricUntanglerExample.Run();
            Assert.True(res.Ok, res.Error);
            Assert.True(res.InitialInvalidElements > 0);
            Assert.Equal(0, res.FinalInvalidElements);
            Assert.NotNull(res.TetMesh);
            Assert.Null(TetMeshQuality.NotValidReason(res.TetMesh));
        }

        [Fact]
        public void TetMeshSizeControlExample_BuildsValidSizedTetMeshes()
        {
            MeshTetrahedralization curvatureWithBoundary, targeted;
            TetMeshSizeControlExample.Run(out curvatureWithBoundary, out targeted);

            Assert.Equal(MeshTetrahedralization.TetStatus.Success, curvatureWithBoundary.Status);
            Assert.NotNull(curvatureWithBoundary.Result);
            Assert.Null(TetMeshQuality.NotValidReason(curvatureWithBoundary.Result));
            Assert.True(curvatureWithBoundary.Targets.MinDihedralMet);
            Assert.True(curvatureWithBoundary.Counts["boundary_size_fine_samples"] > 0);

            Assert.Equal(MeshTetrahedralization.TetStatus.Success, targeted.Status);
            Assert.NotNull(targeted.Result);
            Assert.Null(TetMeshQuality.NotValidReason(targeted.Result));
            Assert.True(targeted.Targets.MinDihedralMet);
            Assert.InRange(targeted.Result.Tets.Count, 1000, 4000);
        }

        [Fact]
        public void QuadRemeshExample_ProducesClosedQuadDominantPolyMeshAndRoundTripsObj()
        {
            DPolyMesh roundTripped;
            QuadRemesher qr = QuadRemeshExample.Run(out roundTripped);
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.NotNull(qr.Result);
            Assert.True(qr.Result.FaceCount > 0);
            Assert.NotNull(roundTripped);
            Assert.Equal(qr.Result.FaceCount, roundTripped.FaceCount);
            Assert.Equal(qr.Result.VertexCount, roundTripped.VertexCount);
            PolyMeshMetrics metrics = PolyMeshMetrics.Compute(roundTripped);
            Assert.True(metrics.IsManifold);
            Assert.Equal(0, metrics.BoundaryVertices);
            for (int v = 0; v < roundTripped.VertexCount; ++v) {
                Vector3d p = roundTripped.GetVertex(v);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z));
            }
            int quadCount = 0;
            for (int f = 0; f < roundTripped.FaceCount; ++f)
                if (roundTripped.FaceVertexCount(f) == 4) ++quadCount;
            Assert.True(quadCount > roundTripped.FaceCount / 2);
        }

        // #1797: the raw Boolean result (cap fans, edges well above the target) gives a closed quad mesh, the box with a through hole (genus 1)
        [Fact]
        public void QuadRemeshExample_Checked_ReportsACleanSphere()
        {
            QuadRemesher qr = QuadRemeshExample.Checked(new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 10 }.Generate().MakeDMesh(), 0.3);
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.True(qr.FoldedFaces == 0 && qr.ResultDistance <= 0.5, "distance " + qr.ResultDistance);
        }

        [Fact]
        public void QuadRemeshExample_BooleanResult_IsAClosedQuadMesh()
        {
            QuadRemesher qr = QuadRemeshExample.BooleanResult();
            Assert.NotNull(qr);
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            Assert.True(qr.Mesh.IsClosed());
            PolyMeshMetrics metrics = PolyMeshMetrics.Compute(qr.Result);
            Assert.True(metrics.IsManifold);
            Assert.Equal(0, metrics.BoundaryVertices);
            Assert.Equal(0, metrics.EulerCharacteristic);
            Assert.True(metrics.QuadFraction > 0.75);
            for (int v = 0; v < qr.Result.VertexCount; ++v) Assert.True(qr.Result.GetVertex(v).IsFinite);
        }

        // scenario S4 (#1786): union of two spheres -> CrossField -> QuadRemesher with the field given (edges well below the target)
        [Fact]
        public void QuadRemeshExample_CrossFieldThenQuads_IsAClosedQuadMesh()
        {
            QuadRemesher qr = QuadRemeshExample.CrossFieldThenQuads(out CrossField field);
            Assert.NotNull(qr);
            Assert.Equal(CrossFieldStatus.Success, field.Status);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(qr.Mesh));
            Assert.Equal(QuadRemeshStatus.Success, qr.Status);
            PolyMeshMetrics metrics = PolyMeshMetrics.Compute(qr.Result);
            Assert.True(metrics.IsManifold);
            Assert.Equal(0, metrics.BoundaryVertices);
            Assert.Equal(2, metrics.EulerCharacteristic);
            Assert.True(metrics.QuadFraction > 0.75);
            for (int v = 0; v < qr.Result.VertexCount; ++v) Assert.True(qr.Result.GetVertex(v).IsFinite);
        }

        [Fact]
        public void ProfileToSolidExample_MeshesExtrudesCutsAndImproves()
        {
            ConstrainedTriangulation2Result mesh2 = ProfileToSolidExample.MeshProfile(ProfileToSolidExample.Profile());
            Assert.Equal(Triangulation2Status.Success, mesh2.Status);
            DMesh3 solid = ProfileToSolidExample.Extrude(mesh2.Mesh, 2);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(solid));
            DMesh3 result = ProfileToSolidExample.Run(out string error);
            Assert.True(result != null, error);
            Assert.Equal("", error);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(result));
            // the profile (54 - the 24-gon) times 2, minus the box's 4.5 inside the solid; the quality pass keeps the volume within its band
            double expected = 2 * (54 - 12 * Math.Sin(Math.PI / 12)) - 4.5, band = 1e-3 * result.CachedBounds.DiagonalLength;
            Vector2d volumeArea = MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex);
            Assert.True(Math.Abs(volumeArea.x - expected) < band * volumeArea.y, $"volume {volumeArea.x} vs {expected}");
            Assert.Throws<ArgumentOutOfRangeException>(() => ProfileToSolidExample.Extrude(mesh2.Mesh, -1));
            // the certified remesh of the result (scenario S8)
            DMesh3 certified = ProfileToSolidExample.CertifiedRemesh(result, out string certifyError);
            Assert.True(certified != null, certifyError);
            Assert.Equal("", gs.MeshRobustRepair.NotCleanReason(certified));
        }

        [Fact]
        public void Visibility2dExample_ShadowBehindThePillar()
        {
            Visibility2dResult res = Visibility2dExample.GuardBehindPillar();
            Assert.True(res.Ok);
            // 100 - 4 (pillar) - 26 (shadow behind it)
            Assert.Equal(70.0, res.Polygon.Area, 9);
        }

        [Fact]
        public void NavMeshPath2dExample_PathBendsAtThePillarCorner()
        {
            NavPathResult res = NavMeshPath2dExample.AroundThePillar();
            Assert.True(res.Ok);
            // (1,1) to (19,19) is blocked by the pillar: the shortest path touches a pillar corner on the far side, (15,5) or (5,15)
            Assert.Equal(3, res.Path.Count);
            Assert.True(res.Path[1] == new Vector2d(15, 5) || res.Path[1] == new Vector2d(5, 15));
            double want = (new Vector2d(15, 5) - new Vector2d(1, 1)).Length + (new Vector2d(19, 19) - new Vector2d(15, 5)).Length;
            Assert.Equal(want, res.Length, 9);
        }

        [Fact]
        public void ConvexPartition2dExample_PiecesAreConvexAndTileTheRoom()
        {
            ConvexPartition2dResult res = ConvexPartition2dExample.RoomWithPillar();
            Assert.True(res.Ok);
            // L shape 16x16 minus the 8x8 corner = 192, minus the 3x3 pillar = 183
            Assert.Equal(183.0, res.Pieces.Sum(p => p.Area), 9);
            foreach (Polygon2d p in res.Pieces)
                for (int i = 0; i < p.VertexCount; ++i)
                    Assert.True(ExactPredicates.Orient2d(p[i], p[(i + 1) % p.VertexCount], p[(i + 2) % p.VertexCount]) > 0);
        }

        [Fact]
        public void Meshing2DExample_TriangulatesAndRefinesDomainWithHoleAndRegions()
        {
            Triangulation2Result plain = Meshing2DExample.DelaunayPoints();
            Assert.Equal(Triangulation2Status.Success, plain.Status);
            Assert.Equal(4, plain.Mesh.TriangleCount);

            DMesh3 mesh3d;
            ConstrainedTriangulation2Result refined = Meshing2DExample.QualityDomainWithHole(out mesh3d);
            Assert.Equal(Triangulation2Status.Success, refined.Status);
            Assert.NotNull(mesh3d);
            Assert.True(mesh3d.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(mesh3d.HasTriangleGroups);
            var groups = new HashSet<int>();
            // 10x6 rectangle (60) minus 2x2 square hole (4) = 56 in XY projection
            double xyArea = 0;
            foreach (int tid in mesh3d.TriangleIndices()) {
                groups.Add(mesh3d.GetTriangleGroup(tid));
                Index3i t = mesh3d.GetTriangle(tid);
                Vector3d a = mesh3d.GetVertex(t.a), b = mesh3d.GetVertex(t.b), c = mesh3d.GetVertex(t.c);
                xyArea += 0.5 * Math.Abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            }
            Assert.Contains(1, groups);
            Assert.Contains(2, groups);
            Assert.Equal(56.0, xyArea, 6);
            foreach (int vid in mesh3d.VertexIndices()) {
                Vector3d p = mesh3d.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z));
                Assert.Equal(p.x + p.y, p.z, 9);
            }
        }

        [Fact]
        public void DualContouringAndOffsetExample_ContoursSharpBoxAndCertifiesOffset()
        {
            DualContouring dc = DualContouringAndOffsetExample.ContourSharpBox();
            Assert.NotNull(dc.Mesh);
            Assert.True(dc.Mesh.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(dc.Mesh));
            Assert.InRange(Volume(dc.Mesh), 7.5, 8.5);

            MeshOffset offset = DualContouringAndOffsetExample.CertifiedOffset(0.25);
            Assert.Equal(MeshOffset.Status.Success, offset.ResultStatus);
            Assert.True(offset.BandCertified);
            Assert.True(offset.SelfIntersectionFree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(offset.Result));
            Assert.True(Volume(offset.Result) > 8.0);
        }

        [Fact]
        public void ContourLoftExample_LoftsCappedFrustumAndBranchingStack()
        {
            ContourLoftResult frustum = ContourLoftExample.LoftFrustum();
            Assert.Equal(ContourLoftStatus.Success, frustum.Status);
            Assert.NotNull(frustum.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(frustum.Mesh));
            // frustum of radii 2 and 1, height 2 -> volume = pi*h/3*(R^2 + R*r + r^2) = 14*pi/3 ~ 14.66
            Assert.InRange(Volume(frustum.Mesh), 13.5, 15.0);

            ContourLoftStackResult stack = ContourLoftExample.LoftBranchingStack();
            Assert.Equal(ContourLoftStackStatus.Success, stack.Status);
            Assert.NotNull(stack.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(stack.Mesh));
            Assert.True(Volume(stack.Mesh) > 0);
        }

        [Fact]
        public void PointCloudExample_EstimatesOutwardNormalsAndReconstructsClosedSphere()
        {
            var points = PointCloudExample.SampleUnitSphere(400);
            PointCloudNormals normals = PointCloudExample.EstimateNormals(points);
            Assert.Equal(PointCloudNormals.NormalsStatus.Success, normals.Status);
            Assert.True(normals.ConfidentFraction > 0.95);
            int outward = 0;
            for (int i = 0; i < points.Count; ++i)
                if (normals.Normals[i].Dot(points[i]) > 0.8) ++outward;
            Assert.True(outward > (int)(0.95 * points.Count));

            PointCloudSurface surf = PointCloudExample.ReconstructSurface(points);
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, surf.Status);
            Assert.NotNull(surf.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(surf.Result));
            Assert.InRange(Volume(surf.Result), 3.0, 5.0);
        }

        [Fact]
        public void CertifiedRemeshExample_IsCertified_AndTheResultChecksHold()
        {
            CertifiedRemesher r = CertifiedRemeshExample.RemeshSphere();
            Assert.Equal(CertifiedRemesher.ResultStatus.Certified, r.Status);
            Assert.Equal(0, r.Violations.Total);
            DMesh3 D = r.Result;
            Assert.True(D.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(D));
            Assert.Equal(2, D.VertexCount - D.EdgeCount + D.TriangleCount);   // a sphere
            foreach (int v in D.VertexIndices()) {
                Vector3d p = D.GetVertex(v);
                Assert.True(p.IsFinite);
                Assert.InRange(p.Length, 1 - 1e-9 - 0.1, 1 + 1e-9);   // on the input (within the band of its chords)
            }
        }

        [Fact]
        public void SkinWeightsExample_BendsTheSecondHalf()
        {
            DMesh3 bent = SkinWeightsExample.BendBar(out double[] followsSecond);
            Assert.NotNull(bent);
            Assert.True(bent.IsClosed());
            Assert.All(followsSecond, w => Assert.InRange(w, 0, 1 + 1e-12));
            Assert.InRange(bent.CachedBounds.Max.y, 4.9, 5.1);   // the second half points along y now
            Assert.InRange(bent.CachedBounds.Min.x, -5.1, -4.9); // the first one stayed
            Assert.InRange(bent.CachedBounds.Max.x, 0.4, 0.8);
        }

        [Fact]
        public void DeformationExample_MeetsHandlesWithArapAndBiharmonic()
        {
            ArapMeshDeformer.ResultInfo arap;
            BiharmonicMeshDeformer.ResultInfo biharmonic;
            DeformationExample.DeformStrip(out arap, out biharmonic);

            Assert.Equal(ArapMeshDeformer.Status.Success, arap.Status);
            Assert.Equal(BiharmonicMeshDeformer.Status.Success, biharmonic.Status);
            Assert.NotNull(arap.Mesh);
            Assert.NotNull(biharmonic.Mesh);
            Assert.True(arap.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            Assert.True(biharmonic.Mesh.CheckValidity(false, FailMode.ReturnOnly));
            foreach (int vid in arap.Mesh.VertexIndices()) {
                Vector3d pa = arap.Mesh.GetVertex(vid);
                Vector3d pb = biharmonic.Mesh.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(pa.x) && MathUtil.IsFinite(pa.y) && MathUtil.IsFinite(pa.z));
                Assert.True(MathUtil.IsFinite(pb.x) && MathUtil.IsFinite(pb.y) && MathUtil.IsFinite(pb.z));
            }
            // verify all pinned handles at x = 0 stay at z = 0 and all lifted handles at x = 6 reach z = 1
            foreach (int pinned in new[] { 0, 7, 14 }) {
                Assert.InRange(arap.Mesh.GetVertex(pinned).z, -1e-6, 1e-6);
                Assert.InRange(biharmonic.Mesh.GetVertex(pinned).z, -1e-6, 1e-6);
            }
            foreach (int lifted in new[] { 6, 13, 20 }) {
                Assert.InRange(arap.Mesh.GetVertex(lifted).z, 0.999999, 1.000001);
                Assert.InRange(biharmonic.Mesh.GetVertex(lifted).z, 0.999999, 1.000001);
            }
        }

        [Fact]
        public void AnalysisBuildingBlocksExample_ComputesThicknessDeviationAndSphereFit()
        {
            MeshWallThickness wt = AnalysisBuildingBlocksExample.MeasureSlabThickness();
            Assert.NotNull(wt.Statistics);
            Assert.InRange(wt.Statistics.Median, 0.39, 0.41);

            MeshDeviation dev = AnalysisBuildingBlocksExample.MeasureSphereDeviation();
            Assert.NotNull(dev.VertexStatistics);
            Assert.InRange(dev.VertexStatistics.Mean, 0.09, 0.11);
            Assert.True(dev.HausdorffLowerBound <= dev.HausdorffUpperBound);
            Assert.InRange(dev.HausdorffUpperBound, 0.09, 0.12);

            PrimitiveFit3 fit = AnalysisBuildingBlocksExample.FitSphere();
            Assert.Equal(PrimitiveFit3.Results.Success, fit.Result);
            Assert.True(fit.SphereCenter.Distance(new Vector3d(1, 2, 3)) < 1e-4);
            Assert.InRange(fit.SphereRadius, 1.999, 2.001);
        }

        [Fact]
        public void BatchQueriesAndCcdExample_AnswersBatchQueriesAndExactToi()
        {
            RayHit[] hits;
            InsideStatus[] inside;
            BatchStatus bs = BatchQueriesAndCcdExample.RunBatchQueries(out hits, out inside);
            Assert.Equal(BatchStatus.Ok, bs);
            Assert.NotEqual(DMesh3.InvalidID, hits[0].Triangle);
            Assert.Equal(4.0, hits[0].T, 9);
            Assert.Equal(DMesh3.InvalidID, hits[1].Triangle);
            Assert.Equal(InsideStatus.Inside, inside[0]);
            Assert.Equal(InsideStatus.Outside, inside[1]);

            CcdResult ccd = BatchQueriesAndCcdExample.VertexCrossingTriangle();
            Assert.Equal(CcdStatus.Collision, ccd.Status);
            Assert.InRange(ccd.TimeOfImpact, 0.5 - 1e-5, 0.5 + 1e-5);
        }

        [Fact]
        public void TwoLevelMarchingTetrahedraExample_BuildsACleanThinBowl()
        {
            DMesh3 bowl = TwoLevelMarchingTetrahedraExample.ThinBowl();
            Assert.Equal("", MeshRobustRepair.NotCleanReason(bowl));
            // one piece (inner and outer side joined by the rim), up to the cut plane, the volume of the wall
            Assert.Equal(1, MeshTopologySummary.Compute(bowl).Components);
            Assert.InRange(bowl.CachedBounds.Max.z, 0.49, 0.51);
            double exact = 2 * Math.PI * 1.5 * 0.025;      // area of the unit sphere below z = 0.5 (2 pi r h, h = 1.5) times the wall
            Assert.InRange(Invariance.Volume(bowl) / exact, 0.95, 1.05);
        }

        [Fact]
        public void TpmsLatticeExample_BuildsCertifiedCleanGyroidSheet()
        {
            TpmsLattice tpms = TpmsLatticeExample.GyroidSheet();
            Assert.Equal(TpmsStatus.Ok, tpms.Status);
            Assert.NotNull(tpms.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tpms.Mesh));
            Assert.InRange(tpms.RealizedVolumeFraction, 0.25, 0.35);
        }

        [Fact]
        public void TerrainBasinsExample_ConnectedLakeIsSmallerThanThePlaneVolume()
        {
            TerrainBasins b = TerrainBasinsExample.TwoPits(out int left, out int right);
            Assert.Equal(TerrainBasinsStatus.Ok, b.Status);
            Assert.True(left >= 0 && right >= 0 && left != right);
            // at level 4 the right pit (floor 3, ridge 6 to its left) holds water, the left pit (floor 5) holds none
            double connectedRight = b.VolumeBelow(right, 4.0);
            Assert.True(connectedRight > 0.0);
            Assert.Equal(0.0, b.VolumeBelow(left, 4.0));
            // above the ridge the two pits are one lake: the volume of the parent node at level 7 exceeds the sum of the two pits at level 5.9
            int parent = b.Nodes[left].Parent;
            Assert.True(b.VolumeBelow(parent, 7.0) > b.VolumeBelow(left, 5.9) + b.VolumeBelow(right, 5.9));
        }

        [Fact]
        public void TerrainPolygonStatisticsExample_ReportsCutAndFillInTheHoledSquare()
        {
            PolygonHeightStatistics r = TerrainPolygonStatisticsExample.CutAndFill();
            Assert.Equal(PolygonHeightStatisticsStatus.Ok, r.Status);
            Assert.Equal(new[] { 32.0, 32, 0, -3, 3 }, new[] { r.PolygonArea, r.CoveredArea, r.UncoveredArea, r.Minimum, r.Maximum });
            Assert.Equal(26.0, r.PositivePart, 9);
            Assert.Equal(26.0, r.NegativePart, 9);
            Assert.Equal(0.0, r.Integral, 9);
        }

        [Fact]
        public void TerrainToolsExample_CertifiesTinComputesCellVolumesAndFiltersGround()
        {
            TerrainGridTin tin = TerrainToolsExample.GridToCertifiedTin(0.05);
            Assert.Equal(TerrainGridTinStatus.Ok, tin.Status);
            Assert.NotNull(tin.Result);
            Assert.True(tin.Result.CheckValidity(false, FailMode.ReturnOnly));
            foreach (int vid in tin.Result.VertexIndices()) {
                Vector3d p = tin.Result.GetVertex(vid);
                Assert.True(MathUtil.IsFinite(p.x) && MathUtil.IsFinite(p.y) && MathUtil.IsFinite(p.z));
            }
            Assert.True(tin.SurfaceError <= 0.05 + 1e-12);
            Assert.True(tin.Result.TriangleCount < 16 * 16 * 2);

            TerrainCellVolumes cv = TerrainToolsExample.CellCutFillVolumes();
            Assert.Equal(50.0, cv.TotalCutVolume, 9);
            Assert.Equal(50.0, cv.TotalFillVolume, 9);
            Assert.NotNull(cv.CutVolume);
            Assert.NotNull(cv.FillVolume);
            Assert.Equal(0.0, cv.OutsideCutVolume, 9);
            Assert.Equal(0.0, cv.OutsideFillVolume, 9);

            TerrainCellVolumes blocks = TerrainToolsExample.CellBlockVolumes();
            Assert.Equal(2, blocks.BandCount);
            Assert.Equal(50.0, blocks.BlockCutVolume.Take(4).Sum(), 9);          // band [8, 10]: all the cut
            Assert.Equal(0.0, blocks.BlockFillVolume.Take(4).Sum(), 9);
            Assert.Equal(50.0, blocks.BlockFillVolume.Skip(4).Sum(), 9);         // band [10, 12]: all the fill
            Assert.Equal(0.0, blocks.BlockCutVolume.Skip(4).Sum(), 9);

            int groundCount;
            ClothSimulationFilter csf = TerrainToolsExample.ClassifyGround(out groundCount);
            Assert.NotNull(csf.IsGround);
            for (int i = 0; i < groundCount; ++i)
                Assert.True(csf.IsGround[i]);
            for (int i = groundCount; i < csf.IsGround.Length; ++i)
                Assert.False(csf.IsGround[i]);
        }

        [Fact]
        public void LasReaderExample_ReadsCloudAndFeedsClothSimulationFilter()
        {
            LasPointCloud fullCloud, groundOnlyCloud;
            ClothSimulationFilter csf = LasReaderExample.ReadAndFilterGround(out fullCloud, out groundOnlyCloud);
            Assert.NotNull(fullCloud);
            Assert.NotNull(groundOnlyCloud);
            Assert.Equal(130, fullCloud.Count);
            Assert.Equal(121, groundOnlyCloud.Count);
            Assert.Equal(130UL, groundOnlyCloud.TotalPointCount);
            Assert.Equal(new Version(1, 4), fullCloud.Version);
            Assert.Equal(6, fullCloud.PointFormat);
            Assert.Contains("UTM zone 32N", fullCloud.CrsWkt);
            Assert.NotNull(csf.IsGround);
            for (int i = 0; i < 121; ++i)
                Assert.True(csf.IsGround[i]);
            for (int i = 121; i < csf.IsGround.Length; ++i)
                Assert.False(csf.IsGround[i]);
        }

        [Fact]
        public void LasWriterExample_RoundTripsUtmCloudAndPreservesAttributes()
        {
            LasWriteResult writeResult;
            bool streamStayedOpen;
            bool deterministicBytes;
            LasPointCloud roundTrip = LasWriterExample.RoundTripUtmCloud(out writeResult, out streamStayedOpen, out deterministicBytes);

            Assert.True(writeResult.Ok);
            Assert.Equal(LasWriteStatus.Success, writeResult.Status);
            Assert.Equal(4L, writeResult.PointsWritten);
            Assert.True(writeResult.BytesWritten > 375L);
            Assert.True(streamStayedOpen);
            Assert.True(deterministicBytes);
            Assert.NotNull(roundTrip);
            Assert.Equal(4, roundTrip.Count);
            Assert.Equal(new Version(1, 4), roundTrip.Version);
            Assert.Equal(8, roundTrip.PointFormat);
            Assert.True(roundTrip.HasGpsTime);
            Assert.True(roundTrip.HasRgb);
            Assert.True(roundTrip.HasNir);
            Assert.Equal(new byte[] { 2, 2, 6, 5 }, roundTrip.Classification);
            Assert.Equal(new ushort[] { 1200, 1450, 3200, 900 }, roundTrip.Intensity);
            Assert.Equal(new double[] { 123456.125, 123456.25, 123456.5, 123456.75 }, roundTrip.GpsTime);
            Assert.Equal(new ushort[] { 15000, 16000, 8000, 42000 }, roundTrip.Nir);
            Assert.Equal(new LasColor16(40000, 12000, 8000), roundTrip.Rgb[2]);
            Assert.True(roundTrip.IsOverlap(2));
            Assert.Contains("UTM zone 32N", roundTrip.CrsWkt);
            Assert.Equal(roundTrip.Bounds.Min, roundTrip.HeaderBounds.Min);
            Assert.Equal(roundTrip.Bounds.Max, roundTrip.HeaderBounds.Max);
        }

        [Fact]
        public void RemeshedUVTransferExample_UVsSurviveRemeshAndDecimation()
        {
            DMesh3 src = ScenarioInputs.HeightGridMesh(40, 2.0, (x, y) => 0.15 * Math.Sin(3 * x) * Math.Cos(2 * y));
            src.EnableVertexUVs(Vector2f.Zero);
            foreach (int v in src.VertexIndices()) { Vector3d p = src.GetVertex(v); src.SetVertexUV(v, new Vector2f((float)p.x, (float)p.y)); }
            DMesh3 m = RemeshedUVTransferExample.Run(src, 0.07, 600, out ParameterizationResult flat, out UVOverlap overlap, out int refused);
            Assert.Equal(0, refused);
            Assert.True(m.TriangleCount <= 602);
            Assert.True(m.HasVertexUVs);
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v); Vector2f uv = m.GetVertexUV(v);
                Assert.True(Math.Abs(uv.x - p.x) < 5e-3 && Math.Abs(uv.y - p.y) < 5e-3, $"vertex {v}: uv {uv} at {p}");
            }
            Assert.True(flat.Succeeded, flat.Status.ToString());
            Assert.True(overlap.IsInjective);
        }

        [Fact]
        public void PipelineGeodesicsExample_ContouredTorus()
        {
            var torus = new ScenarioInputs.TorusImplicit { R = 1.013, r = 0.4071 };
            var r = PipelineGeodesicsExample.Run(torus, 0.08, 0, 0.1);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Surface));
            Assert.True(r.Surface.VertexIndices().All(v => r.Curvature.Valid[v] && r.Curvature.K1[v] >= r.Curvature.K2[v]));
            Assert.Equal(PolyhedralGeodesicStatus.Ok, r.ExactStatus);
            Assert.NotNull(r.HeatDistance);
            foreach (int v in r.Surface.VertexIndices())
                Assert.True(r.ExactDistance[v] >= r.Surface.GetVertex(v).Distance(r.Surface.GetVertex(0)) * (1 - 1e-14));
            Assert.Equal(MeshOffset.Status.Success, r.Offset.ResultStatus);
            Assert.True(r.Offset.BandCertified && r.Offset.SelfIntersectionFree);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Offset.Result));
        }

        [Fact]
        public void TerrainPipelineExample_PitVolumesAndSafetyLine()
        {
            int n = 81;
            var zb = new double[n * n]; var za = new double[n * n];
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    double g = 5 * Math.Sin(i / 12.0) * Math.Cos(j / 9.0);
                    double dx = Math.Max(0, Math.Max(30 - i, i - 50)), dy = Math.Max(0, Math.Max(30 - j, j - 50));
                    zb[i + n * j] = g;
                    za[i + n * j] = Math.Min(g, -6 + Math.Sqrt(dx * dx + dy * dy));
                }
            var r = TerrainPipelineExample.Run(new HeightGrid(zb, n, n, 0, 0, 1), new HeightGrid(za, n, n, 0, 0, 1), 0.05, 5);
            Assert.NotNull(r.Safety);
            Assert.True(r.Volume.CutVolume > 1000 && r.Volume.FillVolume <= 0.1 * r.Volume.FillArea + 1e-9);
            Assert.Equal(TerrainSafetyLines.Statuses.Success, r.Safety.Status);
            Assert.NotEmpty(r.Safety.Lines);
            foreach (var p in r.Safety.Lines.SelectMany(l => l)) {
                double d = double.MaxValue;
                for (int i = 0; i + 1 < r.Crest.Count; ++i) d = Math.Min(d, Math.Sqrt(new Segment2d(r.Crest[i].xy, r.Crest[i + 1].xy).DistanceSquared(p.xy)));
                Assert.InRange(d, 5 - 1e-9, 5 + 1e-9);
            }
        }

        [Fact]
        public void MiteredOffsetExample_OffsetsSolidAndThickensSheet()
        {
            MeshMiteredOffset cubeOff = MiteredOffsetExample.OutwardCubeOffset(0.2);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, cubeOff.Status);
            Assert.True(cubeOff.RoundingClean);
            Assert.NotNull(cubeOff.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cubeOff.Result));
            Assert.Equal(1.4 * 1.4 * 1.4, Volume(cubeOff.Result), 6);

            MeshMiteredOffset bracket = MiteredOffsetExample.ThickenOpenBracket(0.05);
            Assert.Equal(MeshMiteredOffset.OffsetStatus.Success, bracket.Status);
            Assert.True(bracket.RoundingClean);
            Assert.NotNull(bracket.Result);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(bracket.Result));
            Assert.Equal(0.4, Volume(bracket.Result), 4);

            SolidBooleanPipeline pipe = MiteredOffsetExample.UnionWithThickenedSheet(0.05);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipe.Status);
            Assert.True(pipe.Report.Clean, pipe.Report.NotCleanReason);
            Assert.Single(pipe.Report.RepairedInputs);
            Assert.Equal("MeshMiteredOffset", pipe.Report.RepairedInputs[0].Method);
            Assert.Equal(4.3225, Volume(pipe.Result), 4);
        }

        [Fact]
        public void SolidFractureExample_BreaksABoxIntoCleanPieces()
        {
            SolidFracture f = SolidFractureExample.BreakABox();
            Assert.True(f.Status == SolidFractureStatus.Success, f.Error);
            Assert.True(f.Pieces.Count > 10);
            double sum = 0;
            foreach (SolidFracture.Piece p in f.Pieces) {
                Assert.True(p.Mesh.IsClosed());
                sum += p.Volume;
            }
            Assert.InRange(sum, 16 - 1e-9, 16 + 1e-9);
        }

        [Fact]
        public void ExactMeshPartitionExample_PartitionsAndExtractsCleanConformalMaterials()
        {
            ExactMeshPartition part = ExactMeshPartitionExample.PartitionThreeBoxes(out Dictionary<int, DMesh3> mats);
            Assert.Equal(PartitionStatus.Success, part.Status);
            Assert.True(part.RoundingClean);
            Assert.NotNull(part.Complex);
            Assert.NotNull(part.ResultProvenance);
            Assert.Equal(new[] { 1, 2, 3 }, part.MaterialIds);
            Assert.Equal(3, mats.Count);
            double[] expectedVols = { 8.0, 5.75, 2.9375 };
            double volSum = 0;
            for (int i = 0; i < part.MaterialIds.Length; ++i) {
                int m = part.MaterialIds[i];
                Assert.Equal("", MeshRobustRepair.NotCleanReason(mats[m]));
                var iv = part.ExactMaterialVolumes[m];
                Assert.True(iv.Lo <= expectedVols[i] && expectedVols[i] <= iv.Hi,
                    $"mat {m}: expected {expectedVols[i]} inside [{iv.Lo:R}, {iv.Hi:R}]");
                Assert.True(iv.Hi - iv.Lo < 1e-12);
                volSum += 0.5 * (iv.Lo + iv.Hi);
            }
            Assert.Equal(16.6875, volSum, 12);

            ExactMeshPartition occ = ExactMeshPartitionExample.PartitionByOccupancyMask();
            Assert.Equal(PartitionStatus.Success, occ.Status);
            Assert.True(occ.RoundingClean);
            Assert.Equal(7, occ.MaterialIds.Length);
            Assert.Equal(7, occ.OccupancyMaskOfMaterial.Count);
        }

        [Fact]
        public void ExactMeshPartitionExample_ListsTheWalls()
        {
            MaterialInterface[] walls = ExactMeshPartitionExample.ListWalls(out int[] neighborsOfCore, out DMesh3 wallOfCore);
            Assert.Equal(new[] { (1, 0, 2.0), (2, 0, 52.0), (2, 1, 12.0) }, walls.Select(w => (w.Material, w.Other, Math.Round(w.Area, 12))));
            Assert.Equal(new[] { 2 }, neighborsOfCore);
            Assert.Equal(12.0, wallOfCore.TriangleIndices().Sum(t => wallOfCore.GetTriArea(t)), 12);
            Assert.Equal(2, new MeshBoundaryLoops(wallOfCore).Count);
        }

        [Fact]
        public void ExactMeshPartitionExample_SavesAndLoadsAllMaterials()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                MaterialComplex loaded = ExactMeshPartitionExample.SaveAndLoad(System.IO.Path.Combine(dir, "walls.ply"));
                Assert.Equal(new[] { 1, 2 }, loaded.MaterialIds());
                Assert.Equal(new[] { 3.0, 24.0 }, loaded.MaterialIds().Select(loaded.ExtractMaterial).Select(x => Math.Round(MeshMeasurements.VolumeArea(x, x.TriangleIndices(), x.GetVertex).x, 12)));
                Assert.Null(ExactMeshPartitionExample.SaveAndLoad(System.IO.Path.Combine(dir, "none", "walls.ply")));
            } finally {
                System.IO.Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void ToleranceBandBooleanExample_ComputesCleanEnclosuresAndMeshes()
        {
            ToleranceBandBoolean explicitOp = ToleranceBandBooleanExample.EvaluateWithExplicitEnvelopes(0.1);
            Assert.Equal(ToleranceBandStatus.Success, explicitOp.Status);
            Assert.True(explicitOp.RoundingClean);
            Assert.True(explicitOp.CertainMesh.IsClosed() && explicitOp.CertainMesh.TriangleCount > 0);
            Assert.True(explicitOp.PossibleMesh.IsClosed() && explicitOp.PossibleMesh.TriangleCount > 0);
            Assert.True(explicitOp.UncertainBandMesh.IsClosed() && explicitOp.UncertainBandMesh.TriangleCount > 0);
            Assert.True(explicitOp.CertainVolume.Hi <= explicitOp.PossibleVolume.Lo);
            Assert.Equal(explicitOp.CertainVolume.Lo, explicitOp.VolumeInterval.Lo);
            Assert.Equal(explicitOp.PossibleVolume.Hi, explicitOp.VolumeInterval.Hi);

            ToleranceBandBoolean nomOp = ToleranceBandBooleanExample.EvaluateDifferenceFromNominal(0.1);
            Assert.Equal(ToleranceBandStatus.Success, nomOp.Status);
            Assert.True(nomOp.RoundingClean);
            Assert.True(nomOp.CertainMesh.IsClosed() && nomOp.CertainMesh.TriangleCount > 0);
            Assert.True(nomOp.PossibleMesh.IsClosed() && nomOp.PossibleMesh.TriangleCount > 0);
            // Nominal (8*8 - 4*4) * 6 = 288 must lie strictly inside VolumeInterval.
            Assert.True(nomOp.VolumeInterval.Lo < 288.0 && nomOp.VolumeInterval.Hi > 288.0);
        }

        [Fact]
        public void PolyhedralCutCellMesherExample_ProducesConformalVolumeConservingCells()
        {
            PolyhedralCutCellMesher gridOp = PolyhedralCutCellMesherExample.MeshTwoMaterialUniformGrid();
            Assert.Equal(PolyhedralMesherStatus.Success, gridOp.Status);
            Assert.NotNull(gridOp.Result);
            Assert.True(gridOp.Metrics.IsFullyConformal);
            Assert.True(gridOp.Metrics.AllMaterialsWithinExactInterval);
            Assert.Equal(56.0, gridOp.Metrics.MaterialVolumes[1], 12);
            Assert.Equal(8.0, gridOp.Metrics.MaterialVolumes[2], 12);

            PolyhedralCutCellMesher hollowOp = PolyhedralCutCellMesherExample.MeshHollowBoxCustomPlane();
            Assert.Equal(PolyhedralMesherStatus.Success, hollowOp.Status);
            Assert.NotNull(hollowOp.Result);
            Assert.True(hollowOp.Metrics.IsFullyConformal);
            Assert.Equal(2, hollowOp.Result.CellCount);
            Assert.Equal(28.0, hollowOp.Result.Cells[0].Volume, 12);
            Assert.Equal(28.0, hollowOp.Result.Cells[1].Volume, 12);
        }

        [Fact]
        public void Tutorial01MeshCreationAndQueriesExample_RunsOldAndNewRoutesAndVerifiesDifferences()
        {
            var tet = Tutorial01MeshCreationAndQueriesExample.BuildUnitTetrahedron();
            var tetInfo = Tutorial01MeshCreationAndQueriesExample.InspectMesh(tet);
            Assert.Equal(4, tetInfo.VertexCount);
            Assert.Equal(4, tetInfo.TriangleCount);
            Assert.True(tetInfo.IsClosed);
            Assert.True(tetInfo.CheckValidity);
            Assert.Equal("", tetInfo.NotCleanReason);
            Assert.Equal(1.0 / 6.0, tetInfo.Volume, 12);

            var sphere = Tutorial01MeshCreationAndQueriesExample.CreateUtmSphere(16);
            var sphereInfo = Tutorial01MeshCreationAndQueriesExample.InspectMesh(sphere);
            Assert.Equal(1352, sphereInfo.VertexCount);
            Assert.Equal(2700, sphereInfo.TriangleCount);
            Assert.True(sphereInfo.IsClosed);
            Assert.True(sphereInfo.CheckValidity);
            Assert.Equal("", sphereInfo.NotCleanReason);
            Assert.True(sphereInfo.Volume > 4.0);

            string dir = MeshFormatTestUtil.TempDir();
            try {
                var io = Tutorial01MeshCreationAndQueriesExample.CompareFileIo(dir, sphere);
                var byFmt = io.ToDictionary(x => x.Format);
                Assert.True(byFmt["stl-binary"].MaxVertexError > 0.05, $"bin stl error={byFmt["stl-binary"].MaxVertexError}");
                Assert.True(byFmt["stl-ascii"].MaxVertexError < 1e-9, $"asc stl error={byFmt["stl-ascii"].MaxVertexError}");
                Assert.True(byFmt["ply-binary"].MaxVertexError < 1e-12, $"ply error={byFmt["ply-binary"].MaxVertexError}");
                Assert.True(byFmt["glb"].MaxVertexError < 1e-5, $"glb error={byFmt["glb"].MaxVertexError}");
                Assert.True(byFmt["3mf"].MaxVertexError < 1e-9, $"3mf error={byFmt["3mf"].MaxVertexError}");
                Assert.False(byFmt["stl-binary"].Closed, "binary STL at UTM collapses edges into an unclosed mesh");
                foreach (string fmt in new[] { "stl-ascii", "ply-binary", "glb", "3mf" })
                    Assert.True(byFmt[fmt].Closed, fmt);
            } finally {
                Directory.Delete(dir, true);
            }

            var wt = Tutorial01MeshCreationAndQueriesExample.VerifyWatertightQueries(sphere);
            Assert.Equal(386, wt.WatertightTotalRays);
            Assert.Equal(386, wt.WatertightHits);
            Assert.True(wt.InsideInterior);
            Assert.False(wt.InsideExterior);
            Assert.Equal(1.0, wt.WindingInterior, 12);
            Assert.Equal(0.0, wt.WindingExterior, 12);
            Assert.Equal(0.5, wt.WindingFace, 12);
            Assert.Equal(0.25, wt.WindingEdge, 12);
            Assert.Equal(0.125, wt.WindingCorner, 12);
            Assert.Equal(162, wt.BruteForceCount);
            Assert.Equal(162, wt.TraversalCount);

            var batch = Tutorial01MeshCreationAndQueriesExample.CompareSingleVsBatchQueries(sphere, 2048);
            Assert.Equal(2048, batch.QueryCount);
            Assert.True(batch.RayHits > 1500);
            Assert.Equal(1024, batch.InsideCount);
            Assert.Equal(0, batch.RayMismatches);
            Assert.Equal(0, batch.NearestMismatches);
            Assert.Equal(0, batch.InsideMismatches);
            Assert.Equal(0, batch.ExactWindingVsCrossingsMismatches);

            var warmed = Tutorial01MeshCreationAndQueriesExample.CompareSingleVsBatchQueries(sphere, 64, warmupRuns: 1, timedRuns: 3);
            Assert.Equal(0, warmed.RayMismatches);
            Assert.Equal(0, warmed.NearestMismatches);
            Assert.Equal(0, warmed.InsideMismatches);
            Assert.Equal(0, warmed.ExactWindingVsCrossingsMismatches);
        }

        [Fact]
        public void Tutorial02MeshSimplificationExample_RunsOldAndNewRoutesAndVerifiesDifferences()
        {
            var utm = Tutorial02MeshSimplificationExample.InspectClassicVsUtmAndBoundary();
            Assert.Equal(2700, utm.InputSphereTriangles);
            Assert.Equal(500, utm.OriginReducedTriangles);
            Assert.Equal(500, utm.UtmReducedTriangles);
            Assert.True(utm.UtmHausdorffUpper < 0.02, $"UtmHausdorffUpper={utm.UtmHausdorffUpper}");
            Assert.True(utm.UtmCheckValidity);
            Assert.Equal("", utm.UtmNotCleanReason);
            Assert.Equal(128, utm.PlateInputTriangles);
            Assert.Equal(32, utm.UnconstrainedReducedTriangles);
            Assert.True(utm.UnconstrainedMaxBoundaryDrift > 0.25, $"UnconstrainedMaxBoundaryDrift={utm.UnconstrainedMaxBoundaryDrift}");
            Assert.Equal(32, utm.DefaultReducedTriangles);
            Assert.True(utm.DefaultMaxBoundaryDrift < 1e-12, $"DefaultMaxBoundaryDrift={utm.DefaultMaxBoundaryDrift}");

            var dev = Tutorial02MeshSimplificationExample.CompareOneSidedVsTwoSidedDeviation(0.05);
            Assert.Equal(22, dev.InputTriangles);
            Assert.Equal(1.5, dev.InputMaxZ, 12);
            Assert.Equal(EnvelopeStatus.Ready, dev.EnvelopeStatus);
            Assert.Equal(14, dev.OneSidedTriangles);
            Assert.True(dev.OneSidedMaxZ < 1.01, $"OneSidedMaxZ={dev.OneSidedMaxZ}");
            Assert.True(dev.OneSidedResToInUpper <= 0.05 + 1e-9, $"OneSidedResToIn={dev.OneSidedResToInUpper}");
            Assert.Equal(0.5, dev.OneSidedInToResUpper, 4);
            Assert.Equal(14, dev.OneSidedEnvelopeInside);
            Assert.Equal(20, dev.TwoSidedTriangles);
            Assert.Equal(1.5, dev.TwoSidedMaxZ, 12);
            Assert.True(dev.TwoSidedResToInUpper <= 0.05 + 1e-9, $"TwoSidedResToIn={dev.TwoSidedResToInUpper}");
            Assert.True(dev.TwoSidedInToResUpper <= 0.05 + 1e-9, $"TwoSidedInToRes={dev.TwoSidedInToResUpper}");
            Assert.Equal(20, dev.TwoSidedEnvelopeInside);

            var si = Tutorial02MeshSimplificationExample.CompareSelfIntersectionGuard();
            Assert.Equal(92, si.InputTriangles);
            Assert.Equal(36, si.UnsafeTriangles);
            Assert.Equal("self-intersections", si.UnsafeNotCleanReason);
            Assert.Equal(36, si.SafeTriangles);
            Assert.Equal("", si.SafeNotCleanReason);

            var part = Tutorial02MeshSimplificationExample.CompareSerialVsPartitionedReducer(
                44, 1e-6, warmupRuns: 1, timedRuns: 1);
            Assert.Equal(22188, part.InputTriangles);
            Assert.Equal(940, part.SerialTriangles);
            Assert.Equal(970, part.PartitionedSerialTriangles);
            Assert.Equal(970, part.PartitionedParallelTriangles);
            Assert.True(part.UsedPartition);
            Assert.Equal(0, part.ParallelVsSerialBitMismatches);
            Assert.Equal("", part.PartitionedNotCleanReason);
            Assert.True(part.PartitionedParallelMs > 0);
        }

        [Fact]
        public void LightweightPartShowcaseExample_BuildsParametricBracket()
        {
            var solid = LightweightPartShowcaseExample.BuildParametricBracket();
            Assert.Equal("", solid.CleanReason);
            Assert.Equal(340, solid.Triangles);
            Assert.InRange(solid.Volume, 45434.775, 45434.785);
        }

        [Fact]
        public void SiteModelShowcaseExample_GradesUtmSiteAndTetrahedralizesSubsurface()
        {
            var grading = SiteModelShowcaseExample.RunTerrainGradingAndVolumeCheck();
            Assert.False(grading.LocalFrameFallback);
            Assert.True(grading.UsedLocalOrigin != Vector2d.Zero);
            Assert.Equal(3, grading.BreaklineSegments);
            Assert.Equal(0, grading.TerrainDiffBeforeOverlaps);
            Assert.Equal(0, grading.TerrainDiffAfterOverlaps);
            Assert.Equal(0, grading.PadDiffAfterOverlaps);
            Assert.Equal("", grading.ExistingSolidCleanReason);
            Assert.Equal("", grading.DesignSolidCleanReason);
            Assert.True(grading.ExactBooleanCutVolume > 50.0);
            Assert.True(grading.ExactBooleanFillVolume > 50.0);
            Assert.True(Math.Abs(grading.SlopeDiffCutVolume - grading.SlopeDesignCutVolume) <= 1e-8 * grading.SlopeDesignCutVolume);
            Assert.True(Math.Abs(grading.SlopeDiffFillVolume - grading.SlopeDesignFillVolume) <= 1e-8 * grading.SlopeDesignFillVolume);
            Assert.True(grading.CutVolumeRelativeDiff < 1e-4);
            Assert.True(grading.FillVolumeRelativeDiff < 1e-4);

            var tets = SiteModelShowcaseExample.TetrahedralizeSubsurfaceGround(grading.DesignSolid);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tets.Status);
            Assert.True(tets.TetCount > 0);
            Assert.Equal(0, tets.InvertedTetCount);
            Assert.Contains("$MeshFormat", tets.Msh41Text);
        }

        [Fact]
        [Trait("Category", "Slow")] // Runs full Remesher (MaxDeviation) + TwoSided RemeshQualityPass + RemeshCertificate (~2-6 s under parallel load)
        public void Tutorial03RemeshingAndRepairExample_RunsOldAndNewRoutesAndVerifiesDifferences()
        {
            var rem = Tutorial03RemeshingAndRepairExample.CompareClassicVsSafeRemesh();
            Assert.True(rem.InputTriangles > 0);
            Assert.True(rem.ClassicSelfIntersections > 0);
            Assert.True(rem.ClassicMaxHausdorff > 1.0);
            Assert.Equal(RemeshQualityStatus.Improved, rem.QualityStatus);
            Assert.True(rem.QualityOpsApplied > 0);
            Assert.Equal(0, rem.QualitySelfIntersections);
            Assert.True(rem.QualityMinAngleDeg > rem.SafeMinAngleDeg);
            Assert.True(rem.QualityWorst1PctDeg > rem.SafeWorst1PctDeg);
            Assert.True(rem.CertificatePassed);
            Assert.True(rem.CertificateWithinBand);
            Assert.Equal("", rem.QualityNotCleanReason);
            Assert.Equal(MeshTopologySummary.Changes.None, rem.TopologyChanges);
            Assert.True(rem.NestingPreserved);
        }

        [Fact]
        public void Tutorial03RemeshingAndRepairExample_AdaptiveSizingRefinesWithinBand()
        {
            var sizing = Tutorial03RemeshingAndRepairExample.CompareUniformVsAdaptiveSizing();
            Assert.True(sizing.AdaptiveMeanFinEdge < sizing.AdaptiveMeanFlatEdge);
            Assert.True(sizing.AdaptiveMeanDomeEdge < sizing.AdaptiveMeanFlatEdge);
            Assert.True(sizing.AdaptiveMaxHausdorff <= sizing.UniformMaxHausdorff + 1e-6);
            Assert.Equal(0, sizing.AdaptiveSelfIntersections);
            Assert.True(sizing.AdaptivePassed);
        }

        [Fact]
        [Trait("Category", "Slow")] // Runs MeshAutoRepair + MeshRobustRepair (ExactResolve & Solidify) + fitted MeshAlphaWrap (~2-5 s under parallel load)
        public void Tutorial03RemeshingAndRepairExample_RepairEscalationResolvesAndWraps()
        {
            var rep = Tutorial03RemeshingAndRepairExample.CompareRepairEscalation();
            Assert.True(rep.CrackedAutoClosed);
            Assert.Equal(MeshRobustRepair.ResultPaths.Repair, rep.CrackedRobustPath);
            Assert.Equal("", rep.CrackedRobustNotClean);

            Assert.True(rep.AssemblyAutoSelfIntersections > 0);
            Assert.True(rep.AssemblyRobustUsedExactResolve);
            Assert.Equal(MeshRobustRepair.ResultPaths.ExactResolve, rep.AssemblyRobustPath);
            Assert.Equal(0, rep.AssemblyRobustSelfIntersections);
            Assert.Equal("", rep.AssemblyRobustNotClean);

            Assert.Equal(MeshRobustRepair.ResultPaths.Solidify, rep.SoupSolidifyPath);
            Assert.Equal("", rep.SoupSolidifyNotClean);
            Assert.True(rep.SoupSolidifyTriangles > 0);
            Assert.Equal("", rep.SoupWrapRawNotClean);
            Assert.False(rep.SoupWrapKeptPlain);
            Assert.True(rep.SoupWrapFittedMeanDistance < 0.5 * rep.SoupWrapMeanDistance);
            Assert.Equal("", rep.SoupWrapFittedNotClean);
        }

        [Fact]
        public void Tutorial04BooleansAndOffsetsExample_VoxelVsExactBooleanMatchesExactVolumeAndCleanSurface()
        {
            var r = Tutorial04BooleansAndOffsetsExample.CompareVoxelVsExactBoolean();
            Assert.True(r.ExactRoundingClean);
            Assert.Equal("", r.ExactCleanReason);
            Assert.True(r.ExactBooleanMesh.IsClosed());
            Assert.True(r.ExactVolumeErrorPct < 1e-10, $"ExactVolumeErrorPct={r.ExactVolumeErrorPct}");
            Assert.True(r.VoxelTriangles > r.ExactTriangles * 10);
            Assert.True(r.VoxelVolumeErrorPct > r.ExactVolumeErrorPct);
            Assert.True(r.VoxelHausdorffToExact > 0.01, $"Hausdorff={r.VoxelHausdorffToExact}");
        }

        [Fact]
        public void Tutorial04BooleansAndOffsetsExample_SolidBooleanPipelineDiagnosesAndRepairsBrokenInputs()
        {
            var r = Tutorial04BooleansAndOffsetsExample.RunPipelineDiagnoseAndRepair();
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.OpenInput, r.RefuseStatus);
            Assert.False(r.DiagnosedInput0Closed);
            Assert.True(r.DiagnosedInput0BoundaryEdges > 0);
            Assert.True(r.DiagnosedInput1InsideOut);
            Assert.True(r.RemediationCount > 0);
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, r.RepairedStatus);
            Assert.Equal(SolidBooleanResultKind.Solid, r.RepairedKind);
            Assert.True(r.RepairedClean);
            Assert.Equal("", r.RepairedNotCleanReason);
            Assert.Equal(1, r.RepairedCount);
            Assert.True(r.RepairedMesh.IsClosed());
        }

        [Fact]
        public void Tutorial04BooleansAndOffsetsExample_ContouringAndOffsetsShowsDualContouringMeshOffsetAndMitered()
        {
            var r = Tutorial04BooleansAndOffsetsExample.CompareContouringAndOffsets();
            Assert.True(r.DualContourExactSelfIntFree);
            Assert.True(r.AnalyticCornerErrorExact <= r.AnalyticCornerErrorFast);
            Assert.True(r.DualContourExactHausdorff < r.DualContourFastHausdorff);
            Assert.Equal(gs.MeshOffset.Status.Success, r.CertifiedStatus);
            Assert.True(r.CertifiedBandValid);
            Assert.True(r.CertifiedSelfIntFree);
            Assert.Equal(gs.MeshMiteredOffset.OffsetStatus.Success, r.MiteredOutwardStatus);
            Assert.True(r.MiteredOutwardRoundingClean);
            Assert.Equal("", r.MiteredOutwardCleanReason);
            Assert.True(r.MiteredOutwardTriangles < r.ClassicOffsetTriangles);
            Assert.Equal(gs.MeshMiteredOffset.OffsetStatus.Success, r.MiteredInwardStatus);
            Assert.True(r.MiteredInwardRoundingClean);
            Assert.Equal("", r.MiteredInwardCleanReason);
            Assert.True(r.MiteredInwardVolume < r.InputVolume && r.InputVolume < r.MiteredOutwardVolume);
        }

        [Fact]
        public void SweptVolumeExample_SweepsAndSubtractsCleanly()
        {
            var r = SweptVolumeExample.Run();
            Assert.Equal(SweepStatus.Success, r.SweepStatus);
            Assert.True(r.CancelledPairs > 0);
            Assert.NotNull(r.Swept);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Swept, checkSelfIntersections: true));
            Assert.Equal(7.5, Volume(r.Swept), 10);

            Assert.Equal(SweepStatus.Success, r.CycleStatus);
            Assert.Null(r.CutError);
            Assert.NotNull(r.CutWorkpiece);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.CutWorkpiece, checkSelfIntersections: true));
            Assert.Equal(52.5, Volume(r.CutWorkpiece), 10);

            ExactMeshSweptVolume ring = SweptVolumeExample.RunFullTurn();
            Assert.Equal(SweepStatus.Success, ring.Status);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(ring.Result, checkSelfIntersections: true));
            double known = System.Math.PI * 3.25;               // radii 1 and sqrt(4.25)
            Assert.InRange(Volume(ring.Result), known, 1.02 * known);
        }

        [Fact]
        public void ConvexHull3Example_ComputesExactHullAndQueries()
        {
            var r = ConvexHull3Example.Run();
            Assert.Equal(ConvexHull3.HullStatus.Success, r.Status);
            Assert.Equal(8, r.VertexCount);
            Assert.Equal(6, r.FacetCount);
            Assert.Equal(12, r.TriangleCount);
            Assert.Equal(new System.Numerics.BigInteger(8), r.ExactVolumeNum);
            Assert.Equal(System.Numerics.BigInteger.One, r.ExactVolumeDen);
            Assert.Equal(-1, r.InsideLoc);
            Assert.Equal(0, r.BoundaryLoc);
            Assert.Equal(1, r.OutsideLoc);
            Assert.Equal(new Vector3d(1, 1, 1), r.SupportCorner);
            Assert.True(r.HullIsConvex);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.HullMesh, true));
        }

        [Fact]
        public void MinkowskiSumExample_ComputesExactPath1AndPath2bSums()
        {
            var r = MinkowskiSumExample.Run();
            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Success, r.ConvexStatus);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.ConvexConvex, r.ConvexPath);
            Assert.Equal(new System.Numerics.BigInteger(8), r.ConvexExactVolumeNum);
            Assert.Equal(System.Numerics.BigInteger.One, r.ConvexExactVolumeDen);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.ConvexMesh, checkSelfIntersections: true));

            Assert.Equal(ExactMeshMinkowskiSum.MinkowskiStatus.Success, r.PatchSweepStatus);
            Assert.Equal(ExactMeshMinkowskiSum.ExecutionPaths.BoundaryPatchSweep, r.PatchSweepPath);
            Assert.Equal(new System.Numerics.BigInteger(325), r.PatchSweepExactVolumeNum);
            Assert.Equal(new System.Numerics.BigInteger(64), r.PatchSweepExactVolumeDen);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.PatchSweepMesh, checkSelfIntersections: true));
        }

        [Fact]
        public void Tutorial05VoxelsWindingAndSolidifyExample_SolidifiesCrackedSoupNestedAndInsideOut()
        {
            var r = Tutorial05VoxelsWindingAndSolidifyExample.CompareVoxelizationVsSolidify();
            Assert.False(r.VoxelClosed);
            Assert.True(r.SolidifyClosed);
            Assert.Equal("", r.SolidifyCleanReason);
            Assert.True(r.SolidifyHausdorffToExact < r.VoxelHausdorffToExact);
            Assert.True(r.SolidifyHausdorffToExact < 0.03);

            var nested = Tutorial05VoxelsWindingAndSolidifyExample.CompareNestedShellRules();
            Assert.True(nested.ProperSucceeded);
            Assert.False(nested.AmbiguousSucceeded);
            Assert.Equal(MeshWindingNumberSolidify.NestingAmbiguous, nested.AmbiguousReason);

            var refInside = Tutorial05VoxelsWindingAndSolidifyExample.VerifyRefusalsAndInsideOut();
            Assert.False(refInside.FoilSucceeded);
            Assert.Equal(MeshWindingNumberSolidify.EmptyResult, refInside.FoilReason);
            Assert.True(refInside.CheckedOk);
            Assert.True(refInside.CheckedReversedAsWhole);
        }

        [Fact]
        public void Tutorial06ImplicitAndLatticesExample_ContoursThinShellsTpmsAndBranchingLoft()
        {
            var shell = Tutorial06ImplicitAndLatticesExample.CompareThinShellContouring();
            Assert.True(shell.ClassicMcComponents > 10);
            Assert.Equal(1, shell.TwoLevelComponents);
            Assert.True(shell.TwoLevelClosed);
            Assert.Equal("", shell.TwoLevelCleanReason);

            var tpms = Tutorial06ImplicitAndLatticesExample.GenerateTpmsLattices();
            Assert.Equal(TpmsStatus.Ok, tpms.GyroidStatus);
            Assert.Equal("", tpms.GyroidCleanReason);
            Assert.Equal(TpmsStatus.Ok, tpms.GradedStatus);
            Assert.True(tpms.GradedTopArea > tpms.GradedBottomArea);

            var loft = Tutorial06ImplicitAndLatticesExample.LoftContoursAndBranchingStack();
            Assert.Equal(ContourLoftStatus.Success, loft.FrustumStatus);
            Assert.Equal("", loft.FrustumCleanReason);
            Assert.Equal(ContourLoftStackStatus.Success, loft.StackStatus);
            Assert.Equal("", loft.StackCleanReason);
        }

        [Fact]
        public void Tutorial07DMesh3ProvenanceAndGeodesicsExample_TracksProvenanceIntrinsicAndExactGeodesics()
        {
            var prov = Tutorial07DMesh3ProvenanceAndGeodesicsExample.InspectInternalsAndProvenance();
            Assert.False(prov.SparseIsCompact);
            Assert.True(prov.CompactIsCompact);
            Assert.Equal(prov.BooleanTriangles, prov.ValidProvenanceCount);
            Assert.Equal("", prov.BooleanCleanReason);

            var intr = Tutorial07DMesh3ProvenanceAndGeodesicsExample.CompareExtrinsicVsIntrinsicDelaunay();
            Assert.True(intr.HasIntegerCoordinates);
            Assert.Equal(0, intr.IntrinsicNegativeCotanEdges);
            Assert.Equal(CommonSubdivisionStatus.Success, intr.SubdivisionStatus);

            var geo = Tutorial07DMesh3ProvenanceAndGeodesicsExample.CompareGeodesicsAndBezier();
            Assert.Equal(PolyhedralGeodesicStatus.Ok, geo.ExactStatus);
            Assert.Equal(GeodesicPathStatus.Success, geo.FlipOutStatus);
            Assert.Equal(GeodesicPathStatus.Success, geo.BezierStatus);
            Assert.True(geo.ExactErrorPct < 1e-10);
            Assert.True(geo.FlipOutErrorPct < 1e-10);
        }

        [Fact]
        public void Tutorial08PointCloudsAndReconstructionExample_ReconstructsFiltersAndWrapsAtUtm()
        {
            var rec = Tutorial08PointCloudsAndReconstructionExample.CompareFastWindingVsPointCloudSurface();
            Assert.Equal(0, rec.ClassicZeroNormalTriangles);
            Assert.Equal(PointCloudNormals.NormalsStatus.Success, rec.CompleteNormalsStatus);
            Assert.Equal(PointCloudSurface.SurfaceStatus.Success, rec.CompleteSurfaceStatus);
            Assert.Equal("", rec.CompleteCleanReason);
            Assert.True(rec.GappedClosed);
            Assert.True(rec.GappedWrapAreaFraction > 0.02);

            var csf = Tutorial08PointCloudsAndReconstructionExample.ClassifyGroundPoints();
            Assert.True(csf.AccuracyPct >= 95.0);

            var utm = Tutorial08PointCloudsAndReconstructionExample.WrapPointCloudAtUtm();
            Assert.Equal("", utm.OriginCleanReason);
            Assert.Equal("", utm.UtmCenterOnCleanReason);
            Assert.Equal(0, utm.UtmCenterOnOutsideCount);
            Assert.True(utm.MaxUtmVsOriginVertexDrift < 1e-6);
        }

        [Fact]
        public void ConvexDecompositionExample_DecomposesLBracketCleanly()
        {
            var r = ConvexDecompositionExample.Run();
            Assert.Equal(ConvexDecompositionStatus.Success, r.Status);
            Assert.Equal(2, r.Pieces.Count);
            Assert.True(r.AllPartsClean);
            Assert.True(r.AllHullsConvexAndClean);
            Assert.True(r.MaxConcavity <= 0.01 * r.ReferenceScale);
        }

        [Fact]
        public void StraightSkeletonExample_FullRoofAndBevelWithHole()
        {
            var r = StraightSkeletonExample.CourtyardRoofAndBevel();
            Assert.Equal(StraightSkeleton2dStatus.Success, r.Skeleton.Status);
            Assert.Equal(10, r.Skeleton.Faces.Count);
            Assert.Equal(PolygonRoofStatus.Success, r.FullRoof.Status);
            Assert.False(r.FullRoof.HasFlatTop);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.FullRoof.Mesh, true));
            Assert.True(Volume(r.FullRoof.Mesh) > 0);

            Assert.Equal(PolygonRoofStatus.Success, r.Bevel.Status);
            Assert.True(r.Bevel.HasFlatTop);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(r.Bevel.Mesh, true));
            Assert.Equal(0.75, r.Bevel.MaxHeight, 12);
            Assert.True(Volume(r.Bevel.Mesh) > 0 && Volume(r.Bevel.Mesh) < Volume(r.FullRoof.Mesh));
        }

        [Fact]
        public void BatchQueriesAndCcdExample_SweepsMovingCubeAgainstStationary()
        {
            MeshSweepCollision hit = BatchQueriesAndCcdExample.SweepMovingCubeAgainstStationary(out MeshSweepStatus status);
            Assert.Equal(MeshSweepStatus.Collision, status);
            Assert.Equal(MeshSweepStatus.Collision, hit.Status);
            Assert.True(hit.EarliestTimeOfImpact >= 0.24 && hit.EarliestTimeOfImpact <= 0.26, $"TOI={hit.EarliestTimeOfImpact}");
            Assert.NotEmpty(hit.Contacts);

            MeshSweepStatus clear = BatchQueriesAndCcdExample.SweepClearWithMinSeparation();
            Assert.Equal(MeshSweepStatus.NoCollision, clear);
        }

        [Fact]
        public void MeshIOExample_WriteAndReadMultiMesh3mf_PreservesBothParts()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                List<DMesh3> parts = MeshIOExample.WriteAndReadMultiMesh3mf(dir);
                Assert.Equal(2, parts.Count);
                foreach (DMesh3 m in parts) {
                    Assert.True(m.IsClosed());
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
                }
                Assert.True(parts[0].CachedBounds.Center.Distance(parts[1].CachedBounds.Center) > 4.0);
                using (var zip = System.IO.Compression.ZipFile.OpenRead(Path.Combine(dir, "plate.3mf")))
                using (var model = new StreamReader(zip.Entries.Single(e => e.FullName.EndsWith(".model")).Open())) {
                    string xml = model.ReadToEnd();
                    Assert.Contains("name=\"part_a\"", xml);
                    Assert.Contains("name=\"part_b\"", xml);
                }
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void MeshIOExample_ReadWithWarnings_CapturesWarningEvent()
        {
            string dir = MeshFormatTestUtil.TempDir();
            try {
                List<string> warnings;
                IOReadResult res = MeshIOExample.ReadWithWarnings(dir, out DMesh3 mesh, out warnings);
                Assert.Equal(IOCode.Ok, res.code);
                Assert.NotNull(mesh);
                Assert.True(mesh.TriangleCount > 0);
                Assert.Contains(warnings, w => w.Contains("after the declared vertices and faces"));
            } finally {
                Directory.Delete(dir, true);
            }
        }

        [Fact]
        public void SolidPlaneCutExample_TagsCutFacesAndCutsMultiplePlanes()
        {
            DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(2, 1, 1)) }.Generate().MakeDMesh();
            SolidPlaneCut tagged = SolidPlaneCutExample.CutWithGroupTag(box, Vector3d.Zero, Vector3d.AxisX);
            Assert.Equal(SolidPlaneCut.CutStatus.Success, tagged.Status);
            Assert.Equal(SolidPlaneCut.HalfKind.Solid, tagged.KeptKind);
            Assert.Equal(SolidPlaneCut.HalfKind.Solid, tagged.RemovedKind);
            Assert.True(tagged.CutGroupID > 0);
            Assert.True(tagged.Kept.HasTriangleGroups);
            Assert.True(tagged.Kept.TriangleIndices().Any(tid => tagged.Kept.GetTriangleGroup(tid) == tagged.CutGroupID));
            Assert.True(tagged.Removed.TriangleIndices().Any(tid => tagged.Removed.GetTriangleGroup(tid) == tagged.CutGroupID));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tagged.Kept, true));
            Assert.Equal("", MeshRobustRepair.NotCleanReason(tagged.Removed, true));

            SolidPlaneCut[] batch = SolidPlaneCutExample.CutMultiplePlanes(box);
            Assert.Equal(2, batch.Length);
            foreach (SolidPlaneCut c in batch) {
                Assert.Equal(SolidPlaneCut.CutStatus.Success, c.Status);
                Assert.Equal(SolidPlaneCut.HalfKind.Solid, c.KeptKind);
                Assert.Equal(SolidPlaneCut.HalfKind.Solid, c.RemovedKind);
                Assert.Equal("", MeshRobustRepair.NotCleanReason(c.Kept, true));
                Assert.Equal("", MeshRobustRepair.NotCleanReason(c.Removed, true));
            }
        }

        [Fact]
        public void MeshConstructionExample_CappedCylinderIsClosedAlongY()
        {
            DMesh3 cyl = MeshConstructionExample.Cylinder();
            Assert.True(cyl.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cyl, true));
            AxisAlignedBox3d bb = cyl.GetBounds();
            Assert.InRange(bb.Min.y, -1e-9, 1e-9);
            Assert.InRange(bb.Max.y, 3.0 - 1e-9, 3.0 + 1e-9);
            double expected = System.Math.PI * 1.5 * 1.5 * 3.0;
            Assert.InRange(Volume(cyl), expected * 0.98, expected * 1.01);
        }

        [Fact]
        public void AnalysisBuildingBlocksExample_ContOrientedBoxFitsRotatedBoxTightly()
        {
            ContOrientedBox3 obb = AnalysisBuildingBlocksExample.FitOrientedBox();
            Assert.True(obb.ResultValid);
            double[] ext = new[] { obb.Box.Extent.x, obb.Box.Extent.y, obb.Box.Extent.z };
            System.Array.Sort(ext);
            Assert.InRange(ext[0], 0.45, 0.55);
            Assert.InRange(ext[1], 0.95, 1.05);
            Assert.InRange(ext[2], 2.95, 3.05);
        }

        [Fact]
        public void Meshing2DExample_ConvexHull2DFindsOuterPolygon()
        {
            ConvexHull2 hull = Meshing2DExample.ConvexHull2D();
            Assert.Equal(2, hull.Dimension);
            Assert.Equal(4, hull.NumSimplices);
            Assert.Equal(4, hull.HullIndices.Length);
            Polygon2d poly = hull.GetHullPolygon();
            Assert.NotNull(poly);
            Assert.Equal(4, poly.VertexCount);
            Assert.Equal(12.0, poly.Area, 12);
        }

        [Fact]
        public void PathSectionExample_SectionsTerrainSolidAndOpenSheet()
        {
            PathSection section = PathSectionExample.Run();
            Assert.Equal(PathSectionStatus.Ok, section.Status);
            Assert.Equal(12.0, section.TotalLength, 12);
            Assert.Equal(3, section.Results.Count);

            // Terrain covers the entire L-shaped path with no gaps.
            Assert.Equal(MeshPathSectionStatus.Ok, section.Results[0].Status);
            Assert.Empty(section.Results[0].Gaps);
            Assert.True(section.Results[0].Segments.Count > 0);

            // Closed solid box spans station [3, 6] on panel 0 only -> 2 gaps [0, 3] and [6, 12], includes vertical walls.
            Assert.Equal(MeshPathSectionStatus.Ok, section.Results[1].Status);
            Assert.Equal(2, section.Results[1].Gaps.Count);
            Assert.Equal(0.0, section.Results[1].Gaps[0].StartStation, 12);
            Assert.Equal(3.0, section.Results[1].Gaps[0].EndStation, 12);
            Assert.Equal(6.0, section.Results[1].Gaps[1].StartStation, 12);
            Assert.Equal(12.0, section.Results[1].Gaps[1].EndStation, 12);
            Assert.Contains(section.Results[1].Segments, s => s.Kind == PathSectionSegmentKind.VerticalCrossing);

            // Open sheet covers [6, 8] on panel 0 and [8, 11] on panel 1 -> gaps [0, 6] and [11, 12].
            Assert.Equal(MeshPathSectionStatus.Ok, section.Results[2].Status);
            Assert.Equal(2, section.Results[2].Gaps.Count);
            Assert.Equal(0.0, section.Results[2].Gaps[0].StartStation, 12);
            Assert.Equal(6.0, section.Results[2].Gaps[0].EndStation, 12);
            Assert.Equal(11.0, section.Results[2].Gaps[1].StartStation, 12);
            Assert.Equal(12.0, section.Results[2].Gaps[1].EndStation, 12);
        }

        [Fact]
        public void TerrainScatteredTINExample_BuildsGuaranteedErrorTin()
        {
            var tin = TerrainScatteredTINExample.Run();
            Assert.Equal(TerrainScatteredTINStatus.Ok, tin.Status);
            Assert.True(tin.MaxErrorMet);
            Assert.True(tin.RawMaxErrorMet);
            Assert.True(tin.AchievedError <= 0.2 + 1e-12);
            Assert.NotNull(tin.Result);
            Assert.True(tin.Result.TriangleCount > 0);
            Assert.True(tin.Result.CheckValidity(false, FailMode.ReturnOnly));
        }

        [Fact]
        public void TerrainBreaklinesExample_KeepsTheLinesAndSaysWhetherTheyFit()
        {
            var tin = TerrainBreaklinesExample.Run();
            Assert.True(tin.MaxErrorMet);
            Assert.Equal(2, tin.BreaklineEdges.Count);
            Assert.True(tin.PointsOutsideDomain > 0);
            Assert.Equal(15, tin.Result.VertexCount, 5.0);
            var raised = TerrainBreaklinesExample.Run(1.0);
            Assert.True(raised.MaxErrorMet);
            Assert.False(raised.LinesAgree);
            Assert.All(raised.LineHeightGap, g => Assert.True(g > 0.8));
        }

        [Fact]
        public void RailSweepExample_HollowChannelAndClosedLoopAreClean()
        {
            RailSweepResult hollow = RailSweepExample.SweepHollowChannel();
            Assert.Equal(RailSweepStatus.Success, hollow.Status);
            Assert.True(hollow.CleanlinessVerified);
            Assert.NotNull(hollow.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(hollow.Mesh));
            Assert.True(Invariance.Volume(hollow.Mesh) > 0.0);
            for (int i = 1; i < hollow.Frames.Count; ++i)
                Assert.True(hollow.Frames[i - 1].Normal.Dot(hollow.Frames[i].Normal) > 0.9);
            var groups = new HashSet<int>();
            foreach (int tid in hollow.Mesh.TriangleIndices())
                groups.Add(hollow.Mesh.GetTriangleGroup(tid));
            Assert.Contains(RailSweepGenerator.WallGroupId, groups);
            Assert.Contains(RailSweepGenerator.HoleWallGroupId, groups);
            Assert.Contains(RailSweepGenerator.StartCapGroupId, groups);
            Assert.Contains(RailSweepGenerator.EndCapGroupId, groups);

            RailSweepResult loop = RailSweepExample.SweepClosedNurbsLoop();
            Assert.Equal(RailSweepStatus.Success, loop.Status);
            Assert.True(loop.CleanlinessVerified);
            Assert.NotNull(loop.Mesh);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(loop.Mesh));
            Assert.True(Invariance.Volume(loop.Mesh) > 0.0);
            Assert.True(loop.Frames[loop.Frames.Count - 1].Normal.Dot(loop.Frames[0].Normal) > 0.9);
        }

        [Fact]
        public void MeshBuffersExample_RoundTripsWindingOffsetGroupsAndPolyMesh()
        {
            var (original, roundTripped) = MeshBuffersExample.RoundTripWithWindingAndOffset();
            Assert.NotNull(roundTripped);
            Assert.Equal(original.VertexCount, roundTripped.VertexCount);
            Assert.Equal(original.TriangleCount, roundTripped.TriangleCount);
            Assert.True(roundTripped.IsClosed());
            Assert.True(roundTripped.CheckValidity(false, FailMode.ReturnOnly));
            double maxErr = 0;
            foreach (int vid in original.VertexIndices())
                maxErr = Math.Max(maxErr, original.GetVertex(vid).Distance(roundTripped.GetVertex(vid)));
            Assert.True(maxErr < 1e-5, $"UTM local float round-trip error {maxErr}");

            IReadOnlyList<SurfaceMeshBuffersFloat> surfaces = MeshBuffersExample.SplitByFaceGroup();
            Assert.Equal(2, surfaces.Count);
            Assert.Equal(10, surfaces[0].GroupId);
            Assert.Equal(20, surfaces[1].GroupId);
            Assert.Equal(12, surfaces[0].Buffers.TriangleCount + surfaces[1].Buffers.TriangleCount);

            float[] soup = MeshBuffersExample.ExportTriangleSoup(original);
            Assert.Equal(9 * original.TriangleCount, soup.Length);

            var (poly, triBuf) = MeshBuffersExample.PolygonMeshBuffers();
            Assert.Equal(5, poly.VertexCount);
            Assert.Equal(2, poly.FaceCount);
            Assert.Equal(3, triBuf.TriangleCount);
        }

        [Fact]
        public void SystemNumericsInteropExample_ConvertsVectorsPlanesFramesAndSpans()
        {
#if NET8_0_OR_GREATER
            SystemNumericsInteropExample.Summary s = SystemNumericsInteropExample.Run();
            Assert.True(s.DirectFloatError > 0.1, $"expected direct UTM float error > 0.1, got {s.DirectFloatError}");
            Assert.Equal(0.0, s.OffsetFloatError, 12);
            Assert.Equal(s.UtmExpected, s.UtmRoundTripped);
            Assert.Equal(s.PlaneG3Distance, s.PlaneDotCoordinate, 5);
            Assert.True(
                System.Math.Abs(s.FrameTransformedByMatrix4x4.X - s.FrameTransformedByG3.x) < 1e-5 &&
                System.Math.Abs(s.FrameTransformedByMatrix4x4.Y - s.FrameTransformedByG3.y) < 1e-5 &&
                System.Math.Abs(s.FrameTransformedByMatrix4x4.Z - s.FrameTransformedByG3.z) < 1e-5);
            Assert.Equal(new Vector3f(14f, 25f, 36f), s.SpanMutatedVertex);
#endif
        }

        [Fact]
        public void MeshSlicerAndOverhangExample_SlicesHollowBoxAndDetectsOverhangMinimum()
        {
            var (slicer, overhangs) = MeshSlicerAndOverhangExample.Run();
            Assert.Equal(MeshSlicerStatus.Success, slicer.Status);
            Assert.Equal(8, slicer.Layers.Count);
            Assert.Equal(0, slicer.OpenSliceCount);
            Assert.Equal(16.0, slicer.Layers[0].Area, 12);
            Assert.Equal(12.0, slicer.Layers[3].Area, 12);
            Assert.Single(slicer.Layers[3].Polygons[0].Holes);

            Assert.Equal(OverhangAnalysisStatus.Success, overhangs.Status);
            Assert.Equal(4, overhangs.OverhangTriangleIds.Count);
            Assert.Single(overhangs.OverhangIslands);
            Assert.Single(overhangs.UnsupportedMinima);
            Assert.Equal(1.0, overhangs.UnsupportedMinima[0].Height, 12);
        }

        [Fact]
        public void SubdivisionExample_CatmullClarkAndLoop()
        {
            DPolyMesh cube = SubdivisionExample.CatmullClarkCubeWithCrease(out Vector3d[] normals);
            Assert.NotNull(cube);
            Assert.True(cube.IsAllQuads());
            Assert.Equal(96, cube.FaceCount);
            Assert.Equal(cube.VertexCount, normals.Length);
            Assert.All(normals, n => Assert.InRange(n.Length, 0.999999, 1.000001));
            for (int v = 0; v < 4; ++v)
                Assert.Equal(0.0, cube.GetVertex(v).z, 14);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(cube.ToDMesh3(out _)));

            DMesh3 oct = SubdivisionExample.LoopOctahedron();
            Assert.NotNull(oct);
            Assert.Equal(8 * 16, oct.TriangleCount);
            Assert.True(oct.IsClosed());
            Assert.True(oct.HasTriangleGroups && oct.HasVertexNormals);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(oct));
        }

        [Fact]
        public void MeshPbrHelpersExample_TangentsLayoutAndBake()
        {
            var mesh = new DMesh3();
            mesh.EnableVertexNormals(Vector3f.AxisZ);
            mesh.EnableVertexUVs(Vector2f.Zero);
            int v0 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(0, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.1f, 0.1f)));
            int v1 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(1, 0, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.1f)));
            int v2 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(1, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.9f, 0.9f)));
            int v3 = mesh.AppendVertex(new NewVertexInfo(new Vector3d(0, 1, 0), Vector3f.AxisZ, Vector3f.One, new Vector2f(0.1f, 0.9f)));
            mesh.AppendTriangle(v0, v1, v2);
            mesh.AppendTriangle(v0, v2, v3);

            MeshRenderLayout layout = MeshPbrHelpersExample.BuildTangentsAndLayout(mesh, out MeshTangents tangents);
            Assert.Equal(MeshTangentsStatus.Success, tangents.Status);
            Assert.Equal(layout.VertexCount * 4, layout.Tangents.Length);
            Assert.Equal(2, layout.TriangleCount);
            Assert.InRange(Math.Abs(layout.Tangents[0] - 1.0f), 0.0f, 1e-5f);
            Assert.Equal(1.0f, layout.Tangents[3]);

            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 25 }.Generate().MakeDMesh();
            DMesh3 opt = MeshPbrHelpersExample.OptimizeLayout(sphere, out MeshLayoutOptimizerStatus lStatus, out VertexCacheStats before, out VertexCacheStats after);
            Assert.Equal(MeshLayoutOptimizerStatus.Success, lStatus);
            Assert.Equal(sphere.TriangleCount, opt.TriangleCount);
            Assert.True(opt.IsClosed());
            Assert.True(after.AcmrLru < before.AcmrLru);
            Assert.True(after.AcmrLru < 0.75);

            MeshAttributeBaker baker = MeshPbrHelpersExample.BakeMaps(mesh, mesh, resolution: 32);
            Assert.Equal(MeshAttributeBakerStatus.Success, baker.Status);
            Assert.True(baker.CoveredTexelCount > 100);
            Assert.Equal(32 * 32 * 3, baker.TangentSpaceNormals.Length);
            Assert.Equal(32 * 32, baker.AmbientOcclusion.Length);
            Assert.Equal(32 * 32, baker.SignedHeight.Length);
            Assert.Equal(32 * 32, baker.Curvature.Length);
        }

        [Fact]
        public void BoundedMeshIOExample_LeavesStreamOpenAndEnforcesLimits()
        {
            MeshReadDiagnostics diag = BoundedMeshIOExample.RoundTripAndGuard(
                out bool openAfterWrite,
                out bool openAfterRead,
                out MeshReadDiagnostics capped);

            Assert.True(openAfterWrite);
            Assert.True(openAfterRead);
            Assert.True(diag.Ok, diag.Error);
            Assert.Equal(IOCode.Ok, diag.Result.code);
            Assert.False(diag.Cancelled);
            Assert.False(diag.LimitExceeded);
            Assert.True(diag.BytesRead > 0);
            Assert.Single(diag.Meshes);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(diag.Meshes[0], true));

            Assert.False(capped.Ok);
            Assert.True(capped.LimitExceeded);
            Assert.False(capped.Cancelled);
            Assert.Equal(IOCode.FileParsingError, capped.Result.code);
            Assert.Contains("MaxTriangles", capped.Error);
            Assert.Empty(capped.Meshes);
        }

        [Fact]
        public void ThreeMFExtensionsExample_RoundTripsExtensionsAndCleanBeamLattice()
        {
            List<DMesh3> meshes;
            DMesh3 latticeMesh;
            ThreeMFExtensionData ext = ThreeMFExtensionsExample.RoundTripManufacturingPackage(out meshes, out latticeMesh);
            Assert.Equal(2, meshes.Count);
            Assert.True(meshes[0].HasTriangleGroups);
            Assert.Equal(2, ext.PropertyGroups.Count);
            Assert.Equal(2, ext.Meshes[0].TriangleSets.Count);
            Assert.Equal("Shell", ext.Meshes[0].TriangleSets[0].Name);
            Assert.Equal("Core", ext.Meshes[0].TriangleSets[1].Name);
            Assert.Single(ext.BeamLattices);
            Assert.True(latticeMesh.IsClosed());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(latticeMesh, checkSelfIntersections: true));
        }

        [Fact]
        public void SolidOpsFacadeExample_RunsSafeSolidAndMeshFacade()
        {
            var (result, summary) = SolidOpsFacadeExample.RunSolidWorkflow();
            Assert.NotNull(result);
            Assert.NotNull(summary);
            Assert.True(summary.IsClosed);
            Assert.Equal(0, summary.BoundaryEdgeCount);
            Assert.True(result.HasVertexNormals);
            Assert.True(result.TriangleCount <= 48);
            Assert.True(Invariance.AllFinite(result));
            Assert.Equal("", summary.NotCleanReason);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(result, checkSelfIntersections: true));
            Assert.Equal(10.0, summary.Volume, 6);
        }

        [Fact]
        public void SolidOpsFacadeExample_RepairToSolidTellsARoughShell()
        {
            DMesh3 open = new GridBox3Generator { EdgeVertices = 4 }.Generate().MakeDMesh();
            open.RemoveTriangle(0);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(SolidOpsFacadeExample.RepairToSolid(open), checkSelfIntersections: true));
            // (a beam, and a large sheet that goes through it)
            DMesh3 beam = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.5, 0.05, 0.05)), EdgeVertices = 2 }.Generate().MakeDMesh();
            int a = beam.AppendVertex(new Vector3d(-0.2, -0.25, 0)), b = beam.AppendVertex(new Vector3d(0.2, -0.25, 0)), c = beam.AppendVertex(new Vector3d(0.2, 0.25, 0)), d = beam.AppendVertex(new Vector3d(-0.2, 0.25, 0));
            beam.AppendTriangle(a, b, c);
            beam.AppendTriangle(a, c, d);
            Assert.Contains("rough shell", Assert.Throws<InvalidOperationException>(() => SolidOpsFacadeExample.RepairToSolid(beam)).Message);
        }

        [Fact]
        public void TerrainTilePyramidExample_BuildsValidPyramidAndWalls()
        {
#pragma warning disable G3EXP006
            TerrainTilePyramid pyramid = TerrainTilePyramidExample.BuildPyramid();
            Assert.Equal(TerrainTilePyramidStatus.Ok, pyramid.Status);
            Assert.Equal(4, pyramid.TilesX);
            Assert.Equal(4, pyramid.TilesY);
            Assert.Equal(3, pyramid.LevelCount);
            TerrainTile t = pyramid.GetTile(1, 1, 0);
            Assert.True(t.HasData);
            Assert.True(t.SurfaceError <= t.GuaranteedError);
            Assert.True(t.SurfaceMesh.TriangleCount > 0);
            Assert.True(t.MeshWithWalls.TriangleCount > t.SurfaceMesh.TriangleCount);
            Assert.True(t.MeshWithWalls.CheckValidity(false, FailMode.ReturnOnly));
            TerrainTileUpdateResult update = TerrainTilePyramidExample.DigAndUpdate(pyramid);
            Assert.Equal(TerrainTilePyramidStatus.Ok, update.Status);
            Assert.Equal(3, update.RebuiltTiles);
            string dir = Path.Combine(Path.GetTempPath(), "g3_tiles_doc_" + Guid.NewGuid().ToString("N"));
            try {
                TerrainTile3DTilesResult export = TerrainTilePyramidExample.Export3DTiles(pyramid, dir);
                Assert.Equal(TerrainTilePyramidStatus.Ok, export.Status);
                Assert.True(File.Exists(export.TilesetPath));
                Assert.Equal(48, export.TileFileCount);
            } finally {
                if (Directory.Exists(dir)) Directory.Delete(dir, true);
            }
#pragma warning restore G3EXP006
        }

        [Fact]
        public void TerrainBuildingPadExample_BalancesCutAndFill()
        {
#pragma warning disable G3EXP008
            TerrainBuildingPad pad = TerrainBuildingPadExample.SolveBalancedPad();
            Assert.Equal(TerrainBuildingPadStatus.Ok, pad.Status);
            // Fixed (i,j)-(i+1,j+1) diagonal triangulation introduces tiny (~4e-4) left-right corner asymmetry.
            Assert.True(Math.Abs(pad.PadElevation) < 1e-3);
            Assert.True(pad.CutVolume > 0.0 && pad.FillVolume > 0.0);
            Assert.True(Math.Abs(pad.EarthBalance) / pad.FillVolume < 1e-6);
            Assert.NotNull(pad.ChangedWindow);
#pragma warning restore G3EXP008
        }
    }
}
