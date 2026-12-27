using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> Source and group labels that were wrong in long chains of operations (#3930, bug hunt G5 chains) </summary>
    public class SourceLabelChainsTests
    {
        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1, int baseGroup, bool perFaceGroups)
        {
            DMesh3 m = new DMesh3();
            if (baseGroup >= 0)
                m.EnableTriangleGroups(0);
            int v0 = m.AppendVertex(new Vector3d(x0, y0, z0));
            int v1 = m.AppendVertex(new Vector3d(x1, y0, z0));
            int v2 = m.AppendVertex(new Vector3d(x1, y1, z0));
            int v3 = m.AppendVertex(new Vector3d(x0, y1, z0));
            int v4 = m.AppendVertex(new Vector3d(x0, y0, z1));
            int v5 = m.AppendVertex(new Vector3d(x1, y0, z1));
            int v6 = m.AppendVertex(new Vector3d(x1, y1, z1));
            int v7 = m.AppendVertex(new Vector3d(x0, y1, z1));
            int[,] faces = new int[,] {
                { v0, v3, v2, v1 },
                { v4, v5, v6, v7 },
                { v0, v1, v5, v4 },
                { v2, v3, v7, v6 },
                { v0, v4, v7, v3 },
                { v1, v2, v6, v5 }
            };
            for (int f = 0; f < 6; ++f) {
                int g = baseGroup >= 0 ? (perFaceGroups ? baseGroup + f : baseGroup) : 0;
                m.AppendTriangle(faces[f, 0], faces[f, 1], faces[f, 2], g);
                m.AppendTriangle(faces[f, 0], faces[f, 2], faces[f, 3], g);
            }
            return m;
        }

        static Vector3d TriNormal(DMesh3 m, int tid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            m.GetTriVertices(tid, ref a, ref b, ref c);
            return (b - a).Cross(c - a).Normalized;
        }

        [Fact]
        public void SourceTracker_FlushRib_TopFaceStaysThePlates()
        {
            DMesh3 plate = MakeBox(0, 0, 0, 10, 10, 4, 10, true);
            DMesh3 rib = MakeBox(2, 2, 4, 4, 4, 8, 20, true);
            ExactMeshImprint imprint = new ExactMeshImprint {
                Target = plate,
                Cutter = rib
            };
            Assert.True(imprint.Compute());
            DMesh3 imprintedPlate = imprint.Result;

            SourceTracker tracker = new SourceTracker(plate, rib);
            SourceMap traced = tracker.Trace(imprintedPlate);

            int wrongMesh = 0;
            int wrongOrientation = 0;
            foreach (int tid in imprintedPlate.TriangleIndices()) {
                Assert.Equal(SourceKind.On, traced.Kind(tid));
                TriangleProvenance p = traced.Primary(tid);
                if (p.MeshIndex != 0)
                    wrongMesh++;
                if (p.Reversed)
                    wrongOrientation++;
            }

            DMesh3 hole = MakeBox(7, 7, -1, 9, 9, 5, 30, false);
            ExactMeshBoolean cut = new ExactMeshBoolean(imprintedPlate, hole, ExactMeshBoolean.Operations.Difference) {
                TrackSources = true,
                SimplifyFlatRegions = false
            };
            Assert.True(cut.Compute());
            SourceMap composed = cut.Sources.Compose(traced, SourceMap.Identity(hole, 2));
            int composedRibEntries = 0;
            foreach (int tid in cut.Result.TriangleIndices()) {
                if (composed.Kind(tid) != SourceKind.On)
                    continue;
                for (int i = 0; i < composed.SourceCount(tid); ++i) {
                    if (composed.Source(tid, i).MeshIndex == 1)
                        composedRibEntries++;
                }
            }

            Assert.Equal(0, wrongMesh);
            Assert.Equal(0, wrongOrientation);
            Assert.Equal(0, composedRibEntries);
        }

        [Fact]
        public void Pipeline_SourcesOfAThinPlate_NotTheFarSide()
        {
            DMesh3 plate = new DMesh3();
            plate.EnableTriangleGroups(0);
            int v0 = plate.AppendVertex(new Vector3d(0, 0, 0.001));
            int v1 = plate.AppendVertex(new Vector3d(10, 0, 0.001));
            int v2 = plate.AppendVertex(new Vector3d(10, 10, 0.001));
            int v3 = plate.AppendVertex(new Vector3d(0, 10, 0.001));
            int v4 = plate.AppendVertex(new Vector3d(0, 0, 0.02));
            int v5 = plate.AppendVertex(new Vector3d(10, 0, 0.02));
            int v6 = plate.AppendVertex(new Vector3d(10, 10, 0.02));
            int v7 = plate.AppendVertex(new Vector3d(0, 10, 0.02));
            int vc = plate.AppendVertex(new Vector3d(5, 5, 0.02));
            plate.AppendTriangle(v0, v3, v2, 10);
            plate.AppendTriangle(v0, v2, v1, 10);
            plate.AppendTriangle(v4, v5, vc, 20);
            plate.AppendTriangle(v5, v6, vc, 20);
            plate.AppendTriangle(v6, v7, vc, 20);
            plate.AppendTriangle(v7, v4, vc, 20);
            plate.AppendTriangle(v0, v1, v5, 30);
            plate.AppendTriangle(v0, v5, v4, 30);
            plate.AppendTriangle(v1, v2, v6, 30);
            plate.AppendTriangle(v1, v6, v5, 30);
            plate.AppendTriangle(v2, v3, v7, 30);
            plate.AppendTriangle(v2, v7, v6, 30);
            plate.AppendTriangle(v3, v0, v4, 30);
            plate.AppendTriangle(v3, v4, v7, 30);

            DMesh3 block = MakeBox(-2, 0, -2, 0, 10, 2, 40, false);
            Quaterniond q = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 17.0);
            MeshTransforms.Rotate(plate, Vector3d.Zero, q);
            MeshTransforms.Rotate(block, Vector3d.Zero, q);

            SolidBooleanPipeline pipeline = new SolidBooleanPipeline(plate, block, ExactMeshBoolean.Operations.Union) {
                TrackSources = true,
                InputGrid = 1.0 / 32.0,
                TargetTriangleCount = 24
            };
            Assert.True(pipeline.Compute());
            Assert.Equal(SolidBooleanPipeline.PipelineStatus.Success, pipeline.Status);
            Assert.True(pipeline.Report.Clean);
            Assert.NotNull(pipeline.Sources);

            DMesh3[] inputs = new DMesh3[] { plate, block };
            int oppositeOrientationCount = 0;
            foreach (int tid in pipeline.Result.TriangleIndices()) {
                if (pipeline.Sources.Kind(tid) != SourceKind.On)
                    continue;
                Vector3d rn = TriNormal(pipeline.Result, tid);
                for (int i = 0; i < pipeline.Sources.SourceCount(tid); ++i) {
                    TriangleProvenance p = pipeline.Sources.Source(tid, i);
                    Vector3d sn = TriNormal(inputs[p.MeshIndex], p.SourceTriangle);
                    if (p.Reversed)
                        sn = -sn;
                    if (rn.Dot(sn) < -0.5)
                        oppositeOrientationCount++;
                }
            }

            Assert.Equal(0, oppositeOrientationCount);
        }

        // thin plates with bumps, joined to a block, cut by one or cut out of one, and reduced: a source holds its triangle and faces the same way
        [Fact]
        public void Pipeline_SourcesOfThinPlates_HoldTheirTrianglesAndFaceTheSameWay()
        {
            int reversed = 0, carried = 0;
            for (int seed = 0; seed < 120; ++seed) {
                var random = new Random(seed);
                double thickness = new[] { 0.002, 0.01, 0.02, 0.1, 1 }[random.Next(5)];
                DMesh3 plate = Grid(Vector3d.Zero, new Vector3d(10, 10, thickness), random.Next(1, 6));
                foreach (int v in plate.VertexIndices().ToArray()) {
                    Vector3d p = plate.GetVertex(v);
                    if (p.x > 0 && p.x < 10 && p.y > 0 && p.y < 10 && p.z > thickness / 2 && random.Next(3) == 0)
                        plate.SetVertex(v, p + new Vector3d(0, 0, thickness * 0.3 * random.NextDouble()));
                }
                DMesh3 block = Grid(new Vector3d(-2, 0, -2), new Vector3d(random.Next(0, 4), 10 - random.Next(0, 3), 2), random.Next(1, 4));
                Quaterniond q = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 17.0);
                MeshTransforms.Rotate(plate, Vector3d.Zero, q);
                MeshTransforms.Rotate(block, Vector3d.Zero, q);
                DMesh3[] inputs = seed % 2 == 0 ? new[] { plate, block } : new[] { block, plate };
                var operation = new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Difference, ExactMeshBoolean.Operations.Intersection }[random.Next(3)];
                var pipeline = new SolidBooleanPipeline(inputs[0], inputs[1], operation) { TrackSources = true, InputGrid = 1.0 / 32.0, TargetFraction = 0.3 + 0.5 * random.NextDouble() };
                if (pipeline.Compute() == false || pipeline.Result == null)
                    continue;
                foreach (int tid in pipeline.Result.TriangleIndices()) {
                    SourceKind kind = pipeline.Sources.Kind(tid);
                    Assert.NotEqual(SourceKind.Unknown, kind);
                    carried += kind == SourceKind.Carried ? 1 : 0;
                    if (kind != SourceKind.On || pipeline.Sources.SourceCount(tid) != 1)
                        continue;
                    TriangleProvenance p = pipeline.Sources.Primary(tid);
                    reversed += p.Reversed ? 1 : 0;
                    for (int j = 0; j < 3; ++j)
                        Assert.True(MeshQueries.TriDistanceSqr(inputs[p.MeshIndex], p.SourceTriangle, pipeline.Result.GetTriVertex(tid, j))
                            <= pipeline.Sources.Tolerance * pipeline.Sources.Tolerance * 1.01, $"seed {seed} triangle {tid}: not on its source");
                    // (tiny triangles can be turned over by the rounding of their corners)
                    double facing = TriNormal(inputs[p.MeshIndex], p.SourceTriangle).Dot(TriNormal(pipeline.Result, tid)) * (p.Reversed ? -1 : 1);
                    Assert.True(facing > -0.5 || pipeline.Result.GetTriArea(tid) < 1e-4, $"seed {seed} triangle {tid}: on the far side");
                }
            }
            Assert.True(reversed > 100 && carried > 100, reversed + " reversed, " + carried + " carried");
        }

        static DMesh3 Grid(Vector3d min, Vector3d max, int divisions)
        {
            var g = new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = divisions + 1 };
            g.Generate();
            return g.MakeDMesh();
        }

        [Fact]
        public void Pipeline_BatchedCoplanarPlates_GroupOfTheLowestInput()
        {
            List<DMesh3> plates = new List<DMesh3>(24);
            int[] offsets = new int[24];
            for (int i = 0; i < 24; ++i) {
                int r = 23 - i;
                double x0 = (r % 6) * 0.5;
                double y0 = (r / 6) * 0.5;
                plates.Add(MakeBox(x0, y0, 0, x0 + 6.0, y0 + 6.0, 2.0, 1, false));
                offsets[i] = (i + 1) * 10;
            }

            SolidBooleanPipeline singlePass = new SolidBooleanPipeline(plates, ExactMeshBoolean.Operations.Union) {
                PreserveTriangleGroups = true,
                GroupOffsets = offsets,
                BatchUnion = SolidBooleanPipeline.BatchUnionModes.Off
            };
            SolidBooleanPipeline batchedAuto = new SolidBooleanPipeline(plates, ExactMeshBoolean.Operations.Union) {
                PreserveTriangleGroups = true,
                GroupOffsets = offsets,
                BatchUnion = SolidBooleanPipeline.BatchUnionModes.Auto
            };

            Assert.True(singlePass.Compute());
            Assert.True(batchedAuto.Compute());
            Assert.True(singlePass.Report.Clean);
            Assert.True(batchedAuto.Report.Clean);

            double areaGroup11Single = 0;
            foreach (int tid in singlePass.Result.TriangleIndices()) {
                if (singlePass.Result.GetTriangleGroup(tid) == 11)
                    areaGroup11Single += singlePass.Result.GetTriArea(tid);
            }
            double areaGroup11Batched = 0;
            foreach (int tid in batchedAuto.Result.TriangleIndices()) {
                if (batchedAuto.Result.GetTriangleGroup(tid) == 11)
                    areaGroup11Batched += batchedAuto.Result.GetTriArea(tid);
            }

            Assert.True(Math.Abs(areaGroup11Single - 96.0) < 1e-3);
            Assert.True(Math.Abs(areaGroup11Batched - 96.0) < 1e-3);
        }
    }
}
