// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// Showcase A ("Site Model"): end-to-end civil &amp; architectural workflow from UTM Zone 32N
    /// procedural height grid + breaklines (ConstrainedDelaunayMesh2), certified slope grading (TerrainSlopeDesign
    /// with LocalFrame), cut/fill volume cross-checking (TerrainVolumeDifference vs ExactMeshBoolean),
    /// extruded building massing (MeshExtrudeMesh), hollowed cellular plinth (MeshMiteredOffset +
    /// TpmsLattice), 3MF/GLB interchange (StandardMeshWriter/Reader), and subsurface tetrahedralization
    /// (MeshTetrahedralization + TetMeshWriter).
    /// </summary>
    public static class SiteModelShowcaseExample
    {
        public sealed class TerrainAndGradingResult
        {
            public Vector3d UtmOrigin;
            public Vector2d UsedLocalOrigin;
            public bool LocalFrameFallback;
            public DMesh3 UtmTerrainTin;
            public DMesh3 LocalExistingTin;
            public DMesh3 GradedDesignComposite;
            public DMesh3 SlopeRegion;
            public DMesh3 PadTin;
            public List<CatchLine> CatchLines;
            public List<Vector3d> LocalToePolyline;
            public DMesh3 ExistingSolid;
            public DMesh3 DesignSolid;

            public int TerrainTriangles;
            public int BreaklineSegments;
            public double SlopeDesignCutVolume;
            public double SlopeDesignFillVolume;
            public double SlopeDiffCutVolume;
            public double SlopeDiffFillVolume;
            public double PadDiffCutVolume;
            public double PadDiffFillVolume;
            public int TerrainDiffBeforeOverlaps;
            public int TerrainDiffAfterOverlaps;
            public int PadDiffAfterOverlaps;
            public double TerrainDiffCutVolume;
            public double TerrainDiffFillVolume;
            public double ExactBooleanCutVolume;
            public double ExactBooleanFillVolume;
            public double CutVolumeRelativeDiff;
            public double FillVolumeRelativeDiff;
            public string ExistingSolidCleanReason;
            public string DesignSolidCleanReason;
        }

        public sealed class BuildingsAndPrintModelResult
        {
            public DMesh3 SiteWithBuildingsSolid;
            public DMesh3 PrintablePlinthFrame;
            public DMesh3 PrintableGyroidCore;
            public DMesh3 PrintableAssemblySolid;
            public DMesh3 Reloaded3mfMesh;
            public DMesh3 ReloadedGlbMesh;

            public string SiteCleanReason;
            public string PrintableAssemblyCleanReason;
            public double PrintableVolume;
            public int PrintableTriangles;
            public int Reloaded3mfTriangles;
            public int ReloadedGlbTriangles;
            public double Reloaded3mfVolDiffPct;
            public double ReloadedGlbVolDiffPct;
            public double DirectUtmFloat32LossMeters;
            public double LocalFrameFloat32LossMeters;
        }

        public sealed class SubsurfaceTetResult
        {
            public MeshTetrahedralization.TetStatus Status;
            public TetMesh3 TetMesh;
            public TetMeshMarkers Markers;
            public string Msh41Text;
            public int VertexCount;
            public int TetCount;
            public int InvertedTetCount;
            public double MinDihedralDeg;
        }

        public static readonly Vector3d DefaultUtmOrigin = new Vector3d(632000.0, 5712000.0, 100.0);

        public static double EvaluateHillsideZ(double localX, double localY)
        {
            return 0.08 * localX + 0.04 * localY + 0.35 * Math.Sin(0.1 * localX) * Math.Cos(0.1 * localY);
        }

        public static List<Vector3d> BuildPadAndRoadToe(Vector3d origin, double scale = 1.0, double angleRad = 0.0)
        {
            double cosA = Math.Cos(angleRad), sinA = Math.Sin(angleRad);
            // Closed CCW pad polygon [-10, 10] x [-8, 8] at z=0 with attached sloped access apron toward (-22, -4) descending 0.8 m.
            double[,] raw = {
                { -10.0, -8.0,  0.0 },
                {  10.0, -8.0,  0.0 },
                {  10.0,  8.0,  0.0 },
                { -10.0,  8.0,  0.0 },
                { -10.0,  1.5,  0.0 },
                { -22.0, -1.5, -0.8 },
                { -22.0, -7.5, -0.8 },
                { -10.0, -4.5,  0.0 }
            };
            var pts = new List<Vector3d>(raw.GetLength(0));
            for (int i = 0; i < raw.GetLength(0); ++i) {
                double lx = scale * raw[i, 0];
                double ly = scale * raw[i, 1];
                double lz = scale * raw[i, 2];
                double rx = cosA * lx - sinA * ly;
                double ry = sinA * lx + cosA * ly;
                pts.Add(origin + new Vector3d(rx, ry, lz));
            }
            return pts;
        }

        /// <summary>
        /// Stage 1 &amp; 2: Builds the 2.5D CDT terrain TIN with ridge/swale breaklines at UTM coordinates
        /// and grades a pad + access apron using TerrainSlopeDesign (LocalFrame = true).
        /// </summary>
        public static DMesh3 BuildUtmTerrainTin(
            Vector3d origin,
            out int breaklineSegments,
            double scale = 1.0,
            double angleRad = 0.0)
        {
            double cosA = Math.Cos(angleRad), sinA = Math.Sin(angleRad);
            Func<double, double, Vector3d> toWorld = (lx, ly) => {
                double z = EvaluateHillsideZ(lx, ly);
                double sx = scale * lx, sy = scale * ly, sz = scale * z;
                double rx = cosA * sx - sinA * sy;
                double ry = sinA * sx + cosA * sy;
                return origin + new Vector3d(rx, ry, sz);
            };

            // <snippet:site_cdt_terrain>
            var input = new ConstrainedMesh2Input();
            int nx = 13, ny = 10;
            double x0 = -40.0, x1 = 40.0, y0 = -30.0, y1 = 30.0;
            var outerIndices = new List<int>();
            var heights = new List<double>();

            for (int j = 0; j < ny; ++j) {
                double ly = y0 + (y1 - y0) * j / (ny - 1);
                for (int i = 0; i < nx; ++i) {
                    double lx = x0 + (x1 - x0) * i / (nx - 1);
                    Vector3d w = toWorld(lx, ly);
                    input.Points.Add(new Vector2d(w.x, w.y));
                    heights.Add(w.z);
                }
            }
            // Enforce outer perimeter edges explicitly in CCW order.
            for (int i = 0; i < nx - 1; ++i) outerIndices.Add(i);
            for (int j = 0; j < ny - 1; ++j) outerIndices.Add(j * nx + (nx - 1));
            for (int i = nx - 1; i > 0; --i) outerIndices.Add((ny - 1) * nx + i);
            for (int j = ny - 1; j > 0; --j) outerIndices.Add(j * nx);
            input.Rings.Add(new Mesh2Ring(outerIndices.ToArray()));

            // Add diagonal swale breakline segments across the site.
            double[,] swaleCoords = {
                { -32.0, -20.0 }, { -12.0, -8.0 }, { 8.0, 4.0 }, { 28.0, 18.0 }
            };
            int baseIdx = input.Points.Count;
            for (int k = 0; k < swaleCoords.GetLength(0); ++k) {
                Vector3d w = toWorld(swaleCoords[k, 0], swaleCoords[k, 1]);
                input.Points.Add(new Vector2d(w.x, w.y));
                heights.Add(w.z - 0.15 * scale);
            }
            for (int k = 0; k < swaleCoords.GetLength(0) - 1; ++k)
                input.Segments.Add(new Mesh2Segment(baseIdx + k, baseIdx + k + 1, marker: 10));

            input.Heights = heights;
            var cdt = new ConstrainedDelaunayMesh2 { ResolveCrossings = true };
            ConstrainedTriangulation2Result cdtResult = cdt.Compute(input);
            if (cdtResult.Status != Triangulation2Status.Success)
                throw new InvalidOperationException("CDT terrain failed: " + cdtResult.FailureDetail);
            DMesh3 utmTerrain = cdtResult.Mesh.ToDMesh3(labelsAsGroups: false);
            // </snippet:site_cdt_terrain>

            breaklineSegments = input.Segments.Count;
            return utmTerrain;
        }

        /// <summary>
        /// Grades the UTM terrain, extracts watertight ExistingSolid and DesignSolid in the local frame,
        /// and cross-checks TerrainVolumeDifference against 3D ExactMeshBoolean cut and fill solids.
        /// </summary>
        public static TerrainAndGradingResult RunTerrainGradingAndVolumeCheck(
            Vector3d? utmOrigin = null,
            double scale = 1.0,
            double angleRad = 0.0)
        {
            Vector3d origin = utmOrigin ?? DefaultUtmOrigin;
            int breaklineSegs;
            DMesh3 utmTerrain = BuildUtmTerrainTin(origin, out breaklineSegs, scale, angleRad);
            List<Vector3d> toeWorld = BuildPadAndRoadToe(origin, scale, angleRad);

            // <snippet:site_slope_design>
            var slopeDesign = new TerrainSlopeDesign {
                Toes = {
                    SlopeToe.Constant(toeWorld, closed: true, side: SlopeToe.Sides.Outside,
                        slope: SlopeSpec.Ratio(1.5))
                },
                Terrain = utmTerrain,
                Direction = TerrainSlopeDesign.Directions.Auto,
                Tolerance = 0.05 * scale,
                BuildComposite = true,
                LocalFrame = true
            };
            bool ok = slopeDesign.Compute();
            if (!ok || slopeDesign.Status != TerrainSlopeDesign.Statuses.Success)
                throw new InvalidOperationException("TerrainSlopeDesign failed: " + slopeDesign.Status + " - " + slopeDesign.Message);
            // </snippet:site_slope_design>

            Vector3d shiftXY = new Vector3d(-slopeDesign.UsedOrigin.x, -slopeDesign.UsedOrigin.y, -origin.z);
            DMesh3 localTerrain = TranslateCopy(utmTerrain, shiftXY);
            List<Vector3d> localToe = new List<Vector3d>(toeWorld.Count);
            foreach (Vector3d p in toeWorld)
                localToe.Add(p + shiftXY);

            // Build cut & fill tool prisms from exact slope cone envelopes + graded pad/road floor.
            double datumZ = -14.0 * scale;
            double ceilingZ = 14.0 * scale;

            var cutDesign = new TerrainSlopeDesign {
                Toes = {
                    SlopeToe.Constant(localToe, closed: true, side: SlopeToe.Sides.Outside,
                        slope: SlopeSpec.Ratio(1.5))
                },
                Direction = TerrainSlopeDesign.Directions.Cut,
                HeightLimit = 10.0 * scale,
                Tolerance = 0.05 * scale,
                BuildComposite = false,
                LocalFrame = false
            };
            if (!cutDesign.Compute() || cutDesign.Status != TerrainSlopeDesign.Statuses.Success)
                throw new InvalidOperationException("Cut cone build failed: " + cutDesign.Message);

            var fillDesign = new TerrainSlopeDesign {
                Toes = {
                    SlopeToe.Constant(localToe, closed: true, side: SlopeToe.Sides.Outside,
                        slope: SlopeSpec.Ratio(1.5))
                },
                Direction = TerrainSlopeDesign.Directions.Fill,
                HeightLimit = -10.0 * scale,
                Tolerance = 0.05 * scale,
                BuildComposite = false,
                LocalFrame = false
            };
            if (!fillDesign.Compute() || fillDesign.Status != TerrainSlopeDesign.Statuses.Success)
                throw new InvalidOperationException("Fill cone build failed: " + fillDesign.Message);

            DMesh3 padTin = TriangulatePlanarPolygonTo3D(localToe);
            DMesh3 existingSolid = ExtrudeHeightfieldToZ(localTerrain, datumZ, upDirection: false);
            DMesh3 padCutPrism = ExtrudeHeightfieldToZ(padTin, ceilingZ, upDirection: true);
            DMesh3 slopeCutPrism = ExtrudeHeightfieldToZ(cutDesign.SlopeSurface, ceilingZ, upDirection: true);
            DMesh3 padFillPrism = ExtrudeHeightfieldToZ(padTin, datumZ, upDirection: false);
            DMesh3 slopeFillPrism = ExtrudeHeightfieldToZ(fillDesign.SlopeSurface, datumZ, upDirection: false);

            double cosA = Math.Cos(angleRad), sinA = Math.Sin(angleRad);
            double[,] siteCorners = { { -40.0, -30.0 }, { 40.0, -30.0 }, { 40.0, 30.0 }, { -40.0, 30.0 } };
            var clipPoly = new List<Vector3d>(4);
            for (int i = 0; i < 4; ++i) {
                double sx = scale * siteCorners[i, 0], sy = scale * siteCorners[i, 1];
                Vector3d w = origin + new Vector3d(cosA * sx - sinA * sy, sinA * sx + cosA * sy, 0.0);
                clipPoly.Add(new Vector3d(w.x + shiftXY.x, w.y + shiftXY.y, datumZ));
            }
            DMesh3 siteClipBox = ExtrudeHeightfieldToZ(TriangulatePlanarPolygonTo3D(clipPoly), ceilingZ, upDirection: true);

            // <snippet:site_volume_crosscheck>
            ExactMesh existingExact = ExactMesh.FromDMesh(existingSolid);
            ExactMesh designExact = existingExact
                .Difference(ExactMesh.FromDMesh(padCutPrism))
                .Difference(ExactMesh.FromDMesh(slopeCutPrism))
                .Union(ExactMesh.FromDMesh(padFillPrism))
                .Union(ExactMesh.FromDMesh(slopeFillPrism))
                .Intersection(ExactMesh.FromDMesh(siteClipBox));

            ExactMeshBoolean designBool = designExact.ToBoolean();
            ExactMeshBoolean cutBool = existingExact.Difference(designExact).ToBoolean();
            ExactMeshBoolean fillBool = designExact.Difference(existingExact).ToBoolean();
            if (!designBool.Compute() || !designBool.RoundingClean || designBool.Result == null)
                throw new InvalidOperationException("Design solid boolean failed: " + designBool.Error);
            if (!cutBool.Compute() || !fillBool.Compute() || !cutBool.RoundingClean || !fillBool.RoundingClean)
                throw new InvalidOperationException("Exact cut/fill volume cross-check failed: " + cutBool.Error + " / " + fillBool.Error);
            DMesh3 designSolid = designBool.Result;

            DMesh3 localComposite = TranslateCopy(slopeDesign.Composite, new Vector3d(0.0, 0.0, -origin.z));
            DMesh3 localSlopeRegion = TranslateCopy(slopeDesign.SlopeRegion, new Vector3d(0.0, 0.0, -origin.z));

            var slopeDiff = new TerrainVolumeDifference(localTerrain, localComposite);
            if (!slopeDiff.Compute())
                throw new InvalidOperationException(
                    $"Slope TerrainVolumeDifference failed (BeforeOverlaps={slopeDiff.BeforeOverlaps}, AfterOverlaps={slopeDiff.AfterOverlaps}).");

            var padDiff = new TerrainVolumeDifference(localTerrain, padTin);
            if (!padDiff.Compute())
                throw new InvalidOperationException(
                    $"Pad TerrainVolumeDifference failed (BeforeOverlaps={padDiff.BeforeOverlaps}, AfterOverlaps={padDiff.AfterOverlaps}).");

            double terrainDiffCut = slopeDiff.CutVolume + padDiff.CutVolume;
            double terrainDiffFill = slopeDiff.FillVolume + padDiff.FillVolume;

            double exactCutVol = MeshMeasurements.VolumeArea(
                cutBool.Result, cutBool.Result.TriangleIndices(), cutBool.Result.GetVertex).x;
            double exactFillVol = MeshMeasurements.VolumeArea(
                fillBool.Result, fillBool.Result.TriangleIndices(), fillBool.Result.GetVertex).x;
            // </snippet:site_volume_crosscheck>

            double cutRelDiff = Math.Abs(terrainDiffCut - exactCutVol) / Math.Max(exactCutVol, 1e-12);
            double fillRelDiff = Math.Abs(terrainDiffFill - exactFillVol) / Math.Max(exactFillVol, 1e-12);

            return new TerrainAndGradingResult {
                UtmOrigin = origin,
                UsedLocalOrigin = slopeDesign.UsedOrigin,
                LocalFrameFallback = slopeDesign.LocalFrameFallback,
                UtmTerrainTin = utmTerrain,
                LocalExistingTin = localTerrain,
                GradedDesignComposite = localComposite,
                SlopeRegion = localSlopeRegion,
                PadTin = padTin,
                CatchLines = slopeDesign.CatchLines,
                LocalToePolyline = localToe,
                ExistingSolid = existingSolid,
                DesignSolid = designSolid,
                TerrainTriangles = utmTerrain.TriangleCount,
                BreaklineSegments = breaklineSegs,
                SlopeDesignCutVolume = slopeDesign.CutVolume,
                SlopeDesignFillVolume = slopeDesign.FillVolume,
                SlopeDiffCutVolume = slopeDiff.CutVolume,
                SlopeDiffFillVolume = slopeDiff.FillVolume,
                PadDiffCutVolume = padDiff.CutVolume,
                PadDiffFillVolume = padDiff.FillVolume,
                TerrainDiffBeforeOverlaps = slopeDiff.BeforeOverlaps + padDiff.BeforeOverlaps,
                TerrainDiffAfterOverlaps = slopeDiff.AfterOverlaps,
                PadDiffAfterOverlaps = padDiff.AfterOverlaps,
                TerrainDiffCutVolume = terrainDiffCut,
                TerrainDiffFillVolume = terrainDiffFill,
                ExactBooleanCutVolume = exactCutVol,
                ExactBooleanFillVolume = exactFillVol,
                CutVolumeRelativeDiff = cutRelDiff,
                FillVolumeRelativeDiff = fillRelDiff,
                ExistingSolidCleanReason = MeshRobustRepair.NotCleanReason(existingSolid),
                DesignSolidCleanReason = MeshRobustRepair.NotCleanReason(designSolid)
            };
        }

        public static DMesh3 BuildExtrudedBuildingsCompound(double scale = 1.0, double angleRad = 0.0)
        {
            double cosA = Math.Cos(angleRad), sinA = Math.Sin(angleRad);
            Func<double, double, Vector2d> rot2 = (x, y) =>
                new Vector2d(scale * (cosA * x - sinA * y), scale * (sinA * x + cosA * y));

            // Main L-shaped pavilion seated at z = -0.25*scale into pad and rising to +7.5*scale.
            var wingInput = new ConstrainedMesh2Input {
                Points = {
                    rot2(-6.5, -4.5), rot2(5.5, -4.5), rot2(5.5, 0.0),
                    rot2(-0.5, 0.0),  rot2(-0.5, 5.0), rot2(-6.5, 5.0)
                }
            };
            wingInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3, 4, 5 }));
            ConstrainedTriangulation2Result wing2 = new ConstrainedDelaunayMesh2().Compute(wingInput);
            if (wing2.Status != Triangulation2Status.Success)
                throw new InvalidOperationException("Building wing CDT failed.");

            DMesh3 mainWing = ExtrudeFlatCdtToSolid(wing2.Mesh, -0.25 * scale, 7.5 * scale);

            // Second-story stepped tower over [-5.5, -1.5] x [-3.5, 3.5] from 7.2*scale to 11.2*scale.
            var towerInput = new ConstrainedMesh2Input {
                Points = { rot2(-5.5, -3.5), rot2(-1.5, -3.5), rot2(-1.5, 3.5), rot2(-5.5, 3.5) }
            };
            towerInput.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
            ConstrainedTriangulation2Result tower2 = new ConstrainedDelaunayMesh2().Compute(towerInput);
            if (tower2.Status != Triangulation2Status.Success)
                throw new InvalidOperationException("Building tower CDT failed.");

            DMesh3 upperTower = ExtrudeFlatCdtToSolid(tower2.Mesh, 7.2 * scale, 11.2 * scale);

            var unionOp = new ExactMeshBoolean(mainWing, upperTower, ExactMeshBoolean.Operations.Union);
            if (!unionOp.Compute() || !unionOp.RoundingClean || unionOp.Result == null)
                throw new InvalidOperationException("Building union failed: " + unionOp.Error);
            return unionOp.Result;
        }

        /// <summary>
        /// Stage 3 &amp; 4: Extrudes buildings onto DesignSolid, builds a 1:200 watertight shell + gyroid
        /// plinth core via MeshMiteredOffset + TpmsLattice, and round-trips through 3MF &amp; GLB files.
        /// </summary>
        public static BuildingsAndPrintModelResult BuildSiteMassingAndPrintablePlinth(
            TerrainAndGradingResult grading,
            string tempDirectory,
            double scale = 1.0,
            double angleRad = 0.0)
        {
            if (grading == null) throw new ArgumentNullException(nameof(grading));
            Directory.CreateDirectory(tempDirectory);

            DMesh3 buildings = BuildExtrudedBuildingsCompound(scale, angleRad);
            var siteMassingOp = new ExactMeshBoolean(grading.DesignSolid, buildings, ExactMeshBoolean.Operations.Union);
            if (!siteMassingOp.Compute() || !siteMassingOp.RoundingClean || siteMassingOp.Result == null)
                throw new InvalidOperationException("Site + buildings union failed: " + siteMassingOp.Error);
            DMesh3 siteWithBuildings = siteMassingOp.Result;

            // <snippet:site_printable_plinth_io>
            // Scale 1:200 to compact architectural model (~0.40 x 0.30 x 0.12) anchored near origin.
            double modelScale = 0.005 / scale;
            DMesh3 scaledSite = new DMesh3(siteWithBuildings);
            MeshTransforms.Scale(scaledSite, modelScale);

            AxisAlignedBox3d sb = scaledSite.CachedBounds;
            var outerPlinth = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(
                    new Vector3d(sb.Min.x, sb.Min.y, sb.Min.z - 0.055),
                    new Vector3d(sb.Max.x, sb.Max.y, sb.Min.z + 0.005)))
            }.Generate().MakeDMesh();

            // Hollow an inward 12 mm plinth frame using exact MeshMiteredOffset and fill the core with a Gyroid sheet lattice.
            #pragma warning disable G3EXP005
            var insetCore = new MeshMiteredOffset {
                Mesh = outerPlinth,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 0.012,
                MiterLimit = 4.0
            };
            if (!insetCore.Compute() || !insetCore.RoundingClean || insetCore.Result == null)
                throw new InvalidOperationException("Plinth mitered inset failed: " + insetCore.Error);
            #pragma warning restore G3EXP005

            DMesh3 hollowFrame = ExactMesh.FromDMesh(outerPlinth)
                .Difference(ExactMesh.FromDMesh(insetCore.Result))
                .Round();

            AxisAlignedBox3d coreBox = insetCore.Result.CachedBounds;
            coreBox.Expand(0.002);

            var tpms = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.Sheet,
                CellSize = 0.080,
                Divisions = 8,
                VolumeFraction = 0.42,
                Box = coreBox,
                VerifySelfIntersections = true
            };
            tpms.Compute();
            if (tpms.Status != TpmsStatus.Ok)
                throw new InvalidOperationException("TPMS plinth core failed: " + tpms.Status + " - " + tpms.Message);

            DMesh3 watertightModel = ExactMesh.FromDMesh(scaledSite)
                .Union(ExactMesh.FromDMesh(hollowFrame))
                .Union(ExactMesh.FromDMesh(tpms.Mesh))
                .Round();

            WriteOptions writeOpts = WriteOptions.Defaults;
            writeOpts.bWriteBinary = true;
            writeOpts.bPerVertexNormals = true;

            string path3mf = Path.Combine(tempDirectory, "site-model.3mf");
            string pathGlb = Path.Combine(tempDirectory, "site-model.glb");
            IOWriteResult wr3mf = StandardMeshWriter.WriteMesh(path3mf, watertightModel, writeOpts);
            IOWriteResult wrGlb = StandardMeshWriter.WriteMesh(pathGlb, watertightModel, writeOpts);
            if (wr3mf.code != IOCode.Ok || wrGlb.code != IOCode.Ok)
                throw new IOException("Mesh export failed: " + wr3mf.message + " / " + wrGlb.message);

            var reader3mf = new DMesh3Builder();
            var readerGlb = new DMesh3Builder();
            IOReadResult rd3mf = StandardMeshReader.ReadFile(path3mf, ReadOptions.Defaults, reader3mf);
            IOReadResult rdGlb = StandardMeshReader.ReadFile(pathGlb, ReadOptions.Defaults, readerGlb);
            if (rd3mf.code != IOCode.Ok || rdGlb.code != IOCode.Ok)
                throw new IOException("Mesh readback failed.");
            // </snippet:site_printable_plinth_io>

            DMesh3 back3mf = reader3mf.Meshes[0];
            DMesh3 backGlb = readerGlb.Meshes[0];

            // Quantize difference: writing binary STL directly at fractional UTM coordinates vs local coordinates.
            Vector3d utmSampleOrigin = new Vector3d(632117.37, 5712043.63, 100.19);
            DMesh3 utmCube = new TrivialBox3Generator {
                Box = new Box3d(utmSampleOrigin, new Vector3d(1.0, 1.0, 1.0))
            }.Generate().MakeDMesh();
            DMesh3 localCube = TranslateCopy(utmCube, -utmSampleOrigin);

            string utmStl = Path.Combine(tempDirectory, "utm-direct.stl");
            string locStl = Path.Combine(tempDirectory, "local-frame.stl");
            IOWriteResult wrU = StandardMeshWriter.WriteMesh(utmStl, utmCube, writeOpts);
            IOWriteResult wrL = StandardMeshWriter.WriteMesh(locStl, localCube, writeOpts);
            if (wrU.code != IOCode.Ok || wrL.code != IOCode.Ok)
                throw new IOException("STL precision probe write failed.");
            DMesh3 utmStlBack = StandardMeshReader.ReadMesh(utmStl);
            DMesh3 locStlBack = StandardMeshReader.ReadMesh(locStl);
            MeshTransforms.Translate(locStlBack, utmSampleOrigin);
            double utmLoss = MaxVertexError(utmCube, utmStlBack);
            double locLoss = MaxVertexError(utmCube, locStlBack);

            double printVol = MeshMeasurements.VolumeArea(
                watertightModel, watertightModel.TriangleIndices(), watertightModel.GetVertex).x;
            double vol3mf = MeshMeasurements.VolumeArea(
                back3mf, back3mf.TriangleIndices(), back3mf.GetVertex).x;
            double volGlb = MeshMeasurements.VolumeArea(
                backGlb, backGlb.TriangleIndices(), backGlb.GetVertex).x;

            return new BuildingsAndPrintModelResult {
                SiteWithBuildingsSolid = siteWithBuildings,
                PrintablePlinthFrame = hollowFrame,
                PrintableGyroidCore = tpms.Mesh,
                PrintableAssemblySolid = watertightModel,
                Reloaded3mfMesh = back3mf,
                ReloadedGlbMesh = backGlb,
                SiteCleanReason = MeshRobustRepair.NotCleanReason(siteWithBuildings),
                PrintableAssemblyCleanReason = MeshRobustRepair.NotCleanReason(watertightModel),
                PrintableVolume = printVol,
                PrintableTriangles = watertightModel.TriangleCount,
                Reloaded3mfTriangles = back3mf.TriangleCount,
                ReloadedGlbTriangles = backGlb.TriangleCount,
                Reloaded3mfVolDiffPct = 100.0 * Math.Abs(vol3mf - printVol) / Math.Max(printVol, 1e-12),
                ReloadedGlbVolDiffPct = 100.0 * Math.Abs(volGlb - printVol) / Math.Max(printVol, 1e-12),
                DirectUtmFloat32LossMeters = utmLoss,
                LocalFrameFloat32LossMeters = locLoss
            };
        }

        /// <summary>
        /// Stage 5: Builds an all-positive tetrahedral mesh of the graded subsurface earthwork block
        /// and formats it to Gmsh 4.1 ASCII output via TetMeshWriter.
        /// </summary>
        public static SubsurfaceTetResult TetrahedralizeSubsurfaceGround(DMesh3 designSolid)
        {
            if (designSolid == null) throw new ArgumentNullException(nameof(designSolid));

            // <snippet:site_tet_subsurface>
            var tetGen = new MeshTetrahedralization(designSolid) {
                RelativeAlpha = 20,
                RelativeOffset = 300
            };
            bool tetOk = tetGen.Compute();
            if (!tetOk || tetGen.Status != MeshTetrahedralization.TetStatus.Success || tetGen.Result == null)
                throw new InvalidOperationException("Subsurface tetrahedralization failed: " + tetGen.Status + " - " + tetGen.Error);

            TetMeshMarkers markers = TetMeshMarkers.Compute(tetGen.Result, designSolid);
            string mshText;
            using (var sw = new StringWriter()) {
                TetMeshWriter.Write(sw, tetGen.Result, markers, TetMeshWriter.Format.Msh41);
                mshText = sw.ToString();
            }
            // </snippet:site_tet_subsurface>

            int inverted = 0;
            double minDihedral = double.PositiveInfinity;
            TetMesh3 tm = tetGen.Result;
            foreach (Index4i tv in tm.Tets) {
                Vector3d a = tm.Vertices[tv.a], b = tm.Vertices[tv.b];
                Vector3d c = tm.Vertices[tv.c], d = tm.Vertices[tv.d];
                if (ExactPredicates.Orient3d(a, b, c, d) <= 0)
                    inverted++;
                double dih = MinTetDihedralDegrees(a, b, c, d);
                if (dih < minDihedral) minDihedral = dih;
            }

            return new SubsurfaceTetResult {
                Status = tetGen.Status,
                TetMesh = tm,
                Markers = markers,
                Msh41Text = mshText,
                VertexCount = tm.Vertices.Count,
                TetCount = tm.Tets.Count,
                InvertedTetCount = inverted,
                MinDihedralDeg = minDihedral
            };
        }

        static DMesh3 TranslateCopy(DMesh3 src, Vector3d delta)
        {
            var copy = new DMesh3(src);
            MeshTransforms.Translate(copy, delta);
            return copy;
        }

        static DMesh3 TriangulatePlanarPolygonTo3D(IList<Vector3d> poly3)
        {
            var input = new ConstrainedMesh2Input();
            var idx = new int[poly3.Count];
            var h = new List<double>(poly3.Count);
            for (int i = 0; i < poly3.Count; ++i) {
                input.Points.Add(poly3[i].xy);
                h.Add(poly3[i].z);
                idx[i] = i;
            }
            input.Heights = h;
            input.Rings.Add(new Mesh2Ring(idx));
            var res = new ConstrainedDelaunayMesh2().Compute(input);
            if (res.Status != Triangulation2Status.Success)
                throw new InvalidOperationException("Pad polygon CDT failed: " + res.FailureDetail);
            DMesh3 m = res.Mesh.ToDMesh3(labelsAsGroups: false);
            MeshEditor.RemoveUnusedVertices(m);
            return m;
        }

        static DMesh3 ExtrudeFlatCdtToSolid(ConstrainedMesh2 mesh2, double zBottom, double zTop)
        {
            DMesh3 m = mesh2.ToDMesh3(labelsAsGroups: false);
            MeshEditor.RemoveUnusedVertices(m);
            var vids = new List<int>(m.VertexIndices());
            foreach (int v in vids) {
                Vector3d p = m.GetVertex(v);
                m.SetVertex(v, new Vector3d(p.x, p.y, zBottom));
            }
            var ext = new MeshExtrudeMesh(m) {
                ExtrudedPositionF = (p, normal, id) => new Vector3d(p.x, p.y, zTop)
            };
            if (!ext.Extrude())
                throw new InvalidOperationException("Building extrusion failed.");
            return m;
        }

        /// <summary>
        /// Converts a 2.5D XY heightfield sheet (every triangle CCW in XY) into a closed 2-manifold solid
        /// extruded either down to targetZ (upDirection = false) or up to targetZ (upDirection = true).
        /// </summary>
        static DMesh3 ExtrudeHeightfieldToZ(DMesh3 topPatch, double targetZ, bool upDirection)
        {
            var topClean = new DMesh3(topPatch);
            MeshEditor.RemoveUnusedVertices(topClean);

            var solid = new DMesh3();
            var topMap = new Dictionary<int, int>(topClean.VertexCount);
            var capMap = new Dictionary<int, int>(topClean.VertexCount);

            foreach (int vid in topClean.VertexIndices()) {
                Vector3d p = topClean.GetVertex(vid);
                topMap[vid] = solid.AppendVertex(p);
                capMap[vid] = solid.AppendVertex(new Vector3d(p.x, p.y, targetZ));
            }

            // Ensure consistent XY CCW orientation on input triangles first.
            foreach (int tid in topClean.TriangleIndices()) {
                Index3i t = topClean.GetTriangle(tid);
                Vector3d va = topClean.GetVertex(t.a);
                Vector3d vb = topClean.GetVertex(t.b);
                Vector3d vc = topClean.GetVertex(t.c);
                bool ccw = ExactPredicates.Orient2d(va.xy, vb.xy, vc.xy) > 0;
                int ia = t.a;
                int ib = ccw ? t.b : t.c;
                int ic = ccw ? t.c : t.b;

                if (!upDirection) {
                    // topClean is top face (+Z normal), cap is bottom face (-Z normal).
                    solid.AppendTriangle(topMap[ia], topMap[ib], topMap[ic]);
                    solid.AppendTriangle(capMap[ia], capMap[ic], capMap[ib]);
                } else {
                    // topClean is bottom face (-Z normal), cap is ceiling face (+Z normal).
                    solid.AppendTriangle(topMap[ia], topMap[ic], topMap[ib]);
                    solid.AppendTriangle(capMap[ia], capMap[ib], capMap[ic]);
                }
            }

            // Build directed boundary edge orientation from oriented triangles of topClean.
            var edgePairs = new HashSet<long>();
            foreach (int tid in topClean.TriangleIndices()) {
                Index3i t = topClean.GetTriangle(tid);
                bool ccw = ExactPredicates.Orient2d(
                    topClean.GetVertex(t.a).xy,
                    topClean.GetVertex(t.b).xy,
                    topClean.GetVertex(t.c).xy) > 0;
                int[] v = ccw ? new[] { t.a, t.b, t.c } : new[] { t.a, t.c, t.b };
                for (int k = 0; k < 3; ++k) {
                    int a = v[k], b = v[(k + 1) % 3];
                    edgePairs.Add(((long)a << 32) | (uint)b);
                }
            }

            var boundaryKeys = new List<long>();
            foreach (long key in edgePairs) {
                int u = (int)(key >> 32);
                int v = (int)(uint)key;
                long rev = ((long)v << 32) | (uint)u;
                if (!edgePairs.Contains(rev))
                    boundaryKeys.Add(key);
            }
            boundaryKeys.Sort();

            foreach (long key in boundaryKeys) {
                int u = (int)(key >> 32);
                int v = (int)(uint)key;

                if (!upDirection) {
                    // Top triangle used u->v; wall must use v->u on top and u_cap->v_cap on bottom.
                    solid.AppendTriangle(topMap[u], capMap[u], capMap[v]);
                    solid.AppendTriangle(topMap[u], capMap[v], topMap[v]);
                } else {
                    // Bottom face used v->u; ceiling used u->v; wall must match opposite winding.
                    solid.AppendTriangle(topMap[u], capMap[v], capMap[u]);
                    solid.AppendTriangle(topMap[u], topMap[v], capMap[v]);
                }
            }

            return solid;
        }

        static double MaxVertexError(DMesh3 reference, DMesh3 probe)
        {
            var tree = new DMeshAABBTree3(reference, true);
            double best = 0.0;
            foreach (Vector3d p in probe.Vertices()) {
                double distSqr;
                tree.FindNearestTriangle(p, out distSqr);
                double d = Math.Sqrt(distSqr);
                if (d > best) best = d;
            }
            return best;
        }

        static double MinTetDihedralDegrees(Vector3d a, Vector3d b, Vector3d c, Vector3d d)
        {
            Vector3d[] pts = { a, b, c, d };
            int[,] faces = { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } };
            var normals = new Vector3d[4];
            for (int f = 0; f < 4; ++f) {
                Vector3d n = (pts[faces[f, 1]] - pts[faces[f, 0]]).Cross(pts[faces[f, 2]] - pts[faces[f, 0]]);
                n.Normalize();
                normals[f] = n;
            }
            double minDeg = 180.0;
            for (int i = 0; i < 4; ++i)
                for (int j = i + 1; j < 4; ++j) {
                    double dot = MathUtil.Clamp(-normals[i].Dot(normals[j]), -1.0, 1.0);
                    double deg = Math.Acos(dot) * MathUtil.Rad2Deg;
                    if (deg < minDeg) minDeg = deg;
                }
            return minDeg;
        }
    }
}
