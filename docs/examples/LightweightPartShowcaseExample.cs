// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using g3;
using gs;

namespace g3.Examples
{
    /// <summary>
    /// End-to-end procedural mechanical bracket showcase:
    /// parametric ExactMesh CSG, inward MeshMiteredOffset + Gyroid TpmsLattice infill,
    /// MeshTetrahedralization + Msh41 export, crease-preserving QuadRemesher + PolyMeshIO round-trip,
    /// and certified Reducer LOD verified by MeshHausdorffDistance and MeshEnvelope.
    /// </summary>
    public static class LightweightPartShowcaseExample
    {
        public sealed class SolidBracketResult
        {
            public DMesh3 SolidBracket;
            public DMesh3 UnboredBracket;
            public DMesh3 GussetSolid;
            public string CleanReason;
            public double Volume;
            public double SurfaceArea;
            public int Triangles;
        }

        public sealed class InfillResult
        {
            public DMesh3 InsetCore;
            public DMesh3 TpmsNetwork;
            public DMesh3 LightweightBracket;
            public string InsetCleanReason;
            public string TpmsCleanReason;
            public string LightweightCleanReason;
            public double HollowVolume;
            /// <summary>Volume reduction percent vs. solid bracket (mass reduction assuming uniform density).</summary>
            public double MassReductionPercent;
            public int Triangles;
        }

        public sealed class TetMeshResult
        {
            public TetMesh3 TetMesh;
            public MeshTetrahedralization.TetStatus Status;
            public int VertexCount;
            public int TetCount;
            public int InvertedTetCount;
            public double MinDihedralDeg;
            public string Msh41Text;
        }

        public sealed class QuadRemeshResult
        {
            public DPolyMesh QuadMesh;
            public DMesh3 TriangulatedQuads;
            public QuadRemeshStatus Status;
            public int VertexCount;
            public int FaceCount;
            public int QuadCount;
            public double QuadFractionPct;
            public int ObjRoundTripVertices;
            public int ObjRoundTripFaces;
            public bool ObjTopologyExact;
            public double ObjMaxVertexDrift;
            public int PlyRoundTripVertices;
            public int PlyRoundTripFaces;
            public bool PlyTopologyExact;
            public double PlyMaxVertexDrift;
            public double HausdorffUpper;
        }

        public sealed class CertifiedLodResult
        {
            public DMesh3 LodMesh;
            public int SourceTriangles;
            public int LodTriangles;
            public double ReductionRatioPct;
            public string LodCleanReason;
            public double HausdorffLower;
            public double HausdorffUpper;
            public EnvelopeStatus EnvelopeStatus;
            public int EnvelopeOutsideTriangles;
            public double EnvelopeEpsilon;
            public double MaxDeviationSetting;
        }

        public static SolidBracketResult BuildParametricBracket(
            double scale = 1.0,
            Quaterniond? rotation = null,
            Vector3d? origin = null)
        {
            Quaterniond rot = rotation ?? Quaterniond.Identity;
            Vector3d shift = origin ?? Vector3d.Zero;

            // <snippet:lightweight_part_parametric_csg>
            DMesh3 baseFlange = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(60, 40, 12)))
            }.Generate().MakeDMesh();
            DMesh3 vertWall = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(12, 40, 50)))
            }.Generate().MakeDMesh();
            DMesh3 gusset = BuildGussetPrism(10.0, 34.0, 16.0, 24.0);

            DMesh3 bore1 = MakeCylinder(5.0, 16.0, 24, Vector3d.AxisZ, new Vector3d(46, 10, -2));
            DMesh3 bore2 = MakeCylinder(5.0, 16.0, 24, Vector3d.AxisZ, new Vector3d(46, 30, -2));
            DMesh3 reliefBore = MakeCylinder(6.0, 16.0, 24, Vector3d.AxisX, new Vector3d(-2, 20, 38));

            ApplySimilarity(baseFlange, scale, rot, shift);
            ApplySimilarity(vertWall, scale, rot, shift);
            ApplySimilarity(gusset, scale, rot, shift);
            ApplySimilarity(bore1, scale, rot, shift);
            ApplySimilarity(bore2, scale, rot, shift);
            ApplySimilarity(reliefBore, scale, rot, shift);

            ExactMesh unboredExpr = ExactMesh.FromDMesh(baseFlange)
                .Union(ExactMesh.FromDMesh(vertWall))
                .Union(ExactMesh.FromDMesh(gusset));
            DMesh3 solidBracket = unboredExpr
                .Difference(ExactMesh.FromDMesh(bore1))
                .Difference(ExactMesh.FromDMesh(bore2))
                .Difference(ExactMesh.FromDMesh(reliefBore))
                .Round();
            // </snippet:lightweight_part_parametric_csg>

            DMesh3 unboredBracket = unboredExpr.Round();
            Vector2d va = MeshMeasurements.VolumeArea(
                solidBracket, solidBracket.TriangleIndices(), solidBracket.GetVertex);

            return new SolidBracketResult {
                SolidBracket = solidBracket,
                UnboredBracket = unboredBracket,
                GussetSolid = gusset,
                CleanReason = MeshRobustRepair.NotCleanReason(solidBracket),
                Volume = va.x,
                SurfaceArea = va.y,
                Triangles = solidBracket.TriangleCount
            };
        }

        public static InfillResult BuildLightweightInfill(
            DMesh3 solidBracket,
            double solidVolume,
            double scale = 1.0,
            Quaterniond? rotation = null,
            Vector3d? origin = null)
        {
            if (solidBracket == null) throw new ArgumentNullException(nameof(solidBracket));
            Quaterniond rot = rotation ?? Quaterniond.Identity;
            Vector3d shift = origin ?? Vector3d.Zero;

            // <snippet:lightweight_part_gyroid_infill>
            #pragma warning disable G3EXP005
            var inset = new MeshMiteredOffset {
                Mesh = solidBracket,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 3.25 * scale,
                MiterLimit = 4.0
            };
            if (!inset.Compute() || !inset.RoundingClean || inset.Result == null)
                throw new InvalidOperationException("Inward mitered shell failed: " + inset.Error);
            #pragma warning restore G3EXP005

            AxisAlignedBox3d coreLocalBox = new AxisAlignedBox3d(
                new Vector3d(2.5, 2.5, 2.5) * scale,
                new Vector3d(57.5, 37.5, 47.5) * scale);
            var tpms = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.SkeletalLow,
                CellSize = 26.0 * scale,
                Divisions = 4,
                VolumeFraction = 0.36,
                Origin = shift,
                Rotation = rot.ToRotationMatrix(),
                Box = coreLocalBox,
                VerifySelfIntersections = true
            };
            tpms.Compute();
            if (tpms.Status != TpmsStatus.Ok)
                throw new InvalidOperationException("Gyroid infill generation failed: " + tpms.Status + " - " + tpms.Message);

            // Subtract internal void pockets (insetCore \ GyroidNetwork) from the solid bracket in one symbolic DAG.
            ExactMesh voidPockets = ExactMesh.FromDMesh(inset.Result).Difference(ExactMesh.FromDMesh(tpms.Mesh));
            DMesh3 lightweightBracket = ExactMesh.FromDMesh(solidBracket)
                .Difference(voidPockets)
                .Round();
            // </snippet:lightweight_part_gyroid_infill>

            double hollowVol = MeshMeasurements.VolumeArea(
                lightweightBracket, lightweightBracket.TriangleIndices(), lightweightBracket.GetVertex).x;
            double massReduction = 100.0 * (solidVolume - hollowVol) / Math.Max(solidVolume, 1e-12);

            return new InfillResult {
                InsetCore = inset.Result,
                TpmsNetwork = tpms.Mesh,
                LightweightBracket = lightweightBracket,
                InsetCleanReason = MeshRobustRepair.NotCleanReason(inset.Result),
                TpmsCleanReason = MeshRobustRepair.NotCleanReason(tpms.Mesh),
                LightweightCleanReason = MeshRobustRepair.NotCleanReason(lightweightBracket),
                HollowVolume = hollowVol,
                MassReductionPercent = massReduction,
                Triangles = lightweightBracket.TriangleCount
            };
        }

        public static TetMeshResult TetrahedralizeBracket(DMesh3 solidBracket)
        {
            if (solidBracket == null) throw new ArgumentNullException(nameof(solidBracket));

            // <snippet:lightweight_part_tet_mesh>
            var tetGen = new MeshTetrahedralization(solidBracket) {
                RelativeAlpha = 40,
                RelativeOffset = 600,
                CreaseAngleDegrees = 30
            };
            if (!tetGen.Compute() || tetGen.Status != MeshTetrahedralization.TetStatus.Success || tetGen.Result == null)
                throw new InvalidOperationException("Bracket tetrahedralization failed: " + tetGen.Status + " - " + tetGen.Error);

            TetMeshMarkers markers = TetMeshMarkers.Compute(tetGen.Result, solidBracket);
            string msh41Text;
            using (var sw = new StringWriter(CultureInfo.InvariantCulture)) {
                TetMeshWriter.Write(sw, tetGen.Result, markers, TetMeshWriter.Format.Msh41);
                msh41Text = sw.ToString();
            }
            // </snippet:lightweight_part_tet_mesh>

            int inverted = 0;
            foreach (Index4i tv in tetGen.Result.Tets) {
                if (ExactPredicates.Orient3d(
                        tetGen.Result.Vertices[tv.a], tetGen.Result.Vertices[tv.b],
                        tetGen.Result.Vertices[tv.c], tetGen.Result.Vertices[tv.d]) <= 0) {
                    inverted++;
                }
            }
            double minDih = TetMeshQuality.Measure(tetGen.Result).MinDihedral.Worst;

            return new TetMeshResult {
                TetMesh = tetGen.Result,
                Status = tetGen.Status,
                VertexCount = tetGen.Result.Vertices.Count,
                TetCount = tetGen.Result.Tets.Count,
                InvertedTetCount = inverted,
                MinDihedralDeg = minDih,
                Msh41Text = msh41Text
            };
        }

        public static QuadRemeshResult QuadRemeshAndInterchange(DMesh3 solidBracket, double scale = 1.0)
        {
            if (solidBracket == null) throw new ArgumentNullException(nameof(solidBracket));

            // <snippet:lightweight_part_quad_remesh>
            // Split long flat CSG spans without moving vertices off exact planes or creases (10 deg locks 15 deg bore facets too).
            DMesh3 quadInput = new DMesh3(solidBracket);
            var preSplit = new Remesher(quadInput) {
                SeparateSweeps = false,     // splits and flips in one walk, as the quad mesher's own preparation
                EnableSplits = true,
                EnableFlips = true,
                EnableCollapses = false,
                EnableSmoothing = false,
                PreventNormalFlips = true,
                MinTriangleQuality = 0.0,
                MaxEdgeLength = 6.0 * scale
            };
            MeshConstraintUtil.PreserveBoundaryAndFeatures(preSplit, 10.0);
            for (int pass = 0; pass < 4; ++pass)
                preSplit.BasicRemeshPass();

            var quadRemesh = new QuadRemesher(quadInput) {
                TargetEdgeLength = 4.0 * scale,
                AlignCreases = true,
                PreserveCreases = true,
                CreaseAngleDegrees = 35.0,
                RetryFinerScales = true
            };
            if (quadRemesh.Compute() != QuadRemeshStatus.Success || quadRemesh.Result == null)
                throw new InvalidOperationException("Quad remeshing failed: " + quadRemesh.Status);
            DPolyMesh quadMesh = quadRemesh.Result;

            DPolyMesh objBack, plyBack;
            using (var sw = new StringWriter(CultureInfo.InvariantCulture)) {
                IOWriteResult wrObj = PolyMeshIO.WriteOBJ(sw, quadMesh);
                if (wrObj.code != IOCode.Ok)
                    throw new IOException("PolyMesh OBJ write failed: " + wrObj.message);
                using (var sr = new StringReader(sw.ToString())) {
                    IOReadResult rdObj = PolyMeshIO.ReadOBJ(sr, ReadOptions.Defaults, out objBack);
                    if (rdObj.code != IOCode.Ok)
                        throw new IOException("PolyMesh OBJ read failed: " + rdObj.message);
                }
            }
            using (var ms = new MemoryStream()) {
                using (var bw = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true)) {
                    IOWriteResult wrPly = PolyMeshIO.WritePLY(bw, quadMesh, doublePrecision: true);
                    if (wrPly.code != IOCode.Ok)
                        throw new IOException("PolyMesh PLY write failed: " + wrPly.message);
                }
                ms.Position = 0;
                using (var br = new BinaryReader(ms)) {
                    IOReadResult rdPly = PolyMeshIO.ReadPLY(br, ReadOptions.Defaults, out plyBack);
                    if (rdPly.code != IOCode.Ok)
                        throw new IOException("PolyMesh PLY read failed: " + rdPly.message);
                }
            }
            // </snippet:lightweight_part_quad_remesh>

            ComparePolyMeshRoundTrip(quadMesh, objBack, out bool objTopoExact, out double objDrift);
            ComparePolyMeshRoundTrip(quadMesh, plyBack, out bool plyTopoExact, out double plyDrift);

            int quadFaces = 0;
            for (int f = 0; f < quadMesh.FaceCount; ++f) {
                if (quadMesh.FaceVertexCount(f) == 4)
                    quadFaces++;
            }

            DMesh3 triQuads = quadMesh.ToDMesh3(out _);
            var h = new MeshHausdorffDistance(solidBracket, triQuads) {
                Symmetric = true,
                Tolerance = 0.02 * scale
            };
            if (!h.Compute())
                throw new InvalidOperationException("Quad remesh Hausdorff check failed.");

            return new QuadRemeshResult {
                QuadMesh = quadMesh,
                TriangulatedQuads = triQuads,
                Status = quadRemesh.Status,
                VertexCount = quadMesh.VertexCount,
                FaceCount = quadMesh.FaceCount,
                QuadCount = quadFaces,
                QuadFractionPct = 100.0 * quadFaces / Math.Max(1, quadMesh.FaceCount),
                ObjRoundTripVertices = objBack.VertexCount,
                ObjRoundTripFaces = objBack.FaceCount,
                ObjTopologyExact = objTopoExact,
                ObjMaxVertexDrift = objDrift,
                PlyRoundTripVertices = plyBack.VertexCount,
                PlyRoundTripFaces = plyBack.FaceCount,
                PlyTopologyExact = plyTopoExact,
                PlyMaxVertexDrift = plyDrift,
                HausdorffUpper = h.UpperBound
            };
        }

        public static CertifiedLodResult BuildCertifiedLod(DMesh3 lightweightBracket, double scale = 1.0)
        {
            if (lightweightBracket == null) throw new ArgumentNullException(nameof(lightweightBracket));

            // <snippet:lightweight_part_certified_lod>
            double maxDevBound = 0.20 * scale;
            double reducerMaxDev = 0.18 * scale;
            double envelopeEps = 0.45 * scale;
            var lodMesh = new DMesh3(lightweightBracket);
            int targetTris = Math.Max(400, lodMesh.TriangleCount / 3);
            var reducer = new Reducer(lodMesh) {
                MaxDeviation = reducerMaxDev,
                MaxDeviationTwoSided = true,
                PreserveBoundaryShape = true,
                PreventSelfIntersections = true
            };
            reducer.ReduceToTriangleCount(targetTris);

            var hausdorff = new MeshHausdorffDistance(lightweightBracket, lodMesh) {
                Symmetric = true,
                Tolerance = 0.01 * scale
            };
            if (!hausdorff.Compute() || !hausdorff.Converged)
                throw new InvalidOperationException("Hausdorff verification failed to converge.");

            // MeshEnvelope constructs 0.8*eps normal and 0.554*eps lateral clearance prisms; eps = 2.25*maxDevBound certifies 0.20*scale.
            var envelope = new MeshEnvelope(lightweightBracket, envelopeEps);
            if (envelope.Status != EnvelopeStatus.Ready)
                throw new InvalidOperationException("MeshEnvelope setup failed: " + envelope.Status);

            int outsideEnvelopeTris = 0;
            foreach (int tid in lodMesh.TriangleIndices()) {
                Index3i t = lodMesh.GetTriangle(tid);
                if (!envelope.ContainsTriangle(lodMesh.GetVertex(t.a), lodMesh.GetVertex(t.b), lodMesh.GetVertex(t.c)))
                    outsideEnvelopeTris++;
            }
            // </snippet:lightweight_part_certified_lod>

            double reductionPct = 100.0 * (lightweightBracket.TriangleCount - lodMesh.TriangleCount)
                / Math.Max(1, lightweightBracket.TriangleCount);

            return new CertifiedLodResult {
                LodMesh = lodMesh,
                SourceTriangles = lightweightBracket.TriangleCount,
                LodTriangles = lodMesh.TriangleCount,
                ReductionRatioPct = reductionPct,
                LodCleanReason = MeshRobustRepair.NotCleanReason(lodMesh),
                HausdorffLower = hausdorff.LowerBound,
                HausdorffUpper = hausdorff.UpperBound,
                EnvelopeStatus = envelope.Status,
                EnvelopeOutsideTriangles = outsideEnvelopeTris,
                EnvelopeEpsilon = envelopeEps,
                MaxDeviationSetting = maxDevBound
            };
        }

        static void ComparePolyMeshRoundTrip(
            DPolyMesh original,
            DPolyMesh loaded,
            out bool topologyExact,
            out double maxVertexDrift)
        {
            topologyExact = original.VertexCount == loaded.VertexCount && original.FaceCount == loaded.FaceCount;
            if (topologyExact) {
                for (int f = 0; f < original.FaceCount; ++f) {
                    int[] fa = original.GetFace(f);
                    int[] fb = loaded.GetFace(f);
                    if (fa.Length != fb.Length) {
                        topologyExact = false;
                        break;
                    }
                    for (int k = 0; k < fa.Length; ++k) {
                        if (fa[k] != fb[k]) {
                            topologyExact = false;
                            break;
                        }
                    }
                    if (!topologyExact)
                        break;
                }
            }

            int nVerts = Math.Min(original.VertexCount, loaded.VertexCount);
            maxVertexDrift = 0.0;
            for (int v = 0; v < nVerts; ++v) {
                double d = (original.GetVertex(v) - loaded.GetVertex(v)).Length;
                if (d > maxVertexDrift)
                    maxVertexDrift = d;
            }
            if (original.VertexCount != loaded.VertexCount)
                maxVertexDrift = double.PositiveInfinity;
        }

        static DMesh3 BuildGussetPrism(double xMin, double xMax, double yMin, double yMax)
        {
            var input = new ConstrainedMesh2Input {
                Points = {
                    new Vector2d(xMin, xMin),
                    new Vector2d(xMax, xMin),
                    new Vector2d(xMin, xMax)
                }
            };
            input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2 }));
            ConstrainedTriangulation2Result cdt = new ConstrainedDelaunayMesh2().Compute(input);
            if (cdt.Status != Triangulation2Status.Success)
                throw new InvalidOperationException("Gusset CDT failed: " + cdt.FailureDetail);

            DMesh3 m = cdt.Mesh.ToDMesh3(labelsAsGroups: false);
            MeshEditor.RemoveUnusedVertices(m);
            double thickness = yMax - yMin;
            var ext = new MeshExtrudeMesh(m) {
                ExtrudedPositionF = (p, normal, id) => new Vector3d(p.x, p.y, thickness)
            };
            if (!ext.Extrude())
                throw new InvalidOperationException("Gusset extrusion failed.");

            // Map XY triangle (z = 0..thickness) into XZ plane spanning y = yMin..yMax with +Z up (exact zero-libm rotation +90 deg around X + translate).
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                m.SetVertex(vid, new Vector3d(p.x, yMax - p.z, p.y));
            }
            return m;
        }

        static DMesh3 MakeCylinder(double radius, double height, int slices, Vector3d axis, Vector3d origin)
        {
            if (slices != 24)
                throw new ArgumentOutOfRangeException(nameof(slices), "Zero-libm cylinder helper expects 24 slices.");

            double c15 = (Math.Sqrt(6.0) + Math.Sqrt(2.0)) * 0.25;
            double s15 = (Math.Sqrt(6.0) - Math.Sqrt(2.0)) * 0.25;
            double c30 = Math.Sqrt(3.0) * 0.5;
            double s30 = 0.5;
            double c45 = Math.Sqrt(2.0) * 0.5;

            double[] cos24 = {
                1.0,  c15,  c30,  c45,  s30,  s15,
                0.0, -s15, -s30, -c45, -c30, -c15,
               -1.0, -c15, -c30, -c45, -s30, -s15,
                0.0,  s15,  s30,  c45,  c30,  c15
            };
            double[] sin24 = {
                0.0,  s15,  s30,  c45,  c30,  c15,
                1.0,  c15,  c30,  c45,  s30,  s15,
                0.0, -s15, -s30, -c45, -c30, -c15,
               -1.0, -c15, -c30, -c45, -s30, -s15
            };

            Vector3d u, v, w;
            if (axis.Dot(Vector3d.AxisZ) > 0.99) {
                u = Vector3d.AxisX; v = Vector3d.AxisY; w = Vector3d.AxisZ;
            } else if (axis.Dot(Vector3d.AxisX) > 0.99) {
                u = Vector3d.AxisY; v = Vector3d.AxisZ; w = Vector3d.AxisX;
            } else {
                u = Vector3d.AxisZ; v = Vector3d.AxisX; w = Vector3d.AxisY;
            }

            var cyl = new DMesh3();
            int[] bVerts = new int[slices];
            int[] tVerts = new int[slices];
            for (int k = 0; k < slices; ++k) {
                Vector3d pB = origin + (radius * cos24[k]) * u + (radius * sin24[k]) * v;
                bVerts[k] = cyl.AppendVertex(pB);
                tVerts[k] = cyl.AppendVertex(pB + height * w);
            }
            int cBot = cyl.AppendVertex(origin);
            int cTop = cyl.AppendVertex(origin + height * w);

            for (int k = 0; k < slices; ++k) {
                int kn = (k + 1) % slices;
                cyl.AppendTriangle(bVerts[k], bVerts[kn], tVerts[kn]);
                cyl.AppendTriangle(bVerts[k], tVerts[kn], tVerts[k]);
                cyl.AppendTriangle(cTop, tVerts[k], tVerts[kn]);
                cyl.AppendTriangle(cBot, bVerts[kn], bVerts[k]);
            }
            return cyl;
        }

        static void ApplySimilarity(DMesh3 mesh, double scale, Quaterniond rotation, Vector3d translation)
        {
            if (scale != 1.0)
                MeshTransforms.Scale(mesh, scale);
            if (!rotation.EpsilonEqual(Quaterniond.Identity, 0.0))
                MeshTransforms.Rotate(mesh, Vector3d.Zero, rotation);
            if (translation != Vector3d.Zero)
                MeshTransforms.Translate(mesh, translation);
        }
    }
}
