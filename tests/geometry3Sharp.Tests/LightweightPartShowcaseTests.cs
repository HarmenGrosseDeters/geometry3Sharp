// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using Xunit;
using Xunit.Abstractions;
using g3;
using gs;
using g3.Examples;

namespace geometry3Sharp.Tests
{
    public sealed class LightweightPartFixture
    {
        public LightweightPartShowcaseExample.SolidBracketResult Solid { get; }
        public LightweightPartShowcaseExample.InfillResult Infill { get; }
        public LightweightPartShowcaseExample.TetMeshResult Tets { get; }
        public LightweightPartShowcaseExample.QuadRemeshResult Quads { get; }
        public LightweightPartShowcaseExample.CertifiedLodResult Lod { get; }
        public DMesh3 GussetFlatRef { get; }
        public DMesh3 GussetExtrudedRef { get; }
        public DMesh3 TpmsSmallRef { get; }
        public LightweightPartShowcaseExample.CertifiedLodResult TpmsSmallLodRef { get; }
        public double TetTotalVolume { get; }

        public LightweightPartFixture()
        {
            Solid = LightweightPartShowcaseExample.BuildParametricBracket();
            Infill = LightweightPartShowcaseExample.BuildLightweightInfill(Solid.SolidBracket, Solid.Volume);
            Tets = LightweightPartShowcaseExample.TetrahedralizeBracket(Solid.SolidBracket);
            Quads = LightweightPartShowcaseExample.QuadRemeshAndInterchange(Solid.SolidBracket);
            Lod = LightweightPartShowcaseExample.BuildCertifiedLod(Infill.LightweightBracket);

            var gusset2 = new ConstrainedMesh2Input {
                Points = { new Vector2d(10, 10), new Vector2d(34, 10), new Vector2d(10, 34) }
            };
            gusset2.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2 }));
            ConstrainedTriangulation2Result gussetCdt = new ConstrainedDelaunayMesh2().Compute(gusset2);
            GussetFlatRef = gussetCdt.Mesh.ToDMesh3(labelsAsGroups: false);
            MeshEditor.RemoveUnusedVertices(GussetFlatRef);

            GussetExtrudedRef = new DMesh3(GussetFlatRef);
            var ext = new MeshExtrudeMesh(GussetExtrudedRef) {
                ExtrudedPositionF = (p, normal, id) => p + 8.0 * Vector3d.AxisZ
            };
            if (!ext.Extrude())
                throw new InvalidOperationException("Reference gusset extrusion failed.");

            var smallTpms = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.SkeletalLow,
                CellSize = 16.0,
                Divisions = 6,
                VolumeFraction = 0.36,
                Box = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(20, 20, 20)),
                VerifySelfIntersections = true
            };
            smallTpms.Compute();
            if (smallTpms.Status != TpmsStatus.Ok)
                throw new InvalidOperationException("Reference small TPMS failed.");
            TpmsSmallRef = smallTpms.Mesh;
            TpmsSmallLodRef = LightweightPartShowcaseExample.BuildCertifiedLod(TpmsSmallRef);

            TetTotalVolume = ComputeTetMeshVolume(Tets.TetMesh);
        }

        public static double ComputeTetMeshVolume(TetMesh3 tm)
        {
            double total = 0;
            foreach (Index4i tv in tm.Tets) {
                Vector3d a = tm.Vertices[tv.a];
                Vector3d b = tm.Vertices[tv.b];
                Vector3d c = tm.Vertices[tv.c];
                Vector3d d = tm.Vertices[tv.d];
                total += (b - a).Cross(c - a).Dot(d - a) / 6.0;
            }
            return total;
        }
    }

    public class LightweightPartShowcaseTests : IClassFixture<LightweightPartFixture>
    {
        readonly LightweightPartFixture fixture;
        readonly ITestOutputHelper output;

        public LightweightPartShowcaseTests(LightweightPartFixture fixture, ITestOutputHelper output)
        {
            this.fixture = fixture;
            this.output = output;
        }

        static void AssertCleanClosedSolid(DMesh3 mesh, string context = "")
        {
            Assert.NotNull(mesh);
            Assert.True(mesh.TriangleCount > 0, context);
            Assert.True(Invariance.AllFinite(mesh), context);
            Assert.True(mesh.IsClosed(), context);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(mesh));
            Assert.True(Invariance.Volume(mesh) > 0, context);
        }

        [Fact]
        public void LightweightPart_AllStagesProduceCleanMeshesAndCertifiedBounds()
        {
            var solid = fixture.Solid;
            var infill = fixture.Infill;
            var tets = fixture.Tets;
            var quads = fixture.Quads;
            var lod = fixture.Lod;

            AssertCleanClosedSolid(solid.SolidBracket, "SolidBracket");
            AssertCleanClosedSolid(solid.UnboredBracket, "UnboredBracket");
            Assert.Equal("", solid.CleanReason);
            Assert.Equal(340, solid.Triangles);
            Assert.InRange(solid.Volume, 45434.775, 45434.785);

            AssertCleanClosedSolid(infill.InsetCore, "InsetCore");
            AssertCleanClosedSolid(infill.TpmsNetwork, "TpmsNetwork");
            AssertCleanClosedSolid(infill.LightweightBracket, "LightweightBracket");
            Assert.Equal("", infill.InsetCleanReason);
            Assert.Equal("", infill.TpmsCleanReason);
            Assert.Equal("", infill.LightweightCleanReason);
            double insetVol = Invariance.Volume(infill.InsetCore);
            Assert.True(infill.HollowVolume > (solid.Volume - insetVol) + 1000.0,
                $"Expected Gyroid infill inside cavity; hollowVol={infill.HollowVolume}, emptyShell={solid.Volume - insetVol}");
            Assert.Equal(1278, infill.Triangles);
            Assert.InRange(infill.HollowVolume, 34523.705, 34523.715);
            Assert.InRange(infill.MassReductionPercent, 24.005, 24.015);

            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tets.Status);
            Assert.Equal(0, tets.InvertedTetCount);
            Assert.Equal(2866, tets.VertexCount);
            Assert.Equal(10054, tets.TetCount);
            Assert.InRange(tets.MinDihedralDeg, 10.033, 10.043);
            Assert.Contains("$MeshFormat", tets.Msh41Text);
            Assert.Contains("4.1 0 8", tets.Msh41Text);

            Assert.Equal(QuadRemeshStatus.Success, quads.Status);
            Assert.Equal(751, quads.VertexCount);
            Assert.Equal(780, quads.FaceCount);
            Assert.Equal(660, quads.QuadCount);
            Assert.InRange(quads.QuadFractionPct, 84.55, 84.65);
            AssertPolyRoundTripExact(quads, 1.0);
            Assert.InRange(quads.HausdorffUpper, 1.0505, 1.0515);

            AssertCleanClosedSolid(lod.LodMesh, "LodMesh");
            Assert.Equal("", lod.LodCleanReason);
            // 772 (39.6%) before #3108 (Reducer.MinCollapseTriangleAreaRelative refuses one near-degenerate collapse).
            Assert.Equal(774, lod.LodTriangles);
            Assert.InRange(lod.ReductionRatioPct, 39.40, 39.50);
            // Moved from 0.1889 with #2828 (canonical offset input order retriangulates the bracket).
            Assert.InRange(lod.HausdorffUpper, 0.18715, 0.18725);     // (0.18731 without the patch bound, the default before #4527)
            Assert.True(lod.HausdorffUpper <= lod.MaxDeviationSetting);
            Assert.Equal(EnvelopeStatus.Ready, lod.EnvelopeStatus);
            Assert.Equal(0, lod.EnvelopeOutsideTriangles);

            output.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "LightweightMetrics: SolidTris={0}; SolidVol={1:F2}; SolidClean='{2}'; InsetClean='{3}'; TpmsClean='{4}'; LightTris={5}; LightVol={6:F2}; MassReductionPct={7:F2}; LightClean='{8}'; TetVerts={9}; Tets={10}; InvertedTets={11}; MinDihDeg={12:F2}; QuadFaces={13}; Quads={14}; QuadPct={15:F1}; QuadHausdorff={16:F3}; ObjVerts={17}; ObjFaces={18}; ObjTopo={19}; ObjDrift={20:E2}; PlyVerts={21}; PlyFaces={22}; PlyTopo={23}; PlyDrift={24:E2}; LodTris={25}; LodPct={26:F1}; LodClean='{27}'; LodHausdorff={28:F4}; EnvStatus={29}; EnvOutside={30}",
                solid.Triangles, solid.Volume, solid.CleanReason,
                infill.InsetCleanReason, infill.TpmsCleanReason, infill.Triangles, infill.HollowVolume,
                infill.MassReductionPercent, infill.LightweightCleanReason,
                tets.VertexCount, tets.TetCount, tets.InvertedTetCount, tets.MinDihedralDeg,
                quads.FaceCount, quads.QuadCount, quads.QuadFractionPct, quads.HausdorffUpper,
                quads.ObjRoundTripVertices, quads.ObjRoundTripFaces, quads.ObjTopologyExact, quads.ObjMaxVertexDrift,
                quads.PlyRoundTripVertices, quads.PlyRoundTripFaces, quads.PlyTopologyExact, quads.PlyMaxVertexDrift,
                lod.LodTriangles, lod.ReductionRatioPct, lod.LodCleanReason,
                lod.HausdorffUpper, lod.EnvelopeStatus, lod.EnvelopeOutsideTriangles));
        }

        [Fact]
        public void LightweightPart_CorePipeline_IsDeterministicAcrossRepeatedRuns()
        {
            var s1 = LightweightPartShowcaseExample.BuildParametricBracket();
            var s2 = LightweightPartShowcaseExample.BuildParametricBracket();
            Assert.Equal("", Invariance.Difference(s1.SolidBracket, s2.SolidBracket));
            Assert.Equal("", Invariance.Difference(s1.UnboredBracket, s2.UnboredBracket));

            var t1 = LightweightPartShowcaseExample.TetrahedralizeBracket(fixture.Solid.SolidBracket);
            var t2 = LightweightPartShowcaseExample.TetrahedralizeBracket(fixture.Solid.SolidBracket);
            Assert.Equal(t1.VertexCount, t2.VertexCount);
            Assert.Equal(t1.TetCount, t2.TetCount);
            Assert.Equal(t1.TetMesh.Tets, t2.TetMesh.Tets);
            for (int i = 0; i < t1.TetMesh.Vertices.Count; ++i)
                Assert.Equal(t1.TetMesh.Vertices[i], t2.TetMesh.Vertices[i]);
            Assert.Equal(t1.Msh41Text, t2.Msh41Text);

            var l1 = LightweightPartShowcaseExample.BuildCertifiedLod(fixture.TpmsSmallRef);
            var l2 = LightweightPartShowcaseExample.BuildCertifiedLod(fixture.TpmsSmallRef);
            Assert.Equal("", Invariance.Difference(l1.LodMesh, l2.LodMesh));
        }

        [Fact]
        public void LightweightPart_InfillAssembly_IsDeterministicAcrossRepeatedRuns()
        {
            var i1 = LightweightPartShowcaseExample.BuildLightweightInfill(fixture.Solid.SolidBracket, fixture.Solid.Volume);
            Assert.Equal("", Invariance.Difference(fixture.Infill.InsetCore, i1.InsetCore));
            Assert.Equal("", Invariance.Difference(fixture.Infill.TpmsNetwork, i1.TpmsNetwork));
            Assert.Equal("", Invariance.Difference(fixture.Infill.LightweightBracket, i1.LightweightBracket));
        }

        [Theory]
        [MemberData(nameof(Similarity3DNamesExceptExtreme))]
        public void LightweightPart_CsgExtrudeAndLod_AreInvariantOver3DSimilarities(string similarityName)
        {
            VerifyCsgExtrudeAndLod(Similarity.ByName(similarityName));
        }

        [Fact]
        public void LightweightPart_CsgExtrudeAndLod_AreInvariantInRotatedUtmMillimetre()
        {
            VerifyCsgExtrudeAndLod(Similarity.RotatedUtmMillimetre);
        }

        [Theory]
        [MemberData(nameof(Similarity3DNamesExceptExtreme))]
        public void LightweightPart_TetMesh_IsInvariantOver3DSimilarities(string similarityName)
        {
            VerifyTetMesh(Similarity.ByName(similarityName));
        }

        [Fact]
        public void LightweightPart_TetMesh_IsInvariantInRotatedUtmMillimetre()
        {
            VerifyTetMesh(Similarity.RotatedUtmMillimetre);
        }

        [Theory]
        [MemberData(nameof(Similarity3DNamesExceptExtreme))]
        public void LightweightPart_InsetAndTpms_AreInvariantOver3DSimilarities(string similarityName)
        {
            VerifyInsetAndTpms(Similarity.ByName(similarityName));
        }

        [Fact]
        public void LightweightPart_InsetAndTpms_AreInvariantInRotatedUtmMillimetre()
        {
            VerifyInsetAndTpms(Similarity.RotatedUtmMillimetre);
        }

        [Theory]
        [MemberData(nameof(Similarity3DNamesExceptExtreme))]
        public void LightweightPart_FullInfillBoolean_IsInvariantOver3DSimilarities(string similarityName)
        {
            VerifyFullInfillBoolean(Similarity.ByName(similarityName));
        }

        [Fact]
        public void LightweightPart_FullInfillBoolean_IsInvariantInRotatedUtmMillimetre()
        {
            VerifyFullInfillBoolean(Similarity.RotatedUtmMillimetre);
        }

        [Theory]
        [MemberData(nameof(Similarity3DNamesExceptExtreme))]
        public void LightweightPart_QuadRemesher_AreInvariantOver3DSimilarities(string similarityName)
        {
            VerifyQuadRemesher(Similarity.ByName(similarityName));
        }

        [Fact]
        public void LightweightPart_QuadRemesher_AreInvariantInRotatedUtmMillimetre()
        {
            VerifyQuadRemesher(Similarity.RotatedUtmMillimetre);
        }

        void VerifyCsgExtrudeAndLod(Similarity s)
        {
            double volScale = s.Scale * s.Scale * s.Scale;
            var rotQ = new Quaterniond(s.Rotation);

            // 1. Parametric CSG pipeline in similarity frame
            var solidRun = LightweightPartShowcaseExample.BuildParametricBracket(s.Scale, rotQ, s.Translation);
            AssertCleanClosedSolid(solidRun.SolidBracket, s.Name);
            DMesh3 backSolid = Invariance.MappedBack(solidRun.SolidBracket, s);

            // 2. Dynamic MeshExtrudeMesh in transformed frame
            DMesh3 flatT = Invariance.Transformed(fixture.GussetFlatRef, s);
            Vector3d extVec = s.ApplyDirection(Vector3d.AxisZ) * s.ApplyLength(8.0);
            var ext = new MeshExtrudeMesh(flatT) { ExtrudedPositionF = (p, n, id) => p + extVec };
            Assert.True(ext.Extrude());
            AssertCleanClosedSolid(flatT, s.Name + ":extrude");
            DMesh3 backExtrude = Invariance.MappedBack(flatT, s);

            // 3. Certified Reducer + MeshHausdorffDistance + MeshEnvelope on transformed curved Gyroid patch
            DMesh3 tpmsT = Invariance.Transformed(fixture.TpmsSmallRef, s);
            var lodRun = LightweightPartShowcaseExample.BuildCertifiedLod(tpmsT, s.Scale);
            AssertCleanClosedSolid(lodRun.LodMesh, s.Name + ":lod");
            Assert.True(lodRun.LodTriangles < lodRun.SourceTriangles);
            Assert.True(lodRun.HausdorffUpper <= lodRun.MaxDeviationSetting);
            Assert.Equal(EnvelopeStatus.Ready, lodRun.EnvelopeStatus);
            Assert.Equal(0, lodRun.EnvelopeOutsideTriangles);
            DMesh3 backLod = Invariance.MappedBack(lodRun.LodMesh, s);

            if (s.IsExact) {
                Assert.Equal("", Invariance.GeometricDifference(fixture.Solid.SolidBracket, backSolid));
                Assert.Equal("", Invariance.GeometricDifference(fixture.GussetExtrudedRef, backExtrude));
                if (s.Translation == Vector3d.Zero)
                    Assert.Equal("", Invariance.Difference(fixture.TpmsSmallLodRef.LodMesh, backLod));
            } else {
                Assert.True(Invariance.VertexDistance(fixture.Solid.SolidBracket, backSolid) <= s.DistanceResolution(60.0));
                Assert.True(Math.Abs(solidRun.Volume / volScale - fixture.Solid.Volume) <= 1e-5 * fixture.Solid.Volume);
                Assert.True(Invariance.VertexDistance(fixture.GussetExtrudedRef, backExtrude) <= s.DistanceResolution(34.0));
                Assert.True(Invariance.VertexDistance(fixture.TpmsSmallLodRef.LodMesh, backLod) <= 0.40);
            }
        }

        void VerifyTetMesh(Similarity s)
        {
            double volScale = s.Scale * s.Scale * s.Scale;
            DMesh3 solidT = Invariance.Transformed(fixture.Solid.SolidBracket, s);
            var tetRun = LightweightPartShowcaseExample.TetrahedralizeBracket(solidT);
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tetRun.Status);
            Assert.Equal(0, tetRun.InvertedTetCount);
            Assert.True(tetRun.TetCount > 4000, $"{s.Name}: TetCount={tetRun.TetCount}");
            Assert.True(tetRun.MinDihedralDeg >= 5.0, $"{s.Name}: MinDihedral={tetRun.MinDihedralDeg}");

            TetMesh3 tm = tetRun.TetMesh;
            double tetVol = LightweightPartFixture.ComputeTetMeshVolume(tm);
            double tetTol = s.IsExact ? (s.Translation == Vector3d.Zero ? 1e-12 : 1e-6) : 0.10;
            Assert.True(Math.Abs(tetVol / volScale - fixture.TetTotalVolume) <= tetTol * fixture.TetTotalVolume,
                $"{s.Name}: tetVolScaled={tetVol / volScale} vs {fixture.TetTotalVolume}");

            if (s.IsExact && s.Translation == Vector3d.Zero) {
                Assert.Equal(fixture.Tets.TetCount, tm.Tets.Count);
                Assert.Equal(fixture.Tets.VertexCount, tm.Vertices.Count);
                for (int i = 0; i < tm.Vertices.Count; ++i)
                    Assert.Equal(fixture.Tets.TetMesh.Vertices[i], s.Inverse(tm.Vertices[i]));
            }
        }

        void VerifyInsetAndTpms(Similarity s)
        {
            double volScale = s.Scale * s.Scale * s.Scale;
            DMesh3 solidT = Invariance.Transformed(fixture.Solid.SolidBracket, s);

            // 1. Inward MeshMiteredOffset on transformed SolidBracket
            var inset = new MeshMiteredOffset {
                Mesh = solidT,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 3.25 * s.Scale,
                MiterLimit = 4.0
            };
            Assert.True(inset.Compute());
            Assert.True(inset.RoundingClean, inset.Error);
            AssertCleanClosedSolid(inset.Result, s.Name + ":inset");
            DMesh3 backInset = Invariance.MappedBack(inset.Result, s);

            // 2. TpmsLattice in similarity frame (Origin, Rotation, Box, CellSize)
            var tpms = new TpmsLattice {
                Type = TpmsType.Gyroid,
                Style = TpmsStyle.SkeletalLow,
                CellSize = 16.0 * s.Scale,
                Divisions = 6,
                VolumeFraction = 0.36,
                Origin = s.Apply(Vector3d.Zero),
                Rotation = s.Rotation,
                Box = new AxisAlignedBox3d(new Vector3d(0, 0, 0), new Vector3d(20, 20, 20) * s.Scale),
                VerifySelfIntersections = true
            };
            tpms.Compute();
            Assert.Equal(TpmsStatus.Ok, tpms.Status);
            AssertCleanClosedSolid(tpms.Mesh, s.Name + ":tpms");
            DMesh3 backTpms = Invariance.MappedBack(tpms.Mesh, s);

            double refInsetVol = Invariance.Volume(fixture.Infill.InsetCore);
            if (s.IsExact) {
                Assert.Equal("", Invariance.GeometricDifference(fixture.Infill.InsetCore, backInset));
                Assert.Equal("", Invariance.Difference(fixture.TpmsSmallRef, backTpms));
            } else {
                Assert.True(Invariance.VertexDistance(fixture.Infill.InsetCore, backInset) <= s.DistanceResolution(60.0));
                Assert.True(Math.Abs(Invariance.Volume(backInset) - refInsetVol) <= 1e-4 * refInsetVol);
                double refTpmsVol = Invariance.Volume(fixture.TpmsSmallRef);
                Assert.True(Math.Abs(Invariance.Volume(tpms.Mesh) / volScale - refTpmsVol) <= 1e-3 * refTpmsVol);
                Assert.True(Invariance.VertexDistance(fixture.TpmsSmallRef, backTpms) <= s.DistanceResolution(20.0));
            }
        }

        void VerifyFullInfillBoolean(Similarity s)
        {
            double volScale = s.Scale * s.Scale * s.Scale;
            var rotQ = new Quaterniond(s.Rotation);
            DMesh3 solidT = Invariance.Transformed(fixture.Solid.SolidBracket, s);
            var infillRun = LightweightPartShowcaseExample.BuildLightweightInfill(
                solidT, fixture.Solid.Volume * volScale, s.Scale, rotQ, s.Translation);
            AssertCleanClosedSolid(infillRun.LightweightBracket, s.Name + ":fullInfill");

            DMesh3 backLight = Invariance.MappedBack(infillRun.LightweightBracket, s);
            if (s.IsExact && s.Translation == Vector3d.Zero) {
                Assert.Equal("", Invariance.GeometricDifference(fixture.Infill.LightweightBracket, backLight));
            } else {
                Assert.True(Invariance.VertexDistance(fixture.Infill.LightweightBracket, backLight) <= Math.Max(0.10, s.DistanceResolution(60.0)));
                Assert.True(Math.Abs(infillRun.MassReductionPercent - fixture.Infill.MassReductionPercent) <= 0.25,
                    $"{s.Name}: MassReduction={infillRun.MassReductionPercent} vs {fixture.Infill.MassReductionPercent}");
            }
        }

        void VerifyQuadRemesher(Similarity s)
        {
            DMesh3 solidT = Invariance.Transformed(fixture.Solid.SolidBracket, s);
            var quadRun = LightweightPartShowcaseExample.QuadRemeshAndInterchange(solidT, s.Scale);
            Assert.Equal(QuadRemeshStatus.Success, quadRun.Status);
            Assert.True(quadRun.QuadFractionPct >= 70.0, $"{s.Name}: QuadPct={quadRun.QuadFractionPct}");
            AssertPolyRoundTripExact(quadRun, s.Scale);
            Assert.True(quadRun.HausdorffUpper < 2.5 * s.Scale, $"{s.Name}: QuadHausdorff={quadRun.HausdorffUpper}");

            if (s.IsExact && s.Translation == Vector3d.Zero)
                Assert.Equal("", Invariance.Difference(fixture.Quads.TriangulatedQuads, Invariance.MappedBack(quadRun.TriangulatedQuads, s)));
        }

        static void AssertPolyRoundTripExact(LightweightPartShowcaseExample.QuadRemeshResult quads, double scale)
        {
            Assert.True(quads.ObjTopologyExact, "OBJ round-trip topology mismatch");
            Assert.True(quads.PlyTopologyExact, "PLY round-trip topology mismatch");
            Assert.Equal(quads.VertexCount, quads.ObjRoundTripVertices);
            Assert.Equal(quads.FaceCount, quads.ObjRoundTripFaces);
            Assert.Equal(quads.VertexCount, quads.PlyRoundTripVertices);
            Assert.Equal(quads.FaceCount, quads.PlyRoundTripFaces);
            Assert.Equal(0.0, quads.PlyMaxVertexDrift);
            Assert.True(quads.ObjMaxVertexDrift <= 1e-9 * scale, $"ObjMaxVertexDrift={quads.ObjMaxVertexDrift}");
        }

        [Fact]
        public void LightweightPart_FullPipeline_MatchesReferenceOnScaledRotatedShiftedFrame()
        {
            double s = 0.0625; // exact 2^-4 scaling with rotation + shift across full L-bracket + infill + LOD
            double volScale = s * s * s;
            var rot = Quaterniond.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 37.0);
            var shift = new Vector3d(12.5, -8.25, 4.75);

            var solid = LightweightPartShowcaseExample.BuildParametricBracket(s, rot, shift);
            AssertCleanClosedSolid(solid.SolidBracket, "fullScaled:solid");
            Assert.True(Math.Abs(solid.Volume / volScale - fixture.Solid.Volume) <= 1e-5 * fixture.Solid.Volume);

            var infill = LightweightPartShowcaseExample.BuildLightweightInfill(solid.SolidBracket, solid.Volume, s, rot, shift);
            AssertCleanClosedSolid(infill.LightweightBracket, "fullScaled:light");
            Assert.True(Math.Abs(infill.MassReductionPercent - fixture.Infill.MassReductionPercent) <= 0.1);
        }

        [Fact]
        public void LightweightPart_Stages_AreInvariantUnderInputPermutation()
        {
            DMesh3 permSolid = Invariance.Permuted(fixture.Solid.SolidBracket, 47);

            var insetPerm = new MeshMiteredOffset {
                Mesh = permSolid,
                Mode = MeshMiteredOffset.OffsetModes.Inward,
                Distance = 3.25,
                MiterLimit = 4.0
            };
            Assert.True(insetPerm.Compute());
            Assert.True(insetPerm.RoundingClean, insetPerm.Error);
            Assert.True(Invariance.VertexDistance(fixture.Infill.InsetCore, insetPerm.Result) <= 1e-9);

            var tetPerm = LightweightPartShowcaseExample.TetrahedralizeBracket(permSolid);
            Assert.Equal(0, tetPerm.InvertedTetCount);
            Assert.True(tetPerm.TetCount > 4000);
            Assert.True(tetPerm.MinDihedralDeg >= 5.0);
            double tetVol = LightweightPartFixture.ComputeTetMeshVolume(tetPerm.TetMesh);
            double tetRel = Math.Abs(tetVol - fixture.TetTotalVolume) / fixture.TetTotalVolume;
            Assert.True(tetRel <= 0.02, $"Permuted tetVol={tetVol} vs {fixture.TetTotalVolume} (rel={tetRel:E3})");

            var quadPerm = LightweightPartShowcaseExample.QuadRemeshAndInterchange(permSolid);
            Assert.Equal(QuadRemeshStatus.Success, quadPerm.Status);
            Assert.True(quadPerm.QuadFractionPct >= 70.0, $"Permuted QuadPct={quadPerm.QuadFractionPct}");
            AssertPolyRoundTripExact(quadPerm, 1.0);
            Assert.True(quadPerm.HausdorffUpper < 5.0, $"Permuted QuadHausdorff={quadPerm.HausdorffUpper}");

            DMesh3 permTpms = Invariance.Permuted(fixture.TpmsSmallRef, 73);
            var lodPerm = LightweightPartShowcaseExample.BuildCertifiedLod(permTpms);
            AssertCleanClosedSolid(lodPerm.LodMesh, "permLod");
            Assert.Equal(0, lodPerm.EnvelopeOutsideTriangles);
            Assert.True(lodPerm.HausdorffUpper <= lodPerm.MaxDeviationSetting);
        }

        [Fact]
        public void LightweightPart_MarkdownSnippetsLengthsAssetsAndVendorCompliance()
        {
            string root = FindRepoRoot();
            string guidePath = Path.Combine(root, "docs", "guides", "showcases", "lightweight-part.md");
            string indexPath = Path.Combine(root, "docs", "guides", "showcases", "README.md");
            string designPath = Path.Combine(root, "docs", "internal", "design", "SHOWCASE_LIGHTWEIGHT_PART.md");
            string csPath = Path.Combine(root, "docs", "examples", "LightweightPartShowcaseExample.cs");
            string docRenderDir = Path.Combine(root, "tools", "DocRender");

            Assert.True(File.Exists(guidePath), "Missing showcase guide: " + guidePath);
            Assert.True(File.Exists(indexPath), "Missing showcases index: " + indexPath);
            Assert.True(File.Exists(designPath), "Missing showcase design note: " + designPath);
            Assert.True(File.Exists(csPath));
            Assert.True(Directory.Exists(docRenderDir));

            VerifyMarkdownSnippetsAndLengths(root, guidePath, expectedMinimumSnippets: 5);
            VerifyMarkdownSnippetsAndLengths(root, indexPath, expectedMinimumSnippets: 0);
            VerifyMarkdownSnippetsAndLengths(root, designPath, expectedMinimumSnippets: 0);

            string[] assets = {
                Path.Combine(root, "docs", "guides", "showcases", "assets", "lightweight-part-bracket-and-lattice.png"),
                Path.Combine(root, "docs", "guides", "showcases", "assets", "lightweight-part-tet-and-quads.png")
            };
            byte[] pngMagic = { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A };
            foreach (string png in assets) {
                Assert.True(File.Exists(png), "Missing rendered PNG asset: " + png);
                byte[] bytes = File.ReadAllBytes(png);
                Assert.True(bytes.Length > 4096, "PNG suspiciously small: " + png);
                for (int i = 0; i < pngMagic.Length; ++i)
                    Assert.Equal(pngMagic[i], bytes[i]);
            }

            string[] vendorNames = {
                "Unity", "Rhino", "Grasshopper", "Revit", "AutoCAD", "SolidWorks", "Blender",
                "Maya", "Houdini", "ZBrush", "MeshLab", "3ds Max", "Unreal", "Fusion 360",
                "CATIA", "Creo", "ParaView", "Ansys", "Abaqus"
            };
            var filesToCheck = new List<string> { guidePath, indexPath, designPath, csPath };
            filesToCheck.AddRange(Directory.GetFiles(docRenderDir, "*.cs", SearchOption.AllDirectories));
            filesToCheck.AddRange(Directory.GetFiles(docRenderDir, "*.md", SearchOption.AllDirectories));
            foreach (string file in filesToCheck) {
                if (file.Contains(Path.DirectorySeparatorChar + "bin" + Path.DirectorySeparatorChar)
                    || file.Contains(Path.DirectorySeparatorChar + "obj" + Path.DirectorySeparatorChar))
                    continue;
                string text = File.ReadAllText(file);
                foreach (string vendor in vendorNames) {
                    Assert.DoesNotMatch(
                        new Regex(@"\b" + Regex.Escape(vendor) + @"\b", RegexOptions.IgnoreCase),
                        text);
                }
            }
        }

        public static IEnumerable<object[]> Similarity3DNamesExceptExtreme() => Similarity.NamesExceptExtremeFrame();

        static void VerifyMarkdownSnippetsAndLengths(string root, string mdPath, int expectedMinimumSnippets)
        {
            string[] lines = File.ReadAllLines(mdPath);
            int snippetCount = 0;

            bool inFence = false;
            string fenceChar = null;
            int fenceLen = 0;
            bool inParagraph = false;
            int paraLen = 0;

            for (int i = 0; i < lines.Length; ++i) {
                string raw = lines[i];
                string trimmed = raw.Trim();

                if (!inFence && (trimmed.StartsWith("```") || trimmed.StartsWith("~~~"))) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    inFence = true;
                    fenceChar = trimmed.StartsWith("`") ? "`" : "~";
                    fenceLen = 0;
                    while (fenceLen < trimmed.Length && trimmed[fenceLen] == fenceChar[0]) fenceLen++;
                    string lang = trimmed.Substring(fenceLen).Trim().ToLowerInvariant();
                    Assert.False(lang == "csharp" || lang == "cs" || lang == "c#",
                        $"Uncaptured C# fence outside <!-- snippet: ... --> block in {Path.GetFileName(mdPath)} line {i + 1}");
                    continue;
                }
                if (inFence) {
                    int closing = 0;
                    while (closing < trimmed.Length && trimmed[closing] == fenceChar[0]) closing++;
                    if (closing >= fenceLen && trimmed.Length == closing)
                        inFence = false;
                    continue;
                }

                Match marker = Regex.Match(trimmed, @"^<!--\s*snippet:\s*([^#\s]+)#([^\s]+)\s*-->$");
                if (marker.Success) {
                    string exampleFile = Path.Combine(root, "docs", "examples", marker.Groups[1].Value);
                    string snippetId = marker.Groups[2].Value;
                    string expected = ExtractSnippet(exampleFile, snippetId);

                    int j = i + 1;
                    while (j < lines.Length && string.IsNullOrWhiteSpace(lines[j])) j++;
                    Assert.True(j < lines.Length && lines[j].TrimStart().StartsWith("```csharp"),
                        $"Expected csharp fence after snippet {snippetId}");

                    var actualSb = new StringBuilder();
                    j++;
                    while (j < lines.Length && lines[j].Trim() != "```") {
                        actualSb.AppendLine(lines[j]);
                        j++;
                    }
                    Assert.True(j < lines.Length, $"Unclosed csharp fence for snippet {snippetId}");
                    int afterFence = j + 1;
                    while (afterFence < lines.Length && string.IsNullOrWhiteSpace(lines[afterFence])) afterFence++;
                    Assert.True(afterFence < lines.Length && Regex.IsMatch(lines[afterFence].Trim(), @"^<!--\s*/snippet\s*-->$"),
                        $"Missing <!-- /snippet --> after snippet {snippetId}");

                    string actual = actualSb.ToString().Replace("\r\n", "\n").TrimEnd();
                    Assert.Equal(expected, actual);
                    snippetCount++;
                    i = afterFence;
                    continue;
                }

                if (trimmed.StartsWith("|") && trimmed.Contains("|")) {
                    Assert.True(raw.Length <= 500, $"{Path.GetFileName(mdPath)} table row > 500 chars at line {i + 1}: len={raw.Length}");
                    continue;
                }

                if (string.IsNullOrWhiteSpace(trimmed) || trimmed.StartsWith("#") || trimmed == "---"
                    || trimmed.StartsWith("<!--") || trimmed.StartsWith("![")) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    continue;
                }

                if (trimmed.StartsWith(">") || trimmed.StartsWith("- ") || trimmed.StartsWith("* ")
                    || Regex.IsMatch(trimmed, @"^\d+\.\s")) {
                    if (inParagraph) {
                        Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} paragraph > 700 chars near line {i}");
                        inParagraph = false;
                        paraLen = 0;
                    }
                    Assert.True(raw.Length <= 700, $"{Path.GetFileName(mdPath)} list/blockquote > 700 chars at line {i + 1}: len={raw.Length}");
                    continue;
                }

                paraLen = inParagraph ? paraLen + 1 + trimmed.Length : trimmed.Length;
                inParagraph = true;
            }
            if (inParagraph)
                Assert.True(paraLen <= 700, $"{Path.GetFileName(mdPath)} trailing paragraph > 700 chars: len={paraLen}");

            Assert.True(snippetCount >= expectedMinimumSnippets,
                $"Expected at least {expectedMinimumSnippets} synced snippets in {Path.GetFileName(mdPath)}, found {snippetCount}");
        }

        static string ExtractSnippet(string csPath, string snippetId)
        {
            string[] lines = File.ReadAllLines(csPath);
            string startTag = "// <snippet:" + snippetId + ">";
            string endTag = "// </snippet:" + snippetId + ">";
            int start = -1, end = -1;
            for (int i = 0; i < lines.Length; ++i) {
                string t = lines[i].Trim();
                if (t == startTag) start = i;
                else if (t == endTag && start >= 0) { end = i; break; }
            }
            Assert.True(start >= 0 && end > start, $"Snippet '{snippetId}' not found in {csPath}");

            var raw = new List<string>();
            int minIndent = int.MaxValue;
            for (int i = start + 1; i < end; ++i) {
                string line = lines[i];
                raw.Add(line);
                if (!string.IsNullOrWhiteSpace(line)) {
                    int indent = 0;
                    while (indent < line.Length && line[indent] == ' ') indent++;
                    if (indent < minIndent) minIndent = indent;
                }
            }
            if (minIndent == int.MaxValue) minIndent = 0;
            var sb = new StringBuilder();
            foreach (string line in raw) {
                if (string.IsNullOrWhiteSpace(line)) sb.AppendLine();
                else sb.AppendLine(line.Substring(Math.Min(minIndent, line.Length)));
            }
            return sb.ToString().Replace("\r\n", "\n").TrimEnd();
        }

        static string FindRepoRoot()
        {
            for (var dir = new DirectoryInfo(Directory.GetCurrentDirectory()); dir != null; dir = dir.Parent) {
                if (File.Exists(Path.Combine(dir.FullName, "geometry3Sharp_netstandard.csproj")))
                    return dir.FullName;
            }
            throw new DirectoryNotFoundException("Repository root not found.");
        }
    }

    public class LightweightPartDocExamplesTests : IClassFixture<LightweightPartFixture>
    {
        readonly LightweightPartFixture fixture;

        public LightweightPartDocExamplesTests(LightweightPartFixture fixture)
        {
            this.fixture = fixture;
        }

        [Fact]
        public void LightweightPartShowcaseExample_BuildsBracketAndGyroidInfill()
        {
            var solid = fixture.Solid;
            Assert.Equal("", solid.CleanReason);
            Assert.Equal(340, solid.Triangles);
            Assert.InRange(solid.Volume, 45434.775, 45434.785);

            var infill = fixture.Infill;
            Assert.Equal("", infill.InsetCleanReason);
            Assert.Equal("", infill.TpmsCleanReason);
            Assert.Equal("", infill.LightweightCleanReason);
            double insetVol = MeshMeasurements.VolumeArea(
                infill.InsetCore, infill.InsetCore.TriangleIndices(), infill.InsetCore.GetVertex).x;
            Assert.True(infill.HollowVolume > (solid.Volume - insetVol) + 1000.0,
                $"Expected Gyroid infill inside cavity; hollowVol={infill.HollowVolume}, solid-inset={solid.Volume - insetVol}");
            Assert.Equal(1278, infill.Triangles);
            Assert.InRange(infill.HollowVolume, 34523.705, 34523.715);
            Assert.InRange(infill.MassReductionPercent, 24.005, 24.015);
        }

        [Fact]
        public void LightweightPartShowcaseExample_BuildsTetMeshAndExportsMsh41()
        {
            var tets = fixture.Tets;
            Assert.Equal(MeshTetrahedralization.TetStatus.Success, tets.Status);
            Assert.Equal(0, tets.InvertedTetCount);
            Assert.Equal(2866, tets.VertexCount);
            Assert.Equal(10054, tets.TetCount);
            Assert.InRange(tets.MinDihedralDeg, 10.033, 10.043);
            Assert.Contains("$MeshFormat", tets.Msh41Text);
        }

        [Fact]
        public void LightweightPartShowcaseExample_BuildsQuadMeshAndRoundTripsInterchange()
        {
            var quads = fixture.Quads;
            Assert.Equal(QuadRemeshStatus.Success, quads.Status);
            Assert.Equal(751, quads.VertexCount);
            Assert.Equal(780, quads.FaceCount);
            Assert.Equal(660, quads.QuadCount);
            Assert.InRange(quads.QuadFractionPct, 84.55, 84.65);
            Assert.True(quads.ObjTopologyExact);
            Assert.True(quads.PlyTopologyExact);
            Assert.Equal(quads.VertexCount, quads.ObjRoundTripVertices);
            Assert.Equal(quads.FaceCount, quads.ObjRoundTripFaces);
            Assert.Equal(quads.VertexCount, quads.PlyRoundTripVertices);
            Assert.Equal(quads.FaceCount, quads.PlyRoundTripFaces);
            Assert.Equal(0.0, quads.PlyMaxVertexDrift);
            Assert.True(quads.ObjMaxVertexDrift <= 1e-9);
            Assert.InRange(quads.HausdorffUpper, 1.0505, 1.0515);
            Assert.True(quads.HausdorffUpper < 1.5);
        }

        [Fact]
        public void LightweightPartShowcaseExample_CertifiesLodWithHausdorffAndEnvelope()
        {
            var lod = fixture.Lod;
            Assert.Equal("", lod.LodCleanReason);
            // 772 (39.6%) before #3108 (Reducer.MinCollapseTriangleAreaRelative refuses one near-degenerate collapse).
            Assert.Equal(774, lod.LodTriangles);
            Assert.InRange(lod.ReductionRatioPct, 39.40, 39.50);
            // Moved from 0.1889 with #2828 (canonical offset input order retriangulates the bracket).
            Assert.InRange(lod.HausdorffUpper, 0.18715, 0.18725);     // (0.18731 without the patch bound, the default before #4527)
            Assert.True(lod.HausdorffUpper <= lod.MaxDeviationSetting);
            Assert.Equal(EnvelopeStatus.Ready, lod.EnvelopeStatus);
            Assert.Equal(0, lod.EnvelopeOutsideTriangles);

            var liveLod = fixture.TpmsSmallLodRef;
            Assert.Equal("", liveLod.LodCleanReason);
            Assert.True(liveLod.LodTriangles < liveLod.SourceTriangles);
            Assert.True(liveLod.HausdorffUpper <= liveLod.MaxDeviationSetting);
            Assert.Equal(EnvelopeStatus.Ready, liveLod.EnvelopeStatus);
            Assert.Equal(0, liveLod.EnvelopeOutsideTriangles);
        }
    }
}
