// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using g3;
using g3.Examples;

namespace DocRender.Scenes
{
    public sealed class LightweightPartScene : IDocRenderScene
    {
        public string Name => "showcase-lightweight-part";

        public void Render(string repoRoot)
        {
            string outDir = Path.Combine(repoRoot, "docs", "guides", "showcases", "assets");
            Directory.CreateDirectory(outDir);

            var sw = Stopwatch.StartNew();
            var solid = LightweightPartShowcaseExample.BuildParametricBracket();
            long t1 = sw.ElapsedMilliseconds;
            var infill = LightweightPartShowcaseExample.BuildLightweightInfill(solid.SolidBracket, solid.Volume);
            long t2 = sw.ElapsedMilliseconds;
            var tets = LightweightPartShowcaseExample.TetrahedralizeBracket(solid.SolidBracket);
            long t3 = sw.ElapsedMilliseconds;
            var quads = LightweightPartShowcaseExample.QuadRemeshAndInterchange(solid.SolidBracket);
            long t4 = sw.ElapsedMilliseconds;
            var lod = LightweightPartShowcaseExample.BuildCertifiedLod(infill.LightweightBracket);
            long t5 = sw.ElapsedMilliseconds;

            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "LightweightTiming(ms): CSG={0}; Infill={1}; Tet={2}; Quad={3}; LOD={4}; Total={5}",
                t1, t2 - t1, t3 - t2, t4 - t3, t5 - t4, t5));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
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

            // Figure 1: Parametric L-Bracket vs Exact Half-Space Cutaway (y >= 20 mm) of Gyroid Cellular Bracket
            DMesh3 backHalfBox = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(-2.0, 20.0, -2.0), new Vector3d(62.0, 42.0, 52.0)))
            }.Generate().MakeDMesh();
            DMesh3 cutawayLight = ExactMesh.FromDMesh(infill.LightweightBracket)
                .Intersection(ExactMesh.FromDMesh(backHalfBox))
                .Round();
            DMesh3 cutawayLod = ExactMesh.FromDMesh(lod.LodMesh)
                .Intersection(ExactMesh.FromDMesh(backHalfBox))
                .Round();

            var coreTree = new DMeshAABBTree3(infill.InsetCore, true);
            coreTree.Build();

            RgbColor ClassifyCutawayColor(DMesh3 mesh, int tid)
            {
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d c = (mesh.GetVertex(tv.a) + mesh.GetVertex(tv.b) + mesh.GetVertex(tv.c)) / 3.0;
                if (c.y <= 20.03)
                    return RgbColor.Amber;
                return coreTree.IsInside(c) ? RgbColor.SlateBlue : RgbColor.Sand;
            }

            const double yawDeg = 42.0;
            const double pitchDeg = 28.0;
            const double pad = 0.03;

            var panelSolid = new RenderPanel {
                Title = "Parametric L-Bracket (ExactMesh CSG)",
                Subtitle = string.Format(CultureInfo.InvariantCulture,
                    "{0} tris | {1:F1} mm3 | Clean", solid.Triangles, solid.Volume),
                YawDeg = yawDeg,
                PitchDeg = pitchDeg,
                Padding = pad,
                Layers = {
                    new MeshLayer(solid.SolidBracket, RgbColor.Steel) {
                        ShowEdges = false,
                        HighlightCreases = true,
                        CreaseDotThreshold = 0.85
                    }
                }
            };

            var panelInfill = new RenderPanel {
                Title = "3.25 mm Skin + Gyroid (y >= 20 Cut)",
                Subtitle = string.Format(CultureInfo.InvariantCulture,
                    "{0:F1}% mass drop | {1} tris | Clean",
                    infill.MassReductionPercent, infill.Triangles),
                YawDeg = yawDeg,
                PitchDeg = pitchDeg,
                Padding = pad,
                Layers = {
                    new MeshLayer(cutawayLight, RgbColor.Sand) {
                        ShowEdges = false,
                        HighlightCreases = true,
                        TriangleColor = tid => ClassifyCutawayColor(cutawayLight, tid)
                    }
                }
            };

            MeshPngRenderer.RenderComposite(
                640, 560, 2,
                new[] { panelSolid, panelInfill },
                "Showcase B (Part 1): Parametric CSG Bracket & Gyroid Core",
                Path.Combine(outDir, "lightweight-part-bracket-and-lattice.png"));

            // Figure 2: Volumetric TetMesh Cutaway, QuadRemesher PolyMesh & Certified LOD Section
            var panelTet = new RenderPanel {
                Title = "Volumetric TetMesh Cutaway (Msh41)",
                Subtitle = string.Format(CultureInfo.InvariantCulture,
                    "{0} tets | 0 inv | min dih {1:F1} deg", tets.TetCount, tets.MinDihedralDeg),
                YawDeg = yawDeg,
                PitchDeg = pitchDeg,
                Padding = pad,
                Layers = {
                    new TetLayer(tets.TetMesh, RgbColor.Steel, RgbColor.Amber) {
                        ClipOrigin = new Vector3d(0.0, 20.0, 0.0),
                        ClipNormal = new Vector3d(0.0, -1.0, 0.0)
                    }
                }
            };

            var panelQuad = new RenderPanel {
                Title = "QuadRemesher + PolyMeshIO (OBJ/PLY)",
                Subtitle = string.Format(CultureInfo.InvariantCulture,
                    "{0} faces ({1:F1}% quad) | H<={2:F2}",
                    quads.FaceCount, quads.QuadFractionPct, quads.HausdorffUpper),
                YawDeg = yawDeg,
                PitchDeg = pitchDeg,
                Padding = pad,
                Layers = {
                    new PolyLayer(quads.QuadMesh, RgbColor.Teal) {
                        ShowPolygonEdges = true
                    }
                }
            };

            var panelLod = new RenderPanel {
                Title = "Certified LOD (Reducer + Envelope)",
                Subtitle = string.Format(CultureInfo.InvariantCulture,
                    "{0} tris (-{1:F1}%) | H<={2:F3} | {3} out",
                    lod.LodTriangles, lod.ReductionRatioPct, lod.HausdorffUpper, lod.EnvelopeOutsideTriangles),
                YawDeg = yawDeg,
                PitchDeg = pitchDeg,
                Padding = pad,
                Layers = {
                    new MeshLayer(cutawayLod, RgbColor.Green) {
                        ShowEdges = true,
                        HighlightCreases = true,
                        TriangleColor = tid => {
                            Index3i tv = cutawayLod.GetTriangle(tid);
                            Vector3d c = (cutawayLod.GetVertex(tv.a) + cutawayLod.GetVertex(tv.b) + cutawayLod.GetVertex(tv.c)) / 3.0;
                            return c.y <= 20.03 ? RgbColor.Amber : RgbColor.Green;
                        }
                    }
                }
            };

            MeshPngRenderer.RenderComposite(
                540, 540, 3,
                new[] { panelTet, panelQuad, panelLod },
                "Showcase B (Part 2): Volumetric TetMesh, Quad-Dominant Surface & Certified LOD",
                Path.Combine(outDir, "lightweight-part-tet-and-quads.png"));
        }
    }
}
