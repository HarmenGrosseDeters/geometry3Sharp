// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;

namespace DocRender.Scenes
{
    public sealed class Tutorial04Scene : IDocRenderScene
    {
        public string Name => "tutorials-04";

        public void Render(string repoRoot)
        {
            string outDir = Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets");
            Directory.CreateDirectory(outDir);

            Tutorial04BooleansAndOffsetsExample.BooleanComparisonResult boolCmp =
                Tutorial04BooleansAndOffsetsExample.CompareVoxelVsExactBoolean(0.08);
            Tutorial04BooleansAndOffsetsExample.PipelineDiagnosticResult diagRes =
                Tutorial04BooleansAndOffsetsExample.RunPipelineDiagnoseAndRepair();

            AxisAlignedBox3d boolBounds = MeshPngRenderer.ComputeBounds(
                boolCmp.VoxelBooleanMesh,
                boolCmp.ExactBooleanMesh,
                diagRes.RepairedMesh);

            string boolPng = Path.Combine(outDir, "t04-boolean-sdf-vs-exact.png");
            var boolPanels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "1.0.324: Voxel SDF + MC",
                    Subtitle = $"{boolCmp.VoxelTriangles} tris; V={boolCmp.VoxelVolume:F3}",
                    YawDeg = 38.0,
                    PitchDeg = 26.0,
                    SharedBounds = boolBounds,
                    Layers = {
                        new MeshLayer(boolCmp.VoxelBooleanMesh, RgbColor.Steel) {
                            ShowEdges = false,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Today: ExactMesh Lazy Chain",
                    Subtitle = $"{boolCmp.ExactTriangles} tris; V={boolCmp.ExactVolume:F3}",
                    YawDeg = 38.0,
                    PitchDeg = 26.0,
                    SharedBounds = boolBounds,
                    Layers = {
                        new MeshLayer(boolCmp.ExactBooleanMesh, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Today: SolidBooleanPipeline",
                    Subtitle = $"AutoRepair; {diagRes.RepairedTriangles} tris",
                    YawDeg = 38.0,
                    PitchDeg = 26.0,
                    SharedBounds = boolBounds,
                    Layers = {
                        new MeshLayer(diagRes.RepairedMesh, RgbColor.Teal) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                }
            };
            MeshPngRenderer.RenderComposite(
                480, 460, columns: 3, boolPanels,
                "Tutorial 4: Voxel Boolean vs ExactMesh & SolidBooleanPipeline", boolPng);

            Tutorial04BooleansAndOffsetsExample.ContouringAndOffsetResult offCmp =
                Tutorial04BooleansAndOffsetsExample.CompareContouringAndOffsets(0.12, 0.14, 0.08);

            AxisAlignedBox3d offsetBounds = MeshPngRenderer.ComputeBounds(
                offCmp.MiteredOutwardMesh,
                offCmp.CertifiedOffsetMesh,
                offCmp.ClassicSdfOffsetMesh);

            string offsetPng = Path.Combine(outDir, "t04-offset-mc-vs-mitered.png");
            var offsetPanels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "DualContouring (ExactHermite)",
                    Subtitle = $"{offCmp.DualContourExactTriangles} tris; H={offCmp.DualContourExactHausdorff:F4}",
                    YawDeg = 36.0,
                    PitchDeg = 28.0,
                    SharedBounds = null,
                    Layers = {
                        new MeshLayer(offCmp.DualContourExactMesh, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "1.0.324: SDF + MarchingCubes",
                    Subtitle = $"{offCmp.ClassicOffsetTriangles} tris; V={offCmp.ClassicOffsetVolume:F2}",
                    YawDeg = 36.0,
                    PitchDeg = 28.0,
                    SharedBounds = offsetBounds,
                    Layers = {
                        new MeshLayer(offCmp.ClassicSdfOffsetMesh, RgbColor.Steel) {
                            ShowEdges = false,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Certified MeshOffset (+0.12)",
                    Subtitle = $"{offCmp.CertifiedOffsetTriangles} tris; Band={offCmp.CertifiedBandDeviation:F4}",
                    YawDeg = 36.0,
                    PitchDeg = 28.0,
                    SharedBounds = offsetBounds,
                    Layers = {
                        new MeshLayer(offCmp.CertifiedOffsetMesh, RgbColor.Amber) {
                            ShowEdges = false,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "MeshMiteredOffset (Out +0.12)",
                    Subtitle = $"{offCmp.MiteredOutwardTriangles} tris; V={offCmp.MiteredOutwardVolume:F3}",
                    YawDeg = 36.0,
                    PitchDeg = 28.0,
                    SharedBounds = offsetBounds,
                    Layers = {
                        new MeshLayer(offCmp.MiteredOutwardMesh, RgbColor.Green) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                }
            };
            MeshPngRenderer.RenderComposite(
                540, 480, columns: 2, offsetPanels,
                "Tutorial 4: DualContouring, Certified MeshOffset & MeshMiteredOffset", offsetPng);
        }
    }
}
