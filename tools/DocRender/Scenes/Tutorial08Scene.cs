// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;

namespace DocRender.Scenes
{
    public sealed class Tutorial08Scene : IDocRenderScene
    {
        public string Name => "tutorials-08";

        public void Render(string repoRoot)
        {
            string outDir = Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets");
            Directory.CreateDirectory(outDir);

            Tutorial08PointCloudsAndReconstructionExample.ReconstructionResult rec =
                Tutorial08PointCloudsAndReconstructionExample.CompareFastWindingVsPointCloudSurface(400);
            Tutorial08PointCloudsAndReconstructionExample.GroundFilterResult csf =
                Tutorial08PointCloudsAndReconstructionExample.ClassifyGroundPoints();
            Tutorial08PointCloudsAndReconstructionExample.UtmPointWrapResult utmWrap =
                Tutorial08PointCloudsAndReconstructionExample.WrapPointCloudAtUtm(240);

            string outPng = Path.Combine(outDir, "t08-point-clouds-and-reconstruction.png");
            var panels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "PointCloudSurface (No Normals)",
                    Subtitle = $"{rec.CompleteTriangles} tris | V={rec.CompleteVolume:F3}",
                    YawDeg = 35.0,
                    PitchDeg = 24.0,
                    Layers = {
                        new MeshLayer(rec.ModernCompleteMesh, RgbColor.SlateBlue) {
                            ShowEdges = false,
                            HighlightCreases = false
                        },
                        new PointLayer(rec.CompletePoints, RgbColor.Amber, radius: 2)
                    }
                },
                new RenderPanel {
                    Title = "Gapped Cloud Bridged by Wrap",
                    Subtitle = $"WrapFrac={rec.GappedWrapAreaFraction:F3} | Closed={rec.GappedClosed}",
                    YawDeg = 35.0,
                    PitchDeg = 32.0,
                    Layers = {
                        new MeshLayer(rec.ModernGappedMesh, RgbColor.Teal) {
                            ShowEdges = false,
                            HighlightCreases = false
                        },
                        new PointLayer(rec.GappedPoints, RgbColor.Amber, radius: 2)
                    }
                },
                new RenderPanel {
                    Title = "ClothSimulationFilter (Ground vs Roof)",
                    Subtitle = $"Ground={csf.TrueGroundPredicted}/{csf.GroundCount} | Acc={csf.AccuracyPct:F1}%",
                    YawDeg = 38.0,
                    PitchDeg = 28.0,
                    Layers = {
                        new PointLayer(csf.AllPoints, RgbColor.Green, radius: 3) {
                            PointColor = idx => csf.PredictedIsGround[idx] ? RgbColor.Green : RgbColor.Coral
                        }
                    }
                },
                new RenderPanel {
                    Title = "MeshAlphaWrap(Points) at UTM",
                    Subtitle = $"{utmWrap.UtmCenterOnTriangles} tris | Drift={utmWrap.MaxUtmVsOriginVertexDrift:E1}",
                    YawDeg = 36.0,
                    PitchDeg = 26.0,
                    Layers = {
                        new MeshLayer(utmWrap.OriginWrapMesh, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = false
                        },
                        new PointLayer(utmWrap.OriginPoints, RgbColor.Coral, radius: 2)
                    }
                }
            };
            MeshPngRenderer.RenderComposite(
                480, 440, columns: 2, panels,
                "Tutorial 8: Point Cloud Surface, Ground Filtering & UTM Wrap", outPng);
        }
    }
}
