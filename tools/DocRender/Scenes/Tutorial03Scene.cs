// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;
using gs;

namespace DocRender.Scenes
{
    internal sealed class Tutorial03Scene : IDocRenderScene
    {
        public string Name => "tutorials-03";

        public void Render(string repoRoot)
        {
            string assetsDir = Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets");
            Directory.CreateDirectory(assetsDir);

            RenderRemeshAndSizing(Path.Combine(assetsDir, "t03-remesh-safe-and-quality.png"));
            RenderRepairEscalation(Path.Combine(assetsDir, "t03-repair-escalation.png"));
        }

        static Func<int, RgbColor?> ColorSlivers(DMesh3 mesh, RgbColor baseColor)
        {
            return tid => {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                TriangleQualityStatistics.Measure(a, b, c, out double minAng, out _, out _, out _, out _);
                if (minAng < 15.0)
                    return RgbColor.Coral;
                return baseColor;
            };
        }

        static void RenderRemeshAndSizing(string outputPath)
        {
            var r = Tutorial03RemeshingAndRepairExample.CompareClassicVsSafeRemesh();
            var a = Tutorial03RemeshingAndRepairExample.CompareUniformVsAdaptiveSizing();

            AxisAlignedBox3d rBounds = MeshPngRenderer.ComputeBounds(r.InputMesh, r.ClassicMesh, r.QualityMesh);
            AxisAlignedBox3d aBounds = MeshPngRenderer.ComputeBounds(a.AdaptiveMesh);

            var panels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "Input Stepped Plate",
                    Subtitle = $"{r.InputTriangles} tris | sharp 90-deg creases",
                    SharedBounds = rBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(r.InputMesh, RgbColor.Steel) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Classic Remesher (1.0.324)",
                    Subtitle = $"Min {r.ClassicMinAngleDeg:F1} deg | {r.ClassicSelfIntersections} SI | edges drift",
                    SharedBounds = rBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(r.ClassicMesh, RgbColor.Amber) {
                            ShowEdges = true,
                            HighlightCreases = false,
                            TriangleColor = ColorSlivers(r.ClassicMesh, RgbColor.Amber)
                        }
                    }
                },
                new RenderPanel {
                    Title = "Safe + QualityPass + Cert",
                    Subtitle = $"Min {r.QualityMinAngleDeg:F1} deg | {r.QualitySelfIntersections} SI | Pass={r.CertificatePassed}",
                    SharedBounds = rBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(r.QualityMesh, RgbColor.Teal) {
                            ShowEdges = true,
                            HighlightCreases = true,
                            TriangleColor = ColorSlivers(r.QualityMesh, RgbColor.Teal)
                        }
                    }
                },
                new RenderPanel {
                    Title = "Adaptive Sizing (Curv + Wall)",
                    Subtitle = $"{a.AdaptiveTriangles} tris | fin mean {a.AdaptiveMeanFinEdge:F2} vs flat {a.AdaptiveMeanFlatEdge:F2}",
                    SharedBounds = aBounds,
                    YawDeg = 46,
                    PitchDeg = 30,
                    Layers = {
                        new MeshLayer(a.AdaptiveMesh, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = true,
                            TriangleColor = ColorSlivers(a.AdaptiveMesh, RgbColor.SlateBlue)
                        }
                    }
                }
            };

            MeshPngRenderer.RenderComposite(
                panelWidth: 460,
                panelHeight: 330,
                columns: 2,
                panels: panels,
                mainTitle: "Tutorial 3: Remeshing Safeguards, Quality Pass, and Adaptive Sizing",
                outputPath: outputPath);
        }

        static void RenderRepairEscalation(string outputPath)
        {
            var rep = Tutorial03RemeshingAndRepairExample.CompareRepairEscalation();

            AxisAlignedBox3d asmBounds = MeshPngRenderer.ComputeBounds(
                rep.AssemblyInput, rep.AssemblyAutoRepair, rep.AssemblyRobustRepair);
            AxisAlignedBox3d soupBounds = MeshPngRenderer.ComputeBounds(
                rep.SoupInput, rep.SoupRobustSolidify, rep.SoupWrapSnapped);

            var panels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "1. Overlapping Cracked Bars",
                    Subtitle = "Hole + flipped faces + overlap",
                    SharedBounds = asmBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(rep.AssemblyInput, RgbColor.Sand) {
                            ShowEdges = true,
                            HighlightBoundaryEdges = true,
                            HighlightCreases = true,
                            TwoSided = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "2. MeshAutoRepair Alone",
                    Subtitle = $"Closed, leaves {rep.AssemblyAutoSelfIntersections} self-intersections",
                    SharedBounds = asmBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(rep.AssemblyAutoRepair, RgbColor.Amber) {
                            ShowEdges = true,
                            HighlightBoundaryEdges = true,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "3. MeshRobustRepair (Exact)",
                    Subtitle = $"Path={rep.AssemblyRobustPath} | {rep.AssemblyRobustSelfIntersections} SI | clean",
                    SharedBounds = asmBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(rep.AssemblyRobustRepair, RgbColor.Teal) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "4. Unwelded Open CAD Soup",
                    Subtitle = "Open channel + inner baffle",
                    SharedBounds = soupBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(rep.SoupInput, RgbColor.Coral) {
                            ShowEdges = true,
                            HighlightBoundaryEdges = true,
                            TwoSided = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "5. Robust Repair (Escalated)",
                    Subtitle = $"Path={rep.SoupSolidifyPath} | {rep.SoupSolidifyTriangles} tris | clean",
                    SharedBounds = soupBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(rep.SoupRobustSolidify, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = false
                        }
                    }
                },
                new RenderPanel {
                    Title = "6. MeshAlphaWrap + SnapToInput",
                    Subtitle = $"Snapped {100.0 * rep.SoupWrapSnappedMovedShare:F1}% verts | H<={rep.SoupWrapSnappedHausdorffUpper:F2}",
                    SharedBounds = soupBounds,
                    YawDeg = 42,
                    PitchDeg = 28,
                    Layers = {
                        new MeshLayer(rep.SoupWrapSnapped, RgbColor.Green) {
                            ShowEdges = true,
                            HighlightCreases = false
                        }
                    }
                }
            };

            MeshPngRenderer.RenderComposite(
                panelWidth: 380,
                panelHeight: 300,
                columns: 3,
                panels: panels,
                mainTitle: "Tutorial 3: Repair Escalation Ladder and Snapped Alpha Wrap",
                outputPath: outputPath);
        }
    }
}
