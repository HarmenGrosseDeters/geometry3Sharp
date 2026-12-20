// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;

namespace DocRender.Scenes
{
    public sealed class Tutorial06Scene : IDocRenderScene
    {
        public string Name => "tutorials-06";

        public void Render(string repoRoot)
        {
            string outDir = Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets");
            Directory.CreateDirectory(outDir);

            Tutorial06ImplicitAndLatticesExample.ThinShellResult shell =
                Tutorial06ImplicitAndLatticesExample.CompareThinShellContouring(0.1, 0.0125);
            Tutorial06ImplicitAndLatticesExample.TpmsResult tpms =
                Tutorial06ImplicitAndLatticesExample.GenerateTpmsLattices(12);
            Tutorial06ImplicitAndLatticesExample.LoftResult loft =
                Tutorial06ImplicitAndLatticesExample.LoftContoursAndBranchingStack();

            AxisAlignedBox3d bowlBounds = MeshPngRenderer.ComputeBounds(shell.TwoLevelMesh);
            if (shell.ClassicMcTriangles > 0)
                bowlBounds.Contain(MeshPngRenderer.ComputeBounds(shell.ClassicMcMesh));

            string outPng = Path.Combine(outDir, "t06-implicit-thin-shells-and-tpms.png");
            var panels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "1.0.324: Single-Field MarchingCubes",
                    Subtitle = $"{shell.ClassicMcTriangles} tris; w=0.025 < h=0.10",
                    YawDeg = 35.0,
                    PitchDeg = 28.0,
                    SharedBounds = bowlBounds,
                    Layers = {
                        new MeshLayer(shell.ClassicMcMesh, RgbColor.Coral) {
                            ShowEdges = true,
                            HighlightCreases = false,
                            TwoSided = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Today: TwoLevelMarchingTetrahedra",
                    Subtitle = $"{shell.TwoLevelTriangles} tris; closed clean bowl",
                    YawDeg = 35.0,
                    PitchDeg = 28.0,
                    SharedBounds = bowlBounds,
                    Layers = {
                        new MeshLayer(shell.TwoLevelMesh, RgbColor.SlateBlue) {
                            ShowEdges = false,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Graded Gyroid Lattice (SkeletalLow)",
                    Subtitle = $"{tpms.GradedTriangles} tris; Vf={tpms.GradedRealizedVf:F3}",
                    YawDeg = 38.0,
                    PitchDeg = 26.0,
                    Layers = {
                        new MeshLayer(tpms.GradedNetworkMesh, RgbColor.Teal) {
                            ShowEdges = false,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "ContourLoftStack (LoweredSaddle)",
                    Subtitle = $"{loft.StackTriangles} tris; 1-to-2 branch",
                    YawDeg = 38.0,
                    PitchDeg = 24.0,
                    Layers = {
                        new MeshLayer(loft.BranchingStackMesh, RgbColor.Amber) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                }
            };
            MeshPngRenderer.RenderComposite(
                480, 440, columns: 2, panels,
                "Tutorial 6: Sub-Cell Shells, Graded TPMS & Branching Lofts", outPng);
        }
    }
}
