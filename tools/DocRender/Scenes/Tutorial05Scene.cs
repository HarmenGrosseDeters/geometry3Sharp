// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;

namespace DocRender.Scenes
{
    public sealed class Tutorial05Scene : IDocRenderScene
    {
        public string Name => "tutorials-05";

        public void Render(string repoRoot)
        {
            string outDir = Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets");
            Directory.CreateDirectory(outDir);

            Tutorial05VoxelsWindingAndSolidifyExample.VoxelVsSolidifyResult cmp =
                Tutorial05VoxelsWindingAndSolidifyExample.CompareVoxelizationVsSolidify(0.1);
            Tutorial05VoxelsWindingAndSolidifyExample.NestedShellResult nested =
                Tutorial05VoxelsWindingAndSolidifyExample.CompareNestedShellRules(0.0625);

            AxisAlignedBox3d cmpBounds = MeshPngRenderer.ComputeBounds(
                cmp.BrokenInput, cmp.ClassicVoxelMesh, cmp.SolidifyMesh);

            DMesh3 octantBox = new TrivialBox3Generator {
                Box = new Box3d(new AxisAlignedBox3d(new Vector3d(1.0, -0.5, 1.0), new Vector3d(2.5, 1.0, 2.5))),
                NoSharedVertices = false
            }.Generate().MakeDMesh();
            var cutawayBool = new ExactMeshBoolean(new DMesh3(nested.ProperOutput), octantBox, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = true
            };
            DMesh3 nestedCutaway = cutawayBool.Compute() && cutawayBool.RoundingClean && cutawayBool.Result != null
                ? cutawayBool.Result
                : nested.ProperOutput;
            AxisAlignedBox3d nestedBounds = MeshPngRenderer.ComputeBounds(nested.ProperOutput);

            string outPng = Path.Combine(outDir, "t05-voxels-vs-solidify.png");
            var panels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "Input: Cracked + Overlapping",
                    Subtitle = $"{cmp.InputTriangles} tris; {cmp.InputBoundaryEdges} boundary edges",
                    YawDeg = 36.0,
                    PitchDeg = 26.0,
                    SharedBounds = cmpBounds,
                    Layers = {
                        new MeshLayer(cmp.BrokenInput, RgbColor.Steel) {
                            ShowEdges = true,
                            HighlightBoundaryEdges = true,
                            HighlightCreases = true,
                            TwoSided = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "1.0.324: Bitmap3 + VoxelSurface",
                    Subtitle = $"{cmp.VoxelTriangles} tris; open quad soup",
                    YawDeg = 36.0,
                    PitchDeg = 26.0,
                    SharedBounds = cmpBounds,
                    Layers = {
                        new MeshLayer(cmp.ClassicVoxelMesh, RgbColor.Amber) {
                            ShowEdges = false,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Today: MeshWindingNumberSolidify",
                    Subtitle = $"{cmp.SolidifyTriangles} tris; exact closed DC",
                    YawDeg = 36.0,
                    PitchDeg = 26.0,
                    SharedBounds = cmpBounds,
                    Layers = {
                        new MeshLayer(cmp.SolidifyMesh, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Nested Cavity Cutaway (Nonzero)",
                    Subtitle = $"V={nested.ProperVolume:F3}; Flipped={nested.ProperFlippedByNesting}",
                    YawDeg = 36.0,
                    PitchDeg = 34.0,
                    SharedBounds = nestedBounds,
                    Layers = {
                        new MeshLayer(nestedCutaway, RgbColor.Teal) {
                            ShowEdges = true,
                            HighlightCreases = true
                        }
                    }
                }
            };
            MeshPngRenderer.RenderComposite(
                480, 440, columns: 2, panels,
                "Tutorial 5: Bitmap3 Voxels vs MeshWindingNumberSolidify", outPng);
        }
    }
}
