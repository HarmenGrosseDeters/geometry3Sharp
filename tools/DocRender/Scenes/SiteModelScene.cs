// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;
using gs;

namespace DocRender.Scenes
{
    public sealed class SiteModelScene : IDocRenderScene
    {
        public string Name => "showcase-site-model";

        public void Render(string repoRoot)
        {
            string outDir = Path.Combine(repoRoot, "docs", "guides", "showcases", "assets");
            Directory.CreateDirectory(outDir);

            string tempIo = Path.Combine(Path.GetTempPath(), "g3-docrender-sitemodel");
            try {
                SiteModelShowcaseExample.TerrainAndGradingResult grading =
                    SiteModelShowcaseExample.RunTerrainGradingAndVolumeCheck();
                SiteModelShowcaseExample.BuildingsAndPrintModelResult massing =
                    SiteModelShowcaseExample.BuildSiteMassingAndPrintablePlinth(grading, tempIo);
                SiteModelShowcaseExample.SubsurfaceTetResult tets =
                    SiteModelShowcaseExample.TetrahedralizeSubsurfaceGround(grading.DesignSolid);

                var closedToeLoop = new List<Vector3d>(grading.LocalToePolyline);
                closedToeLoop.Add(grading.LocalToePolyline[0]);
                for (int i = 0; i < closedToeLoop.Count; ++i)
                    closedToeLoop[i] = closedToeLoop[i] + new Vector3d(0.0, 0.0, 0.25);

                var catchPolylines = new List<Vector3d[]>();
                foreach (CatchLine cl in grading.CatchLines) {
                    var pts = new Vector3d[cl.Points.Count + (cl.Closed ? 1 : 0)];
                    for (int i = 0; i < cl.Points.Count; ++i)
                        pts[i] = new Vector3d(cl.Points[i].x, cl.Points[i].y, cl.Points[i].z - grading.UtmOrigin.z + 0.25);
                    if (cl.Closed && pts.Length > 0)
                        pts[pts.Length - 1] = pts[0];
                    catchPolylines.Add(pts);
                }

                AxisAlignedBox3d siteBounds = MeshPngRenderer.ComputeBounds(
                    grading.LocalExistingTin,
                    grading.GradedDesignComposite,
                    massing.SiteWithBuildingsSolid);

                string gradingPng = Path.Combine(outDir, "site-model-grading-and-buildings.png");
                var gradingPanels = new List<RenderPanel> {
                    new RenderPanel {
                        Title = "UTM CDT TIN + Pad Toe",
                        Subtitle = $"{grading.TerrainTriangles} tris; {grading.BreaklineSegments} breakline segs",
                        YawDeg = 40.0,
                        PitchDeg = 28.0,
                        Padding = 0.08,
                        SharedBounds = siteBounds,
                        Layers = {
                            new MeshLayer(grading.LocalExistingTin, RgbColor.Sand) {
                                ShowEdges = true,
                                HighlightCreases = false,
                                TwoSided = true
                            },
                            new PolylineLayer(new[] { closedToeLoop.ToArray() }, RgbColor.Coral, thickness: 2)
                        }
                    },
                    new RenderPanel {
                        Title = "Graded Terrain + CatchLines",
                        Subtitle = $"Cut={grading.ExactBooleanCutVolume:F1}m3; Fill={grading.ExactBooleanFillVolume:F1}m3",
                        YawDeg = 40.0,
                        PitchDeg = 28.0,
                        Padding = 0.08,
                        SharedBounds = siteBounds,
                        Layers = {
                            new MeshLayer(grading.GradedDesignComposite, RgbColor.Teal) {
                                ShowEdges = false,
                                HighlightCreases = true,
                                TwoSided = true
                            },
                            new MeshLayer(grading.PadTin, RgbColor.Amber) {
                                ShowEdges = false,
                                HighlightCreases = true,
                                TwoSided = true
                            },
                            new PolylineLayer(new[] { closedToeLoop.ToArray() }, RgbColor.Amber, thickness: 2),
                            new PolylineLayer(catchPolylines, RgbColor.Coral, thickness: 2)
                        }
                    },
                    new RenderPanel {
                        Title = "Design Solid + Extruded Massing",
                        Subtitle = $"Closed solid; {massing.SiteWithBuildingsSolid.TriangleCount} tris",
                        YawDeg = 40.0,
                        PitchDeg = 28.0,
                        Padding = 0.08,
                        SharedBounds = siteBounds,
                        Layers = {
                            new MeshLayer(massing.SiteWithBuildingsSolid, RgbColor.SlateBlue) {
                                ShowEdges = false,
                                HighlightCreases = true
                            }
                        }
                    }
                };
                MeshPngRenderer.RenderComposite(
                    500, 460, columns: 3, gradingPanels,
                    "Site Model Showcase: UTM CDT, Slope Grading, Volumes & Massing", gradingPng);

                // Slice a clean open cutaway section along the front -Y half to expose the gyroid plinth core.
                AxisAlignedBox3d assemblyBounds = massing.PrintableAssemblySolid.CachedBounds;
                Vector3d cutOrigin = assemblyBounds.Center;
                Vector3d cutNormal = -Vector3d.AxisY;

                AxisAlignedBox3d siteScaledBounds = new DMesh3(massing.SiteWithBuildingsSolid).CachedBounds;
                double plinthTopZ = siteScaledBounds.Min.z * 0.005 + 0.005;

                DMesh3 cutSite = new DMesh3(massing.SiteWithBuildingsSolid);
                MeshTransforms.Scale(cutSite, 0.005);
                new MeshPlaneCut(cutSite, new Vector3d(cutOrigin.x, cutOrigin.y, plinthTopZ), -Vector3d.AxisZ).Cut();
                new MeshPlaneCut(cutSite, cutOrigin, cutNormal).Cut();

                DMesh3 cutFrame = new DMesh3(massing.PrintablePlinthFrame);
                new MeshPlaneCut(cutFrame, cutOrigin, cutNormal).Cut();

                DMesh3 cutGyroid = new DMesh3(massing.PrintableGyroidCore);
                new MeshPlaneCut(cutGyroid, cutOrigin, cutNormal).Cut();

                AxisAlignedBox3d tetBounds = grading.DesignSolid.CachedBounds;
                Vector3d tetClipOrigin = tetBounds.Center;

                string plinthPng = Path.Combine(outDir, "site-model-plinth-and-tets.png");
                var plinthPanels = new List<RenderPanel> {
                    new RenderPanel {
                        Title = "1:200 Printable Shell + Gyroid Core",
                        Subtitle = $"{massing.PrintableTriangles} tris; 3MF/GLB verified",
                        YawDeg = 32.0,
                        PitchDeg = 22.0,
                        Padding = 0.08,
                        SharedBounds = null,
                        Layers = {
                            new MeshLayer(cutSite, RgbColor.SlateBlue) {
                                ShowEdges = false,
                                HighlightCreases = true,
                                TwoSided = true
                            },
                            new MeshLayer(cutFrame, RgbColor.Amber) {
                                ShowEdges = false,
                                HighlightCreases = true,
                                TwoSided = true
                            },
                            new MeshLayer(cutGyroid, RgbColor.Green) {
                                ShowEdges = false,
                                HighlightCreases = false,
                                TwoSided = true
                            }
                        }
                    },
                    new RenderPanel {
                        Title = "Subsurface TetMesh (Cutaway)",
                        Subtitle = $"{tets.TetCount} tets; MinDih={tets.MinDihedralDeg:F1}deg",
                        YawDeg = 38.0,
                        PitchDeg = 26.0,
                        Padding = 0.08,
                        SharedBounds = null,
                        Layers = {
                            new TetLayer(tets.TetMesh, RgbColor.SlateBlue, RgbColor.Amber) {
                                ClipOrigin = tetClipOrigin,
                                ClipNormal = -Vector3d.AxisY
                            }
                        }
                    }
                };
                MeshPngRenderer.RenderComposite(
                    560, 480, columns: 2, plinthPanels,
                    "Site Model Showcase: Cellular Printable Plinth & Subsurface TetMesh", plinthPng);
            } finally {
                if (Directory.Exists(tempIo)) {
                    try { Directory.Delete(tempIo, true); } catch { }
                }
            }
        }
    }
}
