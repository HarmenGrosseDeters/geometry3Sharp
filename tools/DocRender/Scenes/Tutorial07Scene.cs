// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;

namespace DocRender.Scenes
{
    public sealed class Tutorial07Scene : IDocRenderScene
    {
        public string Name => "tutorials-07";

        public void Render(string repoRoot)
        {
            string outDir = Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets");
            Directory.CreateDirectory(outDir);

            Tutorial07DMesh3ProvenanceAndGeodesicsExample.ProvenanceResult prov =
                Tutorial07DMesh3ProvenanceAndGeodesicsExample.InspectInternalsAndProvenance();
            Tutorial07DMesh3ProvenanceAndGeodesicsExample.IntrinsicResult intr =
                Tutorial07DMesh3ProvenanceAndGeodesicsExample.CompareExtrinsicVsIntrinsicDelaunay();
            Tutorial07DMesh3ProvenanceAndGeodesicsExample.GeodesicsResult geo =
                Tutorial07DMesh3ProvenanceAndGeodesicsExample.CompareGeodesicsAndBezier();

            string outPng = Path.Combine(outDir, "t07-provenance-intrinsic-and-geodesics.png");
            var panels = new List<RenderPanel> {
                new RenderPanel {
                    Title = "TrackFaceProvenance (Base vs Cutter)",
                    Subtitle = $"Base={prov.FromBaseCount} | ToolRev={prov.FromToolReversedCount}",
                    YawDeg = 38.0,
                    PitchDeg = 28.0,
                    Layers = {
                        new MeshLayer(prov.BooleanMesh, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = true,
                            TriangleColor = tid => {
                                if (prov.Provenance == null || tid >= prov.Provenance.Length)
                                    return RgbColor.Steel;
                                return prov.Provenance[tid].MeshIndex == 0
                                    ? RgbColor.SlateBlue
                                    : RgbColor.Coral;
                            }
                        }
                    }
                },
                new RenderPanel {
                    Title = "Intrinsic Integer Overlay",
                    Subtitle = $"{intr.IntrinsicFlips} flips | {intr.SubdivisionTriangles} overlay tris",
                    YawDeg = 8.0,
                    PitchDeg = 70.0,
                    Layers = {
                        new MeshLayer(intr.CommonSubdivisionMesh, RgbColor.Teal) {
                            ShowEdges = true,
                            HighlightCreases = false,
                            TwoSided = true
                        }
                    }
                },
                new RenderPanel {
                    Title = "Cube Geodesic: Dijkstra vs Exact",
                    Subtitle = $"Dijk={geo.DijkstraLength:F4} | Exact={geo.ExactPolyhedralPathLength:F4}",
                    YawDeg = 42.0,
                    PitchDeg = 28.0,
                    Layers = {
                        new MeshLayer(geo.CubeMesh, RgbColor.Steel) {
                            ShowEdges = true,
                            HighlightCreases = true
                        },
                        new PolylineLayer(new[] { geo.DijkstraPath }, RgbColor.Amber, thickness: 3),
                        new PolylineLayer(new[] { geo.ExactPath }, RgbColor.Coral, thickness: 3)
                    }
                },
                new RenderPanel {
                    Title = "MeshGeodesicBezier (Cubic Patch)",
                    Subtitle = $"Len={geo.BezierLength:F4} | MaxDev={geo.BezierMaxSurfaceDeviation:E2}",
                    YawDeg = 36.0,
                    PitchDeg = 32.0,
                    Layers = {
                        new MeshLayer(geo.DomeMesh, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightCreases = false,
                            TwoSided = true
                        },
                        new PolylineLayer(new[] { geo.BezierPath }, RgbColor.Green, thickness: 3),
                        new PointLayer(geo.BezierControlPoints, RgbColor.Coral, radius: 4)
                    }
                }
            };
            MeshPngRenderer.RenderComposite(
                480, 440, columns: 2, panels,
                "Tutorial 7: Face Provenance, Intrinsic Overlay & Exact Geodesics", outPng);
        }
    }
}
