// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using g3;
using g3.Examples;
using gs;

namespace DocRender.Scenes
{
    public sealed class Tutorials0102Scene : IDocRenderScene
    {
        public string Name => "tutorials-01-02";

        public void Render(string repoRoot)
        {
            string assetsDir = Path.Combine(repoRoot, "docs", "guides", "tutorials", "assets");
            Directory.CreateDirectory(assetsDir);

            RenderTutorial01(Path.Combine(assetsDir, "t01-utm-io-comparison.png"));
            RenderTutorial02(Path.Combine(assetsDir, "t02-deviation-and-self-intersection.png"));
        }

        static void RenderTutorial01(string outPath)
        {
            DMesh3 sphere = Tutorial01MeshCreationAndQueriesExample.CreateUtmSphere(16);
            string tmp = Path.Combine(Path.GetTempPath(), "g3-docrender-t01-" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(tmp);
            try {
                WriteOptions binOpts = WriteOptions.Defaults;
                binOpts.bWriteBinary = true;
                binOpts.bPerVertexNormals = true;

                string stlPath = Path.Combine(tmp, "sphere.bin.stl");
                string threeMfPath = Path.Combine(tmp, "sphere.3mf");
                StandardMeshWriter.WriteMesh(stlPath, sphere, binOpts);
                StandardMeshWriter.WriteMesh(threeMfPath, sphere, WriteOptions.Defaults);

                DMesh3 stlLoaded = LoadFirst(stlPath);
                DMesh3 threeMfLoaded = LoadFirst(threeMfPath);

                // Translate both to origin by the exact reference center for framing stability (without altering shape).
                Vector3d refCenter = sphere.GetBounds().Center;
                MeshTransforms.Translate(stlLoaded, -refCenter);
                MeshTransforms.Translate(threeMfLoaded, -refCenter);

                AxisAlignedBox3d shared = MeshPngRenderer.ComputeBounds(stlLoaded, threeMfLoaded);

                var pStl = new RenderPanel {
                    Title = "Classic: Binary STL at UTM",
                    Subtitle = "float32 collapse: error 0.199 m, IsClosed=false (red seams)",
                    SharedBounds = shared,
                    YawDeg = 35,
                    PitchDeg = 25,
                    Layers = {
                        new MeshLayer(stlLoaded, RgbColor.Amber) {
                            ShowEdges = true,
                            HighlightBoundaryEdges = true,
                            HighlightCreases = true,
                            TwoSided = true
                        }
                    }
                };

                var p3mf = new RenderPanel {
                    Title = "Fork: 3MF / Double PLY at UTM",
                    Subtitle = "0 m error, closed watertight solid (IsClosed=true)",
                    SharedBounds = shared,
                    YawDeg = 35,
                    PitchDeg = 25,
                    Layers = {
                        new MeshLayer(threeMfLoaded, RgbColor.SlateBlue) {
                            ShowEdges = true,
                            HighlightBoundaryEdges = true,
                            HighlightCreases = false
                        }
                    }
                };

                MeshPngRenderer.RenderComposite(
                    440, 380, 2,
                    new[] { pStl, p3mf },
                    "Tutorial 1: UTM (500000, 5000000, 30) Round-Trip Fidelity",
                    outPath);
            } finally {
                if (Directory.Exists(tmp))
                    Directory.Delete(tmp, recursive: true);
            }
        }

        static void RenderTutorial02(string outPath)
        {
            DMesh3 spikeIn = Tutorial02MeshSimplificationExample.CreateSpikedBox();
            DMesh3 oneSided = new DMesh3(spikeIn);
            new Reducer(oneSided) { MaxDeviation = 0.05, MaxDeviationTwoSided = false }.ReduceToTriangleCount(12);
            DMesh3 twoSided = new DMesh3(spikeIn);
            new Reducer(twoSided) { MaxDeviation = 0.05, MaxDeviationTwoSided = true }.ReduceToTriangleCount(12);
            AxisAlignedBox3d spikeBounds = MeshPngRenderer.ComputeBounds(spikeIn, oneSided, twoSided);

            DMesh3 uIn = Tutorial02MeshSimplificationExample.CreateThinGapUChannel();
            DMesh3 unsafeU = new DMesh3(uIn);
            new Reducer(unsafeU) { PreventSelfIntersections = false, PreventFoldOver = false }.ReduceToTriangleCount(36);
            DMesh3 safeU = new DMesh3(uIn);
            new Reducer(safeU) { PreventSelfIntersections = true }.ReduceToTriangleCount(36);
            AxisAlignedBox3d uBounds = MeshPngRenderer.ComputeBounds(uIn, unsafeU, safeU);

            HashSet<int> badTris = FindSelfIntersectingTriangles(unsafeU);

            var p1 = new RenderPanel {
                Title = "One-sided MaxDeviation = 0.05",
                Subtitle = "14 tris, MaxZ < 1.01 (spike clipped away)",
                SharedBounds = spikeBounds,
                YawDeg = 40,
                PitchDeg = 28,
                Layers = { new MeshLayer(oneSided, RgbColor.Amber) { ShowEdges = true } }
            };

            var p2 = new RenderPanel {
                Title = "Two-sided MaxDeviation = 0.05",
                Subtitle = "20 tris, MaxZ = 1.50 (spike preserved inside envelope)",
                SharedBounds = spikeBounds,
                YawDeg = 40,
                PitchDeg = 28,
                Layers = { new MeshLayer(twoSided, RgbColor.SlateBlue) { ShowEdges = true } }
            };

            var p3 = new RenderPanel {
                Title = "PreventSelfIntersections = false",
                Subtitle = "36 tris, intersecting lip triangles highlighted in red",
                SharedBounds = uBounds,
                YawDeg = 122,
                PitchDeg = 24,
                Layers = {
                    new MeshLayer(unsafeU, RgbColor.Steel) {
                        ShowEdges = true,
                        TriangleColor = tid => badTris.Contains(tid) ? RgbColor.Coral : (RgbColor?)null
                    }
                }
            };

            var p4 = new RenderPanel {
                Title = "PreventSelfIntersections = true",
                Subtitle = "36 tris, NotCleanReason = \"\" (clean)",
                SharedBounds = uBounds,
                YawDeg = 122,
                PitchDeg = 24,
                Layers = { new MeshLayer(safeU, RgbColor.Teal) { ShowEdges = true } }
            };

            MeshPngRenderer.RenderComposite(
                440, 360, 2,
                new[] { p1, p2, p3, p4 },
                "Tutorial 2: Certified Two-Sided Deviation & Exact Self-Intersection Guard",
                outPath);
        }

        static DMesh3 LoadFirst(string path)
        {
            var builder = new DMesh3Builder();
            IOReadResult read = StandardMeshReader.ReadFile(path, ReadOptions.Defaults, builder);
            if (read.code != IOCode.Ok || builder.Meshes.Count == 0)
                throw new InvalidOperationException($"Failed to read {path}: {read.message}");
            return builder.Meshes[0];
        }

        static HashSet<int> FindSelfIntersectingTriangles(DMesh3 mesh)
        {
            var hits = new HashSet<int>();
            var tris = new List<int>(mesh.TriangleIndices());
            for (int i = 0; i < tris.Count; ++i) {
                int ti = tris[i];
                Index3i ia = mesh.GetTriangle(ti);
                var ta = new Triangle3d(mesh.GetVertex(ia.a), mesh.GetVertex(ia.b), mesh.GetVertex(ia.c));
                for (int j = i + 1; j < tris.Count; ++j) {
                    int tj = tris[j];
                    Index3i ib = mesh.GetTriangle(tj);
                    var tb = new Triangle3d(mesh.GetVertex(ib.a), mesh.GetVertex(ib.b), mesh.GetVertex(ib.c));
                    if (ExactTriangleIntersection.IntersectsBeyondShared(ia, ref ta, ib, ref tb)) {
                        hits.Add(ti);
                        hits.Add(tj);
                    }
                }
            }
            return hits;
        }
    }
}
