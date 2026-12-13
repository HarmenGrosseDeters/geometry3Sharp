using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Security.Cryptography;
using g3;

namespace MeshTrimLoopBenchmark
{
    /// <summary>
    /// Interleaved before/after benchmark for R58 (MeshTrimLoop.Trim):
    /// compares upstream 1.0.324 (no probe), unconditional copy-probe, and current
    /// MeshTrimLoop (read-only single-loop fast path with copy-probe fallback) on a ~100k-triangle
    /// procedural sphere, reporting median, range, and SHA-256 mesh hashes.
    /// </summary>
    static class Program
    {
        static string MeshSha256(DMesh3 m)
        {
            using var sha = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
            byte[] buf8 = new byte[8];
            byte[] buf4 = new byte[4];
            void FeedInt(int v)
            {
                BitConverter.TryWriteBytes(buf4, v);
                sha.AppendData(buf4);
            }
            void FeedDouble(double v)
            {
                BitConverter.TryWriteBytes(buf8, BitConverter.DoubleToInt64Bits(v));
                sha.AppendData(buf8);
            }
            FeedInt(m.VertexCount);
            FeedInt(m.MaxVertexID);
            FeedInt(m.TriangleCount);
            FeedInt(m.MaxTriangleID);
            foreach (int vid in m.VertexIndices()) {
                FeedInt(vid);
                Vector3d p = m.GetVertex(vid);
                FeedDouble(p.x);
                FeedDouble(p.y);
                FeedDouble(p.z);
            }
            foreach (int tid in m.TriangleIndices()) {
                FeedInt(tid);
                Index3i t = m.GetTriangle(tid);
                FeedInt(t.a);
                FeedInt(t.b);
                FeedInt(t.c);
            }
            return Convert.ToHexString(sha.GetHashAndReset());
        }

        // Exact upstream 1.0.324 Trim() body (no probe) and unconditional copy-probe variant for interleaved comparison.
        static bool RunReferenceTrim(DMesh3 mesh, DCurve3 trimLine, Vector3d seedPt, DMeshAABBTree3 spatial, bool copyProbe)
        {
            trimLine = new DCurve3(trimLine);
            if (spatial == null) {
                spatial = new DMeshAABBTree3(new DMesh3(mesh, false, MeshComponents.None));
                spatial.Build();
            }
            int seedTri = spatial.FindNearestTriangle(seedPt);
            var loop = new MeshFacesFromLoop(mesh, trimLine, spatial, seedTri);
            MeshFaceSelection selection = loop.ToSelection();
            selection.LocalOptimize(true, true);

            if (copyProbe) {
                DMesh3 probe = new DMesh3(mesh, false, MeshComponents.None);
                var probeEditor = new MeshEditor(probe);
                probeEditor.RemoveTriangles(selection, true);
                var probeComponents = new MeshConnectedComponents(probe);
                probeComponents.FindConnectedT();
                if (probeComponents.Count > 1) {
                    int keep = probeComponents.LargestByCount;
                    for (int i = 0; i < probeComponents.Count; ++i)
                        if (i != keep)
                            probeEditor.RemoveTriangles(probeComponents[i].Indices, true);
                }
                probeEditor.RemoveAllBowtieVertices(true);
                var probeLoops = new MeshBoundaryLoops(probe);
                if (!probeLoops.Compute() || probeLoops.Count != 1)
                    return false;
            }

            var editor = new MeshEditor(mesh);
            editor.RemoveTriangles(selection, true);
            var components = new MeshConnectedComponents(mesh);
            components.FindConnectedT();
            if (components.Count > 1) {
                int keep = components.LargestByCount;
                for (int i = 0; i < components.Count; ++i)
                    if (i != keep)
                        editor.RemoveTriangles(components[i].Indices, true);
            }
            editor.RemoveAllBowtieVertices(true);

            var loops = new MeshBoundaryLoops(mesh);
            if (!loops.Compute() || loops.Count != 1)
                return false;

            int[] loopVerts = loops[0].Vertices;
            var borderTris = new MeshFaceSelection(mesh);
            borderTris.SelectVertexOneRings(loopVerts);
            borderTris.ExpandToOneRingNeighbours(2);

            var remesh = new RegionRemesher(mesh, borderTris.ToArray()) { MinTriangleQuality = 0, PreventSelfIntersections = false };
            remesh.Region.MapVerticesToSubmesh(loopVerts);
            MeshQueries.EdgeLengthStatsFromEdges(mesh, loops[0].Edges, out _, out _, out double avge);

            var meshTarget = new MeshProjectionTarget(spatial.Mesh, spatial);
            remesh.SetProjectionTarget(meshTarget);
            remesh.SetTargetEdgeLength(avge);
            remesh.SmoothSpeedT = 1.0;

            var curveTarget = new DCurveProjectionTarget(trimLine);
            var multiTarget = new SequentialProjectionTarget(curveTarget, meshTarget);
            MeshConstraintUtil.ConstrainVtxLoopTo(remesh, loopVerts, multiTarget, 3);
            for (int i = 0; i < 20; ++i)
                remesh.BasicRemeshPass();
            remesh.BackPropropagate();
            return true;
        }

        static (double median, double min, double max) Stats(List<double> xs)
        {
            var sorted = new List<double>(xs);
            sorted.Sort();
            int n = sorted.Count;
            double med = (n % 2 == 1) ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
            return (med, sorted[0], sorted[n - 1]);
        }

        static void RunCase(string label, int edgeVertices, int runs, bool prebuiltSpatial)
        {
            DMesh3 template = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = edgeVertices }.Generate().MakeDMesh();
            double y0 = 0.7, ring = Math.Sqrt(1.0 - y0 * y0);
            var pts = new List<Vector3d>();
            for (int k = 0; k < 64; ++k) {
                double a = k * MathUtil.TwoPI / 64;
                pts.Add(new Vector3d(ring * Math.Cos(a), y0, ring * Math.Sin(a)));
            }
            var curve = new DCurve3(pts, true);
            var seed = new Vector3d(0, 1.0, 0);

            DMeshAABBTree3 spatial = null;
            if (prebuiltSpatial) {
                spatial = new DMeshAABBTree3(new DMesh3(template, false, MeshComponents.None));
                spatial.Build();
            }

            // Warmup all three variants
            for (int w = 0; w < 2; ++w) {
                RunReferenceTrim(new DMesh3(template), curve, seed, spatial, copyProbe: false);
                RunReferenceTrim(new DMesh3(template), curve, seed, spatial, copyProbe: true);
                new MeshTrimLoop(new DMesh3(template), curve, seed, spatial).Trim();
            }

            var tMaster = new List<double>(runs);
            var tCopy = new List<double>(runs);
            var tFast = new List<double>(runs);
            string hashMaster = null, hashCopy = null, hashFast = null;

            for (int r = 0; r < runs; ++r) {
                // Rotate execution order across runs to cancel thermal/GC drift
                int order = r % 3;
                for (int step = 0; step < 3; ++step) {
                    int which = (order + step) % 3;
                    var m = new DMesh3(template);
                    var sw = Stopwatch.StartNew();
                    bool ok;
                    if (which == 0)
                        ok = RunReferenceTrim(m, curve, seed, spatial, copyProbe: false);
                    else if (which == 1)
                        ok = RunReferenceTrim(m, curve, seed, spatial, copyProbe: true);
                    else
                        ok = new MeshTrimLoop(m, curve, seed, spatial).Trim();
                    sw.Stop();
                    if (!ok)
                        throw new InvalidOperationException($"Trim failed for variant {which} on {label}");

                    string h = MeshSha256(m);
                    if (which == 0) {
                        tMaster.Add(sw.Elapsed.TotalMilliseconds);
                        if (hashMaster == null) hashMaster = h;
                        else if (hashMaster != h) throw new InvalidOperationException("Non-deterministic master hash");
                    } else if (which == 1) {
                        tCopy.Add(sw.Elapsed.TotalMilliseconds);
                        if (hashCopy == null) hashCopy = h;
                        else if (hashCopy != h) throw new InvalidOperationException("Non-deterministic copy-probe hash");
                    } else {
                        tFast.Add(sw.Elapsed.TotalMilliseconds);
                        if (hashFast == null) hashFast = h;
                        else if (hashFast != h) throw new InvalidOperationException("Non-deterministic fast-path hash");
                    }
                }
            }

            if (hashMaster != hashCopy || hashMaster != hashFast)
                throw new InvalidOperationException($"Hash mismatch! master={hashMaster} copy={hashCopy} fast={hashFast}");

            var sm = Stats(tMaster);
            var sc = Stats(tCopy);
            var sf = Stats(tFast);
            double copyVsMaster = (sc.median / sm.median - 1.0) * 100.0;
            double fastVsMaster = (sf.median / sm.median - 1.0) * 100.0;
            double fastVsCopy = (sf.median / sc.median - 1.0) * 100.0;

            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "{0} (V={1}, T={2}, runs={3}, sha256={4}):",
                label, template.VertexCount, template.TriangleCount, runs, hashMaster.Substring(0, 16)));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "  master (no probe) : median {0:F2} ms  (range {1:F2}..{2:F2} ms)", sm.median, sm.min, sm.max));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "  copy-probe        : median {0:F2} ms  (range {1:F2}..{2:F2} ms)  [{3:+0.0;-0.0}% vs master]", sc.median, sc.min, sc.max, copyVsMaster));
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "  fast-path (HEAD)  : median {0:F2} ms  (range {1:F2}..{2:F2} ms)  [{3:+0.0;-0.0}% vs master, {4:+0.0;-0.0}% vs copy-probe]", sf.median, sf.min, sf.max, fastVsMaster, fastVsCopy));
        }

        static void Main(string[] args)
        {
            int runs = (args.Length > 0 && int.TryParse(args[0], out int n) && n > 0) ? n : 11;
            RunCase("sphere-100k prebuilt-spatial", 92, runs, prebuiltSpatial: true);
            RunCase("sphere-100k default-spatial", 92, runs, prebuiltSpatial: false);
            RunCase("sphere-1.5k prebuilt-spatial", 12, runs, prebuiltSpatial: true);
        }
    }
}
