using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;

namespace MeshOrderTrial
{
    static class Program
    {
        static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        static readonly string[] DefaultIds = { "1207666", "1432740", "95663", "1458678", "678267", "368147", "56630", "789794", "308214", "147463" };

        static ulong ExpandBits21(uint v)
        {
            ulong x = v & 0x1FFFFFUL;
            x = (x | (x << 32)) & 0x001F00000000FFFFUL;
            x = (x | (x << 16)) & 0x001F0000FF0000FFUL;
            x = (x | (x << 8))  & 0x100F00F00F00F00FUL;
            x = (x | (x << 4))  & 0x10C30C30C30C30C3UL;
            x = (x | (x << 2))  & 0x1249249249249249UL;
            return x;
        }

        static ulong Morton3D(Vector3d p, Vector3d min, Vector3d invSize)
        {
            uint qx = (uint)Math.Clamp((long)((p.x - min.x) * invSize.x * 2097151.0), 0, 2097151);
            uint qy = (uint)Math.Clamp((long)((p.y - min.y) * invSize.y * 2097151.0), 0, 2097151);
            uint qz = (uint)Math.Clamp((long)((p.z - min.z) * invSize.z * 2097151.0), 0, 2097151);
            return ExpandBits21(qx) | (ExpandBits21(qy) << 1) | (ExpandBits21(qz) << 2);
        }

        static DMesh3 PermuteMesh(DMesh3 src, int[] vOrderOldIds, int[] tOrderOldIds)
        {
            var m = new DMesh3();
            var oldToNew = new int[src.MaxVertexID];
            Array.Fill(oldToNew, -1);
            for (int i = 0; i < vOrderOldIds.Length; ++i) {
                int oldV = vOrderOldIds[i];
                oldToNew[oldV] = m.AppendVertex(src.GetVertex(oldV));
            }
            for (int i = 0; i < tOrderOldIds.Length; ++i) {
                Index3i t = src.GetTriangle(tOrderOldIds[i]);
                m.AppendTriangle(oldToNew[t.a], oldToNew[t.b], oldToNew[t.c]);
            }
            return m;
        }

        static DMesh3 BuildSorted(DMesh3 src)
        {
            AxisAlignedBox3d bb = src.CachedBounds;
            Vector3d inv = new Vector3d(
                bb.Width > 0 ? 1.0 / bb.Width : 0.0,
                bb.Height > 0 ? 1.0 / bb.Height : 0.0,
                bb.Depth > 0 ? 1.0 / bb.Depth : 0.0);

            int[] vids = src.VertexIndices().ToArray();
            var vKeys = new ulong[vids.Length];
            for (int i = 0; i < vids.Length; ++i)
                vKeys[i] = Morton3D(src.GetVertex(vids[i]), bb.Min, inv);
            Array.Sort(vKeys, vids);

            int[] tids = src.TriangleIndices().ToArray();
            var tKeys = new ulong[tids.Length];
            for (int i = 0; i < tids.Length; ++i)
                tKeys[i] = Morton3D(src.GetTriCentroid(tids[i]), bb.Min, inv);
            Array.Sort(tKeys, tids);

            return PermuteMesh(src, vids, tids);
        }

        static DMesh3 BuildShuffled(DMesh3 src, int seed)
        {
            var rng = new Random(seed);
            int[] vids = src.VertexIndices().ToArray();
            for (int i = vids.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (vids[i], vids[j]) = (vids[j], vids[i]);
            }
            int[] tids = src.TriangleIndices().ToArray();
            for (int i = tids.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (tids[i], tids[j]) = (tids[j], tids[i]);
            }
            return PermuteMesh(src, vids, tids);
        }

        static double MeanEdgeLength(DMesh3 mesh)
        {
            double sum = 0; int cnt = 0;
            foreach (int eid in mesh.EdgeIndices()) {
                Index2i ev = mesh.GetEdgeV(eid);
                sum += mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                cnt++;
            }
            return cnt > 0 ? sum / cnt : 1.0;
        }

        static double RunRemesh(DMesh3 baseMesh, double meanEdge)
        {
            var sw = Stopwatch.StartNew();
            var work = new DMesh3(baseMesh);
            var projCopy = new DMesh3(baseMesh);
            var r = new Remesher(work);
            r.SetTargetEdgeLength(meanEdge);
            r.SetProjectionTarget(MeshProjectionTarget.Auto(projCopy));
            for (int p = 0; p < 5; ++p)
                r.BasicRemeshPass();
            sw.Stop();
            GC.KeepAlive(work);
            return sw.Elapsed.TotalMilliseconds;
        }

        static double RunReduce(DMesh3 baseMesh)
        {
            var sw = Stopwatch.StartNew();
            var work = new DMesh3(baseMesh);
            int target = Math.Max(100, work.TriangleCount / 2);
            var red = new Reducer(work);
            red.ReduceToTriangleCount(target);
            sw.Stop();
            GC.KeepAlive(work);
            return sw.Elapsed.TotalMilliseconds;
        }

        static double Median(List<double> v)
        {
            var s = v.OrderBy(x => x).ToList();
            return (s.Count % 2 == 1) ? s[s.Count / 2] : 0.5 * (s[s.Count / 2 - 1] + s[s.Count / 2]);
        }

        static double Pct(double after, double before) => (after - before) / before * 100.0;

        static int Main(string[] args)
        {
            if (args.Length < 1) {
                Console.Error.WriteLine("Usage: MeshOrderTrial <modelDir> [remesh|reduce|both] [rounds] [id1,id2,...]");
                return 2;
            }
            CultureInfo.CurrentCulture = Inv;
            string modelDir = args[0];
            string mode = args.Length > 1 ? args[1] : "both";
            int defaultRounds = args.Length > 2 ? int.Parse(args[2], Inv) : 3;
            string[] ids = args.Length > 3 ? args[3].Split(',', StringSplitOptions.RemoveEmptyEntries) : DefaultIds;
            string[] feats = mode == "both" ? new[] { "reduce", "remesh" } : new[] { mode };

            foreach (string feat in feats) {
                Console.WriteLine($"\n=== MESH ORDER TRIAL: {feat} (rounds={defaultRounds}) ===");
                Console.WriteLine("Model | T | Loaded_ms | Sorted_ms | Sorted% | Shuffled_ms | Shuffled% | Ctrl_ms | Ctrl%");
                var sortPcts = new List<double>();
                var shufPcts = new List<double>();
                var ctrlPcts = new List<double>();
                foreach (string id in ids) {
                    string path = Path.Combine(modelDir, $"thingi_{id}.stl");
                    DMesh3 loaded = new DMesh3(StandardMeshReader.ReadMesh(path), bCompact: true);
                    DMesh3 sorted = BuildSorted(loaded);
                    DMesh3 shuffled = BuildShuffled(loaded, 20261228);
                    double meanEdge = feat == "remesh" ? MeanEdgeLength(loaded) : 0.0;
                    DMesh3[] variants = { loaded, sorted, shuffled, loaded };
                    int rounds = (id == "308214" || id == "147463") && feat == "remesh" ? 1 : defaultRounds;
                    foreach (var v in variants) {
                        if (feat == "remesh") RunRemesh(v, meanEdge);
                        else RunReduce(v);
                    }
                    var ts = new[] { new List<double>(), new List<double>(), new List<double>(), new List<double>() };
                    for (int r = 0; r < rounds; ++r) {
                        for (int k = 0; k < 4; ++k) {
                            int idx = (r + k) % 4;
                            double ms = feat == "remesh" ? RunRemesh(variants[idx], meanEdge) : RunReduce(variants[idx]);
                            ts[idx].Add(ms);
                        }
                    }
                    double lm = Median(ts[0]), sm = Median(ts[1]), xm = Median(ts[2]), cm = Median(ts[3]);
                    double sp = Pct(sm, lm), xp = Pct(xm, lm), cp = Pct(cm, lm);
                    sortPcts.Add(sp); shufPcts.Add(xp); ctrlPcts.Add(cp);
                    Console.WriteLine(string.Format(Inv,
                        "{0} | {1} | {2:F1} | {3:F1} | {4:+0.0;-0.0;0.0}% | {5:F1} | {6:+0.0;-0.0;0.0}% | {7:F1} | {8:+0.0;-0.0;0.0}%",
                        id, loaded.TriangleCount, lm, sm, sp, xm, xp, cm, cp));
                }
                Console.WriteLine(string.Format(Inv,
                    "ORDER_SUMMARY {0}: Median Sorted={1:+0.0;-0.0;0.0}% (min={2:+0.0;-0.0;0.0}%, max={3:+0.0;-0.0;0.0}%) | Median Shuffled={4:+0.0;-0.0;0.0}% (min={5:+0.0;-0.0;0.0}%, max={6:+0.0;-0.0;0.0}%) | Median Ctrl={7:+0.0;-0.0;0.0}%",
                    feat, Median(sortPcts), sortPcts.Min(), sortPcts.Max(),
                    Median(shufPcts), shufPcts.Min(), shufPcts.Max(), Median(ctrlPcts)));
            }
            return 0;
        }
    }
}
