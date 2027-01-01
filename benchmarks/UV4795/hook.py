# hook.py repo-root : THROWAWAY (#4795 measurement): the same timers and dumps into master's and PR 4817's packer and atlas
import sys, os
root = sys.argv[1]
def sub(f, old, new, count=1):
    p = os.path.join(root, f); s = open(p).read(); n = s.count(old); assert n == count, (f, old, n); open(p, 'w').write(s.replace(old, new))
P = 'parameterization/UVPacker.cs'; G = 'parameterization/UVAtlasGenerator.cs'
sub(P, """        double packBest(List<Chart> charts, double pad, int grid)
        {""", """        public static long KSkyTicks, KSteps; static int kDumps;
        double packBest(List<Chart> charts, double pad, int grid)
        {
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            double r = packBestInner(charts, pad, grid);
            System.Threading.Interlocked.Add(ref KSkyTicks, System.Diagnostics.Stopwatch.GetTimestamp() - t0);
            System.Threading.Interlocked.Increment(ref KSteps);
            if (charts.Count > 1000 && Environment.GetEnvironmentVariable("UVK_TRACE") == "1")
                Console.WriteLine("STEP {0} pad={1:R} side={2:R} pad_over_side={3:F7} ms={4:F0}", KSteps, pad, r, pad / r, (System.Diagnostics.Stopwatch.GetTimestamp() - t0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency);
            return r;
        }
        double packBestInner(List<Chart> charts, double pad, int grid)
        {""")
sub(P, """            List<Chart> charts = findCharts(uv);
""", """            var kw = System.Diagnostics.Stopwatch.StartNew(); long ks0 = KSkyTicks, kn0 = KSteps;
            List<Chart> charts = findCharts(uv);
            string dump = Environment.GetEnvironmentVariable("UVK_DUMP");
            if (dump != null && charts.Count > 1000) {
                using (var w = new System.IO.BinaryWriter(System.IO.File.Create(dump + "." + System.Threading.Interlocked.Increment(ref kDumps)))) {
                    w.Write(Padding); w.Write(ScaleChartsToSurfaceArea); w.Write(Mesh.MaxVertexID); w.Write(Mesh.TriangleCount);
                    for (int v = 0; v < Mesh.MaxVertexID; ++v) {
                        Vector3d p = Mesh.IsVertex(v) ? Mesh.GetVertex(v) : Vector3d.Zero;
                        w.Write(Mesh.IsVertex(v)); w.Write(p.x); w.Write(p.y); w.Write(p.z); w.Write(uv[v].x); w.Write(uv[v].y);
                    }
                    foreach (int t in Mesh.TriangleIndices()) { Index3i f = Mesh.GetTriangle(t); w.Write(f.a); w.Write(f.b); w.Write(f.c); }
                }
            }
""")
sub(P, """            Result.Distortion = ParameterizationDistortion.Compute(Mesh, outUV);
            return Result;""", """            Result.Distortion = ParameterizationDistortion.Compute(Mesh, outUV);
            if (charts.Count > 1000)
                Console.WriteLine("PACK charts={0} paddingSteps={1} total_ms={2:F0} skyline_ms={3:F0}", charts.Count, KSteps - kn0,
                    kw.Elapsed.TotalMilliseconds, (KSkyTicks - ks0) * 1000.0 / System.Diagnostics.Stopwatch.Frequency);
            return Result;""")
s = open(os.path.join(root, G)).read()
i = s.index('void assemble('); j = s.index('packAndEvaluate(charts, allowOutline,', i); k = s.index('\n', j)
before = '''if (Environment.GetEnvironmentVariable("UVK_REJECT") == "1") {
                var kn = new List<Chart>(charts.Count); int kr = 0;
                foreach (Chart ch in charts) {
                    var d = ch.Info.Distortion;
                    if (ch.Info.Method == "bff" && ch.Disc.TriangleCount > 1 && (d == null || !(d.MeanConformal <= 1e6))) {
                        ++kr; appendUnfoldedOrSplit(kn, ch, new HashSet<int>(ch.ToWorkT), false);
                    } else kn.Add(ch);
                }
                Console.WriteLine("REJECTED " + kr + " of " + charts.Count + " charts before packing, now " + kn.Count);
                charts = kn;
            }
            var kw = System.Diagnostics.Stopwatch.StartNew();
            '''
after = '''
            Console.WriteLine("FIRSTPACK ms={0:F0} charts={1} overlaps={2} inverted={3} collapsed={4}", kw.Elapsed.TotalMilliseconds, ChartCount, Overlap.OverlappingPairs, Overlap.InvertedTriangles, CollapsedTriangleCount);
            if (Overlap.OverlappingPairs > 0 || Overlap.InvertedTriangles > 0 || CollapsedTriangleCount > 0) {
                Dictionary<int, HashSet<int>> kbad; bool kcross;
                collectDefectiveCharts(false, out kbad, out kcross);
                var h = new SortedDictionary<string, int>();
                foreach (int ci in kbad.Keys) {
                    var d = charts[ci].Info.Distortion;
                    string key = charts[ci].Info.Method + (d == null || !MathUtil.IsFinite(d.MeanConformal) ? " non-finite" : d.MeanConformal > 1e6 ? " conformal>1e6" : " finite");
                    h[key] = h.TryGetValue(key, out int c) ? c + 1 : 1;
                }
                foreach (var kv in h) Console.WriteLine("SECONDPASS caused by " + kv.Value + " charts " + kv.Key);
            }'''
s = s[:j] + before + s[j:k] + after + s[k:]
open(os.path.join(root, G), 'w').write(s)
