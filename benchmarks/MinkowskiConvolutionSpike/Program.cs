using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using g3;
using gs;

namespace MinkowskiConvolutionSpike
{
    static class Program
    {

        readonly struct OrientedTriKey : IEquatable<OrientedTriKey>
        {
            public readonly int A, B, C;
            public OrientedTriKey(int a, int b, int c)
            {
                if (a <= b && a <= c) { A = a; B = b; C = c; }
                else if (b <= a && b <= c) { A = b; B = c; C = a; }
                else { A = c; B = a; C = b; }
            }
            public bool Equals(OrientedTriKey o) => A == o.A && B == o.B && C == o.C;
            public override bool Equals(object o) => o is OrientedTriKey k && Equals(k);
            public override int GetHashCode()
            {
                unchecked {
                    int h = A;
                    h = h * 397 ^ B;
                    return h * 397 ^ C;
                }
            }
        }

        readonly struct UndirectedTriKey : IEquatable<UndirectedTriKey>
        {
            public readonly int A, B, C;
            public UndirectedTriKey(int x, int y, int z)
            {
                if (x > y) { int t = x; x = y; y = t; }
                if (y > z) { int t = y; y = z; z = t; }
                if (x > y) { int t = x; x = y; y = t; }
                A = x; B = y; C = z;
            }
            public bool Equals(UndirectedTriKey o) => A == o.A && B == o.B && C == o.C;
            public override bool Equals(object o) => o is UndirectedTriKey k && Equals(k);
            public override int GetHashCode()
            {
                unchecked {
                    int h = A;
                    h = h * 397 ^ B;
                    return h * 397 ^ C;
                }
            }
        }

        sealed class Options
        {
            public string Dir;
            public string Files;
            public string Tool = "cube";
            public double Scale = 0.02;
            public int MaxTris = 2500;
            public int TimeoutSec = 60;
            public bool CanariesOnly;
            public bool RepairOpen;
        }

        sealed class SpikeResult
        {
            public string Status;
            public long ConvMs, ArrMs, ClassifyMs, TotalMs;
            public int FgVcTris, VgFcTris, EgEcTris;
            public int PlaneGroups, PlaneFallbackCount;
            public int SupersetTris, ArrOutputTris, DedupTris, ArrBoundaryEdges;
            public int Patches, Cells, TinyCells, KeptPatches, FlippedPatches, AmbiguousPatches;
            public int OutTris;
            public string Clean;
            public double Volume;
            public double SupErr;
            public int MemChecked, MemMismatch;
            public string Error;
        }

        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            if (!TryInitRationalHook(out string hookError)) {
                Console.Error.WriteLine(hookError);
                return 1;
            }
            Options opt = ParseArgs(args);

            Console.WriteLine($"# MinkowskiConvolutionSpike (tool={opt.Tool}, scale={opt.Scale}, maxTris={opt.MaxTris}, timeoutSec={opt.TimeoutSec})");
            Console.WriteLine();

            bool canariesOk = RunCanaries(opt.TimeoutSec);
            if (!canariesOk)
                Console.WriteLine("\nCANARY CHECK: FAILED (see rows above).");

            if (opt.CanariesOnly || string.IsNullOrEmpty(opt.Dir))
                return canariesOk ? 0 : 2;

            if (!Directory.Exists(opt.Dir)) {
                Console.Error.WriteLine($"Directory not found: {opt.Dir}");
                return 1;
            }

            List<string> files;
            if (!string.IsNullOrEmpty(opt.Files)) {
                files = opt.Files.Split(',', StringSplitOptions.RemoveEmptyEntries)
                    .Select(s => Path.Combine(opt.Dir, s.Trim())).ToList();
            } else {
                files = Directory.GetFiles(opt.Dir, "*.stl")
                    .Concat(Directory.GetFiles(opt.Dir, "*.off"))
                    .Concat(Directory.GetFiles(opt.Dir, "*.obj"))
                    .ToList();
            }

            var loaded = new List<(string name, int tris, DMesh3 mesh)>();
            foreach (string path in files) {
                if (!File.Exists(path)) {
                    Console.WriteLine($"Skipping missing file: {Path.GetFileName(path)}");
                    continue;
                }
                DMesh3 m = StandardMeshReader.ReadMergedMesh(path);
                if (m == null || m.TriangleCount == 0) {
                    Console.Error.WriteLine($"skipped {Path.GetFileName(path)}: unreadable or empty");
                    continue;
                }
                if (m.TriangleCount <= opt.MaxTris)
                    loaded.Add((Path.GetFileName(path), m.TriangleCount, m));
            }
            loaded.Sort((a, b) => a.tris != b.tris ? a.tris.CompareTo(b.tris) : string.CompareOrdinal(a.name, b.name));

            Console.WriteLine();
            Console.WriteLine($"## Real-data run ({loaded.Count} models <= {opt.MaxTris} triangles, tool={opt.Tool}, scale={opt.Scale})");
            Console.WriteLine();
            Console.WriteLine("| Model | Tris | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | SupErr | Mem |");
            Console.WriteLine("|---|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---|");

            var totals = new List<long>();
            int okCount = 0, cleanCount = 0, memMisTotal = 0, memChkTotal = 0;
            foreach (var item in loaded) {
                DMesh3 part = item.mesh;
                if (opt.RepairOpen && MeshRobustRepair.NotCleanReason(part, false).Length > 0) {
                    var rep = new MeshRobustRepair(part) { CheckSelfIntersections = false };
                    if (rep.Apply()) part = rep.Mesh;
                }
                DMesh3 tool = BuildTool(part, opt.Tool, opt.Scale);
                SpikeResult r = RunWithTimeout(part, tool, opt.TimeoutSec, verifyOracles: true);
                if (r.Status == "Success") {
                    okCount++;
                    totals.Add(r.TotalMs);
                    if (r.Clean == "clean") cleanCount++;
                    memMisTotal += r.MemMismatch;
                    memChkTotal += r.MemChecked;
                }
                Console.WriteLine($"| `{item.name}` | {item.tris} | {r.SupersetTris} ({r.FgVcTris}/{r.VgFcTris}/{r.EgEcTris};{r.PlaneGroups}/{r.PlaneFallbackCount}) | {r.ArrOutputTris} | {r.DedupTris} ({r.ArrBoundaryEdges}) | {r.Patches}/{r.Cells} ({r.KeptPatches}/{r.FlippedPatches}/{r.TinyCells}) | `{r.Status}` | {r.TotalMs} ({r.ConvMs}/{r.ArrMs}/{r.ClassifyMs}) | {r.OutTris} | {r.Clean} | {r.Volume:G10} | {r.SupErr:E2} | {r.MemMismatch}/{r.MemChecked} |");
                if (!string.IsNullOrEmpty(r.Error))
                    Console.WriteLine($"  Error: {r.Error}");
            }

            if (totals.Count > 0) {
                totals.Sort();
                double med = totals.Count % 2 == 1 ? totals[totals.Count / 2] : 0.5 * (totals[totals.Count / 2 - 1] + totals[totals.Count / 2]);
                Console.WriteLine($"\nSummary: {okCount}/{loaded.Count} Success, {cleanCount}/{loaded.Count} clean, median={med:F1} ms, max={totals[^1]} ms, memMismatches={memMisTotal}/{memChkTotal}");
            }
            return canariesOk ? 0 : 2;
        }

        static bool RunCanaries(int timeoutSec)
        {
            Console.WriteLine("## Procedural Canaries");
            Console.WriteLine();
            Console.WriteLine("| Canary | TrisG | ExpectedVol | Superset (FG/VG/EG;P/fb) | ArrOut | Dedup (bE) | Patches/Cells (kept/flip/tiny) | Status | ms (conv/arr/cls/tot) | OutTris | Clean | Vol | RelVolErr | SupErr | Mem |");
            Console.WriteLine("|---|---:|---:|---|---:|---:|---|---|---:|---:|---|---:|---:|---:|---|");

            bool allOk = true;
            DMesh3 unitCube = MakeBox(new Vector3d(-0.5, -0.5, -0.5), new Vector3d(0.5, 0.5, 0.5));
            DMesh3 lshape = MakeLShape();
            DMesh3 lTool = MakeBox(new Vector3d(0, 0, 0), new Vector3d(0.25, 0.25, 0.25));
            DMesh3 hollow = MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), new Vector3d(1, 1, 1), new Vector3d(3, 3, 3));
            DMesh3 smallCube = MakeBox(new Vector3d(0, 0, 0), new Vector3d(0.5, 0.5, 0.5));
            DMesh3 largeCube = MakeBox(new Vector3d(-1.5, -1.5, -1.5), new Vector3d(1.5, 1.5, 1.5));
            DMesh3 sphere300 = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 6 }.Generate().MakeDMesh();
            DMesh3 sphereCube = BuildTool(sphere300, "cube", 0.05);
            DMesh3 sphereIco = BuildTool(sphere300, "ico", 0.05);

            var canaries = new (string name, DMesh3 g, DMesh3 c, double? expVol)[] {
                ("cube+cube", unitCube, unitCube, 8.0),
                ("lshape+cube", lshape, lTool, 325.0 / 64.0),
                ("hollowbox+smallcube", hollow, smallCube, 351.0 / 4.0),
                ("hollowbox+largecube", hollow, largeCube, 343.0),
                ("sphere300+cube (5%, CubeMapping)", sphere300, sphereCube, null),
                ("sphere300+ico12 (5%, CubeMapping)", sphere300, sphereIco, null),
            };

            foreach (var (name, g, c, expVol) in canaries) {
                SpikeResult r = RunWithTimeout(g, c, timeoutSec, verifyOracles: true);
                double relErr = expVol.HasValue ? Math.Abs(r.Volume - expVol.Value) / expVol.Value : 0.0;
                bool ok = r.Status == "Success" && r.Clean == "clean" && r.MemMismatch == 0 && r.SupErr <= 1e-10
                    && (!expVol.HasValue || relErr <= 1e-10);
                if (!ok) allOk = false;
                string expStr = expVol.HasValue ? expVol.Value.ToString("G10", CultureInfo.InvariantCulture) : "n/a";
                Console.WriteLine($"| {name} | {g.TriangleCount} | {expStr} | {r.SupersetTris} ({r.FgVcTris}/{r.VgFcTris}/{r.EgEcTris};{r.PlaneGroups}/{r.PlaneFallbackCount}) | {r.ArrOutputTris} | {r.DedupTris} ({r.ArrBoundaryEdges}) | {r.Patches}/{r.Cells} ({r.KeptPatches}/{r.FlippedPatches}/{r.TinyCells}) | `{r.Status}` | {r.TotalMs} ({r.ConvMs}/{r.ArrMs}/{r.ClassifyMs}) | {r.OutTris} | {r.Clean} | {r.Volume:G10} | {relErr:E2} | {r.SupErr:E2} | {r.MemMismatch}/{r.MemChecked} |");
                if (!string.IsNullOrEmpty(r.Error))
                    Console.WriteLine($"  Error: {r.Error}");
            }
            return allOk;
        }

        static SpikeResult RunWithTimeout(DMesh3 g, DMesh3 c, int timeoutSec, bool verifyOracles)
        {
            var task = Task.Run(() => RunSpike(g, c, verifyOracles));
            if (task.Wait(TimeSpan.FromSeconds(timeoutSec)))
                return task.Result;
            return new SpikeResult { Status = "Timeout", Clean = "-", TotalMs = timeoutSec * 1000L, Error = $"exceeded {timeoutSec}s" };
        }

        static SpikeResult RunSpike(DMesh3 g, DMesh3 c, bool verifyOracles)
        {
            var res = new SpikeResult { Status = "Error", Clean = "-" };
            var swTot = Stopwatch.StartNew();
            var sw = Stopwatch.StartNew();

            try {
                // 1. Validate tool C is convex and extract canonical merged facets, extreme vertices, and edges.
                if (!ConvexHull3.IsClosedMeshConvex(c, out ConvexHull3 toolHull)) {
                    res.Status = "NonConvexTool";
                    res.Error = "tool mesh is not strictly convex";
                    return res;
                }

                // 2. Build shared exact 2^eMin integer grid over G and C (using toolHull vertices/facets).
                int eMin = int.MaxValue;
                UpdateMinExp(g, ref eMin);
                UpdateMinExp(toolHull.HullVertices, ref eMin);
                if (eMin == int.MaxValue) eMin = 0;

                // Welded G vertices & non-degenerate triangles on shared grid.
                var gUniqueList = new List<Int3>();
                var gUniqueMap = new Dictionary<Int3, int>();
                var gVidToLocal = new Dictionary<int, int>();
                foreach (int vid in g.VertexIndices()) {
                    Vector3d v = g.GetVertex(vid);
                    Int3 gi = ToGridInt(v, eMin);
                    if (!gUniqueMap.TryGetValue(gi, out int li)) {
                        li = gUniqueList.Count;
                        gUniqueMap[gi] = li;
                        gUniqueList.Add(gi);
                    }
                    gVidToLocal[vid] = li;
                }
                var gTris = new List<(int a, int b, int c, Int3 n)>();
                foreach (int tid in g.TriangleIndices()) {
                    Index3i f = g.GetTriangle(tid);
                    int a = gVidToLocal[f.a], b = gVidToLocal[f.b], cc = gVidToLocal[f.c];
                    if (a == b || b == cc || cc == a) continue;
                    Int3 pa = gUniqueList[a], pb = gUniqueList[b], pc = gUniqueList[cc];
                    Int3 n = Int3.Cross(pb - pa, pc - pa);
                    if (!n.IsZero)
                        gTris.Add((a, b, cc, n));
                }

                // Build vertex neighbors, incident face normal dirs, and undirected edge adjacency on G.
                var gNeighbors = new HashSet<int>[gUniqueList.Count];
                var gVertFaceDirs = new HashSet<Int3>[gUniqueList.Count];
                for (int i = 0; i < gNeighbors.Length; ++i) {
                    gNeighbors[i] = new HashSet<int>();
                    gVertFaceDirs[i] = new HashSet<Int3>();
                }
                var gEdgeAdj = new Dictionary<long, List<(int opp, Int3 n, int dir)>>();
                var gPlaneGroups = new Dictionary<PlaneKey, List<int>>();
                for (int ti = 0; ti < gTris.Count; ++ti) {
                    var t = gTris[ti];
                    AddNeighbor(gNeighbors, t.a, t.b); AddNeighbor(gNeighbors, t.b, t.c); AddNeighbor(gNeighbors, t.c, t.a);
                    AddEdgeAdj(gEdgeAdj, t.a, t.b, t.c, t.n);
                    AddEdgeAdj(gEdgeAdj, t.b, t.c, t.a, t.n);
                    AddEdgeAdj(gEdgeAdj, t.c, t.a, t.b, t.n);
                    PlaneKey pk = PlaneKey.FromNormalAndPoint(t.n, gUniqueList[t.a]);
                    gVertFaceDirs[t.a].Add(pk.Dir);
                    gVertFaceDirs[t.b].Add(pk.Dir);
                    gVertFaceDirs[t.c].Add(pk.Dir);
                    if (!gPlaneGroups.TryGetValue(pk, out var tList)) {
                        tList = new List<int>(4);
                        gPlaneGroups[pk] = tList;
                    }
                    tList.Add(ti);
                }

                // Tool C vertices, merged facets, normals, and edges on shared grid.
                var cVerts = new Int3[toolHull.HullVertices.Length];
                for (int i = 0; i < cVerts.Length; ++i)
                    cVerts[i] = ToGridInt(toolHull.HullVertices[i], eMin);
                int[][] cFacets = toolHull.HullFacets;
                var cFacetNormals = new Int3[cFacets.Length];
                var cEdgeAdj = new Dictionary<long, List<(Int3 n, int dir)>>();
                for (int fi = 0; fi < cFacets.Length; ++fi) {
                    int[] f = cFacets[fi];
                    Int3 n = Int3.Cross(cVerts[f[1]] - cVerts[f[0]], cVerts[f[2]] - cVerts[f[0]]);
                    cFacetNormals[fi] = n;
                    for (int k = 0; k < f.Length; ++k) {
                        int u = f[k], v = f[(k + 1) % f.Length];
                        long ek = UndirectedKey(u, v);
                        if (!cEdgeAdj.TryGetValue(ek, out var lst)) { lst = new List<(Int3, int)>(2); cEdgeAdj[ek] = lst; }
                        lst.Add((n, u < v ? 1 : -1));
                    }
                }

                // Collect coplanar convex polygons grouped by exact PlaneKey before 3D arrangement.
                var outPlanes = new Dictionary<PlaneKey, (List<Int3[]> polys, bool hasOverlap)>();
                void AddOutPoly(PlaneKey pk, Int3[] poly, bool overlap)
                {
                    if (poly.Length < 3) return;
                    if (!outPlanes.TryGetValue(pk, out var entry)) {
                        entry = (new List<Int3[]>(4), overlap);
                        outPlanes[pk] = entry;
                    } else if (overlap && !entry.hasOverlap) {
                        entry.hasOverlap = true;
                        outPlanes[pk] = entry;
                    }
                    entry.polys.Add(poly);
                }

                // (a) FG-VC: coplanar face regions R of G translated by supporting vertex (or R+s0 plus boundary-edge hulls).
                var supportVerts = new List<Int3>(8);
                var boundaryEdges = new Dictionary<long, int>();
                foreach (var kv in gPlaneGroups) {
                    PlaneKey gPlane = kv.Key;
                    List<int> triList = kv.Value;
                    Int3 nDir = gPlane.Dir;

                    BigInteger bestDot = Int3.Dot(nDir, cVerts[0]);
                    supportVerts.Clear();
                    supportVerts.Add(cVerts[0]);
                    for (int vi = 1; vi < cVerts.Length; ++vi) {
                        BigInteger d = Int3.Dot(nDir, cVerts[vi]);
                        if (d > bestDot) {
                            bestDot = d;
                            supportVerts.Clear();
                            supportVerts.Add(cVerts[vi]);
                        } else if (d == bestDot) {
                            supportVerts.Add(cVerts[vi]);
                        }
                    }

                    var outPlane = new PlaneKey(nDir, gPlane.D + bestDot);
                    if (supportVerts.Count == 1) {
                        Int3 sv = supportVerts[0];
                        for (int i = 0; i < triList.Count; ++i) {
                            var t = gTris[triList[i]];
                            AddOutPoly(outPlane, new[] { gUniqueList[t.a] + sv, gUniqueList[t.b] + sv, gUniqueList[t.c] + sv }, overlap: false);
                            res.FgVcTris++;
                        }
                    } else {
                        Int3 s0 = supportVerts[0];
                        boundaryEdges.Clear();
                        void AddDirEdge(int u, int v)
                        {
                            long ek = UndirectedKey(u, v);
                            int delta = u < v ? 1 : -1;
                            boundaryEdges.TryGetValue(ek, out int cur);
                            int next = cur + delta;
                            if (next == 0) boundaryEdges.Remove(ek);
                            else boundaryEdges[ek] = next;
                        }
                        for (int i = 0; i < triList.Count; ++i) {
                            var t = gTris[triList[i]];
                            AddOutPoly(outPlane, new[] { gUniqueList[t.a] + s0, gUniqueList[t.b] + s0, gUniqueList[t.c] + s0 }, overlap: true);
                            res.FgVcTris++;
                            AddDirEdge(t.a, t.b);
                            AddDirEdge(t.b, t.c);
                            AddDirEdge(t.c, t.a);
                        }
                        var polyPts = new List<Int3>(2 * supportVerts.Count);
                        foreach (var ekv in boundaryEdges) {
                            int lo = (int)(ekv.Key >> 32), hi = (int)(ekv.Key & 0xFFFFFFFFL);
                            Int3 pu = ekv.Value > 0 ? gUniqueList[lo] : gUniqueList[hi];
                            Int3 pv = ekv.Value > 0 ? gUniqueList[hi] : gUniqueList[lo];
                            polyPts.Clear();
                            for (int si = 0; si < supportVerts.Count; ++si) {
                                Int3 sv = supportVerts[si];
                                polyPts.Add(pu + sv);
                                polyPts.Add(pv + sv);
                            }
                            List<Int3> hull2 = ExactConvexHull2D(polyPts, nDir);
                            if (hull2.Count >= 3) {
                                AddOutPoly(outPlane, hull2.ToArray(), overlap: true);
                                res.FgVcTris += hull2.Count - 2;
                            }
                        }
                    }
                }

                // (b) VG-FC: locally extremal vertex of G in direction n_q translated with convex facet q of C.
                // Skip vertices that already belong to a triangle of G with outward normal direction PrimDir(n_q).
                for (int fi = 0; fi < cFacets.Length; ++fi) {
                    Int3 nq = cFacetNormals[fi];
                    Int3 nqDir = Int3.PrimDir(nq);
                    int[] f = cFacets[fi];
                    for (int vi = 0; vi < gUniqueList.Count; ++vi) {
                        if (gNeighbors[vi].Count == 0) continue;
                        if (gVertFaceDirs[vi].Contains(nqDir)) continue;
                        Int3 v = gUniqueList[vi];
                        bool localMax = true;
                        foreach (int ui in gNeighbors[vi]) {
                            if (Int3.Dot(gUniqueList[ui] - v, nq) > 0) {
                                localMax = false;
                                break;
                            }
                        }
                        if (!localMax) continue;
                        var poly = new Int3[f.Length];
                        for (int k = 0; k < f.Length; ++k)
                            poly[k] = v + cVerts[f[k]];
                        PlaneKey pk = new PlaneKey(nqDir, Int3.Dot(nqDir, poly[0]));
                        AddOutPoly(pk, poly, overlap: true);
                        res.VgFcTris += f.Length - 2;
                    }
                }

                // (c) EG-EC: strictly convex edge of G paired with edge of C whose normal cones share ±((v2-v1)x(c2-c1)).
                var cEdges = new List<(Int3 c1, Int3 c2, Int3 dC, Int3 m1, Int3 m2, int sC)>(cEdgeAdj.Count);
                foreach (var kv in cEdgeAdj) {
                    if (kv.Value.Count != 2) continue;
                    int u = (int)(kv.Key >> 32), v = (int)(kv.Key & 0xFFFFFFFFL);
                    var e0 = kv.Value[0];
                    var e1 = kv.Value[1];
                    Int3 m1 = e0.dir > 0 ? e0.n : e1.n;
                    Int3 m2 = e0.dir > 0 ? e1.n : e0.n;
                    Int3 dC = cVerts[v] - cVerts[u];
                    int sC = Int3.Dot(Int3.Cross(m1, m2), dC).Sign;
                    if (sC != 0)
                        cEdges.Add((cVerts[u], cVerts[v], dC, m1, m2, sC));
                }

                foreach (var kv in gEdgeAdj) {
                    if (kv.Value.Count != 2) continue;
                    var e0 = kv.Value[0];
                    var e1 = kv.Value[1];
                    if (e0.dir == e1.dir) continue;
                    int u = (int)(kv.Key >> 32), v = (int)(kv.Key & 0xFFFFFFFFL);
                    var fwd = e0.dir > 0 ? e0 : e1;
                    var rev = e0.dir > 0 ? e1 : e0;
                    Int3 v1 = gUniqueList[u], v2 = gUniqueList[v];
                    if (Int3.Dot(fwd.n, gUniqueList[rev.opp] - v1).Sign >= 0)
                        continue;
                    Int3 dG = v2 - v1;
                    Int3 n1 = fwd.n, n2 = rev.n;
                    int sG = Int3.Dot(Int3.Cross(n1, n2), dG).Sign;
                    if (sG == 0) continue;

                    for (int ei = 0; ei < cEdges.Count; ++ei) {
                        var ce = cEdges[ei];
                        Int3 n = Int3.Cross(dG, ce.dC);
                        if (n.IsZero) continue;
                        if (InPositiveCone(n, n1, n2, dG, sG) && InPositiveCone(n, ce.m1, ce.m2, ce.dC, ce.sC)) {
                            Int3 p0 = v1 + ce.c1;
                            PlaneKey pk = PlaneKey.FromNormalAndPoint(n, p0);
                            AddOutPoly(pk, new[] { p0, v2 + ce.c1, v2 + ce.c2, v1 + ce.c2 }, overlap: true);
                            res.EgEcTris += 2;
                        } else {
                            Int3 negN = new Int3(-n.X, -n.Y, -n.Z);
                            if (InPositiveCone(negN, n1, n2, dG, sG) && InPositiveCone(negN, ce.m1, ce.m2, ce.dC, ce.sC)) {
                                Int3 p0 = v1 + ce.c1;
                                PlaneKey pk = PlaneKey.FromNormalAndPoint(negN, p0);
                                AddOutPoly(pk, new[] { p0, v1 + ce.c2, v2 + ce.c2, v2 + ce.c1 }, overlap: true);
                                res.EgEcTris += 2;
                            }
                        }
                    }
                }

                // Resolve coplanar overlaps per exact PlaneKey into a non-overlapping exact rational triangle soup.
                res.PlaneGroups = outPlanes.Count;
                var supVerts = new List<ExactPoint3>();
                var supTris = new List<Index3i>();
                var supVertMap = new Dictionary<ExactPoint3, int>();
                int AddSupVert(ExactPoint3 ep)
                {
                    if (!supVertMap.TryGetValue(ep, out int id)) {
                        id = supVerts.Count;
                        supVerts.Add(ep);
                        supVertMap[ep] = id;
                    }
                    return id;
                }
                void EmitSupTri(ExactPoint3 a, ExactPoint3 b, ExactPoint3 c)
                {
                    int ia = AddSupVert(a);
                    int ib = AddSupVert(b);
                    int ic = AddSupVert(c);
                    if (ia != ib && ib != ic && ic != ia)
                        supTris.Add(new Index3i(ia, ib, ic));
                }
                foreach (var kv in outPlanes) {
                    if (!kv.Value.hasOverlap) {
                        List<Int3[]> polys = kv.Value.polys;
                        for (int i = 0; i < polys.Count; ++i) {
                            Int3[] p = polys[i];
                            ExactPoint3 v0 = ExactPoint3.FromInteger(p[0].X, p[0].Y, p[0].Z);
                            for (int k = 1; k < p.Length - 1; ++k) {
                                EmitSupTri(v0,
                                    ExactPoint3.FromInteger(p[k].X, p[k].Y, p[k].Z),
                                    ExactPoint3.FromInteger(p[k + 1].X, p[k + 1].Y, p[k + 1].Z));
                            }
                        }
                    } else {
                        PlanarUnion2D.EmitUnionTriangles(kv.Key, kv.Value.polys, EmitSupTri, out bool fellBack);
                        if (fellBack) res.PlaneFallbackCount++;
                    }
                }
                res.SupersetTris = supTris.Count;
                res.ConvMs = sw.ElapsedMilliseconds;
                sw.Restart();

                if (supTris.Count == 0) {
                    res.Status = "Success";
                    res.Clean = "empty";
                    res.TotalMs = swTot.ElapsedMilliseconds;
                    return res;
                }

                // 3. Single ExactMeshArrangement (SelfIntersections = true, RegionClipping = false) with exact rational inputs via reflection.
                RunSelfArrangement(supVerts.ToArray(), supTris.ToArray(), eMin, out int arrOutputCount, out List<Index3i> arrMeshTris, out List<Vector3d> arrVerts, out List<ExactPoint3> arrExactPts);
                res.ArrOutputTris = arrOutputCount;
                res.DedupTris = arrMeshTris.Count;
                res.ArrMs = sw.ElapsedMilliseconds;
                sw.Restart();

                // 4. Group surviving sub-triangles into maximal manifold patches (edge degree == 2, compatible orientation).
                var edgeRefs = new Dictionary<long, List<(int triIdx, int dir)>>();
                for (int ti = 0; ti < arrMeshTris.Count; ++ti) {
                    Index3i f = arrMeshTris[ti];
                    AddArrEdge(edgeRefs, f.a, f.b, ti);
                    AddArrEdge(edgeRefs, f.b, f.c, ti);
                    AddArrEdge(edgeRefs, f.c, f.a, ti);
                }
                int arrBoundaryEdges = 0;
                foreach (var kv in edgeRefs) {
                    if (kv.Value.Count == 1) arrBoundaryEdges++;
                }
                res.ArrBoundaryEdges = arrBoundaryEdges;

                var patchOf = new int[arrMeshTris.Count];
                Array.Fill(patchOf, -1);
                var patches = new List<List<int>>();
                var q = new Queue<int>();
                for (int start = 0; start < arrMeshTris.Count; ++start) {
                    if (patchOf[start] >= 0) continue;
                    int pid = patches.Count;
                    var list = new List<int>();
                    patchOf[start] = pid;
                    q.Enqueue(start);
                    while (q.Count > 0) {
                        int cur = q.Dequeue();
                        list.Add(cur);
                        Index3i f = arrMeshTris[cur];
                        TryEnqueueCompat(edgeRefs, f.a, f.b, cur, pid, patchOf, q);
                        TryEnqueueCompat(edgeRefs, f.b, f.c, cur, pid, patchOf, q);
                        TryEnqueueCompat(edgeRefs, f.c, f.a, cur, pid, patchOf, q);
                    }
                    patches.Add(list);
                }
                res.Patches = patches.Count;

                // 4b. Iterative dangling-patch pruning before UnionFind so degree-1 interior flaps cannot merge
                //     interior and exterior cells. Abort if pruning would remove > 75% of triangles.
                if (arrBoundaryEdges > 0 && patches.Count > 0) {
                    var edgeActive = new Dictionary<long, int>(edgeRefs.Count);
                    foreach (var kv in edgeRefs)
                        edgeActive[kv.Key] = kv.Value.Count;

                    var patchPruned = new bool[patches.Count];
                    var patchQueued = new bool[patches.Count];
                    var pq = new Queue<int>();
                    foreach (var kv in edgeRefs) {
                        if (kv.Value.Count == 1) {
                            int pid = patchOf[kv.Value[0].triIdx];
                            if (!patchQueued[pid]) {
                                patchQueued[pid] = true;
                                pq.Enqueue(pid);
                            }
                        }
                    }

                    int prunedTris = 0;
                    while (pq.Count > 0) {
                        int pid = pq.Dequeue();
                        if (patchPruned[pid]) continue;
                        patchPruned[pid] = true;
                        List<int> pTris = patches[pid];
                        prunedTris += pTris.Count;
                        for (int i = 0; i < pTris.Count; ++i) {
                            Index3i f = arrMeshTris[pTris[i]];
                            void decEdge(int ea, int eb)
                            {
                                if (ea == eb) return;
                                long ek = UndirectedKey(ea, eb);
                                int deg = edgeActive[ek] - 1;
                                edgeActive[ek] = deg;
                                if (deg == 1) {
                                    var er = edgeRefs[ek];
                                    for (int j = 0; j < er.Count; ++j) {
                                        int np = patchOf[er[j].triIdx];
                                        if (!patchPruned[np] && !patchQueued[np]) {
                                            patchQueued[np] = true;
                                            pq.Enqueue(np);
                                        }
                                    }
                                }
                            }
                            decEdge(f.a, f.b);
                            decEdge(f.b, f.c);
                            decEdge(f.c, f.a);
                        }
                    }

                    if (prunedTris > 0 && prunedTris * 4 <= arrMeshTris.Count * 3) {
                        var keptArrTris = new List<Index3i>(arrMeshTris.Count - prunedTris);
                        for (int ti = 0; ti < arrMeshTris.Count; ++ti) {
                            if (!patchPruned[patchOf[ti]])
                                keptArrTris.Add(arrMeshTris[ti]);
                        }
                        arrMeshTris = keptArrTris;

                        edgeRefs.Clear();
                        for (int ti = 0; ti < arrMeshTris.Count; ++ti) {
                            Index3i f = arrMeshTris[ti];
                            AddArrEdge(edgeRefs, f.a, f.b, ti);
                            AddArrEdge(edgeRefs, f.b, f.c, ti);
                            AddArrEdge(edgeRefs, f.c, f.a, ti);
                        }
                        arrBoundaryEdges = 0;
                        foreach (var kv in edgeRefs) {
                            if (kv.Value.Count == 1) arrBoundaryEdges++;
                        }
                        res.ArrBoundaryEdges = arrBoundaryEdges;

                        patchOf = new int[arrMeshTris.Count];
                        Array.Fill(patchOf, -1);
                        patches.Clear();
                        q.Clear();
                        for (int start = 0; start < arrMeshTris.Count; ++start) {
                            if (patchOf[start] >= 0) continue;
                            int pid = patches.Count;
                            var list = new List<int>();
                            patchOf[start] = pid;
                            q.Enqueue(start);
                            while (q.Count > 0) {
                                int cur = q.Dequeue();
                                list.Add(cur);
                                Index3i f = arrMeshTris[cur];
                                TryEnqueueCompat(edgeRefs, f.a, f.b, cur, pid, patchOf, q);
                                TryEnqueueCompat(edgeRefs, f.b, f.c, cur, pid, patchOf, q);
                                TryEnqueueCompat(edgeRefs, f.c, f.a, cur, pid, patchOf, q);
                            }
                            patches.Add(list);
                        }
                        res.Patches = patches.Count;
                    }
                }

                // 5. Exact 3D cell-graph classification:
                //    Union patch-sides (2*p = front/+1, 2*p+1 = back/-1) into 3D arrangement cells via exact
                //    Orient3d radial ordering around every seam edge, then classify each cell ONCE at its
                //    maximum-clearance interior sample point.
                var uf = new UnionFind(patches.Count * 2);
                int SideId(int pid, int side) => side > 0 ? (pid << 1) : ((pid << 1) | 1);
                int OppositeVertex(Index3i f, int u, int v)
                {
                    if (f.a != u && f.a != v) return f.a;
                    if (f.b != u && f.b != v) return f.b;
                    return f.c;
                }

                var fanItems = new List<(int triIdx, int dir, int oppVid, int bucket)>(8);
                foreach (var kv in edgeRefs) {
                    var lst = kv.Value;
                    if (lst.Count < 2) continue;
                    if (lst.Count == 2) {
                        var e0 = lst[0];
                        var e1 = lst[1];
                        int p0 = patchOf[e0.triIdx], p1 = patchOf[e1.triIdx];
                        if (e0.dir != e1.dir) {
                            uf.Union(SideId(p0, +1), SideId(p1, +1));
                            uf.Union(SideId(p0, -1), SideId(p1, -1));
                        } else {
                            uf.Union(SideId(p0, +1), SideId(p1, -1));
                            uf.Union(SideId(p0, -1), SideId(p1, +1));
                        }
                        continue;
                    }

                    int u = (int)(kv.Key >> 32), v = (int)(kv.Key & 0xFFFFFFFFL);
                    ExactPoint3 eu = arrExactPts[u], ev = arrExactPts[v];
                    fanItems.Clear();
                    int refOpp = -1;
                    for (int i = 0; i < lst.Count; ++i) {
                        int ti = lst[i].triIdx;
                        int opp = OppositeVertex(arrMeshTris[ti], u, v);
                        if (refOpp < 0) refOpp = opp;
                        fanItems.Add((ti, lst[i].dir, opp, 0));
                    }
                    ExactPoint3 eRef = arrExactPts[refOpp];
                    int write = 0;
                    for (int i = 0; i < fanItems.Count; ++i) {
                        var it = fanItems[i];
                        ExactPoint3 ew = arrExactPts[it.oppVid];
                        int o = ExactOrient3dSign(eu, ev, eRef, ew);
                        int bucket;
                        if (o > 0) bucket = 1;
                        else if (o < 0) bucket = 3;
                        else {
                            int hd = ExactHalfPlaneDotSign(eu, ev, eRef, ew);
                            if (hd == 0) continue; // collinear degenerate triangle
                            bucket = hd > 0 ? 0 : 2;
                        }
                        fanItems[write++] = (it.triIdx, it.dir, it.oppVid, bucket);
                    }
                    if (write < 2) continue;
                    if (write < fanItems.Count)
                        fanItems.RemoveRange(write, fanItems.Count - write);

                    fanItems.Sort((a, b) => {
                        if (a.bucket != b.bucket) return a.bucket.CompareTo(b.bucket);
                        if (a.bucket == 1 || a.bucket == 3) {
                            int cmp = ExactOrient3dSign(eu, ev, arrExactPts[a.oppVid], arrExactPts[b.oppVid]);
                            if (cmp != 0) return -cmp; // Orient3d > 0 means a is CCW before b
                        }
                        return a.triIdx.CompareTo(b.triIdx);
                    });

                    int k = fanItems.Count;
                    for (int i = 0; i < k; ++i) {
                        var cur = fanItems[i];
                        var nxt = fanItems[(i + 1) % k];
                        int sideCur = cur.dir > 0 ? +1 : -1;
                        int sideNxt = nxt.dir > 0 ? -1 : +1;
                        uf.Union(SideId(patchOf[cur.triIdx], sideCur), SideId(patchOf[nxt.triIdx], sideNxt));
                    }
                }

                // Group (triIdx, side) candidates by cell root.
                var cellTris = new Dictionary<int, List<(int triIdx, int side)>>();
                for (int pid = 0; pid < patches.Count; ++pid) {
                    int posRoot = uf.Find(SideId(pid, +1));
                    int negRoot = uf.Find(SideId(pid, -1));
                    if (!cellTris.TryGetValue(posRoot, out var posList)) { posList = new List<(int, int)>(4); cellTris[posRoot] = posList; }
                    if (!cellTris.TryGetValue(negRoot, out var negList)) { negList = new List<(int, int)>(4); cellTris[negRoot] = negList; }
                    List<int> pTris = patches[pid];
                    for (int i = 0; i < pTris.Count; ++i) {
                        int tid = pTris[i];
                        posList.Add((tid, +1));
                        negList.Add((tid, -1));
                    }
                }
                res.Cells = cellTris.Count;

                // Build arrRayMesh as a triangle soup so non-manifold intersection seams never drop triangles during raycasts.
                var arrRayMesh = new DMesh3();
                for (int ti = 0; ti < arrMeshTris.Count; ++ti) {
                    Index3i f = arrMeshTris[ti];
                    int v0 = arrRayMesh.AppendVertex(arrVerts[f.a]);
                    int v1 = arrRayMesh.AppendVertex(arrVerts[f.b]);
                    int v2 = arrRayMesh.AppendVertex(arrVerts[f.c]);
                    arrRayMesh.AppendTriangle(v0, v1, v2);
                }
                var arrTree = new DMeshAABBTree3(arrRayMesh, true);
                var gTree = new DMeshAABBTree3(g, true);
                var cTree = new DMeshAABBTree3(c, true);
                var gComps = new MeshConnectedComponents(g);
                gComps.FindConnectedT();
                var gCompVerts = new List<Vector3d>(gComps.Components.Count);
                foreach (var comp in gComps.Components)
                    gCompVerts.Add(g.GetVertex(g.GetTriangle(comp.Indices[0]).a));
                Vector3d cAnyV = toolHull.HullVertices[0];

                AxisAlignedBox3d arrBounds = arrRayMesh.GetBounds();
                double meshDiag = arrBounds.Diagonal.Length;
                double toolDiag = c.GetBounds().Diagonal.Length;
                double maxStep = 0.01 * toolDiag;
                double minNudge = Math.Max(1e-12 * meshDiag, 1e-14);
                double rayFar = meshDiag * 2.0;

                var cellInSum = new Dictionary<int, bool>(cellTris.Count);
                foreach (var kv in cellTris) {
                    int cRoot = kv.Key;
                    List<(int triIdx, int side)> cands = kv.Value;
                    cands.Sort((x, y) => TriArea2(arrVerts, arrMeshTris[y.triIdx]).CompareTo(TriArea2(arrVerts, arrMeshTris[x.triIdx])));

                    double bestHit = -1.0;
                    Vector3d bestM = Vector3d.Zero;
                    Vector3d bestDir = Vector3d.Zero;
                    int tries = Math.Min(12, cands.Count);
                    for (int i = 0; i < tries; ++i) {
                        var (tid, side) = cands[i];
                        Index3i f = arrMeshTris[tid];
                        Vector3d va = arrVerts[f.a], vb = arrVerts[f.b], vc = arrVerts[f.c];
                        Vector3d cross = (vb - va).Cross(vc - va);
                        double len = cross.Length;
                        if (len <= 0) continue;
                        Vector3d dir = (side > 0 ? 1.0 : -1.0) * (cross / len);
                        Vector3d m = (va + vb + vc) / 3.0;
                        double tHit = RayDistIgnoring(arrTree, m, dir, tid, rayFar, minNudge);
                        if (tHit > bestHit) {
                            bestHit = tHit;
                            bestM = m;
                            bestDir = dir;
                            if (arrBoundaryEdges == 0 && bestHit >= meshDiag * 1.99)
                                break;
                        }
                    }

                    bool inside;
                    if (bestHit < 0) {
                        inside = false;
                        res.AmbiguousPatches++;
                    } else if (arrBoundaryEdges == 0 && bestHit >= meshDiag * 1.99) {
                        inside = false; // provably unbounded exterior cell
                    } else {
                        if (bestHit < minNudge) res.TinyCells++;
                        double step = bestHit < minNudge ? minNudge : Math.Min(0.25 * bestHit, maxStep);
                        inside = IsInMinkowskiSum(bestM + step * bestDir, gTree, cTree, cAnyV, gCompVerts);
                    }
                    cellInSum[cRoot] = inside;
                }

                var keptTris = new List<Index3i>(arrMeshTris.Count);
                for (int pid = 0; pid < patches.Count; ++pid) {
                    int posRoot = uf.Find(SideId(pid, +1));
                    int negRoot = uf.Find(SideId(pid, -1));
                    List<int> pTris = patches[pid];
                    int decision = 0; // +1 keep, -1 flip, 0 discard
                    if (posRoot != negRoot) {
                        bool inPos = cellInSum[posRoot];
                        bool inNeg = cellInSum[negRoot];
                        if (inNeg && !inPos) decision = 1;
                        else if (inPos && !inNeg) decision = -1;
                    } else {
                        // Patch sides leaked together via a dangling/open arrangement seam; classify patch directly.
                        pTris.Sort((x, y) => TriArea2(arrVerts, arrMeshTris[y]).CompareTo(TriArea2(arrVerts, arrMeshTris[x])));
                        int tries = Math.Min(5, pTris.Count);
                        for (int k = 0; k < tries; ++k) {
                            int tid = pTris[k];
                            Index3i f = arrMeshTris[tid];
                            Vector3d va = arrVerts[f.a], vb = arrVerts[f.b], vc = arrVerts[f.c];
                            Vector3d cross = (vb - va).Cross(vc - va);
                            double len = cross.Length;
                            if (len <= 0) continue;
                            Vector3d nHat = cross / len;
                            Vector3d m = (va + vb + vc) / 3.0;
                            double tPos = RayDistIgnoring(arrTree, m, nHat, tid, rayFar, minNudge);
                            double tNeg = RayDistIgnoring(arrTree, m, -nHat, tid, rayFar, minNudge);
                            double dPos = Math.Min(0.25 * tPos, maxStep);
                            double dNeg = Math.Min(0.25 * tNeg, maxStep);
                            if (dPos < minNudge || dNeg < minNudge) continue;
                            bool inPos = IsInMinkowskiSum(m + dPos * nHat, gTree, cTree, cAnyV, gCompVerts);
                            bool inNeg = IsInMinkowskiSum(m - dNeg * nHat, gTree, cTree, cAnyV, gCompVerts);
                            if (inNeg && !inPos) { decision = 1; break; }
                            if (inPos && !inNeg) { decision = -1; break; }
                            decision = 0;
                            break;
                        }
                    }

                    if (decision == 1) {
                        res.KeptPatches++;
                        for (int i = 0; i < pTris.Count; ++i)
                            keptTris.Add(arrMeshTris[pTris[i]]);
                    } else if (decision == -1) {
                        res.KeptPatches++;
                        res.FlippedPatches++;
                        for (int i = 0; i < pTris.Count; ++i) {
                            Index3i f = arrMeshTris[pTris[i]];
                            keptTris.Add(new Index3i(f.a, f.c, f.b));
                        }
                    }
                }

                // Assemble output mesh, compact vertices, repair rounding defects if needed.
                var outMesh = new DMesh3();
                var vMap = new Dictionary<int, int>();
                int MapV(int vid)
                {
                    if (!vMap.TryGetValue(vid, out int nv)) {
                        nv = outMesh.AppendVertex(arrVerts[vid]);
                        vMap[vid] = nv;
                    }
                    return nv;
                }
                int droppedTris = 0;
                for (int i = 0; i < keptTris.Count; ++i) {
                    Index3i f = keptTris[i];
                    if (outMesh.AppendTriangle(MapV(f.a), MapV(f.b), MapV(f.c)) < 0)
                        droppedTris++;
                }

                string cleanReason = MeshRobustRepair.NotCleanReason(outMesh, true);
                if (cleanReason.Length > 0 && outMesh.TriangleCount > 0) {
                    var rep = new MeshRoundingRepair(outMesh) { MaxDisplacement = 1e-5 * meshDiag };
                    rep.Apply();
                    cleanReason = MeshRobustRepair.NotCleanReason(outMesh, true);
                }
                if (cleanReason.Length > 0 || droppedTris > 0) {
                    int bEdges = 0, nmEdges = 0;
                    foreach (int eid in outMesh.EdgeIndices()) {
                        Index2i et = outMesh.GetEdgeT(eid);
                        if (et.b == DMesh3.InvalidID) bEdges++;
                    }
                    var ec = new Dictionary<long, int>();
                    foreach (int tid in outMesh.TriangleIndices()) {
                        Index3i f = outMesh.GetTriangle(tid);
                        void inc(int u, int v) { long k = UndirectedKey(u, v); ec.TryGetValue(k, out int n); ec[k] = n + 1; }
                        inc(f.a, f.b); inc(f.b, f.c); inc(f.c, f.a);
                    }
                    foreach (var kv in ec) if (kv.Value > 2) nmEdges++;
                    string extra = "";
                    if (bEdges > 0 && bEdges <= 12) {
                        var sb = new System.Text.StringBuilder();
                        foreach (int eid in outMesh.EdgeIndices()) {
                            if (outMesh.GetEdgeT(eid).b == DMesh3.InvalidID) {
                                Index2i ev = outMesh.GetEdgeV(eid);
                                sb.Append($" [{outMesh.GetVertex(ev.a):F2}->{outMesh.GetVertex(ev.b):F2}]");
                            }
                        }
                        extra = sb.ToString();
                    }
                    res.Error = $"clean={cleanReason} dropped={droppedTris} bEdges={bEdges} nmEdges={nmEdges} outV={outMesh.VertexCount} kept={keptTris.Count}{extra}";
                }

                res.ClassifyMs = sw.ElapsedMilliseconds;
                res.TotalMs = swTot.ElapsedMilliseconds;
                res.OutTris = outMesh.TriangleCount;
                res.Clean = cleanReason.Length == 0 ? "clean" : cleanReason;
                if (outMesh.TriangleCount > 0)
                    res.Volume = MeshMeasurements.VolumeArea(outMesh, outMesh.TriangleIndices(), outMesh.GetVertex).x;
                res.Status = "Success";

                if (verifyOracles && outMesh.TriangleCount > 0) {
                    res.SupErr = ComputeMaxSupportError(g, c, outMesh);
                    VerifyMembership(gTree, cTree, cAnyV, gCompVerts, outMesh, 1e-4 * meshDiag, 404, 60,
                        out int chk, out int mis);
                    res.MemChecked = chk;
                    res.MemMismatch = mis;
                }
                return res;
            } catch (Exception ex) {
                res.TotalMs = swTot.ElapsedMilliseconds;
                res.Status = "Exception";
                res.Error = ex.Message;
                return res;
            }
        }

        static Type ArrType;
        static Type RationalMeshType;
        static Type RationalMeshListType;
        static System.Reflection.ConstructorInfo RationalMeshCtor;
        static System.Reflection.ConstructorInfo ArrRationalCtor;
        static System.Reflection.FieldInfo ArrSelfIntField;
        static System.Reflection.FieldInfo ArrRegionClipField;
        static System.Reflection.FieldInfo ArrOutputField;
        static System.Reflection.FieldInfo ArrTrianglesField;
        static System.Reflection.MethodInfo ArrComputeMethod;
        static System.Reflection.FieldInfo ArrStoppedField;
        static System.Reflection.MethodInfo ArrExactMethod;
        static System.Reflection.MethodInfo ArrToInputVecMethod;

        static bool TryInitRationalHook(out string error)
        {
            const string missingMsg =
                "ExactMeshArrangement.RationalMesh hook not found in geometry3Sharp; check out archive branch g3/exact-arrangement-rational-hook-archive (commit fb813447132f0bb7bb69f505cbfb2b4217e16cb3) to run Round 3.";
            if (ArrRationalCtor != null && RationalMeshCtor != null) {
                error = null;
                return true;
            }
            ArrType = typeof(ExactPoint3).Assembly.GetType("g3.ExactMeshArrangement", throwOnError: false);
            RationalMeshType = ArrType?.GetNestedType("RationalMesh", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public);
            if (ArrType == null || RationalMeshType == null) {
                error = missingMsg;
                return false;
            }
            RationalMeshListType = typeof(List<>).MakeGenericType(RationalMeshType);
            RationalMeshCtor = RationalMeshType.GetConstructor(new[] { typeof(ExactPoint3[]), typeof(Index3i[]), typeof(int) });
            ArrRationalCtor = ArrType.GetConstructor(
                System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance,
                null,
                new[] { typeof(List<DMesh3>), RationalMeshListType },
                null);
            ArrSelfIntField = ArrType.GetField("SelfIntersections", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance);
            ArrRegionClipField = ArrType.GetField("RegionClipping", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            ArrOutputField = ArrType.GetField("Output", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance);
            ArrTrianglesField = ArrType.GetField("Triangles", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance);
            ArrComputeMethod = ArrType.GetMethod("Compute", Type.EmptyTypes);
            ArrStoppedField = ArrType.GetField("Stopped", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
            ArrExactMethod = ArrType.GetMethod("Exact", new[] { typeof(int) });
            ArrToInputVecMethod = ArrType.GetMethod("ToInputVector", new[] { typeof(ExactPoint3) });
            if (RationalMeshCtor == null || ArrRationalCtor == null || ArrComputeMethod == null || ArrOutputField == null || ArrTrianglesField == null || ArrExactMethod == null || ArrToInputVecMethod == null) {
                error = missingMsg;
                return false;
            }
            error = null;
            return true;
        }

        static void RunSelfArrangement(ExactPoint3[] supVerts, Index3i[] supTris, int scaleExp, out int outputCount, out List<Index3i> dedupTris, out List<Vector3d> verts, out List<ExactPoint3> exactPts)
        {
            if (!TryInitRationalHook(out string hookError))
                throw new InvalidOperationException(hookError);
            object rm = RationalMeshCtor.Invoke(new object[] { supVerts, supTris, scaleExp });
            var rmList = (System.Collections.IList)Activator.CreateInstance(RationalMeshListType);
            rmList.Add(rm);
            object arr = ArrRationalCtor.Invoke(new object[] { new List<DMesh3>(), rmList });
            ArrSelfIntField?.SetValue(arr, true);
            ArrRegionClipField?.SetValue(arr, false);
            ArrComputeMethod.Invoke(arr, null);
            object stopped = ArrStoppedField?.GetValue(arr);
            if (stopped != null && Convert.ToInt32(stopped) != 0)
                throw new InvalidOperationException($"ExactMeshArrangement stopped early: {stopped}");

            // Cache InputTriangle metadata once for exact coplanar representative filtering (matches ExactMeshBoolean.coplanar_stack).
            object triList = ArrTrianglesField.GetValue(arr);
            Type triListType = triList.GetType();
            int triCount = (int)triListType.GetProperty("Count").GetValue(triList);
            var triIndexer = triListType.GetProperty("Item").GetGetMethod();
            var srcCorners = new Index3i[triCount];
            var srcCoplanar = new List<int>[triCount];
            var srcAxis = new int[triCount];
            if (triCount > 0) {
                Type itType = triIndexer.ReturnType;
                var pCorners = itType.GetProperty("Corners");
                var pCoplanar = itType.GetProperty("Coplanar");
                var pAxis = itType.GetProperty("Axis");
                for (int ti = 0; ti < triCount; ++ti) {
                    object it = triIndexer.Invoke(triList, new object[] { ti });
                    srcCorners[ti] = (Index3i)pCorners.GetValue(it);
                    var cop = (List<int>)pCoplanar.GetValue(it);
                    srcCoplanar[ti] = (cop != null && cop.Count > 0) ? cop : null;
                    if (srcCoplanar[ti] != null)
                        srcAxis[ti] = (int)pAxis.GetValue(it);
                }
            }

            var exactCache = new Dictionary<int, ExactPoint3>();
            ExactPoint3 GetExact(int pid)
            {
                if (!exactCache.TryGetValue(pid, out ExactPoint3 ep)) {
                    ep = (ExactPoint3)ArrExactMethod.Invoke(arr, new object[] { pid });
                    exactCache[pid] = ep;
                }
                return ep;
            }

            var outputList = (System.Collections.IList)ArrOutputField.GetValue(arr);
            outputCount = outputList.Count;
            Type otType = outputCount > 0 ? outputList[0].GetType() : null;
            var fA = otType?.GetField("A");
            var fB = otType?.GetField("B");
            var fC = otType?.GetField("C");
            var fSrc = otType?.GetField("Source");

            var dedupMap = new HashSet<UndirectedTriKey>();
            var ptToVid = new Dictionary<int, int>();
            dedupTris = new List<Index3i>(outputCount);
            var vList = new List<Vector3d>();
            var epList = new List<ExactPoint3>();

            int MapPt(int pid)
            {
                if (!ptToVid.TryGetValue(pid, out int vid)) {
                    ExactPoint3 ep = GetExact(pid);
                    var v = (Vector3d)ArrToInputVecMethod.Invoke(arr, new object[] { ep });
                    vid = vList.Count;
                    vList.Add(v);
                    epList.Add(ep);
                    ptToVid[pid] = vid;
                }
                return vid;
            }

            for (int i = 0; i < outputCount; ++i) {
                object ot = outputList[i];
                int a = (int)fA.GetValue(ot);
                int b = (int)fB.GetValue(ot);
                int c = (int)fC.GetValue(ot);
                if (a == b || b == c || c == a) continue;

                int src = (int)fSrc.GetValue(ot);
                List<int> cop = srcCoplanar[src];
                if (cop != null) {
                    ExactPoint3 pa = GetExact(a), pb = GetExact(b), pc = GetExact(c);
                    int axis = srcAxis[src];
                    GetProjectedAxes(axis, out int axU, out int axV);
                    GetHomogCentroid2D(pa, pb, pc, axU, axV, out BigInteger cu, out BigInteger cv, out BigInteger cw);
                    bool keep = true;
                    for (int ci = 0; ci < cop.Count; ++ci) {
                        int ui = cop[ci];
                        if (ui >= src) continue;
                        Index3i uc = srcCorners[ui];
                        ExactPoint3 u0 = GetExact(uc.a), u1 = GetExact(uc.b), u2 = GetExact(uc.c);
                        if (IsHomogPointInTri2D(cu, cv, cw, u0, u1, u2, axU, axV)) {
                            keep = false;
                            break;
                        }
                    }
                    if (!keep) continue;
                }

                var ukey = new UndirectedTriKey(a, b, c);
                if (dedupMap.Add(ukey))
                    dedupTris.Add(new Index3i(MapPt(a), MapPt(b), MapPt(c)));
            }
            verts = vList;
            exactPts = epList;
        }

        sealed class UnionFind
        {
            readonly int[] parent;
            readonly byte[] rank;
            public UnionFind(int n)
            {
                parent = new int[n];
                rank = new byte[n];
                for (int i = 0; i < n; ++i) parent[i] = i;
            }
            public int Find(int x)
            {
                int r = x;
                while (parent[r] != r) r = parent[r];
                while (parent[x] != r) { int p = parent[x]; parent[x] = r; x = p; }
                return r;
            }
            public void Union(int a, int b)
            {
                int ra = Find(a), rb = Find(b);
                if (ra == rb) return;
                if (rank[ra] < rank[rb]) parent[ra] = rb;
                else if (rank[ra] > rank[rb]) parent[rb] = ra;
                else { parent[rb] = ra; rank[ra]++; }
            }
        }

        static int ExactOrient3dSign(in ExactPoint3 a, in ExactPoint3 b, in ExactPoint3 c, in ExactPoint3 d)
        {
            // sign(det([b-a, c-a, d-a])) over exact homogeneous points.
            BigInteger dx1 = b.X * a.W - a.X * b.W, dy1 = b.Y * a.W - a.Y * b.W, dz1 = b.Z * a.W - a.Z * b.W;
            BigInteger dx2 = c.X * a.W - a.X * c.W, dy2 = c.Y * a.W - a.Y * c.W, dz2 = c.Z * a.W - a.Z * c.W;
            BigInteger dx3 = d.X * a.W - a.X * d.W, dy3 = d.Y * a.W - a.Y * d.W, dz3 = d.Z * a.W - a.Z * d.W;
            BigInteger det = dx1 * (dy2 * dz3 - dz2 * dy3)
                           - dy1 * (dx2 * dz3 - dz2 * dx3)
                           + dz1 * (dx2 * dy3 - dy2 * dx3);
            int ws = a.W.Sign * b.W.Sign * c.W.Sign * d.W.Sign;
            return det.Sign * ws;
        }

        static int ExactHalfPlaneDotSign(in ExactPoint3 u, in ExactPoint3 v, in ExactPoint3 wRef, in ExactPoint3 w)
        {
            // sign(((v-u) x (wRef-u)) · ((v-u) x (w-u))) — positive iff w lies in same half-plane as wRef around edge u->v.
            // Positive denominators squared cancel, leaving exact integer sign (assuming u.W^2 * v.W^2 * wRef.W * w.W > 0).
            BigInteger ex = v.X * u.W - u.X * v.W, ey = v.Y * u.W - u.Y * v.W, ez = v.Z * u.W - u.Z * v.W;
            BigInteger r0x = wRef.X * u.W - u.X * wRef.W, r0y = wRef.Y * u.W - u.Y * wRef.W, r0z = wRef.Z * u.W - u.Z * wRef.W;
            BigInteger r1x = w.X * u.W - u.X * w.W, r1y = w.Y * u.W - u.Y * w.W, r1z = w.Z * u.W - u.Z * w.W;
            BigInteger n0x = ey * r0z - ez * r0y, n0y = ez * r0x - ex * r0z, n0z = ex * r0y - ey * r0x;
            BigInteger n1x = ey * r1z - ez * r1y, n1y = ez * r1x - ex * r1z, n1z = ex * r1y - ey * r1x;
            BigInteger dot = n0x * n1x + n0y * n1y + n0z * n1z;
            int ws = wRef.W.Sign * w.W.Sign;
            return dot.Sign * ws;
        }

        static void GetProjectedAxes(int dropAxis, out int u, out int v)
        {
            if (dropAxis == 0) { u = 1; v = 2; }
            else if (dropAxis == 1) { u = 2; v = 0; }
            else { u = 0; v = 1; }
        }

        static BigInteger Coord(in ExactPoint3 p, int axis) => axis == 0 ? p.X : (axis == 1 ? p.Y : p.Z);

        static void GetHomogCentroid2D(
            in ExactPoint3 a, in ExactPoint3 b, in ExactPoint3 c, int u, int v,
            out BigInteger cu, out BigInteger cv, out BigInteger cw)
        {
            BigInteger aw = a.W, bw = b.W, cw0 = c.W;
            BigInteger bwcw = bw * cw0, awcw = aw * cw0, awbw = aw * bw;
            cu = Coord(a, u) * bwcw + Coord(b, u) * awcw + Coord(c, u) * awbw;
            cv = Coord(a, v) * bwcw + Coord(b, v) * awcw + Coord(c, v) * awbw;
            cw = 3 * aw * bwcw;
            if (cw.Sign < 0) { cu = -cu; cv = -cv; cw = -cw; }
        }

        static int Orient2DHomog(
            BigInteger xu, BigInteger xv, BigInteger xw,
            BigInteger yu, BigInteger yv, BigInteger yw,
            BigInteger zu, BigInteger zv, BigInteger zw)
        {
            BigInteger dx1 = yu * xw - xu * yw;
            BigInteger dy1 = yv * xw - xv * yw;
            BigInteger dx2 = zu * xw - xu * zw;
            BigInteger dy2 = zv * xw - xv * zw;
            int sign = (dx1 * dy2 - dy1 * dx2).Sign;
            int ws = xw.Sign * yw.Sign * zw.Sign;
            return sign * ws;
        }

        static bool IsHomogPointInTri2D(
            BigInteger pu, BigInteger pv, BigInteger pw,
            in ExactPoint3 u0, in ExactPoint3 u1, in ExactPoint3 u2, int axU, int axV)
        {
            BigInteger x0 = Coord(u0, axU), y0 = Coord(u0, axV), w0 = u0.W;
            BigInteger x1 = Coord(u1, axU), y1 = Coord(u1, axV), w1 = u1.W;
            BigInteger x2 = Coord(u2, axU), y2 = Coord(u2, axV), w2 = u2.W;
            int s = Orient2DHomog(x0, y0, w0, x1, y1, w1, x2, y2, w2);
            if (s == 0) return false;
            if (Orient2DHomog(x0, y0, w0, x1, y1, w1, pu, pv, pw) * s < 0) return false;
            if (Orient2DHomog(x1, y1, w1, x2, y2, w2, pu, pv, pw) * s < 0) return false;
            if (Orient2DHomog(x2, y2, w2, x0, y0, w0, pu, pv, pw) * s < 0) return false;
            return true;
        }

        static double RayDistIgnoring(DMeshAABBTree3 tree, Vector3d origin, Vector3d dir, int ignoreTid, double fallback, double nudge)
        {
            Vector3d cur = origin + nudge * dir;
            double travelled = nudge;
            for (int iter = 0; iter < 4; ++iter) {
                int hit = tree.FindNearestHitTriangle(new Ray3d(cur, dir), fallback);
                if (hit == DMesh3.InvalidID)
                    return fallback;
                IntrRay3Triangle3 intr = MeshQueries.TriangleIntersection(tree.Mesh, hit, new Ray3d(cur, dir));
                double t = intr.RayParameter;
                if (hit != ignoreTid)
                    return travelled + Math.Max(0.0, t);
                double step = Math.Max(nudge, t + nudge);
                cur += step * dir;
                travelled += step;
            }
            return fallback;
        }

        static bool IsInMinkowskiSum(
            Vector3d x,
            DMeshAABBTree3 solidTree,
            DMeshAABBTree3 toolTree,
            Vector3d toolAnyV,
            List<Vector3d> solidCompVerts)
        {
            if (solidTree.TestIntersection(toolTree, v => x - v))
                return true;
            if (solidTree.IsInside(x - toolAnyV))
                return true;
            for (int i = 0; i < solidCompVerts.Count; ++i) {
                if (toolTree.IsInside(x - solidCompVerts[i]))
                    return true;
            }
            return false;
        }

        static double TriArea2(List<Vector3d> verts, Index3i f)
        {
            Vector3d a = verts[f.a], b = verts[f.b], c = verts[f.c];
            return (b - a).Cross(c - a).LengthSquared;
        }

        static void AddArrEdge(Dictionary<long, List<(int, int)>> map, int u, int v, int ti)
        {
            if (u == v) return;
            long key = UndirectedKey(u, v);
            if (!map.TryGetValue(key, out var lst)) { lst = new List<(int, int)>(2); map[key] = lst; }
            lst.Add((ti, u < v ? 1 : -1));
        }

        static void TryEnqueueCompat(
            Dictionary<long, List<(int triIdx, int dir)>> map,
            int u, int v, int cur, int pid, int[] patchOf, Queue<int> q)
        {
            long key = UndirectedKey(u, v);
            if (!map.TryGetValue(key, out var lst) || lst.Count != 2) return;
            if (lst[0].dir == lst[1].dir) return; // inconsistent orientation stops patch
            int other = lst[0].triIdx == cur ? lst[1].triIdx : lst[0].triIdx;
            if (patchOf[other] < 0) {
                patchOf[other] = pid;
                q.Enqueue(other);
            }
        }

        static bool InPositiveCone(Int3 n, Int3 n1, Int3 n2, Int3 d, int s)
        {
            int c1 = Int3.Dot(Int3.Cross(n1, n), d).Sign;
            int c2 = Int3.Dot(Int3.Cross(n, n2), d).Sign;
            return (c1 == 0 || c1 == s) && (c2 == 0 || c2 == s);
        }

        static List<Int3> ExactConvexHull2D(List<Int3> pts, Int3 normal)
        {
            BigInteger ax = BigInteger.Abs(normal.X), ay = BigInteger.Abs(normal.Y), az = BigInteger.Abs(normal.Z);
            int u, v, sign;
            if (ax >= ay && ax >= az) { u = 1; v = 2; sign = normal.X.Sign; }
            else if (ay >= az) { u = 2; v = 0; sign = normal.Y.Sign; }
            else { u = 0; v = 1; sign = normal.Z.Sign; }

            var sorted = new List<Int3>(pts);
            sorted.Sort((a, b) => {
                int c = a[u].CompareTo(b[u]);
                if (c != 0) return c;
                c = a[v].CompareTo(b[v]);
                return c != 0 ? c : a.CompareTo(b);
            });
            var uniq = new List<Int3>(sorted.Count);
            for (int i = 0; i < sorted.Count; ++i) {
                if (i == 0 || sorted[i][u] != sorted[i - 1][u] || sorted[i][v] != sorted[i - 1][v])
                    uniq.Add(sorted[i]);
            }
            if (uniq.Count <= 2) return uniq;

            BigInteger Cross2(Int3 o, Int3 a, Int3 b)
                => (a[u] - o[u]) * (b[v] - o[v]) - (a[v] - o[v]) * (b[u] - o[u]);

            var lower = new List<Int3>();
            foreach (Int3 p in uniq) {
                while (lower.Count >= 2 && Cross2(lower[^2], lower[^1], p) <= 0)
                    lower.RemoveAt(lower.Count - 1);
                lower.Add(p);
            }
            var upper = new List<Int3>();
            for (int i = uniq.Count - 1; i >= 0; --i) {
                Int3 p = uniq[i];
                while (upper.Count >= 2 && Cross2(upper[^2], upper[^1], p) <= 0)
                    upper.RemoveAt(upper.Count - 1);
                upper.Add(p);
            }
            lower.RemoveAt(lower.Count - 1);
            upper.RemoveAt(upper.Count - 1);
            lower.AddRange(upper);
            if (sign < 0) lower.Reverse();
            return lower;
        }

        static void AddNeighbor(HashSet<int>[] adj, int a, int b) { adj[a].Add(b); adj[b].Add(a); }

        static void AddEdgeAdj(Dictionary<long, List<(int opp, Int3 n, int dir)>> map, int u, int v, int opp, Int3 n)
        {
            long ek = UndirectedKey(u, v);
            if (!map.TryGetValue(ek, out var lst)) { lst = new List<(int, Int3, int)>(2); map[ek] = lst; }
            lst.Add((opp, n, u < v ? 1 : -1));
        }

        static long UndirectedKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

        static void UpdateMinExp(DMesh3 m, ref int eMin)
        {
            foreach (int vid in m.VertexIndices()) {
                Vector3d v = m.GetVertex(vid);
                CheckExp(v.x, ref eMin); CheckExp(v.y, ref eMin); CheckExp(v.z, ref eMin);
            }
        }
        static void UpdateMinExp(Vector3d[] vs, ref int eMin)
        {
            for (int i = 0; i < vs.Length; ++i) {
                CheckExp(vs[i].x, ref eMin); CheckExp(vs[i].y, ref eMin); CheckExp(vs[i].z, ref eMin);
            }
        }
        static void CheckExp(double x, ref int eMin)
        {
            if (x == 0.0) return;
            ExactPoint3.Decompose(x, out _, out int e);
            if (e < eMin) eMin = e;
        }
        static Int3 ToGridInt(Vector3d v, int eMin) => new Int3(ToInt(v.x, eMin), ToInt(v.y, eMin), ToInt(v.z, eMin));
        static BigInteger ToInt(double x, int eMin)
        {
            if (x == 0.0) return BigInteger.Zero;
            ExactPoint3.Decompose(x, out BigInteger m, out int e);
            return m << (e - eMin);
        }

        static double ComputeMaxSupportError(DMesh3 a, DMesh3 b, DMesh3 res)
        {
            double maxErr = 0.0;
            double goldenAngle = Math.PI * (3.0 - Math.Sqrt(5.0));
            for (int i = 0; i < 64; ++i) {
                double y = 1.0 - (2.0 * i + 1.0) / 64.0;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - y * y));
                double theta = goldenAngle * i;
                var u = new Vector3d(Math.Cos(theta) * r, y, Math.Sin(theta) * r).Normalized;
                double ha = MaxDot(a, u), hb = MaxDot(b, u), hr = MaxDot(res, u);
                double err = Math.Abs(hr - (ha + hb));
                if (err > maxErr) maxErr = err;
            }
            return maxErr;
        }

        static double MaxDot(DMesh3 m, Vector3d u)
        {
            double best = double.NegativeInfinity;
            foreach (int vid in m.VertexIndices()) {
                double d = u.Dot(m.GetVertex(vid));
                if (d > best) best = d;
            }
            return best;
        }

        static void VerifyMembership(
            DMeshAABBTree3 solidTree, DMeshAABBTree3 toolTree, Vector3d toolAnyV, List<Vector3d> solidCompVerts,
            DMesh3 res, double skipBand, int seed, int count, out int checkedCount, out int mismatches)
        {
            checkedCount = 0;
            mismatches = 0;
            var resTree = new DMeshAABBTree3(res, true);
            AxisAlignedBox3d rb = res.GetBounds();
            Vector3d pad = 0.1 * rb.Diagonal;
            var rng = new Random(seed);
            for (int i = 0; i < count; ++i) {
                var x = new Vector3d(
                    rb.Min.x - pad.x + rng.NextDouble() * (rb.Width + 2 * pad.x),
                    rb.Min.y - pad.y + rng.NextDouble() * (rb.Height + 2 * pad.y),
                    rb.Min.z - pad.z + rng.NextDouble() * (rb.Depth + 2 * pad.z));
                resTree.FindNearestTriangle(x, out double d2);
                if (Math.Sqrt(d2) <= skipBand) continue;
                checkedCount++;
                bool inRes = resTree.IsInside(x);
                bool hit = IsInMinkowskiSum(x, solidTree, toolTree, toolAnyV, solidCompVerts);
                if (inRes != hit) mismatches++;
            }
        }

        static DMesh3 BuildTool(DMesh3 part, string kind, double relScale)
        {
            double diag = part.GetBounds().Diagonal.Length;
            double r = 0.5 * relScale * diag;
            if (kind == "cube")
                return MakeBox(new Vector3d(-r, -r, -r), new Vector3d(r, r, r));
            if (kind == "tet") {
                var m = new DMesh3();
                int i0 = m.AppendVertex(new Vector3d(r, r, r));
                int i1 = m.AppendVertex(new Vector3d(r, -r, -r));
                int i2 = m.AppendVertex(new Vector3d(-r, r, -r));
                int i3 = m.AppendVertex(new Vector3d(-r, -r, r));
                Vector3d a = m.GetVertex(i0), b = m.GetVertex(i1), c = m.GetVertex(i2), d = m.GetVertex(i3);
                if (ExactPredicates.Orient3d(a, b, c, d) > 0) { int t = i1; i1 = i2; i2 = t; }
                m.AppendTriangle(i0, i1, i2);
                m.AppendTriangle(i0, i3, i1);
                m.AppendTriangle(i1, i3, i2);
                m.AppendTriangle(i2, i3, i0);
                return m;
            }
            double phi = (1.0 + Math.Sqrt(5.0)) * 0.5;
            double norm = r / Math.Sqrt(1.0 + phi * phi);
            var ico = new DMesh3();
            double[,] raw = {
                {-1, phi, 0}, {1, phi, 0}, {-1, -phi, 0}, {1, -phi, 0},
                {0, -1, phi}, {0, 1, phi}, {0, -1, -phi}, {0, 1, -phi},
                {phi, 0, -1}, {phi, 0, 1}, {-phi, 0, -1}, {-phi, 0, 1}
            };
            for (int i = 0; i < 12; ++i)
                ico.AppendVertex(new Vector3d(raw[i, 0] * norm, raw[i, 1] * norm, raw[i, 2] * norm));
            int[,] faces = {
                {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
                {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
                {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
                {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}
            };
            for (int i = 0; i < 20; ++i)
                ico.AppendTriangle(faces[i, 0], faces[i, 1], faces[i, 2]);
            if (MeshMeasurements.VolumeArea(ico, ico.TriangleIndices(), ico.GetVertex).x < 0)
                ico.ReverseOrientation();
            return ico;
        }

        static DMesh3 MakeBox(Vector3d min, Vector3d max)
        {
            Vector3d center = 0.5 * (min + max);
            Vector3d extents = 0.5 * (max - min);
            return new GridBox3Generator { Box = new Box3d(center, extents), EdgeVertices = 1 }.Generate().MakeDMesh();
        }

        static DMesh3 MakeLShape()
        {
            var a = MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 1, 1));
            var b = MakeBox(new Vector3d(0, 1, 0), new Vector3d(1, 2, 1));
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { StrictRounding = true };
            op.Compute();
            return op.Result;
        }

        static DMesh3 MakeHollowBox(Vector3d outerMin, Vector3d outerMax, Vector3d innerMin, Vector3d innerMax)
        {
            DMesh3 outer = MakeBox(outerMin, outerMax);
            DMesh3 inner = MakeBox(innerMin, innerMax);
            inner.ReverseOrientation();
            MeshEditor.Append(outer, inner);
            return outer;
        }

        static Options ParseArgs(string[] args)
        {
            var opt = new Options();
            for (int i = 0; i < args.Length; ++i) {
                string a = args[i];
                if (a == "--dir" && i + 1 < args.Length) opt.Dir = args[++i];
                else if (a == "--files" && i + 1 < args.Length) opt.Files = args[++i];
                else if (a == "--tool" && i + 1 < args.Length) opt.Tool = args[++i];
                else if (a == "--scale" && i + 1 < args.Length) opt.Scale = double.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--max-tris" && i + 1 < args.Length) opt.MaxTris = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--timeout-sec" && i + 1 < args.Length) opt.TimeoutSec = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (a == "--canaries-only") opt.CanariesOnly = true;
                else if (a == "--repair-open") opt.RepairOpen = true;
            }
            return opt;
        }
    }
}
