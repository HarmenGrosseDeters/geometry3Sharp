using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;
using HexMeshSpike;

namespace VolumetricUntanglerBenchmark
{
    static class RunnerSingleMesh
    {
        const double UntangleTimeoutSeconds = 30.0;
        const int InvarianceMinHexes = 500;

        public const string RunnerCsvHeader =
            "track,dataset,name,hexes,free_vtx,bquads,status,fail_class,init_invalid,final_invalid," +
            "stages,sweeps,untangle_s,prep_s,min_sj,oracle_ok,boundary_exact,pow2_exact,par_exact," +
            "inv_on_bnd,inv_interior,inv_with_2d_fold,folded_bquads,edge_folded_bquads,cad_flip_bquads,reflex_bquads,collapsed_bquads,note";

        static readonly int[][] LocalHexFaces = {
            new[] { 0, 3, 2, 1 },
            new[] { 4, 5, 6, 7 },
            new[] { 0, 1, 5, 4 },
            new[] { 1, 2, 6, 5 },
            new[] { 2, 3, 7, 6 },
            new[] { 3, 0, 4, 7 }
        };

        static readonly int[][] LocalHexEdges = {
            new[] { 0, 1 }, new[] { 1, 2 }, new[] { 2, 3 }, new[] { 3, 0 },
            new[] { 4, 5 }, new[] { 5, 6 }, new[] { 6, 7 }, new[] { 7, 4 },
            new[] { 0, 4 }, new[] { 1, 5 }, new[] { 2, 6 }, new[] { 3, 7 }
        };

        readonly struct QuadKey : IEquatable<QuadKey>
        {
            public readonly int A, B, C, D;
            public QuadKey(int a, int b, int c, int d)
            {
                int[] arr = { a, b, c, d };
                Array.Sort(arr);
                A = arr[0]; B = arr[1]; C = arr[2]; D = arr[3];
            }
            public bool Equals(QuadKey o) => A == o.A && B == o.B && C == o.C && D == o.D;
            public override bool Equals(object o) => o is QuadKey q && Equals(q);
            public override int GetHashCode() => HashCode.Combine(A, B, C, D);
        }

        readonly struct UndirectedEdgeKey : IEquatable<UndirectedEdgeKey>
        {
            public readonly int A, B;
            public UndirectedEdgeKey(int a, int b)
            {
                if (a <= b) { A = a; B = b; }
                else { A = b; B = a; }
            }
            public bool Equals(UndirectedEdgeKey o) => A == o.A && B == o.B;
            public override bool Equals(object o) => o is UndirectedEdgeKey e && Equals(e);
            public override int GetHashCode() => HashCode.Combine(A, B);
        }

        static string CsvEsc(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            s = s.Replace("\r", " ").Replace("\n", " ");
            if (s.Contains(',') || s.Contains('"')) return "\"" + s.Replace("\"", "\"\"") + "\"";
            return s;
        }

        static StreamWriter OpenCsvAppendOrCreate(string path)
        {
            if (string.IsNullOrEmpty(path)) return null;
            string dir = Path.GetDirectoryName(path);
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            bool needHeader = !File.Exists(path) || new FileInfo(path).Length == 0;
            var w = new StreamWriter(path, append: !needHeader);
            if (needHeader) {
                w.WriteLine(RunnerCsvHeader);
                w.Flush();
            }
            return w;
        }

        static StreamWriter OpenCsvOverwrite(string path)
        {
            if (string.IsNullOrEmpty(path)) return null;
            string dir = Path.GetDirectoryName(path);
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            var w = new StreamWriter(path, append: false);
            w.WriteLine(RunnerCsvHeader);
            w.Flush();
            return w;
        }

        static void WriteRow(
            StreamWriter w, string track, string dataset, string name,
            int hexes, int freeVtx, int bquads, string status, string failClass,
            int initInv, int finalInv, int stages, int sweeps,
            double untangleS, double prepS, string minSj,
            bool oracleOk, bool bndExact, string pow2Exact, string parExact,
            int invOnBnd, int invInterior, int invWith2dFold,
            int foldedBQuads, int edgeFoldedBQuads, int cadFlipBQuads, int reflexBQuads, int collapsedBQuads,
            string note)
        {
            if (w == null) return;
            w.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "{0},{1},{2},{3},{4},{5},{6},{7},{8},{9},{10},{11},{12:F4},{13:F4},{14},{15},{16},{17},{18},{19},{20},{21},{22},{23},{24},{25},{26},{27}",
                CsvEsc(track), CsvEsc(dataset), CsvEsc(name), hexes, freeVtx, bquads,
                CsvEsc(status), CsvEsc(failClass), initInv, finalInv,
                stages, sweeps, untangleS, prepS, minSj,
                oracleOk, bndExact, CsvEsc(pow2Exact), CsvEsc(parExact),
                invOnBnd, invInterior, invWith2dFold,
                foldedBQuads, edgeFoldedBQuads, cadFlipBQuads, reflexBQuads, collapsedBQuads,
                CsvEsc(note)));
            w.Flush();
        }

        static Vector3d RandomUnitVector(Random rng)
        {
            while (true) {
                double z = rng.NextDouble() * 2.0 - 1.0;
                double phi = rng.NextDouble() * 2.0 * Math.PI;
                double r = Math.Sqrt(Math.Max(0.0, 1.0 - z * z));
                var v = new Vector3d(r * Math.Cos(phi), r * Math.Sin(phi), z);
                if (v.LengthSquared > 0.25) return v;
            }
        }

        static bool VerifyPinnedBoundaryExact(IReadOnlyList<Vector3d> orig, IReadOnlyList<Vector3d> outV, bool[] isBnd)
        {
            if (outV == null || outV.Count != orig.Count) return false;
            for (int i = 0; i < orig.Count; i++) {
                if (isBnd[i]) {
                    if (BitConverter.DoubleToInt64Bits(orig[i].x) != BitConverter.DoubleToInt64Bits(outV[i].x) ||
                        BitConverter.DoubleToInt64Bits(orig[i].y) != BitConverter.DoubleToInt64Bits(outV[i].y) ||
                        BitConverter.DoubleToInt64Bits(orig[i].z) != BitConverter.DoubleToInt64Bits(outV[i].z))
                        return false;
                }
            }
            return true;
        }

        static bool CheckBitIdentical(IReadOnlyList<Vector3d> a, IReadOnlyList<Vector3d> b, int scaleBackExp = 0)
        {
            if (a == null || b == null || a.Count != b.Count) return false;
            for (int i = 0; i < a.Count; i++) {
                double bx = scaleBackExp == 0 ? b[i].x : Math.ScaleB(b[i].x, scaleBackExp);
                double by = scaleBackExp == 0 ? b[i].y : Math.ScaleB(b[i].y, scaleBackExp);
                double bz = scaleBackExp == 0 ? b[i].z : Math.ScaleB(b[i].z, scaleBackExp);
                if (BitConverter.DoubleToInt64Bits(a[i].x) != BitConverter.DoubleToInt64Bits(bx) ||
                    BitConverter.DoubleToInt64Bits(a[i].y) != BitConverter.DoubleToInt64Bits(by) ||
                    BitConverter.DoubleToInt64Bits(a[i].z) != BitConverter.DoubleToInt64Bits(bz))
                    return false;
            }
            return true;
        }

        sealed class MeshTopologyInfo
        {
            public bool[] IsBoundaryVtx;
            public List<int> FreeVertices;
            public double[] MinEdge;
            public List<(int[] q, int hid)> BoundaryQuads;
            public List<int>[] VtxBoundaryQuads;
        }

        static MeshTopologyInfo AnalyzeHexTopology(IReadOnlyList<Vector3d> verts, IReadOnlyList<int[]> hexes)
        {
            int nv = verts.Count;
            var faceMap = new Dictionary<QuadKey, (int count, int[] q, int hid)>(hexes.Count * 6);
            var minEdge = new double[nv];
            Array.Fill(minEdge, double.MaxValue);

            for (int hid = 0; hid < hexes.Count; hid++) {
                int[] h = hexes[hid];
                for (int f = 0; f < 6; f++) {
                    int[] lf = LocalHexFaces[f];
                    var q = new[] { h[lf[0]], h[lf[1]], h[lf[2]], h[lf[3]] };
                    var qk = new QuadKey(q[0], q[1], q[2], q[3]);
                    if (faceMap.TryGetValue(qk, out var cur))
                        faceMap[qk] = (cur.count + 1, cur.q, cur.hid);
                    else
                        faceMap[qk] = (1, q, hid);
                }
                for (int e = 0; e < 12; e++) {
                    int a = h[LocalHexEdges[e][0]], b = h[LocalHexEdges[e][1]];
                    double len = (verts[b] - verts[a]).Length;
                    if (len > 0) {
                        if (len < minEdge[a]) minEdge[a] = len;
                        if (len < minEdge[b]) minEdge[b] = len;
                    }
                }
            }

            var isBnd = new bool[nv];
            var bQuads = new List<(int[] q, int hid)>();
            var vtxBQuads = new List<int>[nv];
            foreach (var kv in faceMap) {
                if (kv.Value.count != 1) continue;
                int qi = bQuads.Count;
                var q = kv.Value.q;
                bQuads.Add((q, kv.Value.hid));
                for (int k = 0; k < 4; k++) {
                    int u = q[k];
                    isBnd[u] = true;
                    (vtxBQuads[u] ??= new List<int>(4)).Add(qi);
                }
            }

            var freeV = new List<int>();
            for (int i = 0; i < nv; i++)
                if (!isBnd[i]) freeV.Add(i);

            return new MeshTopologyInfo {
                IsBoundaryVtx = isBnd,
                FreeVertices = freeV,
                MinEdge = minEdge,
                BoundaryQuads = bQuads,
                VtxBoundaryQuads = vtxBQuads
            };
        }

        sealed class BoundaryFoldDiag
        {
            public bool[] QuadFolded;
            public bool[] QuadEdgeFolded;
            public int TotalFoldedQuads;
            public int TotalEdgeFoldedQuads;
            public int TotalCadFlipQuads;
            public int TotalReflexQuads;
            public int TotalCollapsedQuads;
            public int InvOnBnd;
            public int InvInterior;
            public int InvWith2dFold;
        }

        static Vector3d NearestTriNormal(DMeshAABBTree3 tree, in Vector3d p, out Vector3d closest)
        {
            closest = p;
            int tid = tree.FindNearestTriangle(p, out _);
            if (tid == DMesh3.InvalidID) return Vector3d.Zero;
            Vector3d v0 = default, v1 = default, v2 = default;
            tree.Mesh.GetTriVertices(tid, ref v0, ref v1, ref v2);
            closest = new DistPoint3Triangle3(p, new Triangle3d(v0, v1, v2)).Compute().TriangleClosest;
            Vector3d n = (v1 - v0).Cross(v2 - v0);
            double nl = n.Length;
            return nl > 0 ? n / nl : Vector3d.Zero;
        }

        static BoundaryFoldDiag AnalyzeBoundaryFolds(
            IReadOnlyList<Vector3d> verts,
            IReadOnlyList<int[]> hexes,
            MeshTopologyInfo topo,
            DMeshAABBTree3 targetTree,
            Vector3d[] vtxTriNormal,
            double diag,
            bool inspectInvalidHexes)
        {
            int nq = topo.BoundaryQuads.Count;
            var d = new BoundaryFoldDiag {
                QuadFolded = new bool[nq],
                QuadEdgeFolded = new bool[nq]
            };

            if (targetTree == null || nq == 0) return d;

            var qNormal = new Vector3d[nq];
            var qCadNormal = new Vector3d[nq];
            var qAreaOk = new bool[nq];
            double minEdgeThresh = 1e-12 * diag;
            double minAreaThresh = 1e-24 * diag * diag;
            var edgeToQuads = new Dictionary<UndirectedEdgeKey, List<int>>(nq * 2);

            for (int qi = 0; qi < nq; qi++) {
                var q = topo.BoundaryQuads[qi].q;
                Vector3d p0 = verts[q[0]], p1 = verts[q[1]], p2 = verts[q[2]], p3 = verts[q[3]];
                Vector3d[] pts = { p0, p1, p2, p3 };

                double minE = double.MaxValue;
                for (int k = 0; k < 4; k++) {
                    double len = (pts[(k + 1) & 3] - pts[k]).Length;
                    if (len < minE) minE = len;
                    var ek = new UndirectedEdgeKey(q[k], q[(k + 1) & 3]);
                    if (!edgeToQuads.TryGetValue(ek, out var el)) edgeToQuads[ek] = el = new List<int>(2);
                    el.Add(qi);
                }

                Vector3d aq = 0.5 * ((p1 - p0).Cross(p2 - p0) + (p2 - p0).Cross(p3 - p0));
                double area = aq.Length;
                bool collapsed = (minE <= minEdgeThresh) || (area <= minAreaThresh);
                Vector3d nqVec = area > 0 ? aq / area : Vector3d.Zero;
                qNormal[qi] = nqVec;
                qAreaOk[qi] = area > minAreaThresh;

                Vector3d centroid = 0.25 * (p0 + p1 + p2 + p3);
                Vector3d nCad = NearestTriNormal(targetTree, centroid, out _);
                qCadNormal[qi] = nCad;

                Vector3d nVtx = Vector3d.Zero;
                if (vtxTriNormal != null)
                    nVtx = vtxTriNormal[q[0]] + vtxTriNormal[q[1]] + vtxTriNormal[q[2]] + vtxTriNormal[q[3]];

                bool cadFlip = false;
                if (nCad.LengthSquared > 0) {
                    bool flipCad = aq.Dot(nCad) <= 0;
                    bool flipVtx = (nVtx.LengthSquared == 0) || (aq.Dot(nVtx) <= 0);
                    cadFlip = flipCad && flipVtx;
                }

                bool reflex = false;
                if (area > minAreaThresh) {
                    for (int k = 0; k < 4; k++) {
                        Vector3d ck = (pts[(k + 1) & 3] - pts[k]).Cross(pts[(k + 3) & 3] - pts[k]);
                        if (ck.Dot(nqVec) <= 0) { reflex = true; break; }
                    }
                }

                if (collapsed) d.TotalCollapsedQuads++;
                if (cadFlip) d.TotalCadFlipQuads++;
                if (reflex) d.TotalReflexQuads++;
                if (collapsed || cadFlip || reflex) d.QuadFolded[qi] = true;
            }

            foreach (var kv in edgeToQuads) {
                if (kv.Value.Count != 2) continue;
                int q1 = kv.Value[0], q2 = kv.Value[1];
                if (!qAreaOk[q1] || !qAreaOk[q2]) continue;
                if (qCadNormal[q1].LengthSquared == 0 || qCadNormal[q2].LengthSquared == 0) continue;
                if (qCadNormal[q1].Dot(qCadNormal[q2]) > 0.5 && qNormal[q1].Dot(qNormal[q2]) < -0.966) {
                    d.QuadEdgeFolded[q1] = true;
                    d.QuadEdgeFolded[q2] = true;
                    d.QuadFolded[q1] = true;
                    d.QuadFolded[q2] = true;
                }
            }

            for (int qi = 0; qi < nq; qi++) {
                if (d.QuadEdgeFolded[qi]) d.TotalEdgeFoldedQuads++;
                if (d.QuadFolded[qi]) d.TotalFoldedQuads++;
            }

            if (inspectInvalidHexes) {
                for (int hid = 0; hid < hexes.Count; hid++) {
                    int[] h = hexes[hid];
                    Vector3d p0 = verts[h[0]], p1 = verts[h[1]], p2 = verts[h[2]], p3 = verts[h[3]];
                    Vector3d p4 = verts[h[4]], p5 = verts[h[5]], p6 = verts[h[6]], p7 = verts[h[7]];
                    bool valid = HexMeshQuality.IsHexValid(p0, p1, p2, p3, p4, p5, p6, p7, out _);
                    double vol = HexMeshQuality.HexVolume(p0, p1, p2, p3, p4, p5, p6, p7);
                    if (valid && vol > 0.0) continue;

                    bool touchesBnd = false;
                    bool touches2dFold = false;
                    for (int k = 0; k < 8; k++) {
                        int v = h[k];
                        if (!topo.IsBoundaryVtx[v]) continue;
                        touchesBnd = true;
                        var vqs = topo.VtxBoundaryQuads[v];
                        if (vqs != null) {
                            for (int i = 0; i < vqs.Count; i++) {
                                if (d.QuadFolded[vqs[i]]) { touches2dFold = true; break; }
                            }
                        }
                        if (touches2dFold) break;
                    }
                    if (touchesBnd) d.InvOnBnd++;
                    else d.InvInterior++;
                    if (touches2dFold) d.InvWith2dFold++;
                }
            }

            return d;
        }

        static (string pow2Exact, string parExact) CheckInvariance(
            IReadOnlyList<Vector3d> inputVerts, IReadOnlyList<int[]> hexes, Vector3d[] baselineOut)
        {
            var smallVerts = new Vector3d[inputVerts.Count];
            var largeVerts = new Vector3d[inputVerts.Count];
            for (int i = 0; i < inputVerts.Count; i++) {
                Vector3d p = inputVerts[i];
                smallVerts[i] = new Vector3d(Math.ScaleB(p.x, -10), Math.ScaleB(p.y, -10), Math.ScaleB(p.z, -10));
                largeVerts[i] = new Vector3d(Math.ScaleB(p.x, 10), Math.ScaleB(p.y, 10), Math.ScaleB(p.z, 10));
            }

            var sw = Stopwatch.StartNew();
            var rSmall = new VolumetricMeshUntangler(smallVerts, hexes) {
                EnableParallel = true,
                CancelF = () => sw.Elapsed.TotalSeconds >= UntangleTimeoutSeconds
            }.Compute();

            sw.Restart();
            var rLarge = new VolumetricMeshUntangler(largeVerts, hexes) {
                EnableParallel = true,
                CancelF = () => sw.Elapsed.TotalSeconds >= UntangleTimeoutSeconds
            }.Compute();

            bool pow2Ok = rSmall.Status == VolumetricUntangleStatus.Success &&
                          rLarge.Status == VolumetricUntangleStatus.Success &&
                          CheckBitIdentical(baselineOut, rSmall.Vertices, 10) &&
                          CheckBitIdentical(baselineOut, rLarge.Vertices, -10);

            sw.Restart();
            var rSerial = new VolumetricMeshUntangler(inputVerts, hexes) {
                EnableParallel = false,
                CancelF = () => sw.Elapsed.TotalSeconds >= UntangleTimeoutSeconds
            }.Compute();

            bool parOk = rSerial.Status == VolumetricUntangleStatus.Success &&
                         CheckBitIdentical(baselineOut, rSerial.Vertices, 0);

            return (pow2Ok ? "true" : "false", parOk ? "true" : "false");
        }

        static (bool oracleOk, bool silentOrDrift, bool invOk, VolumetricUntangleResult res, string failClass, string note) RunAndClassify(
            StreamWriter w, string track, string dataset, string name,
            IReadOnlyList<Vector3d> inputVerts, List<int[]> hexes, MeshTopologyInfo topo,
            DMeshAABBTree3 targetTree, Vector3d[] vtxTriNormal, double diag, double prepS,
            bool testInvariance, bool requireInitialInvalid = false, double requireMinSJ = 0.0,
            bool requireZeroStages = false, string extraNote = null, bool relaxProbe = false)
        {
            var sw = Stopwatch.StartNew();
            VolumetricUntangleResult res;
            string excMsg = null;
            try {
                var untangler = new VolumetricMeshUntangler(inputVerts, hexes) {
                    MaxStages = 16,
                    SweepsPerStage = 6,
                    PolishSweeps = 4,
                    ShapeWeight = 0.85,
                    EnableParallel = true,
                    CancelF = () => sw.Elapsed.TotalSeconds >= UntangleTimeoutSeconds
                };
                res = untangler.Compute();
            } catch (Exception ex) {
                res = null;
                excMsg = ex.GetType().Name + ": " + ex.Message;
            }
            sw.Stop();

            if (res == null) {
                WriteRow(w, track, dataset, name, hexes.Count, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                    "Exception", "E_Other", 0, 0, 0, 0, sw.Elapsed.TotalSeconds, prepS, "",
                    false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, excMsg ?? "exception");
                return (false, true, true, null, "E_Other", excMsg);
            }

            bool bndExact = res.Vertices != null && VerifyPinnedBoundaryExact(inputVerts, res.Vertices, topo.IsBoundaryVtx);
            string oracleReason = res.Vertices != null ? HexMeshQuality.NotValidReason(res.Vertices, hexes) : "null output vertices";
            bool oracleOk = (res.Status == VolumetricUntangleStatus.Success && res.FinalInvalidElements == 0 &&
                             oracleReason == null && res.MinScaledJacobian > 0.0 && bndExact);

            string note = res.Error ?? "";
            string failClass = "NONE";
            bool silentOrDrift = false;

            if (!oracleOk) {
                if (res.Status == VolumetricUntangleStatus.Cancelled) {
                    failClass = "T_Timeout";
                } else if (res.Status == VolumetricUntangleStatus.NonFiniteResult ||
                           res.Status == VolumetricUntangleStatus.InvalidInput ||
                           !bndExact) {
                    failClass = "E_Other";
                    if (!bndExact) { note = "BOUNDARY_DRIFT; " + note; silentOrDrift = true; }
                } else if (res.Status == VolumetricUntangleStatus.Success && res.FinalInvalidElements == 0) {
                    if (oracleReason != null && oracleReason.Contains("non-positive volume")) {
                        failClass = "V_5TetVolMismatch";
                        note = oracleReason;
                    } else {
                        failClass = "E_Other";
                        note = "SILENT_ORACLE_FAIL: " + (oracleReason ?? $"minSJ={res.MinScaledJacobian}");
                        silentOrDrift = true;
                    }
                } else {
                    note = oracleReason ?? note;
                }
            }

            BoundaryFoldDiag fd = null;
            if (targetTree != null) {
                bool needInvalidInspect = (!oracleOk && failClass == "NONE");
                fd = AnalyzeBoundaryFolds(res.Vertices ?? inputVerts, hexes, topo, targetTree, vtxTriNormal, diag, needInvalidInspect);
            } else if (!oracleOk && failClass == "NONE") {
                fd = new BoundaryFoldDiag();
                var vs = res.Vertices ?? inputVerts;
                for (int hid = 0; hid < hexes.Count; hid++) {
                    int[] h = hexes[hid];
                    bool valid = HexMeshQuality.IsHexValid(vs[h[0]], vs[h[1]], vs[h[2]], vs[h[3]], vs[h[4]], vs[h[5]], vs[h[6]], vs[h[7]], out _);
                    double vol = HexMeshQuality.HexVolume(vs[h[0]], vs[h[1]], vs[h[2]], vs[h[3]], vs[h[4]], vs[h[5]], vs[h[6]], vs[h[7]]);
                    if (!valid || !(vol > 0.0)) {
                        bool onBnd = false;
                        for (int k = 0; k < 8; k++) if (topo.IsBoundaryVtx[h[k]]) { onBnd = true; break; }
                        if (onBnd) fd.InvOnBnd++;
                        else fd.InvInterior++;
                    }
                }
            }

            if (!oracleOk && failClass == "NONE") {
                if (fd != null && fd.InvWith2dFold > 0) failClass = "Q_2D_QuadFold";
                else if (fd != null && fd.InvOnBnd > 0) failClass = "Q_BndPinLock";
                else if (fd != null && fd.InvInterior > 0) failClass = "C_3DInteriorConv";
                else failClass = "E_Other";
            }

            bool expectOk = oracleOk;
            if (requireInitialInvalid && res.InitialInvalidElements <= 0) expectOk = false;
            if (requireMinSJ > 0.0 && res.MinScaledJacobian < requireMinSJ) expectOk = false;
            if (requireZeroStages && res.StagesUsed != 0) expectOk = false;

            string pow2Exact = "";
            string parExact = "";
            bool invOk = true;
            if (testInvariance && res.Status == VolumetricUntangleStatus.Success && res.Vertices != null) {
                (pow2Exact, parExact) = CheckInvariance(inputVerts, hexes, res.Vertices);
                invOk = (pow2Exact == "true" && parExact == "true");
                if (!invOk) note = $"inv_fail(pow2={pow2Exact},par={parExact}); " + note;
            }

            if (!oracleOk && relaxProbe && res.Vertices != null && res.Status == VolumetricUntangleStatus.InvertedElements && hexes.Count <= 60000) {
                try { note = RelaxProbe(inputVerts, res.Vertices, hexes, topo, note); }
                catch (Exception ex) { note += "; relax_exc=" + ex.GetType().Name; }
            }
            if (!string.IsNullOrEmpty(extraNote)) note = extraNote + "; " + note;

            string minSjStr = double.IsFinite(res.MinScaledJacobian)
                ? res.MinScaledJacobian.ToString("F6", CultureInfo.InvariantCulture)
                : res.MinScaledJacobian.ToString(CultureInfo.InvariantCulture);

            WriteRow(w, track, dataset, name, hexes.Count, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                res.Status.ToString(), failClass,
                res.InitialInvalidElements, res.FinalInvalidElements,
                res.StagesUsed, res.SweepsUsed, sw.Elapsed.TotalSeconds, prepS, minSjStr,
                oracleOk, bndExact, pow2Exact, parExact,
                fd?.InvOnBnd ?? 0, fd?.InvInterior ?? 0, fd?.InvWith2dFold ?? 0,
                fd?.TotalFoldedQuads ?? 0, fd?.TotalEdgeFoldedQuads ?? 0,
                fd?.TotalCadFlipQuads ?? 0, fd?.TotalReflexQuads ?? 0, fd?.TotalCollapsedQuads ?? 0,
                note);

            return (expectOk, silentOrDrift, invOk, res, failClass, note);
        }


        // REVIEW PROBE (not part of the lane): is "boundary-pinned infeasible" actually true?
        // inv8 = invalid hexes whose 8 vertices are all pinned (the only hexes that are provably infeasible with a fixed boundary).
        // relax = free the boundary vertices of (invalid hexes + hexes sharing a vertex with them), rerun the same untangler.
        static string RelaxProbe(IReadOnlyList<Vector3d> inputVerts, IReadOnlyList<Vector3d> outVerts, List<int[]> hexes, MeshTopologyInfo topo, string note)
        {
            int nh = hexes.Count;
            var bad = new bool[nh];
            int nBad = 0, inv8 = 0, inv7p = 0, invFreeCnt0 = 0;
            for (int hid = 0; hid < nh; hid++) {
                int[] h = hexes[hid];
                bool valid = HexMeshQuality.IsHexValid(outVerts[h[0]], outVerts[h[1]], outVerts[h[2]], outVerts[h[3]], outVerts[h[4]], outVerts[h[5]], outVerts[h[6]], outVerts[h[7]], out _);
                double vol = HexMeshQuality.HexVolume(outVerts[h[0]], outVerts[h[1]], outVerts[h[2]], outVerts[h[3]], outVerts[h[4]], outVerts[h[5]], outVerts[h[6]], outVerts[h[7]]);
                if (valid && vol > 0.0) continue;
                bad[hid] = true; nBad++;
                int nb = 0;
                for (int k = 0; k < 8; k++) if (topo.IsBoundaryVtx[h[k]]) nb++;
                if (nb == 8) inv8++;
                if (nb >= 7) inv7p++;
                if (nb == 0) invFreeCnt0++;
            }
            var badVtx = new bool[outVerts.Count];
            for (int hid = 0; hid < nh; hid++) if (bad[hid]) foreach (int v in hexes[hid]) badVtx[v] = true;
            var freed = new bool[outVerts.Count];
            for (int hid = 0; hid < nh; hid++) {
                int[] h = hexes[hid];
                bool touch = false;
                for (int k = 0; k < 8; k++) if (badVtx[h[k]]) { touch = true; break; }
                if (!touch) continue;
                for (int k = 0; k < 8; k++) if (topo.IsBoundaryVtx[h[k]]) freed[h[k]] = true;
            }
            var pinned = new bool[outVerts.Count];
            int nFreed = 0;
            for (int i = 0; i < pinned.Length; i++) { pinned[i] = topo.IsBoundaryVtx[i] && !freed[i]; if (freed[i]) nFreed++; }
            var sw = Stopwatch.StartNew();
            var r = new VolumetricMeshUntangler(inputVerts, hexes) {
                MaxStages = 16, SweepsPerStage = 6, PolishSweeps = 4, ShapeWeight = 0.85, EnableParallel = true,
                PinnedVertices = pinned, TargetPositions = inputVerts, TargetWeight = 1.0,
                CancelF = () => sw.Elapsed.TotalSeconds >= UntangleTimeoutSeconds
            }.Compute();
            bool ok = r.Vertices != null && r.Status == VolumetricUntangleStatus.Success && r.FinalInvalidElements == 0 &&
                      HexMeshQuality.NotValidReason(r.Vertices, hexes) == null && r.MinScaledJacobian > 0.0;
            double maxD = 0;
            var edgeLens = new List<double>(nh);
            for (int hid = 0; hid < nh; hid += 4) { int[] h = hexes[hid]; edgeLens.Add((inputVerts[h[1]] - inputVerts[h[0]]).Length); }
            edgeLens.Sort();
            double globalH = edgeLens.Count > 0 ? edgeLens[edgeLens.Count / 2] : 1.0;
            var dd = new List<double>();
            if (r.Vertices != null)
                for (int i = 0; i < pinned.Length; i++) if (freed[i]) {
                    double d = (r.Vertices[i] - inputVerts[i]).Length / globalH;
                    dd.Add(d); if (d > maxD) maxD = d;
                }
            dd.Sort();
            double med = dd.Count > 0 ? dd[dd.Count / 2] : 0;
            return string.Format(CultureInfo.InvariantCulture,
                "PROBE bad={0} inv8pin={1} inv7plus={2} invAllFree={3} freed={4} relaxOk={5} relaxStatus={6} relaxFinal={7} relaxMinSJ={8:F4} freedDispMaxH={9:F3} freedDispMedH={10:F3} relaxS={11:F2}; ",
                nBad, inv8, inv7p, invFreeCnt0, nFreed, ok, r.Status, r.FinalInvalidElements, r.MinScaledJacobian, maxD, med, sw.Elapsed.TotalSeconds) + note;
        }

        // REVIEW PROBE: naive control for Track 2. 100 Jacobi sweeps of uniform Laplacian smoothing on the free vertices, boundary fixed.
        static string LaplacianControl(IReadOnlyList<Vector3d> tangled, List<int[]> hexes, MeshTopologyInfo topo)
        {
            int nv = tangled.Count;
            var nbr = new HashSet<int>[nv];
            foreach (int v in topo.FreeVertices) nbr[v] = new HashSet<int>();
            foreach (var h in hexes)
                for (int e = 0; e < 12; e++) {
                    int a = h[LocalHexEdges[e][0]], b = h[LocalHexEdges[e][1]];
                    if (nbr[a] != null) nbr[a].Add(b);
                    if (nbr[b] != null) nbr[b].Add(a);
                }
            var cur = new Vector3d[nv];
            for (int i = 0; i < nv; i++) cur[i] = tangled[i];
            var nxt = new Vector3d[nv];
            for (int it = 0; it < 100; it++) {
                Array.Copy(cur, nxt, nv);
                foreach (int v in topo.FreeVertices) {
                    if (nbr[v].Count == 0) continue;
                    Vector3d s = Vector3d.Zero;
                    foreach (int u in nbr[v]) s += cur[u];
                    nxt[v] = s / nbr[v].Count;
                }
                var t = cur; cur = nxt; nxt = t;
            }
            int bad = 0;
            foreach (var h in hexes) {
                bool valid = HexMeshQuality.IsHexValid(cur[h[0]], cur[h[1]], cur[h[2]], cur[h[3]], cur[h[4]], cur[h[5]], cur[h[6]], cur[h[7]], out _);
                double vol = HexMeshQuality.HexVolume(cur[h[0]], cur[h[1]], cur[h[2]], cur[h[3]], cur[h[4]], cur[h[5]], cur[h[6]], cur[h[7]]);
                if (!valid || !(vol > 0.0)) bad++;
            }
            return string.Format(CultureInfo.InvariantCulture, "LAP100 inv={0} ok={1}", bad, bad == 0);
        }

        static void MakeHexGrid(int n, out List<Vector3d> verts, out List<int[]> hexes, out List<int> interior)
        {
            verts = new List<Vector3d>();
            hexes = new List<int[]>();
            interior = new List<int>();
            int stride = n + 1;
            int Idx(int ix, int iy, int iz) => (iz * stride + iy) * stride + ix;
            for (int iz = 0; iz <= n; iz++)
                for (int iy = 0; iy <= n; iy++)
                    for (int ix = 0; ix <= n; ix++) {
                        verts.Add(new Vector3d((double)ix / n, (double)iy / n, (double)iz / n));
                        if (ix > 0 && ix < n && iy > 0 && iy < n && iz > 0 && iz < n)
                            interior.Add(Idx(ix, iy, iz));
                    }
            for (int iz = 0; iz < n; iz++)
                for (int iy = 0; iy < n; iy++)
                    for (int ix = 0; ix < n; ix++) {
                        hexes.Add(new[] {
                            Idx(ix, iy, iz), Idx(ix + 1, iy, iz), Idx(ix + 1, iy + 1, iz), Idx(ix, iy + 1, iz),
                            Idx(ix, iy, iz + 1), Idx(ix + 1, iy, iz + 1), Idx(ix + 1, iy + 1, iz + 1), Idx(ix, iy + 1, iz + 1)
                        });
                    }
        }

        static DMesh3 BuildLBlockSurface()
        {
            var occupied = new HashSet<(int, int, int)> { (0, 0, 0), (1, 0, 0), (0, 1, 0) };
            var mesh = new DMesh3();
            var vmap = new Dictionary<(int, int, int), int>();
            int GetV(int x, int y, int z)
            {
                if (!vmap.TryGetValue((x, y, z), out int id)) {
                    id = mesh.AppendVertex(new Vector3d(x, y, z));
                    vmap[(x, y, z)] = id;
                }
                return id;
            }
            void AddQuad(int v0, int v1, int v2, int v3)
            {
                mesh.AppendTriangle(v0, v1, v2);
                mesh.AppendTriangle(v0, v2, v3);
            }
            foreach (var (x, y, z) in occupied) {
                if (!occupied.Contains((x - 1, y, z)))
                    AddQuad(GetV(x, y, z), GetV(x, y, z + 1), GetV(x, y + 1, z + 1), GetV(x, y + 1, z));
                if (!occupied.Contains((x + 1, y, z)))
                    AddQuad(GetV(x + 1, y, z), GetV(x + 1, y + 1, z), GetV(x + 1, y + 1, z + 1), GetV(x + 1, y, z + 1));
                if (!occupied.Contains((x, y - 1, z)))
                    AddQuad(GetV(x, y, z), GetV(x + 1, y, z), GetV(x + 1, y, z + 1), GetV(x, y, z + 1));
                if (!occupied.Contains((x, y + 1, z)))
                    AddQuad(GetV(x, y + 1, z), GetV(x, y + 1, z + 1), GetV(x + 1, y + 1, z + 1), GetV(x + 1, y + 1, z));
                if (!occupied.Contains((x, y, z - 1)))
                    AddQuad(GetV(x, y, z), GetV(x, y + 1, z), GetV(x + 1, y + 1, z), GetV(x + 1, y, z));
                if (!occupied.Contains((x, y, z + 1)))
                    AddQuad(GetV(x, y, z + 1), GetV(x + 1, y, z + 1), GetV(x + 1, y + 1, z + 1), GetV(x, y + 1, z + 1));
            }
            return mesh;
        }

        static DMesh3 BuildSphereSurface()
        {
            var gen = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 };
            gen.Generate();
            return gen.MakeDMesh();
        }

        static DMesh3 BuildRotatedBoxSurface()
        {
            var gen = new TrivialBox3Generator {
                Box = new Box3d(Vector3d.Zero, new Vector3d(1.0, 0.8, 0.6))
            };
            gen.Generate();
            DMesh3 m = gen.MakeDMesh();
            Quaterniond q = Quaterniond.AxisAngleD(new Vector3d(1, 1, 0).Normalized, 45.0);
            MeshTransforms.Rotate(m, Vector3d.Zero, q);
            return m;
        }

        static OctreeDualOptions Stage0NoFitOpts() => new OctreeDualOptions {
            BaseDepth = 3,
            SurfaceDepth = 5,
            MaxOctreeDepth = 9,
            MaxHexes = 250_000,
            TimeoutSeconds = 60.0,
            AllowDepthRetry = true,
            EnableFitting = false,
            DebugLog = false,
        };

        static Vector3d[] ProjectBoundary(
            IReadOnlyList<Vector3d> rawVerts, MeshTopologyInfo topo, DMeshAABBTree3 tree, out Vector3d[] vtxTriNormal)
        {
            var proj = new Vector3d[rawVerts.Count];
            vtxTriNormal = new Vector3d[rawVerts.Count];
            for (int i = 0; i < rawVerts.Count; i++) {
                if (topo.IsBoundaryVtx[i]) {
                    vtxTriNormal[i] = NearestTriNormal(tree, rawVerts[i], out Vector3d cp);
                    proj[i] = cp;
                } else {
                    proj[i] = rawVerts[i];
                }
            }
            return proj;
        }

        static int ReadInvCount(string path)
        {
            if (string.IsNullOrEmpty(path) || !File.Exists(path)) return 0;
            string s = File.ReadAllText(path).Trim();
            return int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out int v) ? v : 0;
        }

        static void WriteInvCount(string path, int count)
        {
            if (string.IsNullOrEmpty(path)) return;
            string dir = Path.GetDirectoryName(path);
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            File.WriteAllText(path, count.ToString(CultureInfo.InvariantCulture));
        }

        public static int RunRunnerCanaries(string outCsv)
        {
            using var w = OpenCsvOverwrite(outCsv);
            bool gatePass = true;

            // 1. Clean cube n=4 (must pass)
            MakeHexGrid(4, out var c1v, out var c1h, out _);
            var c1t = AnalyzeHexTopology(c1v, c1h);
            var (ok1, sd1, inv1, r1, fc1, n1) = RunAndClassify(w, "canary", "procedural", "canary-cube-n4-clean",
                c1v, c1h, c1t, null, null, Math.Sqrt(3.0), 0, true,
                requireInitialInvalid: false, requireMinSJ: 1.0 - 1e-12, requireZeroStages: true);
            Console.WriteLine($"canary-cube-n4-clean: ok={ok1} fc={fc1} inv={r1?.InitialInvalidElements}->{r1?.FinalInvalidElements} stg={r1?.StagesUsed} minSJ={r1?.MinScaledJacobian:F6} {n1}");
            gatePass &= ok1 && !sd1 && inv1;

            // 2. Tangled cube n=4 (must pass)
            MakeHexGrid(4, out var c2v, out var c2h, out var c2i);
            var rng2 = new Random(42);
            foreach (int vid in c2i) {
                Vector3d p = c2v[vid];
                c2v[vid] = new Vector3d(
                    p.x + (rng2.NextDouble() * 2.0 - 1.0) * (1.2 / 4.0),
                    p.y + (rng2.NextDouble() * 2.0 - 1.0) * (1.2 / 4.0),
                    p.z + (rng2.NextDouble() * 2.0 - 1.0) * (1.2 / 4.0));
            }
            var c2t = AnalyzeHexTopology(c2v, c2h);
            var (ok2, sd2, inv2, r2, fc2, n2) = RunAndClassify(w, "canary", "procedural", "canary-cube-n4-tangled",
                c2v, c2h, c2t, null, null, Math.Sqrt(3.0), 0, true,
                requireInitialInvalid: true, requireMinSJ: 0.5);
            Console.WriteLine($"canary-cube-n4-tangled: ok={ok2} fc={fc2} inv={r2?.InitialInvalidElements}->{r2?.FinalInvalidElements} stg={r2?.StagesUsed} minSJ={r2?.MinScaledJacobian:F6} {n2}");
            gatePass &= ok2 && !sd2 && inv2;

            // 3. Tangled cube n=10 reaching parallel threshold >= 32 (must pass)
            MakeHexGrid(10, out var c3v, out var c3h, out var c3i);
            var rng3 = new Random(42);
            foreach (int vid in c3i) {
                Vector3d p = c3v[vid];
                c3v[vid] = new Vector3d(
                    p.x + (rng3.NextDouble() * 2.0 - 1.0) * (1.2 / 10.0),
                    p.y + (rng3.NextDouble() * 2.0 - 1.0) * (1.2 / 10.0),
                    p.z + (rng3.NextDouble() * 2.0 - 1.0) * (1.2 / 10.0));
            }
            var c3t = AnalyzeHexTopology(c3v, c3h);
            var (ok3, sd3, inv3, r3, fc3, n3) = RunAndClassify(w, "canary", "procedural", "canary-cube-n10-tangled",
                c3v, c3h, c3t, null, null, Math.Sqrt(3.0), 0, true,
                requireInitialInvalid: true, requireMinSJ: 0.5);
            Console.WriteLine($"canary-cube-n10-tangled: ok={ok3} fc={fc3} inv={r3?.InitialInvalidElements}->{r3?.FinalInvalidElements} stg={r3?.StagesUsed} minSJ={r3?.MinScaledJacobian:F6} {n3}");
            gatePass &= ok3 && !sd3 && inv3;

            // 4-6. Octree-dual -> project -> untangle (sphere must pass; sharp L-block and 45-deg box are diagnostic,
            //      gating only zero silent oracle failures, zero invariance failures, and zero boundary drift).
            var octreeCanaries = new (string name, bool mustPass, Func<DMesh3> build)[] {
                ("canary-octree-sphere", true, BuildSphereSurface),
                ("canary-octree-L-block", false, BuildLBlockSurface),
                ("canary-octree-filleted-box", false, BuildRotatedBoxSurface),
            };
            var opts = Stage0NoFitOpts();
            foreach (var (cname, mustPass, build) in octreeCanaries) {
                var psw = Stopwatch.StartNew();
                DMesh3 surf = build();
                string cleanErr = MeshRobustRepair.NotCleanReason(surf, true);
                if (!string.IsNullOrEmpty(cleanErr)) {
                    Console.WriteLine($"{cname}: NOT_CLEAN {cleanErr}");
                    WriteRow(w, "canary", "procedural", cname, 0, 0, 0, "SkippedPrep", "E_Other",
                        0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, cleanErr);
                    gatePass = false;
                    continue;
                }
                double diag = surf.CachedBounds.DiagonalLength;
                var oRes = OctreeDualMesher.Mesh(surf, opts);
                if (oRes.HexMesh == null || !(oRes.Status == HexMeshStatus.Success || (oRes.Status == HexMeshStatus.OracleFailed && oRes.Pillowed))) {
                    psw.Stop();
                    Console.WriteLine($"{cname}: PREP_FAIL {oRes.Status}: {oRes.Reason}");
                    WriteRow(w, "canary", "procedural", cname, 0, 0, 0, "SkippedPrep", "E_Other",
                        0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, $"{oRes.Status}: {oRes.Reason}");
                    gatePass = false;
                    continue;
                }
                var tree = new DMeshAABBTree3(surf);
                tree.Build();
                var topo = AnalyzeHexTopology(oRes.HexMesh.Vertices, oRes.HexMesh.Hexes);
                var proj = ProjectBoundary(oRes.HexMesh.Vertices, topo, tree, out var vtxTriN);
                psw.Stop();

                var (ok, sd, invOk, r, fc, note) = RunAndClassify(w, "canary", "procedural", cname,
                    proj, oRes.HexMesh.Hexes, topo, tree, vtxTriN, diag, psw.Elapsed.TotalSeconds, true);
                Console.WriteLine($"{cname}: ok={ok} mustPass={mustPass} fc={fc} hexes={oRes.HexMesh.NumHexes} inv={r?.InitialInvalidElements}->{r?.FinalInvalidElements} stg={r?.StagesUsed} minSJ={r?.MinScaledJacobian:F6} {note}");
                if (mustPass) gatePass &= ok;
                gatePass &= !sd && invOk;
            }

            return gatePass ? 0 : 1;
        }

        public static int RunSingleMesh(
            string meshPath, string id, string tracksArg, int invLimit, string invStatePath,
            string out1a, string out1b, string out2)
        {
            var requested = new HashSet<string>(
                (tracksArg ?? "1a,1b,2").Split(',', StringSplitOptions.RemoveEmptyEntries)
                    .Select(s => s.Trim().ToLowerInvariant()));
            bool want1a = requested.Contains("1a");
            bool want1b = requested.Contains("1b");
            bool want2 = requested.Contains("2");

            using var w1a = want1a ? OpenCsvAppendOrCreate(out1a) : null;
            using var w1b = want1b ? OpenCsvAppendOrCreate(out1b) : null;
            using var w2 = want2 ? OpenCsvAppendOrCreate(out2) : null;

            var psw = Stopwatch.StartNew();
            DMesh3 surf = null;
            OctreeDualResult oRes = null;
            string prepErr = null;
            string skipStatus = "SkippedPrep";

            try {
                surf = StandardMeshReader.ReadMesh(meshPath);
                string cleanErr = MeshRobustRepair.NotCleanReason(surf, true);
                if (!string.IsNullOrEmpty(cleanErr)) {
                    skipStatus = "SkippedSource";
                    prepErr = cleanErr;
                } else {
                    oRes = OctreeDualMesher.Mesh(surf, Stage0NoFitOpts());
                }
            } catch (Exception ex) {
                prepErr = ex.GetType().Name + ": " + ex.Message;
            }
            psw.Stop();

            bool hasUsableHex = prepErr == null && oRes != null && oRes.HexMesh != null &&
                                (oRes.Status == HexMeshStatus.Success || (oRes.Status == HexMeshStatus.OracleFailed && oRes.Pillowed));

            if (!hasUsableHex) {
                string note = prepErr ?? (oRes != null ? $"{oRes.Status}: {oRes.Reason}" : "null result");
                if (want1a) WriteRow(w1a, "1A-raw-pillow", "thingi", id, 0, 0, 0, skipStatus, "SKIP", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, note);
                if (want1b) WriteRow(w1b, "1B-projected", "thingi", id, 0, 0, 0, skipStatus, "SKIP", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, note);
                if (want2) WriteRow(w2, "2-perturbed", "thingi", id, 0, 0, 0, skipStatus, "SKIP", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, note);
                Console.WriteLine($"[single-mesh] {id} {skipStatus}: {note}");
                return 0;
            }

            var rawVerts = oRes.HexMesh.Vertices;
            var hexes = oRes.HexMesh.Hexes;
            double diag = surf.CachedBounds.DiagonalLength;
            var topo = AnalyzeHexTopology(rawVerts, hexes);

            bool ok1a = false;
            VolumetricUntangleResult r1a = null;
            string fc1a = "SKIP";
            if (want1a || want2) {
                (ok1a, _, _, r1a, fc1a, _) = RunAndClassify(want1a ? w1a : null, "1A-raw-pillow", "thingi", id,
                    rawVerts, hexes, topo, null, null, diag, psw.Elapsed.TotalSeconds, false, relaxProbe: true);
            }

            if (want1b) {
                var tree = new DMeshAABBTree3(surf);
                tree.Build();
                var projVerts = ProjectBoundary(rawVerts, topo, tree, out var vtxTriN);
                RunAndClassify(w1b, "1B-projected", "thingi", id,
                    projVerts, hexes, topo, tree, vtxTriN, diag, psw.Elapsed.TotalSeconds, false, relaxProbe: true);
            }

            if (want2) {
                IReadOnlyList<Vector3d> restVerts = null;
                if (ok1a && r1a?.Vertices != null) restVerts = r1a.Vertices;
                else if (HexMeshQuality.NotValidReason(rawVerts, hexes) == null) restVerts = rawVerts;

                if (restVerts == null) {
                    string rr = HexMeshQuality.NotValidReason(rawVerts, hexes) ?? $"1A failed ({fc1a})";
                    WriteRow(w2, "2-perturbed", "thingi", id, hexes.Count, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                        "SkippedNoValidRest", "SKIP", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, rr);
                } else if (topo.FreeVertices.Count == 0) {
                    WriteRow(w2, "2-perturbed", "thingi", id, hexes.Count, 0, topo.BoundaryQuads.Count,
                        "SkippedNoValidRest", "SKIP", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, "", false, false, "", "", 0, 0, 0, 0, 0, 0, 0, 0, "zero interior vertices");
                } else {
                    var restTopo = ReferenceEquals(restVerts, rawVerts) ? topo : AnalyzeHexTopology(restVerts, hexes);
                    var tangled = new List<Vector3d>(restVerts);
                    var rng = new Random(42);
                    foreach (int vid in restTopo.FreeVertices) {
                        double le = restTopo.MinEdge[vid] < double.MaxValue ? restTopo.MinEdge[vid] : 0.0;
                        tangled[vid] = restVerts[vid] + RandomUnitVector(rng) * (1.2 * le);
                    }
                    int invDone = ReadInvCount(invStatePath);
                    bool doInv = (invDone < invLimit && hexes.Count >= InvarianceMinHexes);
                    string lap = LaplacianControl(tangled, hexes, restTopo);
                    string rest = ReferenceEquals(restVerts, rawVerts) ? "restIsRawPillow" : "restIsUntanglerOutput";
                    var (_, _, _, r2, _, _) = RunAndClassify(w2, "2-perturbed", "thingi", id,
                        tangled, hexes, restTopo, null, null, diag, psw.Elapsed.TotalSeconds, doInv, extraNote: lap + "; " + rest);
                    if (doInv && r2 != null && r2.Status == VolumetricUntangleStatus.Success)
                        WriteInvCount(invStatePath, invDone + 1);
                }
            }

            Console.WriteLine($"[single-mesh] {id} h={hexes.Count} done prep={psw.Elapsed.TotalSeconds:F2}s");
            return 0;
        }
    }
}
