using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace geometry3Sharp.Tests.BugHuntG6.T9
{
    /// <summary>
    /// Independent content oracle for Wave T9: converts DMesh3 / DMesh3Builder / WriteMesh results
    /// into ParsedScene form and compares actual triangle content (oriented vertex positions, per-corner
    /// normals, per-corner colors, per-corner UVs including UV seams, face group partitions, materials,
    /// object names, mesh counts), never counts alone.
    /// </summary>
    public static class T9ContentOracle
    {
        public sealed class CompareOptions
        {
            public double PosTol = 1e-6;
            public bool CheckNormals = false;
            public double NormalTol = 1e-3;
            public bool CheckColors = false;
            public double ColorTol = 1e-3;
            public bool CheckUVs = false;
            public double UVTol = 1e-4;
            public bool CheckGroupPartition = false;
            public bool CheckNames = false;
            public bool CheckMaterials = false;
            public bool MergeMeshesBeforeCompare = false;
            public bool AllowDegenerateDrop = false;
        }

        public static T9IndependentParsers.ParsedMesh FromDMesh3(
            DMesh3 m,
            string name = "",
            string materialName = "",
            DenseUVMesh uvLayer = null)
        {
            var pm = new T9IndependentParsers.ParsedMesh {
                Name = name ?? "",
                MaterialName = materialName ?? "",
                HasNormals = m.HasVertexNormals,
                HasColors = m.HasVertexColors,
                HasUVs = uvLayer != null || m.HasVertexUVs,
                HasGroups = m.HasTriangleGroups
            };
            foreach (int v in m.VertexIndices())
                pm.Positions.Add(m.GetVertex(v));

            bool useUvByTid = uvLayer != null && uvLayer.TriangleUVs.Length == m.MaxTriangleID;
            int seqIdx = 0;
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                var pt = new T9IndependentParsers.ParsedTri {
                    Pa = m.GetVertex(tv.a),
                    Pb = m.GetVertex(tv.b),
                    Pc = m.GetVertex(tv.c),
                    GroupId = m.HasTriangleGroups ? m.GetTriangleGroup(t) : -1,
                    MaterialName = materialName ?? ""
                };
                if (m.HasVertexNormals) {
                    pt.HasNormals = true;
                    pt.Na = m.GetVertexNormal(tv.a);
                    pt.Nb = m.GetVertexNormal(tv.b);
                    pt.Nc = m.GetVertexNormal(tv.c);
                }
                if (m.HasVertexColors) {
                    pt.HasColors = true;
                    pt.Ca = m.GetVertexColor(tv.a);
                    pt.Cb = m.GetVertexColor(tv.b);
                    pt.Cc = m.GetVertexColor(tv.c);
                }
                if (uvLayer != null) {
                    int ui = useUvByTid ? t : seqIdx;
                    Index3i tu = uvLayer.TriangleUVs[ui];
                    pt.HasUVs = true;
                    pt.UVa = uvLayer.UVs[tu.a];
                    pt.UVb = uvLayer.UVs[tu.b];
                    pt.UVc = uvLayer.UVs[tu.c];
                } else if (m.HasVertexUVs) {
                    pt.HasUVs = true;
                    pt.UVa = m.GetVertexUV(tv.a);
                    pt.UVb = m.GetVertexUV(tv.b);
                    pt.UVc = m.GetVertexUV(tv.c);
                }
                pm.Triangles.Add(pt);
                seqIdx++;
            }
            return pm;
        }

        public static T9IndependentParsers.ParsedScene FromBuilder(DMesh3Builder builder)
        {
            var scene = new T9IndependentParsers.ParsedScene { Format = "DMesh3Builder" };
            if (builder.Materials != null) {
                foreach (var gm in builder.Materials) {
                    if (gm == null) continue;
                    var pm = new T9IndependentParsers.ParsedMaterial {
                        Name = gm.name ?? "",
                        HasKd = gm.DiffuseColor != GenericMaterial.Invalid,
                        Kd = gm.DiffuseColor,
                        HasAlpha = gm.Alpha != GenericMaterial.Invalidf,
                        Alpha = gm.Alpha
                    };
                    if (gm is OBJMaterial om) pm.MapKd = om.map_Kd ?? "";
                    scene.Materials[pm.Name] = pm;
                }
            }
            for (int i = 0; i < builder.Meshes.Count; ++i) {
                string name = "";
                if (builder.Metadata != null && i < builder.Metadata.Count && builder.Metadata[i] != null &&
                    builder.Metadata[i].TryGetValue("name", out object nObj) && nObj is string ns)
                    name = ns;
                string matName = "";
                if (builder.MaterialAssignment != null && i < builder.MaterialAssignment.Count) {
                    int mid = builder.MaterialAssignment[i];
                    if (mid >= 0 && builder.Materials != null && mid < builder.Materials.Count && builder.Materials[mid] != null)
                        matName = builder.Materials[mid].name ?? "";
                }
                scene.Meshes.Add(FromDMesh3(builder.Meshes[i], name, matName));
            }
            return scene;
        }

        /// <summary>
        /// Compares expected scene against actual scene on actual oriented triangle content,
        /// attributes, groups, materials, and names. Returns "" if matching, else exact failure detail.
        /// </summary>
        public static string CompareScenes(
            T9IndependentParsers.ParsedScene expected,
            T9IndependentParsers.ParsedScene actual,
            CompareOptions opts)
        {
            if (expected == null || actual == null) return "null scene";
            if (!expected.Ok) return $"expected parser errors: {string.Join("; ", expected.Errors)}";
            if (!actual.Ok) return $"actual parser errors: {string.Join("; ", actual.Errors)}";

            if (opts.MergeMeshesBeforeCompare) {
                var expMerged = MergeMeshes(expected.Meshes);
                var actMerged = MergeMeshes(actual.Meshes);
                return CompareMeshes(expMerged, actMerged, opts, "merged");
            }

            if (expected.Meshes.Count != actual.Meshes.Count)
                return $"mesh count mismatch: actual={actual.Meshes.Count}, expected={expected.Meshes.Count}";

            // Match meshes (order-preserving first; if names/materials differ in order e.g. OBJ ByMaterial, try best 1-to-1 match)
            var usedAct = new bool[actual.Meshes.Count];
            for (int i = 0; i < expected.Meshes.Count; ++i) {
                // Fast check same index first
                if (!usedAct[i]) {
                    string sameErr = CompareMeshes(expected.Meshes[i], actual.Meshes[i], opts, $"mesh[{i}]");
                    if (sameErr == "") { usedAct[i] = true; continue; }
                }
                // Try matching any unused actual mesh (handles material-split reordering)
                int found = -1;
                string bestErr = null;
                for (int j = 0; j < actual.Meshes.Count; ++j) {
                    if (usedAct[j]) continue;
                    string err = CompareMeshes(expected.Meshes[i], actual.Meshes[j], opts, $"mesh[{i}->{j}]");
                    if (err == "") { found = j; break; }
                    if (bestErr == null) bestErr = err;
                }
                if (found >= 0) usedAct[found] = true;
                else return bestErr ?? $"mesh[{i}] unmatched";
            }
            return "";
        }

        static T9IndependentParsers.ParsedMesh MergeMeshes(List<T9IndependentParsers.ParsedMesh> list)
        {
            var m = new T9IndependentParsers.ParsedMesh();
            foreach (var x in list) {
                m.Positions.AddRange(x.Positions);
                m.Triangles.AddRange(x.Triangles);
                m.HasNormals |= x.HasNormals;
                m.HasColors |= x.HasColors;
                m.HasUVs |= x.HasUVs;
                m.HasGroups |= x.HasGroups;
            }
            return m;
        }

        static bool IsDegenerate(T9IndependentParsers.ParsedTri t, double eps)
        {
            return (t.Pa - t.Pb).Length <= eps || (t.Pb - t.Pc).Length <= eps || (t.Pc - t.Pa).Length <= eps;
        }

        public static string CompareMeshes(
            T9IndependentParsers.ParsedMesh expected,
            T9IndependentParsers.ParsedMesh actual,
            CompareOptions opts,
            string label = "mesh")
        {
            if (opts.CheckNames && !string.Equals(expected.Name ?? "", actual.Name ?? "", StringComparison.Ordinal))
                return $"{label}: name mismatch: actual='{actual.Name}', expected='{expected.Name}'";

            var expTris = opts.AllowDegenerateDrop
                ? expected.Triangles.Where(t => !IsDegenerate(t, opts.PosTol)).ToList()
                : expected.Triangles;
            var actTris = opts.AllowDegenerateDrop
                ? actual.Triangles.Where(t => !IsDegenerate(t, opts.PosTol)).ToList()
                : actual.Triangles;

            if (expTris.Count != actTris.Count)
                return $"{label}: triangle count mismatch: actual={actTris.Count}, expected={expTris.Count}";

            if (expTris.Count == 0) return "";

            if (opts.CheckNormals && expected.HasNormals && !actual.HasNormals)
                return $"{label}: normals lost completely";
            if (opts.CheckColors && expected.HasColors && !actual.HasColors)
                return $"{label}: colors lost completely";
            if (opts.CheckUVs && expected.HasUVs && !actual.HasUVs)
                return $"{label}: UVs lost completely";
            if (opts.CheckGroupPartition && expected.HasGroups && !actual.HasGroups)
                return $"{label}: triangle groups lost completely";

            // Spatial hash by triangle centroid to match oriented triangles quickly
            double cell = Math.Max(opts.PosTol * 4.0, 1e-5);
            // Scale cell up if coords are huge so integer keys never overflow
            double maxCoord = 0;
            foreach (var t in expTris) {
                maxCoord = Math.Max(maxCoord, Math.Max(t.Pa.MaxAbs, Math.Max(t.Pb.MaxAbs, t.Pc.MaxAbs)));
            }
            if (maxCoord > 1e4) cell = Math.Max(cell, maxCoord * 1e-6);

            (long, long, long) Key(Vector3d c) => (
                (long)Math.Floor(c.x / cell),
                (long)Math.Floor(c.y / cell),
                (long)Math.Floor(c.z / cell));

            var buckets = new Dictionary<(long, long, long), List<int>>();
            for (int j = 0; j < actTris.Count; ++j) {
                Vector3d c = (actTris[j].Pa + actTris[j].Pb + actTris[j].Pc) / 3.0;
                var k = Key(c);
                if (!buckets.TryGetValue(k, out var lst)) buckets[k] = lst = new List<int>(2);
                lst.Add(j);
            }

            var used = new bool[actTris.Count];
            var matchedExp = new bool[expTris.Count];
            var groupMapE2A = new Dictionary<string, string>();
            var groupMapA2E = new Dictionary<string, string>();
            var deferredPolys = new Dictionary<int, List<int>>();

            string CheckAndRecordGroup(T9IndependentParsers.ParsedTri e, T9IndependentParsers.ParsedTri a)
            {
                if (!opts.CheckGroupPartition || !expected.HasGroups) return "";
                string gkE = !string.IsNullOrEmpty(e.GroupName) ? e.GroupName : e.GroupId.ToString();
                string gkA = !string.IsNullOrEmpty(a.GroupName) ? a.GroupName : a.GroupId.ToString();
                if (groupMapE2A.TryGetValue(gkE, out string prevA) && prevA != gkA)
                    return $"{label}: group partition broken for group '{gkE}': mapped to both '{prevA}' and '{gkA}'";
                if (groupMapA2E.TryGetValue(gkA, out string prevE) && prevE != gkE)
                    return $"{label}: groups merged: '{prevE}' and '{gkE}' both mapped to '{gkA}'";
                groupMapE2A[gkE] = gkA;
                groupMapA2E[gkA] = gkE;
                return "";
            }

            for (int i = 0; i < expTris.Count; ++i) {
                var e = expTris[i];
                Vector3d ce = (e.Pa + e.Pb + e.Pc) / 3.0;
                var bk = Key(ce);
                int bestJ = -1;
                double bestScore = double.MaxValue;
                bool sawFlipped = false;
                string nearFailReason = null;

                for (long dx = -1; dx <= 1; ++dx)
                for (long dy = -1; dy <= 1; ++dy)
                for (long dz = -1; dz <= 1; ++dz) {
                    if (!buckets.TryGetValue((bk.Item1 + dx, bk.Item2 + dy, bk.Item3 + dz), out var lst)) continue;
                    foreach (int j in lst) {
                        if (used[j]) continue;
                        var a = actTris[j];
                        int rot = MatchOrientedPositions(e, a, opts.PosTol, out double posErr);
                        if (rot < 0) {
                            if (MatchReversedPositions(e, a, opts.PosTol)) sawFlipped = true;
                            continue;
                        }
                        string attrErr = CheckTriAttrs(e, a, rot, opts, out double nErr, out double cErr, out double uErr);
                        if (attrErr != "") {
                            if (nearFailReason == null) nearFailReason = attrErr;
                            continue;
                        }
                        double score = posErr + nErr + cErr + uErr;
                        if (score < bestScore) {
                            bestScore = score;
                            bestJ = j;
                        }
                    }
                }

                if (bestJ < 0) {
                    if (e.PolygonId >= 0) {
                        if (!deferredPolys.TryGetValue(e.PolygonId, out var pl)) deferredPolys[e.PolygonId] = pl = new List<int>();
                        pl.Add(i);
                        continue;
                    }
                    if (nearFailReason != null) return $"{label}: tri[{i}] attribute mismatch: {nearFailReason}";
                    if (sawFlipped) return $"{label}: tri[{i}] winding FLIPPED at centroid ({ce.x:G6},{ce.y:G6},{ce.z:G6})";
                    return $"{label}: tri[{i}] position lost/moved beyond tol={opts.PosTol:G3} at ({e.Pa.x:G7},{e.Pa.y:G7},{e.Pa.z:G7})";
                }
                used[bestJ] = true;
                matchedExp[i] = true;
                string gErr = CheckAndRecordGroup(e, actTris[bestJ]);
                if (gErr != "") return gErr;
            }

            // Diagonal-independent verification for polygons (k >= 4) where reader chose a different valid triangulation diagonal
            if (deferredPolys.Count > 0) {
                foreach (var kv in deferredPolys) {
                    var expPolyTris = kv.Value.Select(idx => expTris[idx]).ToList();
                    // Collect unique corners of this polygon from its expected triangles
                    var corners = new List<(Vector3d P, bool HasN, Vector3f N, bool HasC, Vector3f C, bool HasUV, Vector2f UV)>();
                    int FindOrAddCorner(Vector3d p, bool hn, Vector3f n, bool hc, Vector3f c, bool hu, Vector2f u) {
                        for (int ci = 0; ci < corners.Count; ++ci)
                            if ((corners[ci].P - p).Length <= opts.PosTol) return ci;
                        corners.Add((p, hn, n, hc, c, hu, u));
                        return corners.Count - 1;
                    }
                    var expEdges = new Dictionary<(int, int), int>();
                    void AddEdge(Dictionary<(int, int), int> map, int u, int v) {
                        if (map.TryGetValue((v, u), out int rev) && rev > 0) {
                            if (rev == 1) map.Remove((v, u)); else map[(v, u)] = rev - 1;
                        } else {
                            map[(u, v)] = map.TryGetValue((u, v), out int cur) ? cur + 1 : 1;
                        }
                    }
                    Vector3d expAreaVec = Vector3d.Zero;
                    double expAreaSum = 0;
                    foreach (var et in expPolyTris) {
                        int ia = FindOrAddCorner(et.Pa, et.HasNormals, et.Na, et.HasColors, et.Ca, et.HasUVs, et.UVa);
                        int ib = FindOrAddCorner(et.Pb, et.HasNormals, et.Nb, et.HasColors, et.Cb, et.HasUVs, et.UVb);
                        int ic = FindOrAddCorner(et.Pc, et.HasNormals, et.Nc, et.HasColors, et.Cc, et.HasUVs, et.UVc);
                        AddEdge(expEdges, ia, ib); AddEdge(expEdges, ib, ic); AddEdge(expEdges, ic, ia);
                        Vector3d cr = 0.5 * (et.Pb - et.Pa).Cross(et.Pc - et.Pa);
                        expAreaVec += cr;
                        expAreaSum += cr.Length;
                    }
                    Vector3d polyNormal = expAreaVec.Length > 0 ? expAreaVec.Normalized : Vector3d.Zero;

                    // Find unused actual triangles whose 3 vertices match corners of this polygon (with attributes!)
                    var matchedAct = new List<int>();
                    var actEdges = new Dictionary<(int, int), int>();
                    double actAreaSum = 0;
                    Vector3d actAreaVec = Vector3d.Zero;
                    string cornerAttrErr = null;
                    for (int j = 0; j < actTris.Count; ++j) {
                        if (used[j]) continue;
                        var at = actTris[j];
                        int MatchCorner(Vector3d p) {
                            int best = -1; double bd = opts.PosTol;
                            for (int ci = 0; ci < corners.Count; ++ci) {
                                double d = (corners[ci].P - p).Length;
                                if (d <= bd) { bd = d; best = ci; }
                            }
                            return best;
                        }
                        int ia = MatchCorner(at.Pa), ib = MatchCorner(at.Pb), ic = MatchCorner(at.Pc);
                        if (ia < 0 || ib < 0 || ic < 0 || ia == ib || ib == ic || ic == ia) continue;

                        // Check material & corner attributes
                        var refE = expPolyTris[0];
                        if (opts.CheckMaterials && !string.Equals(refE.MaterialName ?? "", at.MaterialName ?? "", StringComparison.Ordinal)) {
                            cornerAttrErr = $"material '{at.MaterialName}' != '{refE.MaterialName}'";
                            continue;
                        }
                        bool CheckOneCorner(int ci, Vector3f an, Vector3f ac, Vector2f au) {
                            var ec = corners[ci];
                            if (opts.CheckNormals && ec.HasN) {
                                if (!at.HasNormals) { cornerAttrErr = "missing normals on polygon tri"; return false; }
                                if (NormalDist(ec.N, an) > opts.NormalTol) { cornerAttrErr = $"polygon corner normal mismatch (exp={ec.N}, act={an})"; return false; }
                            }
                            if (opts.CheckColors && ec.HasC) {
                                if (!at.HasColors) { cornerAttrErr = "missing colors on polygon tri"; return false; }
                                if ((ec.C - ac).Length > opts.ColorTol) { cornerAttrErr = $"polygon corner color mismatch (exp={ec.C}, act={ac})"; return false; }
                            }
                            if (opts.CheckUVs && ec.HasUV) {
                                if (!at.HasUVs) { cornerAttrErr = "missing UVs on polygon tri"; return false; }
                                if ((ec.UV - au).Length > opts.UVTol) { cornerAttrErr = $"polygon corner UV mismatch (exp={ec.UV}, act={au})"; return false; }
                            }
                            return true;
                        }
                        if (!CheckOneCorner(ia, at.Na, at.Ca, at.UVa) ||
                            !CheckOneCorner(ib, at.Nb, at.Cb, at.UVb) ||
                            !CheckOneCorner(ic, at.Nc, at.Cc, at.UVc))
                            continue;

                        Vector3d cr = 0.5 * (at.Pb - at.Pa).Cross(at.Pc - at.Pa);
                        if (polyNormal.LengthSquared > 0 && cr.Dot(polyNormal) < -1e-9) continue; // flipped!
                        matchedAct.Add(j);
                        AddEdge(actEdges, ia, ib); AddEdge(actEdges, ib, ic); AddEdge(actEdges, ic, ia);
                        actAreaVec += cr;
                        actAreaSum += cr.Length;
                        if (matchedAct.Count == expPolyTris.Count) break;
                    }

                    if (matchedAct.Count != expPolyTris.Count) {
                        return $"{label}: polygon(id={kv.Key}) unmatched (matched {matchedAct.Count}/{expPolyTris.Count} tris{(cornerAttrErr != null ? ", " + cornerAttrErr : "")})";
                    }
                    double areaTol = Math.Max(1e-5 * expAreaSum, opts.PosTol * Math.Max(1.0, Math.Sqrt(expAreaSum)) * 10.0);
                    if (Math.Abs(actAreaSum - expAreaSum) > areaTol || (actAreaVec - expAreaVec).Length > areaTol)
                        return $"{label}: polygon(id={kv.Key}) area/orientation mismatch: actArea={actAreaSum:G7}, expArea={expAreaSum:G7}";
                    if (actEdges.Count != expEdges.Count || expEdges.Any(e => !actEdges.TryGetValue(e.Key, out int v) || v != e.Value))
                        return $"{label}: polygon(id={kv.Key}) triangulation boundary mismatch (wrong diagonal or flipped winding)";

                    foreach (int j in matchedAct) {
                        used[j] = true;
                        string gErr = CheckAndRecordGroup(expPolyTris[0], actTris[j]);
                        if (gErr != "") return gErr;
                    }
                }
            }
            return "";
        }

        static int MatchOrientedPositions(T9IndependentParsers.ParsedTri e, T9IndependentParsers.ParsedTri a, double tol, out double err)
        {
            double e0 = Max3((e.Pa - a.Pa).Length, (e.Pb - a.Pb).Length, (e.Pc - a.Pc).Length);
            double e1 = Max3((e.Pa - a.Pb).Length, (e.Pb - a.Pc).Length, (e.Pc - a.Pa).Length);
            double e2 = Max3((e.Pa - a.Pc).Length, (e.Pb - a.Pa).Length, (e.Pc - a.Pb).Length);
            err = e0; int rot = 0;
            if (e1 < err) { err = e1; rot = 1; }
            if (e2 < err) { err = e2; rot = 2; }
            return err <= tol ? rot : -1;
        }

        static bool MatchReversedPositions(T9IndependentParsers.ParsedTri e, T9IndependentParsers.ParsedTri a, double tol)
        {
            return Max3((e.Pa - a.Pa).Length, (e.Pb - a.Pc).Length, (e.Pc - a.Pb).Length) <= tol
                || Max3((e.Pa - a.Pb).Length, (e.Pb - a.Pa).Length, (e.Pc - a.Pc).Length) <= tol
                || Max3((e.Pa - a.Pc).Length, (e.Pb - a.Pb).Length, (e.Pc - a.Pa).Length) <= tol;
        }

        static double Max3(double a, double b, double c) => Math.Max(a, Math.Max(b, c));

        static string CheckTriAttrs(
            T9IndependentParsers.ParsedTri e, T9IndependentParsers.ParsedTri a, int rot,
            CompareOptions opts, out double nErr, out double cErr, out double uErr)
        {
            nErr = cErr = uErr = 0;
            if (opts.CheckMaterials && !string.Equals(e.MaterialName ?? "", a.MaterialName ?? "", StringComparison.Ordinal))
                return $"material '{a.MaterialName}' != '{e.MaterialName}'";

            if (opts.CheckNormals && e.HasNormals) {
                if (!a.HasNormals) return "missing normals on triangle";
                Vector3f na = rot == 0 ? a.Na : (rot == 1 ? a.Nb : a.Nc);
                Vector3f nb = rot == 0 ? a.Nb : (rot == 1 ? a.Nc : a.Na);
                Vector3f nc = rot == 0 ? a.Nc : (rot == 1 ? a.Na : a.Nb);
                nErr = Max3(NormalDist(e.Na, na), NormalDist(e.Nb, nb), NormalDist(e.Nc, nc));
                if (nErr > opts.NormalTol) return $"normal mismatch err={nErr:G4} > {opts.NormalTol:G3} (exp={e.Na}, act={na})";
            }
            if (opts.CheckColors && e.HasColors) {
                if (!a.HasColors) return "missing colors on triangle";
                Vector3f ca = rot == 0 ? a.Ca : (rot == 1 ? a.Cb : a.Cc);
                Vector3f cb = rot == 0 ? a.Cb : (rot == 1 ? a.Cc : a.Ca);
                Vector3f cc = rot == 0 ? a.Cc : (rot == 1 ? a.Ca : a.Cb);
                cErr = Max3((e.Ca - ca).Length, (e.Cb - cb).Length, (e.Cc - cc).Length);
                if (cErr > opts.ColorTol) return $"color mismatch err={cErr:G4} > {opts.ColorTol:G3} (exp={e.Ca}, act={ca})";
            }
            if (opts.CheckUVs && e.HasUVs) {
                if (!a.HasUVs) return "missing UVs on triangle";
                Vector2f ua = rot == 0 ? a.UVa : (rot == 1 ? a.UVb : a.UVc);
                Vector2f ub = rot == 0 ? a.UVb : (rot == 1 ? a.UVc : a.UVa);
                Vector2f uc = rot == 0 ? a.UVc : (rot == 1 ? a.UVa : a.UVb);
                uErr = Max3((e.UVa - ua).Length, (e.UVb - ub).Length, (e.UVc - uc).Length);
                if (uErr > opts.UVTol) return $"UV mismatch err={uErr:G4} > {opts.UVTol:G3} (exp={e.UVa}, act={ua})";
            }
            return "";
        }

        static double NormalDist(Vector3f a, Vector3f b)
        {
            Vector3d da = new Vector3d(a.x, a.y, a.z), db = new Vector3d(b.x, b.y, b.z);
            double la = da.Length, lb = db.Length;
            if (la == 0 || lb == 0) return (da - db).Length;
            return (da / la - db / lb).Length;
        }
    }
}
