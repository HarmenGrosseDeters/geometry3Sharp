using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Text.Json;
using g3;
using gs;
using geometry3Sharp.Tests;

namespace RoundingLeftoversG8
{
    public sealed class PatchVertex
    {
        public int OrigId;
        public int PatchId;
        public Vector3d Pos;
        public bool IsCore;        // corner of a defect triangle / crossed edge / false contact
        public bool IsFree;        // movable inside patch (ring <= R)
        public bool IsBoundary;    // boundary vertex of the extracted patch (frozen)
        public bool IsContext;     // spatial context vertex not in topological star of free vertices
        public bool OrigFixed;     // FixedVertexF(v)
        public bool OrigBoundary;  // IsBoundaryVertex in full mesh
        public bool OrigBowtie;    // IsBowtieVertex in full mesh
        public int Component;
        public int Canonical;      // canonical vertex id at same position in full mesh
        public int PointId;        // exact PointIdF(v) if known, else -1
        public double Room;        // MeshRoundingRepair.room_at(v)
        public double MaxLength;   // maxLength_of(v)
    }

    public sealed class PatchTriangle
    {
        public int OrigId;
        public int PatchId;
        public Index3i OrigV;
        public Index3i PatchV;
        public Vector3d A0, A1, A2; // refAnchor
        public double Carry;        // refCarry
        public bool IsDefectDegenerate;
        public bool IsDefectCrossing;
        public bool IsDefectCrossedContact;
        public bool IsContextOnly;  // all 3 corners frozen
        public int Component;
        public double AreaEps;
        public double SizeArea;
        public double MaxLength;
    }

    public sealed class PatchGhost
    {
        public Index3i OrigAt;
        public Vector3d A0, A1, A2;
        public double Carry;
        public List<int> ListedAtOrig = new List<int>();
    }

    public sealed class ExtractedPatch
    {
        public CaseSpec Spec;
        public int RingRadius;
        public int FullVertices, FullTriangles;
        public int TotalDefectClusters;
        public int ChosenClusterDefects;
        public int RemIntersections, RemDegenerate, RemFalseContacts, RemCrossedContacts;
        public bool EvalLimitReached;
        public double GlobalMaxLength, GlobalMaxDrift, SmallestRejectedDrift;
        public double FullBoxDiagonal;
        public double PatchAreaEps;
        public double PatchMaxLength;
        public bool PatchStillFailsRepair;
        public string PatchFailReason;
        public int PatchFailIntersections, PatchFailDegenerate, PatchFailCrossedContacts, PatchFailFalseContacts;
        public List<PatchVertex> Vertices = new List<PatchVertex>();
        public List<PatchTriangle> Triangles = new List<PatchTriangle>();
        public List<PatchGhost> Ghosts = new List<PatchGhost>();
        public List<Index2i> DefectPairsOrig = new List<Index2i>();
        public List<(Vector3d A, Vector3d B)> CrossedEdges = new List<(Vector3d, Vector3d)>();
    }

    public static class PatchExtractor
    {
        const BindingFlags AnyInstance = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance;
        static readonly CultureInfo CI = CultureInfo.InvariantCulture;

        public static string Hex(double d) => BitConverter.DoubleToInt64Bits(d).ToString("x16");
        public static double FromHex(string s) => BitConverter.Int64BitsToDouble(long.Parse(s, NumberStyles.HexNumber, CI));
        static string HexV(Vector3d p) => $"[\"{Hex(p.x)}\",\"{Hex(p.y)}\",\"{Hex(p.z)}\"]";

        public static ExtractedPatch ExtractSmallestFailingPatch(RunOutcome outcome)
        {
            MeshRoundingRepair r = outcome.Repair;
            DMesh3 m = r.Mesh;
            Type T = typeof(MeshRoundingRepair);

            var refAnchor = (Vector3d[])T.GetField("refAnchor", AnyInstance).GetValue(r);
            var refCarry = (double[])T.GetField("refCarry", AnyInstance).GetValue(r);
            var componentOf = (int[])T.GetField("componentOf", AnyInstance).GetValue(r);
            var areaEpsC = (double[])T.GetField("areaEpsC", AnyInstance).GetValue(r);
            var sizeAreaC = (double[])T.GetField("sizeAreaC", AnyInstance).GetValue(r);
            var maxLengthC = (double[])T.GetField("maxLengthC", AnyInstance).GetValue(r);
            var ghostsAt = (IDictionary)T.GetField("ghostsAt", AnyInstance).GetValue(r);
            MethodInfo canonicalM = T.GetMethod("canonical", AnyInstance, null, new[] { typeof(int) }, null);
            MethodInfo roomAtM = T.GetMethod("room_at", AnyInstance);
            MethodInfo isBadM = T.GetMethod("is_bad", AnyInstance, null, new[] { typeof(int) }, null);
            MethodInfo isFixedM = T.GetMethod("is_fixed", AnyInstance);
            MethodInfo intersectingPairsM = T.GetMethod("intersecting_pairs", AnyInstance, null, Type.EmptyTypes, null);
            MethodInfo falseContactsM = T.GetMethod("false_contacts", AnyInstance);
            MethodInfo contactEdgesM = T.GetMethod("contact_edges", AnyInstance);
            MethodInfo isCrossedM = T.GetMethod("is_crossed", AnyInstance);
            MethodInfo hasFlatM = T.GetMethod("has_flat_triangle", AnyInstance);
            MethodInfo openPartsM = T.GetMethod("triangles_of_open_parts", AnyInstance);
            MethodInfo triBoundsM = T.GetMethod("triangle_bounds", AnyInstance);

            double fullDiag = ((AxisAlignedBox3d)triBoundsM.Invoke(r, null)).DiagonalLength;

            // Collect all defects in the full mesh
            var badTris = new HashSet<int>();
            foreach (int tid in m.TriangleIndices())
                if ((bool)isBadM.Invoke(r, new object[] { tid }))
                    badTris.Add(tid);

            var crossPairs = (List<Index2i>)intersectingPairsM.Invoke(r, null);
            var crossTris = new HashSet<int>();
            foreach (Index2i p in crossPairs) { crossTris.Add(p.a); crossTris.Add(p.b); }

            var pointIdF = (Func<int, int>)T.GetField("PointIdF", AnyInstance).GetValue(r);
            var falseContactVerts = new HashSet<int>();
            if (pointIdF != null) {
                var fc = (List<List<int>>)falseContactsM.Invoke(r, null);
                foreach (var g in fc) foreach (int v in g) falseContactVerts.Add(v);
            }

            var crossedContactTris = new HashSet<int>();
            var crossedEdgeList = new List<(Vector3d A, Vector3d B, List<int> Tris)>();
            if (pointIdF != null && outcome.CrossedContacts > 0) {
                var edges = (IList)contactEdgesM.Invoke(r, null);
                var openSet = (HashSet<int>)openPartsM.Invoke(r, null);
                var none = new Vector3d(double.NaN, double.NaN, double.NaN);
                foreach (object e in edges) {
                    var eTris = (List<int>)e.GetType().GetField("Tris").GetValue(e);
                    if (eTris.Exists(t => openSet.Contains(t))) continue;
                    if ((bool)hasFlatM.Invoke(r, new object[] { e })) continue;
                    if ((bool)isCrossedM.Invoke(r, new object[] { e, none, none })) {
                        var ea = (Vector3d)e.GetType().GetField("A").GetValue(e);
                        var eb = (Vector3d)e.GetType().GetField("B").GetValue(e);
                        crossedEdgeList.Add((ea, eb, new List<int>(eTris)));
                        foreach (int t in eTris) crossedContactTris.Add(t);
                    }
                }
            }

            // Build position -> vertices map (for shared positions / contacts)
            var posToVerts = new Dictionary<Vector3d, List<int>>();
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                Vector3d k = new Vector3d(p.x == 0 ? 0 : p.x, p.y == 0 ? 0 : p.y, p.z == 0 ? 0 : p.z);
                if (!posToVerts.TryGetValue(k, out var list)) posToVerts[k] = list = new List<int>();
                list.Add(v);
            }

            // Collect all defect triangles
            var allDefectTris = new HashSet<int>(badTris);
            allDefectTris.UnionWith(crossTris);
            allDefectTris.UnionWith(crossedContactTris);
            foreach (int v in falseContactVerts)
                foreach (int t in m.VtxTrianglesItr(v))
                    allDefectTris.Add(t);

            if (allDefectTris.Count == 0)
                return null;

            // Cluster defect triangles (connected by shared vertex/position or intersecting pair or box overlap within 2*MaxLength)
            var defList = allDefectTris.OrderBy(x => x).ToList();
            var defIdx = new Dictionary<int, int>();
            for (int i = 0; i < defList.Count; ++i) defIdx[defList[i]] = i;
            var parent = Enumerable.Range(0, defList.Count).ToArray();
            int Find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
            void Union(int a, int b) { a = Find(a); b = Find(b); if (a != b) parent[a] = b; }

            var posToDef = new Dictionary<Vector3d, int>();
            for (int i = 0; i < defList.Count; ++i) {
                Index3i tv = m.GetTriangle(defList[i]);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tv[k]);
                    Vector3d pk = new Vector3d(p.x == 0 ? 0 : p.x, p.y == 0 ? 0 : p.y, p.z == 0 ? 0 : p.z);
                    if (posToDef.TryGetValue(pk, out int prev)) Union(i, prev);
                    else posToDef[pk] = i;
                }
            }
            foreach (Index2i p in crossPairs)
                if (defIdx.TryGetValue(p.a, out int ia) && defIdx.TryGetValue(p.b, out int ib))
                    Union(ia, ib);
            foreach (var ce in crossedEdgeList)
                for (int i = 1; i < ce.Tris.Count; ++i)
                    if (defIdx.TryGetValue(ce.Tris[0], out int ia) && defIdx.TryGetValue(ce.Tris[i], out int ib))
                        Union(ia, ib);

            // Also merge defect triangles within 4*MaxLength of each other (when total defects <= 2000)
            if (defList.Count <= 2000) {
                var boxes = defList.Select(t => { var b = m.GetTriBounds(t); b.Expand(2 * r.MaxLength); return b; }).ToArray();
                for (int i = 0; i < defList.Count; ++i)
                    for (int j = i + 1; j < defList.Count; ++j)
                        if (boxes[i].Intersects(boxes[j]))
                            Union(i, j);
            }

            var clusters = new Dictionary<int, List<int>>();
            for (int i = 0; i < defList.Count; ++i) {
                int root = Find(i);
                if (!clusters.TryGetValue(root, out var list)) clusters[root] = list = new List<int>();
                list.Add(defList[i]);
            }

            // Pick the smallest cluster (preferring clusters with geometric defects in a non-inside-out closed component)
            List<int> chosenCluster = clusters.Values
                .OrderBy(c => c.Count)
                .ThenBy(c => c.Min())
                .First();

            // Build patch at ring = 0 first; if MeshRoundingRepair cures it (unlikely) or if ring = 1 is small enough, verify!
            // Note: we extract ring = 0 (only defect corners free) AND check if ring = 0 still fails; if ring = 0 fails,
            // that is the smallest patch that still fails! Wait: we also check ring = 1 to see if moving 1-ring neighbors fails.
            // To be maximally honest and prevent artificial boundary freezing, we pick the smallest ring R in {0, 1}
            // where every cluster vertex's full star is included and all nearby spatial context triangles (within 2.5 * MaxLength) are included.
            // Let's try ring = 0 first; if ring = 0 has <= 60 triangles, let's check if ring = 0 still fails MeshRoundingRepair.
            // Actually, wait: in Step 2A, we want the patch NOT to falsely prove impossibility due to an artificially tiny boundary!
            // If a non-defect vertex lies within 4 * MaxLength of a core vertex, it should also be free!
            // So our natural minimal patch: V_core = corners of chosenCluster (+ vertices at same positions).
            // V_free = V_core UNION all mesh vertices within distance 4 * MaxLength of V_core (topologically connected within 2 hops).
            // Let's test both ring 0 (+ close vertices within 4*MaxLength) and verify it STILL fails MeshRoundingRepair!

            var coreVerts = new HashSet<int>();
            foreach (int t in chosenCluster) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tv[k]);
                    Vector3d pk = new Vector3d(p.x == 0 ? 0 : p.x, p.y == 0 ? 0 : p.y, p.z == 0 ? 0 : p.z);
                    foreach (int u in posToVerts[pk]) coreVerts.Add(u);
                }
            }

            // Expand free vertices to include any vertex within 4*MaxLength of any core vertex (handles tiny necks/clusters cleanly,
            // like the 5-vertex cluster in Handle Neck where 3 are corners of the degenerate triangle and 2 are 2e-9 away!)
            var freeVerts = new HashSet<int>(coreVerts);
            int ringUsed = 0;
            double closeRad = Math.Max(4.0 * r.MaxLength, 1e-12);
            double closeRad2 = closeRad * closeRad;
            var frontier = new Queue<int>(coreVerts);
            int hopCap = 3;
            var distHop = new Dictionary<int, int>();
            foreach (int v in coreVerts) distHop[v] = 0;
            while (frontier.Count > 0 && freeVerts.Count < 64) {
                int v = frontier.Dequeue();
                int d = distHop[v];
                if (d >= hopCap) continue;
                Vector3d pv = m.GetVertex(v);
                foreach (int u in m.VtxVerticesItr(v)) {
                    if (freeVerts.Contains(u)) continue;
                    if (m.GetVertex(u).DistanceSquared(pv) <= closeRad2) {
                        Vector3d pu = m.GetVertex(u);
                        Vector3d pk = new Vector3d(pu.x == 0 ? 0 : pu.x, pu.y == 0 ? 0 : pu.y, pu.z == 0 ? 0 : pu.z);
                        foreach (int w in posToVerts[pk]) {
                            if (freeVerts.Add(w)) {
                                distHop[w] = d + 1;
                                frontier.Enqueue(w);
                                ringUsed = Math.Max(ringUsed, d + 1);
                            }
                        }
                    }
                }
            }

            // Gather star triangles of all freeVerts
            var starTris = new HashSet<int>();
            foreach (int v in freeVerts)
                foreach (int t in m.VtxTrianglesItr(v))
                    starTris.Add(t);
            foreach (int t in chosenCluster)
                starTris.Add(t);

            // Compute expanded AABB of all star triangles (expanded by 2.5 * maxLength of free vertices)
            double maxL = 0;
            foreach (int v in freeVerts)
                maxL = Math.Max(maxL, maxLengthC[componentOf[v]]);
            if (!(maxL > 0)) maxL = r.MaxLength;

            // Spatial context: every triangle whose AABB overlaps ANY star triangle's AABB expanded by 2.5 * maxL
            var starBoxes = new List<AxisAlignedBox3d>(starTris.Count);
            AxisAlignedBox3d unionBox = AxisAlignedBox3d.Empty;
            foreach (int t in starTris) {
                AxisAlignedBox3d b = m.GetTriBounds(t);
                b.Expand(2.5 * maxL);
                starBoxes.Add(b);
                unionBox.Contain(b);
            }

            var contextTris = new HashSet<int>();
            foreach (int tid in m.TriangleIndices()) {
                if (starTris.Contains(tid)) continue;
                AxisAlignedBox3d tb = m.GetTriBounds(tid);
                if (!unionBox.Intersects(tb)) continue;
                foreach (AxisAlignedBox3d sb in starBoxes) {
                    if (sb.Intersects(tb)) {
                        contextTris.Add(tid);
                        break;
                    }
                }
            }

            // Also include any triangle sharing a contact edge at any position of freeVerts
            foreach (var ce in crossedEdgeList) {
                bool touches = ce.Tris.Any(t => starTris.Contains(t));
                if (touches)
                    foreach (int t in ce.Tris)
                        if (!starTris.Contains(t)) contextTris.Add(t);
            }

            var patchTrisSet = new HashSet<int>(starTris);
            patchTrisSet.UnionWith(contextTris);

            // Build patch vertex & triangle lists
            var patch = new ExtractedPatch {
                Spec = outcome.Spec,
                RingRadius = ringUsed,
                FullVertices = m.VertexCount,
                FullTriangles = m.TriangleCount,
                TotalDefectClusters = clusters.Count,
                ChosenClusterDefects = chosenCluster.Count,
                RemIntersections = outcome.Intersections,
                RemDegenerate = outcome.Degenerate,
                RemFalseContacts = outcome.FalseContacts,
                RemCrossedContacts = outcome.CrossedContacts,
                EvalLimitReached = outcome.EvalLimitReached,
                GlobalMaxLength = r.MaxLength,
                GlobalMaxDrift = r.MaxDrift,
                SmallestRejectedDrift = r.SmallestRejectedDrift,
                FullBoxDiagonal = fullDiag,
            };

            var origToPatchV = new Dictionary<int, int>();
            var patchVertOrigIds = new HashSet<int>();
            foreach (int tid in patchTrisSet) {
                Index3i tv = m.GetTriangle(tid);
                patchVertOrigIds.Add(tv.a); patchVertOrigIds.Add(tv.b); patchVertOrigIds.Add(tv.c);
            }

            foreach (int v in patchVertOrigIds.OrderBy(x => x)) {
                int pid = patch.Vertices.Count;
                origToPatchV[v] = pid;
                bool isFree = freeVerts.Contains(v);
                bool inStar = false;
                foreach (int t in m.VtxTrianglesItr(v))
                    if (starTris.Contains(t)) { inStar = true; break; }
                int comp = componentOf[v];
                int canon = (int)canonicalM.Invoke(r, new object[] { v });
                double room = (double)roomAtM.Invoke(r, new object[] { v });
                patch.Vertices.Add(new PatchVertex {
                    OrigId = v,
                    PatchId = pid,
                    Pos = m.GetVertex(v),
                    IsCore = coreVerts.Contains(v),
                    IsFree = isFree,
                    IsBoundary = !isFree && inStar,
                    IsContext = !isFree && !inStar,
                    OrigFixed = (bool)isFixedM.Invoke(r, new object[] { v }),
                    OrigBoundary = m.IsBoundaryVertex(v),
                    OrigBowtie = m.IsBowtieVertex(v),
                    Component = comp,
                    Canonical = canon,
                    PointId = pointIdF != null ? pointIdF(v) : -1,
                    Room = room,
                    MaxLength = maxLengthC[comp]
                });
            }

            double patchAreaEps = 0, patchMaxLength = 0;
            foreach (int tid in patchTrisSet.OrderBy(x => x)) {
                Index3i tv = m.GetTriangle(tid);
                int comp = componentOf[tv.a];
                double aEps = areaEpsC[comp], sArea = sizeAreaC[comp], ml = maxLengthC[comp];
                if (starTris.Contains(tid)) {
                    patchAreaEps = Math.Max(patchAreaEps, aEps);
                    patchMaxLength = Math.Max(patchMaxLength, ml);
                }
                patch.Triangles.Add(new PatchTriangle {
                    OrigId = tid,
                    PatchId = patch.Triangles.Count,
                    OrigV = tv,
                    PatchV = new Index3i(origToPatchV[tv.a], origToPatchV[tv.b], origToPatchV[tv.c]),
                    A0 = refAnchor[3 * tid],
                    A1 = refAnchor[3 * tid + 1],
                    A2 = refAnchor[3 * tid + 2],
                    Carry = refCarry[tid],
                    IsDefectDegenerate = badTris.Contains(tid),
                    IsDefectCrossing = crossTris.Contains(tid),
                    IsDefectCrossedContact = crossedContactTris.Contains(tid),
                    IsContextOnly = !starTris.Contains(tid),
                    Component = comp,
                    AreaEps = aEps,
                    SizeArea = sArea,
                    MaxLength = ml
                });
            }
            patch.PatchAreaEps = patchAreaEps > 0 ? patchAreaEps : areaEpsC[0];
            patch.PatchMaxLength = patchMaxLength > 0 ? patchMaxLength : r.MaxLength;

            // Collect ghosts attached to any free vertex
            var seenGhost = new Dictionary<object, PatchGhost>(ReferenceEqualityComparer.Instance);
            foreach (int v in freeVerts.OrderBy(x => x)) {
                if (ghostsAt.Contains(v)) {
                    foreach (object g in (IEnumerable)ghostsAt[v]) {
                        Type G = g.GetType();
                        if ((bool)G.GetField("lost").GetValue(g)) continue;
                        if (!seenGhost.TryGetValue(g, out var pg)) {
                            pg = new PatchGhost {
                                OrigAt = (Index3i)G.GetField("at").GetValue(g),
                                A0 = (Vector3d)G.GetField("a0").GetValue(g),
                                A1 = (Vector3d)G.GetField("a1").GetValue(g),
                                A2 = (Vector3d)G.GetField("a2").GetValue(g),
                                Carry = (double)G.GetField("carry").GetValue(g),
                            };
                            seenGhost[g] = pg;
                            patch.Ghosts.Add(pg);
                        }
                        pg.ListedAtOrig.Add(v);
                    }
                }
            }

            foreach (Index2i p in crossPairs)
                if (patchTrisSet.Contains(p.a) && patchTrisSet.Contains(p.b))
                    patch.DefectPairsOrig.Add(p);

            foreach (var ce in crossedEdgeList)
                if (ce.Tris.Any(t => starTris.Contains(t)))
                    patch.CrossedEdges.Add((ce.A, ce.B));

            // Verify that MeshRoundingRepair STILL FAILS on this standalone patch!
            VerifyPatchStillFails(patch, r);
            return patch;
        }

        static void VerifyPatchStillFails(ExtractedPatch patch, MeshRoundingRepair origRepair)
        {
            var pm = new DMesh3();
            foreach (var v in patch.Vertices) pm.AppendVertex(v.Pos);
            foreach (var t in patch.Triangles) pm.AppendTriangle(t.PatchV.a, t.PatchV.b, t.PatchV.c);

            // Re-run MeshRoundingRepair on the standalone patch with frozen boundary/context vertices,
            // same MaxLength and same DegenerateAreaDiagonal, ConflictSearch = true!
            var frozen = new HashSet<int>(patch.Vertices.Where(v => !v.IsFree).Select(v => v.PatchId));
            var pr = new MeshRoundingRepair(pm) {
                SharedPositionsTouch = true,
                ConflictSearch = true,
                FixedVertexF = v => frozen.Contains(v),
                FixedHard = true,
                RemoveTinyComponents = false,
                MaxDisplacement = 0,
                UlpFactor = 0,
                AbsoluteTolerance = patch.PatchMaxLength,
                DegenerateArea = origRepair.DegenerateArea,
            };
            // Set DegenerateAreaDiagonal via reflection so areaEps matches full mesh exactly!
            typeof(MeshRoundingRepair).GetField("DegenerateAreaDiagonal", AnyInstance).SetValue(pr, patch.FullBoxDiagonal);
            if (patch.Vertices.Any(v => v.PointId >= 0)) {
                int[] pids = patch.Vertices.Select(v => v.PointId).ToArray();
                Func<int, int> pidFn = v => v < pids.Length ? pids[v] : -1;
                typeof(MeshRoundingRepair).GetField("PointIdF", AnyInstance).SetValue(pr, pidFn);
            }
            bool clean = pr.Apply();
            int crossed = pr.RemainingCrossedContacts;
            // Note: on an open patch, contact_order_stage ignores open parts! So check ContactEdgeOrder directly on patch crossed edges if applicable.
            int manualCrossed = 0;
            if (patch.RemCrossedContacts > 0)
                manualCrossed = CountCrossedContactEdgesOnPatch(pm, patch);

            patch.PatchFailIntersections = pr.RemainingIntersections;
            patch.PatchFailDegenerate = pr.RemainingDegenerate;
            patch.PatchFailFalseContacts = pr.RemainingFalseContacts;
            patch.PatchFailCrossedContacts = Math.Max(crossed, manualCrossed);
            patch.PatchStillFailsRepair = !clean || manualCrossed > 0;
            patch.PatchFailReason = $"clean={clean} I={pr.RemainingIntersections} D={pr.RemainingDegenerate} FC={pr.RemainingFalseContacts} CC={patch.PatchFailCrossedContacts}";
        }

        // Check crossed contact edges directly (ignoring open-rim edges where sum(dir) != 0)
        public static int CountCrossedContactEdgesOnPatch(DMesh3 mesh, ExtractedPatch patch = null)
        {
            var edges = new Dictionary<(Vector3d, Vector3d), List<(int Dir, Vector3d Far)>>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i f = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) {
                    Vector3d a = mesh.GetVertex(f[j]), b = mesh.GetVertex(f[(j + 1) % 3]);
                    Vector3d ka = new Vector3d(a.x == 0 ? 0 : a.x, a.y == 0 ? 0 : a.y, a.z == 0 ? 0 : a.z);
                    Vector3d kb = new Vector3d(b.x == 0 ? 0 : b.x, b.y == 0 ? 0 : b.y, b.z == 0 ? 0 : b.z);
                    int cmp = ComparePos(ka, kb);
                    if (cmp == 0) continue;
                    int dir = cmp < 0 ? 1 : -1;
                    var key = dir > 0 ? (ka, kb) : (kb, ka);
                    if (!edges.TryGetValue(key, out var list)) edges[key] = list = new List<(int, Vector3d)>();
                    list.Add((dir, mesh.GetVertex(f[(j + 2) % 3])));
                }
            }
            int bad = 0;
            foreach (var kv in edges) {
                if (kv.Value.Count <= 2) continue;
                int sum = kv.Value.Sum(x => x.Dir);
                if (sum != 0) continue; // open rim edge
                if (HasFlat(kv.Key.Item1, kv.Key.Item2, kv.Value)) continue;
                if (!Alternates(kv.Key.Item1, kv.Key.Item2, kv.Value)) bad++;
            }
            return bad;
        }

        static int ComparePos(Vector3d a, Vector3d b)
        {
            int c = a.x.CompareTo(b.x);
            if (c == 0) c = a.y.CompareTo(b.y);
            return c != 0 ? c : a.z.CompareTo(b.z);
        }

        static Vector2d Drop(Vector3d p, int axis) => axis == 0 ? new Vector2d(p.y, p.z) : axis == 1 ? new Vector2d(p.x, p.z) : new Vector2d(p.x, p.y);

        static bool HasFlat(Vector3d a, Vector3d b, List<(int Dir, Vector3d Far)> around)
        {
            foreach (var item in around) {
                bool flat = true;
                for (int k = 0; k < 3 && flat; ++k)
                    flat = ExactPredicates.Orient2d(Drop(a, k), Drop(b, k), Drop(item.Far, k)) == 0;
                if (flat) return true;
            }
            return false;
        }

        static bool SameSide(Vector3d a, Vector3d b, Vector3d p, Vector3d q)
        {
            for (int k = 0; k < 3; ++k) {
                double s = ExactPredicates.Orient2d(Drop(a, k), Drop(b, k), Drop(p, k));
                double t = ExactPredicates.Orient2d(Drop(a, k), Drop(b, k), Drop(q, k));
                if (s != 0 && t != 0) return (s > 0) == (t > 0);
            }
            return true;
        }

        static bool Alternates(Vector3d a, Vector3d b, List<(int Dir, Vector3d Far)> around)
        {
            Vector3d first = around[0].Far;
            int Part(Vector3d p) {
                double s = ExactPredicates.Orient3d(a, b, first, p);
                return s > 0 ? 1 : s < 0 ? 3 : SameSide(a, b, first, p) ? 0 : 2;
            }
            int Compare(Vector3d p, Vector3d q) {
                int x = Part(p), y = Part(q);
                return x != y ? x.CompareTo(y) : (x & 1) == 0 ? 0 : -Math.Sign(ExactPredicates.Orient3d(a, b, p, q));
            }
            var sorted = around.ToList();
            sorted.Sort((p, q) => Compare(p.Far, q.Far));
            int w = 0, lo = int.MaxValue, hi = int.MinValue;
            for (int i = 0; i < sorted.Count; ) {
                int j = i;
                for (; j < sorted.Count && Compare(sorted[i].Far, sorted[j].Far) == 0; ++j)
                    w += sorted[j].Dir;
                lo = Math.Min(lo, w);
                hi = Math.Max(hi, w);
                i = j;
            }
            return hi - lo <= 1;
        }

        public static string ToJson(ExtractedPatch p)
        {
            var sb = new StringBuilder();
            sb.Append("{\n");
            sb.Append($"  \"id\": \"{p.Spec.Id}\",\n");
            sb.Append($"  \"source\": \"{p.Spec.Source}\",\n");
            sb.Append($"  \"family\": \"{p.Spec.Family}\",\n");
            sb.Append($"  \"params\": \"{p.Spec.Params}\",\n");
            sb.Append($"  \"is_canary\": {(p.Spec.IsCanary ? "true" : "false")},\n");
            sb.Append($"  \"canary_role\": \"{p.Spec.CanaryRole ?? ""}\",\n");
            sb.Append($"  \"ring_radius\": {p.RingRadius},\n");
            sb.Append($"  \"full_vertices\": {p.FullVertices}, \"full_triangles\": {p.FullTriangles},\n");
            sb.Append($"  \"patch_vertices\": {p.Vertices.Count}, \"patch_triangles\": {p.Triangles.Count},\n");
            sb.Append($"  \"free_vertices\": {p.Vertices.Count(v => v.IsFree)}, \"core_vertices\": {p.Vertices.Count(v => v.IsCore)},\n");
            sb.Append($"  \"total_defect_clusters\": {p.TotalDefectClusters}, \"chosen_cluster_defects\": {p.ChosenClusterDefects},\n");
            sb.Append($"  \"rem_intersections\": {p.RemIntersections}, \"rem_degenerate\": {p.RemDegenerate}, \"rem_false_contacts\": {p.RemFalseContacts}, \"rem_crossed_contacts\": {p.RemCrossedContacts},\n");
            sb.Append($"  \"eval_limit_reached\": {(p.EvalLimitReached ? "true" : "false")},\n");
            sb.Append($"  \"patch_still_fails_repair\": {(p.PatchStillFailsRepair ? "true" : "false")},\n");
            sb.Append($"  \"patch_fail_reason\": \"{p.PatchFailReason}\",\n");
            sb.Append($"  \"global_max_length_hex\": \"{Hex(p.GlobalMaxLength)}\", \"global_max_length\": {p.GlobalMaxLength.ToString("R", CI)},\n");
            sb.Append($"  \"global_max_drift_hex\": \"{Hex(p.GlobalMaxDrift)}\", \"global_max_drift\": {p.GlobalMaxDrift.ToString("R", CI)},\n");
            sb.Append($"  \"smallest_rejected_drift\": {(double.IsFinite(p.SmallestRejectedDrift) ? p.SmallestRejectedDrift.ToString("R", CI) : "null")},\n");
            sb.Append($"  \"full_box_diagonal_hex\": \"{Hex(p.FullBoxDiagonal)}\", \"full_box_diagonal\": {p.FullBoxDiagonal.ToString("R", CI)},\n");
            sb.Append($"  \"patch_area_eps_hex\": \"{Hex(p.PatchAreaEps)}\", \"patch_area_eps\": {p.PatchAreaEps.ToString("R", CI)},\n");
            sb.Append($"  \"patch_max_length_hex\": \"{Hex(p.PatchMaxLength)}\", \"patch_max_length\": {p.PatchMaxLength.ToString("R", CI)},\n");

            sb.Append("  \"defect_pairs_orig\": [");
            sb.Append(string.Join(",", p.DefectPairsOrig.Select(x => $"[{x.a},{x.b}]")));
            sb.Append("],\n");

            sb.Append("  \"crossed_edges\": [");
            sb.Append(string.Join(",", p.CrossedEdges.Select(e => $"[{HexV(e.A)},{HexV(e.B)}]")));
            sb.Append("],\n");

            sb.Append("  \"vertices\": [\n");
            for (int i = 0; i < p.Vertices.Count; ++i) {
                var v = p.Vertices[i];
                sb.Append($"    {{\"pid\":{v.PatchId},\"oid\":{v.OrigId},\"p\":{HexV(v.Pos)},\"pf\":[{v.Pos.x.ToString("R", CI)},{v.Pos.y.ToString("R", CI)},{v.Pos.z.ToString("R", CI)}],\"core\":{(v.IsCore ? "true" : "false")},\"free\":{(v.IsFree ? "true" : "false")},\"bnd\":{(v.IsBoundary ? "true" : "false")},\"ctx\":{(v.IsContext ? "true" : "false")},\"orig_fixed\":{(v.OrigFixed ? "true" : "false")},\"orig_bnd\":{(v.OrigBoundary ? "true" : "false")},\"orig_bowtie\":{(v.OrigBowtie ? "true" : "false")},\"comp\":{v.Component},\"canon\":{v.Canonical},\"point_id\":{v.PointId},\"room_hex\":\"{Hex(v.Room)}\",\"room\":{v.Room.ToString("R", CI)},\"ml_hex\":\"{Hex(v.MaxLength)}\",\"ml\":{v.MaxLength.ToString("R", CI)}}}");
                if (i + 1 < p.Vertices.Count) sb.Append(",");
                sb.Append("\n");
            }
            sb.Append("  ],\n  \"triangles\": [\n");
            for (int i = 0; i < p.Triangles.Count; ++i) {
                var t = p.Triangles[i];
                sb.Append($"    {{\"pid\":{t.PatchId},\"oid\":{t.OrigId},\"pv\":[{t.PatchV.a},{t.PatchV.b},{t.PatchV.c}],\"ov\":[{t.OrigV.a},{t.OrigV.b},{t.OrigV.c}],\"anchors\":[{HexV(t.A0)},{HexV(t.A1)},{HexV(t.A2)}],\"carry_hex\":\"{Hex(t.Carry)}\",\"carry\":{t.Carry.ToString("R", CI)},\"deg\":{(t.IsDefectDegenerate ? "true" : "false")},\"cross\":{(t.IsDefectCrossing ? "true" : "false")},\"cc\":{(t.IsDefectCrossedContact ? "true" : "false")},\"ctx\":{(t.IsContextOnly ? "true" : "false")},\"comp\":{t.Component},\"aeps_hex\":\"{Hex(t.AreaEps)}\",\"ml_hex\":\"{Hex(t.MaxLength)}\"}}");
                if (i + 1 < p.Triangles.Count) sb.Append(",");
                sb.Append("\n");
            }
            sb.Append("  ],\n  \"ghosts\": [\n");
            for (int i = 0; i < p.Ghosts.Count; ++i) {
                var g = p.Ghosts[i];
                sb.Append($"    {{\"at\":[{g.OrigAt.a},{g.OrigAt.b},{g.OrigAt.c}],\"anchors\":[{HexV(g.A0)},{HexV(g.A1)},{HexV(g.A2)}],\"carry_hex\":\"{Hex(g.Carry)}\",\"carry\":{g.Carry.ToString("R", CI)},\"listed_at\":[{string.Join(",", g.ListedAtOrig)}]}}");
                if (i + 1 < p.Ghosts.Count) sb.Append(",");
                sb.Append("\n");
            }
            sb.Append("  ]\n}\n");
            return sb.ToString();
        }
    }
}
