using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // the complex output, material extraction and face provenance
    public sealed partial class ExactMeshPartition
    {
        TriangleProvenance provenance_of(ExactMeshArrangement arr, int arrTriIdx, bool isFlipped)
        {
            var it = arr.Triangles[arrTriIdx];
            int m = it.Mesh, tid = it.Tid;
            bool inputFlipped = false;
            if (arr.Meshes[m] != Inputs[m]) {
                Index3i orig = Inputs[m].GetTriangle(tid);
                Index3i used = arr.Meshes[m].GetTriangle(tid);
                inputFlipped = orig.a != used.a || orig.b != used.b || orig.c != used.c;
            }
            return new TriangleProvenance { MeshIndex = m, SourceTriangle = tid, Reversed = isFlipped ^ inputFlipped };
        }

        bool build_complex_output(
            List<Index2i> sheetKeys, Vector3d[] pos, Index3i[] tris, int[] sheets, TriangleProvenance[] prov,
            bool setFailureState = true, bool forceFailForTest = false)
        {
            var complex = new NTMesh3();
            complex.EnableTriangleGroups(0);

            var gToC = new int[pos.Length];
            for (int i = 0; i < gToC.Length; ++i) gToC[i] = -1;

            // Mark referenced vertices and append in deterministic ascending global vertex ID order.
            var used = new bool[pos.Length];
            for (int i = 0; i < tris.Length; ++i) {
                used[tris[i].a] = true;
                used[tris[i].b] = true;
                used[tris[i].c] = true;
            }
            for (int g = 0; g < pos.Length; ++g)
                if (used[g]) gToC[g] = complex.AppendVertex(pos[g]);

            var ifaceList = new List<Index2i>(tris.Length);
            var provList = TrackFaceProvenance ? new List<TriangleProvenance>(tris.Length) : null;
            var matIds = new List<int>();

            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = tris[i];
                int tid = complex.AppendTriangle(gToC[t.a], gToC[t.b], gToC[t.c], sheets[i]);
                if (tid < 0 || forceFailForTest)
                    return setFailureState
                        ? fail(PartitionStatus.RoundingNotClean, "NTMesh3 failed to append complex triangle (degenerate face or vertex valence limit exceeded)")
                        : false;
                while (ifaceList.Count <= tid) ifaceList.Add(new Index2i(0, 0));
                Index2i sk = sheetKeys[sheets[i]];
                ifaceList[tid] = sk;
                if (sk.a > 0) add_sorted_unique(matIds, sk.a);
                if (sk.b > 0) add_sorted_unique(matIds, sk.b);
                if (provList != null) {
                    while (provList.Count <= tid) provList.Add(TriangleProvenance.None);
                    provList[tid] = prov[i];
                }
            }

            Complex = complex;
            InterfaceMaterials = ifaceList.ToArray();
            ResultProvenance = provList != null ? provList.ToArray() : null;
            MaterialIds = matIds.ToArray();
            if (Rule == PartitionMaterialRule.ExactOccupancyMask && OccupancyMaskOfMaterial != null) {
                var liveMasks = new Dictionary<int, bool[]>(matIds.Count);
                for (int i = 0; i < matIds.Count; ++i) {
                    int m = matIds[i];
                    bool[] mask;
                    if (OccupancyMaskOfMaterial.TryGetValue(m, out mask))
                        liveMasks[m] = mask;
                }
                OccupancyMaskOfMaterial = liveMasks;
            }
            return true;
        }

        /// <summary>
        /// Extracts the closed, 2-manifold <see cref="DMesh3"/> for a single material ID (<c>materialId &gt; 0</c>)
        /// with outward normals and bit-identical vertex coordinates on shared interfaces. Self-contacting non-manifold
        /// edges or pinch vertices of the same material are split deterministically so the returned mesh is always 2-manifold.
        /// </summary>
        /// <param name="materialId">Positive material ID to extract.</param>
        /// <returns>Closed 2-manifold <see cref="DMesh3"/> (empty if <see cref="Complex"/> is null or the material is absent).</returns>
        public DMesh3 ExtractMaterial(int materialId)
        {
            if (Status != PartitionStatus.Success || Complex == null || InterfaceMaterials == null || materialId <= 0)
                return DMesh3.WithoutNormals();
            return extract_material(Complex, InterfaceMaterials, materialId);
        }

        internal static DMesh3 extract_material(NTMesh3 complex, Index2i[] materials, int materialId)
        {
            var matTris = new List<Index3i>();
            int maxCT = complex.MaxTriangleID;
            for (int tid = 0; tid < maxCT; ++tid) {
                if (!complex.IsTriangle(tid)) continue;
                Index2i im = materials[tid];
                if (im.a == materialId) {
                    matTris.Add(complex.GetTriangle(tid));
                } else if (im.b == materialId) {
                    Index3i t = complex.GetTriangle(tid);
                    matTris.Add(new Index3i(t.a, t.c, t.b));
                }
            }
            return build_manifold(complex, matTris);
        }

        // triangles with corners in complex as a mesh of their own, separated where they touch themselves (also for ToleranceBandBoolean). A closed surface
        // stays closed; an open one (a wall between two materials) can have a sheet that ends at an edge where others go on. onePass is for the cavity check:
        // a closed surface then stays open where its sheets do not alternate around an edge
        [MethodImpl(JitHints.Optimize)]
        internal static DMesh3 build_manifold(NTMesh3 complex, List<Index3i> matTris, bool onePass = false)
        {
            var result = DMesh3.WithoutNormals();
            if (matTris.Count == 0)
                return result;

            // Build strictly 2-manifold DMesh3 by pairing non-manifold self-contact edges via exact double Orient3d radial order.
            int nT = matTris.Count;
            var slotParent = new int[3 * nT];
            for (int i = 0; i < slotParent.Length; ++i) slotParent[i] = i;

            long[] edgeKeys;
            int[] edgeTri;
            ExactMeshEdgeGroups.GroupEdges(nT, (t) => matTris[t], out edgeKeys, out edgeTri);

            var nmEdgeUV = new List<Index2i>();
            var nmEdgePairs = new List<List<Index2i>>();
            var groupList = new List<int>();
            for (int g0 = 0, g1; g0 < edgeKeys.Length; g0 = g1) {
                long key = edgeKeys[g0];
                g1 = g0 + 1;
                while (g1 < edgeKeys.Length && edgeKeys[g1] == key) g1++;
                int u = (int)(key >> 32), v = (int)(key & 0xFFFFFFFFL);
                groupList.Clear();
                for (int g = g0; g < g1; ++g)
                    if (groupList.Count == 0 || groupList[groupList.Count - 1] != edgeTri[g])
                        groupList.Add(edgeTri[g]);

                if (groupList.Count == 2) {
                    int ta = groupList[0], tb = groupList[1];
                    if (tri_runs(matTris[ta], u, v) != tri_runs(matTris[tb], u, v)) {
                        uf_union(slotParent, slot_of(matTris[ta], ta, u), slot_of(matTris[tb], tb, u));
                        uf_union(slotParent, slot_of(matTris[ta], ta, v), slot_of(matTris[tb], tb, v));
                    }
                } else if (groupList.Count > 2) {
                    var pairs = new List<Index2i>(groupList.Count / 2);
                    pair_nonmanifold_rounded_edge(complex, matTris, groupList, u, v, slotParent, pairs, onePass);
                    // a sheet that ends here is separated like a pair (none in a closed surface)
                    int pairCount = pairs.Count;
                    for (int i = 0; 2 * pairCount < groupList.Count && i < groupList.Count; ++i) {
                        bool paired = false;
                        for (int pi = 0; pi < pairCount && !paired; ++pi)
                            paired = pairs[pi].a == groupList[i] || pairs[pi].b == groupList[i];
                        if (!paired)
                            pairs.Add(new Index2i(groupList[i], -1));
                    }
                    if (pairs.Count > 1) {
                        nmEdgeUV.Add(new Index2i(u, v));
                        nmEdgePairs.Add(pairs);
                    }
                }
            }

            // Assign deterministic vertex IDs to each corner slot class. Because slotParent starts per-corner (3 * nT)
            // and only unions corners across paired edges (with colliding pairs split at distinct midpoints below),
            // every vertex class of a closed extracted material forms a single connected umbrella (never a bowtie).
            int[] vids, rootSlot;
            int vertexCount = ExactMeshEdgeGroups.NumberClasses(slotParent, out vids, out rootSlot);
            for (int vid = 0; vid < vertexCount; ++vid) {
                int s0 = rootSlot[vid];
                int cVid = matTris[s0 / 3][s0 % 3];
                result.AppendVertex(complex.GetVertex(cVid));
            }

            // Where a single material touches itself along an edge and its surface reconnects around both endpoints,
            // distinct pairs receive the same two DMesh3 vertex IDs. Split each colliding pair at its own midpoint vertex
            // (identical coordinates, matching ExactMeshBoolean.assemble) so every edge has valence 2 and the mesh stays closed.
            var splitAt = new Dictionary<int, int>();
            for (int ni = 0; ni < nmEdgeUV.Count; ++ni) {
                int nmU = nmEdgeUV[ni].a, nmV = nmEdgeUV[ni].b;
                List<Index2i> nmPairs = nmEdgePairs[ni];
                var byVertEdge = new Dictionary<long, List<Index2i>>(EdgeKeyComparer.Instance);
                var groups = new List<List<Index2i>>();
                for (int pi = 0; pi < nmPairs.Count; ++pi) {
                    Index2i pair = nmPairs[pi];
                    int va = vids[slot_of(matTris[pair.a], pair.a, nmU)];
                    int vb = vids[slot_of(matTris[pair.a], pair.a, nmV)];
                    long eKey = ExactMeshArrangement.EdgeKey(va, vb);
                    List<Index2i> grp;
                    if (!byVertEdge.TryGetValue(eKey, out grp)) {
                        byVertEdge[eKey] = grp = new List<Index2i>();
                        groups.Add(grp);
                    }
                    grp.Add(pair);
                }
                for (int gi = 0; gi < groups.Count; ++gi) {
                    var grp = groups[gi];
                    if (grp.Count < 2) continue;
                    Vector3d mid = 0.5 * complex.GetVertex(nmU) + 0.5 * complex.GetVertex(nmV);
                    for (int pi = 0; pi < grp.Count; ++pi) {
                        Index2i pair = grp[pi];
                        int mVid = result.AppendVertex(mid);
                        for (int side = 0; side < 2; ++side) {
                            int t = side == 0 ? pair.a : pair.b;
                            if (t < 0) continue;
                            int ku = slot_of(matTris[t], t, nmU) - 3 * t;
                            int kv = slot_of(matTris[t], t, nmV) - 3 * t;
                            int k = ((ku + 1) % 3 == kv) ? ku : kv;
                            splitAt[3 * t + k] = mVid;
                        }
                    }
                }
            }

            var poly = new List<int>(6);
            for (int t = 0; t < nT; ++t) {
                poly.Clear();
                int first = -1;
                for (int k = 0; k < 3; ++k) {
                    poly.Add(vids[3 * t + k]);
                    int mVid;
                    if (splitAt.TryGetValue(3 * t + k, out mVid)) {
                        if (first < 0) first = poly.Count;
                        poly.Add(mVid);
                    }
                }
                if (first < 0) {
                    int tid = result.AppendTriangle(poly[0], poly[1], poly[2]);
                    if (tid < 0) {
                        Index3i mt = matTris[t];
                        int la = result.AppendVertex(complex.GetVertex(mt.a));
                        int lb = result.AppendVertex(complex.GetVertex(mt.b));
                        int lc = result.AppendVertex(complex.GetVertex(mt.c));
                        result.AppendTriangle(la, lb, lc);
                    }
                } else {
                    int pn = poly.Count;
                    for (int j = 1; j + 1 < pn; ++j)
                        result.AppendTriangle(poly[first], poly[(first + j) % pn], poly[(first + j + 1) % pn]);
                }
            }

            return result;
        }

        // Pairs the sheets around an edge of complex and joins their corners in slotParent. Without onePass the sheets that are left after a round are
        // paired again until none can be joined (the directions of a clean material alternate, so all are joined at once; those of an open wall or
        // of a rounding that is not clean need not); what is left then runs one way.
        internal static void pair_nonmanifold_rounded_edge(NTMesh3 complex, List<Index3i> tris, List<int> list, int u, int v, int[] slotParent, List<Index2i> outPairs, bool onePass)
        {
            int first = outPairs.Count;
            pair_sheets_on_doubles(complex, null, tris, list, u, v, outPairs, onePass);
            for (int i = first; i < outPairs.Count; ++i) {
                int ta = outPairs[i].a, tb = outPairs[i].b;
                uf_union(slotParent, slot_of(tris[ta], ta, u), slot_of(tris[tb], tb, u));
                uf_union(slotParent, slot_of(tris[ta], ta, v), slot_of(tris[tb], tb, v));
            }
        }
    }
}
