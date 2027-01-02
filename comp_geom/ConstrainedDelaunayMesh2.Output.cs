// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

// Constrained Delaunay builder: region classification, refinement set-up and the output mesh
namespace g3
{
    public partial class ConstrainedDelaunayMesh2
    {
        internal partial class Builder
        {
            internal void RingParity(out int[] state, out List<int> setSingle, out List<int[]> setMulti, out bool[] inside, out List<int[]> overlaps)
            {
                int slots = k.TriangleSlots;
                int baseRings = input.Rings != null ? input.Rings.Count : 0;
                if (baseRings == 0 && regionRings == 0) {
                    state = new int[slots];
                    setSingle = new List<int>(1) { -1 };
                    setMulti = null;
                    inside = new[] { !OuterRingsCollapsed };
                    overlaps = new List<int[]>();
                    return;
                }
                int totalRings = ringIsHole != null ? ringIsHole.Length : baseRings;

                // per constraint: the rings it toggles (odd multiplicity), inline for 0/1/2 rings (zero per-edge int[] allocations)
                // togA[c] == -1: empty; togA[c] >= 0 && togB[c] == -1: { togA[c] }; togA[c] >= 0 && togB[c] >= 0: { togA[c], togB[c] } sorted;
                // togA[c] == -2: multiToggles[-togB[c] - 2] (length >= 3, sorted)
                int segCount = k.Sources.Count;
                var togA = new int[segCount];
                var togB = new int[segCount];
                List<int[]> multiToggles = null;
                List<int> scratch = null, oddBuf = null;
                var compactSources = sources.Items;
                for (int c = 0; c < segCount; ++c) {
                    var srcs = k.Sources[c];
                    int sc = srcs.Count;
                    if (sc == 0) { togA[c] = -1; togB[c] = -1; continue; }
                    if (sc == 1) {
                        int r0 = compactSources[srcs[0]].Ring;
                        togA[c] = r0; togB[c] = -1;
                        continue;
                    }
                    if (sc == 2) {
                        int r0 = compactSources[srcs[0]].Ring, r1 = compactSources[srcs[1]].Ring;
                        if (r0 < 0) { togA[c] = r1; togB[c] = -1; }
                        else if (r1 < 0) { togA[c] = r0; togB[c] = -1; }
                        else if (r0 == r1) { togA[c] = -1; togB[c] = -1; }
                        else if (r0 < r1) { togA[c] = r0; togB[c] = r1; }
                        else { togA[c] = r1; togB[c] = r0; }
                        continue;
                    }
                    if (scratch == null) { scratch = new List<int>(sc); oddBuf = new List<int>(sc); }
                    scratch.Clear();
                    for (int si = 0; si < sc; ++si) {
                        int ring = compactSources[srcs[si]].Ring;
                        if (ring >= 0) scratch.Add(ring);
                    }
                    if (scratch.Count == 0) { togA[c] = -1; togB[c] = -1; continue; }
                    if (scratch.Count == 1) { togA[c] = scratch[0]; togB[c] = -1; continue; }
                    scratch.Sort();
                    oddBuf.Clear();
                    for (int i = 0; i < scratch.Count; ) {
                        int r = scratch[i], j = i + 1;
                        while (j < scratch.Count && scratch[j] == r) ++j;
                        if (((j - i) & 1) == 1) oddBuf.Add(r);
                        i = j;
                    }
                    if (oddBuf.Count == 0) { togA[c] = -1; togB[c] = -1; }
                    else if (oddBuf.Count == 1) { togA[c] = oddBuf[0]; togB[c] = -1; }
                    else if (oddBuf.Count == 2) { togA[c] = oddBuf[0]; togB[c] = oddBuf[1]; }
                    else {
                        if (multiToggles == null) multiToggles = new List<int[]>();
                        int mi = multiToggles.Count;
                        multiToggles.Add(oddBuf.ToArray());
                        togA[c] = -2;
                        togB[c] = -(mi + 2);
                    }
                }

                // the rings each triangle lies inside of (odd parity), by a breadth-first search from the outside; sets are interned:
                // setSingle[si] == -1: empty; >= 0: singleton { setSingle[si] }; <= -2: multi-ring set setMulti[-setSingle[si] - 2] (length >= 2)
                var setSingleLocal = new List<int>(Math.Min(totalRings + 1, 16)) { -1 };
                List<int[]> setMultiLocal = null;
                var singleSetId = new int[totalRings];
                for (int r = 0; r < totalRings; ++r) singleSetId[r] = -1;
                Dictionary<int[], int> multiIndex = null;
                int InternSingle(int r)
                {
                    int id = singleSetId[r];
                    if (id >= 0) return id;
                    id = setSingleLocal.Count;
                    setSingleLocal.Add(r);
                    singleSetId[r] = id;
                    return id;
                }
                int InternMulti(int[] set)
                {
                    if (multiIndex == null) multiIndex = new Dictionary<int[], int>(IntArrayComparer.Instance);
                    if (!multiIndex.TryGetValue(set, out int id)) {
                        if (setMultiLocal == null) setMultiLocal = new List<int[]>();
                        int mi = setMultiLocal.Count;
                        setMultiLocal.Add(set);
                        id = setSingleLocal.Count;
                        setSingleLocal.Add(-(mi + 2));
                        multiIndex.Add(set, id);
                    }
                    return id;
                }

                state = new int[slots];
                for (int t = 0; t < slots; ++t) state[t] = -1;
                var queue = new Queue<int>();
                for (int t = 0; t < slots; ++t) if (k.IsGhost(t)) { state[t] = 0; queue.Enqueue(t); }
                Dictionary<long, int> xorCache = null;
                List<int> xorBuf = null;
                var curTmp = new int[1];
                var togTmp1 = new int[1];
                var togTmp2 = new int[2];
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    int st = state[t];
                    int curS = setSingleLocal[st];
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j, t2 = k.H[e] / 3;
                        if (state[t2] >= 0) continue;
                        int c = k.Seg[e];
                        int ta = c < 0 ? -1 : togA[c];
                        if (ta == -1) {
                            state[t2] = st;
                        } else {
                            int tb = togB[c];
                            int s2;
                            if (curS == -1 && ta >= 0 && tb == -1) s2 = InternSingle(ta);
                            else if (curS >= 0 && ta >= 0 && tb == -1 && curS == ta) s2 = 0;
                            else if (curS >= 0 && ta >= 0 && tb >= 0 && curS == ta) s2 = InternSingle(tb);
                            else if (curS >= 0 && ta >= 0 && tb >= 0 && curS == tb) s2 = InternSingle(ta);
                            else {
                                if (xorCache == null) xorCache = new Dictionary<long, int>(PairKeys.Comparer);
                                long key = ((long)st << 32) | (uint)c;
                                if (!xorCache.TryGetValue(key, out s2)) {
                                    int[] curArr;
                                    if (curS == -1) curArr = EmptyInts;
                                    else if (curS >= 0) { curTmp[0] = curS; curArr = curTmp; }
                                    else curArr = setMultiLocal[-curS - 2];

                                    int[] togArr;
                                    if (ta == -2) togArr = multiToggles[-tb - 2];
                                    else if (tb == -1) { togTmp1[0] = ta; togArr = togTmp1; }
                                    else { togTmp2[0] = ta; togTmp2[1] = tb; togArr = togTmp2; }

                                    if (xorBuf == null) xorBuf = new List<int>(curArr.Length + togArr.Length);
                                    XorInto(curArr, togArr, xorBuf);
                                    if (xorBuf.Count == 0) s2 = 0;
                                    else if (xorBuf.Count == 1) s2 = InternSingle(xorBuf[0]);
                                    else s2 = InternMulti(xorBuf.ToArray());
                                    xorCache.Add(key, s2);
                                }
                            }
                            state[t2] = s2;
                        }
                        queue.Enqueue(t2);
                    }
                }

                setSingle = setSingleLocal;
                setMulti = setMultiLocal;
                int setCount = setSingleLocal.Count;
                var used = new bool[setCount];
                for (int t = 0; t < slots; ++t) if (!k.IsGhost(t)) used[state[t]] = true;

                // per ring: the rings that contain everything inside it (itself included), the intersection of the sets it is in.
                // A ring appearing in a used singleton set { r } has container intersection { r } (soloRing[r] = true) and needs no HashSet.
                // For multi-ring sets when regionRings > 0, domainMulti caches the prefix of rings < baseRings.
                int[][] domainMulti = null;
                if (regionRings > 0 && setMultiLocal != null) {
                    domainMulti = new int[setMultiLocal.Count][];
                    for (int mi = 0; mi < setMultiLocal.Count; ++mi) {
                        var set = setMultiLocal[mi];
                        if (set[set.Length - 1] < baseRings) { domainMulti[mi] = set; continue; }
                        int kept = 0;
                        while (kept < set.Length && set[kept] < baseRings) ++kept;
                        if (kept == 0) domainMulti[mi] = EmptyInts;
                        else {
                            var d = new int[kept];
                            Array.Copy(set, d, kept);
                            domainMulti[mi] = d;
                        }
                    }
                }
                var soloRing = new bool[baseRings];
                HashSet<int>[] containers = null;
                for (int si = 0; si < setCount; ++si) {
                    if (!used[si]) continue;
                    int ss = setSingleLocal[si];
                    if (ss == -1) continue;
                    if (ss >= 0) {
                        if (ss < baseRings) soloRing[ss] = true;
                        continue;
                    }
                    int mi = -ss - 2;
                    var dr = domainMulti != null ? domainMulti[mi] : setMultiLocal[mi];
                    if (dr.Length == 0) continue;
                    if (dr.Length == 1) { soloRing[dr[0]] = true; continue; }
                    if (containers == null) containers = new HashSet<int>[baseRings];
                    for (int ri = 0; ri < dr.Length; ++ri) {
                        int r = dr[ri];
                        if (soloRing[r]) continue;
                        if (containers[r] == null) containers[r] = new HashSet<int>(dr);
                        else containers[r].IntersectWith(dr);
                    }
                }
                inside = new bool[setCount];
                overlaps = new List<int[]>();
                for (int si = 0; si < setCount; ++si) {
                    int ss = setSingleLocal[si];
                    if (ss == -1) { inside[si] = outerRings == 0 && !OuterRingsCollapsed; continue; }
                    if (ss >= 0) {
                        inside[si] = ss < baseRings ? !ringIsHole[ss] : (outerRings == 0 && !OuterRingsCollapsed);
                        continue;
                    }
                    int mi = -ss - 2;
                    var rings = domainMulti != null ? domainMulti[mi] : setMultiLocal[mi];
                    if (rings.Length == 0) { inside[si] = outerRings == 0 && !OuterRingsCollapsed; continue; }
                    if (rings.Length == 1) { inside[si] = !ringIsHole[rings[0]]; continue; }
                    int pick = -1;
                    for (int ri = 0; ri < rings.Length; ++ri) {
                        int r = rings[ri];
                        if (soloRing[r] || containers == null || containers[r] == null) continue;
                        var cr = containers[r];
                        bool allIn = true;
                        for (int qi = 0; qi < rings.Length; ++qi)
                            if (!cr.Contains(rings[qi])) { allIn = false; break; }
                        if (allIn && r > pick) pick = r;
                    }
                    if (pick < 0) {
                        pick = rings[rings.Length - 1];   // sorted ascending
                        if (used[si]) overlaps.Add(rings);
                    }
                    inside[si] = !ringIsHole[pick];
                }
            }

            /// <summary> per triangle slot: in the domain by ring parity (hole seeds not applied); for the refinement's tag check, after the
            /// refinement constrained the hull of a hull domain </summary>
            internal bool[] InsideFromScratch()
            {
                RingParity(out var state, out _, out _, out var inside, out _);
                var result = new bool[state.Length];
                for (int t = 0; t < state.Length; ++t) result[t] = !k.IsGhost(t) && inside[state[t]];
                // a hull domain (D13) whose hull refinement constrained (ConstrainHull; a hull edge on an input segment keeps that
                // segment as its constraint): the domain ends at the constraints, so what the ghosts reach without crossing one is
                // outside, eg the sliver between the old, now unconstrained hull edge and the two pieces of a hull edge whose split
                // point rounded inwards, as the tags have it (found by the tag check on F-35 and F-3/c). All input lies inside the hull,
                // so no other constraint is met from outside. (The check then follows ConstrainHull's own rule: a hull edge that
                // ConstrainHull left unconstrained would leak in both; the oracle's area and coverage checks catch that.)
                // (with OuterRingsCollapsed nothing is inside already, and the flood changes nothing)
                if (outerRings == 0) {
                    var seen = new bool[state.Length];
                    var queue = new Queue<int>();
                    for (int t = 0; t < state.Length; ++t) if (k.IsGhost(t)) { seen[t] = true; queue.Enqueue(t); }
                    while (queue.Count > 0) {
                        int t = queue.Dequeue();
                        for (int j = 0; j < 3; ++j) {
                            int e = 3 * t + j, t2 = k.H[e] / 3;
                            if (seen[t2] || k.Seg[e] >= 0) continue;
                            seen[t2] = true; result[t2] = false; queue.Enqueue(t2);
                        }
                    }
                }
                return result;
            }

            ConstrainedTriangulation2Result Output(Vector2d[] inputVertices, int[] mapping)
            {
                nearOff = null;   // (the certificate's per-vertex lists belong to one triangulation)
                int slots = k.TriangleSlots;
                if (ClassifyTriangle != null) {
                    // Partition non-ghost triangles into constraint-bounded cells so tags never differ across an unconstrained edge.
                    var visited = new bool[slots];
                    var queue = new Queue<int>();
                    for (int t = 0; t < slots; ++t) {
                        if (!k.IsGhost(t)) continue;
                        k.Tag[t] = -1;
                        visited[t] = true;
                        if (SnapRounded) queue.Enqueue(t);
                    }
                    // On a snapped mesh, every boundary edge of the input mesh was added as a constraint, so any triangle reachable
                    // from a ghost without crossing a constraint lies strictly outside the domain.
                    while (queue.Count > 0) {
                        int t = queue.Dequeue();
                        for (int j = 0; j < 3; ++j) {
                            int e = 3 * t + j;
                            if (k.Seg[e] >= 0) continue;
                            int nb = k.H[e] / 3;
                            if (visited[nb]) continue;
                            visited[nb] = true;
                            k.Tag[nb] = -1;
                            queue.Enqueue(nb);
                        }
                    }
                    var cell = new List<int>();
                    var areaByTag = new Dictionary<int, double>();
                    for (int seed = 0; seed < slots; ++seed) {
                        if (visited[seed]) continue;
                        cell.Clear();
                        visited[seed] = true;
                        cell.Add(seed);
                        for (int ci = 0; ci < cell.Count; ++ci) {
                            int c = cell[ci];
                            for (int j = 0; j < 3; ++j) {
                                int e = 3 * c + j;
                                if (k.Seg[e] >= 0) continue;
                                int nb = k.H[e] / 3;
                                if (visited[nb]) continue;
                                visited[nb] = true;
                                cell.Add(nb);
                            }
                        }
                        int cellTag;
                        if (!SnapRounded || cell.Count == 1) {
                            int rep = cell[0];
                            cellTag = ClassifyTriangle(k.Point(k.V[3 * rep]), k.Point(k.V[3 * rep + 1]), k.Point(k.V[3 * rep + 2]));
                        } else {
                            // On the snap grid, boundary snapping can shift a thin sliver triangle's centroid slightly across an unsnapped
                            // boundary; classify the entire constraint-bounded cell by scale-free area-weighted majority.
                            areaByTag.Clear();
                            int maxEx = int.MinValue;
                            for (int ci = 0; ci < cell.Count; ++ci) {
                                int c = cell[ci];
                                var p0 = k.Point(k.V[3 * c]);
                                var d1 = k.Point(k.V[3 * c + 1]) - p0;
                                var d2 = k.Point(k.V[3 * c + 2]) - p0;
                                int ex = QualityMesh2.Refiner.ScaleOf(d1.x, d1.y, d2.x, d2.y);
                                if (ex > maxEx) maxEx = ex;
                            }
                            for (int ci = 0; ci < cell.Count; ++ci) {
                                int c = cell[ci];
                                var p0 = k.Point(k.V[3 * c]);
                                var p1 = k.Point(k.V[3 * c + 1]);
                                var p2 = k.Point(k.V[3 * c + 2]);
                                var q0 = new Vector2d(ExactPoint3.ScaleB(p1.x - p0.x, -maxEx), ExactPoint3.ScaleB(p1.y - p0.y, -maxEx));
                                var r0 = new Vector2d(ExactPoint3.ScaleB(p2.x - p0.x, -maxEx), ExactPoint3.ScaleB(p2.y - p0.y, -maxEx));
                                double area = Math.Abs(0.5 * (q0.x * r0.y - q0.y * r0.x));
                                int tag = ClassifyTriangle(p0, p1, p2);
                                areaByTag[tag] = (areaByTag.TryGetValue(tag, out double cur) ? cur : 0.0) + area;
                            }
                            cellTag = -1;
                            double bestArea = -1.0;
                            foreach (var kv in areaByTag) {
                                if (kv.Value > bestArea || (kv.Value == bestArea && kv.Key > cellTag)) {
                                    bestArea = kv.Value;
                                    cellTag = kv.Key;
                                }
                            }
                        }
                        for (int ci = 0; ci < cell.Count; ++ci) k.Tag[cell[ci]] = cellTag;
                    }
                    if (refine != null) {
                        SnapshotReference();
                        var failure = refine(this);
                        if (failure != null) return failure;
                    }
                    return Build(inputVertices, mapping);
                }
                RingParity(out var state, out var setSingle, out var setMulti, out var inside, out var overlaps);
                int baseRings = input.Rings != null ? input.Rings.Count : 0;
                var keep = new bool[slots];
                for (int t = 0; t < slots; ++t) keep[t] = !k.IsGhost(t) && inside[state[t]];
                // D5: where rings overlap without nesting, the latest of them decides; say so
                for (int oi = 0; oi < overlaps.Count; ++oi) {
                    var rings = overlaps[oi];
                    diagnostics.Add("rings " + string.Join(", ", rings) + " overlap without nesting; ring " + rings[rings.Length - 1] + " (the latest) decides where they overlap");
                }
                // hole seeds (D6): the bounded cell of the constraints around the seed
                var holeSeeds = input.HoleSeeds;
                if (holeSeeds != null) {
                    for (int i = 0; i < holeSeeds.Count; ++i) {
                        var cell = SeedCell(holeSeeds[i], keep, "hole seed " + i, requireBounded: true);
                        if (cell != null) for (int ci = 0; ci < cell.Count; ++ci) keep[cell[ci]] = false;
                    }
                }
                // regions, the last wins: per triangle the index of its region, -1 for none
                var regions = input.Regions;
                int regionCount = regions != null ? regions.Count : 0;
                if (regionCount == 0) {
                    for (int t = 0; t < slots; ++t) k.Tag[t] = keep[t] ? 0 : -1;
                } else {
                    var regionOf = new int[slots];
                    for (int t = 0; t < slots; ++t) regionOf[t] = -1;
                    var seedRegionOf = new int[slots];   // per triangle: the index of the last seed region that labelled it, or -1
                    for (int t = 0; t < slots; ++t) seedRegionOf[t] = -1;
                    for (int g = 0; g < regionCount; ++g) {
                        var region = regions[g];
                        if (region.Ring != null) {
                            // by ring: the latest region ring of each set, found once per set below
                            continue;
                        } else {
                            var cell = SeedCell(region.Seed, keep, "region seed " + g, requireBounded: false);
                            if (cell != null) for (int ci = 0; ci < cell.Count; ++ci) { int t = cell[ci]; if (keep[t]) { regionOf[t] = g; seedRegionOf[t] = g; } }
                        }
                    }
                    // region rings: per distinct set, the region ring with the highest index wins over seeds of lower index
                    if (regionRings > 0) {
                        var regionOfSet = new int[setSingle.Count];
                        for (int si = 0; si < setSingle.Count; ++si) {
                            int best = -1;
                            int ss = setSingle[si];
                            if (ss >= 0) {
                                if (ss >= baseRings) best = ss - baseRings;
                            } else if (ss < -1) {
                                var s = setMulti[-ss - 2];
                                for (int ri = 0; ri < s.Length; ++ri) {
                                    int ring = s[ri];
                                    if (ring >= baseRings && ring - baseRings > best) best = ring - baseRings;
                                }
                            }
                            regionOfSet[si] = best;
                        }
                        // seeds were applied in order above; a ring region overrides a seed region of a lower index only
                        for (int t = 0; t < slots; ++t) {
                            if (!keep[t]) continue;
                            int g = regionOfSet[state[t]];
                            if (g >= 0 && g >= seedRegionOf[t]) regionOf[t] = g;
                        }
                    }
                    // the tag of a triangle: -1 outside the domain, else 1 + its region (0: none); splits and flips pass it on
                    for (int t = 0; t < slots; ++t) k.Tag[t] = keep[t] ? regionOf[t] + 1 : -1;
                }
                if (refine != null) {
                    SnapshotReference();
                    var failure = refine(this);
                    if (failure != null) return failure;
                }
                return Build(inputVertices, mapping);
            }

            static void XorInto(int[] a, int[] b, List<int> r)
            {
                r.Clear();
                int i = 0, j = 0;
                while (i < a.Length || j < b.Length) {
                    if (j == b.Length || (i < a.Length && a[i] < b[j])) r.Add(a[i++]);
                    else if (i == a.Length || b[j] < a[i]) r.Add(b[j++]);
                    else { ++i; ++j; }
                }
            }

            /// <summary>
            /// The triangles of the cell of the constraints that contains the seed strictly inside a kept triangle; null (with a
            /// diagnostic) if the seed is outside, on a constraint or vertex, in a removed area, or (for holes) the cell is unbounded.
            /// </summary>
            List<int> SeedCell(Vector2d seed, bool[] keep, string what, bool requireBounded)
            {
                int t = k.LocatePoint(seed.x, seed.y, out int vertex);
                if (k.IsGhost(t) || !keep[t]) { diagnostics.Add(what + " is outside the domain or in a removed area and is ignored"); return null; }
                if (vertex >= 0) { diagnostics.Add(what + " is on a vertex and is ignored"); return null; }
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    if (ExactPredicates.Orient2d(k.Point(k.V[e]), k.Point(k.V[Next(e)]), seed) == 0) {
                        if (k.Seg[e] >= 0) { diagnostics.Add(what + " is on a constraint and is ignored"); return null; }
                    }
                }
                var cell = new List<int> { t };
                var seen = new HashSet<int> { t };
                for (int i = 0; i < cell.Count; ++i) {
                    int c = cell[i];
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * c + j;
                        if (k.Seg[e] >= 0) continue;
                        int t2 = k.H[e] / 3;
                        if (k.IsGhost(t2)) {
                            if (requireBounded) { diagnostics.Add(what + " lies in an unbounded cell and removes nothing"); return null; }
                            continue;
                        }
                        if (seen.Add(t2)) cell.Add(t2);
                    }
                }
                return cell;
            }

            ConstrainedTriangulation2Result Build(Vector2d[] inputVertices, int[] mapping)
            {
                int slots = k.TriangleSlots;
                var regions = input.Regions;
                // vertex ids: input vertices by representative; new vertices numbered from n in order of first use
                var outId = new int[k.VertexCount];
                for (int v = 0; v < outId.Length; ++v) outId[v] = -1;
                for (int r = 0; r < n; ++r) if (k.Vertex[r] == r) outId[r] = k.Representative[r];
                var extra = new List<Vector2d>();
                var extraKernel = new List<int>();
                var extraHeights = heights != null ? new List<double>() : null;
                var id = new int[slots];
                int[] savedSourceMap = null;
                if (!SnapRounded) {
                    savedSourceMap = new int[sources.Count];
                    for (int si = 0; si < savedSourceMap.Length; ++si) savedSourceMap[si] = -1;
                }
                int count = 0;
                int subsegCount = 0;
                int totalSourceRefs = 0;
                int activeSourceCount = 0;
                for (int t = 0; t < slots; ++t) {
                    bool keepT = k.Tag[t] >= 0 && !k.IsGhost(t);
                    id[t] = keepT ? count++ : -1;
                    if (!keepT) continue;
                    int b3 = 3 * t;
                    for (int j = 0; j < 3; ++j) {
                        int e = b3 + j;
                        int v = k.V[e];
                        if (outId[v] < 0) {
                            outId[v] = n + extra.Count;
                            extra.Add(k.Point(v));
                            extraKernel.Add(v);
                            if (extraHeights != null) extraHeights.Add(heights[v]);
                        }
                        int c2 = k.Seg[e];
                        if (c2 < 0) continue;
                        int nbSlot = k.H[e] / 3;
                        if (nbSlot < t && id[nbSlot] >= 0) continue;
                        ++subsegCount;
                        var srcs = k.Sources[c2];
                        int sc = srcs.Count;
                        totalSourceRefs += sc;
                        if (savedSourceMap != null) {
                            for (int si = 0; si < sc; ++si) {
                                int z = srcs[si];
                                if (savedSourceMap[z] == -1) {
                                    savedSourceMap[z] = -2;
                                    ++activeSourceCount;
                                }
                            }
                        }
                    }
                }
                Vector2d[] vertices;
                if (extra.Count == 0) {
                    vertices = inputVertices;
                } else {
                    vertices = new Vector2d[n + extra.Count];
                    Array.Copy(inputVertices, vertices, n);
                    for (int j = 0; j < extra.Count; ++j) vertices[n + j] = extra[j];
                }
                var triangles = new Index3i[count];
                var neighbours = new Index3i[count];
                var labels = new int[count];
                var subsegments = new Mesh2Subsegment[subsegCount];
                var subsegSourceOffsets = new int[subsegCount + 1];
                var subsegSourceInputs = new int[totalSourceRefs];
                var subsegSourceIds = SnapRounded ? null : new int[totalSourceRefs];
                var compactSavedSources = SnapRounded ? null : new ConstrainedMesh2.CompactSavedSource[activeSourceCount];
                Dictionary<int, ConstrainedMesh2.DetachedSourceCoords> detachedSavedCoords = null;

                // Scan non-hull sources once: Covering only adds non-hull sources and only affects Markers and Locked.
                bool anyMarker = false, anyLocked = false, singleMarkerOnly = true;
                int uniqueMarker = 0;
                var compactSources = sources.Items;
                for (int s = 0; s < compactSources.Count; ++s) {
                    var q = compactSources[s];
                    if (q.Hull) continue;
                    if (q.Locked) anyLocked = true;
                    int mk = q.Marker;
                    if (mk != 0) {
                        if (!anyMarker) { anyMarker = true; uniqueMarker = mk; }
                        else if (mk != uniqueMarker) singleMarkerOnly = false;
                    }
                }
                var markerBuf = new List<int>();
                int subIdx = 0;
                int srcPos = 0;
                int nextSavedSource = 0;

                for (int t = 0; t < slots; ++t) {
                    int i = id[t];
                    if (i < 0) continue;
                    int a = outId[k.V[3 * t]], b = outId[k.V[3 * t + 1]], c = outId[k.V[3 * t + 2]];
                    int rot = a < b && a < c ? 0 : b < c ? 1 : 2;
                    int e0 = 3 * t + rot, e1 = 3 * t + (rot + 1) % 3, e2 = 3 * t + (rot + 2) % 3;
                    triangles[i] = new Index3i(outId[k.V[e0]], outId[k.V[e1]], outId[k.V[e2]]);
                    neighbours[i] = new Index3i(id[k.H[e1] / 3], id[k.H[e2] / 3], id[k.H[e0] / 3]);
                    labels[i] = k.Tag[t] > 0 ? regions[k.Tag[t] - 1].Label : 0;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j, c2 = k.Seg[e];
                        if (c2 < 0) continue;
                        int nb = id[k.H[e] / 3];
                        if (nb >= 0 && nb < i) continue;
                        var srcs = k.Sources[c2];
                        int sc = srcs.Count;
                        int vu = k.V[e], vw = k.V[Next(e)];
                        bool locked = false;
                        int m0 = 0;
                        markerBuf.Clear();
                        for (int si = 0; si < sc; ++si) {
                            var q = compactSources[srcs[si]];
                            locked |= q.Locked;
                            int mk = q.Marker;
                            if (mk != 0) AddMarker(mk, ref m0, markerBuf);
                        }
                        bool needLock = anyLocked && !locked;
                        bool needMarker = anyMarker && !(singleMarkerOnly && m0 == uniqueMarker && markerBuf.Count == 0);
                        if ((needLock || needMarker) && scaledTolerance > 0)
                            CoverSubsegment(vu, vw, c2, ref locked, ref m0, markerBuf, anyLocked, anyMarker, singleMarkerOnly, uniqueMarker);
                        int[] outMarkers;
                        int outMarker;
                        if (m0 == 0) {
                            outMarkers = EmptyInts;
                            outMarker = 0;
                        } else if (markerBuf.Count == 0) {
                            outMarkers = new[] { m0 };
                            outMarker = m0;
                        } else {
                            markerBuf.Sort();
                            outMarkers = markerBuf.ToArray();
                            outMarker = 0;
                        }
                        subsegments[subIdx] = new Mesh2Subsegment { A = outId[vu], B = outId[vw], Markers = outMarkers, Marker = outMarker, Locked = locked };
                        subsegSourceOffsets[subIdx] = srcPos;
                        for (int si = 0; si < sc; ++si) {
                            int z = srcs[si];
                            var src = compactSources[z];
                            subsegSourceInputs[srcPos + si] = src.Input;
                            if (compactSavedSources != null) {
                                int sz = savedSourceMap[z];
                                if (sz < 0) {
                                    int va = src.VA >= 0 && src.VA < outId.Length ? outId[src.VA] : -1;
                                    int vb = src.VB >= 0 && src.VB < outId.Length ? outId[src.VB] : -1;
                                    byte flags = (byte)(src.Flags & 3);
                                    sz = nextSavedSource++;
                                    sources.GetCoords(z, out double sax0, out double say0, out double sbx0, out double sby0);
                                    if (va < 0 || vb < 0
                                        || !SameBits(vertices[va].x, sax0) || !SameBits(vertices[va].y, say0)
                                        || !SameBits(vertices[vb].x, sbx0) || !SameBits(vertices[vb].y, sby0)) {
                                        flags |= 4;
                                        if (detachedSavedCoords == null) detachedSavedCoords = new Dictionary<int, ConstrainedMesh2.DetachedSourceCoords>();
                                        detachedSavedCoords[sz] = new ConstrainedMesh2.DetachedSourceCoords(sax0, say0, sbx0, sby0);
                                    }
                                    compactSavedSources[sz] = new ConstrainedMesh2.CompactSavedSource {
                                        VA = va, VB = vb, Input = src.Input, Marker = src.Marker, Flags = flags
                                    };
                                    savedSourceMap[z] = sz;
                                }
                                subsegSourceIds[srcPos + si] = sz;
                            }
                        }
                        srcPos += sc;
                        ++subIdx;
                    }
                }
                subsegSourceOffsets[subIdx] = srcPos;
                double[] outHeights = null;
                if (heights != null) {
                    outHeights = new double[vertices.Length];
                    for (int i = 0; i < n; ++i) outHeights[i] = input.Heights[i];
                    for (int i = 0; i < n; ++i) outHeights[i] = outHeights[mapping[i]];
                    for (int j = 0; j < extra.Count; ++j) outHeights[n + j] = extraHeights[j];
                }
                var bad = new List<int>();
                var angleExempted = new List<int>();
                if (IsBad != null)
                    for (int t = 0; t < slots; ++t) {
                        if (id[t] < 0 || !IsBad(t)) continue;
                        bad.Add(id[t]);
                        if (IsInputAngleExempted != null && IsInputAngleExempted(t)) angleExempted.Add(id[t]);
                    }
                // the full triangulation behind the mesh, for point location: hand off k's buffers directly unless over-allocated
                int fullEdgeCount = 3 * slots;
                long maxFullEdges = (long)fullEdgeCount + (fullEdgeCount >> 1);
                int[] fullV = k.V.Length <= maxFullEdges ? k.V : CopyTrim(k.V, fullEdgeCount);
                int[] fullH = k.H.Length <= maxFullEdges ? k.H : CopyTrim(k.H, fullEdgeCount);
                int vCount = k.VertexCount;
                int coordCount = Math.Min(vCount, k.Pts.Length);
                long maxCoords = (long)coordCount + (coordCount >> 1);
                Vector2d[] fullPts = k.Pts.Length <= maxCoords ? k.Pts : CopyTrim(k.Pts, coordCount);
                var mesh = new ConstrainedMesh2(vertices, n, mapping, triangles, neighbours, labels, subsegments, outHeights,
                    fullV, fullH, id, fullPts, slots, vCount, k.Infinite);
                mesh.BadTriangles = bad.AsReadOnly();
                mesh.InputAngleExemptedTriangles = angleExempted.AsReadOnly();
                mesh.SteinerLimitReached = SteinerLimitReached;
                mesh.PeeledHullTriangleCount = PeeledHullTriangleCount;
                mesh.PeeledHullArea = PeeledHullArea;
                mesh.DroppedInputPoints = DroppedInputPoints; mesh.DroppedInputSegments = DroppedInputSegments;
                mesh.subsegSourceOffsets = subsegSourceOffsets;
                mesh.subsegSourceInputs = subsegSourceInputs;
                if (compactSavedSources != null) {
                    mesh.compactSavedSources = compactSavedSources;
                    mesh.detachedSavedCoords = detachedSavedCoords;
                    mesh.subsegSourceIdData = subsegSourceIds;
                }
                var before = new bool[vertices.Length];
                for (int i = 0; i < n; ++i)
                    before[i] = PreloadedBeforeRefinement != null && i < PreloadedBeforeRefinement.Length ? PreloadedBeforeRefinement[i] : true;
                for (int j = 0; j < extraKernel.Count; ++j) before[n + j] = extraKernel[j] < RefinementStart;
                mesh.ExistedBeforeRefinement = before;
                var status = count == 0 ? Triangulation2Status.Empty
                    : SteinerLimitReached ? Triangulation2Status.PointLimit : Triangulation2Status.Success;
                // an empty domain although the input is not on one line: either its holes remove it, or it is no wider than the automatic
                // tolerance, whose merges of points and of points onto segments (O11) collapsed it (#986: a pentagon at an aspect ratio of
                // 2^41 or more relative to its largest coordinate); on the snap grid the snap lines report collapsed parts instead
                if (count == 0 && !SnapRounded && !HullHasNoArea(input))
                    diagnostics.Add(EmptyDomainDiagnostic(tolerance));
                return new ConstrainedTriangulation2Result(status, Triangulation2FailureKind.None, mesh, diagnostics);
            }

            static bool SameBits(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);

            static T[] CopyTrim<T>(T[] src, int length)
            {
                var dst = new T[length];
                Array.Copy(src, dst, length);
                return dst;
            }

            static bool HasMarker(int mk, int m0, List<int> extra)
            {
                if (m0 == 0) return false;
                if (mk == m0) return true;
                if (extra.Count == 0) return false;
                return extra.Contains(mk);
            }

            static void AddMarker(int mk, ref int m0, List<int> extra)
            {
                if (m0 == 0) { m0 = mk; return; }
                if (mk == m0) return;
                if (extra.Count == 0) { extra.Add(m0); extra.Add(mk); return; }
                if (!extra.Contains(mk)) extra.Add(mk);
            }
        }
    }
}
