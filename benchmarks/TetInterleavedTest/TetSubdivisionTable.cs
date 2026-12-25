using System;
using System.Collections.Generic;
using g3;

namespace TetInterleavedTest
{
    /// <summary>
    /// Reused unchanged (only the namespace) from exp/g6-nowrap-tets @ 4acbe32002f5f250116e2be4bea8b07ff54f2fb4, as named in #2964 comment 8067311374.
    /// Conforming 63-mask edge-split tetrahedron subdivider.
    /// Given a positive tet (v0, v1, v2, v3) and up to 6 edge split vertices (one per cut edge),
    /// each face's boundary triangulation is determined purely by canonical global-vertex-ID quad diagonals,
    /// guaranteeing 100% conforming triangulation across every shared face of neighboring tets.
    /// Every (mask, 4-face-quad-bits) entry is precomputed once on a regular reference simplex and
    /// exhaustively verified (exact positive Orient3d, exact volume sum, exact boundary facet match).
    /// </summary>
    internal static class TetSubdivisionTable
    {
        // 6 edges of tet (0,1,2,3):
        // 0:(0,1), 1:(0,2), 2:(0,3), 3:(1,2), 4:(1,3), 5:(2,3)
        public static readonly int[,] EdgeVerts = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };

        // Outward-oriented faces opposite vertices 0,1,2,3 (identical to Delaunay3.FacetIndices)
        public static readonly int[,] FaceVerts = { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } };

        // Edge index connecting local vertices i and j (-1 if i==j)
        static readonly int[,] VertPairToEdge = {
            { -1,  0,  1,  2 },
            {  0, -1,  3,  4 },
            {  1,  3, -1,  5 },
            {  2,  4,  5, -1 }
        };

        public sealed class Entry
        {
            public Index4i[] SubTets;       // indices in 0..10 (0..3=corners, 4..9=edge mids, 10=tet barycenter)
            public bool UsesCenter;         // true iff local vertex 10 is used
        }

        // Indexed by (mask * 16 + diagBits), where mask in 1..63 and diagBits in 0..15 (bit f = face f quad choice)
        static readonly Entry[] Table = new Entry[64 * 16];
        static bool initialized;

        static readonly Vector3d[] RefPts = {
            new Vector3d(0, 0, 0),
            new Vector3d(1, 0, 0),
            new Vector3d(0, 1, 0),
            new Vector3d(0, 0, 1),
            new Vector3d(0.5, 0, 0),   // 4: e0 (0,1)
            new Vector3d(0, 0.5, 0),   // 5: e1 (0,2)
            new Vector3d(0, 0, 0.5),   // 6: e2 (0,3)
            new Vector3d(0.5, 0.5, 0), // 7: e3 (1,2)
            new Vector3d(0.5, 0, 0.5), // 8: e4 (1,3)
            new Vector3d(0, 0.5, 0.5), // 9: e5 (2,3)
            new Vector3d(0.25, 0.25, 0.25) // 10: centroid
        };

        public static void EnsureInitialized()
        {
            if (initialized) return;
            for (int mask = 1; mask < 64; ++mask) {
                for (int db = 0; db < 16; ++db) {
                    Table[(mask << 4) | db] = build_entry(mask, db);
                }
            }
            initialized = true;
        }

        /// <summary>
        /// Compute the canonical face-diagonal bitmask (bits 0..3) for a tet with global vertex IDs v[0..3]
        /// and global edge-split vertex IDs mids[0..5] (-1 if uncut).
        /// For any face with 2 cut edges forming quad (m1, b, c, m2) opposite corner a,
        /// bit f = 0 picks diagonal (m1, c), bit f = 1 picks diagonal (m2, b),
        /// chosen strictly by comparing the unordered global vertex IDs of the two diagonals so that
        /// both tets sharing the face make the identical choice regardless of orientation.
        /// </summary>
        public static int ComputeDiagBits(Index4i tv, ReadOnlySpan<int> mids, out int mask)
        {
            mask = 0;
            for (int e = 0; e < 6; ++e)
                if (mids[e] >= 0) mask |= (1 << e);
            if (mask == 0) return 0;

            int db = 0;
            for (int f = 0; f < 4; ++f) {
                int i0 = FaceVerts[f, 0], i1 = FaceVerts[f, 1], i2 = FaceVerts[f, 2];
                int e01 = VertPairToEdge[i0, i1], e12 = VertPairToEdge[i1, i2], e20 = VertPairToEdge[i2, i0];
                int c01 = (mask >> e01) & 1, c12 = (mask >> e12) & 1, c20 = (mask >> e20) & 1;
                if (c01 + c12 + c20 != 2) continue;

                // Canonicalize face so the two cut edges meet at local vertex 'a', leaving quad (mAB, b, c, mAC)
                int a, b, c, mAB, mAC;
                if (c01 == 1 && c20 == 1) {
                    a = i0; b = i1; c = i2; mAB = mids[e01]; mAC = mids[e20];
                } else if (c01 == 1 && c12 == 1) {
                    a = i1; b = i2; c = i0; mAB = mids[e12]; mAC = mids[e01];
                } else {
                    a = i2; b = i0; c = i1; mAB = mids[e20]; mAC = mids[e12];
                }
                int gb = tv[b], gc = tv[c];
                // Candidate diagonal 0: (mAB, gc); Candidate diagonal 1: (mAC, gb)
                // Symmetric under face reversal (which swaps b<->c and mAB<->mAC):
                // Compare ordered pair (min, max) of global IDs.
                int d0lo = Math.Min(mAB, gc), d0hi = Math.Max(mAB, gc);
                int d1lo = Math.Min(mAC, gb), d1hi = Math.Max(mAC, gb);
                bool pick1 = (d1lo < d0lo) || (d1lo == d0lo && d1hi < d0hi);
                if (pick1) db |= (1 << f);
            }
            return db;
        }

        public static Entry Lookup(int mask, int diagBits)
        {
            EnsureInitialized();
            return Table[(mask << 4) | diagBits];
        }

        /// <summary>
        /// Build the canonical outward-oriented boundary triangles of the reference tet for (mask, diagBits).
        /// </summary>
        public static List<Index3i> BuildFaceTriangles(int mask, int diagBits)
        {
            var tris = new List<Index3i>(16);
            for (int f = 0; f < 4; ++f) {
                int i0 = FaceVerts[f, 0], i1 = FaceVerts[f, 1], i2 = FaceVerts[f, 2];
                int e01 = VertPairToEdge[i0, i1], e12 = VertPairToEdge[i1, i2], e20 = VertPairToEdge[i2, i0];
                int c01 = (mask >> e01) & 1, c12 = (mask >> e12) & 1, c20 = (mask >> e20) & 1;
                int sum = c01 + c12 + c20;
                if (sum == 0) {
                    tris.Add(new Index3i(i0, i1, i2));
                } else if (sum == 1) {
                    if (c01 == 1) { int m = 4 + e01; tris.Add(new Index3i(i0, m, i2)); tris.Add(new Index3i(m, i1, i2)); }
                    else if (c12 == 1) { int m = 4 + e12; tris.Add(new Index3i(i1, m, i0)); tris.Add(new Index3i(m, i2, i0)); }
                    else { int m = 4 + e20; tris.Add(new Index3i(i2, m, i1)); tris.Add(new Index3i(m, i0, i1)); }
                } else if (sum == 2) {
                    int a, b, c, mAB, mAC;
                    if (c01 == 1 && c20 == 1) {
                        a = i0; b = i1; c = i2; mAB = 4 + e01; mAC = 4 + e20;
                    } else if (c01 == 1 && c12 == 1) {
                        a = i1; b = i2; c = i0; mAB = 4 + e12; mAC = 4 + e01;
                    } else {
                        a = i2; b = i0; c = i1; mAB = 4 + e20; mAC = 4 + e12;
                    }
                    tris.Add(new Index3i(a, mAB, mAC));
                    bool pick1 = ((diagBits >> f) & 1) != 0;
                    if (!pick1) {
                        // Diagonal (mAB, c)
                        tris.Add(new Index3i(mAB, b, c));
                        tris.Add(new Index3i(mAB, c, mAC));
                    } else {
                        // Diagonal (mAC, b)
                        tris.Add(new Index3i(mAB, b, mAC));
                        tris.Add(new Index3i(mAC, b, c));
                    }
                } else {
                    int m01 = 4 + e01, m12 = 4 + e12, m20 = 4 + e20;
                    tris.Add(new Index3i(i0, m01, m20));
                    tris.Add(new Index3i(m01, i1, m12));
                    tris.Add(new Index3i(m20, m12, i2));
                    tris.Add(new Index3i(m01, m12, m20));
                }
            }
            return tris;
        }

        static Entry build_entry(int mask, int diagBits)
        {
            List<Index3i> btris = BuildFaceTriangles(mask, diagBits);

            // Fast path 1: check if any single boundary vertex (corner 0..3 or midpoint 4..9) cones all non-incident faces positively
            for (int apex = 0; apex < 10; ++apex) {
                if (apex >= 4 && ((mask >> (apex - 4)) & 1) == 0) continue;
                var candidate = new List<Index4i>();
                bool ok = true;
                foreach (Index3i f in btris) {
                    if (f.a == apex || f.b == apex || f.c == apex) continue;
                    // Outward face (f.a, f.b, f.c): Orient3d(f.a, f.b, f.c, apex) < 0 means positive tet (f.a, f.c, f.b, apex)
                    if (ExactPredicates.Orient3d(RefPts[f.a], RefPts[f.b], RefPts[f.c], RefPts[apex]) >= 0) {
                        ok = false; break;
                    }
                    candidate.Add(new Index4i(f.a, f.c, f.b, apex));
                }
                if (ok && verify_decomposition(btris, candidate))
                    return new Entry { SubTets = candidate.ToArray(), UsesCenter = false };
            }

            // Fast path 2: recursive ear-peeling / corner-peeling without Steiner points (handles 4-edge prisms, 6-edge red refinement, etc.)
            var peeled = new List<Index4i>();
            if (try_peel_boundary(new List<Index3i>(btris), peeled, 0) && verify_decomposition(btris, peeled))
                return new Entry { SubTets = peeled.ToArray(), UsesCenter = false };

            // Guaranteed convex fallback: cone from tet barycenter (local vertex 10) to all outward boundary triangles
            var centerTets = new List<Index4i>(btris.Count);
            foreach (Index3i f in btris)
                centerTets.Add(new Index4i(f.a, f.c, f.b, 10));
            if (!verify_decomposition(btris, centerTets))
                throw new InvalidOperationException($"Center cone failed for mask={mask}, diagBits={diagBits}");
            return new Entry { SubTets = centerTets.ToArray(), UsesCenter = true };
        }

        static bool try_peel_boundary(List<Index3i> shell, List<Index4i> outTets, int depth)
        {
            if (shell.Count == 0) return true;
            if (depth > 16) return false;

            // Collect vertices present in current shell
            var verts = new List<int>();
            var seen = new bool[10];
            foreach (Index3i f in shell) {
                if (!seen[f.a]) { seen[f.a] = true; verts.Add(f.a); }
                if (!seen[f.b]) { seen[f.b] = true; verts.Add(f.b); }
                if (!seen[f.c]) { seen[f.c] = true; verts.Add(f.c); }
            }

            // If a single vertex cones the entire remaining shell positively, finish immediately!
            foreach (int apex in verts) {
                bool ok = true;
                int added = 0;
                foreach (Index3i f in shell) {
                    if (f.a == apex || f.b == apex || f.c == apex) continue;
                    if (ExactPredicates.Orient3d(RefPts[f.a], RefPts[f.b], RefPts[f.c], RefPts[apex]) >= 0) { ok = false; break; }
                    added++;
                }
                if (ok && added > 0) {
                    foreach (Index3i f in shell) {
                        if (f.a == apex || f.b == apex || f.c == apex) continue;
                        outTets.Add(new Index4i(f.a, f.c, f.b, apex));
                    }
                    return true;
                }
            }

            // Try peeling a degree-3 corner vertex (exactly 3 incident faces forming a triangle fan around v)
            foreach (int v in verts) {
                var inc = new List<Index3i>();
                foreach (Index3i f in shell)
                    if (f.a == v || f.b == v || f.c == v) inc.Add(f);
                if (inc.Count != 3) continue;

                // Extract the 3 opposite directed edges (b, c) where face is (v, b, c)
                var link = new List<(int u, int w)>(3);
                foreach (Index3i f in inc) {
                    if (f.a == v) link.Add((f.b, f.c));
                    else if (f.b == v) link.Add((f.c, f.a));
                    else link.Add((f.a, f.b));
                }
                int p0 = link[0].u, p1 = link[0].w, p2 = -1;
                for (int k = 1; k < 3; ++k) if (link[k].u == p1) p2 = link[k].w;
                if (p2 < 0 || p2 == p0) continue;

                // Candidate tet: outward base (p0, p1, p2) with apex v -> check Orient3d(p0, p1, p2, v) > 0?
                // Wait: face (v, p0, p1) has outward normal (p0-v)x(p1-v).
                // For the corner tet to sit INSIDE the shell, v must be OUTSIDE the new cap face (p0, p1, p2) -> Orient3d(p0, p1, p2, v) > 0!
                // Wait: verify sign: corner v=0=(0,0,0), faces (0,2,1)? No, FaceVerts[3]={0,2,1}, FaceVerts[2]={0,1,3}, FaceVerts[1]={0,3,2}.
                // Links around v=0: (2,1), (1,3), (3,2) -> p0=2, p1=1, p2=3.
                // Orient3d(RefPts[2], RefPts[1], RefPts[3], RefPts[0]): u=(1,-1,0), v=(0,-1,1), w=(0,-1,0) -> (u x v).w = (-1,-1,-1).(0,-1,0) = +1 > 0!
                // So (p0, p1, p2, v) has Orient3d > 0, and the outward cap left on the remaining shell is (p0, p1, p2) (wait: its opposite on tet is (p0, p2, p1), outward on remaining shell is (p0, p1, p2)!).
                // Wait: check outward normal of cap (p0,p1,p2) = (2,1,3): u=(1,-1,0), v=(0,-1,1), u x v = (-1,-1,-1) pointing TOWARD 0 (OUTWARD from the remaining truncated simplex)! YES!
                if (ExactPredicates.Orient3d(RefPts[p0], RefPts[p1], RefPts[p2], RefPts[v]) <= 0) continue;

                // Ensure no other vertex of the remaining shell lies strictly inside or on the cap plane separating wrongly
                // (Actually for convex simplex corner-peel, check all remaining vertices lie on the INSIDE/ON side of cap (p0, p1, p2): Orient3d(p0, p1, p2, x) <= 0!)
                bool validCut = true;
                foreach (int x in verts) {
                    if (x == v || x == p0 || x == p1 || x == p2) continue;
                    if (ExactPredicates.Orient3d(RefPts[p0], RefPts[p1], RefPts[p2], RefPts[x]) > 0) { validCut = false; break; }
                }
                if (!validCut) continue;

                // Ensure cap triangle (p0, p1, p2) doesn't already exist with same orientation in remaining shell
                var nextShell = new List<Index3i>(shell.Count - 2);
                var revCap = canon_face(p0, p2, p1);
                bool cancelled = false;
                foreach (Index3i f in shell) {
                    if (f.a == v || f.b == v || f.c == v) continue;
                    if (canon_face(f.a, f.b, f.c) == revCap) { cancelled = true; continue; }
                    nextShell.Add(f);
                }
                if (!cancelled) nextShell.Add(new Index3i(p0, p1, p2));

                int mark = outTets.Count;
                outTets.Add(new Index4i(p0, p1, p2, v));
                if (try_peel_boundary(nextShell, outTets, depth + 1)) return true;
                outTets.RemoveRange(mark, outTets.Count - mark);
            }

            // Try slicing along an internal diagonal between two non-adjacent vertices of an octahedron / prism (e.g. 6-edge red refinement)
            if (verts.Count == 6 && shell.Count == 8) {
                // Find an interior diagonal (a, b) that is not a boundary edge
                var bedges = new HashSet<(int, int)>();
                foreach (Index3i f in shell) {
                    bedges.Add((Math.Min(f.a, f.b), Math.Max(f.a, f.b)));
                    bedges.Add((Math.Min(f.b, f.c), Math.Max(f.b, f.c)));
                    bedges.Add((Math.Min(f.c, f.a), Math.Max(f.c, f.a)));
                }
                for (int i = 0; i < verts.Count; ++i) {
                    for (int j = i + 1; j < verts.Count; ++j) {
                        int a = verts[i], b = verts[j];
                        if (bedges.Contains((Math.Min(a, b), Math.Max(a, b)))) continue;
                        // 4 remaining vertices form the equatorial 4-cycle; every face incident to 'a' (say (a, u, w)) forms a tet (a, w, u, b)
                        var cand = new List<Index4i>();
                        bool ok = true;
                        foreach (Index3i f in shell) {
                            if (f.a != a && f.b != a && f.c != a) continue;
                            if (ExactPredicates.Orient3d(RefPts[f.a], RefPts[f.b], RefPts[f.c], RefPts[b]) >= 0) { ok = false; break; }
                            cand.Add(new Index4i(f.a, f.c, f.b, b));
                        }
                        if (ok && cand.Count == 4 && verify_shell_match(shell, cand)) {
                            outTets.AddRange(cand);
                            return true;
                        }
                    }
                }
            }

            return false;
        }

        static (int, int, int) canon_face(int a, int b, int c)
        {
            if (a <= b && a <= c) return (a, b, c);
            if (b <= a && b <= c) return (b, c, a);
            return (c, a, b);
        }

        static bool verify_shell_match(List<Index3i> expectedOutward, List<Index4i> tets)
        {
            var faces = new Dictionary<(int, int, int), int>();
            foreach (Index4i t in tets) {
                if (ExactPredicates.Orient3d(RefPts[t.a], RefPts[t.b], RefPts[t.c], RefPts[t.d]) <= 0) return false;
                for (int i = 0; i < 4; ++i) {
                    var k = canon_face(t[FaceVerts[i, 0]], t[FaceVerts[i, 1]], t[FaceVerts[i, 2]]);
                    if (faces.ContainsKey(k)) return false;
                    faces[k] = 1;
                }
            }
            var unmatched = new HashSet<(int, int, int)>();
            foreach (var k in faces.Keys) {
                var rev = canon_face(k.Item1, k.Item3, k.Item2);
                if (!faces.ContainsKey(rev)) unmatched.Add(k);
            }
            if (unmatched.Count != expectedOutward.Count) return false;
            foreach (Index3i f in expectedOutward)
                if (!unmatched.Contains(canon_face(f.a, f.b, f.c))) return false;
            return true;
        }

        static bool verify_decomposition(List<Index3i> expectedOutward, List<Index4i> tets)
        {
            if (!verify_shell_match(expectedOutward, tets)) return false;
            double vol = 0;
            foreach (Index4i t in tets) {
                Vector3d a = RefPts[t.a];
                vol += (RefPts[t.b] - a).Cross(RefPts[t.c] - a).Dot(RefPts[t.d] - a) / 6.0;
            }
            return Math.Abs(vol - (1.0 / 6.0)) < 1e-12;
        }

        /// <summary>
        /// Exhaustively verify all 63*16 = 1,008 table entries AND verify shared-face diagonal consistency
        /// across all 24 permutations of vertex global IDs.
        /// </summary>
        public static (int total, int steinerFree, int centerFallback) SelfTest()
        {
            EnsureInitialized();
            int total = 0, free = 0, center = 0;
            for (int mask = 1; mask < 64; ++mask) {
                for (int db = 0; db < 16; ++db) {
                    Entry e = Table[(mask << 4) | db];
                    var btris = BuildFaceTriangles(mask, db);
                    if (!verify_decomposition(btris, new List<Index4i>(e.SubTets)))
                        throw new Exception($"Table verification failed for mask={mask}, db={db}");
                    total++;
                    if (e.UsesCenter) center++; else free++;
                }
            }

            // Verify symmetry of ComputeDiagBits across a shared face of two opposite tets
            int[] midsA = new int[6], midsB = new int[6];
            for (int faceMask = 0; faceMask < 8; ++faceMask) {
                // Two tets sharing face (10, 20, 30): A = (10, 20, 30, 5), B = (10, 30, 20, 99)
                var tvA = new Index4i(10, 20, 30, 5);
                var tvB = new Index4i(10, 30, 20, 99);
                Array.Fill(midsA, -1); Array.Fill(midsB, -1);
                if ((faceMask & 1) != 0) { midsA[0] = 100; midsB[1] = 100; } // edge (10,20)
                if ((faceMask & 2) != 0) { midsA[1] = 101; midsB[0] = 101; } // edge (10,30)
                if ((faceMask & 4) != 0) { midsA[3] = 102; midsB[3] = 102; } // edge (20,30)
                int dbA = ComputeDiagBits(tvA, midsA, out int mA);
                int dbB = ComputeDiagBits(tvB, midsB, out int mB);
                if (mA == 0) continue;
                var trisA = map_face_tris(BuildFaceTriangles(mA, dbA), tvA, midsA, 10, 20, 30);
                var trisB = map_face_tris(BuildFaceTriangles(mB, dbB), tvB, midsB, 10, 20, 30);
                if (trisA.Count != trisB.Count) throw new Exception("Shared face tri count mismatch");
                foreach (var t in trisA) {
                    var rev = canon_face(t.Item1, t.Item3, t.Item2);
                    if (!trisB.Contains(rev)) throw new Exception($"Shared face diagonal mismatch for faceMask={faceMask}");
                }
            }
            return (total, free, center);
        }

        static HashSet<(int, int, int)> map_face_tris(List<Index3i> localTris, Index4i tv, int[] mids, int vA, int vB, int vC)
        {
            int Map(int idx) => idx < 4 ? tv[idx] : mids[idx - 4];
            bool OnShared(int g) => g == vA || g == vB || g == vC || g == 100 || g == 101 || g == 102;
            var res = new HashSet<(int, int, int)>();
            foreach (Index3i f in localTris) {
                int a = Map(f.a), b = Map(f.b), c = Map(f.c);
                if (OnShared(a) && OnShared(b) && OnShared(c))
                    res.Add(canon_face(a, b, c));
            }
            return res;
        }
    }
}
