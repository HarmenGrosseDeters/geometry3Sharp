using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // area floors and the exact audit of the rounded result
    public sealed partial class ExactMeshPartition
    {
        // The area floor of the extracted meshes (#3219). Their contract is MeshRobustRepair.NotCleanReason: an area floor relative to
        // the diagonal of all of the mesh's triangles, which can span several components. sheetFloor: per sheet, the largest diagonal of
        // an extracted mesh that the sheet is part of, never below its components' own. Those meshes are its two materials and, where
        // exactly one side is in unionMaterials, their union. As in MeshRoundingRepair, a mesh whose parts lie far apart (its diagonal
        // above 100 times its largest component's) does not raise the floor beyond that one. Returns the same per component (the
        // largest over its sheets), which Policy R2 works with; the displacement bounds stay with compDiag.
        static double[] area_floor_diags(
            Vector3d[] pos, List<Index3i>[] sheetTris, List<Index2i> sheetKeys, int[] vertComp, double[] compDiag, int[] unionMaterials,
            out double[] sheetFloor)
        {
            // (key 0: the union; a material otherwise)
            var box = new Dictionary<int, AxisAlignedBox3d>();
            var largest = new Dictionary<int, double>();
            var meshes = new List<int>[sheetTris.Length];
            sheetFloor = new double[sheetTris.Length];
            for (int s = 0; s < sheetTris.Length; ++s) {
                Index2i key = sheetKeys[s];
                meshes[s] = new List<int>(3);
                if (key.a > 0) meshes[s].Add(key.a);
                if (key.b > 0) meshes[s].Add(key.b);
                if (in_union(key.a, unionMaterials) != in_union(key.b, unionMaterials)) meshes[s].Add(0);
                for (int i = 0; i < sheetTris[s].Count; ++i) {
                    double own = compDiag[vertComp[sheetTris[s][i].a]];
                    if (own > sheetFloor[s]) sheetFloor[s] = own;
                }
                for (int m = 0; m < meshes[s].Count; ++m) {
                    int mesh = meshes[s][m];
                    if (!box.TryGetValue(mesh, out AxisAlignedBox3d b)) {
                        b = AxisAlignedBox3d.Empty;
                        largest[mesh] = 0;
                    }
                    for (int i = 0; i < sheetTris[s].Count; ++i) {
                        Index3i t = sheetTris[s][i];
                        b.Contain(pos[t.a]);
                        b.Contain(pos[t.b]);
                        b.Contain(pos[t.c]);
                    }
                    box[mesh] = b;
                    if (sheetFloor[s] > largest[mesh]) largest[mesh] = sheetFloor[s];
                }
            }

            // (from here sheetFloor grows from the components' own to the meshes' diagonals)
            var floor = (double[])compDiag.Clone();
            for (int s = 0; s < sheetTris.Length; ++s) {
                for (int m = 0; m < meshes[s].Count; ++m) {
                    int mesh = meshes[s][m];
                    double d = box_diag(box[mesh]);
                    if (!is_finite(d) || d > 100 * largest[mesh])
                        d = largest[mesh];
                    if (d > sheetFloor[s]) sheetFloor[s] = d;
                }
                for (int i = 0; i < sheetTris[s].Count; ++i) {
                    int c = vertComp[sheetTris[s][i].a];
                    if (sheetFloor[s] > floor[c]) floor[c] = sheetFloor[s];
                }
            }
            return floor;
        }

        static bool in_union(int material, int[] unionMaterials)
        {
            if (unionMaterials != null) {
                for (int i = 0; i < unionMaterials.Length; ++i) {
                    if (unionMaterials[i] == material)
                        return true;
                }
            }
            return false;
        }

        static bool below_area_floor(
            Vector3d[] pos, Index3i[] tris, int[] sheets, int[] vComp, double[] compDiag, double[] sheetFloor)
        {
            for (int i = 0; i < tris.Length; ++i) {
                Index3i t = tris[i];
                if (is_area_degenerate_tri(pos[t.a], pos[t.b], pos[t.c], MathUtil.MaxExact(compDiag[vComp[t.a]], sheetFloor[sheets[i]])))
                    return true;
            }
            return false;
        }

        static bool is_degenerate_tri(Vector3d a, Vector3d b, Vector3d c, double compDiag)
        {
            var tri = new Triangle3d(a, b, c);
            if (ExactTriangleIntersection.IsDegenerate(ref tri))
                return true;
            return is_area_degenerate_tri(a, b, c, compDiag);
        }

        internal static void audit_global(
            Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys, int[] vComp, double[] compDiag, CrossingMemory memory,
            out List<int> degenTris, out List<Index2i> crossingPairs, out List<SharedThreeHit> sharedThreeHits)
        {
            int nT = tris.Length;
            degenTris = new List<int>();
            crossingPairs = new List<Index2i>();
            sharedThreeHits = new List<SharedThreeHit>();
            if (nT == 0) return;

            var isExactDegen = new bool[nT];
            var triples = new TriTripleEntry[nT];
            for (int i = 0; i < nT; ++i) {
                Index3i t = tris[i];
                var tri = new Triangle3d(pos[t.a], pos[t.b], pos[t.c]);
                bool exactDeg = t.a == t.b || t.b == t.c || t.c == t.a || ExactTriangleIntersection.IsDegenerate(ref tri);
                isExactDegen[i] = exactDeg;
                if (exactDeg || is_degenerate_tri(pos[t.a], pos[t.b], pos[t.c], compDiag[vComp[t.a]]))
                    degenTris.Add(i);
                int s0, s1, s2;
                sort3(t.a, t.b, t.c, out s0, out s1, out s2);
                triples[i] = new TriTripleEntry { A = s0, B = s1, C = s2, TriIdx = i };
            }

            // Detect shared=3 collapsed double faces deterministically.
            Array.Sort(triples);
            for (int i = 0; i < nT; ) {
                int j = i + 1;
                while (j < nT && triples[j].A == triples[i].A && triples[j].B == triples[i].B && triples[j].C == triples[i].C)
                    j++;
                if (j - i >= 2) {
                    for (int p = i; p < j; ++p)
                        for (int q = p + 1; q < j; ++q) {
                            int t1 = triples[p].TriIdx, t2 = triples[q].TriIdx;
                            Index2i sk1 = sheetKeys[sheets[t1]], sk2 = sheetKeys[sheets[t2]];
                            if (compare_sheet_key(sk2, sk1) < 0) {
                                int tt = t1; t1 = t2; t2 = tt;
                                Index2i ts = sk1; sk1 = sk2; sk2 = ts;
                            }
                            sharedThreeHits.Add(new SharedThreeHit {
                                A = triples[i].A, B = triples[i].B, C = triples[i].C,
                                Tri1 = t1, Tri2 = t2, SheetA = sk1, SheetB = sk2
                            });
                        }
                }
                i = j;
            }

            // O(F log F) TriangleBoxTree exact crossing audit.
            TriangleBoxTree tree = build_tri_tree(pos, tris);
            var cands = new List<int>(32);
            CrossingMemory.State[] states = memory?.StatesOf(pos, tris, triples, isExactDegen, tree, cands);
            int tested = 0;
            for (int i = 0; i < nT; ++i) {
                if (isExactDegen[i] || (states != null && states[i] == CrossingMemory.State.Known)) continue;
                ++tested;
                Index3i ti = tris[i];
                var triA = new Triangle3d(pos[ti.a], pos[ti.b], pos[ti.c]);
                var box = new AxisAlignedBox3d(triA.V0);
                box.Contain(triA.V1);
                box.Contain(triA.V2);
                cands.Clear();
                tree.Query(box, cands);
                for (int k = 0; k < cands.Count; ++k) {
                    int j = cands[k];
                    if (j <= i || isExactDegen[j] || (states != null && CrossingMemory.IsKnownApart(states[i], states[j]))) continue;
                    Index3i tj = tris[j];
                    // Skip shared=3 pairs (already recorded in sharedThreeHits).
                    if (shares_all_three(ti, tj)) continue;
                    var triB = new Triangle3d(pos[tj.a], pos[tj.b], pos[tj.c]);
                    if (TriangleTriangleFilter.IntersectsBeyondShared(ti, ref triA, tj, ref triB))
                        crossingPairs.Add(new Index2i(i, j));
                }
            }
            memory?.Keep(pos, tris, triples, crossingPairs, tested);
        }

        /// <summary>
        /// What the last audit_global found, so that the next one tests only the pairs with a triangle that has changed. Whether two triangles cross depends on
        /// their corners alone: two that both were there in the last audit, with the same corners at the same places, have the same answer.
        /// </summary>
        internal sealed class CrossingMemory
        {
            Vector3d[] pos;
            TriTripleEntry[] triples;
            bool[] crosses;

            /// <summary> the number of triangles whose pairs the last audit tested </summary>
            internal int Tested;

            /// <summary> what the last audit says about a triangle; Known: nothing that a pair with it needs a test for </summary>
            public enum State : byte { Known = 0, NearChange = 1, Crossed = 2, Changed = 4 }

            /// <summary> whether two triangles do not cross because both were there in the last audit and one of them crossed none </summary>
            public static bool IsKnownApart(State a, State b)
            {
                return ((a | b) & State.Changed) == 0 && (a & b & State.Crossed) == 0;
            }

            /// <summary>
            /// The states of the triangles: all pairs of which one is Known are apart, also with the changed ones. null: test all (no audit before, or much has changed)
            /// </summary>
            public State[] StatesOf(Vector3d[] pos, Index3i[] tris, TriTripleEntry[] triples, bool[] isExactDegen, TriangleBoxTree tree, List<int> near)
            {
                if (this.triples == null) return null;
                var states = new State[tris.Length];
                var changed = new List<int>();
                // both lists are in the order of the sorted corners
                int first = 0;
                for (int i = 0; i < triples.Length; ++i) {
                    while (first < this.triples.Length && compare_corners(this.triples[first], triples[i]) < 0) first++;
                    int t = triples[i].TriIdx;
                    bool known = false;
                    for (int k = first; k < this.triples.Length && compare_corners(this.triples[k], triples[i]) == 0; ++k) {
                        known = true;
                        if (crosses[this.triples[k].TriIdx]) states[t] |= State.Crossed;
                    }
                    if (!known || !is_at_same_place(tris[t].a, pos) || !is_at_same_place(tris[t].b, pos) || !is_at_same_place(tris[t].c, pos)) {
                        states[t] = State.Changed;
                        changed.Add(t);
                    }
                }
                if (changed.Count > tris.Length / 4) return null;
                foreach (int t in changed) {
                    if (isExactDegen[t]) continue;
                    var box = new AxisAlignedBox3d(pos[tris[t].a]);
                    box.Contain(pos[tris[t].b]);
                    box.Contain(pos[tris[t].c]);
                    near.Clear();
                    tree.Query(box, near);
                    foreach (int n in near) states[n] |= State.NearChange;
                }
                return states;
            }

            bool is_at_same_place(int v, Vector3d[] now)
            {
                return v < pos.Length && pos[v] == now[v];
            }

            static int compare_corners(TriTripleEntry a, TriTripleEntry b)
            {
                int c = a.A.CompareTo(b.A);
                if (c == 0) c = a.B.CompareTo(b.B);
                return c != 0 ? c : a.C.CompareTo(b.C);
            }

            public void Keep(Vector3d[] pos, Index3i[] tris, TriTripleEntry[] triples, List<Index2i> crossingPairs, int tested)
            {
                // (the callers change their arrays in place)
                this.pos = (Vector3d[])pos.Clone();
                this.triples = triples;
                Tested = tested;
                crosses = new bool[tris.Length];
                foreach (Index2i pair in crossingPairs) crosses[pair.a] = crosses[pair.b] = true;
            }
        }

        // the vertices of a small shell as a place for SpotCollapse (a closed one has at most two triangles per vertex, up to its holes)
        static void add_shell_place(List<(int[] Vertices, bool Shell)> places, List<Index3i> shell)
        {
            if (places == null || shell.Count > 2 * MaxSpotVertices) return;
            var vertices = new List<int>();
            foreach (Index3i t in shell) {
                add_sorted_unique(vertices, t.a);
                add_sorted_unique(vertices, t.b);
                add_sorted_unique(vertices, t.c);
            }
            places.Add((vertices.ToArray(), true));
        }

        // Exact post-rounding orientation audit (B1): for every positive material m, splits its rounded boundary into
        // edge-connected 2-manifold shells and checks exact signed volume via ExactPredicates.VolumeSign against exact
        // nesting depth (ExactRayTriangle.RayHitPerturbedDirection). Any zero-volume shell, inverted outer shell,
        // inverted cavity shell, or non-positive total material volume is reported so an inside-out result is never clean.
        // #2203: a correctly nested cavity that NotCleanReason's floating-point nesting test cannot see nested is reported too; one that
        // touches its encloser at a vertex of the complex is valid output (#2205, like an edge contact) and is only returned as a
        // candidate for thin-cell absorption (touchingCandidate*: its box and the materials inside it, void included).
        internal static int SidesMadeLast, SidesAllLast; internal static bool SidesKnown;      // (for the count of #4397 only)

        internal static void audit_rounded_orientations(
            Vector3d[] pos, Index3i[] tris, int[] sheets, List<Index2i> sheetKeys, ExactComplexFans exactFans,
            out List<int> invertedMaterials, out List<AxisAlignedBox3d> invertedShellBoxes,
            out List<int> touchingCandidateMaterials, out List<AxisAlignedBox3d> touchingCandidateBoxes, out List<AxisAlignedBox3d> pinchBoxes,
            List<(int[] Vertices, bool Shell)> places = null)
        {
            SidesMadeLast = SidesAllLast = 0; SidesKnown = exactFans != null;

            pinchBoxes = new List<AxisAlignedBox3d>();
            invertedMaterials = new List<int>();
            invertedShellBoxes = new List<AxisAlignedBox3d>();
            touchingCandidateMaterials = new List<int>();
            touchingCandidateBoxes = new List<AxisAlignedBox3d>();
            if (tris.Length == 0 || sheetKeys.Count == 0)
                return;

            var matList = new List<int>();
            for (int s = 0; s < sheetKeys.Count; ++s) {
                if (sheetKeys[s].a > 0) add_sorted_unique(matList, sheetKeys[s].a);
                if (sheetKeys[s].b > 0) add_sorted_unique(matList, sheetKeys[s].b);
            }

            var matToIdx = new Dictionary<int, int>(matList.Count);
            var matTrisAll = new List<Index3i>[matList.Count];
            // (the material on the other side of each of those triangles: the cell inside a cavity, #2203)
            var matOtherAll = new List<int>[matList.Count];
            for (int mi = 0; mi < matList.Count; ++mi) {
                matToIdx[matList[mi]] = mi;
                matTrisAll[mi] = new List<Index3i>();
                matOtherAll[mi] = new List<int>();
            }
            for (int i = 0; i < tris.Length; ++i) {
                Index2i sk = sheetKeys[sheets[i]];
                Index3i t = tris[i];
                if (sk.a > 0) {
                    matTrisAll[matToIdx[sk.a]].Add(t);
                    matOtherAll[matToIdx[sk.a]].Add(sk.b);
                }
                if (sk.b > 0) {
                    matTrisAll[matToIdx[sk.b]].Add(new Index3i(t.a, t.c, t.b));
                    matOtherAll[matToIdx[sk.b]].Add(sk.a);
                }
            }

            for (int mi = 0; mi < matList.Count; ++mi) {
                int m = matList[mi];
                List<Index3i> matTris = matTrisAll[mi];
                int nT = matTris.Count;
                if (nT == 0) continue;

                // Split material m's triangles into closed 2-manifold shells by pairing opposite half-edges (exact radial pairing at valence > 2).
                var triParent = new int[nT];
                for (int i = 0; i < nT; ++i) triParent[i] = i;

                // (with the fans of material m at each vertex, #2205: its triangle corners there joined across the paired edges)
                int[] cornerParent = pair_material_edges(pos, matTris, triParent);

                var shellList = new List<List<Index3i>>();
                var shellOther = new List<List<int>>();
                var rootToShell = new Dictionary<int, int>();
                for (int i = 0; i < nT; ++i) {
                    int r = uf_find(triParent, i);
                    int sid;
                    if (!rootToShell.TryGetValue(r, out sid)) {
                        sid = shellList.Count;
                        rootToShell[r] = sid;
                        shellList.Add(new List<Index3i>());
                        shellOther.Add(new List<int>());
                    }
                    shellList[sid].Add(matTris[i]);
                    shellOther[sid].Add(matOtherAll[mi][i]);
                }

                int nShells = shellList.Count;
                var shellSigns = new int[nShells];
                var shellBoxes = new AxisAlignedBox3d[nShells];
                for (int s = 0; s < nShells; ++s) {
                    shellSigns[s] = exact_volume_sign_of_tris(pos, shellList[s], out shellBoxes[s]);
                }

                bool matHasDefect = false;
                if (nShells == 1) {
                    if (shellSigns[0] <= 0) {
                        matHasDefect = true;
                        invertedShellBoxes.Add(shellBoxes[0]);
                        add_shell_place(places, shellList[0]);
                    }
                } else {
                    List<(int Shell, List<int> Enclosers)> cavities = null;
                    var walls = new ShellWalls[nShells];
                    for (int s = 0; s < nShells; ++s) {
                        if (shellSigns[s] == 0) {
                            matHasDefect = true;
                            invertedShellBoxes.Add(shellBoxes[s]);
                            add_shell_place(places, shellList[s]);
                            continue;
                        }
                        int depth = 0;
                        List<int> enclosers = null;
                        for (int o = 0; o < nShells; ++o) {
                            if (o == s) continue;
                            if (!boxes_intersect(shellBoxes[o], shellBoxes[s])) continue;
                            if (shell_is_inside_other_exact(pos, shellList[s], walls[o] ?? (walls[o] = new ShellWalls(pos, shellList[o])), shellBoxes[o])) {
                                depth++;
                                (enclosers ?? (enclosers = new List<int>())).Add(o);
                            }
                        }
                        bool expectedPositive = (depth & 1) == 0;
                        if (expectedPositive ? (shellSigns[s] < 0) : (shellSigns[s] > 0)) {
                            matHasDefect = true;
                            invertedShellBoxes.Add(shellBoxes[s]);
                            add_shell_place(places, shellList[s]);
                        } else if (!expectedPositive) {
                            (cavities ?? (cavities = new List<(int, List<int>)>())).Add((s, enclosers));
                        }
                    }
                    // #2203: correctly nested cavities that the material's extraction cannot give cleanly
                    if (cavities != null && !matHasDefect) {
                        cavities_not_clean_after_extraction(pos, shellList, cavities, out List<int> unclean, out List<int> touchingShells);
                        foreach (int s in unclean) {
                            // the materials that fill the cavity are flagged too (void included): thin-cell absorption takes its
                            // candidates from the flagged materials, and the cell to absorb is the one inside the cavity
                            matHasDefect = true;
                            invertedShellBoxes.Add(shellBoxes[s]);
                            foreach (int inside in shellOther[s])
                                if (inside >= 0)
                                    add_sorted_unique(invertedMaterials, inside);
                        }
                        foreach (int s in touchingShells) {
                            touchingCandidateBoxes.Add(shellBoxes[s]);
                            foreach (int inside in shellOther[s])
                                if (inside >= 0)
                                    add_sorted_unique(touchingCandidateMaterials, inside);
                        }
                    }
                    // Total exact signed volume of material m must also be strictly positive.
                    // (initialised: Stryker's mutants of the condition below would otherwise not compile, CS0165)
                    AxisAlignedBox3d matBox = AxisAlignedBox3d.Empty;
                    if (!matHasDefect && exact_volume_sign_of_tris(pos, matTris, out matBox) <= 0) {
                        matHasDefect = true;
                        invertedShellBoxes.Add(matBox);
                    }
                }

                // #2205: a pinch of material m (more than one fan of its triangles at a vertex, which ExtractMaterial splits into a contact)
                // is valid output when the exact complex has it (owner decision on #2205): every fan of the rounded complex at the vertex
                // comes from its own fan of the exact complex at the vertex's merge class. Otherwise the rounding or its repair made the
                // contact (two rounded fans from one exact fan, or a rounded fan from none): a defect like the voids of #2203. The materials
                // on the other side of its triangles there are thin-cell absorption candidates.
                if (exactFans != null) {
                    List<int> contacts = vertex_fans(matTris, cornerParent);
                    if (contacts != null) {
                        Dictionary<int, List<int>> corners = corners_at(matTris, contacts);
                        Dictionary<int, int> into = exactFans.MergedInto();
                        foreach (int vtx in contacts) {
                            if (exactFans.IsExactPinch(m, vtx, fan_neighbours(matTris, cornerParent, vtx, corners[vtx]), into))
                                continue;
                            matHasDefect = true;
                            var box = AxisAlignedBox3d.Empty;
                            foreach (int corner in corners[vtx]) {
                                Index3i t = matTris[corner / 3];
                                box.Contain(pos[t.a]); box.Contain(pos[t.b]); box.Contain(pos[t.c]);
                                int other = matOtherAll[mi][corner / 3];
                                if (other >= 0)
                                    add_sorted_unique(invertedMaterials, other);
                            }
                            pinchBoxes.Add(box);
                            places?.Add((new[] { vtx }, false));
                        }
                    }
                    exactFans.SidesSeen = 0;
                    SidesMadeLast += exactFans.SidesMade(m, matTris).Count;
                    SidesAllLast += exactFans.SidesSeen;
                    if (exactFans.AllSteps) {
                        foreach (Index2i side in exactFans.SidesMade(m, matTris)) {
                            matHasDefect = true;
                            var box = new AxisAlignedBox3d(pos[side.a]);
                            box.Contain(pos[side.b]);
                            pinchBoxes.Add(box);
                            places?.Add((new[] { side.a, side.b }, false));
                        }
                    }
                }

                if (matHasDefect)
                    add_sorted_unique(invertedMaterials, m);
            }
        }
    }
}
