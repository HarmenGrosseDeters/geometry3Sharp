using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class MeshRoundingRepair
    {
        // the components of the mesh in the order of connected_components, each walked in its order; null for one that clearly_kept
        // passes over (from ClearlyKeptFrom triangles on). CheckOnThisThread: every component is tested and walked, and
        // lastClearlyKept says whether clearly_kept passed over it (remove_tiny_components then checks it against its own decision)
        internal IEnumerable<List<int>> components_unless_clearly_kept()
        {
            component_labels(Mesh, out int[] compStart, out int[] compTris);
            lastCompStart = compStart;
            lastCompTris = compTris;
            var state = new byte[Mesh.MaxTriangleID];
            var stack = new List<int>();
            var walk = new List<int>();
            for (int c = 0; c + 1 < compStart.Length; ++c) {
                int first = compStart[c], compCount = compStart[c + 1] - first;
                bool tested = compCount >= ClearlyKeptFrom || check;
                ClearlyKeptTested += tested ? 1 : 0;
                lastClearlyKept = tested && ((ClearlyKeptForced && compCount >= ClearlyKeptFrom) || clearly_kept(compTris, first, compCount));
                if (lastClearlyKept && check == false) {
                    ClearlyKeptSkipped++;
                    yield return null;
                    continue;
                }
                walk_component(Mesh, compTris[first], state, stack, walk);
                yield return walk;
            }
        }
        bool lastClearlyKept;
        int[] lastCompStart, lastCompTris;
        /// <summary> (tests) every component of ClearlyKeptFrom triangles or more counts as clearly kept: with CheckOnThisThread the loop must throw
        /// on the first one it decides on, or whose keep shortcut does not hold </summary>
        internal bool ClearlyKeptForced;

        // the components of the triangles across edges (as connected_components finds them): compTris lists the triangles of
        // component c, by increasing id, at compStart[c] .. compStart[c + 1] - 1, and the components are in the order of their
        // smallest triangle id (the order in which connected_components yields them). The neighbours are read in parallel, each
        // triangle into its own slots; the union-find runs serially, joining to the smaller root
        internal static void component_labels(DMesh3 mesh, out int[] compStart, out int[] compTris)
        {
            int n = mesh.MaxTriangleID;
            var nb = new int[3 * n];
            gParallel.ForRange((n + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(n, (b + 1) * TriangleBlock);
                for (int t = b * TriangleBlock; t < end; ++t) {
                    if (mesh.IsTriangle(t) == false) {
                        nb[3 * t] = nb[3 * t + 1] = nb[3 * t + 2] = -1;
                        continue;
                    }
                    Index3i u = mesh.GetTriNeighbourTris(t);
                    nb[3 * t] = u.a; nb[3 * t + 1] = u.b; nb[3 * t + 2] = u.c;
                }
            });
            var parent = new int[n];
            for (int t = 0; t < n; ++t)
                parent[t] = t;
            int find(int x)
            {
                while (parent[x] != x) {
                    parent[x] = parent[parent[x]];
                    x = parent[x];
                }
                return x;
            }
            for (int t = 0; t < n; ++t) {
                for (int j = 0; j < 3; ++j) {
                    int u = nb[3 * t + j];
                    if (u <= t)
                        continue;
                    int ra = find(t), rb = find(u);
                    if (ra < rb) parent[rb] = ra;
                    else if (rb < ra) parent[ra] = rb;
                }
            }
            // (a root is the smallest id of its component: every join keeps the smaller root)
            var index = new int[n];
            int nc = 0;
            for (int t = 0; t < n; ++t) {
                if (mesh.IsTriangle(t) == false) {
                    index[t] = -1;
                    continue;
                }
                int r = find(t);
                index[t] = r == t ? nc++ : index[r];
            }
            compStart = new int[nc + 1];
            for (int t = 0; t < n; ++t)
                if (index[t] >= 0)
                    compStart[index[t] + 1]++;
            for (int c = 0; c < nc; ++c)
                compStart[c + 1] += compStart[c];
            compTris = new int[compStart[nc]];
            var fill = (int[])compStart.Clone();
            for (int t = 0; t < n; ++t)
                if (index[t] >= 0)
                    compTris[fill[index[t]]++] = t;
        }

        // the component of seed in the order of connected_components (depth first from it, the neighbours pushed in edge order),
        // into comp; state as there, shared by the walks of one labelling (a walk visits only its own component)
        internal static void walk_component(DMesh3 mesh, int seed, byte[] state, List<int> stack, List<int> comp)
        {
            comp.Clear();
            stack.Add(seed);
            state[seed] = 1;
            while (stack.Count > 0) {
                int t = stack[stack.Count - 1];
                stack.RemoveAt(stack.Count - 1);
                state[t] = 2;
                comp.Add(t);
                Index3i nbrs = mesh.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j) {
                    int u = nbrs[j];
                    if (u != DMesh3.InvalidID && state[u] == 0) {
                        stack.Add(u);
                        state[u] = 1;
                    }
                }
            }
        }

        // whether remove_tiny_components' loop would certainly pass over the component (count triangles of compTris from first):
        // not tiny, not thin, and kept by the shortcut of volume_below (so not of numerically zero volume, closed or not). Decided
        // from the same terms as the loop (area, the volume term relative to the same first corner, the box, the largest
        // coordinate), summed over fixed blocks in parallel and added in block order, with the margin ClearlyKeptMargin on every
        // sum the loop adds serially; the box and the largest coordinate are exact in any order. False where anything is not
        // finite or the margins do not decide: then the loop decides as before, so the decisions (and the order of what is
        // removed) are the same
        bool clearly_kept(int[] compTris, int first, int count)
        {
            if (count >= (1 << 28))
                return false;
            int nb = (count + ClearlyKeptBlock - 1) / ClearlyKeptBlock;
            var bArea = new double[nb];
            var bVol = new double[nb];
            var bAbs = new double[nb];
            var bLargest = new double[nb];
            var bBox = new AxisAlignedBox3d[nb];
            // (the loop's reference point: the first corner of the component's smallest triangle, its walk's first)
            Vector3d o = pos(Mesh.GetTriangle(compTris[first]).a);
            gParallel.ForRange(nb, (b) => {
                double sa = 0, sv = 0, sab = 0, lg = 0;
                AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                int end = Math.Min(count, (b + 1) * ClearlyKeptBlock);
                for (int i = b * ClearlyKeptBlock; i < end; ++i) {
                    int t = compTris[first + i];
                    Index3i tv = Mesh.GetTriangle(t);
                    sa += area(t);
                    Vector3d pa = pos(tv.a), pb = pos(tv.b), pc = pos(tv.c);
                    double term = (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    sv += term;
                    sab += Math.Abs(term);
                    box.Contain(pa); box.Contain(pb); box.Contain(pc);
                    lg = Math.Max(lg, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                }
                bArea[b] = sa; bVol[b] = sv; bAbs[b] = sab; bLargest[b] = lg; bBox[b] = box;
            });
            double sum = 0, vol = 0, abs = 0, largest = 0;
            AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
            for (int b = 0; b < nb; ++b) {
                sum += bArea[b]; vol += bVol[b]; abs += bAbs[b];
                largest = Math.Max(largest, bLargest[b]);
                bounds.Contain(bBox[b]);
            }
            const double d = ClearlyKeptMargin;
            int v0 = Mesh.GetTriangle(compTris[first]).a;
            // not tiny: the loop's sum is at least sum (1 - d)
            if (!(sum * (1 - d) >= 1e4 * sizeArea_of(v0)))
                return false;
            // not thin: the loop's |volume| is at least |vol| - d abs, its sum at most sum (1 + d)
            double volLow = Math.Abs(vol) - d * abs;
            if (!(2 * volLow >= maxLength_of(v0) * sum * (1 + d)))
                return false;
            // kept by volume_below's shortcut: every |p - o| is at most the box's diagonal, so the loop's tripleNorms is at most
            // count diag^3 (with its rounding) and its margin at most marginUp; t is at most ulp(largest) sum (1 + d)
            double diag = bounds.Diagonal.Length * (1 + d);
            double tnUp = count * diag * diag * diag * (1 + d);
            double marginUp = (count + 16) * 1.1102230246251565e-16 * tnUp * (1 + d);
            double tUp = ulp(largest) * sum * (1 + d);
            return 2 * (volLow - 8 * marginUp) >= tUp * (1 + d);
        }

        // the connected components of the triangles (across edges), in the order of MeshConnectedComponents.FindConnectedT
        // and each in its order: by increasing smallest triangle id, depth first from it with the neighbours pushed in
        // edge order (the same lists, without its filter delegates and range enumerator). The list is reused: read it
        // before the next component is asked for. Triangles removed while a component is read are not visited again
        internal static IEnumerable<List<int>> connected_components(DMesh3 mesh)
        {
            int n = mesh.MaxTriangleID;
            // 0 not visited, 1 on the stack, 2 done
            var state = new byte[n];
            var stack = new List<int>();
            var comp = new List<int>();
            for (int seed = 0; seed < n; ++seed) {
                if (state[seed] != 0 || mesh.IsTriangle(seed) == false)
                    continue;
                stack.Add(seed);
                state[seed] = 1;
                while (stack.Count > 0) {
                    int t = stack[stack.Count - 1];
                    stack.RemoveAt(stack.Count - 1);
                    state[t] = 2;
                    comp.Add(t);
                    Index3i nbrs = mesh.GetTriNeighbourTris(t);
                    for (int j = 0; j < 3; ++j) {
                        int u = nbrs[j];
                        if (u != DMesh3.InvalidID && state[u] == 0) {
                            stack.Add(u);
                            state[u] = 1;
                        }
                    }
                }
                yield return comp;
                comp.Clear();
            }
        }

        // a closed component as it was before the first edit (#1216): what the removal compares the repaired component with
        sealed class Before
        {
            public double Area, Volume, Largest;
            // six times the volume, exact: Total 2^Exponent (ExactPredicates.TryVolumeSum6Exact)
            public System.Numerics.BigInteger Total;
            public int Exponent;
            // BelowResolution: thinner than ResolutionUlps ulps, or of exactly zero volume; BelowReport: thinner than ReportUlps ulps
            // or than ReportBoundFraction of the bound (what does not make the repair not clean when it is removed)
            public bool Exact, BelowResolution, BelowReport;
        }
        // which components are measured before the edits: those within this factor of the two thresholds of the removal. (A
        // field for the tests only: no edit of the repair is known to take a component from outside twice the thresholds to
        // inside them, none of the 3474 procedural results of the study did, so the branch NotMeasured is reached there
        // with 0: nothing is measured)
        internal double MeasureWindow = 2;
        // how many components the last Apply measured before its edits; -1: it did not measure (nothing to repair and no
        // coarse coordinates, so no edit can follow: the pass over the components is saved)
        internal int MeasuredBefore = -1;
        // per vertex: the index in befores of the measured component it was in, -1 none, -2 more than one (a vertex where two
        // closed components touch)
        int[] beforeOfVertex;
        List<Before> befores;
        // The measurement is lazy (lever 1a, step 2, docs/research/EXACT_BOOLEAN_SPEED_LEVERS_2026-11.md): where it is due (an
        // edit can follow), Apply does not measure at once but only marks it due; the first change of the mesh records the mesh
        // as it is then (snapshot_before_edit, from begin_edit, set_vertex and remove_triangle: every change of the mesh goes
        // through one of them before it is made), and the first before_of measures that mesh: the mesh itself if nothing changed
        // it, else one rebuilt from the record with the same ids (snapshot_mesh). The measurement reads only the triangles' ids
        // and corners, the vertices' ids and positions, and the adjacency across edges (the depth-first order of
        // connected_components, the boundary edges), and in a DMesh3 the adjacency follows from the corners (an edge has at most
        // two triangles, AppendTriangle refuses a third), so the rebuilt mesh gives the measurement of the mesh before the first
        // change, bit for bit, and the removal decides the same. The record is two flat arrays (corners per triangle id,
        // positions per vertex id): a copy of the DMesh3 (thousands of blocks) cost as much in collections as the measurement it
        // saves. The measurement (the connected components and four sums per triangle, on one thread) is saved where the
        // removal never asks: a mesh whose edited components are neither tiny nor thin, as the large results of a boolean
        // (keepSnapshot: the record is taken and kept to the end of the edits for the measured drift, measured_stage, also where no
        // measurement is due)
        bool measureDue, snapshotTaken, keepSnapshot;
        // (the record: per triangle id its corners, -1 for no triangle; per vertex id its position and whether it is a vertex)
        int[] snapTriangles;
        double[] snapPositions;
        bool[] snapIsVertex;
        // for tests: whether the last Apply's measurement was due (where an edit can follow); MeasuredBefore stays -1 where it
        // was due but never asked for (with CheckOnThisThread it is always taken, and compared with one taken at once)
        internal bool MeasurementDue;
        // for tests: Apply on this thread takes the measurement at once where it is due (the reference of the lazy one): the
        // results must be the same
        [ThreadStatic] internal static bool EagerSetupOnThisThread;
        bool eagerSetup;
        // (with CheckOnThisThread: the measurement taken at once, compared with the lazy one)
        int[] checkBeforeOfVertex;
        List<Before> checkBefores;

        // the coordinates and corners of a component's triangles, as the exact volume routines take them
        static void component_arrays(DMesh3 mesh, List<int> comp, out double[] xyz, out int[] corners)
        {
            var index = new Dictionary<int, int>();
            var list = new List<double>();
            corners = new int[3 * comp.Count];
            for (int i = 0; i < comp.Count; ++i) {
                Index3i tv = mesh.GetTriangle(comp[i]);
                for (int k = 0; k < 3; ++k) {
                    if (index.TryGetValue(tv[k], out int id) == false) {
                        index[tv[k]] = id = list.Count / 3;
                        Vector3d p = mesh.GetVertex(tv[k]);
                        list.Add(p.x); list.Add(p.y); list.Add(p.z);
                    }
                    corners[3 * i + k] = id;
                }
            }
            xyz = list.ToArray();
        }

        // measures, before the first edit, the closed components that the removal may meet as tiny or thin: those within twice
        // its two thresholds (a component that is neither then and is tiny or thin after the edits is removed as before #1216,
        // RemovalReasons.NotMeasured: its thickness has halved or its area has). Per component: area, volume, largest coordinate,
        // the exact volume sum, and whether it is thinner than ResolutionUlps units in the last place of its largest coordinate
        // (the test of numerically_zero_volume with that factor: exact for the computed area)
        // (maxVertexID: the largest vertex id of the mesh measured, plus one; a rebuilt record may end at a smaller one, see snapshot_mesh)
        static void measure_components_before(MeshRoundingRepair r, DMesh3 mesh, int maxVertexID, out int[] beforeOfVertex, out List<Before> befores)
        {
            beforeOfVertex = new int[maxVertexID];
            for (int v = 0; v < beforeOfVertex.Length; ++v)
                beforeOfVertex[v] = -1;
            befores = new List<Before>();
            foreach (List<int> comp in connected_components(mesh)) {
                double sum = 0, volume = 0, largest = 0, tripleNorms = 0;
                bool closed = true;
                Vector3d o = mesh.GetVertex(mesh.GetTriangle(comp[0]).a);
                foreach (int t in comp) {
                    Index3i tv = mesh.GetTriangle(t), te = mesh.GetTriEdges(t);
                    Vector3d pa = mesh.GetVertex(tv.a), pb = mesh.GetVertex(tv.b), pc = mesh.GetVertex(tv.c);
                    sum += 0.5 * (pb - pa).Cross(pc - pa).Length;
                    volume += (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                    largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                    closed &= mesh.IsBoundaryEdge(te.a) == false && mesh.IsBoundaryEdge(te.b) == false && mesh.IsBoundaryEdge(te.c) == false;
                }
                int v0 = mesh.GetTriangle(comp[0]).a;
                // (twice the thresholds of remove_tiny_components; a sum that is not finite is not below them)
                if (closed == false || !(sum < r.MeasureWindow * 1e4 * r.sizeArea_of(v0) || 2 * Math.Abs(volume) < r.MeasureWindow * r.maxLength_of(v0) * sum))
                    continue;
                var b = new Before() { Area = sum, Volume = volume, Largest = largest };
                component_arrays(mesh, comp, out double[] xyz, out int[] corners);
                b.Exact = ExactPredicates.TryVolumeSum6Exact(xyz, corners, out b.Total, out b.Exponent);
                // (an exact volume of zero is below every resolution: the test of numerically_zero_volume does not decide where the
                // area is so small that its threshold underflows)
                bool zero = b.Exact && b.Total.IsZero;
                b.BelowResolution = zero || numerically_zero_volume(mesh, comp, volume, sum, largest, tripleNorms, ResolutionUlps);
                // (the fraction of the bound: two products in doubles, the fraction times the bound and that times the area in
                // thinner_than, each rounded once; the bound and the area scale exactly with 2^k, so both products and the test
                // do too)
                b.BelowReport = b.BelowResolution || numerically_zero_volume(mesh, comp, volume, sum, largest, tripleNorms, ReportUlps)
                    || thinner_than(mesh, comp, volume, sum, tripleNorms, ReportBoundFraction * r.maxLength_of(v0));
                foreach (int t in comp) {
                    Index3i tv = mesh.GetTriangle(t);
                    for (int k = 0; k < 3; ++k)
                        beforeOfVertex[tv[k]] = (beforeOfVertex[tv[k]] == -1 || beforeOfVertex[tv[k]] == befores.Count) ? befores.Count : -2;
                }
                befores.Add(b);
            }
        }

        // the measurement where it is due: taken at once (EagerSetupOnThisThread), else marked due (see measureDue); with
        // CheckOnThisThread also taken at once, to compare
        void measure_due()
        {
            MeasurementDue = true;
            if (eagerSetup) {
                measure_components_before(this, Mesh, Mesh.MaxVertexID, out beforeOfVertex, out befores);
                MeasuredBefore = befores.Count;
                return;
            }
            measureDue = true;
            if (check)
                measure_components_before(this, Mesh, Mesh.MaxVertexID, out checkBeforeOfVertex, out checkBefores);
        }

        // before a change of the mesh while the measurement is due: the record it is taken from (see measureDue; in parallel over
        // blocks of ids, each id its own slots)
        void snapshot_before_edit()
        {
            if ((measureDue == false && keepSnapshot == false) || snapshotTaken)
                return;
            snapshotTaken = true;
            int nt = Mesh.MaxTriangleID, nv = Mesh.MaxVertexID;
            var tris = new int[3 * nt];
            gParallel.ForRange((nt + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(nt, (b + 1) * TriangleBlock);
                for (int t = b * TriangleBlock; t < end; ++t) {
                    Index3i tv = Mesh.IsTriangle(t) ? Mesh.GetTriangle(t) : new Index3i(-1, -1, -1);
                    tris[3 * t] = tv.a; tris[3 * t + 1] = tv.b; tris[3 * t + 2] = tv.c;
                }
            });
            var positions = new double[3 * nv];
            var isVertex = new bool[nv];
            gParallel.ForRange((nv + TriangleBlock - 1) / TriangleBlock, (b) => {
                int end = Math.Min(nv, (b + 1) * TriangleBlock);
                for (int v = b * TriangleBlock; v < end; ++v) {
                    if (Mesh.IsVertex(v) == false)
                        continue;
                    isVertex[v] = true;
                    Vector3d p = Mesh.GetVertex(v);
                    positions[3 * v] = p.x; positions[3 * v + 1] = p.y; positions[3 * v + 2] = p.z;
                }
            });
            snapTriangles = tris;
            snapPositions = positions;
            snapIsVertex = isVertex;
        }

        // the mesh of the record, with its ids: the vertices and then the triangles inserted in id order (the adjacency is that of
        // the corners, see measureDue). Its MaxVertexID and MaxTriangleID can be smaller than the record's: a DMesh3 keeps them
        // where the last ids were removed, the rebuild ends at the last live one; the measurement reads no id beyond those and
        // takes the record's vertex count for beforeOfVertex
        DMesh3 snapshot_mesh()
        {
            var m = new DMesh3(false);
            int nv = snapIsVertex.Length, nt = snapTriangles.Length / 3;
            m.BeginUnsafeVerticesInsert();
            for (int v = 0; v < nv; ++v)
                if (snapIsVertex[v] && m.InsertVertex(v, new NewVertexInfo(new Vector3d(snapPositions[3 * v], snapPositions[3 * v + 1], snapPositions[3 * v + 2]))) != MeshResult.Ok)
                    throw new InvalidOperationException("MeshRoundingRepair: the record of the mesh before the edits does not rebuild");
            m.EndUnsafeVerticesInsert();
            m.BeginUnsafeTrianglesInsert();
            for (int t = 0; t < nt; ++t)
                if (snapTriangles[3 * t] >= 0 && m.InsertTriangle(t, new Index3i(snapTriangles[3 * t], snapTriangles[3 * t + 1], snapTriangles[3 * t + 2])) != MeshResult.Ok)
                    throw new InvalidOperationException("MeshRoundingRepair: the record of the mesh before the edits does not rebuild");
            m.EndUnsafeTrianglesInsert();
            if (m.MaxVertexID > nv || m.MaxTriangleID > nt)
                throw new InvalidOperationException("MeshRoundingRepair: the record of the mesh before the edits does not rebuild");
            return m;
        }

        void drop_snapshot()
        {
            snapshotTaken = false;
            snapTriangles = null;
            snapPositions = null;
            snapIsVertex = null;
        }

        // the due measurement, on the mesh before its first change
        void measure_now()
        {
            if (measureDue == false)
                return;
            if (snapshotTaken)
                measure_components_before(this, snapshot_mesh(), snapIsVertex.Length, out beforeOfVertex, out befores);
            else
                measure_components_before(this, Mesh, Mesh.MaxVertexID, out beforeOfVertex, out befores);
            MeasuredBefore = befores.Count;
            measureDue = false;
            if (keepSnapshot == false)
                drop_snapshot();
            if (checkBefores != null) {
                bool same = checkBefores.Count == befores.Count && checkBeforeOfVertex.Length == beforeOfVertex.Length;
                for (int i = 0; same && i < befores.Count; ++i) {
                    Before x = befores[i], y = checkBefores[i];
                    same = x.Area.Equals(y.Area) && x.Volume.Equals(y.Volume) && x.Largest.Equals(y.Largest) && x.Total == y.Total
                        && x.Exponent == y.Exponent && x.Exact == y.Exact && x.BelowResolution == y.BelowResolution && x.BelowReport == y.BelowReport;
                }
                for (int v = 0; same && v < beforeOfVertex.Length; ++v)
                    same = beforeOfVertex[v] == checkBeforeOfVertex[v];
                checkBefores = null;
                checkBeforeOfVertex = null;
                if (same == false)
                    throw new InvalidOperationException("MeshRoundingRepair: the lazy measurement before the edits differs from one taken at once");
            }
        }

        // the measurement of the component before the edits, or null: not measured, or its vertices do not name one
        // measured component (the edits add no vertex and stay within a component, so every vertex of the component was in
        // it then; a vertex shared with another measured component names none)
        Before before_of(List<int> comp)
        {
            measure_now();
            if (beforeOfVertex == null)
                return null;
            int found = -1;
            foreach (int t in comp) {
                Index3i tv = Mesh.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    int b = tv[k] < beforeOfVertex.Length ? beforeOfVertex[tv[k]] : -1;
                    if (b == -2)
                        continue;
                    if (b == -1 || (found >= 0 && b != found))
                        return null;
                    found = b;
                }
            }
            return found >= 0 ? befores[found] : null;
        }

        /// <summary> true when apply() skipped repair_passes because every component was already unconditionally doomed (#2478, lever 1 variant 1A) </summary>
        internal bool EarlyRemovedAllDoomed;
        // for tests: disable the all-doomed early exit on this thread (the reference path before #2478)
        [ThreadStatic] internal static bool NoEarlyDoomedExitOnThisThread;

        // (#2478, lever 1 variant 1A): true when every component of the unedited mesh is a closed sub-resolution shell
        // that remove_tiny_components() removes with Resolvable == false (decided on the exact result before repair edits,
        // so sub-resolution slivers are not inflated by fix_degenerate / position_search when every component is doomed):
        // - has an initial degenerate triangle, is tiny/thin/zero-volume, passes the ScaleDisparity guard, and is
        //   BelowResolution (< 4 ulps, measured before the edits), OR
        // - has no initial degenerate triangle, is ZeroVolume (< 1 ulp), and cannot be touched by any edit (no initial
        //   intersecting pair, no vertex at a shared position in atPosition, and no vertex shared with another component;
        //   otherwise an edit could mark it touched and change its RemovalReason from ZeroVolume to BelowResolution).
        // Requires RemoveTinyComponents, !FixedHard, !KeepWhenEmptied, and bad.Count > 0 (guaranteeing remove_tiny_components
        // runs on master). Pure read-only check: returns false on the first non-doomed component without touching ClearlyKept*
        // counters or triggering lazy measurement (measure_now / MeasuredBefore / checkBefores stay untouched).
        [MethodImpl(JitHints.Optimize)]
        bool all_components_doomed(List<int> bad, List<Index2i> pairs)
        {
            if (RemoveTinyComponents == false || FixedHard || KeepWhenEmptied || bad.Count == 0)
                return false;
            component_labels(Mesh, out int[] compStart, out int[] compTris);
            int numComps = compStart.Length - 1;
            if (numComps <= 0)
                return false;
            for (int c = 0; c < numComps; ++c) {
                int first = compStart[c], compCount = compStart[c + 1] - first;
                if (compCount >= ClearlyKeptFrom && clearly_kept(compTris, first, compCount))
                    return false;
            }
            int[] vtxComp = null;
            if (numComps > 1) {
                vtxComp = new int[Mesh.MaxVertexID];
                for (int c = 0; c < numComps; ++c) {
                    int tag = c + 1;
                    for (int i = compStart[c]; i < compStart[c + 1]; ++i) {
                        Index3i tv = Mesh.GetTriangle(compTris[i]);
                        for (int k = 0; k < 3; ++k) {
                            int v = tv[k];
                            int prev = vtxComp[v];
                            if (prev == 0) vtxComp[v] = tag;
                            else if (prev != tag) vtxComp[v] = -1;
                        }
                    }
                }
            }
            var isBad = new bool[Mesh.MaxTriangleID];
            foreach (int t in bad)
                isBad[t] = true;
            bool[] inPair = null;
            if (pairs.Count > 0) {
                inPair = new bool[Mesh.MaxTriangleID];
                foreach (Index2i pr in pairs) {
                    if (pr.a >= 0 && pr.a < inPair.Length) inPair[pr.a] = true;
                    if (pr.b >= 0 && pr.b < inPair.Length) inPair[pr.b] = true;
                }
            }
            bool[] inSharedPos = null;
            if (atPosition != null) {
                foreach (List<int> list in atPosition.Values) {
                    if (list.Count > 1) {
                        if (inSharedPos == null)
                            inSharedPos = new bool[Mesh.MaxVertexID];
                        foreach (int v in list)
                            inSharedPos[v] = true;
                    }
                }
            }
            var state = new byte[Mesh.MaxTriangleID];
            var stack = new List<int>();
            var walk = new List<int>();
            for (int c = 0; c < numComps; ++c) {
                walk_component(Mesh, compTris[compStart[c]], state, stack, walk);
                bool closed = true, hasBad = false, mayEdit = false, hasUniqueVtx = vtxComp == null;
                double sum = 0, volume = 0, largest = 0, tripleNorms = 0;
                Vector3d o = pos(Mesh.GetTriangle(walk[0]).a);
                foreach (int t in walk) {
                    Index3i tv = Mesh.GetTriangle(t), te = Mesh.GetTriEdges(t);
                    closed &= Mesh.IsBoundaryEdge(te.a) == false && Mesh.IsBoundaryEdge(te.b) == false && Mesh.IsBoundaryEdge(te.c) == false;
                    if (closed == false)
                        return false;
                    hasBad |= isBad[t];
                    if (vtxComp != null) {
                        if (vtxComp[tv.a] > 0 || vtxComp[tv.b] > 0 || vtxComp[tv.c] > 0) hasUniqueVtx = true;
                        if (hasBad == false && (vtxComp[tv.a] < 0 || vtxComp[tv.b] < 0 || vtxComp[tv.c] < 0)) mayEdit = true;
                    }
                    if (hasBad == false) {
                        if (inPair != null && inPair[t]) mayEdit = true;
                        if (inSharedPos != null && (inSharedPos[tv.a] || inSharedPos[tv.b] || inSharedPos[tv.c])) mayEdit = true;
                    }
                    sum += area(t);
                    Vector3d pa = pos(tv.a), pb = pos(tv.b), pc = pos(tv.c);
                    volume += (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                    largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                }
                int v0 = Mesh.GetTriangle(walk[0]).a;
                bool tiny = sum < 1e4 * sizeArea_of(v0), thin = 2 * Math.Abs(volume) < maxLength_of(v0) * sum;
                // (when hasBad && (tiny || thin), zeroVolume is not needed here; avoids a redundant exact volume check)
                bool zeroVolume = (hasBad && (tiny || thin)) ? false : numerically_zero_volume(Mesh, walk, volume, sum, largest, tripleNorms);
                if (tiny == false && thin == false && zeroVolume == false)
                    return false;
                if (hasBad == false) {
                    if (zeroVolume == false || mayEdit)
                        return false;
                    continue;
                }
                if (tiny == false && Math.Abs(volume) >= 1e-3 * sum * Math.Sqrt(sum))
                    return false;
                // Defensive guard mirroring before_of(): if every vertex of a closed component were shared with another
                // component (bowtie), measure_components_before marks all of them -2 so before_of returns null (NotMeasured).
                if (hasUniqueVtx == false)
                    return false;
                if (!(sum < MeasureWindow * 1e4 * sizeArea_of(v0) || 2 * Math.Abs(volume) < MeasureWindow * maxLength_of(v0) * sum))
                    return false;
                // Reachable (sum == 0 on all-zero-area components, or subnormal scale); conservatively falls back to
                // the normal repair passes (numerically_zero_volume -> volume_below also returns false when resT < MinNormal).
                double resT = ResolutionUlps * ulp(largest) * sum;
                if (!(resT >= ExactPredicates.MinNormal) || numerically_zero_volume(Mesh, walk, volume, sum, largest, tripleNorms, ResolutionUlps) == false)
                    return false;
            }
            return true;
        }

        // Closed components that the repair edited (or that keep a degenerate triangle) and that are tiny or thin by the bound
        // go if (#1216, owner 2026-11-22)
        // - they were thinner than ResolutionUlps units in the last place of their largest coordinate before the edits (their
        //   coordinates do not resolve them: the slivers between nearly coincident surfaces), or
        // - a defect is left in them (a degenerate triangle, an intersecting pair, a contact the rounding made), or
        // - the edits changed their volume by more than a factor 2 or turned it over (the repair has mangled them: their own
        //   triangles were below the degenerate area), or
        // - they were not measured before the edits (neither tiny nor thin then, within a factor 2).
        // Otherwise they stay: a thin solid of the exact result that the repair left as it was (before #1216 every such
        // component went, whatever the size of the edit and whatever it left). Of the last three kinds, those that were at least
        // ReportUlps ulps and ReportBoundFraction of the bound thick before the edits (and the unmeasured ones) are solids that
        // matter at the scale of the mesh: they are counted in RemovedResolvable and the repair is not clean; thinner ones are
        // listed only (the slivers between copies a few ulps apart reach some tens of ulps of their own largest coordinate where
        // they lie near a coordinate plane; the residues of an earlier rounding in a chain are as thick as its drift). Untouched components go as before (#1067):
        // those of numerically zero volume (thickness 2 |V| / area below the ulp of the largest coordinate, any orientation,
        // whatever encloses them) and tiny ones that are inside out and enclosed by nothing (a residue). Called only when the
        // repair edited or found something: a mesh with nothing to repair keeps such components (reported by NotCleanReason),
        // but for those of a Boolean result that lie on the wrong side of the surface (remove_misplaced_parts).
        // Every removed component is listed in RemovedComponentInfos
        [MethodImpl(JitHints.Optimize)]
        int remove_tiny_components(List<int> bad, List<Index2i> pairs)
        {
            // (marks instead of hash sets; the components in the order of MeshConnectedComponents.FindConnectedT, each
            // in its order, so the sums below are the same, bit for bit)
            var isBad = new bool[Mesh.MaxTriangleID];
            foreach (int t in bad)
                isBad[t] = true;
            var isTouched = new bool[Mesh.MaxVertexID];
            // (the edits add no vertices: every touched id is below MaxVertexID)
            foreach (int v in touched)
                isTouched[v] = true;
            // what else counts as a defect left in a component: the triangles of an intersecting pair, the vertices of a
            // contact the rounding made
            var inPair = new bool[Mesh.MaxTriangleID];
            foreach (Index2i pr in pairs) {
                if (pr.a >= 0 && pr.a < inPair.Length) inPair[pr.a] = true;
                if (pr.b >= 0 && pr.b < inPair.Length) inPair[pr.b] = true;
            }
            bool[] inContact = null;
            if (PointIdF != null && atPosition != null) {
                foreach (List<int> group in false_contacts()) {
                    if (inContact == null)
                        inContact = new bool[Mesh.MaxVertexID];
                    foreach (int v in group)
                        inContact[v] = true;
                }
            }
            // the components to remove, decided first and removed after the loop: removing a closed component changes no
            // other component, so the decisions are the same as when removing on the way (and in the same order).
            // before1216: what the rule before #1216 would remove (every edited tiny or thin component), for KeepWhenEmptied
            var remove = new List<int[]>();
            var infos = new List<RemovedComponentInfo>();
            var before1216 = new List<int[]>();
            int before1216Tris = 0, invertedTris = 0;
            List<int[]> inverted = null;
            List<RemovedComponentInfo> invertedInfos = null;
            // (the components by a labelling: a large one that is certainly neither tiny, nor thin, nor of numerically zero volume
            // is passed over without its depth-first walk; every other one is walked as connected_components walks it, in the same
            // order of components: components_unless_clearly_kept)
            lastCompStart = lastCompTris = null;
            foreach (List<int> comp in components_unless_clearly_kept()) {
                if (comp == null)
                    continue;
                bool kept = lastClearlyKept;
                bool hasBad = false, defect = false;
                double sum = 0, volume = 0, largest = 0, tripleNorms = 0;
                AxisAlignedBox3d bounds = AxisAlignedBox3d.Empty;
                // (the volume relative to a point of the component, against cancellation far from the origin)
                Vector3d o = pos(Mesh.GetTriangle(comp[0]).a);
                foreach (int t in comp) {
                    Index3i tv = Mesh.GetTriangle(t);
                    hasBad |= isBad[t] || isTouched[tv.a] || isTouched[tv.b] || isTouched[tv.c];
                    defect |= isBad[t] || inPair[t] || (inContact != null && (inContact[tv.a] || inContact[tv.b] || inContact[tv.c]));
                    sum += area(t);
                    Vector3d pa = pos(tv.a), pb = pos(tv.b), pc = pos(tv.c);
                    bounds.Contain(pa); bounds.Contain(pb); bounds.Contain(pc);
                    double term = (pa - o).Dot((pb - o).Cross(pc - o)) / 6;
                    volume += term;
                    tripleNorms += (pa - o).Length * (pb - o).Length * (pc - o).Length;
                    largest = Math.Max(largest, Math.Max(pa.MaxAbs, Math.Max(pb.MaxAbs, pc.MaxAbs)));
                }
                // tiny, or (closed) thinner than maxLength: a slab of thickness h has about volume = h area / 2
                int v0 = Mesh.GetTriangle(comp[0]).a;
                bool tiny = sum < 1e4 * sizeArea_of(v0), thin = 2 * Math.Abs(volume) < maxLength_of(v0) * sum;
                // numerically zero volume (#1067): see numerically_zero_volume
                // (closed first: the exact test is for closed components only, and costs a pass over the component)
                bool closed = true;
                foreach (int t in comp) {
                    Index3i te = Mesh.GetTriEdges(t);
                    closed &= Mesh.IsBoundaryEdge(te.a) == false && Mesh.IsBoundaryEdge(te.b) == false && Mesh.IsBoundaryEdge(te.c) == false;
                }
                bool zeroVolume = closed && numerically_zero_volume(Mesh, comp, volume, sum, largest, tripleNorms);
                if (kept) {
                    // (and the keep shortcut of volume_below held for the zero-volume threshold: clearly_kept certifies the shortcut,
                    // not only its answer)
                    double shortcutMargin = (comp.Count + 16) * 1.1102230246251565e-16 * tripleNorms;
                    if (tiny || thin || zeroVolume || !(2 * (Math.Abs(volume) - 8 * shortcutMargin) >= ulp(largest) * sum))
                        throw new InvalidOperationException("MeshRoundingRepair: clearly_kept passed over a component that the loop decides on");
                    ClearlyKeptSkipped++;
                }
                if (tiny == false && thin == false && zeroVolume == false)
                    continue;
                // (only closed ones: an open component may close the rest by position, eg sheets that touch along an
                // edge with their own vertices; removing it would leave holes)
                if (closed == false)
                    continue;
                if (hasBad == false) {
                    // untouched by the edits (#1067): kept as it is, unless
                    // - its volume is numerically zero: a closed sheet whose thickness 2 |V| / area is below the unit in the last place
                    //   of its largest coordinate has no thickness that its coordinates can tell from zero (the p0008 residue: a
                    //   double-sided sheet of thickness 2e-18 at coordinates of 0.3, whatever its orientation, whatever encloses it;
                    //   the solid it was cut from is gone). A sheet with a thickness of a few ulps is a solid that its coordinates
                    //   can resolve, and stays; or
                    // - it is tiny, inside out and enclosed by nothing (below): a residue that NotCleanReason reports as inside out.
                    //   Only tiny ones: a thin one may be a real foil that merely has the wrong orientation, which is reported,
                    //   not deleted. A cavity (enclosed) is a legitimate result and stays. (The exact sign of the volume is a
                    //   pre-filter: the nesting test flags only inside-out components, but builds trees)
                    if (zeroVolume) {
                        int[] ids = comp.ToArray();
                        remove.Add(ids);
                        before1216.Add(ids);
                        before1216Tris += ids.Length;
                        infos.Add(removed_info(comp.Count, sum, volume, largest, bounds, RemovalReasons.ZeroVolume));
                        continue;
                    }
                    if (tiny) {
                        int[] ids = comp.ToArray();
                        if (gs.MeshPostRepairCleanup.volume_sign(Mesh, ids) < 0) {
                            (inverted ?? (inverted = new List<int[]>())).Add(ids);
                            invertedTris += ids.Length;
                            (invertedInfos ?? (invertedInfos = new List<RemovedComponentInfo>())).Add(removed_info(comp.Count, sum, volume, largest, bounds, RemovalReasons.InsideOutResidue));
                        }
                    }
                    continue;
                }
                // never as thin a component that holds real volume for its area (a sphere has |V| = 0.094 A^1.5, a slab
                // of thickness h about h A / 2): thin by the bound but not by its shape, it is kept and counted
                // (ScaleDisparity, not clean). Tiny components go, as decided (SAFE_ROUNDING.md section 1). (Before the
                // rule of #1216, so that such a component is counted as it was)
                if (tiny == false && Math.Abs(volume) >= 1e-3 * sum * Math.Sqrt(sum)) {
                    ScaleDisparity++;
                    if (scaleDisparityLocated == false) {
                        scaleDisparityAt = bounds.Center;
                        scaleDisparityLocated = true;
                    }
                    continue;
                }
                int[] edited = comp.ToArray();
                before1216.Add(edited);
                before1216Tris += edited.Length;
                // the rule of #1216
                Before b = before_of(comp);
                RemovalReasons reason;
                if (b == null || b.Exact == false)
                    reason = RemovalReasons.NotMeasured;
                else if (b.BelowResolution)
                    reason = RemovalReasons.BelowResolution;
                else if (defect)
                    reason = RemovalReasons.StillDefective;
                else if (volume_changed(b, comp))
                    reason = RemovalReasons.VolumeChanged;
                else if (zeroVolume)
                    // (numerically zero after the edits, though neither below the resolution before nor changed by a factor 2:
                    // its area has grown; no thickness is left that its coordinates can tell from zero, #1067)
                    reason = RemovalReasons.ZeroVolume;
                else
                    continue;
                remove.Add(edited);
                RemovedComponentInfo info = reason == RemovalReasons.NotMeasured ? removed_info(comp.Count, sum, volume, largest, bounds, reason)
                    : removed_info(comp.Count, b.Area, b.Volume, b.Largest, bounds, reason);
                // (what makes the repair not clean: a solid of ReportUlps ulps and ReportBoundFraction of the bound or more that did
                // not survive the repair)
                info.Resolvable = reason == RemovalReasons.NotMeasured || (reason != RemovalReasons.BelowResolution && b.BelowReport == false);
                if (reason == RemovalReasons.ZeroVolume) {
                    // (as it is now: what the report says of a zero volume)
                    bool resolvable = info.Resolvable;
                    RemovedComponentInfo measured = info;
                    info = removed_info(comp.Count, sum, volume, largest, bounds, reason);
                    info.Resolvable = resolvable;
                    keep_measured_before(info, measured);
                }
                infos.Add(info);
            }
            gs.MeshPostRepairCleanup.FlaggedInvertedEvaluator invEval = null;
            Func<List<int[]>, List<int[]>, List<int[]>> evalFlagged = (cands, gone) => {
                if (DisableFastFlaggedInvertedOnThisThread || lastCompStart == null)
                    return flagged_inverted(cands, gone);
                if (invEval == null)
                    invEval = new gs.MeshPostRepairCleanup.FlaggedInvertedEvaluator(Mesh, lastCompStart, lastCompTris);
                FastFlaggedInvertedCalls++;
                List<int[]> fast = invEval.Evaluate(cands, gone);
                if (check) {
                    List<int[]> reference = flagged_inverted(cands, gone);
                    bool sameList = reference.Count == fast.Count;
                    for (int k = 0; sameList && k < reference.Count; ++k)
                        sameList = reference[k].Length == fast[k].Length && reference[k][0] == fast[k][0];
                    if (sameList == false)
                        throw new InvalidOperationException($"MeshRoundingRepair: fast flagged_inverted ({fast.Count}) differs from reference ({reference.Count})");
                }
                return fast;
            };
            List<int[]> oldFlagged = null;
            bool oldFlaggedComputed = false;
            // never all of a non-empty mesh whose input was itself thin or tiny (#985, KeepWhenEmptied): the scale is that
            // of the largest component, so a flattened or long thin solid is thin or tiny by its own diagonal. Then nothing
            // is removed (every component stays, so that no cavity is lost) and each is counted as ScaleDisparity: the
            // repair is not clean. Without KeepWhenEmptied a result of thin pieces only goes (the slivers of A - A',
            // owner 2026-11-16). Judged on what the rule before #1216 would remove, so that the result and its verdict are
            // those of before where that rule would have emptied the mesh
            if (KeepWhenEmptied && before1216.Count > 0 && (DisableFastFlaggedInvertedOnThisThread || before1216Tris + invertedTris >= Mesh.TriangleCount)) {
                var all = new List<int[]>(before1216);
                if (inverted != null) {
                    oldFlagged = evalFlagged(inverted, before1216);
                    oldFlaggedComputed = true;
                    all.AddRange(oldFlagged);
                }
                int triangles = 0;
                foreach (int[] comp in all)
                    triangles += comp.Length;
                if (triangles == Mesh.TriangleCount)
                    return keep_all(all);
            }
            if (inverted != null) {
                // (the nesting is judged on the mesh without the edited components that go, as they are removed before: a
                // tiny solid that encloses a residue does not make it a cavity; a copy with the same ids. Only the
                // components it flags as inside out go. Since #1216 fewer edited components go, which changes the nesting
                // depth of what they enclose: a residue goes only if it is inside out both without the components that go
                // now and without those the rule before #1216 removed, so that nothing goes that stayed before)
                bool same = remove.Count == before1216.Count;
                if (DisableFastFlaggedInvertedOnThisThread) {
                    HashSet<int[]> old = same ? null : new HashSet<int[]>(flagged_inverted(inverted, before1216));
                    var flaggedInfos = new List<RemovedComponentInfo>();
                    foreach (int[] comp in flagged_inverted(inverted, remove))
                        if (same || old.Contains(comp)) {
                            remove.Add(comp);
                            flaggedInfos.Add(invertedInfos[inverted.IndexOf(comp)]);
                        }
                    infos.AddRange(flaggedInfos);
                } else {
                    List<int[]> flaggedRemove = evalFlagged(inverted, remove);
                    if (flaggedRemove.Count > 0) {
                        HashSet<int[]> old = null;
                        if (same == false) {
                            List<int[]> flaggedOld = oldFlaggedComputed ? oldFlagged : evalFlagged(flaggedRemove, before1216);
                            old = new HashSet<int[]>(flaggedOld);
                        }
                        var flaggedInfos = new List<RemovedComponentInfo>();
                        foreach (int[] comp in flaggedRemove)
                            if (same || old.Contains(comp)) {
                                remove.Add(comp);
                                flaggedInfos.Add(invertedInfos[inverted.IndexOf(comp)]);
                            }
                        infos.AddRange(flaggedInfos);
                    }
                }
            }
            // (after the inverted residues: they are judged against the parts removed so far, as before #3609)
            add_enclosed_parts(remove, infos);
            // (the rule of KeepWhenEmptied also where only what lay inside of the removed parts was left)
            if (KeepWhenEmptied && remove.Count > 0) {
                int triangles = 0;
                foreach (int[] comp in remove)
                    triangles += comp.Length;
                if (triangles == Mesh.TriangleCount)
                    return keep_all(remove);
            }
            return remove_components(remove, infos);
        }

        // KeepWhenEmptied: all, every component of the mesh, would go; nothing goes, and each is counted as ScaleDisparity
        int keep_all(List<int[]> all)
        {
            // (the first guard is equivalent: a component kept in the loop for its volume has triangles that are not in all, so it never gets here)
            if (scaleDisparityLocated == false && all.Count > 0 && all[0].Length > 0) {
                AxisAlignedBox3d first = AxisAlignedBox3d.Empty;
                foreach (int t in all[0]) {
                    Index3i tv = Mesh.GetTriangle(t);
                    first.Contain(pos(tv.a)); first.Contain(pos(tv.b)); first.Contain(pos(tv.c));
                }
                scaleDisparityAt = first.Center;
                scaleDisparityLocated = true;
            }
            ScaleDisparity += all.Count;
            KeptWhenEmptied += all.Count;
            return 0;
        }

        // removes the components and lists them; the number of triangles removed
        int remove_components(List<int[]> remove, List<RemovedComponentInfo> infos)
        {
            int count = 0;
            for (int i = 0; i < remove.Count; ++i) {
                removedFrom.Add(componentOf[Mesh.GetTriangle(remove[i][0]).a]);
                foreach (int t in remove[i])
                    remove_triangle(t, true);
                count += remove[i].Length;
                RemovedComponents++;
                RemovedComponentInfos.Add(infos[i]);
                if (infos[i].Resolvable)
                    RemovedResolvable++;
            }
            if (count > 0) {
                RemovedTriangles += count;
                if (atPosition != null) {
                    atPosition.Clear();
                    foreach (int vid in Mesh.VertexIndices())
                        position_add(vid, Mesh.GetVertex(vid));
                }
                rebuild_tree();
            }
            return count;
        }

        // of the tiny inside-out candidates, those that are inside out in the mesh without the components of gone (in the
        // order of the candidates)
        List<int[]> flagged_inverted(List<int[]> candidates, List<int[]> gone)
        {
            var rest = new DMesh3(Mesh);
            foreach (int[] comp in gone)
                foreach (int t in comp)
                    rest.RemoveTriangle(t);
            var flagged = new bool[Mesh.MaxTriangleID];
            foreach (int[] fc in gs.MeshPostRepairCleanup.FindInvertedComponents(rest))
                foreach (int t in fc)
                    flagged[t] = true;
            var result = new List<int[]>();
            for (int i = 0; i < candidates.Count; ++i)
                if (flagged[candidates[i][0]])
                    result.Add(candidates[i]);
            return result;
        }

        /// <summary>
        /// an edited ZeroVolume component is listed with its values after the edits (zero), but what OnlyThinRemovedBlocks judges (#2642) is
        /// what was measured before them: area, volume and thickness of the component as it was, and MeasuredBefore true
        /// </summary>
        internal static void keep_measured_before(RemovedComponentInfo listed, RemovedComponentInfo before)
        {
            listed.MeasuredArea = before.Area; listed.MeasuredVolume = before.Volume; listed.MeasuredThickness = before.Thickness; listed.MeasuredBefore = true;
        }

        static RemovedComponentInfo removed_info(int triangles, double area, double volume, double largest, AxisAlignedBox3d bounds, RemovalReasons reason)
        {
            double thickness = area > 0 ? 2 * Math.Abs(volume) / area : 0;
            return new RemovedComponentInfo() { Triangles = triangles, Area = area, Volume = volume, Thickness = thickness, ThicknessUlps = thickness / ulp(largest), Bounds = bounds, Reason = reason,
                MeasuredArea = area, MeasuredVolume = volume, MeasuredThickness = thickness, MeasuredBefore = reason != RemovalReasons.NotMeasured };
        }

        // whether the edits changed the volume of the component by more than a factor 2, or its sign: exact, the volume sum of
        // the component now against the one measured before the edits (ExactPredicates.VolumeSumsDifferByMoreThan). A sum that
        // cannot be formed now (a coordinate not finite) counts as changed. The two sums are taken relative to different corners,
        // which does not matter: the component is closed, and DMesh3 keeps the triangles across every edge consistently
        // oriented, so the sum is the same for every reference point
        bool volume_changed(Before b, List<int> comp)
        {
            component_arrays(Mesh, comp, out double[] xyz, out int[] corners);
            if (ExactPredicates.TryVolumeSum6Exact(xyz, corners, out System.Numerics.BigInteger total, out int exponent) == false)
                return true;
            return ExactPredicates.VolumeSumsDifferByMoreThan(b.Total, b.Exponent, total, exponent, 1);
        }

        /// <summary>
        /// Whether a closed sheet has a numerically zero volume (#1067, #1191): its thickness 2 |V| / area is below the unit in the
        /// last place of its largest coordinate, decided exactly for the computed area. The rule is 2 |V| &lt; t with
        /// t = ulp(largest) * area, area the floating-point sum of the triangle areas (an exact area is a sum of square roots; the
        /// rule is defined with the computed one, so the same input gives the same answer, and the 2^k scales give it bit for bit),
        /// and |V| exact: 6 |V| = |S|, S the sum of the determinants relative to the first vertex of the component, exact
        /// (ExactPredicates.TryCompareAbsVolume6, whose filter is the proven bound of VolumeSign and which evaluates in integers
        /// where the filter cannot decide; |S| &lt; 3 t is compared exactly). The unproven floating-point margin
        /// (n + 16) u sum |pa-o||pb-o||pc-o| no longer decides a removal; it serves a keep shortcut only: a component whose
        /// computed volume exceeds the threshold by 8 times that margin is kept without the exact test (a speed measure for the
        /// many thick components; where it were wrong the sheet is kept, as before #1191). volume = the sum of the triple
        /// products (relative to a point of the component) over 6; tripleNorms = the sum of |pa-o| |pb-o| |pc-o| over the
        /// triangles. Not decided (a coordinate or t not finite, t zero or subnormal): false, the sheet stays. (The floor on t breaks the
        /// 2^k invariance only below t of 2^-1022, coordinates of about 1e-100 and smaller; such components are tiny and go as such.)
        /// </summary>
        internal static bool numerically_zero_volume(DMesh3 mesh, List<int> comp, double volume, double area, double largest, double tripleNorms, double ulps = 1)
        {
            // (ulps: a power of two, so ulps * ulp(largest) is exact; 1 for the rule of #1067, ResolutionUlps and ReportUlps for
            // those of #1216)
            return volume_below(mesh, comp, volume, tripleNorms, ulps * ulp(largest) * area);
        }

        /// <summary>
        /// whether a closed sheet is thinner than length: 2 |V| &lt; length * area, as numerically_zero_volume decides it (exact for the
        /// computed threshold; the 2^k scales give the same answer where length scales with them)
        /// </summary>
        internal static bool thinner_than(DMesh3 mesh, List<int> comp, double volume, double area, double tripleNorms, double length)
        {
            return volume_below(mesh, comp, volume, tripleNorms, length * area);
        }

        // 2 |V| < t, exactly for the given t (see numerically_zero_volume). The keep shortcut is a floating-point margin: the
        // computed volume is the sum of n terms a . (b x c) / 6 with a, b, c the corners minus a point of the component. To
        // first order in u = 2^-53: the three differences are off by u each (3 u |a||b||c|), the cross product by at most
        // 2 u (|b_i c_j| + |b_j c_i|) per component (below 4 u |b||c| in length), the dot product by 3 u |a||b x c|, the
        // division by u: below 11 u |a||b||c| / 6 per term; the sum of the n terms adds at most (n - 1) u times the sum of
        // their absolute values. Together below (n / 6 + 2) u sum |a||b||c| (the review of #1216 counted more coarsely:
        // (0.87 n + 8.7) u sum). The shortcut asks for 8 (n + 16) u sum, 9 times the coarser count or more. A first-order
        // count, not a formal proof; where it were wrong the answer is "not below": the sheet of #1067 stays, with
        // ResolutionUlps the component is judged by its defects and its volume, with the report thresholds a removal counts
        // as resolvable. All err to the side of keeping and of reporting
        static bool volume_below(DMesh3 mesh, List<int> comp, double volume, double tripleNorms, double t)
        {
            return volume_below(comp.Count, () => { component_arrays(mesh, comp, out double[] xyz, out int[] corners); return (xyz, corners); },
                volume, tripleNorms, t);
        }

        // volume_below for triangleCount triangles given as arrays (xyz: the positions, each once, in the order of their first corner;
        // corners: three indices into them per triangle, the first triangle's first corner the reference point), built only where the
        // floating-point filter does not decide
        static bool volume_below(int triangleCount, Func<(double[] xyz, int[] corners)> arrays, double volume, double tripleNorms, double t)
        {
            if (!(t >= ExactPredicates.MinNormal) || double.IsInfinity(t) || double.IsNaN(volume))
                return false;
            double margin = (triangleCount + 16) * 1.1102230246251565e-16 * tripleNorms;
            if (2 * (Math.Abs(volume) - 8 * margin) >= t)
                return false;
            var (xyz, corners) = arrays();
            return ExactPredicates.TryCompareAbsVolume6(xyz, corners, t, out int sign) && sign < 0;
        }

        /// <summary>
        /// numerically_zero_volume for a closed surface given as triangles over arrays (see volume_below): the same rule, the same sums
        /// (volume, area, largest, tripleNorms relative to the first corner of the first triangle), for a surface that is no component of a mesh
        /// (eg an open component of a mesh with its boundary loops capped, MeshRobustRepair.ProvenancePositions)
        /// </summary>
        internal static bool numerically_zero_volume(int triangleCount, Func<(double[] xyz, int[] corners)> arrays, double volume, double area,
            double largest, double tripleNorms, double ulps = 1)
        {
            return volume_below(triangleCount, arrays, volume, tripleNorms, ulps * ulp(largest) * area);
        }
    }
}
