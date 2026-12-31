using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    // (#2623, #3147) The rounds of RefineMissingSurface on the cells around the missing surface only, and those of RefineUncertified on the cells around the uncertified triangles. A vertex of the contour depends on the field in its cell and the cells
    // next to it, so away from the refined cells the contour with them is the one without (except where intersecting triangles were moved apart): only a neighbourhood is contoured again and joined to the rest,
    // and only its triangles are certified and its part of the offset surface is covered again.
    public partial class MeshOffset
    {
        // the contour without refined cells: the rest is taken from it in every round (the region of a round holds those before)
        sealed class LocalBase
        {
            public DMesh3 Coarse;
            public List<int> CoarseBad;      // its uncertified triangles
            public double[] CoarseDev;       // the deviation of each of its triangles
            public bool CoarseFree;
            public bool Finest;              // the coarse contour is that of an earlier round with finer cells: only its small part is contoured, the whole is no way out
            public int Per = FinestRound;    // (Finest) its cells to one of the first grid along each axis
            public bool Steps;               // (Finest) from a step of repair_graded: cells without surface replace nothing
            public MissingRound Previous;    // the coarse contour is that of an earlier round at the same factor: only what the new cells change is contoured, with the finer cells of both
            public readonly List<Vector3i> Misfit = new List<Vector3i>();      // the cells where the part did not fit to that round
            public List<Vector3i> Cells;
            public bool OnlyPart;            // the grid has larger cells elsewhere (LargerCells): as for Finest there is no contour of the whole to fall back to
            public Func<List<Vector3i>, DualContouring> Contour;
            // LargerCells: false: the cells around the given ones can't be made small. changed: some were, and the contour here is a new one
            public delegate bool SmallAround(List<Vector3i> cells, out bool changed);
            public SmallAround MakeSmall;
            // LargerCells: what became small is not checked yet, by the check of the places in Owed (of a mesh, but for those that the second argument says are done): the next round that is kept does it
            public Func<DMesh3, Func<Vector3d, bool>, Cover> Owed;
            public bool Unchecked, SinceResult;      // (SinceResult: cells became small after the result that the repair started from)
        }

        // rings of cells around the refined ones: triangles with a corner within Replace come from the new contour, the others from the coarse one; those that differ have a
        // corner within one ring, or a few more where intersecting triangles were moved. The new contour is wrong at its rim, the cells of the rings up to Contoured + 1.
        internal const int LocalReplace = 3, LocalContoured = 6;
        // A patch reaches up to a cell h0 of the first grid (or 1.5 tol) from its centre, the triangle that covers it lies within tol of it, and one that was replaced within a cell
        // of the replaced rings: patches farther than that from the region (in cells) are covered as before
        internal static double covered_reach(double h, double h0, double tol) { return (Math.Max(h0, 1.5 * tol) + tol) / h + LocalReplace + 1; }
        internal bool LocalRefinement = true;      // (tests: false gives the contour of the whole grid)
        internal bool ReuseRounds = true;          // (tests: false contours a repeated round from the beginning)
        internal int LocalRounds { get; private set; }
        // the seam vertex within 1e-6 cells: the other grid computes some of them with other last digits
        bool near_seam(Dictionary<Vector3i, List<int>> seam, DMesh3 coarse, Vector3d p, Vector3d origin, double h, out int found)
        {
            found = -1;
            double best = 1e-6 * h;
            Vector3i c = cell_at(p, origin, h);
            for (int q = 0; q < 27; ++q) {
                List<int> l;
                if (!seam.TryGetValue(new Vector3i(c.x - 1 + q % 3, c.y - 1 + (q / 3) % 3, c.z - 1 + q / 9), out l)) continue;
                foreach (int v in l) { double e = coarse.GetVertex(v).Distance(p); if (e < best) { best = e; found = v; } }
            }
            return found >= 0;
        }
        // the triangle that runs along its edge from a to b (-1: none)
        static int along(DMesh3 mesh, int a, int b)
        {
            int e = mesh.FindEdge(a, b);
            if (e == DMesh3.InvalidID) return -1;
            Index2i t = mesh.GetEdgeT(e);
            for (int k = 0; k < 2; ++k) {
                if (t[k] == DMesh3.InvalidID) continue;
                Index3i v = mesh.GetTriangle(t[k]);
                if ((v.a == a && v.b == b) || (v.b == a && v.c == b) || (v.c == a && v.a == b)) return t[k];
            }
            return -1;
        }

        internal int SeamMatched { get; private set; }      // (tests) triangles beyond the replaced rings that were taken from the new contour, or left out of the old one
        // (LargerCells) The old contour and the new one come from two methods, and where triangles were moved apart they split some quads along different diagonals. So the border between them follows the
        // edges that both have: a triangle of the new one is added across an edge that the old one does not have, and one of the old is left out where the new one does not have its edge. Both only grow,
        // so this ends. false: it would go farther than the new contour is right (misfit: the cells there). twin: the vertex of the old contour at the place of each new one, or -1
        internal bool match_seam(DMesh3 coarse, DMesh3 fresh, bool[] drop, Func<Vector3d, int, bool> within, Vector3d origin, double h, List<Vector3i> misfit, out int[] twin, out bool[] keep, out bool[] take)
        {
            const int Right = LocalContoured - 1;
            var near = new Dictionary<Vector3i, List<int>>();
            foreach (int v in coarse.VertexIndices()) {
                Vector3d p = coarse.GetVertex(v);
                if (!within(p, LocalContoured)) continue;
                Vector3i c = cell_at(p, origin, h);
                List<int> l;
                if (!near.TryGetValue(c, out l)) near[c] = l = new List<int>();
                l.Add(v);
            }
            twin = new int[fresh.MaxVertexID];
            var back = new Dictionary<int, int>();
            for (int v = 0; v < twin.Length; ++v) {
                twin[v] = -1;
                int o;
                if (fresh.IsVertex(v) && near_seam(near, coarse, fresh.GetVertex(v), origin, h, out o) && !back.ContainsKey(o)) { twin[v] = o; back[o] = v; }
            }
            keep = new bool[coarse.MaxTriangleID]; take = new bool[fresh.MaxTriangleID];
            var todo = new Queue<Index2i>();      // (0: of the old contour, 1: of the new one; its ID)
            foreach (int t in coarse.TriangleIndices()) {
                Index3i v = coarse.GetTriangle(t);
                keep[t] = !(drop[v.a] || drop[v.b] || drop[v.c]);
                if (!keep[t]) continue;
                Index3i nb = coarse.GetTriNeighbourTris(t);
                for (int k = 0; k < 3; ++k) {
                    Index3i o = nb[k] == DMesh3.InvalidID ? v : coarse.GetTriangle(nb[k]);
                    if (drop[o.a] || drop[o.b] || drop[o.c]) { todo.Enqueue(new Index2i(0, t)); break; }
                }
            }
            foreach (int t in fresh.TriangleIndices()) {
                Index3i v = fresh.GetTriangle(t);
                take[t] = within(fresh.GetVertex(v.a), LocalReplace) || within(fresh.GetVertex(v.b), LocalReplace) || within(fresh.GetVertex(v.c), LocalReplace);
                if (take[t]) todo.Enqueue(new Index2i(1, t));
            }
            while (todo.Count > 0) {
                Index2i at = todo.Dequeue();
                bool old = at.a == 0;
                if (!(old ? keep : take)[at.b]) continue;
                Index3i v = (old ? coarse : fresh).GetTriangle(at.b);
                for (int k = 0; k < 3; ++k) {
                    int a = v[k], b = v[(k + 1) % 3], a2, b2, add = -1, leave = -1;
                    if (old) {
                        int next = along(coarse, b, a);
                        if (next >= 0 && keep[next]) continue;
                        if (back.TryGetValue(a, out a2) && back.TryGetValue(b, out b2)) add = along(fresh, b2, a2);
                        if (add < 0) leave = at.b;
                    } else {
                        a2 = twin[a]; b2 = twin[b];
                        int same = a2 < 0 || b2 < 0 ? -1 : along(coarse, a2, b2), next = a2 < 0 || b2 < 0 ? -1 : along(coarse, b2, a2);
                        if (same >= 0 && keep[same]) leave = same;      // (the same place twice)
                        if (next >= 0 && keep[next]) {
                            int other = along(fresh, b, a);
                            if (other >= 0 && take[other]) leave = next;
                        } else {
                            add = along(fresh, b, a);
                            if (add < 0) return false;      // (the rim of the part)
                        }
                    }
                    if (add >= 0 && !take[add]) {
                        if (!seam_moves(fresh, add, Right, within, origin, h, misfit)) return false;
                        take[add] = true; todo.Enqueue(new Index2i(1, add));
                    }
                    if (leave >= 0 && keep[leave]) {
                        if (!seam_moves(coarse, leave, Right, within, origin, h, misfit)) return false;
                        keep[leave] = false;
                        Index3i nb = coarse.GetTriNeighbourTris(leave);
                        for (int q = 0; q < 3; ++q) if (nb[q] != DMesh3.InvalidID && keep[nb[q]]) todo.Enqueue(new Index2i(0, nb[q]));
                        if (leave == at.b && old) break;
                    }
                }
            }
            return true;
        }
        bool seam_moves(DMesh3 mesh, int t, int rings, Func<Vector3d, int, bool> within, Vector3d origin, double h, List<Vector3i> misfit)
        {
            Index3i v = mesh.GetTriangle(t);
            ++SeamMatched;
            if (within(mesh.GetVertex(v.a), rings) && within(mesh.GetVertex(v.b), rings) && within(mesh.GetVertex(v.c), rings)) return true;
            for (int k = 0; k < 3; ++k) misfit.Add(cell_at(mesh.GetVertex(v[k]), origin, h));
            return false;
        }

        // each of the two crosses nothing in itself, but near the seam they need not be the same
        internal static bool crosses_at_seam(DMesh3 result, Func<Vector3d, int, bool> within, double h)
        {
            var zone = new DMesh3(MeshComponents.None);
            var ids = new Dictionary<int, int>();
            foreach (int t in result.TriangleIndices()) {
                Index3i v = result.GetTriangle(t);
                Vector3d a = result.GetVertex(v.a), b = result.GetVertex(v.b), c = result.GetVertex(v.c);
                bool reaches = within(a, LocalContoured) || within(b, LocalContoured) || within(c, LocalContoured);
                if (!reaches) {      // (a triangle of larger cells: with no corner there)
                    AxisAlignedBox3d box = result.GetTriBounds(t);
                    if (box.MaxDim <= h) continue;
                    int nx = (int)Math.Ceiling(box.Width / h), ny = (int)Math.Ceiling(box.Height / h), nz = (int)Math.Ceiling(box.Depth / h);
                    for (int l = 0; l <= nz && !reaches; ++l) for (int j = 0; j <= ny && !reaches; ++j) for (int i = 0; i <= nx && !reaches; ++i)
                        reaches = within(new Vector3d(Math.Min(box.Max.x, box.Min.x + i * h), Math.Min(box.Max.y, box.Min.y + j * h), Math.Min(box.Max.z, box.Min.z + l * h)), LocalContoured);
                    if (!reaches) continue;
                } else if (within(a, LocalReplace - 2) && within(b, LocalReplace - 2) && within(c, LocalReplace - 2)) continue;      // (well inside the new contour)
                var n = new Index3i();
                for (int k = 0; k < 3; ++k) {
                    int id;
                    if (!ids.TryGetValue(v[k], out id)) ids[v[k]] = id = zone.AppendVertex(result.GetVertex(v[k]));
                    n[k] = id;
                }
                zone.AppendTriangle(n);
            }
            return MeshRepairMetrics.HasSelfIntersections(zone);
        }
        internal int ReusedRounds { get; private set; }        // of these, the ones that started from the round before
        internal int LocalTriangles { get; private set; }      // (tests) of the last contour of a part

        // cells: the refined cells that b does not have yet, allCells: all of them, fineCells: those of allCells
        // asWhole: the triangles and the band are those of the contour of the whole grid (else triangles that are nearly flat are collapsed, and the limits of band_deviation
        // count the triangles of the part)
        // null: rejected, with the reason in RefineRejectReason, or without one not possible (the contour of the whole grid is used)
        DMesh3 refine_local(LocalBase b, Vector3d origin, double h, DMeshAABBTree3 tree, DMesh3 input, DMesh3 first, List<Vector3i> cells, List<Vector3i> allCells, List<Vector3i> fineCells, Func<Vector3i, double> fine,
            double d, double tol, int F, ref double dev, ref int unc, List<Vector3d> badCorners, out Func<Vector3d, bool> nearby, MissingRound round, bool asWhole = false)
        {
            nearby = null;
            if (!b.CoarseFree || (!b.Finest && (!LocalRefinement || tol > h))) return null;
            int covered = (int)Math.Ceiling(covered_reach(h, h, tol) - 1e-9) + (largerPath ? LocalContoured - 1 - LocalReplace : 0);      // (6 at the default tolerance; match_seam replaces up to two rings more)
            // the rings, as the distance of a cell from the region
            var ring = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var front = new List<Vector3i>(cells);
            foreach (Vector3i c in cells) ring[pack(c.x, c.y, c.z)] = 0;
            for (int r = 1; r <= (b.Finest ? LocalContoured : Math.Max(LocalContoured, covered)); ++r) {
                var next = new List<Vector3i>();
                foreach (Vector3i c in front)
                    for (int q = 0; q < 27; ++q) {
                        var o = new Vector3i(c.x - 1 + q % 3, c.y - 1 + (q / 3) % 3, c.z - 1 + q / 9);
                        if (o.x < 0 || o.y < 0 || o.z < 0) continue;
                        long k = pack(o.x, o.y, o.z);
                        if (ring.ContainsKey(k)) continue;
                        ring[k] = r; next.Add(o);
                    }
                front = next;
                if (b.Finest || b.OnlyPart) { if (ring.Count > MaxStoredNodes) { RefineRejectReason = "node limit"; return null; } }      // (there is no other way)
                else if (ring.Count > 20L * b.Cells.Count + 100000) return null;      // (far more than the surface has: no gain)
            }
            Func<Vector3d, int, bool> within = (v, r) => {
                Vector3i c = cell_at(v, origin, h);
                int at;
                return c.x >= 0 && c.y >= 0 && c.z >= 0 && ring.TryGetValue(pack(c.x, c.y, c.z), out at) && at <= r;
            };
            var part = new List<Vector3i>();
            Func<Vector3i, bool> contoured = (c) => { int at; return c.x >= 0 && c.y >= 0 && c.z >= 0 && ring.TryGetValue(pack(c.x, c.y, c.z), out at) && at <= LocalContoured; };
            foreach (Vector3i c in b.Cells) if (contoured(c)) part.Add(c);
            if (b.Previous != null) {     // (the finer cells of the round before that reach into the part)
                // (also where these are nearly all of them: the contour of the whole grid has them all too, and the rest of the grid, and its cells count towards the limit once more)
                allCells = allCells.FindAll(c => contoured(c));
                fineCells = fineCells.FindAll(c => contoured(new Vector3i(c.x / F, c.y / F, c.z / F)));
            } else if (!b.Finest && !b.OnlyPart && part.Count > b.Cells.Count / 2) return null;      // (most of the surface: no gain)
            DualContouring dc = b.Contour(part);
            dc.SearchWithinF = contoured;
            dc.SetRefinement(F, allCells, fineCells, fine);
            if (!dc.IndicesFit()) { RefineRejectReason = "node limit"; return null; }
            dc.Generate();
            if (CancelF() || dc.Mesh == null || dc.NonManifoldTriangles != 0 || !dc.SelfIntersectionFree) return null;
            DMesh3 fresh = dc.Mesh;
            LocalTriangles = fresh.TriangleCount;

            // the coarse contour without the triangles near the region
            DMesh3 coarse = b.Coarse;
            var drop = new bool[coarse.MaxVertexID];
            foreach (int v in coarse.VertexIndices()) drop[v] = within(coarse.GetVertex(v), LocalReplace);
            Func<Index3i, bool> dropped = (t) => drop[t.a] || drop[t.b] || drop[t.c];
            var result = DMesh3.WithoutNormals();
            int[] twin = null; bool[] keep = null, take = null;
            if (largerPath && !match_seam(coarse, fresh, drop, within, origin, h, b.Misfit, out twin, out keep, out take)) return null;
            var map = new int[coarse.MaxVertexID];
            for (int v = 0; v < map.Length; ++v) map[v] = -1;
            var seam = new Dictionary<Vector3d, int>();
            var stayed = new List<int>();      // (the triangle of the coarse contour for each kept one, whose ID is its place here)
            foreach (int t in coarse.TriangleIndices()) {
                Index3i v = coarse.GetTriangle(t);
                if (keep != null) { if (!keep[t]) continue; }
                else if (dropped(v)) { for (int k = 0; k < 3; ++k) if (!drop[v[k]]) seam[coarse.GetVertex(v[k])] = v[k]; continue; }
                for (int k = 0; k < 3; ++k) if (map[v[k]] < 0) map[v[k]] = result.AppendVertex(coarse.GetVertex(v[k]));
                if (result.AppendTriangle(map[v.a], map[v.b], map[v.c]) < 0) return null;
                stayed.Add(t);
            }
            // and those of the new one there
            var freshMap = new int[fresh.MaxVertexID];
            for (int v = 0; v < freshMap.Length; ++v) freshMap[v] = -1;
            var use = new List<Index3i>();
            if (take != null) { foreach (int t in fresh.TriangleIndices()) if (take[t]) use.Add(fresh.GetTriangle(t)); }
            else foreach (Index3i v in fresh.Triangles())
                if (within(fresh.GetVertex(v.a), LocalReplace) || within(fresh.GetVertex(v.b), LocalReplace) || within(fresh.GetVertex(v.c), LocalReplace)) use.Add(v);
            int joinedFrom = result.MaxTriangleID;
            foreach (Index3i v in use) {
                var at = new Index3i();
                for (int k = 0; k < 3; ++k) {
                    int id = freshMap[v[k]];
                    if (id < 0) {
                        Vector3d p = fresh.GetVertex(v[k]);
                        int o;
                        if (twin != null) id = twin[v[k]] >= 0 && map[twin[v[k]]] >= 0 ? map[twin[v[k]]] : result.AppendVertex(p);
                        else if (seam.TryGetValue(p, out o) && map[o] >= 0) id = map[o];
                        else id = result.AppendVertex(p);
                        freshMap[v[k]] = id;
                    }
                    at[k] = id;
                }
                if (result.AppendTriangle(at.a, at.b, at.c) < 0) {
                    if (b.OnlyPart) for (int k = 0; k < 3; ++k) b.Misfit.Add(cell_at(result.GetVertex(at[k]), origin, h));
                    return null;
                }
            }
            if (!asWhole) collapse_flat(result, joinedFrom);      // (never the kept triangles: their deviation is not measured again)
            string reject = refined_reject_reason(dc, first, result, false);
            if (reject == "degenerate triangle") RefineRejectReason = reject;      // (the contour of the whole grid has the same triangle)
            if (reject != "") {
                // (a quad at the seam is split along its other diagonal where triangles were moved apart: the cells there for a second try)
                if (b.Previous != null || b.OnlyPart)
                    foreach (int e in result.BoundaryEdgeIndices()) {
                        Index2i v = result.GetEdgeV(e);
                        b.Misfit.Add(cell_at(result.GetVertex(v.a), origin, h)); b.Misfit.Add(cell_at(result.GetVertex(v.b), origin, h));
                    }
                return null;
            }
            // (the mesh does not check it: along every edge the two triangles run in opposite directions)
            for (int t = joinedFrom; t < result.MaxTriangleID; ++t) {
                if (!result.IsTriangle(t)) continue;
                Index3i v = result.GetTriangle(t), nb = result.GetTriNeighbourTris(t);
                for (int k = 0; k < 3; ++k) {
                    Index3i o = result.GetTriangle(nb[k]);
                    int p = v[k], q = v[(k + 1) % 3];
                    if ((o.a == p && o.b == q) || (o.b == p && o.c == q) || (o.c == p && o.a == q)) return null;
                }
            }

            if (largerPath && crosses_at_seam(result, within, h)) return null;

            // the band: the kept triangles are those certified before, except the ones that were not
            var added = DMesh3.WithoutNormals();
            var addedAs = new List<int>();
            for (int t = joinedFrom; t < result.MaxTriangleID; ++t)
                if (result.IsTriangle(t)) {
                    added.AppendTriangle(added.AppendVertex(result.GetTriVertex(t, 0)), added.AppendVertex(result.GetTriVertex(t, 1)), added.AppendVertex(result.GetTriVertex(t, 2)));
                    addedAs.Add(t);
                }
            var again = new HashSet<int>(b.CoarseBad);
            if (asWhole)       // (all that can fail in one call: the limit of the tightening counts them together)
                for (int i = 0; i < stayed.Count; ++i)
                    if (again.Contains(stayed[i])) {
                        added.AppendTriangle(added.AppendVertex(result.GetTriVertex(i, 0)), added.AppendVertex(result.GetTriVertex(i, 1)), added.AppendVertex(result.GetTriVertex(i, 2)));
                        addedAs.Add(i);
                    }
            round.Bad = new List<int>();
            round.Dev = new double[result.MaxTriangleID];
            BandWork work = asWhole ? null : missingWork;      // (only the repair of missing surface has a limit)
            int uncAdded, uncKept = 0;
            var bad = new List<int>();
            var devs = new double[added.MaxTriangleID];
            dev = band_deviation(input, tree, added, d, tol, MaxBandSplitDepth, UseParallel, out uncAdded, bad, ExtraCertifyDepth, CancelF, devs,
                asWhole ? result.TriangleCount : 0, work);
            if (work != null && work.Over) { RefineRejectReason = "work limit"; return null; }
            add_corners(added, bad, badCorners);
            for (int i = 0; i < devs.Length; ++i) round.Dev[addedAs[i]] = devs[i];
            foreach (int t in bad) round.Bad.Add(addedAs[t]);
            var kept = DMesh3.WithoutNormals();
            var keptAs = new List<int>();
            for (int i = 0; i < stayed.Count; ++i) {
                if (!again.Contains(stayed[i])) { round.Dev[i] = b.CoarseDev[stayed[i]]; dev = Math.Max(dev, round.Dev[i]); continue; }
                if (asWhole) continue;
                kept.AppendTriangle(kept.AppendVertex(result.GetTriVertex(i, 0)), kept.AppendVertex(result.GetTriVertex(i, 1)), kept.AppendVertex(result.GetTriVertex(i, 2)));
                keptAs.Add(i);
            }
            if (kept.TriangleCount > 0) {
                bad.Clear();
                devs = new double[kept.MaxTriangleID];
                dev = Math.Max(dev, band_deviation(input, tree, kept, d, tol, MaxBandSplitDepth, UseParallel, out uncKept, bad, ExtraCertifyDepth, CancelF, devs, 0, work));
                if (work != null && work.Over) { RefineRejectReason = "work limit"; return null; }
                add_corners(kept, bad, badCorners);
                for (int i = 0; i < devs.Length; ++i) round.Dev[keptAs[i]] = devs[i];
                foreach (int t in bad) round.Bad.Add(keptAs[t]);
            }
            unc = uncAdded + uncKept;
            // (which patches to cover again: after a step also around its cells without surface, where points were missing. On finer cells the reach is mostly that of a first cell, so it is counted in cells of the first grid, and one more)
            if (b.Finest) {
                int per = b.Per;
                var firsts = new HashSet<long>(EdgeKeyComparer.Instance);
                foreach (Vector3i c in b.Steps ? round.Cells.Concat(cells) : cells) firsts.Add(pack(c.x / per, c.y / per, c.z / per));
                int reach = 1 + (int)Math.Ceiling(covered_reach(h, h * per, tol) / per - 1e-9);
                var around = new HashSet<long>(EdgeKeyComparer.Instance);
                foreach (Vector3i c in b.Steps ? round.Cells.Concat(cells) : cells)
                    if (firsts.Remove(pack(c.x / per, c.y / per, c.z / per)))
                        for (int i = -reach; i <= reach; ++i) for (int j = -reach; j <= reach; ++j) for (int l = -reach; l <= reach; ++l) {
                            var o = new Vector3i(c.x / per + i, c.y / per + j, c.z / per + l);
                            if (o.x >= 0 && o.y >= 0 && o.z >= 0) around.Add(pack(o.x, o.y, o.z));
                        }
                nearby = (y) => { Vector3i c = cell_at(y, origin, h * per); return c.x >= 0 && c.y >= 0 && c.z >= 0 && around.Contains(pack(c.x, c.y, c.z)); };
            } else if (b.Previous == null)
                nearby = (y) => within(y, covered);
            else if (b.Previous.Nearby != null) {
                Func<Vector3d, bool> before = b.Previous.Nearby;
                nearby = (y) => before(y) || within(y, covered);
            }
            ++LocalRounds;
            return result;
        }
    }
}
