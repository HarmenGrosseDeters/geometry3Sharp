using System;
using System.Collections.Generic;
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
            public bool Finest;              // the coarse contour is that of the finest round (refine_tips): only its small part is contoured, the whole is no way out
            public MissingRound Previous;    // the coarse contour is that of an earlier round at the same factor: only what the new cells change is contoured, with the finer cells of both
            public readonly List<Vector3i> Misfit = new List<Vector3i>();      // the cells where the part did not fit to that round
            public List<Vector3i> Cells;
            public bool OnlyPart;            // the grid has larger cells elsewhere (LargerCells): as for Finest there is no contour of the whole to fall back to
            public Func<List<Vector3i>, DualContouring> Contour;
        }

        // rings of cells around the refined ones: triangles with a corner within Replace come from the new contour, the others from the coarse one; those that differ have a
        // corner within one ring, or a few more where intersecting triangles were moved. The new contour is wrong at its rim, the cells of the rings up to Contoured + 1.
        const int LocalReplace = 3, LocalContoured = 6;
        // A patch reaches up to a cell h0 of the first grid (or 1.5 tol) from its centre, the triangle that covers it lies within tol of it, and one that was replaced within a cell
        // of the replaced rings: patches farther than that from the region (in cells) are covered as before
        internal static double covered_reach(double h, double h0, double tol) { return (Math.Max(h0, 1.5 * tol) + tol) / h + LocalReplace + 1; }
        internal bool LocalRefinement = true;      // (tests: false gives the contour of the whole grid)
        internal bool ReuseRounds = true;          // (tests: false contours a repeated round from the beginning)
        internal int LocalRounds { get; private set; }
        internal int LocalRejects; internal Action<DMesh3, DMesh3, DMesh3, Vector3d, double> SeamHook; internal int LooseJoins;
        // (probe #3201) the seam vertex within 1e-6 cells: the other grid computes some of them with other last digits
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
            if (found >= 0) ++LooseJoins;
            return found >= 0;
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
            nearby = null; LocalReject = "";
            if (!b.CoarseFree || (!b.Finest && (!LocalRefinement || tol > h))) return null;
            int covered = (int)Math.Ceiling(covered_reach(h, h, tol) - 1e-9);      // (6 at the default tolerance)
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
                int all = fineCells.Count;
                allCells = allCells.FindAll(c => contoured(c));
                fineCells = fineCells.FindAll(c => contoured(new Vector3i(c.x / F, c.y / F, c.z / F)));
                if (fineCells.Count > all * 3L / 4) return null;      // (most of them: no gain)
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
            var result = new DMesh3();
            var map = new int[coarse.MaxVertexID];
            for (int v = 0; v < map.Length; ++v) map[v] = -1;
            var seam = new Dictionary<Vector3d, int>();
            var stayed = new List<int>();      // (the triangle of the coarse contour for each kept one, whose ID is its place here)
            foreach (int t in coarse.TriangleIndices()) {
                Index3i v = coarse.GetTriangle(t);
                if (dropped(v)) { for (int k = 0; k < 3; ++k) if (!drop[v[k]]) seam[coarse.GetVertex(v[k])] = v[k]; continue; }
                for (int k = 0; k < 3; ++k) if (map[v[k]] < 0) map[v[k]] = result.AppendVertex(coarse.GetVertex(v[k]));
                if (result.AppendTriangle(map[v.a], map[v.b], map[v.c]) < 0) return null;
                stayed.Add(t);
            }
            // and those of the new one there
            var freshMap = new int[fresh.MaxVertexID];
            for (int v = 0; v < freshMap.Length; ++v) freshMap[v] = -1;
            Dictionary<Vector3i, List<int>> seamNear = null;
            if (FirstMeshF != null || largerPath) {
                seamNear = new Dictionary<Vector3i, List<int>>();
                foreach (var kv in seam) {
                    Vector3i c = cell_at(kv.Key, origin, h);
                    List<int> l;
                    if (!seamNear.TryGetValue(c, out l)) seamNear[c] = l = new List<int>();
                    l.Add(kv.Value);
                }
            }
            var use = new List<Index3i>();
            foreach (Index3i v in fresh.Triangles())
                if (within(fresh.GetVertex(v.a), LocalReplace) || within(fresh.GetVertex(v.b), LocalReplace) || within(fresh.GetVertex(v.c), LocalReplace)) use.Add(v);
            int joinedFrom = result.MaxTriangleID;
            foreach (Index3i v in use) {
                var at = new Index3i();
                for (int k = 0; k < 3; ++k) {
                    int id = freshMap[v[k]];
                    if (id < 0) {
                        Vector3d p = fresh.GetVertex(v[k]);
                        int o;
                        if (seam.TryGetValue(p, out o) && map[o] >= 0) id = map[o];
                        else if (seamNear != null && near_seam(seamNear, coarse, p, origin, h, out o) && map[o] >= 0) id = map[o];
                        else id = result.AppendVertex(p);
                        freshMap[v[k]] = id;
                    }
                    at[k] = id;
                }
                if (result.AppendTriangle(at.a, at.b, at.c) < 0) return null;
            }
            if (!asWhole) collapse_flat(result, joinedFrom);      // (never the kept triangles: their deviation is not measured again)
            string reject = refined_reject_reason(dc, first, result, false);
            if (reject == "degenerate triangle") RefineRejectReason = reject;      // (the contour of the whole grid has the same triangle)
            if (reject != "") {
                LocalReject = reject; ++LocalRejects;
                if (SeamHook != null) SeamHook(result, coarse, fresh, origin, h);
                // (a quad at the seam is split along its other diagonal where triangles were moved apart: the cells there for a second try)
                if (b.Previous != null)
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

            // the band: the kept triangles are those certified before, except the ones that were not
            var added = new DMesh3();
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
            var kept = new DMesh3();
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
            // (which patches to cover again. At the tips the reach is mostly that of a first cell, 8 cells here, so it is counted in cells of the first grid, and one more)
            if (b.Finest) {
                var firsts = new HashSet<long>(EdgeKeyComparer.Instance);
                foreach (Vector3i c in cells) firsts.Add(pack(c.x / FinestRound, c.y / FinestRound, c.z / FinestRound));
                int reach = 1 + (int)Math.Ceiling(covered_reach(h, h * FinestRound, tol) / FinestRound - 1e-9);
                var around = new HashSet<long>(EdgeKeyComparer.Instance);
                foreach (Vector3i c in cells)
                    if (firsts.Remove(pack(c.x / FinestRound, c.y / FinestRound, c.z / FinestRound)))
                        for (int i = -reach; i <= reach; ++i) for (int j = -reach; j <= reach; ++j) for (int l = -reach; l <= reach; ++l) {
                            var o = new Vector3i(c.x / FinestRound + i, c.y / FinestRound + j, c.z / FinestRound + l);
                            if (o.x >= 0 && o.y >= 0 && o.z >= 0) around.Add(pack(o.x, o.y, o.z));
                        }
                nearby = (y) => { Vector3i c = cell_at(y, origin, h * FinestRound); return c.x >= 0 && c.y >= 0 && c.z >= 0 && around.Contains(pack(c.x, c.y, c.z)); };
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
