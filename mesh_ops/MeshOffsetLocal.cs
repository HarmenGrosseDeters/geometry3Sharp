using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // (#2623) The rounds of RefineMissingSurface on the cells around the missing surface only. A vertex of the contour depends on the field in its cell and the cells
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
            public List<Vector3i> Cells;
            public Func<List<Vector3i>, DualContouring> Contour;
            public bool Reversed;            // DualContouring turned it over: a part of it is open, so its volume does not tell
        }

        // rings of cells around the refined ones: triangles with a corner within Replace come from the new contour, the others from the coarse one; those that differ have a
        // corner within one ring, or a few more where intersecting triangles were moved. The new contour is wrong at its rim, the cells of the rings up to Contoured + 1.
        // A covering triangle is at most a cell away from a patch centre: outside Covered it did not change
        const int LocalReplace = 3, LocalContoured = 6, LocalCovered = 6;
        internal bool LocalRefinement = true;      // (tests: false gives the contour of the whole grid)
        internal int LocalRounds { get; private set; }
        internal int LocalTriangles { get; private set; }      // (tests) of the last contour of a part

        // null: rejected, with the reason in RefineRejectReason, or without one not possible (the contour of the whole grid is used)
        DMesh3 refine_local(LocalBase b, Vector3d origin, double h, DMeshAABBTree3 tree, DMesh3 input, DMesh3 first, List<Vector3i> cells, List<Vector3i> fineCells, Func<Vector3i, double> fine,
            double d, double tol, int F, ref double dev, ref int unc, List<Vector3d> badCorners, out Func<Vector3d, bool> nearby)
        {
            nearby = null;
            if (!LocalRefinement || !b.CoarseFree || tol > h) return null;
            // the rings, as the distance of a cell from the region
            var ring = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            var front = new List<Vector3i>(cells);
            foreach (Vector3i c in cells) ring[pack(c.x, c.y, c.z)] = 0;
            for (int r = 1; r <= LocalContoured; ++r) {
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
                if (ring.Count > 20L * b.Cells.Count + 100000) return null;      // (far more than the surface has: no gain)
            }
            Func<Vector3d, int, bool> within = (v, r) => {
                Vector3i c = cell_at(v, origin, h);
                int at;
                return c.x >= 0 && c.y >= 0 && c.z >= 0 && ring.TryGetValue(pack(c.x, c.y, c.z), out at) && at <= r;
            };
            var part = new List<Vector3i>();
            foreach (Vector3i c in b.Cells) if (ring.ContainsKey(pack(c.x, c.y, c.z))) part.Add(c);
            if (part.Count > b.Cells.Count / 2) return null;      // (most of the surface: no gain)
            DualContouring dc = b.Contour(part);
            dc.ReverseResult = b.Reversed;
            dc.SearchWithinF = (c) => c.x >= 0 && c.y >= 0 && c.z >= 0 && ring.ContainsKey(pack(c.x, c.y, c.z));
            dc.SetRefinement(F, cells, fineCells, fine);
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
            foreach (int t in coarse.TriangleIndices()) {
                Index3i v = coarse.GetTriangle(t);
                if (dropped(v)) { for (int k = 0; k < 3; ++k) if (!drop[v[k]]) seam[coarse.GetVertex(v[k])] = v[k]; continue; }
                for (int k = 0; k < 3; ++k) if (map[v[k]] < 0) map[v[k]] = result.AppendVertex(coarse.GetVertex(v[k]));
                if (result.AppendTriangle(map[v.a], map[v.b], map[v.c]) < 0) return null;
            }
            // and those of the new one there
            var freshMap = new int[fresh.MaxVertexID];
            for (int v = 0; v < freshMap.Length; ++v) freshMap[v] = -1;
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
                        else id = result.AppendVertex(p);
                        freshMap[v[k]] = id;
                    }
                    at[k] = id;
                }
                if (result.AppendTriangle(at.a, at.b, at.c) < 0) return null;
            }
            collapse_flat(result, joinedFrom);
            string reject = refined_reject_reason(dc, first, result, false);
            if (reject == "degenerate triangle") RefineRejectReason = reject;      // (the contour of the whole grid has the same triangle)
            if (reject != "") return null;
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
            for (int t = joinedFrom; t < result.MaxTriangleID; ++t)
                if (result.IsTriangle(t)) added.AppendTriangle(added.AppendVertex(result.GetTriVertex(t, 0)), added.AppendVertex(result.GetTriVertex(t, 1)), added.AppendVertex(result.GetTriVertex(t, 2)));
            int uncAdded, uncKept = 0;
            var bad = new List<int>();
            dev = band_deviation(input, tree, added, d, tol, MaxBandSplitDepth, UseParallel, out uncAdded, bad, ExtraCertifyDepth, CancelF);
            add_corners(added, bad, badCorners);
            var kept = new DMesh3();
            foreach (int t in b.CoarseBad) {
                Index3i v = coarse.GetTriangle(t);
                if (!dropped(v)) kept.AppendTriangle(kept.AppendVertex(coarse.GetVertex(v.a)), kept.AppendVertex(coarse.GetVertex(v.b)), kept.AppendVertex(coarse.GetVertex(v.c)));
            }
            if (kept.TriangleCount > 0) {
                bad.Clear();
                dev = Math.Max(dev, band_deviation(input, tree, kept, d, tol, MaxBandSplitDepth, UseParallel, out uncKept, bad, ExtraCertifyDepth, CancelF));
                add_corners(kept, bad, badCorners);
            }
            var again = new HashSet<int>(b.CoarseBad);
            foreach (int t in coarse.TriangleIndices())
                if (!again.Contains(t) && !dropped(coarse.GetTriangle(t))) dev = Math.Max(dev, b.CoarseDev[t]);
            unc = uncAdded + uncKept;
            nearby = (y) => within(y, LocalCovered);
            ++LocalRounds;
            return result;
        }
    }
}
