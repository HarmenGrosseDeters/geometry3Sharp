// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace g3
{

    /// <summary>
    /// Delete triangles inside on/near-surface trimming curve, and then adapt the new
    /// boundary loop to conform to the loop.
    /// 
    /// [DANGER] To use this class, we require a spatial data structure we can project onto. 
    /// Currently we assume that this is a DMesh3AABBTree *because* if you don't provide a
    /// seed triangle, we use FindNearestTriangle() to find this index on the input mesh.
    /// So, it must be a tree for the exact same mesh (!). 
    /// However we then delete a bunch of triangles and use this spatial DS only for reprojection.
    /// Possibly these should be two separate things? Or force caller to provide seed triangle
    /// for trim loop, instead of solving this problem for them?
    /// (But basically there is no way around having a full mesh copy...)
    /// 
    /// The mesh can have several parts and open borders: parts that the curve does not touch, and borders away from the
    /// curve, are kept. Trim() returns false if the cut would run into an open border.
    /// 
    /// The curve should be at least about twice as wide as the triangles around it are long. The triangles it crosses are
    /// removed and the border left by them is pulled onto the curve: for a smaller curve, triangles there can fold over.
    /// Refine the mesh there first, or insert the curve as edges (MeshInsertProjectedPolygon).
    /// 
    /// TODO:
    /// - output boundary EdgeLoop that has been aligned w/ trim curve
    /// </summary>
    public class MeshTrimLoop
	{
		public DMesh3 Mesh;
        public DMeshAABBTree3 Spatial;
        public DCurve3 TrimLine;

        public int RemeshBorderRings = 2;
        public double SmoothingAlpha = 1.0;     // valid range is [0,1]; the border is moved onto the curve for any value
        public double TargetEdgeLength = 0;     // if 0, will use average border edge length
        public int RemeshRounds = 20;

        int seed_tri = -1;
        Vector3d? seed_pt = null;
        bool trimmed = false;

        /// <summary>
        /// Remove the region of mesh enclosed by the closed curve trimline. tSeedTID is a triangle inside that region
        /// (if the curve crosses it: a triangle whose centroid is inside).
        /// If provided, spatial must be built on a separate copy of the input mesh (it is used for reprojection).
        /// </summary>
        public MeshTrimLoop(DMesh3 mesh, DCurve3 trimline, int tSeedTID, DMeshAABBTree3 spatial = null)
		{
            if (spatial != null && spatial.Mesh == mesh)
                throw new ArgumentException("MeshTrimLoop: input spatial DS must have its own copy of mesh");
			Mesh = mesh;
            TrimLine = new DCurve3(trimline);
            if (spatial != null) {
                Spatial = spatial;
            }
            seed_tri = tSeedTID;
		}

        /// <summary>
        /// Remove the region of mesh enclosed by the closed curve trimline. vSeedPt is a point on the mesh inside that region.
        /// If provided, spatial must be built on a separate copy of the input mesh (it is used for reprojection).
        /// </summary>
        public MeshTrimLoop(DMesh3 mesh, DCurve3 trimline, Vector3d vSeedPt, DMeshAABBTree3 spatial = null)
        {
            if (spatial != null && spatial.Mesh == mesh)
                throw new ArgumentException("MeshTrimLoop: input spatial DS must have its own copy of mesh");
            Mesh = mesh;
            TrimLine = new DCurve3(trimline);
            if (spatial != null) {
                Spatial = spatial;
            }
            seed_pt = vSeedPt;
        }

        public virtual ValidationStatus Validate()
		{
			// [TODO]
			return ValidationStatus.Ok;
		}


        /// <summary>
        /// Remove the triangles enclosed by <see cref="TrimLine"/> and remesh the resulting boundary loop to conform to it.
        /// The cut is checked before <see cref="Mesh"/> is modified: if its border is not a single simple loop, or touches
        /// an open border of the mesh, the result is false and <see cref="Mesh"/> is unchanged; the same holds
        /// for a seed exactly on the curve. An open curve is closed from its last point to the first. The enclosed region is
        /// gone after a successful call, so a further call on the same object returns false.
        /// </summary>
		public virtual bool Trim()
		{
            if (trimmed || TrimLine.VertexCount == 0)
                return false;

            DCurve3 curve = TrimLine;
            if (curve.Closed == false)
                curve = new DCurve3(TrimLine) { Closed = true };

            if ( Spatial == null ) {
                Spatial = new DMeshAABBTree3(new DMesh3(Mesh, false, MeshComponents.None));
                Spatial.Build();
            }

            int seed = seed_pt.HasValue ? Spatial.FindNearestTriangle(seed_pt.Value) : seed_tri;
            MeshFacesFromLoop loop = new MeshFacesFromLoop(Mesh, curve, Spatial, seed, seed_pt);
            if (loop.SeedHasSide == false)
                return false;

            MeshFaceSelection selection = loop.ToSelection();
            selection.LocalOptimize(true, true);

            int[] loopVerts;
            int[] loopEdges;
            if (extend_to_single_trim_loop(selection, out loopVerts, out loopEdges) == false)
                return false;

            MeshEditor editor = new MeshEditor(Mesh);
            editor.RemoveTriangles(selection, true);
            trimmed = true;

            MeshFaceSelection borderTris = new MeshFaceSelection(Mesh);
            borderTris.SelectVertexOneRings(loopVerts);
            borderTris.ExpandToOneRingNeighbours(RemeshBorderRings);

            double target_len = TargetEdgeLength;
            if (target_len <= 0) {
                double mine, maxe, avge;
                MeshQueries.EdgeLengthStatsFromEdges(Mesh, loopEdges, out mine, out maxe, out avge);
                target_len = avge;
            }

            // Sharp edges keep their place. Where that folds triangles or leaves some without area (on a rough surface, whose
            // bumps count as sharp edges, or where the curve runs close beside an edge), the border is remeshed without it.
            int[] region = borderTris.ToArray();
            RegionRemesher remesh = remesh_border(region, loopVerts, curve, target_len, true, out bool holdsEdges);
            if (holdsEdges) {
                (int flat, int bad) = count_bad_triangles(remesh.Region.SubMesh);
                if (bad > 0) {
                    RegionRemesher free = remesh_border(region, loopVerts, curve, target_len, false, out _);
                    (int freeFlat, int freeBad) = count_bad_triangles(free.Region.SubMesh);
                    if (freeFlat < flat || (freeFlat == flat && freeBad < bad))
                        remesh = free;
                }
            }

            remesh.BackPropropagate();

            // [TODO] output loop somehow...use MeshConstraints.FindConstrainedEdgesBySetID(3)...

            return true;

        } // Trim()

        // Remesh these triangles, in a copy, so that the loop comes to lie on the curve. holdsEdges: some sharp edges, apart
        // from the borders of the copy, were held in place
        RegionRemesher remesh_border(int[] region, int[] loopVerts, DCurve3 curve, double target_len, bool keepSharpEdges, out bool holdsEdges)
        {
            RegionRemesher remesh = new RegionRemesher(Mesh, region) { MinTriangleQuality = 0 };
            loopVerts = (int[])loopVerts.Clone();
            remesh.Region.MapVerticesToSubmesh(loopVerts);

            MeshProjectionTarget meshTarget = new MeshProjectionTarget(Spatial.Mesh, Spatial);
            remesh.SetProjectionTarget(meshTarget);
            remesh.SetTargetEdgeLength(target_len);
            // The smoothing pass is also what moves the border onto the curve, and the remesher skips it at 0: a weight that
            // moves the other vertices by less than their rounding error stands for 0.
            remesh.SmoothSpeedT = (SmoothingAlpha == 0) ? 1e-20 : SmoothingAlpha;

            DCurveProjectionTarget curveTarget = new DCurveProjectionTarget(curve);
            SequentialProjectionTarget multiTarget = new SequentialProjectionTarget(curveTarget, meshTarget);

            // The edges to the rest of the mesh and open borders keep their place too. Only the new border moves (constrained
            // last: it overrides the others).
            if (keepSharpEdges)
                MeshConstraintUtil.PreserveBoundaryAndFeatures(remesh);
            else
                remesh.SetExternalConstraints(new MeshConstraints());
            holdsEdges = remesh.Region.SubMesh.EdgeIndices().Any(eid => remesh.Constraints.HasEdgeConstraint(eid) && !remesh.Region.SubMesh.IsBoundaryEdge(eid));
            MeshConstraintUtil.FixSubmeshBoundaryEdges(remesh.Constraints, remesh.Region);
            foreach (int eid in remesh.Region.BaseBoundaryE) {
                Index2i ev = remesh.Region.MapVerticesToSubmesh(Mesh.GetEdgeV(eid));
                MeshConstraintUtil.FixEdges(remesh.Constraints, remesh.Region.SubMesh, new[] { remesh.Region.SubMesh.FindEdge(ev.a, ev.b) });
            }

            int set_id = 3;
            MeshConstraintUtil.ConstrainVtxLoopTo(remesh, loopVerts, multiTarget, set_id);

            for (int i = 0; i < RemeshRounds; ++i) {
                remesh.BasicRemeshPass();
            }
            return remesh;
        }

        // flat: the triangles without area up to rounding; bad: these, the thin ones, and those that are turned against the
        // input surface
        (int flat, int bad) count_bad_triangles(DMesh3 mesh)
        {
            int flat = 0, bad = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = a, c = a;
                mesh.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d normal = (b - a).Cross(c - a);
                double quality = 2 * Math.Sqrt(3) * normal.Length / (a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a));   // 1: equilateral
                if (!(quality > 0.05) || normal.Dot(surface_normal((a + b + c) / 3)) < 0)
                    ++bad;
                if (!(quality > 1e-6))
                    ++flat;
            }
            return (flat, bad);
        }

        // of the triangles around the one nearest to p: one alone can be the steep side of a bump
        Vector3d surface_normal(Vector3d p)
        {
            Index3i t = Spatial.Mesh.GetTriangle(Spatial.FindNearestTriangle(p));
            return MeshNormals.QuickCompute(Spatial.Mesh, t.a) + MeshNormals.QuickCompute(Spatial.Mesh, t.b) + MeshNormals.QuickCompute(Spatial.Mesh, t.c);
        }

        /// <summary>
        /// Extend the selection (the triangles to remove) until the rest of the mesh borders on it in one simple loop: islands
        /// that the cut leaves in the part it cuts, and the triangles around a vertex that it would leave as a bowtie, are
        /// added. Returns false if that does not give one loop, or if the loop touches an open border of the mesh.
        /// loopVerts / loopEdges run along the loop, in the direction of the triangles that are kept. Mesh is only read.
        /// </summary>
        internal bool extend_to_single_trim_loop(MeshFaceSelection selection, out int[] loopVerts, out int[] loopEdges)
        {
            loopVerts = null;
            loopEdges = null;

            bool[] selected = new bool[Mesh.MaxTriangleID];
            foreach (int tid in selection)
                selected[tid] = true;

            bool extended;
            do {
                List<int> keptAtCut = find_kept_triangles_at_cut(selection, selected);
                extended = add_islands(selection, selected, keptAtCut);
                if (extended == false && add_bowties(selection, selected, keptAtCut, out extended) == false)
                    return false;
            } while (extended);

            return find_single_loop(selection, selected, out loopVerts, out loopEdges);
        }

        // the triangles that are kept and share an edge with a selected one, in increasing order
        List<int> find_kept_triangles_at_cut(MeshFaceSelection selection, bool[] selected)
        {
            HashSet<int> kept = new HashSet<int>();
            foreach (int tid in selection) {
                Index3i nbrs = Mesh.GetTriNeighbourTris(tid);
                for (int j = 0; j < 3; ++j) {
                    if (nbrs[j] != DMesh3.InvalidID && selected[nbrs[j]] == false)
                        kept.Add(nbrs[j]);
                }
            }
            List<int> result = new List<int>(kept);
            result.Sort();
            return result;
        }

        // Of the pieces that the cut leaves (connected along edges), keep the one with the most triangles. Parts of the mesh
        // without a cut are none of them.
        bool add_islands(MeshFaceSelection selection, bool[] selected, List<int> keptAtCut)
        {
            bool[] visited = new bool[Mesh.MaxTriangleID];
            List<List<int>> pieces = new List<List<int>>();
            int largest = -1;
            foreach (int start in keptAtCut) {
                if (visited[start])
                    continue;
                List<int> piece = new List<int>() { start };
                visited[start] = true;
                for (int i = 0; i < piece.Count; ++i) {
                    Index3i nbrs = Mesh.GetTriNeighbourTris(piece[i]);
                    for (int j = 0; j < 3; ++j) {
                        int nbr = nbrs[j];
                        if (nbr == DMesh3.InvalidID || visited[nbr] || selected[nbr])
                            continue;
                        visited[nbr] = true;
                        piece.Add(nbr);
                    }
                }
                if (largest == -1 || piece.Count > pieces[largest].Count)
                    largest = pieces.Count;
                pieces.Add(piece);
            }
            for (int i = 0; i < pieces.Count; ++i) {
                if (i != largest)
                    select(selection, selected, pieces[i]);
            }
            return pieces.Count > 1;
        }

        // Around a vertex of the cut, the kept triangles must form one fan, whose two outer edges are edges of the cut. If
        // they form several, all are added to the selection. False if an outer edge is an open border of the mesh.
        bool add_bowties(MeshFaceSelection selection, bool[] selected, List<int> keptAtCut, out bool extended)
        {
            extended = false;
            HashSet<int> done = new HashSet<int>();
            List<int> bowties = new List<int>();
            foreach (int tid in keptAtCut) {
                Index3i te = Mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = Mesh.GetEdgeT(te[j]);
                    int other = (et.a == tid) ? et.b : et.a;
                    if (other == DMesh3.InvalidID || selected[other] == false)
                        continue;
                    Index2i ev = Mesh.GetEdgeV(te[j]);
                    for (int k = 0; k < 2; ++k) {
                        if (done.Add(ev[k]) == false)
                            continue;
                        int outer = 0;
                        foreach (int eid in Mesh.VtxEdgesItr(ev[k])) {
                            Index2i t = Mesh.GetEdgeT(eid);
                            bool keptA = selected[t.a] == false;
                            if (t.b == DMesh3.InvalidID) {
                                if (keptA)
                                    return false;
                            } else if (keptA != (selected[t.b] == false)) {
                                outer++;
                            }
                        }
                        if (outer != 2)
                            bowties.Add(ev[k]);
                    }
                }
            }
            foreach (int vid in bowties)
                select(selection, selected, Mesh.VtxTrianglesItr(vid));
            extended = bowties.Count > 0;
            return true;
        }

        static void select(MeshFaceSelection selection, bool[] selected, IEnumerable<int> triangles)
        {
            foreach (int tid in triangles) {
                if (selected[tid])
                    continue;
                selected[tid] = true;
                selection.Select(tid);
            }
        }

        // the edges between selected and kept triangles as one loop, starting at the edge with the smallest id
        bool find_single_loop(MeshFaceSelection selection, bool[] selected, out int[] loopVerts, out int[] loopEdges)
        {
            loopVerts = null;
            loopEdges = null;

            Dictionary<int, int> nextV = new Dictionary<int, int>();
            Dictionary<int, int> nextE = new Dictionary<int, int>();
            int minFrontierEid = int.MaxValue;
            int startV = DMesh3.InvalidID;
            int frontierEdges = 0;

            foreach (int tid in selection) {
                Index3i te = Mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    int eid = te[j];
                    Index2i et = Mesh.GetEdgeT(eid);
                    int other = (et.a == tid) ? et.b : et.a;
                    if (other == DMesh3.InvalidID || selected[other])
                        continue;

                    Index2i ev = Mesh.GetEdgeV(eid);
                    Index3i ot = Mesh.GetTriangle(other);
                    int va, vb;
                    if ((ot.a == ev.a && ot.b == ev.b) || (ot.b == ev.a && ot.c == ev.b) || (ot.c == ev.a && ot.a == ev.b)) {
                        va = ev.a; vb = ev.b;
                    } else {
                        va = ev.b; vb = ev.a;
                    }

                    nextV[va] = vb;
                    nextE[va] = eid;
                    frontierEdges++;
                    if (eid < minFrontierEid) {
                        minFrontierEid = eid;
                        startV = va;
                    }
                }
            }

            if (frontierEdges < 3)
                return false;

            // Walking nextV from startV reaches startV at steps == frontierEdges iff all frontierEdges
            // form one simple cycle with distinct vertices (so no key was overwritten and outDeg == inDeg == 1).
            int[] verts = new int[frontierEdges];
            int[] edges = new int[frontierEdges];
            int cur = startV;
            int steps = 0;
            do {
                if (!nextV.TryGetValue(cur, out int nxt))
                    return false;
                verts[steps] = cur;
                edges[steps] = nextE[cur];
                cur = nxt;
                steps++;
            } while (cur != startV && steps < frontierEdges);
            if (cur != startV || steps != frontierEdges)
                return false;

            loopVerts = verts;
            loopEdges = edges;
            return true;
        }
	}
}
