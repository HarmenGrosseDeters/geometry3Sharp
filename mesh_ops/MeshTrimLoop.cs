// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;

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
    /// 
    /// TODO:
    /// - output boundary EdgeLoop that has been aligned w/ trim curve
    /// - handle cases where input mesh has open borders
    /// </summary>
    public class MeshTrimLoop
	{
		public DMesh3 Mesh;
        public DMeshAABBTree3 Spatial;
        public DCurve3 TrimLine;

        public int RemeshBorderRings = 2;
        public double SmoothingAlpha = 1.0;     // valid range is [0,1]
        public double TargetEdgeLength = 0;     // if 0, will use average border edge length
        public int RemeshRounds = 20;

        int seed_tri = -1;
        Vector3d seed_pt = Vector3d.MaxValue;

        /// <summary>
        /// Remove the region of mesh enclosed by the closed curve trimline. tSeedTID is a triangle inside that region.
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
        /// On closed, bowtie-free single-component meshes whose cut forms a single simple loop, a read-only pass verifies the
        /// cut and extracts the loop before modifying <see cref="Mesh"/> (no copy). On open or more complex inputs, the cut
        /// runs twice (first on a copy to confirm a single valid boundary loop, then on <see cref="Mesh"/>) so failed calls
        /// leave <see cref="Mesh"/> unchanged.
        /// </summary>
		public virtual bool Trim()
		{
            if ( Spatial == null ) {
                Spatial = new DMeshAABBTree3(new DMesh3(Mesh, false, MeshComponents.None));
                Spatial.Build();
            }

            if ( seed_tri == -1 ) {
                seed_tri = Spatial.FindNearestTriangle(seed_pt);
            }

            MeshFacesFromLoop loop = new MeshFacesFromLoop(Mesh, TrimLine, Spatial, seed_tri);

            MeshFaceSelection selection = loop.ToSelection();
            selection.LocalOptimize(true, true);

            if (selection.Count >= Mesh.TriangleCount)
                return false;

            int[] loopVerts;
            int[] loopEdges;
            if (try_verify_single_trim_loop_readonly(selection, out loopVerts, out loopEdges)) {
                MeshEditor editor = new MeshEditor(Mesh);
                editor.RemoveTriangles(selection, true);
            } else {
                if (can_extract_single_trim_loop(selection) == false)
                    return false;

                MeshEditor editor = new MeshEditor(Mesh);
                editor.RemoveTriangles(selection, true);

                MeshConnectedComponents components = new MeshConnectedComponents(Mesh);
                components.FindConnectedT();
                if ( components.Count > 1 ) {
                    int keep = components.LargestByCount;
                    for ( int i = 0; i < components.Count; ++i ) {
                        if ( i != keep )
                            editor.RemoveTriangles(components[i].Indices, true);
                    }
                }
                editor.RemoveAllBowtieVertices(true);

                MeshBoundaryLoops loops = new MeshBoundaryLoops(Mesh);
                bool loopsOK = false;
                try {
                    loopsOK = loops.Compute();
                } catch (Exception) {
                    return false;
                }
                if (!loopsOK)
                    return false;

                // [TODO] to support trimming mesh w/ existing holes, we need to figure out which
                // loop we created in RemoveTriangles above!
                if (loops.Count != 1)
                    return false;

                loopVerts = loops[0].Vertices;
                loopEdges = loops[0].Edges;
            }

            MeshFaceSelection borderTris = new MeshFaceSelection(Mesh);
            borderTris.SelectVertexOneRings(loopVerts);
            borderTris.ExpandToOneRingNeighbours(RemeshBorderRings);

            RegionRemesher remesh = new RegionRemesher(Mesh, borderTris.ToArray());
            remesh.Region.MapVerticesToSubmesh(loopVerts);

            double target_len = TargetEdgeLength;
            if (target_len <= 0) {
                double mine, maxe, avge;
                MeshQueries.EdgeLengthStatsFromEdges(Mesh, loopEdges, out mine, out maxe, out avge);
                target_len = avge;
            }

            MeshProjectionTarget meshTarget = new MeshProjectionTarget(Spatial.Mesh, Spatial);
            remesh.SetProjectionTarget(meshTarget);
            remesh.SetTargetEdgeLength(target_len);
            remesh.SmoothSpeedT = SmoothingAlpha;

            DCurveProjectionTarget curveTarget = new DCurveProjectionTarget(TrimLine);
            SequentialProjectionTarget multiTarget = new SequentialProjectionTarget(curveTarget, meshTarget);

            int set_id = 3;
            MeshConstraintUtil.ConstrainVtxLoopTo(remesh, loopVerts, multiTarget, set_id);

            for (int i = 0; i < RemeshRounds; ++i) {
                remesh.BasicRemeshPass();
            }

            remesh.BackPropropagate();

            // [TODO] output loop somehow...use MeshConstraints.FindConstrainedEdgesBySetID(set_id)...

            return true;

        } // Trim()

        bool try_verify_single_trim_loop_readonly(MeshFaceSelection selection, out int[] loopVerts, out int[] loopEdges)
        {
            loopVerts = null;
            loopEdges = null;

            int selCount = selection.Count;
            int triCount = Mesh.TriangleCount;
            if (selCount <= 0 || selCount >= triCount)
                return false;
            if (Mesh.IsClosed() == false)
                return false;
            foreach (int vid in Mesh.VertexIndices()) {
                if (Mesh.IsBowtieVertex(vid))
                    return false;
            }

            int maxTid = Mesh.MaxTriangleID;
            bool[] inSelection = new bool[maxTid];
            foreach (int tid in selection)
                inSelection[tid] = true;

            Dictionary<int, int> nextV = new Dictionary<int, int>();
            Dictionary<int, int> nextE = new Dictionary<int, int>();
            Dictionary<int, int> inDeg = new Dictionary<int, int>();
            int seedKeptTri = DMesh3.InvalidID;
            int minFrontierEid = int.MaxValue;
            int startV = DMesh3.InvalidID;

            foreach (int tid in selection) {
                Index3i te = Mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    int eid = te[j];
                    Index2i et = Mesh.GetEdgeT(eid);
                    int other = (et.a == tid) ? et.b : et.a;
                    if (other == DMesh3.InvalidID || inSelection[other])
                        continue;

                    if (seedKeptTri == DMesh3.InvalidID)
                        seedKeptTri = other;

                    Index2i ev = Mesh.GetEdgeV(eid);
                    Index3i ot = Mesh.GetTriangle(other);
                    int va, vb;
                    if ((ot.a == ev.a && ot.b == ev.b) || (ot.b == ev.a && ot.c == ev.b) || (ot.c == ev.a && ot.a == ev.b)) {
                        va = ev.a; vb = ev.b;
                    } else {
                        va = ev.b; vb = ev.a;
                    }

                    if (nextV.ContainsKey(va))
                        return false;
                    nextV[va] = vb;
                    nextE[va] = eid;
                    inDeg[vb] = inDeg.TryGetValue(vb, out int deg) ? deg + 1 : 1;
                    if (inDeg[vb] > 1)
                        return false;
                    if (eid < minFrontierEid) {
                        minFrontierEid = eid;
                        startV = va;
                    }
                }
            }

            int nFrontier = nextV.Count;
            if (nFrontier < 3 || inDeg.Count != nFrontier)
                return false;

            int[] verts = new int[nFrontier];
            int[] edges = new int[nFrontier];
            int cur = startV;
            int steps = 0;
            do {
                if (!nextV.TryGetValue(cur, out int nxt))
                    return false;
                if (steps < nFrontier) {
                    verts[steps] = cur;
                    edges[steps] = nextE[cur];
                }
                cur = nxt;
                steps++;
            } while (cur != startV && steps <= nFrontier);
            if (cur != startV || steps != nFrontier)
                return false;

            int keptCount = triCount - selCount;
            bool[] visited = new bool[maxTid];
            int[] stack = new int[keptCount];
            int top = 0;
            visited[seedKeptTri] = true;
            stack[top++] = seedKeptTri;
            int visitedCount = 1;
            while (top > 0) {
                int t = stack[--top];
                Index3i nbrs = Mesh.GetTriNeighbourTris(t);
                int a = nbrs.a, b = nbrs.b, c = nbrs.c;
                if (a != DMesh3.InvalidID && !visited[a] && !inSelection[a]) {
                    visited[a] = true;
                    stack[top++] = a;
                    visitedCount++;
                }
                if (b != DMesh3.InvalidID && !visited[b] && !inSelection[b]) {
                    visited[b] = true;
                    stack[top++] = b;
                    visitedCount++;
                }
                if (c != DMesh3.InvalidID && !visited[c] && !inSelection[c]) {
                    visited[c] = true;
                    stack[top++] = c;
                    visitedCount++;
                }
            }
            if (visitedCount != keptCount)
                return false;

            loopVerts = verts;
            loopEdges = edges;
            return true;
        }

        bool can_extract_single_trim_loop(MeshFaceSelection selection)
        {
            DMesh3 probe = new DMesh3(Mesh, false, MeshComponents.None);
            MeshEditor probeEditor = new MeshEditor(probe);
            probeEditor.RemoveTriangles(selection, true);

            MeshConnectedComponents probeComponents = new MeshConnectedComponents(probe);
            probeComponents.FindConnectedT();
            if (probeComponents.Count > 1) {
                int keep = probeComponents.LargestByCount;
                for (int i = 0; i < probeComponents.Count; ++i) {
                    if (i != keep)
                        probeEditor.RemoveTriangles(probeComponents[i].Indices, true);
                }
            }
            probeEditor.RemoveAllBowtieVertices(true);

            MeshBoundaryLoops probeLoops = new MeshBoundaryLoops(probe);
            bool probeOK = false;
            try {
                probeOK = probeLoops.Compute();
            } catch (Exception) {
                return false;
            }
            return probeOK && probeLoops.Count == 1;
        }
	}
}
