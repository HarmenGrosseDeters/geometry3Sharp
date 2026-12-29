// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Fills a boundary hole with an isotropically remeshed patch faired by the C^1 biharmonic cotangent energy
    /// (min 1/2 x^T L^T M^-1 L x with the boundary loop and its exterior 1-ring fixed as Dirichlet conditions;
    /// Botsch and Kobbelt 2004, Botsch and Sorkine 2008, Jacobson et al. 2010, Liepa 2003). Unlike chord-only fillers
    /// (MinimalHoleFill) or uniform-Laplacian smoothing (SmoothedHoleFill), this reproduces curved patches (sphere caps,
    /// paraboloids, saddles, fillets) with C^1 tangent continuity across the hole seam. Loop vertices that also lie on
    /// another open boundary of the mesh have an open 1-ring in the local collar and fall back to C^0 continuity there.
    ///
    /// Both the interior remeshing and the cotangent bilaplacian solve run on a local normalized copy of the hole and
    /// its 1-ring collar (shifted to the first loop vertex and scaled by an exact power of two), so the fill is
    /// bit-identical under power-of-two scalings (including extreme scales) and accurate at large offsets (UTM).
    ///
    /// With <see cref="CheckFill"/> (default), the committed patch is checked for degenerate (zero-area) fill triangles,
    /// seam folds (scale-safe unit normals), and exact triangle-triangle intersections against itself and the rest of
    /// the mesh (testing only pairs involving a fill triangle via a fill-triangle box tree and exact predicates).
    ///
    /// Limits: patch triangle count is capped by <see cref="MaxFillTriangles"/> (a roughly circular loop of more than
    /// ~150 vertices exceeds the default 4096 limit with the default mean-loop-edge target; set a larger
    /// <see cref="TargetEdgeLength"/>, raise <see cref="MaxFillTriangles"/>, or set <see cref="RemeshRounds"/> to 0).
    /// Because the initial triangulation uses <see cref="MinimalHoleFill"/> (not <see cref="LiepaHoleFill"/>), there is
    /// no 500-vertex loop cap beyond <see cref="MaxFillTriangles"/> and <see cref="DMesh3"/>'s vertex valence limit.
    /// Existing vertex normals and attributes are preserved (new interior vertices receive unit normals when
    /// <see cref="DMesh3.HasVertexNormals"/> is true).
    /// If any step fails, all added triangles and vertices are removed again, leaving existing triangles and vertices
    /// intact (metadata such as MaxVertexID, MaxTriangleID, MaxEdgeID, MaxGroupID, IsCompact, and Timestamp may still
    /// advance when a committed patch is rolled back); <see cref="FailureReason"/> explains why.
    /// </summary>
    public class BiharmonicHoleFill
    {
        /// <summary> the mesh to fill, modified in place </summary>
        public DMesh3 Mesh;
        /// <summary> the boundary loop to fill, oriented as from MeshBoundaryLoops </summary>
        public EdgeLoop FillLoop;

        /// <summary>
        /// Target edge length for isotropic patch remeshing in model units; 0 (default) uses the mean edge length
        /// of <see cref="FillLoop"/> (automatic and scale-invariant).
        /// </summary>
        public double TargetEdgeLength = 0;

        /// <summary>
        /// Number of isotropic interior remeshing passes on the patch before fairing (0 keeps the minimal initial
        /// triangulation without adding interior vertices).
        /// </summary>
        public int RemeshRounds = 10;

        /// <summary>
        /// Number of re-weighted C^1 biharmonic cotangent solves (>= 1). Iteration 1 solves from the remeshed initial
        /// patch; subsequent iterations recompute the cotangent Laplacian and lumped area masses on the curved surface.
        /// </summary>
        internal int FairIterations = 2;

        /// <summary>
        /// Upper safety limit on patch triangles during remeshing; requests whose target edge length would exceed this
        /// limit are refused cleanly instead of allocating unbounded memory.
        /// </summary>
        public int MaxFillTriangles = 4096;

        /// <summary>
        /// Check the committed fill for degenerate triangles, seam folds, and exact self-intersections against the mesh;
        /// roll back and return false if it fails.
        /// </summary>
        public bool CheckFill = true;

        internal const double MaxSeamAngleDeg = 170.0;
        internal const double SeamMarginDeg = 10.0;
        internal const double MaxCotangent = 1e4;
        internal const double MinCotCrossRatio = 1e-12;
        internal const double MinRelativeMassShare = 1e-12;
        internal const double FallbackUniformWeight = 0.25;
        internal const double MaxStationarityResidual = 1e-6;
        internal Action<Vector3d[]> PostSolvePerturbForTests;

        /*
         * Outputs
         */

        /// <summary> the new triangles (ids in Mesh) after a successful Apply(), otherwise empty </summary>
        public int[] FillTriangles = new int[0];
        /// <summary> the new interior vertices (ids in Mesh) after a successful Apply(), otherwise empty </summary>
        public int[] FillVertices = new int[0];
        /// <summary> why Apply() returned false, "" otherwise </summary>
        public string FailureReason = "";

        /// <summary> fillLoop must be a boundary loop of mesh, oriented as from MeshBoundaryLoops </summary>
        public BiharmonicHoleFill(DMesh3 mesh, EdgeLoop fillLoop)
        {
            Mesh = mesh;
            FillLoop = fillLoop;
        }

        /// <summary>
        /// Fill, isotropically remesh, and C^1-biharmonically fair the hole in place.
        /// </summary>
        /// <returns>
        /// false if the loop or options are invalid, remeshing or the linear solve fails, or <see cref="CheckFill"/>
        /// rejects the patch (existing triangles and vertices are then unchanged); true otherwise.
        /// </returns>
        public bool Apply()
        {
            FillTriangles = new int[0];
            FillVertices = new int[0];
            FailureReason = "";

            if (Mesh == null)
                return fail("mesh is null");
            if (MathUtil.IsFinite(TargetEdgeLength) == false || TargetEdgeLength < 0)
                return fail("TargetEdgeLength must be finite and >= 0");
            if (RemeshRounds < 0)
                return fail("RemeshRounds must be >= 0");
            if (FairIterations < 1)
                return fail("FairIterations must be >= 1");
            if (MaxFillTriangles < 1)
                return fail("MaxFillTriangles must be >= 1");

            int[] V = FillLoop?.Vertices;
            if (V == null || V.Length < 3)
                return fail("loop has fewer than 3 vertices");
            int n = V.Length;
            if (n - 2 > MaxFillTriangles)
                return fail("initial triangulation exceeds MaxFillTriangles");

            HashSet<int> loopSet = new HashSet<int>();
            Vector3d[] loopPos = new Vector3d[n];
            for (int i = 0; i < n; ++i) {
                int vid = V[i];
                if (Mesh.IsVertex(vid) == false || loopSet.Add(vid) == false)
                    return fail("loop vertex is repeated or not a vertex");
                loopPos[i] = Mesh.GetVertex(vid);
                if (loopPos[i].IsFinite == false)
                    return fail("loop vertex is not finite");
            }

            // Validate every loop edge is a boundary edge with consistent boundary orientation.
            int[] loopEdges = new int[n];
            for (int i = 0; i < n; ++i) {
                int va = V[i], vb = V[(i + 1) % n];
                int eid = Mesh.FindEdge(va, vb);
                if (eid == DMesh3.InvalidID || Mesh.IsBoundaryEdge(eid) == false)
                    return fail("loop edge is not a boundary edge");
                int tid = Mesh.GetEdgeT(eid).a;
                Index3i t = Mesh.GetTriangle(tid);
                if (IndexUtil.find_tri_ordered_edge(va, vb, ref t) == DMesh3.InvalidID)
                    return fail("loop edge does not follow boundary orientation");
                loopEdges[i] = eid;
            }

            // Collect all 1-ring collar triangles in deterministic triangle-ID order; reject non-finite collar vertices
            // upfront rather than dropping collar triangles (which would break local loop edges or C^1 constraints).
            HashSet<int> collarSet = new HashSet<int>();
            for (int i = 0; i < n; ++i) {
                foreach (int tid in Mesh.VtxTrianglesItr(V[i])) {
                    if (collarSet.Contains(tid))
                        continue;
                    Index3i t = Mesh.GetTriangle(tid);
                    if (Mesh.GetVertex(t.a).IsFinite == false ||
                        Mesh.GetVertex(t.b).IsFinite == false ||
                        Mesh.GetVertex(t.c).IsFinite == false)
                        return fail("collar vertex is not finite");
                    collarSet.Add(tid);
                }
            }
            List<int> collarTris = new List<int>(collarSet);
            collarTris.Sort();

            // Collect all unique local vertices: loop vertices first (0..n-1), then exterior collar vertices sorted by id.
            HashSet<int> extVertSet = new HashSet<int>();
            foreach (int tid in collarTris) {
                Index3i t = Mesh.GetTriangle(tid);
                if (loopSet.Contains(t.a) == false) extVertSet.Add(t.a);
                if (loopSet.Contains(t.b) == false) extVertSet.Add(t.b);
                if (loopSet.Contains(t.c) == false) extVertSet.Add(t.c);
            }
            List<int> extVerts = new List<int>(extVertSet);
            extVerts.Sort();

            // Shift to loopPos[0] and scale by an exact power of two so remeshing and cotangent solves
            // are bit-identical across 2^k scales and accurate at UTM offsets.
            Vector3d origin = loopPos[0];
            double maxExtent = 0;
            for (int i = 1; i < n; ++i) {
                Vector3d d = loopPos[i] - origin;
                if (d.IsFinite == false)
                    return fail("loop extent overflows");
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > maxExtent) maxExtent = m;
            }
            foreach (int vid in extVerts) {
                Vector3d d = Mesh.GetVertex(vid) - origin;
                if (d.IsFinite == false)
                    return fail("collar extent overflows");
                double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
                if (m > maxExtent) maxExtent = m;
            }
            if (maxExtent == 0)
                return fail("loop is degenerate");
            double scale = pow2_inv(maxExtent);
            double invScale = 1.0 / scale;
            if (MathUtil.IsFinite(scale) == false || MathUtil.IsFinite(invScale) == false || scale == 0)
                return fail("loop scale is out of numerical range");

            // Build normalized local mesh (loop vertices 0..n-1 + exterior collar vertices + collar triangles).
            DMesh3 local = new DMesh3(MeshComponents.None);
            Dictionary<int, int> meshToLocalV = new Dictionary<int, int>(n + extVerts.Count);
            int[] localLoopVerts = new int[n];
            for (int i = 0; i < n; ++i) {
                int lv = local.AppendVertex((loopPos[i] - origin) * scale);
                meshToLocalV[V[i]] = lv;
                localLoopVerts[i] = lv;
            }
            foreach (int vid in extVerts) {
                int lv = local.AppendVertex((Mesh.GetVertex(vid) - origin) * scale);
                meshToLocalV[vid] = lv;
            }
            foreach (int tid in collarTris) {
                Index3i t = Mesh.GetTriangle(tid);
                int r = local.AppendTriangle(meshToLocalV[t.a], meshToLocalV[t.b], meshToLocalV[t.c]);
                if (r < 0)
                    return fail("collar topology could not be copied");
            }

            int[] localLoopEdges = new int[n];
            for (int i = 0; i < n; ++i) {
                int eid = local.FindEdge(localLoopVerts[i], localLoopVerts[(i + 1) % n]);
                if (eid == DMesh3.InvalidID || local.IsBoundaryEdge(eid) == false)
                    return fail("local boundary loop could not be constructed");
                localLoopEdges[i] = eid;
            }
            EdgeLoop localLoop = new EdgeLoop(local, localLoopVerts, localLoopEdges, false);

            // Initial triangulation of the hole on the normalized local copy.
            int[] patchTris;
            if (n == 3) {
                int t0 = local.AppendTriangle(localLoopVerts[0], localLoopVerts[2], localLoopVerts[1]);
                if (t0 < 0)
                    return fail("initial 3-vertex fill triangle could not be added");
                patchTris = new int[] { t0 };
            } else {
                MinimalHoleFill initialFill = new MinimalHoleFill(local, localLoop) { CheckFill = false };   // (only the initial surface of the solve, checked as a whole at the end)
                if (initialFill.Apply() == false || initialFill.FillTriangles == null || initialFill.FillTriangles.Length == 0)
                    return fail("initial minimal hole triangulation failed (fan fill could not be added: non-manifold edge or valence limit)");
                patchTris = initialFill.FillTriangles;
            }

            // Validate initial fill triangles and confirm every local loop edge is now closed.
            for (int i = 0; i < patchTris.Length; ++i)
                if (local.IsTriangle(patchTris[i]) == false)
                    return fail("initial minimal hole triangulation was incomplete");
            for (int i = 0; i < n; ++i)
                if (local.IsBoundaryEdge(localLoopEdges[i]))
                    return fail("initial minimal hole triangulation left an open boundary edge");

            if (patchTris.Length > MaxFillTriangles)
                return fail("initial triangulation exceeds MaxFillTriangles");

            // Compute normalized target edge length and guard against unbounded remesh growth.
            double meanEdge = 0;
            for (int i = 0; i < n; ++i)
                meanEdge += safe_length(local.GetVertex(localLoopVerts[(i + 1) % n]) - local.GetVertex(localLoopVerts[i]));
            meanEdge /= n;
            double normTarget = (TargetEdgeLength > 0) ? TargetEdgeLength * scale : meanEdge;
            if (MathUtil.IsFinite(normTarget) == false || normTarget <= 0)
                return fail("effective target edge length is not positive");

            bool wantRemesh = RemeshRounds > 0 && (n > 3 || (TargetEdgeLength > 0 && meanEdge > normTarget * 1.5));
            if (wantRemesh) {
                if (n == 3) {
                    DMesh3.PokeTriangleInfo poke;
                    if (local.PokeTriangle(patchTris[0], out poke) != MeshResult.Ok)
                        return fail("3-vertex patch could not be subdivided");
                    patchTris = new int[] { patchTris[0], poke.new_t1, poke.new_t2 };
                }
                double initArea = 0;
                foreach (int tid in patchTris) {
                    Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                    local.GetTriVertices(tid, ref a, ref b, ref c);
                    initArea += 0.5 * safe_cross_length(b - a, c - a);
                }
                // Equilateral triangle area = sqrt(3)/4 * L^2.
                double estTris = initArea / (0.4330127018922193 * normTarget * normTarget);
                if (MathUtil.IsFinite(estTris) == false || estTris > MaxFillTriangles)
                    return fail("TargetEdgeLength would exceed MaxFillTriangles");

                RegionRemesher rem = new RegionRemesher(local, patchTris) { MinTriangleQuality = 0, SeparateSweeps = false, KeepNarrowGaps = false };
                rem.SetTargetEdgeLength(normTarget);
                rem.SmoothSpeedT = 0.5;
                rem.EnableParallelSmooth = false;
                rem.RejectInvertingPasses = false;
                rem.ReinsertDuplicateTriBehavior = MeshEditor.DuplicateTriBehavior.UseExisting;
                for (int r = 0; r < RemeshRounds; ++r) {
                    rem.BasicRemeshPass();
                    if (rem.Region.SubMesh.TriangleCount > MaxFillTriangles)
                        return fail("remeshed patch exceeded MaxFillTriangles");
                }
                split_external_chords(rem, local, patchTris);
                if (rem.BackPropropagate(bAllowSubmeshRepairs: false) == false)
                    return fail("remeshed patch could not be reinserted into local mesh");
                patchTris = rem.CurrentBaseTriangles;
                if (patchTris == null || patchTris.Length == 0)
                    return fail("remeshed patch is empty");
            }

            // Collect interior (free) vertices of the refined patch in deterministic order.
            HashSet<int> localLoopSet = new HashSet<int>(localLoopVerts);
            HashSet<int> freeSet = new HashSet<int>();
            foreach (int tid in patchTris) {
                if (local.IsTriangle(tid) == false)
                    return fail("invalid triangle in refined patch");
                Index3i t = local.GetTriangle(tid);
                if (localLoopSet.Contains(t.a) == false) freeSet.Add(t.a);
                if (localLoopSet.Contains(t.b) == false) freeSet.Add(t.b);
                if (localLoopSet.Contains(t.c) == false) freeSet.Add(t.c);
            }
            List<int> freeLocalVerts = new List<int>(freeSet);
            freeLocalVerts.Sort();

            // Solve C^1 biharmonic cotangent fairing on the normalized local mesh.
            if (freeLocalVerts.Count > 0) {
                if (solve_biharmonic(local, localLoopSet, freeLocalVerts, FairIterations, PostSolvePerturbForTests) == false)
                    return fail("biharmonic linear solve failed");
            }

            // Map interior vertices back to world coordinates and verify finiteness before mutating Mesh.
            Vector3d[] worldNewVerts = new Vector3d[freeLocalVerts.Count];
            for (int i = 0; i < freeLocalVerts.Count; ++i) {
                Vector3d p = origin + local.GetVertex(freeLocalVerts[i]) * invScale;
                if (p.IsFinite == false)
                    return fail("faired vertex position is not finite");
                worldNewVerts[i] = p;
            }

            // Build local-to-world vertex map for committing the patch atomically.
            Dictionary<int, int> localToMeshV = new Dictionary<int, int>(n + freeLocalVerts.Count);
            for (int i = 0; i < n; ++i)
                localToMeshV[localLoopVerts[i]] = V[i];

            List<int> addedVerts = new List<int>(freeLocalVerts.Count);
            for (int i = 0; i < freeLocalVerts.Count; ++i) {
                int newVid = Mesh.AppendVertex(worldNewVerts[i]);
                localToMeshV[freeLocalVerts[i]] = newVid;
                addedVerts.Add(newVid);
            }

            int gid = Mesh.HasTriangleGroups ? Mesh.AllocateTriangleGroup() : -1;
            List<int> addedTris = new List<int>(patchTris.Length);
            foreach (int ltid in patchTris) {
                Index3i lt = local.GetTriangle(ltid);
                int tid = Mesh.AppendTriangle(localToMeshV[lt.a], localToMeshV[lt.b], localToMeshV[lt.c], gid);
                if (tid < 0) {
                    rollback(addedTris, addedVerts);
                    return fail("a fill triangle could not be added (non-manifold edge or valence limit)");
                }
                addedTris.Add(tid);
            }

            // Verify every FillLoop edge is now interior and no interior edge of the fill is open.
            for (int i = 0; i < n; ++i) {
                if (Mesh.IsBoundaryEdge(loopEdges[i])) {
                    rollback(addedTris, addedVerts);
                    return fail("committed patch left a boundary loop edge open");
                }
            }
            foreach (int tid in addedTris) {
                Index3i te = Mesh.GetTriEdges(tid);
                if (Mesh.IsBoundaryEdge(te.a) || Mesh.IsBoundaryEdge(te.b) || Mesh.IsBoundaryEdge(te.c)) {
                    rollback(addedTris, addedVerts);
                    return fail("committed patch contains an open boundary edge");
                }
            }

            if (CheckFill && fill_is_sound(Mesh, addedTris) == false) {
                rollback(addedTris, addedVerts);
                return fail("the fill is degenerate, intersects the mesh, or folds over the loop");
            }

            // Compute scale-safe unit normals for new interior vertices if the mesh carries vertex normals.
            if (Mesh.HasVertexNormals) {
                foreach (int vid in addedVerts) {
                    Vector3d nsum = Vector3d.Zero;
                    foreach (int tid in Mesh.VtxTrianglesItr(vid))
                        nsum += UnitTriNormal(Mesh, tid);
                    double nm = Math.Max(Math.Abs(nsum.x), Math.Max(Math.Abs(nsum.y), Math.Abs(nsum.z)));
                    if (nm > 0) {
                        nsum *= pow2_inv(nm);
                        double len = nsum.Length;
                        if (len > 0 && MathUtil.IsFinite(len))
                            Mesh.SetVertexNormal(vid, (Vector3f)(nsum / len));
                    }
                }
            }

            // no success that brings the first triangle below the degenerate area of NotCleanReason into the mesh (#3789): the
            // check above knows only the hole's own frame. The triangulation of LiepaHoleFill without one, or refuse. Where the
            // caller asks for a finer edge length than the loop's, triangles with new vertices are as small as that asks
            bool finer = TargetEdgeLength > 0 && normTarget < meanEdge;
            List<int> judged = finer ? addedTris.FindAll(tid => only_old(Mesh.GetTriangle(tid), addedVerts)) : addedTris;
            if (CheckFill && HoleFillDegenerate.Spoils(Mesh, judged.ToArray(), addedTris.ToArray())) {
                rollback(addedTris, addedVerts);
                LiepaHoleFill liepa = new LiepaHoleFill(Mesh, FillLoop);
                if (liepa.Apply() == false)
                    return fail("the fill has a degenerate triangle, and no triangulation of the loop replaces it: " + liepa.FailureReason);
                FillTriangles = liepa.FillTriangles;
                FillVertices = new int[0];
                return true;
            }

            FillTriangles = addedTris.ToArray();
            FillVertices = addedVerts.ToArray();
            return true;
        }

        // Solve min 1/2 x^T L^T M^-1 L x over freeLocalVerts with all non-free vertices (boundary loop + exterior
        // 1-ring) fixed, iterating FairIterations times to adapt cotangent weights to the curved surface.
        internal static bool solve_biharmonic(
            DMesh3 local, HashSet<int> localLoopSet, List<int> freeLocalVerts, int iterations,
            Action<Vector3d[]> postSolvePerturbForTests = null)
        {
            List<int> allVerts = new List<int>(local.VertexIndices());
            allVerts.Sort();
            int nAll = allVerts.Count;
            Dictionary<int, int> vToIdx = new Dictionary<int, int>(nAll);
            Vector3d[] pos = new Vector3d[nAll];
            for (int i = 0; i < nAll; ++i) {
                vToIdx[allVerts[i]] = i;
                pos[i] = local.GetVertex(allVerts[i]);
            }

            int nFree = freeLocalVerts.Count;
            int[] freeIdx = new int[nAll];
            for (int i = 0; i < nAll; ++i) freeIdx[i] = -1;
            int[] freeToAll = new int[nFree];
            for (int i = 0; i < nFree; ++i) {
                int idx = vToIdx[freeLocalVerts[i]];
                freeIdx[idx] = i;
                freeToAll[i] = idx;
            }

            // Active Laplacian rows: all free interior vertices + all boundary-loop vertices whose 1-ring is closed
            // in local (i.e. surrounded by both patch and collar triangles -> enforces C^1 continuity across the seam).
            bool[] activeRow = new bool[nAll];
            for (int i = 0; i < nFree; ++i)
                activeRow[freeToAll[i]] = true;
            foreach (int bv in localLoopSet) {
                if (local.IsBoundaryVertex(bv) == false && vToIdx.TryGetValue(bv, out int bi))
                    activeRow[bi] = true;
            }

            List<int> triIds = new List<int>(local.TriangleIndices());
            triIds.Sort();
            Index3i[] tris = new Index3i[triIds.Count];
            for (int i = 0; i < triIds.Count; ++i) {
                Index3i t = local.GetTriangle(triIds[i]);
                tris[i] = new Index3i(vToIdx[t.a], vToIdx[t.b], vToIdx[t.c]);
            }

            var chol = new SparseCholesky(nFree);
            double[] triAreas = new double[tris.Length];

            for (int iter = 0; iter < iterations; ++iter) {
                if (iter > 0)
                    chol.Clear();

                var rows = new Dictionary<int, double>[nAll];
                for (int i = 0; i < nAll; ++i) rows[i] = new Dictionary<int, double>();
                double[] mass = new double[nAll];

                // Compute scale-safe triangle areas and a patch-relative mass floor so large 1-ring collar faces
                // cannot dominate and flatten interior vertex masses on a tiny mixed-scale hole.
                double patchAreaSum = 0, allAreaSum = 0;
                int patchAreaCount = 0, allAreaCount = 0;
                for (int t = 0; t < tris.Length; ++t) {
                    int ia = tris[t].a, ib = tris[t].b, ic = tris[t].c;
                    Vector3d pa = pos[ia], pb = pos[ib], pc = pos[ic];
                    double a = 0.5 * safe_cross_length(pb - pa, pc - pa);
                    triAreas[t] = a;
                    if (a > 0 && MathUtil.IsFinite(a)) {
                        allAreaSum += a;
                        allAreaCount++;
                        if (freeIdx[ia] >= 0 || freeIdx[ib] >= 0 || freeIdx[ic] >= 0) {
                            patchAreaSum += a;
                            patchAreaCount++;
                        }
                    }
                }
                double refArea = (patchAreaCount > 0) ? (patchAreaSum / patchAreaCount)
                               : (allAreaCount > 0) ? (allAreaSum / allAreaCount) : 1.0;
                double massFloor = MinRelativeMassShare * refArea;
                if (!(massFloor > 0) || MathUtil.IsFinite(massFloor) == false)
                    massFloor = double.Epsilon;

                for (int t = 0; t < tris.Length; ++t) {
                    int ia = tris[t].a, ib = tris[t].b, ic = tris[t].c;
                    Vector3d pa = pos[ia], pb = pos[ib], pc = pos[ic];
                    double wAB = half_cot(pa, pb, pc);
                    double wBC = half_cot(pb, pc, pa);
                    double wCA = half_cot(pc, pa, pb);
                    if (wAB == 0 && wBC == 0 && wCA == 0) {
                        wAB = wBC = wCA = FallbackUniformWeight;
                    }
                    add_edge(rows, ia, ib, wAB);
                    add_edge(rows, ib, ic, wBC);
                    add_edge(rows, ic, ia, wCA);
                    double m3 = Math.Max(triAreas[t] / 3.0, massFloor);
                    mass[ia] += m3;
                    mass[ib] += m3;
                    mass[ic] += m3;
                }

                double[] rhsX = new double[nFree];
                double[] rhsY = new double[nFree];
                double[] rhsZ = new double[nFree];

                for (int k = 0; k < nAll; ++k) {
                    if (activeRow[k] == false || rows[k].Count == 0)
                        continue;
                    if (!(mass[k] > 0) || MathUtil.IsFinite(mass[k]) == false)
                        return false;
                    double invM = 1.0 / mass[k];
                    if (MathUtil.IsFinite(invM) == false)
                        return false;

                    // Deterministic key order for reproducible floating-point summation.
                    var entries = new List<KeyValuePair<int, double>>(rows[k]);
                    entries.Sort((u, v) => u.Key.CompareTo(v.Key));

                    Vector3d fixedSum = Vector3d.Zero;
                    for (int a = 0; a < entries.Count; ++a) {
                        int col = entries[a].Key;
                        if (freeIdx[col] < 0)
                            fixedSum += entries[a].Value * pos[col];
                    }
                    if (fixedSum.IsFinite == false)
                        return false;

                    for (int a = 0; a < entries.Count; ++a) {
                        int fi = freeIdx[entries[a].Key];
                        if (fi < 0) continue;
                        double wa = entries[a].Value * invM;
                        if (MathUtil.IsFinite(wa) == false)
                            return false;
                        rhsX[fi] -= wa * fixedSum.x;
                        rhsY[fi] -= wa * fixedSum.y;
                        rhsZ[fi] -= wa * fixedSum.z;
                        for (int b = 0; b <= a; ++b) {
                            int fj = freeIdx[entries[b].Key];
                            if (fj < 0) continue;
                            double val = wa * entries[b].Value;
                            if (MathUtil.IsFinite(val) == false)
                                return false;
                            chol.Add(fi, fj, val);
                        }
                    }
                }

                if (chol.Factorize() == false)
                    return false;

                double[] sx = new double[nFree], sy = new double[nFree], sz = new double[nFree];
                chol.Solve(rhsX, sx);
                chol.Solve(rhsY, sy);
                chol.Solve(rhsZ, sz);

                for (int i = 0; i < nFree; ++i) {
                    Vector3d p = new Vector3d(sx[i], sy[i], sz[i]);
                    if (p.IsFinite == false)
                        return false;
                    pos[freeToAll[i]] = p;
                }

                postSolvePerturbForTests?.Invoke(pos);

                // Backward-error / stationarity check on free rows so a near-singular PSD solve cannot pass silently.
                double residual = stationarity_residual(rows, mass, activeRow, freeIdx, pos);
                if (MathUtil.IsFinite(residual) == false || residual > MaxStationarityResidual)
                    return false;
            }

            for (int i = 0; i < nFree; ++i)
                local.SetVertex(freeLocalVerts[i], pos[freeToAll[i]]);
            return true;
        }

        // Largest over free vertices of |grad_i| / sum of absolute term bounds for grad(1/2 x^T L^T M^-1 L x).
        internal static double stationarity_residual(
            Dictionary<int, double>[] rows, double[] mass, bool[] activeRow, int[] freeIdx, Vector3d[] pos)
        {
            int nAll = pos.Length;
            Vector3d[] gradient = new Vector3d[nAll];
            double[] magnitude = new double[nAll];
            for (int k = 0; k < nAll; ++k) {
                if (activeRow[k] == false || rows[k].Count == 0)
                    continue;
                Vector3d lap = Vector3d.Zero;
                double bound = 0;
                foreach (var e in rows[k]) {
                    lap += e.Value * pos[e.Key];
                    bound += Math.Abs(e.Value) * max_abs(pos[e.Key]);
                }
                if (lap.IsFinite == false || MathUtil.IsFinite(bound) == false)
                    return double.NaN;
                double invM = 1.0 / mass[k];
                foreach (var e in rows[k]) {
                    if (freeIdx[e.Key] < 0)
                        continue;
                    double w = e.Value * invM;
                    Vector3d contrib = w * lap;
                    if (contrib.IsFinite == false)
                        return double.NaN;
                    gradient[e.Key] += contrib;
                    magnitude[e.Key] += Math.Abs(w) * bound;
                }
            }
            double worst = 0;
            for (int i = 0; i < nAll; ++i) {
                if (freeIdx[i] < 0)
                    continue;
                double g = max_abs(gradient[i]);
                if (MathUtil.IsFinite(g) == false || MathUtil.IsFinite(magnitude[i]) == false)
                    return double.NaN;
                if (g == 0)
                    continue;
                worst = Math.Max(worst, magnitude[i] == 0 ? double.PositiveInfinity : g / magnitude[i]);
            }
            return worst;
        }

        static double max_abs(Vector3d p)
        {
            return Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z)));
        }

        static double safe_length(Vector3d v)
        {
            double m = max_abs(v);
            if (m == 0 || MathUtil.IsFinite(m) == false)
                return m;
            double s = pow2_inv(m);
            Vector3d vs = v * s;
            return vs.Length / s;
        }

        static double safe_cross_length(Vector3d u, Vector3d v)
        {
            double mu = max_abs(u), mv = max_abs(v);
            if (mu == 0 || mv == 0)
                return 0;
            if (MathUtil.IsFinite(mu) == false || MathUtil.IsFinite(mv) == false)
                return double.PositiveInfinity;
            double su = pow2_inv(mu), sv = pow2_inv(mv);
            double c = (u * su).Cross(v * sv).Length;
            return (c / su) / sv;
        }

        static double half_cot(Vector3d a, Vector3d b, Vector3d c)
        {
            Vector3d u = a - c, v = b - c;
            double mu = max_abs(u), mv = max_abs(v);
            if (mu == 0 || mv == 0 || MathUtil.IsFinite(mu) == false || MathUtil.IsFinite(mv) == false)
                return 0.0;
            Vector3d us = u * pow2_inv(mu);
            Vector3d vs = v * pow2_inv(mv);
            double lu = us.Length, lv = vs.Length;
            double cross = us.Cross(vs).Length;
            if (!(cross > MinCotCrossRatio * lu * lv))
                return 0.0;
            double cot = us.Dot(vs) / cross;
            if (MathUtil.IsFinite(cot) == false)
                return 0.0;
            if (cot > MaxCotangent) cot = MaxCotangent;
            else if (cot < -MaxCotangent) cot = -MaxCotangent;
            return 0.5 * cot;
        }

        static void add_entry(Dictionary<int, double> row, int col, double val)
        {
            row.TryGetValue(col, out double old);
            row[col] = old + val;
        }

        static void add_edge(Dictionary<int, double>[] rows, int a, int b, double w)
        {
            add_entry(rows[a], a, w);
            add_entry(rows[b], b, w);
            add_entry(rows[a], b, -w);
            add_entry(rows[b], a, -w);
        }

        // Fast exact soundness check:
        // 1) Rejects any non-finite or degenerate (zero-area / collinear) fill triangle.
        // 2) Scale-safe seam dihedral angle against input sharpness along the boundary loop.
        // 3) Exact triangle-triangle intersections ONLY for pairs involving at least one fill triangle
        //    (fill-vs-fill and fill-vs-mesh via TriangleBoxTree + Remesher.pair_intersects, early exit on first hit).
        internal static bool fill_is_sound(DMesh3 mesh, List<int> fillTris)
        {
            if (fillTris.Count == 0)
                return true;
            HashSet<int> fillSet = new HashSet<int>(fillTris);
            AxisAlignedBox3d patchBox = AxisAlignedBox3d.Empty;
            List<Index2i> seam = new List<Index2i>();

            List<int> fillTids = new List<int>(fillTris.Count);
            List<Index3i> fillCorners = new List<Index3i>(fillTris.Count);
            List<Triangle3d> fillGeom = new List<Triangle3d>(fillTris.Count);
            List<AxisAlignedBox3d> fillBoxes = new List<AxisAlignedBox3d>(fillTris.Count);

            foreach (int tid in fillTris) {
                if (mesh.IsTriangle(tid) == false)
                    return false;
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                if (a.IsFinite == false || b.IsFinite == false || c.IsFinite == false)
                    return false;
                Triangle3d tri = new Triangle3d(a, b, c);
                if (ExactTriangleIntersection.IsDegenerate(ref tri))
                    return false;
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a);
                tb.Contain(b);
                tb.Contain(c);
                patchBox.Contain(tb);

                fillTids.Add(tid);
                fillCorners.Add(tv);
                fillGeom.Add(tri);
                fillBoxes.Add(tb);

                Index3i te = mesh.GetTriEdges(tid);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = mesh.GetEdgeT(te[j]);
                    int other = (et.a == tid) ? et.b : et.a;
                    if (other == DMesh3.InvalidID || fillSet.Contains(other))
                        continue;
                    seam.Add(new Index2i(tid, other));
                }
            }

            // Seam fold check with scale-safe unit normals (preserves legitimate sharp input edges/wedges).
            double inputSharpest = 0;
            HashSet<int> seenSeamNbr = new HashSet<int>();
            foreach (Index2i pair in seam) {
                if (seenSeamNbr.Add(pair.b) == false)
                    continue;
                Index3i oe = mesh.GetTriEdges(pair.b);
                for (int j = 0; j < 3; ++j) {
                    Index2i et = mesh.GetEdgeT(oe[j]);
                    if (et.b == DMesh3.InvalidID || fillSet.Contains(et.a) || fillSet.Contains(et.b))
                        continue;
                    double ang = NormalAngleR(UnitTriNormal(mesh, et.a), UnitTriNormal(mesh, et.b)) * MathUtil.Rad2Deg;
                    if (ang > inputSharpest) inputSharpest = ang;
                }
            }
            double limit = Math.Min(Math.Max(MaxSeamAngleDeg, inputSharpest + SeamMarginDeg), 180.0 - SeamMarginDeg * 0.5);
            foreach (Index2i pair in seam) {
                if (NormalAngleR(UnitTriNormal(mesh, pair.a), UnitTriNormal(mesh, pair.b)) * MathUtil.Rad2Deg > limit)
                    return false;
            }

            TriangleBoxTree fillTree = new TriangleBoxTree(fillBoxes);

            // 1) Fill-vs-fill exact intersections.
            bool foundHit = false;
            foreach (Index2i task in fillTree.SelfPairTasks(256)) {
                fillTree.SelfPairs(task, (i, j) => {
                    Triangle3d A = fillGeom[i], B = fillGeom[j];
                    if (Remesher.pair_intersects(fillCorners[i], ref A, fillCorners[j], ref B)) {
                        foundHit = true;
                        return false;
                    }
                    return true;
                });
                if (foundHit)
                    return false;
            }

            // 2) Fill-vs-mesh exact intersections (never tests mesh-vs-mesh pairs).
            List<int> candidates = new List<int>();
            foreach (int tid in mesh.TriangleIndices()) {
                if (fillSet.Contains(tid))
                    continue;
                Index3i tv = mesh.GetTriangle(tid);
                Vector3d a = mesh.GetVertex(tv.a), b = mesh.GetVertex(tv.b), c = mesh.GetVertex(tv.c);
                if (a.IsFinite == false || b.IsFinite == false || c.IsFinite == false)
                    continue;
                AxisAlignedBox3d tb = new AxisAlignedBox3d(a);
                tb.Contain(b);
                tb.Contain(c);
                if (boxes_overlap_closed(ref patchBox, ref tb) == false)
                    continue;
                Triangle3d otherTri = new Triangle3d(a, b, c);
                if (ExactTriangleIntersection.IsDegenerate(ref otherTri))
                    continue;
                candidates.Clear();
                fillTree.Query(tb, candidates);
                for (int k = 0; k < candidates.Count; ++k) {
                    int fi = candidates[k];
                    Triangle3d fillTri = fillGeom[fi];
                    if (Remesher.pair_intersects(fillCorners[fi], ref fillTri, tv, ref otherTri))
                        return false;
                }
            }

            return true;
        }

        static bool boxes_overlap_closed(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && a.Max.x >= b.Min.x &&
                   a.Min.y <= b.Max.y && a.Max.y >= b.Min.y &&
                   a.Min.z <= b.Max.z && a.Max.z >= b.Min.z;
        }

        // Exact power of two 2^(-floor(log2(x))) for finite x > 0 (netstandard2.0 compatible).
        internal static double pow2_inv(double x)
        {
            if (MathUtil.IsFinite(x) == false || x <= 0)
                return 1.0;
            int shift = 0;
            while (x >= 2.0) { x *= 0.5; shift--; }
            while (x < 1.0 && shift < 1022) { x *= 2.0; shift++; }
            double p = 1.0;
            while (shift > 0) { p *= 2.0; shift--; }
            while (shift < 0) { p *= 0.5; shift++; }
            return p;
        }

        internal static double NormalAngleR(Vector3d a, Vector3d b)
        {
            double c = a.Dot(b), s = a.Cross(b).Length;
            if (c == 0 && s == 0)
                return 0;
            return g3.CoreMathPort.CoreMath.Atan2(s, c);
        }

        internal static Vector3d UnitTriNormal(DMesh3 mesh, int tid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            Vector3d ab = b - a, ac = c - a;
            if (ab.IsFinite == false || ac.IsFinite == false)
                return Vector3d.Zero;
            double m = Math.Max(Math.Max(Math.Abs(ab.x), Math.Abs(ab.y)), Math.Max(Math.Abs(ab.z),
                       Math.Max(Math.Abs(ac.x), Math.Max(Math.Abs(ac.y), Math.Abs(ac.z)))));
            if (m == 0)
                return Vector3d.Zero;
            double s = pow2_inv(m);
            Vector3d nn = (ab * s).Cross(ac * s);
            double nm = Math.Max(Math.Abs(nn.x), Math.Max(Math.Abs(nn.y), Math.Abs(nn.z)));
            if (nm == 0 || double.IsInfinity(nm) || double.IsNaN(nm))
                return Vector3d.Zero;
            nn *= pow2_inv(nm);
            double len = nn.Length;
            if (len == 0 || double.IsInfinity(len) || double.IsNaN(len))
                return Vector3d.Zero;
            return nn / len;
        }

        // Local workaround for RegionRemesher.BackPropropagate (R42): RepairPossibleNonManifoldEdges checks
        // BaseMesh before cur_base_tris are removed, so it mistakes surviving chords of patchTris for exterior
        // edges and splits them spuriously. Split only submesh chords that genuinely belong to a triangle outside
        // patchTris before calling BackPropropagate(bAllowSubmeshRepairs: false).
        internal static int split_external_chords(RegionRemesher rem, DMesh3 local, int[] patchTris)
        {
            HashSet<int> patchSet = new HashSet<int>(patchTris);
            DMesh3 sub = rem.Region.SubMesh;
            List<int> toSplit = null;
            int maxE = sub.MaxEdgeID;
            for (int eid = 0; eid < maxE; ++eid) {
                if (sub.IsEdge(eid) == false || sub.IsBoundaryEdge(eid))
                    continue;
                Index2i ev = sub.GetEdgeV(eid);
                if (sub.IsBoundaryVertex(ev.a) == false || sub.IsBoundaryVertex(ev.b) == false)
                    continue;
                int baseA = rem.Region.MapVertexToBaseMesh(ev.a);
                int baseB = rem.Region.MapVertexToBaseMesh(ev.b);
                if (baseA == DMesh3.InvalidID || baseB == DMesh3.InvalidID)
                    continue;
                int baseEid = local.FindEdge(baseA, baseB);
                if (baseEid == DMesh3.InvalidID)
                    continue;
                Index2i et = local.GetEdgeT(baseEid);
                bool ownedOutsidePatch = (patchSet.Contains(et.a) == false) ||
                    (et.b != DMesh3.InvalidID && patchSet.Contains(et.b) == false);
                if (ownedOutsidePatch) {
                    if (toSplit == null)
                        toSplit = new List<int>();
                    toSplit.Add(eid);
                }
            }
            if (toSplit == null)
                return 0;
            int splitCount = 0;
            for (int i = 0; i < toSplit.Count; ++i) {
                DMesh3.EdgeSplitInfo splitInfo;
                if (sub.SplitEdge(toSplit[i], out splitInfo) == MeshResult.Ok)
                    splitCount++;
            }
            return splitCount;
        }

        static bool only_old(Index3i t, List<int> addedVerts)
        {
            return !addedVerts.Contains(t.a) && !addedVerts.Contains(t.b) && !addedVerts.Contains(t.c);
        }

        void rollback(List<int> addedTris, List<int> addedVerts)
        {
            foreach (int tid in addedTris)
                if (Mesh.IsTriangle(tid))
                    Mesh.RemoveTriangle(tid, false, false);
            foreach (int vid in addedVerts)
                if (Mesh.IsVertex(vid))
                    Mesh.RemoveVertex(vid, false, false);
        }

        bool fail(string reason)
        {
            FailureReason = reason;
            FillTriangles = new int[0];
            FillVertices = new int[0];
            return false;
        }
    }
}
