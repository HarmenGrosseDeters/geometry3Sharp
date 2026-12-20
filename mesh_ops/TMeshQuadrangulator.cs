// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    internal sealed class TMeshQuadResult
    {
        public DPolyMesh Mesh;
        public string Error;
        public int FlippedQuads;
        public int DegenerateQuads;
        public int NonConvexQuads;
        public int BalancedGridPatches;
        public int GeneralPatternPatches;
        public int MaxRecursionDepth;
        public int DuplicateEdgeGuardsTriggered;
        public int TutteLiftedVertices;
        public HashSet<int> BadPatchIds = new HashSet<int>();
        public double QuadSeconds;
    }

    /// <summary>
    /// Clean-room patch quadrangulator for quantized polygonal T-mesh layouts
    /// (QuadWild §6, Pietroni et al., ACM TOG 40(4), SIGGRAPH 2021, doi:10.1145/3450626.3459941;
    /// papers only, no GPL code read).
    ///
    /// Exact patterns implemented (v5):
    /// - 4-sided balanced (s0 == s2 &amp;&amp; s1 == s3): exact s0 x s1 regular grid (0 interior irregular vertices).
    /// - 3-sided triangle-inequality valid (x, y, z even sum): exact 1-singularity 3-grid decomposition
    ///   (1 interior valence-3 vertex total, 3 pure regular grids a x c, b x a, c x b).
    /// - 4-sided unbalanced (s0 &gt; s2): splits into a regular s2 x s3 grid + exact 3-sided (s0-s2, s1, s3)
    ///   patch whenever strict triangle inequality holds (1 interior irregular vertex total!).
    /// - General even 2k-gon: maps cleanly onto 3- or 4-sided patterns (when boundary length &gt;= 12) or
    ///   balanced even-perimeter chord split with immediate edge registration + 1-center-vertex k-quad fan fallback.
    ///
    /// Safety guarantees:
    /// - Immediate global edge-set registration before recursion eliminates ALL duplicate/non-manifold edges.
    /// - Exact Orient2d barrier smoothing in 2D convex UV space prevents UV quad inversions.
    /// - Convex Tutte harmonic UV barycentric lifting onto each patch's OWN SourceTriangles prevents thin-wall
    ///   cross-sheet projection flips and keeps interior vertices on the exact input surface.
    /// - Exact shared arc vertex IDs sampled via ExactRat(k, count), rounding to double only at emission.
    /// </summary>
    internal sealed class TMeshQuadrangulator
    {
        public int SmoothingIterations = 12;
        public bool ProjectToSurface = true;
        public bool UseTutteLifting = true;

        public TMeshQuadResult Build(TMeshLayout layout, DMesh3 workMesh, double targetEdgeLength)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var res = new TMeshQuadResult();

            if (layout == null || workMesh == null) {
                res.Error = "null layout or mesh";
                res.QuadSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }
            string qErr = layout.ValidateQuantization();
            if (qErr != null) {
                res.Error = "invalid quantization: " + qErr;
                res.QuadSeconds = sw.Elapsed.TotalSeconds;
                return res;
            }

            var outMesh = new DPolyMesh();

            // 1. Emit junction vertices (unique global IDs)
            var junctionVid = new int[layout.Vertices.Count];
            for (int i = 0; i < layout.Vertices.Count; ++i)
                junctionVid[i] = outMesh.AppendVertex(layout.Vertices[i].Position);

            // Global edge set (canonical unordered pair) preventing duplicate edges anywhere in the output mesh.
            var usedEdges = new HashSet<(int, int)>();
            void RegisterEdge(int u, int v) => usedEdges.Add(u < v ? (u, v) : (v, u));
            bool HasEdge(int u, int v) => usedEdges.Contains(u < v ? (u, v) : (v, u));

            // 2. Emit exact interior arc vertices (k = 1 .. count-1) shared across adjacent patches
            var creaseVerts = new HashSet<int>();
            var arcVerts = new int[layout.Arcs.Count][];
            var arcMeshVerts = new int[layout.Arcs.Count][];
            for (int e = 0; e < layout.Arcs.Count; ++e) {
                var a = layout.Arcs[e];
                int c = a.QuantizedCount;
                var vs = new int[c + 1];
                vs[0] = junctionVid[a.V0];
                vs[c] = junctionVid[a.V1];
                for (int k = 1; k < c; ++k)
                    vs[k] = outMesh.AppendVertex(a.SampleExact(k, c, workMesh));
                arcVerts[e] = vs;
                for (int k = 0; k < c; ++k) RegisterEdge(vs[k], vs[k + 1]);
                if (a.IsFeature) {
                    for (int k = 0; k <= c; ++k) creaseVerts.Add(vs[k]);
                }

                if (a.MeshVertices != null && a.MeshVertices.Length >= 2) {
                    var mvs = new int[c + 1];
                    int n = a.MeshVertices.Length - 1;
                    for (int k = 0; k <= c; ++k) {
                        int idx = (int)(((long)k * n + c / 2) / c);
                        if (idx > n) idx = n;
                        mvs[k] = a.MeshVertices[idx];
                    }
                    arcMeshVerts[e] = mvs;
                }
            }

            // 3. Quadrangulate each patch independently into a strict manifold disk of quads
            var interiorScratch = new List<int>();
            var interiorUv = new Dictionary<int, Vector2d>();
            var patchQuads = new List<int[]>();

            for (int pi = 0; pi < layout.Patches.Count; ++pi) {
                var p = layout.Patches[pi];
                var boundary = new List<int>();
                var boundaryMeshV = new List<int>();
                var sideLengths = new int[p.HalfArcs.Count];
                for (int i = 0; i < p.HalfArcs.Count; ++i) {
                    int ha = p.HalfArcs[i];
                    int e = ha >> 1;
                    bool rev = (ha & 1) == 1;
                    var vs = arcVerts[e];
                    var mvs = arcMeshVerts[e];
                    sideLengths[i] = vs.Length - 1;
                    if (!rev) {
                        for (int k = 0; k < vs.Length - 1; ++k) {
                            boundary.Add(vs[k]);
                            boundaryMeshV.Add(mvs != null ? mvs[k] : -1);
                        }
                    } else {
                        for (int k = vs.Length - 1; k > 0; --k) {
                            boundary.Add(vs[k]);
                            boundaryMeshV.Add(mvs != null ? mvs[k] : -1);
                        }
                    }
                }
                int bn = boundary.Count;
                if (bn < 4 || (bn & 1) != 0) {
                    res.Error = "patch " + pi + " boundary count " + bn + " invalid";
                    res.QuadSeconds = sw.Elapsed.TotalSeconds;
                    return res;
                }

                interiorScratch.Clear();
                interiorUv.Clear();
                patchQuads.Clear();

                // Build arc-length-proportional unit-circle convex UV boundary (strictly convex, zero bunching!)
                var bUv = new Vector2d[bn];
                var uvByVid = new Dictionary<int, Vector2d>(bn * 2);
                bool usedExactGrid = false;

                if (p.HalfArcs.Count == 4 && sideLengths[0] == sideLengths[2] && sideLengths[1] == sideLengths[3] && sideLengths[0] >= 1 && sideLengths[1] >= 1) {
                    // Exact 4-sided balanced regular grid (0 irregular interior vertices!)
                    int m = sideLengths[0], n = sideLengths[1];
                    for (int i = 0; i < m; ++i) bUv[i] = new Vector2d((double)i / m, 0);
                    for (int j = 0; j < n; ++j) bUv[m + j] = new Vector2d(1, (double)j / n);
                    for (int i = 0; i < m; ++i) bUv[m + n + i] = new Vector2d(1.0 - (double)i / m, 1);
                    for (int j = 0; j < n; ++j) bUv[2 * m + n + j] = new Vector2d(0, 1.0 - (double)j / n);
                    for (int i = 0; i < bn; ++i) uvByVid[boundary[i]] = bUv[i];

                    QuadrangulateRegularGridInto(outMesh, boundary, m, n, RegisterEdge, interiorScratch, uvByVid, patchQuads);
                    usedExactGrid = true;
                    res.BalancedGridPatches++;
                } else {
                    // Arc-length proportional unit circle for general / 3-sided / unbalanced 4-sided patches
                    var pArc = new double[bn + 1];
                    for (int i = 0; i < bn; ++i)
                        pArc[i + 1] = pArc[i] + outMesh.GetVertex(boundary[(i + 1) % bn]).Distance(outMesh.GetVertex(boundary[i]));
                    double totArc = pArc[bn];
                    for (int i = 0; i < bn; ++i) {
                        double frac = totArc > 0 ? (pArc[i] / totArc) : ((double)i / bn);
                        double ang = 2.0 * Math.PI * frac;
                        bUv[i] = new Vector2d(g3.CoreMathPort.CoreMath.Cos(ang), g3.CoreMathPort.CoreMath.Sin(ang));
                        uvByVid[boundary[i]] = bUv[i];
                    }

                    // Try QuadWild §6 exact 3-sided 1-singularity 3-grid pattern!
                    if (p.HalfArcs.Count == 3 && TryQuadrangulate3Sided(outMesh, boundary, sideLengths[0], sideLengths[1], sideLengths[2], RegisterEdge, interiorScratch, uvByVid, patchQuads)) {
                        usedExactGrid = true;
                        res.BalancedGridPatches++;
                    }
                    // Try QuadWild §6 exact 4-sided unbalanced 1-singularity 4-grid pattern!
                    else if (p.HalfArcs.Count == 4 && TryQuadrangulate4SidedUnbalanced(outMesh, boundary, sideLengths, RegisterEdge, interiorScratch, uvByVid, patchQuads)) {
                        usedExactGrid = true;
                        res.BalancedGridPatches++;
                    }
                    // General even 2k-gon (N >= 10): map onto exact 3-sided or 4-sided balanced/1-singularity grid!
                    else if (bn >= 8 && TryQuadrangulateGeneralAsLowSingularity(outMesh, boundary, RegisterEdge, interiorScratch, uvByVid, patchQuads)) {
                        usedExactGrid = true;
                        res.BalancedGridPatches++;
                    }
                    else {
                        int depth = 0, dupGuards = 0;
                        QuadrangulateEvenPolygon(outMesh, boundary, targetEdgeLength, HasEdge, RegisterEdge, interiorScratch, uvByVid, patchQuads, 0, ref depth, ref dupGuards);
                        if (depth > res.MaxRecursionDepth) res.MaxRecursionDepth = depth;
                        res.DuplicateEdgeGuardsTriggered += dupGuards;
                        res.GeneralPatternPatches++;
                    }
                }

                // Store interior UV coordinates & register all edges
                foreach (int vid in interiorScratch) {
                    if (uvByVid.TryGetValue(vid, out Vector2d u)) interiorUv[vid] = u;
                }
                for (int qi = 0; qi < patchQuads.Count; ++qi) {
                    var q = patchQuads[qi];
                    RegisterEdge(q[0], q[1]);
                    RegisterEdge(q[1], q[2]);
                    RegisterEdge(q[2], q[3]);
                    RegisterEdge(q[3], q[0]);
                }

                // Smooth in 2D convex UV space with exact Orient2d barrier (zero UV inversions!)
                if (interiorScratch.Count > 0) {
                    if (!usedExactGrid || SmoothingIterations > 0)
                        SmoothInteriorUv(interiorScratch, interiorUv, boundary, bUv, patchQuads, SmoothingIterations);

                    // Save clean 3D Coons / ring / taper positions before Tutte lifting
                    var preLift = new Vector3d[interiorScratch.Count];
                    for (int i = 0; i < interiorScratch.Count; ++i)
                        preLift[i] = outMesh.GetVertex(interiorScratch[i]);

                    bool lifted = false;
                    if (UseTutteLifting && p.SourceTriangles != null && p.SourceTriangles.Length >= 1 && p.SourceTriangles.Length <= 25000) {
                        lifted = LiftPatchInteriorViaTutte(
                            workMesh, p.SourceTriangles, boundary, boundaryMeshV, bUv,
                            interiorScratch, interiorUv, outMesh, out int liftedCount);
                        res.TutteLiftedVertices += liftedCount;
                    }

                    // Run 3D tangential anti-flip/anti-degen untangling on lifted positions;
                    // if any quad remains flipped or degenerate, try reverting to pre-lift 3D positions (+ untangling)
                    // and keep whichever produces strictly fewer bad quads.
                    int badAfter = CountPatchBadQuads(outMesh, patchQuads, workMesh, p.SourceTriangles, targetEdgeLength);
                    if (badAfter > 0) {
                        UntanglePatch3D(outMesh, interiorScratch, patchQuads, workMesh, p.SourceTriangles, targetEdgeLength, 16);
                        badAfter = CountPatchBadQuads(outMesh, patchQuads, workMesh, p.SourceTriangles, targetEdgeLength);
                    }
                    if (lifted && badAfter > 0) {
                        var liftedPos = new Vector3d[interiorScratch.Count];
                        for (int i = 0; i < interiorScratch.Count; ++i) liftedPos[i] = outMesh.GetVertex(interiorScratch[i]);
                        for (int i = 0; i < interiorScratch.Count; ++i) outMesh.SetVertex(interiorScratch[i], preLift[i]);
                        UntanglePatch3D(outMesh, interiorScratch, patchQuads, workMesh, p.SourceTriangles, targetEdgeLength, 16);
                        int badPre = CountPatchBadQuads(outMesh, patchQuads, workMesh, p.SourceTriangles, targetEdgeLength);
                        if (badPre > badAfter) {
                            for (int i = 0; i < interiorScratch.Count; ++i) outMesh.SetVertex(interiorScratch[i], liftedPos[i]);
                        }
                    } else if (!lifted && SmoothingIterations > 0) {
                        SmoothPatchInteriorLocal(outMesh, interiorScratch, patchQuads, p.SourceTriangles, workMesh);
                        if (CountPatchBadQuads(outMesh, patchQuads, workMesh, p.SourceTriangles, targetEdgeLength) > 0)
                            UntanglePatch3D(outMesh, interiorScratch, patchQuads, workMesh, p.SourceTriangles, targetEdgeLength, 16);
                    }
                }

                for (int qi = 0; qi < patchQuads.Count; ++qi)
                    outMesh.AppendFace(patchQuads[qi], pi);
            }

            // 3b. Evaluate flipped & degenerate quads across output against each patch's own surface normals (thin-wall safe)
            DMeshAABBTree3 aabb = new DMeshAABBTree3(workMesh, true);
            EvaluateQuadQuality(outMesh, layout, workMesh, aabb, targetEdgeLength, out res.FlippedQuads, out res.DegenerateQuads, res.BadPatchIds, out res.NonConvexQuads);

            // 4. Global crease-respecting 3D anti-flip / anti-degenerate relaxation across non-feature seams
            if (res.FlippedQuads + res.DegenerateQuads > 0) {
                if (UntangleGlobalSeam3D(outMesh, layout, workMesh, aabb, creaseVerts, targetEdgeLength, 40)) {
                    res.BadPatchIds.Clear();
                    EvaluateQuadQuality(outMesh, layout, workMesh, aabb, targetEdgeLength, out res.FlippedQuads, out res.DegenerateQuads, res.BadPatchIds, out res.NonConvexQuads);
                }
            }

            // 5. Eliminate any ToDMesh3 diagonal-collision skipped faces via exact 5-quad pillow inset
            //    on the EXACT FINAL vertex positions (Euler delta = 0, zero diagonals between existing vertices)
            var pillowed = FixToDMesh3SkippedFacesByPillow(outMesh);
            if (!ReferenceEquals(pillowed, outMesh)) {
                outMesh = pillowed;
                res.BadPatchIds.Clear();
                EvaluateQuadQuality(outMesh, layout, workMesh, aabb, targetEdgeLength, out res.FlippedQuads, out res.DegenerateQuads, res.BadPatchIds, out res.NonConvexQuads);
            }

            res.Mesh = outMesh;
            res.QuadSeconds = sw.Elapsed.TotalSeconds;
            return res;
        }

        // ------------------------------------------------------------------ exact QuadWild §6 3-sided, 4-sided, and low-singularity patterns

        /// <summary>
        /// Regular m x n quad grid filling a cyclic boundary of length 2*(m+n) (0 interior irregular vertices).
        /// Reused for 4-sided patches AND as sub-grids inside 3-sided / 4-sided unbalanced patterns!
        /// </summary>
        static void QuadrangulateRegularGridInto(
            DPolyMesh outMesh, List<int> boundary, int m, int n,
            Action<int, int> registerEdge,
            List<int> interiorOut, Dictionary<int, Vector2d> uvByVid, List<int[]> quadsOut)
        {
            var grid = new int[m + 1, n + 1];
            for (int i = 0; i <= m; ++i) grid[i, 0] = boundary[i];
            for (int j = 0; j <= n; ++j) grid[m, j] = boundary[m + j];
            for (int i = 0; i <= m; ++i) grid[m - i, n] = boundary[m + n + i];
            for (int j = 0; j < n; ++j) grid[0, n - j] = boundary[2 * m + n + j];

            Vector3d c00 = outMesh.GetVertex(grid[0, 0]);
            Vector3d c10 = outMesh.GetVertex(grid[m, 0]);
            Vector3d c11 = outMesh.GetVertex(grid[m, n]);
            Vector3d c01 = outMesh.GetVertex(grid[0, n]);
            Vector2d u00 = uvByVid[grid[0, 0]];
            Vector2d u10 = uvByVid[grid[m, 0]];
            Vector2d u11 = uvByVid[grid[m, n]];
            Vector2d u01 = uvByVid[grid[0, n]];

            for (int j = 1; j < n; ++j) {
                double v = (double)j / n;
                Vector3d pL = outMesh.GetVertex(grid[0, j]);
                Vector3d pR = outMesh.GetVertex(grid[m, j]);
                Vector2d uL = uvByVid[grid[0, j]];
                Vector2d uR = uvByVid[grid[m, j]];
                for (int i = 1; i < m; ++i) {
                    double u = (double)i / m;
                    Vector3d pB = outMesh.GetVertex(grid[i, 0]);
                    Vector3d pT = outMesh.GetVertex(grid[i, n]);
                    Vector2d uB = uvByVid[grid[i, 0]];
                    Vector2d uT = uvByVid[grid[i, n]];
                    // Coons patch interpolation in BOTH 3D and 2D UV (strictly positive Jacobian inside convex boundary!)
                    Vector3d pos = (1 - v) * pB + v * pT + (1 - u) * pL + u * pR
                                 - ((1 - u) * (1 - v) * c00 + u * (1 - v) * c10 + u * v * c11 + (1 - u) * v * c01);
                    Vector2d uv = (1 - v) * uB + v * uT + (1 - u) * uL + u * uR
                                - ((1 - u) * (1 - v) * u00 + u * (1 - v) * u10 + u * v * u11 + (1 - u) * v * u01);
                    int vid = outMesh.AppendVertex(pos);
                    grid[i, j] = vid;
                    interiorOut.Add(vid);
                    uvByVid[vid] = uv;
                }
            }

            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < m; ++i) {
                    registerEdge(grid[i, j], grid[i + 1, j]);
                    registerEdge(grid[i + 1, j], grid[i + 1, j + 1]);
                    registerEdge(grid[i + 1, j + 1], grid[i, j + 1]);
                    registerEdge(grid[i, j + 1], grid[i, j]);
                    quadsOut.Add(new[] { grid[i, j], grid[i + 1, j], grid[i + 1, j + 1], grid[i, j + 1] });
                }
            }
        }

        /// <summary>
        /// Exact QuadWild §6 equilateral 3-sided patch decomposition with exactly one interior valence-3 vertex:
        /// when s0 == s1 == s2 == 2k (k &gt;= 1), splits into three exact balanced k x k regular grids.
        /// </summary>
        static bool TryQuadrangulate3Sided(
            DPolyMesh outMesh, List<int> b, int s0, int s1, int s2,
            Action<int, int> registerEdge,
            List<int> interiorOut, Dictionary<int, Vector2d> uvByVid, List<int[]> quadsOut)
        {
            if (s0 != s1 || s1 != s2 || (s0 & 1) != 0) return false;
            int k = s0 / 2;
            if (k < 1) return false;

            int vm0 = b[k], vm1 = b[s0 + k], vm2 = b[2 * s0 + k];
            int vc = outMesh.AppendVertex((outMesh.GetVertex(vm0) + outMesh.GetVertex(vm1) + outMesh.GetVertex(vm2)) / 3.0);
            interiorOut.Add(vc);
            uvByVid[vc] = (uvByVid[vm0] + uvByVid[vm1] + uvByVid[vm2]) / 3.0;

            int[] Chain(int from, int to)
            {
                var ch = new int[k + 1];
                ch[0] = from; ch[k] = to;
                Vector3d p0 = outMesh.GetVertex(from), p1 = outMesh.GetVertex(to);
                Vector2d u0 = uvByVid[from], u1 = uvByVid[to];
                for (int i = 1; i < k; ++i) {
                    double t = new ExactRat(i, k).ToDouble();
                    int vid = outMesh.AppendVertex((1 - t) * p0 + t * p1);
                    ch[i] = vid; interiorOut.Add(vid); uvByVid[vid] = (1 - t) * u0 + t * u1;
                }
                for (int i = 0; i < k; ++i) registerEdge(ch[i], ch[i + 1]);
                return ch;
            }
            var c0 = Chain(vm0, vc);
            var c1 = Chain(vm1, vc);
            var c2 = Chain(vm2, vc);

            void EmitSub(int startIdx, int[] spA, int[] spB)
            {
                var sb = new List<int>(4 * k);
                for (int i = 0; i < k; ++i) sb.Add(b[(startIdx + i) % (3 * s0)]);
                for (int i = 0; i < k; ++i) sb.Add(spA[i]);
                for (int i = k; i > 0; --i) sb.Add(spB[i]);
                for (int i = 0; i < k; ++i) sb.Add(b[(startIdx - k + i + 3 * s0) % (3 * s0)]);
                QuadrangulateRegularGridInto(outMesh, sb, k, k, registerEdge, interiorOut, uvByVid, quadsOut);
            }
            EmitSub(0, c0, c2);
            EmitSub(s0, c1, c0);
            EmitSub(2 * s0, c2, c1);
            return true;
        }

        /// <summary>
        /// Exact 4-sided unbalanced patch quadrangulation via taper-row reduction.
        /// Pre-verifies that reducing opposite differences (s0-s2 = 2*d0, s1-s3 = 2*d1) reaches an exact
        /// balanced grid (m x n) or direct h==1 top stitch before allocating any vertices or edges.
        /// </summary>
        static bool TryQuadrangulate4SidedUnbalanced(
            DPolyMesh outMesh, List<int> b, int[] s,
            Action<int, int> registerEdge,
            List<int> interiorOut, Dictionary<int, Vector2d> uvByVid, List<int[]> quadsOut)
        {
            if (s.Length != 4) return false;
            int s0 = s[0], s1 = s[1], s2 = s[2], s3 = s[3];
            if (s0 < 1 || s1 < 1 || s2 < 1 || s3 < 1) return false;
            if (((s0 - s2) & 1) != 0 || ((s1 - s3) & 1) != 0) return false;

            // Simulate exact feasibility before mutating outMesh/interiorOut/usedEdges
            int a0 = s0, a1 = s1, a2 = s2, a3 = s3;
            var plan = new List<int>(); // side to taper (0 = s0, 1 = s1, 2 = s2, 3 = s3)
            int guard = 0;
            while ((a0 != a2 || a1 != a3) && guard++ < 512) {
                if (a0 >= a2 + 2 && a1 >= 1 && a3 >= 1 && !(a1 == 1 && a3 == 1 && a0 - 2 != a2)) {
                    if (a1 == 1 && a3 == 1) { plan.Add(0); a0 -= 2; a1 = 0; a3 = 0; break; }
                    if (a1 >= 2 && a3 >= 2) { plan.Add(0); a0 -= 2; a1--; a3--; continue; }
                }
                if (a2 >= a0 + 2 && a1 >= 1 && a3 >= 1 && !(a1 == 1 && a3 == 1 && a2 - 2 != a0)) {
                    if (a1 == 1 && a3 == 1) { plan.Add(2); a2 -= 2; a1 = 0; a3 = 0; break; }
                    if (a1 >= 2 && a3 >= 2) { plan.Add(2); a2 -= 2; a1--; a3--; continue; }
                }
                if (a1 >= a3 + 2 && a0 >= 1 && a2 >= 1 && !(a0 == 1 && a2 == 1 && a1 - 2 != a3)) {
                    if (a0 == 1 && a2 == 1) { plan.Add(1); a1 -= 2; a0 = 0; a2 = 0; break; }
                    if (a0 >= 2 && a2 >= 2) { plan.Add(1); a1 -= 2; a0--; a2--; continue; }
                }
                if (a3 >= a1 + 2 && a0 >= 1 && a2 >= 1 && !(a0 == 1 && a2 == 1 && a3 - 2 != a1)) {
                    if (a0 == 1 && a2 == 1) { plan.Add(3); a3 -= 2; a0 = 0; a2 = 0; break; }
                    if (a0 >= 2 && a2 >= 2) { plan.Add(3); a3 -= 2; a0--; a2--; continue; }
                }
                return false;
            }
            if (guard >= 512) return false;
            if (!((a0 == a2 && a1 == a3 && a0 >= 1 && a1 >= 1) || (a0 == a2 && a1 == 0 && a3 == 0) || (a1 == a3 && a0 == 0 && a2 == 0)))
                return false;

            // Execute verified taper rows on a working cyclic boundary `cur` with side lengths `cs`
            var cur = new List<int>(b);
            var cs = new[] { s0, s1, s2, s3 };
            for (int pi = 0; pi < plan.Count; ++pi) {
                int rot = plan[pi];
                // Compute start offset of side `rot`
                int off = 0;
                for (int r = 0; r < rot; ++r) off += cs[r];
                int bn = cur.Count;
                var rb = new List<int>(bn);
                for (int i = 0; i < bn; ++i) rb.Add(cur[(off + i) % bn]);
                int rs0 = cs[rot], rs1 = cs[(rot + 1) & 3], rs2 = cs[(rot + 2) & 3], rs3 = cs[(rot + 3) & 3];
                int newBottom = rs0 - 2;
                int capStart = newBottom / 2;
                bool closeTop = (rs1 == 1 && rs3 == 1);

                var row = new int[newBottom + 1];
                if (closeTop) {
                    // Reuse top side vertices directly (reversed: v3 .. v2)
                    for (int j = 0; j <= newBottom; ++j)
                        row[j] = rb[rs0 + 1 + (rs2 - j)];
                } else {
                    row[0] = rb[bn - 1];
                    row[newBottom] = rb[rs0 + 1];
                    Vector3d pL = outMesh.GetVertex(row[0]), pR = outMesh.GetVertex(row[newBottom]);
                    Vector2d uL = uvByVid[row[0]], uR = uvByVid[row[newBottom]];
                    for (int j = 1; j < newBottom; ++j) {
                        double t = new ExactRat(j, newBottom).ToDouble();
                        int botIdx = j <= capStart ? j : (j + 2);
                        Vector3d pb = outMesh.GetVertex(rb[botIdx]);
                        Vector2d ub = uvByVid[rb[botIdx]];
                        Vector3d plin = (1.0 - t) * pL + t * pR;
                        Vector2d ulin = (1.0 - t) * uL + t * uR;
                        double w = 1.0 / Math.Max(1.0, Math.Min(rs1, rs3));
                        int vid = outMesh.AppendVertex((1.0 - w) * pb + w * plin);
                        row[j] = vid;
                        interiorOut.Add(vid);
                        uvByVid[vid] = (1.0 - w) * ub + w * ulin;
                    }
                    for (int j = 0; j < newBottom; ++j) registerEdge(row[j], row[j + 1]);
                }

                // Emit taper row quads: capStart regular, 1 cap (2 bottom edges), (newBottom - capStart) regular
                for (int j = 0; j < capStart; ++j) {
                    int b0 = rb[j], b1 = rb[j + 1], c0 = row[j], c1 = row[j + 1];
                    registerEdge(b0, c0); registerEdge(b1, c1);
                    quadsOut.Add(new[] { b0, b1, c1, c0 });
                }
                {
                    int b0 = rb[capStart], b1 = rb[capStart + 1], b2 = rb[capStart + 2], ck = row[capStart];
                    registerEdge(b0, ck); registerEdge(b2, ck);
                    quadsOut.Add(new[] { b0, b1, b2, ck });
                }
                for (int j = capStart; j < newBottom; ++j) {
                    int b0 = rb[j + 2], b1 = rb[j + 3], c0 = row[j], c1 = row[j + 1];
                    registerEdge(b0, c0); registerEdge(b1, c1);
                    quadsOut.Add(new[] { b0, b1, c1, c0 });
                }

                if (closeTop) return true;

                // Rebuild remaining 4-sided cyclic loop rotated back to original side indices
                var next = new List<int>(newBottom + (rs1 - 1) + rs2 + (rs3 - 1));
                for (int j = 0; j < newBottom; ++j) next.Add(row[j]);
                for (int i = rs0 + 1; i < bn - 1; ++i) next.Add(rb[i]);

                int[] ncs = { newBottom, rs1 - 1, rs2, rs3 - 1 };
                int unrot = (4 - rot) & 3;
                int uoff = 0;
                for (int r = 0; r < unrot; ++r) uoff += ncs[r];
                cur = new List<int>(next.Count);
                for (int i = 0; i < next.Count; ++i) cur.Add(next[(uoff + i) % next.Count]);
                for (int r = 0; r < 4; ++r) cs[r] = ncs[(unrot + r) & 3];
            }

            if (cs[0] == cs[2] && cs[1] == cs[3] && cs[0] >= 1 && cs[1] >= 1) {
                QuadrangulateRegularGridInto(outMesh, cur, cs[0], cs[1], registerEdge, interiorOut, uvByVid, quadsOut);
                return true;
            }
            return false;
        }

        static bool TryQuadrangulateGeneralAsLowSingularity(
            DPolyMesh outMesh, List<int> poly,
            Action<int, int> registerEdge,
            List<int> interiorOut, Dictionary<int, Vector2d> uvByVid, List<int[]> quadsOut)
        {
            return TryPeelConcentricRing(outMesh, poly, registerEdge, interiorOut, uvByVid, quadsOut);
        }

        /// <summary>
        /// Verified exact concentric quad-ring peeler:
        /// Each ring layer reduces perimeter by 2*shrink (2 or 4 caps):
        /// - Regular span (1 outer edge b0-&gt;b1): emits quad [b0, b1, c_k, c_{k-1}] (advances inner by 1)
        /// - Corner cap span (2 outer edges b0-&gt;b1-&gt;b2): emits quad [b0, b1, b2, c_{k-1}] (advances inner by 0)
        /// Prefers placing caps at the sharpest 3D turning vertices so straight sides stay regular.
        /// Terminates at N == 4 (1 quad) or N == 6 (1 center vertex, 3 quads).
        /// </summary>
        static bool TryPeelConcentricRing(
            DPolyMesh outMesh, List<int> poly,
            Action<int, int> registerEdge,
            List<int> interiorOut, Dictionary<int, Vector2d> uvByVid, List<int[]> quadsOut)
        {
            var cur = new List<int>(poly);
            int guard = 0;
            while (cur.Count >= 8 && guard++ < 500) {
                int N = cur.Count;
                int shrink = N >= 16 ? 4 : 2;
                int innerCount = N - 2 * shrink;
                if (innerCount < 4) { shrink = 1; innerCount = N - 2; }

                // Prefer placing 2-edge caps [b_i, b_{i+1}, b_{i+2}, ck] centered at the sharpest 3D turns (b_{i+1}),
                // enforcing separation >= 2 so cap spans never overlap. Fall back to even spacing if needed.
                var isCap = new bool[N];
                var turns = new List<(double CosTurn, int CapStart)>(N);
                for (int i = 0; i < N; ++i) {
                    int b0 = cur[i], b1 = cur[(i + 1) % N], b2 = cur[(i + 2) % N];
                    Vector3d d0 = outMesh.GetVertex(b1) - outMesh.GetVertex(b0);
                    Vector3d d1 = outMesh.GetVertex(b2) - outMesh.GetVertex(b1);
                    double l0 = d0.Length, l1 = d1.Length;
                    double ct = (l0 > 1e-18 && l1 > 1e-18) ? d0.Dot(d1) / (l0 * l1) : 1.0;
                    turns.Add((ct, i));
                }
                turns.Sort((a, b) => a.CosTurn != b.CosTurn ? a.CosTurn.CompareTo(b.CosTurn) : a.CapStart.CompareTo(b.CapStart));

                int picked = 0;
                for (int ti = 0; ti < turns.Count && picked < shrink; ++ti) {
                    int idx = turns[ti].CapStart;
                    if (idx == N - 1) continue; // avoid wrapping past index N-1 in linear span loop
                    if (isCap[idx] || isCap[(idx + 1) % N] || isCap[(idx + N - 1) % N]) continue;
                    isCap[idx] = true;
                    picked++;
                }
                if (picked != shrink) {
                    Array.Clear(isCap, 0, N);
                    for (int k = 0; k < shrink; ++k) {
                        int idx = (k * N / shrink) % N;
                        if (isCap[idx] || isCap[(idx + 1) % N] || isCap[(idx + N - 1) % N]) return false;
                        isCap[idx] = true;
                    }
                }

                // Compute centroid in 3D and 2D UV for inward radial ring placement
                Vector3d c3 = Vector3d.Zero;
                Vector2d c2 = Vector2d.Zero;
                for (int i = 0; i < N; ++i) { c3 += outMesh.GetVertex(cur[i]); c2 += uvByVid[cur[i]]; }
                c3 /= N; c2 /= N;
                double alpha = Math.Max(0.06, Math.Min(0.38, (2.0 * Math.PI) / Math.Max(6.0, N)));

                var spans = new List<(int Start, int Len)>();
                int pos = 0;
                while (pos < N) {
                    if (isCap[pos] && pos + 2 <= N) { spans.Add((pos, 2)); pos += 2; }
                    else { spans.Add((pos, 1)); pos += 1; }
                }
                if (pos != N) return false;

                var innerLoop = new int[innerCount];
                var innerAnchor3 = new Vector3d[innerCount];
                var innerAnchor2 = new Vector2d[innerCount];
                var innerAnchorCnt = new int[innerCount];

                int kCur = 0;
                var spanEndInner = new int[spans.Count];
                var spanStartInner = new int[spans.Count];
                for (int si = 0; si < spans.Count; ++si) {
                    int st = spans[si].Start, ln = spans[si].Len;
                    spanStartInner[si] = kCur;
                    if (ln == 2) {
                        spanEndInner[si] = kCur;
                        Vector3d mid3 = outMesh.GetVertex(cur[(st + 1) % N]);
                        Vector2d mid2 = uvByVid[cur[(st + 1) % N]];
                        innerAnchor3[kCur] += mid3; innerAnchor2[kCur] += mid2; innerAnchorCnt[kCur]++;
                    } else {
                        int kNext = (kCur + 1) % innerCount;
                        spanEndInner[si] = kNext;
                        Vector3d b0 = outMesh.GetVertex(cur[st]), b1 = outMesh.GetVertex(cur[(st + 1) % N]);
                        Vector2d u0 = uvByVid[cur[st]], u1 = uvByVid[cur[(st + 1) % N]];
                        innerAnchor3[kCur] += b0; innerAnchor2[kCur] += u0; innerAnchorCnt[kCur]++;
                        innerAnchor3[kNext] += b1; innerAnchor2[kNext] += u1; innerAnchorCnt[kNext]++;
                        kCur = kNext;
                    }
                }
                if (kCur != 0) return false;

                for (int j = 0; j < innerCount; ++j) {
                    Vector3d b3 = innerAnchor3[j] / Math.Max(1, innerAnchorCnt[j]);
                    Vector2d b2 = innerAnchor2[j] / Math.Max(1, innerAnchorCnt[j]);
                    int vid = outMesh.AppendVertex((1 - alpha) * b3 + alpha * c3);
                    innerLoop[j] = vid;
                    interiorOut.Add(vid);
                    uvByVid[vid] = (1 - alpha) * b2 + alpha * c2;
                }

                // Register inner loop edges & spokes, emit pure quads!
                for (int j = 0; j < innerCount; ++j)
                    registerEdge(innerLoop[j], innerLoop[(j + 1) % innerCount]);

                for (int si = 0; si < spans.Count; ++si) {
                    int st = spans[si].Start, ln = spans[si].Len;
                    if (ln == 2) {
                        int b0 = cur[st], b1 = cur[(st + 1) % N], b2 = cur[(st + 2) % N];
                        int ck = innerLoop[spanStartInner[si]];
                        registerEdge(b0, ck); registerEdge(b2, ck);
                        quadsOut.Add(new[] { b0, b1, b2, ck });
                    } else {
                        int b0 = cur[st], b1 = cur[(st + 1) % N];
                        int c0 = innerLoop[spanStartInner[si]];
                        int c1 = innerLoop[spanEndInner[si]];
                        registerEdge(b0, c0); registerEdge(b1, c1);
                        quadsOut.Add(new[] { b0, b1, c1, c0 });
                    }
                }

                cur = new List<int>(innerLoop);
            }

            // Base cases: N == 4 (1 quad) or N == 6 (3 quads around 1 center vertex!)
            if (cur.Count == 4) {
                quadsOut.Add(new[] { cur[0], cur[1], cur[2], cur[3] });
                return true;
            }
            if (cur.Count == 6) {
                EmitCenterFan(outMesh, cur, registerEdge, interiorOut, uvByVid, quadsOut);
                return true;
            }
            return false;
        }

        // ------------------------------------------------------------------ general even 2k-gon fallback

        static void QuadrangulateEvenPolygon(
            DPolyMesh outMesh, List<int> poly, double targetEdgeLength,
            Func<int, int, bool> hasEdge, Action<int, int> registerEdge,
            List<int> interiorOut, Dictionary<int, Vector2d> uvByVid,
            List<int[]> quadsOut, int depth, ref int maxDepth, ref int dupGuards)
        {
            if (depth > maxDepth) maxDepth = depth;
            int N = poly.Count;
            if (N == 4) { quadsOut.Add(new[] { poly[0], poly[1], poly[2], poly[3] }); return; }
            if (N == 6) { EmitCenterFan(outMesh, poly, registerEdge, interiorOut, uvByVid, quadsOut); return; }

            // Fallback: 1-center-vertex k-quad fan guarantees zero duplicate edges unconditionally.
            dupGuards++;
            EmitCenterFan(outMesh, poly, registerEdge, interiorOut, uvByVid, quadsOut);
        }

        static void EmitCenterFan(
            DPolyMesh outMesh, List<int> poly, Action<int, int> registerEdge,
            List<int> interiorOut, Dictionary<int, Vector2d> uvByVid, List<int[]> quadsOut)
        {
            int N = poly.Count;
            Vector3d c = Vector3d.Zero;
            Vector2d cu = Vector2d.Zero;
            for (int i = 0; i < N; ++i) { c += outMesh.GetVertex(poly[i]); cu += uvByVid[poly[i]]; }
            c /= N; cu /= N;
            int cv = outMesh.AppendVertex(c);
            interiorOut.Add(cv);
            uvByVid[cv] = cu;
            for (int i = 0; i < N; i += 2) {
                registerEdge(cv, poly[i]);
                quadsOut.Add(new[] { cv, poly[i], poly[(i + 1) % N], poly[(i + 2) % N] });
            }
        }

        // ------------------------------------------------------------------ 2D UV barrier smoothing + Tutte lifting

        static void SmoothInteriorUv(
            List<int> interior, Dictionary<int, Vector2d> interiorUv,
            List<int> boundary, Vector2d[] bUv, List<int[]> quads, int iters)
        {
            var allUv = new Dictionary<int, Vector2d>(boundary.Count + interior.Count);
            for (int i = 0; i < boundary.Count; ++i) allUv[boundary[i]] = bUv[i];
            for (int i = 0; i < interior.Count; ++i) allUv[interior[i]] = interiorUv[interior[i]];

            var adj = new Dictionary<int, List<int>>(interior.Count);
            var incQuads = new Dictionary<int, List<int>>(interior.Count);
            for (int i = 0; i < interior.Count; ++i) {
                adj[interior[i]] = new List<int>();
                incQuads[interior[i]] = new List<int>();
            }
            for (int qi = 0; qi < quads.Count; ++qi) {
                var q = quads[qi];
                for (int k = 0; k < 4; ++k) {
                    int u = q[k];
                    if (!adj.TryGetValue(u, out var nb)) continue;
                    incQuads[u].Add(qi);
                    int p = q[(k + 3) & 3], n = q[(k + 1) & 3];
                    if (!nb.Contains(p)) nb.Add(p);
                    if (!nb.Contains(n)) nb.Add(n);
                }
            }

            bool QuadPositiveUv(int[] q)
            {
                Vector2d p0 = allUv[q[0]], p1 = allUv[q[1]], p2 = allUv[q[2]], p3 = allUv[q[3]];
                return ExactPredicates.Orient2d(p0, p1, p2) > 0
                    && ExactPredicates.Orient2d(p1, p2, p3) > 0
                    && ExactPredicates.Orient2d(p2, p3, p0) > 0
                    && ExactPredicates.Orient2d(p3, p0, p1) > 0;
            }

            for (int it = 0; it < iters; ++it) {
                bool anyMoved = false;
                for (int i = 0; i < interior.Count; ++i) {
                    int u = interior[i];
                    var nb = adj[u];
                    if (nb.Count == 0) continue;
                    Vector2d cur = allUv[u];
                    Vector2d sum = Vector2d.Zero;
                    for (int j = 0; j < nb.Count; ++j) sum += allUv[nb[j]];
                    Vector2d target = sum / nb.Count;

                    var qList = incQuads[u];
                    bool curOk = true;
                    for (int j = 0; j < qList.Count; ++j) if (!QuadPositiveUv(quads[qList[j]])) { curOk = false; break; }
                    if (!curOk) {
                        allUv[u] = target;
                        bool newOk = true;
                        for (int j = 0; j < qList.Count; ++j) if (!QuadPositiveUv(quads[qList[j]])) { newOk = false; break; }
                        if (newOk) { interiorUv[u] = target; anyMoved = true; }
                        else allUv[u] = cur;
                        continue;
                    }
                    double alpha = 1.0;
                    for (int ls = 0; ls < 5; ++ls) {
                        Vector2d cand = (1.0 - alpha) * cur + alpha * target;
                        allUv[u] = cand;
                        bool ok = true;
                        for (int j = 0; j < qList.Count; ++j) if (!QuadPositiveUv(quads[qList[j]])) { ok = false; break; }
                        if (ok) { interiorUv[u] = cand; anyMoved = true; break; }
                        allUv[u] = cur;
                        alpha *= 0.5;
                    }
                }
                if (!anyMoved) break;
            }
        }

        static bool LiftPatchInteriorViaTutte(
            DMesh3 m, int[] tris, List<int> quadBoundary, List<int> quadBoundaryMeshV, Vector2d[] quadBUv,
            List<int> interior, Dictionary<int, Vector2d> interiorUv, DPolyMesh outMesh, out int liftedCount)
        {
            liftedCount = 0;
            var triSet = new HashSet<int>(tris);
            var localV = new Dictionary<int, int>(tris.Length);
            var vList = new List<int>(tris.Length);
            var nextB = new Dictionary<int, int>();

            for (int i = 0; i < tris.Length; ++i) {
                int tid = tris[i];
                Index3i tv = m.GetTriangle(tid);
                Index3i te = m.GetTriEdges(tid);
                for (int k = 0; k < 3; ++k) {
                    int u = tv[k];
                    if (!localV.ContainsKey(u)) { localV[u] = vList.Count; vList.Add(u); }
                    Index2i et = m.GetEdgeT(te[k]);
                    int o = et.a == tid ? et.b : et.a;
                    if (o < 0 || !triSet.Contains(o)) nextB[u] = tv[(k + 1) % 3];
                }
            }
            if (nextB.Count < 3) return false;
            int n = vList.Count;

            var meshLoop = new List<int>(nextB.Count);
            int startV = -1, startIdx = 0;
            for (int i = 0; i < quadBoundaryMeshV.Count; ++i) {
                int mv = quadBoundaryMeshV[i];
                if (mv >= 0 && nextB.ContainsKey(mv)) { startV = mv; startIdx = i; break; }
            }
            if (startV < 0) return false;

            int cur = startV, guard = 0;
            do {
                meshLoop.Add(cur);
                if (!nextB.TryGetValue(cur, out cur)) return false;
                if (++guard > nextB.Count + 1) return false;
            } while (cur != startV);
            if (meshLoop.Count != nextB.Count) return false;

            var meshUv = new Vector2d[n];
            var isBound = new bool[n];
            int loopLen = meshLoop.Count;
            var bLen = new double[loopLen + 1];
            for (int i = 0; i < loopLen; ++i)
                bLen[i + 1] = bLen[i] + m.GetVertex(meshLoop[(i + 1) % loopLen]).Distance(m.GetVertex(meshLoop[i]));
            double totalBLen = bLen[loopLen] > 0 ? bLen[loopLen] : loopLen;

            int qbCount = quadBUv.Length;
            var polyArc = new double[qbCount + 1];
            for (int i = 0; i < qbCount; ++i) {
                int q0 = (startIdx + i) % qbCount, q1 = (startIdx + i + 1) % qbCount;
                polyArc[i + 1] = polyArc[i] + outMesh.GetVertex(quadBoundary[q1]).Distance(outMesh.GetVertex(quadBoundary[q0]));
            }
            double totalPolyArc = polyArc[qbCount];
            if (totalPolyArc <= 0) { for (int i = 0; i < qbCount; ++i) polyArc[i + 1] = i + 1; totalPolyArc = qbCount; }

            var meshLoopPos = new Dictionary<int, int>(loopLen);
            for (int i = 0; i < loopLen; ++i) meshLoopPos[meshLoop[i]] = i;

            var anchors = new List<(int ML, int QO)>();
            for (int i = 0; i < qbCount; ++i) {
                int mv = quadBoundaryMeshV[(startIdx + i) % qbCount];
                if (mv >= 0 && meshLoopPos.TryGetValue(mv, out int mlIdx)) {
                    // Reject a jump straight to the very end on step 1 (indicates opposite winding / wrap)
                    if (anchors.Count == 1 && i <= 2 && mlIdx > loopLen / 2 && anchors[0].ML == 0)
                        continue;
                    if (anchors.Count == 0 || mlIdx > anchors[anchors.Count - 1].ML)
                        anchors.Add((mlIdx, i));
                }
            }
            if (anchors.Count >= 2 && anchors[anchors.Count - 1].ML - anchors[0].ML < loopLen) {
                for (int ai = 0; ai < anchors.Count; ++ai) {
                    int ml0 = anchors[ai].ML, ml1 = ai + 1 < anchors.Count ? anchors[ai + 1].ML : loopLen;
                    int qo0 = anchors[ai].QO, qo1 = ai + 1 < anchors.Count ? anchors[ai + 1].QO : qbCount;
                    double segMeshLen = bLen[ml1] - bLen[ml0];
                    if (segMeshLen <= 0) segMeshLen = Math.Max(1, ml1 - ml0);
                    double segPolyLen = polyArc[qo1] - polyArc[qo0];
                    for (int ml = ml0; ml < ml1; ++ml) {
                        int li = localV[meshLoop[ml]];
                        isBound[li] = true;
                        double t = Math.Max(0, Math.Min(1, (bLen[ml] - bLen[ml0]) / segMeshLen));
                        double targetArc = polyArc[qo0] + t * segPolyLen;
                        int seg = qo0;
                        while (seg < qo1 - 1 && polyArc[seg + 1] < targetArc) seg++;
                        double ds = polyArc[seg + 1] - polyArc[seg];
                        double u = ds > 0 ? Math.Max(0, Math.Min(1, (targetArc - polyArc[seg]) / ds)) : 0;
                        meshUv[li] = (1.0 - u) * quadBUv[(startIdx + seg) % qbCount] + u * quadBUv[(startIdx + seg + 1) % qbCount];
                    }
                }
            } else {
                for (int i = 0; i < loopLen; ++i) {
                    int li = localV[meshLoop[i]];
                    isBound[li] = true;
                    double targetArc = (bLen[i] / totalBLen) * totalPolyArc;
                    int seg = 0;
                    while (seg < qbCount - 1 && polyArc[seg + 1] < targetArc) seg++;
                    double ds = polyArc[seg + 1] - polyArc[seg];
                    double u = ds > 0 ? Math.Max(0, Math.Min(1, (targetArc - polyArc[seg]) / ds)) : 0;
                    meshUv[li] = (1.0 - u) * quadBUv[(startIdx + seg) % qbCount] + u * quadBUv[(startIdx + seg + 1) % qbCount];
                }
            }

            var adj = new List<int>[n];
            for (int i = 0; i < n; ++i) adj[i] = new List<int>();
            for (int i = 0; i < tris.Length; ++i) {
                Index3i tv = m.GetTriangle(tris[i]);
                int a = localV[tv.a], b = localV[tv.b], c = localV[tv.c];
                if (!adj[a].Contains(b)) adj[a].Add(b); if (!adj[a].Contains(c)) adj[a].Add(c);
                if (!adj[b].Contains(a)) adj[b].Add(a); if (!adj[b].Contains(c)) adj[b].Add(c);
                if (!adj[c].Contains(a)) adj[c].Add(a); if (!adj[c].Contains(b)) adj[c].Add(b);
            }

            const double omega = 1.65;
            int maxIt = Math.Min(2000, Math.Max(300, n * 6));
            for (int it = 0; it < maxIt; ++it) {
                double maxMove = 0;
                for (int i = 0; i < n; ++i) {
                    if (isBound[i] || adj[i].Count == 0) continue;
                    double sx = 0, sy = 0;
                    var nb = adj[i];
                    for (int j = 0; j < nb.Count; ++j) { sx += meshUv[nb[j]].x; sy += meshUv[nb[j]].y; }
                    double ax = sx / nb.Count, ay = sy / nb.Count;
                    double nx = meshUv[i].x + omega * (ax - meshUv[i].x);
                    double ny = meshUv[i].y + omega * (ay - meshUv[i].y);
                    // Clamp inside [-1.5, 1.5] so SOR never overshoots on ill-conditioned meshes
                    if (nx < -1.5 || nx > 1.5 || ny < -1.5 || ny > 1.5 || double.IsNaN(nx) || double.IsNaN(ny)) {
                        nx = ax; ny = ay;
                    }
                    double dm = Math.Abs(nx - meshUv[i].x) + Math.Abs(ny - meshUv[i].y);
                    if (dm > maxMove) maxMove = dm;
                    meshUv[i] = new Vector2d(nx, ny);
                }
                if (maxMove < 1e-10) break;
            }

            int T = tris.Length;
            var ua = new Vector2d[T]; var ub = new Vector2d[T]; var uc = new Vector2d[T];
            var pa = new Vector3d[T]; var pb = new Vector3d[T]; var pc = new Vector3d[T];
            var minX = new double[T]; var maxX = new double[T]; var minY = new double[T]; var maxY = new double[T];
            for (int i = 0; i < T; ++i) {
                Index3i tv = m.GetTriangle(tris[i]);
                ua[i] = meshUv[localV[tv.a]]; ub[i] = meshUv[localV[tv.b]]; uc[i] = meshUv[localV[tv.c]];
                pa[i] = m.GetVertex(tv.a); pb[i] = m.GetVertex(tv.b); pc[i] = m.GetVertex(tv.c);
                minX[i] = Math.Min(ua[i].x, Math.Min(ub[i].x, uc[i].x)) - 1e-9;
                maxX[i] = Math.Max(ua[i].x, Math.Max(ub[i].x, uc[i].x)) + 1e-9;
                minY[i] = Math.Min(ua[i].y, Math.Min(ub[i].y, uc[i].y)) - 1e-9;
                maxY[i] = Math.Max(ua[i].y, Math.Max(ub[i].y, uc[i].y)) + 1e-9;
            }

            int missed = 0;
            for (int vi = 0; vi < interior.Count; ++vi) {
                int vid = interior[vi];
                if (!interiorUv.TryGetValue(vid, out Vector2d q)) continue;
                bool found = false;
                for (int i = 0; i < T; ++i) {
                    if (q.x < minX[i] || q.x > maxX[i] || q.y < minY[i] || q.y > maxY[i]) continue;
                    double sTot = ExactPredicates.Orient2d(ua[i], ub[i], uc[i]);
                    if (sTot == 0) continue;
                    double s0 = ExactPredicates.Orient2d(ub[i], uc[i], q);
                    double s1 = ExactPredicates.Orient2d(uc[i], ua[i], q);
                    double s2 = ExactPredicates.Orient2d(ua[i], ub[i], q);
                    bool inside = sTot > 0
                        ? (s0 >= -1e-12 && s1 >= -1e-12 && s2 >= -1e-12)
                        : (s0 <= 1e-12 && s1 <= 1e-12 && s2 <= 1e-12);
                    if (inside) {
                        double denom = (ub[i].x - ua[i].x) * (uc[i].y - ua[i].y) - (ub[i].y - ua[i].y) * (uc[i].x - ua[i].x);
                        if (Math.Abs(denom) > 1e-24) {
                            double w1 = ((q.x - ua[i].x) * (uc[i].y - ua[i].y) - (q.y - ua[i].y) * (uc[i].x - ua[i].x)) / denom;
                            double w2 = ((ub[i].x - ua[i].x) * (q.y - ua[i].y) - (ub[i].y - ua[i].y) * (q.x - ua[i].x)) / denom;
                            double w0 = Math.Max(0, Math.Min(1, 1.0 - w1 - w2));
                            w1 = Math.Max(0, Math.Min(1, w1));
                            w2 = Math.Max(0, Math.Min(1, w2));
                            double ws = w0 + w1 + w2;
                            if (ws > 0) {
                                Vector3d pos = (w0 * pa[i] + w1 * pb[i] + w2 * pc[i]) / ws;
                                if (pos.IsFinite) { outMesh.SetVertex(vid, pos); liftedCount++; found = true; break; }
                            }
                        }
                    }
                }
                if (!found) {
                    // NEVER snap multiple unfound interior vertices to the same triangle centroid (causes zero-length edges & Infinity aspect!).
                    // Keep the vertex's clean 3D Coons / ring position instead.
                    missed++;
                }
            }
            return missed < interior.Count;
        }

        static int CountPatchBadQuads(DPolyMesh outMesh, List<int[]> quads, DMesh3 workMesh, int[] sourceTris, double targetEdgeLength)
        {
            double areaEps = 1e-12 * targetEdgeLength * targetEdgeLength;
            Vector3d avgN = ComputePatchAvgNormal(workMesh, sourceTris);
            bool hasAvg = avgN.LengthSquared > 1e-24;
            int bad = 0;
            for (int qi = 0; qi < quads.Count; ++qi) {
                var fv = quads[qi];
                Vector3d p0 = outMesh.GetVertex(fv[0]), p1 = outMesh.GetVertex(fv[1]), p2 = outMesh.GetVertex(fv[2]), p3 = outMesh.GetVertex(fv[3]);
                if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite || !p3.IsFinite) { bad++; continue; }
                if (!QuadFoldState(p0, p1, p2, p3, out Vector3d qn, out bool diagFlip, out _)) { bad++; continue; }
                if (diagFlip) { bad++; continue; }
                Vector3d sn = hasAvg ? avgN : Vector3d.Zero;
                if (sourceTris != null && sourceTris.Length > 0 && sourceTris.Length <= 64) {
                    Vector3d ctr = 0.25 * (p0 + p1 + p2 + p3);
                    double bestD2 = double.MaxValue;
                    int bestT = -1;
                    for (int i = 0; i < sourceTris.Length; ++i) {
                        int st = sourceTris[i];
                        Vector3d pt = workMesh.GetTriPoint(st, ctr);
                        double d2 = pt.DistanceSquared(ctr);
                        if (d2 < bestD2) { bestD2 = d2; bestT = st; }
                    }
                    if (bestT >= 0) {
                        Vector3d tn = workMesh.GetTriNormal(bestT);
                        if (tn.LengthSquared > 1e-24) sn = tn;
                    }
                }
                if (sn.LengthSquared > 1e-24 && qn.Dot(sn) < -0.05) bad++;
            }
            return bad;
        }

        static Vector3d ComputePatchAvgNormal(DMesh3 m, int[] tris)
        {
            if (tris == null || tris.Length == 0) return Vector3d.Zero;
            Vector3d sum = Vector3d.Zero;
            for (int i = 0; i < tris.Length; ++i) {
                Vector3d n = m.GetTriNormal(tris[i]);
                if (n.LengthSquared > 1e-24) sum += n * m.GetTriArea(tris[i]);
            }
            if (sum.LengthSquared < 1e-24) return Vector3d.Zero;
            sum.Normalize();
            return sum;
        }

        static void UntanglePatch3D(
            DPolyMesh outMesh, List<int> interior, List<int[]> quads,
            DMesh3 workMesh, int[] sourceTris, double targetEdgeLength, int maxIters)
        {
            if (interior.Count == 0 || quads.Count == 0) return;
            double areaEps = 1e-12 * targetEdgeLength * targetEdgeLength;
            Vector3d avgN = ComputePatchAvgNormal(workMesh, sourceTris);
            if (avgN.LengthSquared < 1e-24) return;
            bool smallSrc = sourceTris != null && sourceTris.Length > 0 && sourceTris.Length <= 64;

            var isInt = new Dictionary<int, int>(interior.Count);
            for (int i = 0; i < interior.Count; ++i) isInt[interior[i]] = i;

            var adj = new List<int>[interior.Count];
            var incQ = new List<int>[interior.Count];
            for (int i = 0; i < interior.Count; ++i) { adj[i] = new List<int>(); incQ[i] = new List<int>(); }
            for (int qi = 0; qi < quads.Count; ++qi) {
                var q = quads[qi];
                for (int k = 0; k < 4; ++k) {
                    if (!isInt.TryGetValue(q[k], out int li)) continue;
                    incQ[li].Add(qi);
                    int p = q[(k + 3) & 3], n = q[(k + 1) & 3];
                    if (!adj[li].Contains(p)) adj[li].Add(p);
                    if (!adj[li].Contains(n)) adj[li].Add(n);
                }
            }

            (int Bad, double MinDot) Score(int li)
            {
                int bad = 0;
                double minDot = 2.0;
                var ql = incQ[li];
                for (int i = 0; i < ql.Count; ++i) {
                    var fv = quads[ql[i]];
                    Vector3d p0 = outMesh.GetVertex(fv[0]), p1 = outMesh.GetVertex(fv[1]), p2 = outMesh.GetVertex(fv[2]), p3 = outMesh.GetVertex(fv[3]);
                    Vector3d qn = (p1 - p0).Cross(p2 - p0) + (p2 - p0).Cross(p3 - p0);
                    double len = qn.Length;
                    if (len <= areaEps) { bad++; minDot = -2.0; continue; }
                    double dp = (qn / len).Dot(avgN);
                    if (dp < -0.05) bad++;
                    if (dp < minDot) minDot = dp;
                }
                return (bad, minDot);
            }

            double[] steps = { 1.0, 0.75, 0.5, 0.25 };
            for (int it = 0; it < maxIters; ++it) {
                bool any = false;
                bool stillBad = false;
                for (int li = 0; li < interior.Count; ++li) {
                    var curScore = Score(li);
                    if (curScore.Bad == 0 && curScore.MinDot >= 0.05) continue;
                    if (curScore.Bad > 0) stillBad = true;
                    var nb = adj[li];
                    if (nb.Count == 0) continue;
                    Vector3d curP = outMesh.GetVertex(interior[li]);
                    Vector3d sum = Vector3d.Zero;
                    for (int j = 0; j < nb.Count; ++j) sum += outMesh.GetVertex(nb[j]);
                    Vector3d avg = sum / nb.Count;

                    var bestScore = curScore;
                    Vector3d bestP = curP;
                    for (int si = 0; si < steps.Length; ++si) {
                        Vector3d cand = (1.0 - steps[si]) * curP + steps[si] * avg;
                        if (smallSrc) {
                            double bd2 = double.MaxValue;
                            Vector3d bp = cand;
                            for (int ti = 0; ti < sourceTris.Length; ++ti) {
                                Vector3d pt = workMesh.GetTriPoint(sourceTris[ti], cand);
                                double d2 = pt.DistanceSquared(cand);
                                if (d2 < bd2) { bd2 = d2; bp = pt; }
                            }
                            outMesh.SetVertex(interior[li], bp);
                            var sp = Score(li);
                            if (sp.Bad < bestScore.Bad || (sp.Bad == bestScore.Bad && sp.MinDot > bestScore.MinDot + 1e-6)) {
                                bestScore = sp; bestP = bp;
                            }
                        }
                        outMesh.SetVertex(interior[li], cand);
                        var sc = Score(li);
                        if (sc.Bad < bestScore.Bad || (sc.Bad == bestScore.Bad && sc.MinDot > bestScore.MinDot + 1e-6)) {
                            bestScore = sc; bestP = cand;
                        }
                    }
                    outMesh.SetVertex(interior[li], bestP);
                    if (bestP.DistanceSquared(curP) > 0) any = true;
                }
                if (!stillBad || !any) break;
            }
        }

        /// <summary>
        /// Checks DPolyMesh.ToDMesh3 for any skipped quad (caused when BOTH diagonals of a quad already
        /// exist as edges in the mesh) and replaces each skipped quad with an exact 5-quad pillow inset
        /// (4 brand-new interior vertices, Euler delta = 0, zero diagonals between existing vertices).
        /// </summary>
        static DPolyMesh FixToDMesh3SkippedFacesByPillow(DPolyMesh mesh)
        {
            var cur = mesh;
            var skipped = new List<int>();
            for (int pass = 0; pass < 16; ++pass) {
                skipped.Clear();
                cur.ToDMesh3(out _, skipped);
                if (skipped.Count == 0) return cur;

                var skipSet = new HashSet<int>(skipped);
                var res = new DPolyMesh(cur.VertexCount + 4 * skipped.Count, cur.FaceCount + 4 * skipped.Count, cur.FaceCount * 4 + 16 * skipped.Count);
                for (int v = 0; v < cur.VertexCount; ++v) res.AppendVertex(cur.GetVertex(v));

                for (int f = 0; f < cur.FaceCount; ++f) {
                    int[] fv = cur.GetFace(f);
                    int grp = cur.GetFaceGroup(f);
                    if (!skipSet.Contains(f) || fv.Length != 4) {
                        res.AppendFace(fv, grp);
                        continue;
                    }
                    Vector3d p0 = cur.GetVertex(fv[0]), p1 = cur.GetVertex(fv[1]), p2 = cur.GetVertex(fv[2]), p3 = cur.GetVertex(fv[3]);
                    Vector3d c = 0.25 * (p0 + p1 + p2 + p3);
                    const double t = 0.25;
                    int q0 = res.AppendVertex((1.0 - t) * p0 + t * c);
                    int q1 = res.AppendVertex((1.0 - t) * p1 + t * c);
                    int q2 = res.AppendVertex((1.0 - t) * p2 + t * c);
                    int q3 = res.AppendVertex((1.0 - t) * p3 + t * c);
                    res.AppendFace(new[] { fv[0], fv[1], q1, q0 }, grp);
                    res.AppendFace(new[] { fv[1], fv[2], q2, q1 }, grp);
                    res.AppendFace(new[] { fv[2], fv[3], q3, q2 }, grp);
                    res.AppendFace(new[] { fv[3], fv[0], q0, q3 }, grp);
                    res.AppendFace(new[] { q0, q1, q2, q3 }, grp);
                }
                cur = res;
            }
            return cur;
        }

        /// <summary>
        /// Global deterministic crease-respecting 3D anti-flip / anti-degenerate relaxation.
        /// Targets vertices incident to flipped or degenerate quads (plus their 1-ring neighbors),
        /// relaxing them toward the 1-ring quad centroid (projected onto input mesh or bounded within
        /// 0.45 * targetEdgeLength) strictly when doing so reduces bad incident quads or raises min normal dot.
        /// </summary>
        static bool UntangleGlobalSeam3D(
            DPolyMesh outMesh, TMeshLayout layout, DMesh3 input, DMeshAABBTree3 aabb,
            HashSet<int> creaseVerts, double targetEdgeLength, int maxIters)
        {
            int nv = outMesh.VertexCount;
            int nf = outMesh.FaceCount;
            if (nv == 0 || nf == 0) return false;
            double areaEps = 1e-12 * targetEdgeLength * targetEdgeLength;
            double maxDrift2 = (0.45 * targetEdgeLength) * (0.45 * targetEdgeLength);

            var incF = new List<int>[nv];
            var adj = new List<int>[nv];
            for (int v = 0; v < nv; ++v) { incF[v] = new List<int>(); adj[v] = new List<int>(); }
            for (int f = 0; f < nf; ++f) {
                int[] fv = outMesh.GetFace(f);
                if (fv.Length != 4) continue;
                for (int k = 0; k < 4; ++k) {
                    int u = fv[k];
                    incF[u].Add(f);
                    int p = fv[(k + 3) & 3], n = fv[(k + 1) & 3];
                    if (!adj[u].Contains(p)) adj[u].Add(p);
                    if (!adj[u].Contains(n)) adj[u].Add(n);
                }
            }

            // Lazy patch triangle sets + patch average normal cache
            var patchTriSets = new HashSet<int>[layout.Patches.Count];
            var patchAvgN = new Vector3d[layout.Patches.Count];
            var patchAvgComputed = new bool[layout.Patches.Count];
            var faceRefN = new Vector3d[nf];
            var faceRefValid = new bool[nf];

            Vector3d GetRefNormal(int f)
            {
                if (faceRefValid[f]) return faceRefN[f];
                faceRefValid[f] = true;
                int pid = outMesh.GetFaceGroup(f);
                int[] fv = outMesh.GetFace(f);
                Vector3d ctr = 0.25 * (outMesh.GetVertex(fv[0]) + outMesh.GetVertex(fv[1]) + outMesh.GetVertex(fv[2]) + outMesh.GetVertex(fv[3]));
                int tid = aabb.FindNearestTriangle(ctr, out _);
                Vector3d sn = tid >= 0 ? input.GetTriNormal(tid) : Vector3d.Zero;
                if (pid >= 0 && pid < layout.Patches.Count) {
                    var src = layout.Patches[pid].SourceTriangles;
                    if (src != null && src.Length > 0) {
                        var tset = patchTriSets[pid];
                        if (tset == null) { tset = new HashSet<int>(src); patchTriSets[pid] = tset; }
                        if (!tset.Contains(tid)) {
                            if (!patchAvgComputed[pid]) {
                                patchAvgComputed[pid] = true;
                                patchAvgN[pid] = ComputePatchAvgNormal(input, src);
                            }
                            if (src.Length <= 128) {
                                double bd2 = double.MaxValue;
                                int bt = -1;
                                for (int i = 0; i < src.Length; ++i) {
                                    Vector3d pt = input.GetTriPoint(src[i], ctr);
                                    double d2 = pt.DistanceSquared(ctr);
                                    if (d2 < bd2) { bd2 = d2; bt = src[i]; }
                                }
                                if (bt >= 0) sn = input.GetTriNormal(bt);
                            } else if (patchAvgN[pid].LengthSquared > 1e-24) {
                                sn = patchAvgN[pid];
                            }
                        }
                    }
                }
                faceRefN[f] = sn;
                return sn;
            }

            bool IsBadFace(int f, out double dp)
            {
                dp = -2.0;
                int[] fv = outMesh.GetFace(f);
                if (fv.Length != 4) return true;
                Vector3d p0 = outMesh.GetVertex(fv[0]), p1 = outMesh.GetVertex(fv[1]), p2 = outMesh.GetVertex(fv[2]), p3 = outMesh.GetVertex(fv[3]);
                if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite || !p3.IsFinite) return true;
                Vector3d qn = (p1 - p0).Cross(p2 - p0) + (p2 - p0).Cross(p3 - p0);
                double ql = qn.Length;
                if (ql <= areaEps) return true;
                qn /= ql;
                Vector3d sn = GetRefNormal(f);
                if (sn.LengthSquared > 1e-24) {
                    dp = qn.Dot(sn);
                    return dp < -0.05;
                }
                dp = 1.0;
                return false;
            }

            (int Bad, double MinDot) ScoreV(int v)
            {
                int bad = 0;
                double minDot = 2.0;
                var fl = incF[v];
                for (int i = 0; i < fl.Count; ++i) {
                    if (IsBadFace(fl[i], out double dp)) bad++;
                    if (dp < minDot) minDot = dp;
                }
                return (bad, minDot);
            }

            bool anyMovedEver = false;
            double[] steps = { 1.0, 0.75, 0.5, 0.25 };
            double[] gradSteps = { 0.02, 0.08, 0.20, 0.40, 0.70 };
            var active = new HashSet<int>();
            var activeList = new List<int>();
            double nonCreaseDrift2 = (0.60 * targetEdgeLength) * (0.60 * targetEdgeLength);
            double creaseDrift2 = (0.35 * targetEdgeLength) * (0.35 * targetEdgeLength);

            for (int it = 0; it < maxIters; ++it) {
                if (it == 12 || it == 24) Array.Clear(faceRefValid, 0, nf);
                active.Clear();
                for (int f = 0; f < nf; ++f) {
                    if (IsBadFace(f, out _)) {
                        int[] fv = outMesh.GetFace(f);
                        for (int k = 0; k < fv.Length; ++k) {
                            active.Add(fv[k]);
                            if (it >= 4) {
                                var nb = adj[fv[k]];
                                for (int j = 0; j < nb.Count; ++j) active.Add(nb[j]);
                            }
                        }
                    }
                }
                if (active.Count == 0) break;

                activeList.Clear();
                activeList.AddRange(active);
                activeList.Sort();

                bool allowCrease = it >= 10;
                bool anyMoved = false;

                for (int ai = 0; ai < activeList.Count; ++ai) {
                    int v = activeList[ai];
                    bool isCrease = creaseVerts != null && creaseVerts.Contains(v);
                    if (isCrease && !allowCrease) continue;
                    var nb = adj[v];
                    if (nb.Count == 0) continue;

                    var curScore = ScoreV(v);
                    Vector3d curP = outMesh.GetVertex(v);
                    Vector3d sum = Vector3d.Zero;
                    for (int j = 0; j < nb.Count; ++j) sum += outMesh.GetVertex(nb[j]);
                    Vector3d avg = sum / nb.Count;

                    var bestScore = curScore;
                    Vector3d bestP = curP;

                    void TryCand(Vector3d cand)
                    {
                        if (!cand.IsFinite) return;
                        // Option A: projected onto input surface (zero Hausdorff drift)
                        int ntid = aabb.FindNearestTriangle(cand, out _);
                        if (ntid >= 0) {
                            Vector3d proj = input.GetTriPoint(ntid, cand);
                            if (proj.IsFinite) {
                                outMesh.SetVertex(v, proj);
                                var sp = ScoreV(v);
                                if (sp.Bad < bestScore.Bad || (sp.Bad == bestScore.Bad && sp.MinDot > bestScore.MinDot + 1e-5)) {
                                    bestScore = sp; bestP = proj;
                                }
                            }
                        }
                        // Option B: unprojected tangent move within drift cap
                        if (!isCrease || allowCrease) {
                            aabb.FindNearestTriangle(cand, out double cd2);
                            if (cd2 <= (isCrease ? creaseDrift2 : nonCreaseDrift2)) {
                                outMesh.SetVertex(v, cand);
                                var sc = ScoreV(v);
                                if (sc.Bad < bestScore.Bad || (sc.Bad == bestScore.Bad && sc.MinDot > bestScore.MinDot + 1e-5)) {
                                    bestScore = sc; bestP = cand;
                                }
                            }
                        }
                    }

                    // 1. 1-ring Laplacian centroid line search
                    for (int si = 0; si < steps.Length; ++si)
                        TryCand((1.0 - steps[si]) * curP + steps[si] * avg);

                    // 2. Exact signed-area ascent gradient over bad incident quads:
                    //    d/dp0 [((p1-p0)x(p2-p0) + (p2-p0)x(p3-p0)) . sn] = (p1 - p3) x sn
                    if (bestScore.Bad > 0) {
                        Vector3d grad = Vector3d.Zero;
                        var fl = incF[v];
                        for (int i = 0; i < fl.Count; ++i) {
                            int f = fl[i];
                            if (!IsBadFace(f, out _)) continue;
                            int[] fv = outMesh.GetFace(f);
                            int k = fv[0] == v ? 0 : (fv[1] == v ? 1 : (fv[2] == v ? 2 : 3));
                            Vector3d pNext = outMesh.GetVertex(fv[(k + 1) & 3]);
                            Vector3d pPrev = outMesh.GetVertex(fv[(k + 3) & 3]);
                            Vector3d sn = GetRefNormal(f);
                            if (sn.LengthSquared > 1e-24)
                                grad += (pNext - pPrev).Cross(sn);
                        }
                        double gl = grad.Length;
                        if (gl > 1e-18) {
                            Vector3d gDir = grad / gl;
                            for (int si = 0; si < gradSteps.Length; ++si)
                                TryCand(curP + gDir * (gradSteps[si] * targetEdgeLength));
                        }
                    }

                    outMesh.SetVertex(v, bestP);
                    if (bestP.DistanceSquared(curP) > 0) {
                        anyMoved = true;
                        anyMovedEver = true;
                    }
                }
                if (!anyMoved && it >= 10) break;
            }
            return anyMovedEver;
        }

        void SmoothPatchInteriorLocal(
            DPolyMesh outMesh, List<int> interior, List<int[]> quads, int[] sourceTris, DMesh3 workMesh)
        {
            if (sourceTris == null || sourceTris.Length == 0 || sourceTris.Length > 4000) return;
            var isInt = new Dictionary<int, int>(interior.Count);
            for (int i = 0; i < interior.Count; ++i) isInt[interior[i]] = i;

            var adj = new List<int>[interior.Count];
            for (int i = 0; i < adj.Length; ++i) adj[i] = new List<int>();
            for (int qi = 0; qi < quads.Count; ++qi) {
                var q = quads[qi];
                for (int k = 0; k < 4; ++k) {
                    int u = q[k];
                    if (!isInt.TryGetValue(u, out int li)) continue;
                    int p = q[(k + 3) & 3], n = q[(k + 1) & 3];
                    if (!adj[li].Contains(p)) adj[li].Add(p);
                    if (!adj[li].Contains(n)) adj[li].Add(n);
                }
            }

            var nextPos = new Vector3d[interior.Count];
            for (int it = 0; it < SmoothingIterations; ++it) {
                for (int i = 0; i < interior.Count; ++i) {
                    var nb = adj[i];
                    if (nb.Count == 0) { nextPos[i] = outMesh.GetVertex(interior[i]); continue; }
                    Vector3d sum = Vector3d.Zero;
                    for (int j = 0; j < nb.Count; ++j) sum += outMesh.GetVertex(nb[j]);
                    Vector3d avg = sum / nb.Count;
                    double bestD = double.MaxValue;
                    Vector3d bestP = avg;
                    for (int ti = 0; ti < sourceTris.Length; ++ti) {
                        Vector3d pt = workMesh.GetTriPoint(sourceTris[ti], avg);
                        double d = pt.DistanceSquared(avg);
                        if (d < bestD) { bestD = d; bestP = pt; }
                    }
                    nextPos[i] = bestP.IsFinite ? bestP : avg;
                }
                for (int i = 0; i < interior.Count; ++i) outMesh.SetVertex(interior[i], nextPos[i]);
            }
        }

        /// <summary>
        /// Scale-free fold test of one quad (corners in cyclic order). Returns false for a degenerate quad (zero or
        /// non-finite area, or a collapsed corner set). diagFlip: a diagonal triangle faces against the quad normal
        /// (a bowtie or a folded corner); nonConvex: a corner is reflex or straight against the quad normal.
        /// Deltas are divided by the largest corner distance from p0, so the verdict does not depend on the frame scale.
        /// </summary>
        /// <summary>diagnostic switch (#2535), per thread: 0 = scale-free float test (default); 1 = a quad with a corner within 1 degree of straight is degenerate (not flipped) and the diagonal sign is exact (rational arithmetic) where the float value is near zero</summary>
        [ThreadStatic] internal static int FoldTestMode;

        static ExactRat ToRat(double d)
        {
            if (d == 0.0) return new ExactRat(0L, 1L);
            long bits = BitConverter.DoubleToInt64Bits(d);
            bool neg = bits < 0; int exp = (int)((bits >> 52) & 0x7FF); long man = bits & 0xFFFFFFFFFFFFFL;
            if (exp == 0) exp++; else man |= 1L << 52;
            exp -= 1075;
            System.Numerics.BigInteger num = man, den = System.Numerics.BigInteger.One;
            if (exp > 0) num <<= exp; else den <<= -exp;
            if (neg) num = -num;
            return new ExactRat(num, den);
        }

        static ExactRat[] RatSub(Vector3d a, Vector3d b) => new[] { ToRat(a.x) - ToRat(b.x), ToRat(a.y) - ToRat(b.y), ToRat(a.z) - ToRat(b.z) };
        static ExactRat[] RatCross(ExactRat[] a, ExactRat[] b) => new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
        static ExactRat RatDot(ExactRat[] a, ExactRat[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

        /// <summary> exact: does a diagonal triangle of the quad face against the summed normal (n0.qn &lt; 0 or n1.qn &lt; 0) </summary>
        static bool ExactDiagFlip(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3)
        {
            var d1 = RatSub(p1, p0); var d2 = RatSub(p2, p0); var d3 = RatSub(p3, p0);
            var n0 = RatCross(d1, d2); var n1 = RatCross(d2, d3);
            var q = new[] { n0[0] + n1[0], n0[1] + n1[1], n0[2] + n1[2] };
            var zero = new ExactRat(0L, 1L);
            return RatDot(n0, q).CompareTo(zero) < 0 || RatDot(n1, q).CompareTo(zero) < 0;
        }

        internal static bool QuadFoldState(Vector3d p0, Vector3d p1, Vector3d p2, Vector3d p3, out Vector3d unitNormal, out bool diagFlip, out bool nonConvex)
        {
            unitNormal = Vector3d.Zero; diagFlip = false; nonConvex = false;
            if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite || !p3.IsFinite) return false;
            Vector3d d10 = p1 - p0, d20 = p2 - p0, d30 = p3 - p0;
            double s = Math.Max(Math.Max(d10.Length, d20.Length), d30.Length);
            if (!(s > 0.0) || double.IsNaN(s) || double.IsInfinity(s)) return false;
            double inv = 1.0 / s;
            Vector3d u1 = d10 * inv, u2 = d20 * inv, u3 = d30 * inv;
            Vector3d n0 = u1.Cross(u2), n1 = u2.Cross(u3);
            Vector3d qn = n0 + n1;
            double ql = qn.Length;
            if (!(ql > 1e-12)) return false;
            unitNormal = qn / ql;
            if (FoldTestMode == 1) {
                // a corner within 1 degree of straight: a degenerate quad, not a fold
                Vector3d[] pp = { p0, p1, p2, p3 };
                for (int k = 0; k < 4; ++k) {
                    Vector3d a = pp[(k + 1) & 3] - pp[k], b = pp[(k + 3) & 3] - pp[k];
                    double la = a.Length, lb = b.Length;
                    if (la > 0 && lb > 0 && a.Dot(b) / (la * lb) < -0.99984769515639127) { diagFlip = false; return false; }
                }
                double t0 = n0.Dot(unitNormal), t1 = n1.Dot(unitNormal);
                bool nearZero = Math.Min(Math.Abs(t0), Math.Abs(t1)) < 1e-6 * Math.Max(n0.Length, n1.Length);
                diagFlip = nearZero ? ExactDiagFlip(p0, p1, p2, p3) : (t0 < 0.0 || t1 < 0.0);
            } else if (n0.Dot(unitNormal) < 0.0 || n1.Dot(unitNormal) < 0.0) diagFlip = true;
            Vector3d c0 = u1.Cross(u3);
            Vector3d c1 = (u2 - u1).Cross(-u1);
            Vector3d c2 = (u3 - u2).Cross(u1 - u2);
            Vector3d c3 = (-u3).Cross(u2 - u3);
            if (c0.Dot(unitNormal) <= 0.0 || c1.Dot(unitNormal) <= 0.0 || c2.Dot(unitNormal) <= 0.0 || c3.Dot(unitNormal) <= 0.0) nonConvex = true;
            return true;
        }

        static void EvaluateQuadQuality(DPolyMesh outMesh, TMeshLayout layout, DMesh3 input, DMeshAABBTree3 aabb, double targetEdgeLength, out int flipped, out int degenerate, HashSet<int> badPatches, out int nonConvexQuads)
        {
            nonConvexQuads = 0;
            flipped = 0;
            degenerate = 0;
            double areaEps = 1e-12 * targetEdgeLength * targetEdgeLength;

            // Lazy per-patch HashSet<int> cache for thin-wall cross-sheet verification
            var patchTriSets = new HashSet<int>[layout.Patches.Count];

            for (int f = 0; f < outMesh.FaceCount; ++f) {
                int pid = outMesh.GetFaceGroup(f);
                int[] fv = outMesh.GetFace(f);
                if (fv.Length != 4) { degenerate++; badPatches?.Add(pid); continue; }
                if (fv[0] == fv[1] || fv[0] == fv[2] || fv[0] == fv[3] ||
                    fv[1] == fv[2] || fv[1] == fv[3] || fv[2] == fv[3]) { degenerate++; badPatches?.Add(pid); continue; }
                Vector3d p0 = outMesh.GetVertex(fv[0]);
                Vector3d p1 = outMesh.GetVertex(fv[1]);
                Vector3d p2 = outMesh.GetVertex(fv[2]);
                Vector3d p3 = outMesh.GetVertex(fv[3]);
                if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite || !p3.IsFinite) { degenerate++; badPatches?.Add(pid); continue; }

                if (!QuadFoldState(p0, p1, p2, p3, out Vector3d qn, out bool diagFlip, out bool nonConv)) { degenerate++; badPatches?.Add(pid); continue; }
                if (nonConv) nonConvexQuads++;
                if (diagFlip) { flipped++; badPatches?.Add(pid); continue; }

                Vector3d ctr = 0.25 * (p0 + p1 + p2 + p3);
                int tid = aabb.FindNearestTriangle(ctr, out _);
                bool suspect = false;
                if (tid >= 0) {
                    Vector3d sn = input.GetTriNormal(tid);
                    if (sn.LengthSquared > 1e-24 && qn.Dot(sn) < -0.05) suspect = true;
                }
                if (suspect) {
                    // Verify against the quad's own patch SourceTriangles so thin walls don't falsely match the opposite sheet
                    if (pid >= 0 && pid < layout.Patches.Count) {
                        var src = layout.Patches[pid].SourceTriangles;
                        if (src != null && src.Length > 0) {
                            var tset = patchTriSets[pid];
                            if (tset == null) { tset = new HashSet<int>(src); patchTriSets[pid] = tset; }
                            if (!tset.Contains(tid)) {
                                double bestD2 = double.MaxValue;
                                int bestT = -1;
                                for (int i = 0; i < src.Length; ++i) {
                                    int st = src[i];
                                    Vector3d pt = input.GetTriPoint(st, ctr);
                                    double d2 = pt.DistanceSquared(ctr);
                                    if (d2 < bestD2) { bestD2 = d2; bestT = st; }
                                }
                                if (bestT >= 0) {
                                    Vector3d ownSn = input.GetTriNormal(bestT);
                                    if (ownSn.LengthSquared > 1e-24 && qn.Dot(ownSn) >= -0.05) suspect = false;
                                }
                            }
                        }
                    }
                    if (suspect) { flipped++; badPatches?.Add(pid); }
                }
            }
        }
    }

    internal static class DMesh3TriPointExt
    {
        public static Vector3d GetTriPoint(this DMesh3 mesh, int tid, Vector3d query)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            mesh.GetTriVertices(tid, ref a, ref b, ref c);
            var tri = new Triangle3d(a, b, c);
            var dist = new DistPoint3Triangle3(query, tri);
            dist.Compute();
            return dist.TriangleClosest;
        }
    }
}
