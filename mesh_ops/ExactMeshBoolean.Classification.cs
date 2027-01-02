// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        // the triangles at each undirected edge of a mesh (edges by welded vertices pos; degenerate edges skipped): how many
        // there are and the sum of their directions (+1 running from the smaller vertex to the larger, -1 the other
        // way), and for an edge with exactly two triangles each one's neighbour. Welded: the triangles by welded vertices.
        sealed class EdgeTable
        {
            struct Entry { public long Key; public int First, Second, Count, Sum; }
            public Index3i[] Welded;
            public int[] Neighbour;     // per triangle t and edge k (3 t + k): the other triangle at the edge, or -1
            public bool Balanced;
            public bool Even;           // every edge has an even number of triangles (closed modulo 2)

            [MethodImpl(JitHints.Optimize)]
            public static EdgeTable Build(DMesh3 mesh, int[] pos, int[] weights = null)
            {
                var e = new EdgeTable();
                int maxT = mesh.MaxTriangleID;
                e.Welded = new Index3i[maxT];
                e.Neighbour = new int[3 * maxT];
                for (int i = 0; i < e.Neighbour.Length; ++i)
                    e.Neighbour[i] = -1;
                int cap = 16;
                while (cap < 4 * mesh.TriangleCount)
                    cap <<= 1;
                int mask = cap - 1;
                var table = new Entry[cap];
                foreach (int t in mesh.TriangleIndices()) {
                    Index3i f = mesh.GetTriangle(t);
                    Index3i w = new Index3i(pos[f.a], pos[f.b], pos[f.c]);
                    e.Welded[t] = w;
                    int often = weights == null ? 1 : weights[t];
                    for (int k = 0; k < 3; ++k) {
                        int u = w[k], v = w[(k + 1) % 3];
                        if (u == v)
                            continue;
                        long key = ExactMeshArrangement.EdgeKey(u, v);
                        int j = (int)(mix(key) & (ulong)mask);
                        while (table[j].Count != 0 && table[j].Key != key)
                            j = (j + 1) & mask;
                        if (table[j].Count == 0) {
                            table[j].Key = key;
                            table[j].First = 3 * t + k;
                        }
                        else if (table[j].Count == 1)
                            table[j].Second = 3 * t + k;
                        table[j].Count++;
                        table[j].Sum += (u < v) ? often : -often;
                    }
                }
                e.Balanced = true;
                e.Even = true;
                for (int j = 0; j < cap; ++j) {
                    if (table[j].Sum != 0)
                        e.Balanced = false;
                    if ((table[j].Count & 1) != 0)
                        e.Even = false;
                    if (table[j].Count == 2) {
                        e.Neighbour[table[j].First] = table[j].Second / 3;
                        e.Neighbour[table[j].Second] = table[j].First / 3;
                    }
                }
                return e;
            }
        }

        // the winding numbers at a point: winding[m] for every mesh m, of which only the meshes in touched can
        // be nonzero (the others are 0)
        [MethodImpl(JitHints.Optimize)]
        bool inside(int[] winding, List<int> touched)
        {
            if (WindingPredicate is not null)
                return WindingPredicate(winding);
            int count = 0;
            foreach (int m in touched)
                if (winding[m] > 0)
                    count++;
            switch (Operation) {
                case Operations.Union: return count > 0;
                case Operations.Intersection: return count == winding.Length;
                default: return winding[0] > 0 && count == 1;
            }
        }

        /// <summary>
        /// the operation on a dense vector of winding numbers (one per mesh), as the classification decides it
        /// (BooleanVolumeGradient: also for the vectors of the other orders of a coplanar stack, which a WindingPredicate is
        /// then called with)
        /// </summary>
        internal bool InsideOf(int[] winding)
        {
            var all = new List<int>(winding.Length);
            for (int m = 0; m < winding.Length; ++m)
                all.Add(m);
            return inside(winding, all);
        }


        [MethodImpl(JitHints.Optimize)]
        void classify(out bool[] keep, out bool[] flip)
        {
            List<ExactMeshArrangement.OutputTriangle> output = arr.Output;
            int n = output.Count;
            bool deferKeepFlip = !RecordCertificate && !RetainClassification;
            keep = deferKeepFlip ? null : new bool[n];
            flip = deferKeepFlip ? null : new bool[n];

            // stacks: the input triangles that contain a piece (its source, and coplanar overlapping triangles);
            // the piece is output only from the stack's first triangle
            var steps = new PhaseClock(PhaseMilliseconds, PhaseAllocatedBytes);
            bool keepNonRepStacks = RecordStacks || RetainClassification || any_generalized();
            bool useCompactStack = !keepNonRepStacks && sheetRole == null;
            List<int>[] stack = useCompactStack ? null : new List<int>[n];
            CompactPieceStacks cStack = null;
            bool[] representative = new bool[n];
            double[] coplanarBoxes = coplanar_boxes();
            // (#1630: the sources that are walked; their pieces are not scanned one by one)
            List<int> walks = CoplanarWalk && CoverMesh == null ? walked_sources(output) : null;     // (the walk needs every boundary of a coplanar triangle as a constraint; covers leave some out)
            bool[] walked = null;
            if (walks != null && walks.Count > 0) {
                walked = new bool[n];
                for (int w = 0; w < walks.Count; w += 2)
                    for (int i = walks[w]; i < walks[w + 1]; ++i)
                        walked[i] = true;
            }
            if (useCompactStack)
                cStack = build_compact_stacks(output, coplanarBoxes, walks, walked, representative);
            else
                build_stacks(output, coplanarBoxes, walks, walked, representative, stack, keepNonRepStacks);
            arr.ReleaseEdgeLines();       // (#1630: the edge planes are read by the walk only)
            walked = null;
            coplanarBoxes = null;
            walks = null;
            StacksPerPiece = (RecordStacks || RetainClassification) ? stack : null;
            steps.LapMicroseconds("classification.stacks");

            // patches: pieces of one mesh connected across edges that are not on an intersection curve, with
            // exactly two pieces of that mesh (then they are oriented consistently, the meshes are winding
            // closed); the winding numbers of the closed meshes are the same on the front sides of all pieces of a patch,
            // except where the early-out culled triangles (cull): a patch can then run across a culled triangle of
            // another mesh without an intersection curve, but only outside the mesh it was culled against, where the
            // result's indicator is 0 on both sides whatever the other winding numbers are, so the patch's decision, from
            // the exact ray at one piece, is right for all of it
            long[] edgeKeys; int[] edgeTri;
            group_edges(n, (i) => new Index3i(output[i].A, output[i].B, output[i].C), out edgeKeys, out edgeTri);
            steps.LapMicroseconds("classification.edges");
            int[] parent = ExactMeshEdgeGroups.NewForest(n);
            // (L1: the pairs of pieces without stacks joined across an edge, the adjacency of the patches)
            List<long> joins = PerPatchOpenWinding && TracedOpenWinding == false && ExactWinding != null && any_generalized() ? new List<long>() : null;
            safeSurfaceEdges = TracedSurfaceCarry && TracedOpenWinding && arr.CulledCount == 0 && ExactWinding != null && any_generalized() ? new byte[3 * n] : null;
            join_pieces(output, stack, representative, keepNonRepStacks, edgeKeys, edgeTri, parent, joins, cStack);
            if (!KeepArrangementTouch && !RetainClassification && !RecordCertificate)
                arr.ConstraintEdges = null;

            steps.LapMicroseconds("classification.patches");
            // winding numbers in front of each patch, sparse (the nonzero ones, as pairs mesh, winding number):
            // a closed mesh has winding number 0 outside its box, so only the meshes whose box contains the
            // piece are evaluated. Computed in parallel from the first representative piece of each patch (in the
            // order of the pieces), each with a random number generator of its own (the winding numbers are exact,
            // the random rays do not change them).
            int nm = arr.Meshes.Count;
            var closedBoxes = new List<AxisAlignedBox3d>();
            var openMeshes = new List<int>();
            bool hasClosedMesh = false;
            for (int m = 0; m < nm; ++m) {
                if (ExactWinding[m])
                    hasClosedMesh = true;
                closedBoxes.Add(ExactWinding[m] ? input_bounds(m) : AxisAlignedBox3d.Empty);
                // (a sheet has no winding number of its own: its entry is the label of a cell, label_sheets)
                if (ExactWinding[m] == false && (sheetRole == null || sheetRole[m] == false))
                    openMeshes.Add(m);
                // (the caches that the parallel evaluation reads)
                BigInteger[] bmin, bmax;
                if (ExactWinding[m])
                    mesh_bounds(m, out bmin, out bmax);
            }
            // the open meshes with few boundary segments and triangles are evaluated by the Antipodal Method (its segments and the box
            // the exact ray needs, computed here: the parallel evaluation only reads), the others by fast winding numbers
            prepare_antipodal_meshes();
            // the fast-winding trees of the other open meshes, concurrently (each is independent, built from its own
            // mesh; the dictionary is filled serially afterwards, in mesh order)
            var built = new DMeshAABBTree3[openMeshes.Count];
            gParallel.ForRange(openMeshes.Count, (k) => {
                if (windingTrees.ContainsKey(openMeshes[k]) == false && antipodalSegments.ContainsKey(openMeshes[k]) == false)
                    built[k] = new_winding_tree(openMeshes[k]);
            });
            for (int k = 0; k < openMeshes.Count; ++k)
                if (built[k] != null)
                    windingTrees[openMeshes[k]] = built[k];
            steps.LapMicroseconds("classification.prep");
            var closedTree = hasClosedMesh ? new TriangleBoxTree(closedBoxes) : null;
            // Compact join_pieces forest in-place into dense patch ids piecePatch[i] in [0, firsts.Count) for
            // representative pieces (-1 otherwise), preserving exact firsts order (#4570).
            // ExactMeshEdgeGroups.Union links larger ids under smaller ids (0 <= parent[i] <= i), so one forward
            // pass flattens every node to its root r <= i.
            for (int i = 0; i < n; ++i) {
                int p = parent[i];
                if (p != i)
                    parent[i] = parent[p];
            }
            var firsts = new List<int>();
            // Pass 2: encode root r's assigned patch id as -(pid + 2) (or -1 if no representative piece seen yet).
            for (int i = 0; i < n; ++i) {
                int r = parent[i];
                if (r == i) {
                    if (representative[i]) {
                        int pid = firsts.Count;
                        firsts.Add(i);
                        parent[i] = -(pid + 2);
                    } else {
                        parent[i] = -1;
                    }
                } else if (representative[i] == false) {
                    parent[i] = -1;
                } else {
                    int pr = parent[r];
                    if (pr == -1) {
                        int pid = firsts.Count;
                        firsts.Add(i);
                        pr = -(pid + 2);
                        parent[r] = pr;
                    }
                    parent[i] = pr;
                }
            }
            for (int i = 0; i < n; ++i)
                parent[i] = representative[i] ? -(parent[i] + 2) : -1;
            int[] piecePatch = parent;
            parent = null;
            var patchWinding = new int[firsts.Count][];
            for (int k = 0; k < firsts.Count; ++k)
                patchWinding[k] = noWinding;
            Patches = firsts.Count;
            PatchesReadyForTests?.Invoke();
            steps.LapMicroseconds("classification.firsts");
            // (the closed meshes per patch: their winding numbers are integers, the same in front of every piece of a
            // patch)
            var noOpen = new List<int>();
            // (Cancellation: the loops skip their work, and classify returns before the winding numbers are read; Compute
            // then stops)
            // (#2409 lever 3: when no mesh uses exact closed winding, patch_winding filters out every candidate and
            // returns an empty array, while patchWinding[k] is already initialized to noWinding above.)
            if (hasClosedMesh) {
                bool cellGraphFits = nm >= CellGraphMinMeshes && firsts.Count >= CellGraphMinPatches && firsts.Count > 0
                    && openMeshes.Count == 0 && sheetRole == null && CoverMesh == null;
                if (cellGraphFits && arr.CulledCount > 0 && MaxPieces <= 0 && rays_cost_more_than_the_cull_saves(n, stack, cStack, firsts, closedTree, noOpen)) {
                    dropCull = true;
                    return;
                }
                if (cellGraphFits && arr.CulledCount == 0) {     // (the cell graph needs every wall)
                    UsedCellGraph = true;
                    classify_cell_graph(output, stack, cStack, representative, ref edgeKeys, ref edgeTri, firsts, patchWinding, closedTree, noOpen, nm);
                    PatchWindingEvaluated = CellGraphAnchorRays;
                } else {
                    edgeKeys = null;
                    edgeTri = null;
                    gParallel.ForRange(firsts.Count, () => new List<int>(), (k, candidates) => {
                        if (Cancellation.IsCancellationRequested)
                            return;
                        int i = firsts[k];
                        List<int> st = cStack != null ? cStack.ToListOrNull(i) : stack[i];
                        patchWinding[k] = patch_winding(i, st, closedTree, noOpen, candidates);
                    });
                    if (Cancellation.IsCancellationRequested == false)
                        PatchWindingEvaluated = firsts.Count;
                }
            } else {
                edgeKeys = null;
                edgeTri = null;
            }
            steps.LapMicroseconds("classification.winding");
            if (Cancellation.IsCancellationRequested) {
                safeSurfaceEdges = null;
                return;
            }
            // the open meshes per piece: their generalized winding numbers vary continuously, also within a patch (a
            // patch of one mesh can reach from inside an open mesh to outside it through a hole of that mesh, around the
            // end of an intersection curve that the hole cuts off), so the threshold at 1/2 is taken at every piece
            // (L1: the Antipodal meshes decided per patch where the bound allows it, open_winding_per_patch; the first
            // piece of each patch is evaluated there, its values reused)
            int[][] openWinding = null;
            if (openMeshes.Count > 0) {
                openWinding = new int[n][];
                // (L1 only without L2: with L2 every piece costs a boundary sum and short tests, and the direct evaluation of
                // each patch's first piece that L1 needs costs more than the sums it saves)
                PatchOpen po = PerPatchOpenWinding && TracedOpenWinding == false && antipodalSegments.Count > 0 ? open_winding_per_patch(firsts, stack, openMeshes, piecePatch, representative, joins) : null;
                // (L2: the other pieces of the Antipodal meshes by carried rays, trace_open_winding)
                Traced tr = TracedOpenWinding && antipodalSegments.Count > 0 && Cancellation.IsCancellationRequested == false
                    ? trace_open_winding(openMeshes, stack, representative, po) : null;
                safeSurfaceEdges = null;
                OpenWindingStartForTests?.Invoke();
                gParallel.ForRange(n, (i) => {
                    if (representative[i] && Cancellation.IsCancellationRequested == false)
                        openWinding[i] = (po == null && tr == null) ? open_winding(i, stack[i], openMeshes) : open_winding(i, stack[i], openMeshes, po, tr);
                });
                if (Cancellation.IsCancellationRequested)
                    return;
            }
            safeSurfaceEdges = null;
            OpenWindingPerPiece = RecordOpenWinding ? openWinding : null;
            steps.LapMicroseconds("classification.open");
            // the sheets: the label of the cell in front of and behind each piece (the cells of the first mesh that the sheet cuts)
            sbyte[][] sheetFront = null, sheetBack = null;
            if (sheetRole != null) {
                label_sheets(output, stack, representative, piecePatch, patchWinding, out sheetFront, out sheetBack);
                steps.LapMicroseconds("classification.sheets");
                if (SheetReason != SheetRefusal.None)
                    return;
            }

            if (keep == null) {
                keep = new bool[n];
                flip = new bool[n];
            }
            if (cStack != null)
                classify_decisions_compact(output, cStack, representative, piecePatch, patchWinding, nm, keep, flip);
            else
                classify_decisions(output, stack, representative, piecePatch, patchWinding, openWinding, sheetFront, sheetBack, nm, keep, flip);
            steps.LapMicroseconds("classification.decisions");
        }

        [MethodImpl(JitHints.Optimize)]
        void build_stacks(List<ExactMeshArrangement.OutputTriangle> output, double[] coplanarBoxes, List<int> walks, bool[] walked,
            bool[] representative, List<int>[] stack, bool keepNonRepStacks)
        {
            int n = output.Count;
            gParallel.ForRange(n, (i) => { if (walked == null || walked[i] == false) representative[i] = coplanar_stack(i, output[i], coplanarBoxes, out stack[i], keepNonRepStacks); });
            if (walked != null)
                gParallel.ForRange(walks.Count / 2, (w) => coplanar_walk(output, walks[2 * w], walks[2 * w + 1], coplanarBoxes, representative, stack, keepNonRepStacks));
        }

        [MethodImpl(JitHints.Optimize)]
        CompactPieceStacks build_compact_stacks(List<ExactMeshArrangement.OutputTriangle> output, double[] coplanarBoxes, List<int> walks, bool[] walked,
            bool[] representative)
        {
            int n = output.Count;
            if (n == 0)
                return CompactPieceStacks.None;
            int nBlocks = ExactMeshEdgeGroups.Blocks(n);
            if (nBlocks == 1 && n >= 64)
                nBlocks = Math.Min(32, (n + 31) / 32);
            int nPer = ExactMeshEdgeGroups.Per(n, nBlocks);
            var blkPieces = new List<int>[nBlocks];
            var blkData = new List<int>[nBlocks];
            ExactMeshEdgeGroups.ForBlocks(nBlocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * nPer, hi = Math.Min(n, lo + nPer);
                List<int> myPieces = null, myData = null;
                List<int> tmpStack = null, tmpCands = null;
                int[] mergeBuf = null;
                long blockTests = 0;
                for (int i = lo; i < hi; ++i) {
                    if (walked != null && walked[i])
                        continue;
                    bool rep = coplanar_stack_buf(i, output[i], coplanarBoxes, ref tmpStack, ref tmpCands, ref mergeBuf, ref blockTests);
                    representative[i] = rep;
                    if (rep && tmpStack != null && tmpStack.Count > 0) {
                        if (myPieces == null) { myPieces = new List<int>(); myData = new List<int>(); }
                        myPieces.Add(i);
                        myData.Add(tmpStack.Count);
                        for (int k = 0; k < tmpStack.Count; ++k)
                            myData.Add(tmpStack[k]);
                    }
                }
                if (blockTests > 0)
                    System.Threading.Interlocked.Add(ref coplanarTests, blockTests);
                blkPieces[b] = myPieces;
                blkData[b] = myData;
            });
            List<int>[] walkPieces = null, walkData = null;
            if (walked != null) {
                int nw = walks.Count / 2;
                walkPieces = new List<int>[nw];
                walkData = new List<int>[nw];
                gParallel.ForRange(nw, (w) => {
                    List<int> wp, wd;
                    coplanar_walk_compact(output, walks[2 * w], walks[2 * w + 1], coplanarBoxes, representative, out wp, out wd);
                    walkPieces[w] = wp;
                    walkData[w] = wd;
                });
            }
            return CompactPieceStacks.Build(n, blkPieces, blkData, walkPieces, walkData);
        }

        [MethodImpl(JitHints.Optimize)]
        static void dec_add(int[] winding, bool[] isTouched, List<int> touched, int m, int d)
        {
            if (isTouched[m] == false) {
                isTouched[m] = true;
                touched.Add(m);
            }
            winding[m] += d;
        }

        [MethodImpl(JitHints.Optimize)]
        bool dec_inside_with(int[] winding, bool[] isTouched, List<int> touched, int m, int value)
        {
            dec_add(winding, isTouched, touched, m, 0);
            int saved = winding[m];
            winding[m] = value;
            bool result = inside(winding, touched);
            winding[m] = saved;
            return result;
        }

        [MethodImpl(JitHints.Optimize)]
        bool dec_inside_turned(int[] winding, List<int> touched, List<int> negative, int[] given)
        {
            foreach (int m in negative) {
                given[m] = winding[m];
                winding[m] = Math.Abs(winding[m]);
            }
            bool result = inside(winding, touched);
            foreach (int m in negative)
                winding[m] = given[m];
            return result;
        }

        [MethodImpl(JitHints.Optimize)]
        void dec_note_alone(int[] winding, bool[] isTouched, List<int> touched, List<int> negative, bool[] alone, bool givenResult)
        {
            foreach (int m in negative)
                alone[m] = alone[m] || (winding[m] < 0 && dec_inside_with(winding, isTouched, touched, m, -winding[m]) != givenResult);
        }

        [MethodImpl(JitHints.Optimize)]
        void classify_decisions(List<ExactMeshArrangement.OutputTriangle> output, List<int>[] stack, bool[] representative,
            int[] piecePatch, int[][] patchWinding, int[][] openWinding, sbyte[][] sheetFront, sbyte[][] sheetBack,
            int nm, bool[] keep, bool[] flip)
        {
            int n = output.Count;
            // (the closed inputs whose winding number leaves {0, 1} on a side of a piece, read from the numbers the classification has anyway)
            bool[] outsideZeroOne = new bool[nm];
            // (RetainClassification: only the pieces with a coplanar stack, for the contact regions of BooleanVolumeGradient)
            int[][] front = (RecordCertificate || RetainClassification) ? new int[n][] : null;
            // OpenInputsWithoutEffect: the open inputs (not sheets), whether the result depends on each at one of its own pieces
            // (matters), and whether any decision changes when its winding number is taken as 0 (effect). The built-in
            // operations only read whether a winding number is positive, so a piece is evaluated again only where the
            // input's is; a WindingPredicate is not called with other vectors than the classification's
            var openInputs = new List<int>();
            if (WindingPredicate is null)
                for (int m = 0; m < nm; ++m)
                    if (ExactWinding[m] == false && (sheetRole == null || sheetRole[m] == false))
                        openInputs.Add(m);
            bool[] matters = new bool[nm], effect = new bool[nm], alone = new bool[nm];
            // (RefuseInsideOutInputs: the closed inputs with a negative winding number on a side of the piece, and the operation with the absolute values of those)
            bool askInsideOut = RefuseInsideOutInputs && WindingPredicate is null && TriangleWeights == null;
            insideOutEffect = null;

            int blocks = (WindingPredicate is null) ? ExactMeshEdgeGroups.Blocks(n) : 1;
            int per = ExactMeshEdgeGroups.Per(n, blocks);
            var blkOutside = new bool[blocks][];
            var blkMatters = new bool[blocks][];
            var blkEffect = new bool[blocks][];
            var blkAlone = new bool[blocks][];
            var blkInsideOut = (blocks > 1 && askInsideOut) ? new List<int>[blocks] : null;
            bool recordFront = front != null;
            bool hasOpenInputs = openInputs.Count > 0;
            bool parallel = blocks > 1;

            ExactMeshEdgeGroups.ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * per, hi = Math.Min(n, lo + per);
                int[] winding = new int[nm];
                bool[] isTouched = new bool[nm];
                var touched = new List<int>();
                bool[] bOutside = parallel ? new bool[nm] : outsideZeroOne;
                bool[] bMatters = parallel ? new bool[nm] : matters;
                bool[] bEffect = parallel ? new bool[nm] : effect;
                bool[] bAlone = parallel ? new bool[nm] : alone;
                bool[] mine = hasOpenInputs ? new bool[nm] : null;
                bool[] zeroFront = hasOpenInputs ? new bool[nm] : null;
                var negative = askInsideOut ? new List<int>() : null;
                int[] given = askInsideOut ? new int[nm] : null;
                int[] changeFront = (!parallel && askInsideOut) ? new int[nm] : null;
                int[] changeBack = (!parallel && askInsideOut) ? new int[nm] : null;
                List<int> bInsideOut = null;

                for (int i = lo; i < hi; ++i) {
                    if (representative[i] == false)
                        continue;
                    var ot = output[i];
                    int[] w = patchWinding[piecePatch[i]];
                    for (int k = 0; k < w.Length; k += 2)
                        dec_add(winding, isTouched, touched, w[k], w[k + 1]);
                    if (openWinding != null) {
                        w = openWinding[i];
                        for (int k = 0; k < w.Length; k += 2)
                            dec_add(winding, isTouched, touched, w[k], w[k + 1]);
                    }
                    if (sheetFront != null)
                        for (int m = 0; m < nm; ++m)
                            if (sheetFront[m] != null && sheetFront[m][i] != 0)
                                dec_add(winding, isTouched, touched, m, sheetFront[m][i]);
                    if (recordFront && (RecordCertificate || stack[i] != null))
                        front[i] = (int[])winding.Clone();
                    foreach (int m in touched)
                        if (ExactWinding[m] && (winding[m] < 0 || winding[m] > 1)) {
                            bOutside[m] = true;
                            if (askInsideOut && winding[m] < 0 && negative.Contains(m) == false)
                                negative.Add(m);
                        }
                    bool inFront = inside(winding, touched);
                    int negativeInFront = askInsideOut ? negative.Count : 0;
                    bool frontTurned = negativeInFront > 0 ? dec_inside_turned(winding, touched, negative, given) : inFront;
                    if (frontTurned != inFront)
                        dec_note_alone(winding, isTouched, touched, negative, bAlone, inFront);
                    if (hasOpenInputs) {
                        foreach (int m in openInputs) {
                            mine[m] = ot.Mesh == m;
                            if (stack[i] != null)
                                foreach (int ti in stack[i])
                                    mine[m] |= arr.Triangles[ti].Mesh == m;
                            zeroFront[m] = winding[m] > 0 ? dec_inside_with(winding, isTouched, touched, m, 0) : inFront;
                            if (mine[m] && bMatters[m] == false)
                                bMatters[m] = dec_inside_with(winding, isTouched, touched, m, 0) != dec_inside_with(winding, isTouched, touched, m, 1);
                        }
                    }
                    // back side: crossing the stack from the back to the front changes the winding number of a
                    // mesh by -1 for each of its triangles oriented like the piece, +1 for opposite ones
                    // (a sheet's entry is the label of the cell on each side, not a count of crossings)
                    if (stack[i] == null) {
                        if (sheetRole == null || sheetRole[ot.Mesh] == false)
                            dec_add(winding, isTouched, touched, ot.Mesh, arr.WeightOf(ot.Source));
                    } else {
                        foreach (int ti in stack[i]) {
                            var U = arr.Triangles[ti];
                            if (sheetRole != null && sheetRole[U.Mesh])
                                continue;
                            if (RegionClipping && region_listed_before(stack[i], ti))
                                continue;
                            int dot = same_plane_normal_dot_sign(ot.Source, ti);
                            dec_add(winding, isTouched, touched, U.Mesh, (dot > 0) ? arr.WeightOf(ti) : -arr.WeightOf(ti));
                        }
                    }
                    if (sheetFront != null)
                        for (int m = 0; m < nm; ++m)
                            if (sheetFront[m] != null && sheetFront[m][i] != sheetBack[m][i])
                                dec_add(winding, isTouched, touched, m, sheetBack[m][i] - sheetFront[m][i]);
                    foreach (int m in touched)
                        if (ExactWinding[m] && (winding[m] < 0 || winding[m] > 1)) {
                            bOutside[m] = true;
                            if (askInsideOut && winding[m] < 0 && negative.Contains(m) == false)
                                negative.Add(m);
                        }
                    bool inBack = inside(winding, touched);
                    keep[i] = inFront != inBack;
                    flip[i] = inFront;
                    if (askInsideOut && negative.Count > 0) {
                        bool backTurned = dec_inside_turned(winding, touched, negative, given);
                        if (backTurned != inBack)
                            dec_note_alone(winding, isTouched, touched, negative, bAlone, inBack);
                        if (frontTurned != inFront || backTurned != inBack) {
                            if (parallel) {
                                (bInsideOut ?? (bInsideOut = new List<int>())).Add(i);
                            } else {
                                // (per input and side: what changes there where the number of that input is negative)
                                int changedFront = (frontTurned ? 1 : 0) - (inFront ? 1 : 0), changedBack = (backTurned ? 1 : 0) - (inBack ? 1 : 0);
                                for (int k = 0; k < negative.Count; ++k) {
                                    changeFront[negative[k]] = k < negativeInFront ? changedFront : 0;
                                    changeBack[negative[k]] = winding[negative[k]] < 0 ? changedBack : 0;
                                }
                                add_inside_out_effect(ot, stack[i], changeFront, changeBack, negative, bAlone);
                            }
                        }
                        negative.Clear();
                    }
                    if (hasOpenInputs) {
                        foreach (int m in openInputs) {
                            bool zeroBack = winding[m] > 0 ? dec_inside_with(winding, isTouched, touched, m, 0) : inBack;
                            if (mine[m] && bMatters[m] == false)
                                bMatters[m] = dec_inside_with(winding, isTouched, touched, m, 0) != dec_inside_with(winding, isTouched, touched, m, 1);
                            // (with the input enclosing nothing the piece is kept where the two sides differ. Its facing cannot be the only
                            // change: each built-in operation is monotone in every winding number, so if the piece is kept both ways,
                            // taking m as 0 moves the two sides the same way and they cannot swap)
                            if ((zeroFront[m] != zeroBack) != keep[i])
                                bEffect[m] = true;
                        }
                    }
                    foreach (int m in touched) {
                        winding[m] = 0;
                        isTouched[m] = false;
                    }
                    touched.Clear();
                }

                if (parallel) {
                    blkOutside[b] = bOutside;
                    blkMatters[b] = bMatters;
                    blkEffect[b] = bEffect;
                    blkAlone[b] = bAlone;
                    if (blkInsideOut != null)
                        blkInsideOut[b] = bInsideOut;
                }
            });

            if (parallel) {
                for (int b = 0; b < blocks; ++b) {
                    bool[] bo = blkOutside[b], bm = blkMatters[b], be = blkEffect[b], ba = blkAlone[b];
                    for (int m = 0; m < nm; ++m) {
                        if (bo[m]) outsideZeroOne[m] = true;
                        if (bm[m]) matters[m] = true;
                        if (be[m]) effect[m] = true;
                        if (ba[m]) alone[m] = true;
                    }
                }
                if (blkInsideOut != null) {
                    bool anyIo = false;
                    for (int b = 0; b < blocks; ++b)
                        if (blkInsideOut[b] != null) { anyIo = true; break; }
                    if (anyIo) {
                        // Replay affected pieces strictly in ascending piece index order so insideOutEffect is bit-identical to serial.
                        int[] winding = new int[nm];
                        bool[] isTouched = new bool[nm];
                        var touched = new List<int>();
                        var negative = new List<int>();
                        int[] given = new int[nm], changeFront = new int[nm], changeBack = new int[nm];
                        for (int b = 0; b < blocks; ++b) {
                            List<int> list = blkInsideOut[b];
                            if (list == null)
                                continue;
                            for (int li = 0; li < list.Count; ++li) {
                                int i = list[li];
                                var ot = output[i];
                                int[] w = patchWinding[piecePatch[i]];
                                for (int k = 0; k < w.Length; k += 2)
                                    dec_add(winding, isTouched, touched, w[k], w[k + 1]);
                                if (openWinding != null) {
                                    w = openWinding[i];
                                    for (int k = 0; k < w.Length; k += 2)
                                        dec_add(winding, isTouched, touched, w[k], w[k + 1]);
                                }
                                if (sheetFront != null)
                                    for (int m = 0; m < nm; ++m)
                                        if (sheetFront[m] != null && sheetFront[m][i] != 0)
                                            dec_add(winding, isTouched, touched, m, sheetFront[m][i]);
                                foreach (int m in touched)
                                    if (ExactWinding[m] && winding[m] < 0 && negative.Contains(m) == false)
                                        negative.Add(m);
                                bool inFront = inside(winding, touched);
                                int negativeInFront = negative.Count;
                                bool frontTurned = negativeInFront > 0 ? dec_inside_turned(winding, touched, negative, given) : inFront;
                                if (stack[i] == null) {
                                    if (sheetRole == null || sheetRole[ot.Mesh] == false)
                                        dec_add(winding, isTouched, touched, ot.Mesh, arr.WeightOf(ot.Source));
                                } else {
                                    foreach (int ti in stack[i]) {
                                        var U = arr.Triangles[ti];
                                        if (sheetRole != null && sheetRole[U.Mesh])
                                            continue;
                                        if (RegionClipping && region_listed_before(stack[i], ti))
                                            continue;
                                        int dot = same_plane_normal_dot_sign(ot.Source, ti);
                                        dec_add(winding, isTouched, touched, U.Mesh, (dot > 0) ? arr.WeightOf(ti) : -arr.WeightOf(ti));
                                    }
                                }
                                if (sheetFront != null)
                                    for (int m = 0; m < nm; ++m)
                                        if (sheetFront[m] != null && sheetFront[m][i] != sheetBack[m][i])
                                            dec_add(winding, isTouched, touched, m, sheetBack[m][i] - sheetFront[m][i]);
                                foreach (int m in touched)
                                    if (ExactWinding[m] && winding[m] < 0 && negative.Contains(m) == false)
                                        negative.Add(m);
                                bool inBack = inside(winding, touched);
                                bool backTurned = dec_inside_turned(winding, touched, negative, given);
                                int changedFront = (frontTurned ? 1 : 0) - (inFront ? 1 : 0), changedBack = (backTurned ? 1 : 0) - (inBack ? 1 : 0);
                                for (int k = 0; k < negative.Count; ++k) {
                                    changeFront[negative[k]] = k < negativeInFront ? changedFront : 0;
                                    changeBack[negative[k]] = winding[negative[k]] < 0 ? changedBack : 0;
                                }
                                add_inside_out_effect(ot, stack[i], changeFront, changeBack, negative, alone);
                                negative.Clear();
                                foreach (int m in touched) {
                                    winding[m] = 0;
                                    isTouched[m] = false;
                                }
                                touched.Clear();
                            }
                        }
                    }
                }
            }

            // (published by Compute with Status Success only: a run that fails or throws after this leaves the list empty)
            classifiedWithoutEffect = new List<int>();
            foreach (int m in openInputs)
                if (matters[m] && effect[m] == false)
                    classifiedWithoutEffect.Add(m);
            CertificateFront = front;
            WindingOutsideZeroOneOfInput = outsideZeroOne;
        }

        // The label of the cell in front of and behind every representative piece, per sheet (null for the other meshes): 0 outside the tool,
        // 1 inside it; 0 where the side is not in the first mesh's interior (the winding of the first mesh is 0 there and decides alone).
        // For each sheet its own pass (the other sheets' pieces are not walls of its cells): the pieces of the first mesh's boundary (where the
        // sign of its winding number changes) and the sheet's pieces that touch the first mesh's solid (a winding number above 0 on a side)
        // are the included pieces; ExactMeshCells joins their sides around the edges into local cells; the sheet's pieces mark the cell in front
        // of them 0 and the one behind them 1. Where that fails, SheetReason and the witness fields are set.
        [MethodImpl(JitHints.Optimize)]
        void label_sheets(List<ExactMeshArrangement.OutputTriangle> output, List<int>[] stack, bool[] representative, int[] piecePatch, int[][] patchWinding,
            out sbyte[][] front, out sbyte[][] back)
        {
            int n = output.Count, nm = arr.Meshes.Count;
            front = new sbyte[nm][];
            back = new sbyte[nm][];
            // the winding number of the first mesh on both sides of each representative piece (exact, the closed meshes' windings of classify)
            var wf = new int[n];
            var wb = new int[n];
            for (int i = 0; i < n; ++i) {
                if (representative[i] == false)
                    continue;
                int[] w = patchWinding[piecePatch[i]];
                int f = 0;
                for (int k = 0; k < w.Length; k += 2)
                    if (w[k] == 0)
                        f += w[k + 1];
                wf[i] = f;
                var ot = output[i];
                int b = f;
                if (stack[i] == null) {
                    if (ot.Mesh == 0)
                        b += 1;
                } else {
                    var src = arr.Triangles[ot.Source];
                    foreach (int ti in stack[i]) {
                        var U = arr.Triangles[ti];
                        if (U.Mesh != 0)
                            continue;
                        if (RegionClipping && region_listed_before(stack[i], ti))
                            continue;
                        int dot = ExactLimbSigns.Dot(src.NX, src.NY, src.NZ, U.NX, U.NY, U.NZ);
                        b += (dot > 0) ? 1 : -1;
                    }
                }
                wb[i] = b;
            }
            ExactMeshCells.Labelling bestLab = null;
            int bestPriority = 0, bestSheet = 0;
            List<int> bestPiece = null;
            List<Index3i> bestTris = null;
            ExactMeshCells bestCells = null;
            for (int s = 1; s < nm; ++s) {
                if (sheetRole[s] == false)
                    continue;
                var piece = new List<int>();            // the included pieces (output indices, ascending)
                var tris = new List<Index3i>();
                var boundary = new List<bool>();
                var transparent = new List<bool>();
                var onSheet = new List<List<int>>();    // per included piece, the sheet's input triangles in its stack
                for (int i = 0; i < n; ++i) {
                    if (representative[i] == false)
                        continue;
                    var ot = output[i];
                    List<int> sheetTris = null;
                    if (stack[i] == null) {
                        if (ot.Mesh == s)
                            sheetTris = new List<int>() { ot.Source };
                    } else {
                        foreach (int ti in stack[i])
                            if (arr.Triangles[ti].Mesh == s)
                                (sheetTris ?? (sheetTris = new List<int>())).Add(ti);
                    }
                    // (a piece with no side in the first mesh's interior is outside it and decided by the first mesh alone)
                    if (wf[i] <= 0 && wb[i] <= 0)
                        continue;
                    bool wall = (wf[i] > 0) != (wb[i] > 0);
                    piece.Add(i);
                    tris.Add(new Index3i(ot.A, ot.B, ot.C));
                    boundary.Add(wall);
                    onSheet.Add(sheetTris);
                    // (the others inside the first mesh, of other tools or other sheets or of its own overlaps, are no wall of this sheet's cells: their sides are one cell)
                    transparent.Add(wall == false && sheetTris == null);
                }
                int count = piece.Count;
                var interior = new bool[2 * count];
                var mark0 = new int[2 * count];
                var mark1 = new int[2 * count];
                for (int k = 0; k < count; ++k) {
                    int i = piece[k];
                    interior[2 * k] = wf[i] > 0;
                    interior[2 * k + 1] = wb[i] > 0;
                    mark0[2 * k] = mark1[2 * k] = mark0[2 * k + 1] = mark1[2 * k + 1] = -1;
                    if (onSheet[k] == null)
                        continue;
                    var src = arr.Triangles[output[i].Source];
                    foreach (int ti in onSheet[k]) {
                        var U = arr.Triangles[ti];
                        int dot = (ti == output[i].Source) ? 1 : ExactLimbSigns.Dot(src.NX, src.NY, src.NZ, U.NX, U.NY, U.NZ);
                        // the sheet's front is the piece's front for dot > 0: the front is outside the tool (0), the back inside (1)
                        int nf = dot > 0 ? 2 * k : 2 * k + 1, nb = dot > 0 ? 2 * k + 1 : 2 * k;
                        if (mark0[nf] < 0) mark0[nf] = ti;
                        if (mark1[nb] < 0) mark1[nb] = ti;
                    }
                }
                ExactMeshCells cells = ExactMeshCells.Build(arr, tris, boundary.ToArray(), transparent.ToArray());
                ExactMeshCells.Labelling lab = ExactMeshCells.Label(cells, interior, mark0, mark1, SheetUncutSide);
                Counts["sheet_pieces"] = count;
                Counts["sheet_cells"] = cells.CellCount;
                if (lab.Reason == SheetRefusal.None) {
                    // (a sheet that only touches the workpiece, every piece of it on the workpiece's surface (a patch on a face, a full coplanar sheet), has no
                    // piece inside: it separates nothing, its contact marks the whole cell it lies on, and the result would be the workpiece removed or untouched
                    // whatever the cut: refused as an uncut sheet, whatever UncutSide says (decision on #1211, 2026-11-22))
                    int touching = -1;
                    bool separates = false;
                    for (int k = 0; k < count; ++k) {
                        if (onSheet[k] == null)
                            continue;
                        if (boundary[k] == false)
                            separates = true;
                        else if (touching < 0)
                            touching = k;
                    }
                    if (separates == false && touching >= 0) {
                        var touch = new ExactMeshCells.Labelling { Reason = SheetRefusal.UncutComponents, Label = lab.Label, Piece = touching, MarkTriangle0 = onSheet[touching][0] };
                        for (int c = 0; c < cells.CellCount; ++c)
                            for (int node = 0; node < 2 * count; ++node)
                                if (cells.Cell[node] == c && interior[node]) {
                                    ++touch.UncutCells;
                                    break;
                                }
                        lab = touch;
                    }
                }
                if (lab.Reason != SheetRefusal.None) {
                    // (the refusal that names the sheet's own fault first: a free edge, then the two marks, then an unmarked part; a part that is
                    // unmarked in one sheet's pass may be another sheet's patch with a free edge, which its own pass names)
                    int priority = lab.Reason == SheetRefusal.RimInsideWorkpiece ? 0 : (lab.Reason == SheetRefusal.SidesInconsistent || lab.Reason == SheetRefusal.FloatingComponent) ? 1 : 2;
                    if (bestLab == null || priority < bestPriority) {
                        bestLab = lab; bestPriority = priority; bestSheet = s; bestPiece = piece; bestTris = tris; bestCells = cells;
                    }
                    if (priority == 0)
                        break;
                    continue;
                }
                front[s] = new sbyte[n];
                back[s] = new sbyte[n];
                for (int k = 0; k < count; ++k) {
                    front[s][piece[k]] = lab.Label[2 * k];
                    back[s][piece[k]] = lab.Label[2 * k + 1];
                }
            }
            if (bestLab != null) {
                ExactMeshCells.Labelling lab = bestLab;
                int s = bestSheet;
                SheetReason = lab.Reason;
                SheetWitnessMesh = s;
                SheetConflictingCells = lab.ConflictingCells;
                SheetUncutCells = lab.UncutCells;
                ExactMeshArrangement.OutputTriangle w = output[bestPiece[lab.Piece]];
                switch (lab.Reason) {
                    case SheetRefusal.RimInsideWorkpiece: {
                        Index3i t = bestTris[lab.Piece];
                        int e = lab.Corner;
                        int u = e == 0 ? t.a : e == 1 ? t.b : t.c;
                        SheetWitnessPoint = arr.ToInputVector(arr.Exact(u));
                        SheetWitnessTriangle = (w.Mesh == s) ? arr.Triangles[w.Source].Tid : -1;
                        SheetError = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                            "a free edge of sheet {0} lies inside the workpiece, near ({1:R}, {2:R}, {3:R}); it does not separate", new object[] { input_number(s), SheetWitnessPoint.x, SheetWitnessPoint.y, SheetWitnessPoint.z });
                        break;
                    }
                    case SheetRefusal.SidesInconsistent:
                        SheetWitnessTriangle = arr.Triangles[lab.MarkTriangle0].Tid;
                        SheetWitnessTriangle2 = arr.Triangles[lab.MarkTriangle1].Tid;
                        SheetError = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                            "{0} cell(s) of the workpiece are in front of one piece of sheet {1} and behind another, eg triangles {2} (in front of it) and {3} (behind it)", new object[] { lab.ConflictingCells, input_number(s), SheetWitnessTriangle, SheetWitnessTriangle2 });
                        break;
                    case SheetRefusal.FloatingComponent:
                        SheetWitnessTriangle = lab.MarkTriangle0 >= 0 ? arr.Triangles[lab.MarkTriangle0].Tid : arr.Triangles[lab.MarkTriangle1].Tid;
                        SheetConflictingCells = lab.FloatingCells;
                        SheetError = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                            "{0} part(s) of sheet {1} float inside the workpiece with no edge in common with its surface or with a part that has one, eg at triangle {2}: their side cannot be decided without the nesting of the shells", new object[] { lab.FloatingCells, input_number(s), SheetWitnessTriangle });
                        break;
                    case SheetRefusal.UncutComponents when lab.MarkTriangle0 >= 0:
                        SheetWitnessTriangle = arr.Triangles[lab.MarkTriangle0].Tid;
                        SheetError = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                            "sheet {0} only touches the surface of the workpiece (no piece of it lies inside, eg triangle {1} on a face): it separates nothing, whatever UncutSide says", new object[] { input_number(s), SheetWitnessTriangle });
                        break;
                    default:
                        SheetWitnessTriangle = (w.Mesh == 0) ? arr.Triangles[w.Source].Tid : -1;
                        SheetError = string.Format(System.Globalization.CultureInfo.InvariantCulture,
                            "{0} cell(s) of the workpiece are not touched by sheet {1} (UncutSide: {2}, shells of the workpiece: {3}); a triangle of one: {4}", new object[] { lab.UncutCells, input_number(s), SheetUncutSide, bestCells.ShellCount, SheetWitnessTriangle });
                        break;
                }

            }
        }

        // the stack of piece ot (null if its source has no coplanar triangles that contain it), and whether the
        // piece is output from it (its source is the stack's first triangle); boxes: coplanar_boxes
        // (#1047: a coplanar triangle whose box misses the piece's box cannot contain the piece's centroid, which lies in
        // the piece; the exact test and the centroid only where a box meets it, the same stack in the same order)
        // keepNonRep false: the stack of a piece that is not output is dropped (null), but every candidate is still tested, so for closed inputs Counts["coplanar_tests"] is the same with and without RetainClassification (the CLI reports it)
        [MethodImpl(JitHints.Optimize)]
        bool coplanar_stack(int piece, ExactMeshArrangement.OutputTriangle ot, double[] boxes, out List<int> stack, bool keepNonRep = true)
        {
            stack = null;
            var src = arr.Triangles[ot.Source];
            if (arr.IsOnActiveCoplanarPlane(ot.Source)) {
                double sx0, sy0, sz0, sx1, sy1, sz1;
                piece_box(ot, out sx0, out sy0, out sz0, out sx1, out sy1, out sz1);
                var sc = new ExactMeshArrangement.CentroidQuery(arr, ot.A, ot.B, ot.C);
                var cands = new List<int>(8);
                arr.QueryActiveCoplanarPartners(ot.Source, ref sc, sx0, sy0, sz0, sx1, sy1, sz1, cands);
                bool sFilter = CoplanarBoxFilter && boxes != null;
                foreach (int ui in src.Coplanar) {
                    if (sFilter && boxes_meet(boxes, ui, sx0, sy0, sz0, sx1, sy1, sz1) == false)
                        continue;
                    cands.Add(ui);
                }
                if (cands.Count == 0)
                    return true;
                if (cands.Count > 1)
                    ExactMeshArrangement.MergeSortInts(cands, new int[cands.Count], 0, cands.Count);
                bool sRep = true;
                long sTests = 0;
                int prev = -1;
                for (int i = 0; i < cands.Count; ++i) {
                    int ui = cands[i];
                    if (ui == prev || ui == ot.Source)
                        continue;
                    prev = ui;
                    ++sTests;
                    if (inside_coplanar(src, arr.Triangles[ui], ref sc)) {
                        if (ui < ot.Source)
                            sRep = false;
                        if (sRep == false && keepNonRep == false) {
                            stack = null;
                            continue;
                        }
                        if (stack == null)
                            stack = new List<int>() { ot.Source };
                        stack.Add(ui);
                    }
                }
                System.Threading.Interlocked.Add(ref coplanarTests, sTests);
                return sRep;
            }
            if (src.Coplanar.Count == 0)
                return true;
            double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
            bool filter = CoplanarBoxFilter;
            if (filter) {
                piece_box(ot, out x0, out y0, out z0, out x1, out y1, out z1);
                bool any = false;
                foreach (int ui in src.Coplanar)
                    if (boxes_meet(boxes, ui, x0, y0, z0, x1, y1, z1)) {
                        any = true;
                        break;
                    }
                if (any == false)
                    return true;
            }
            bool representative = true;
            var c = new ExactMeshArrangement.CentroidQuery(arr, ot.A, ot.B, ot.C);
            long tests = 0;
            foreach (int ui in src.Coplanar) {
                if (filter && boxes_meet(boxes, ui, x0, y0, z0, x1, y1, z1) == false)
                    continue;
                ++tests;
                if (inside_coplanar(src, arr.Triangles[ui], ref c)) {
                    if (CoverMesh != null && on_left_out_edge(ot, src, ui, ref c) == false)
                        continue;
                    if (ui < ot.Source)
                        representative = false;
                    if (representative == false && keepNonRep == false) {
                        stack = null;
                        continue;
                    }
                    if (stack == null)
                        stack = new List<int>() { ot.Source };
                    stack.Add(ui);
                }
            }
            System.Threading.Interlocked.Add(ref coplanarTests, tests);
            return representative;
        }

        // Allocation-free variant of coplanar_stack for CompactPieceStacks (keepNonRep == false).
        [MethodImpl(JitHints.Optimize)]
        bool coplanar_stack_buf(int piece, ExactMeshArrangement.OutputTriangle ot, double[] boxes,
            ref List<int> stackOut, ref List<int> cands, ref int[] mergeBuf, ref long testsAcc)
        {
            if (stackOut != null)
                stackOut.Clear();
            var src = arr.Triangles[ot.Source];
            if (arr.IsOnActiveCoplanarPlane(ot.Source)) {
                double sx0, sy0, sz0, sx1, sy1, sz1;
                piece_box(ot, out sx0, out sy0, out sz0, out sx1, out sy1, out sz1);
                var sc = new ExactMeshArrangement.CentroidQuery(arr, ot.A, ot.B, ot.C);
                if (cands == null) cands = new List<int>(8);
                else cands.Clear();
                arr.QueryActiveCoplanarPartners(ot.Source, ref sc, sx0, sy0, sz0, sx1, sy1, sz1, cands);
                bool sFilter = CoplanarBoxFilter && boxes != null;
                foreach (int ui in src.Coplanar) {
                    if (sFilter && boxes_meet(boxes, ui, sx0, sy0, sz0, sx1, sy1, sz1) == false)
                        continue;
                    cands.Add(ui);
                }
                if (cands.Count == 0)
                    return true;
                if (cands.Count > 1) {
                    if (mergeBuf == null || mergeBuf.Length < cands.Count)
                        mergeBuf = new int[Math.Max(cands.Count, 16)];
                    ExactMeshArrangement.MergeSortInts(cands, mergeBuf, 0, cands.Count);
                }
                bool sRep = true;
                int prev = -1;
                for (int i = 0; i < cands.Count; ++i) {
                    int ui = cands[i];
                    if (ui == prev || ui == ot.Source)
                        continue;
                    prev = ui;
                    ++testsAcc;
                    if (inside_coplanar(src, arr.Triangles[ui], ref sc)) {
                        if (ui < ot.Source)
                            sRep = false;
                        if (sRep == false) {
                            if (stackOut != null)
                                stackOut.Clear();
                            continue;
                        }
                        if (stackOut == null)
                            stackOut = new List<int>(8);
                        if (stackOut.Count == 0)
                            stackOut.Add(ot.Source);
                        stackOut.Add(ui);
                    }
                }
                return sRep;
            }
            if (src.Coplanar.Count == 0)
                return true;
            double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
            bool filter = CoplanarBoxFilter;
            if (filter) {
                piece_box(ot, out x0, out y0, out z0, out x1, out y1, out z1);
                bool any = false;
                foreach (int ui in src.Coplanar)
                    if (boxes_meet(boxes, ui, x0, y0, z0, x1, y1, z1)) {
                        any = true;
                        break;
                    }
                if (any == false)
                    return true;
            }
            bool representative = true;
            var c = new ExactMeshArrangement.CentroidQuery(arr, ot.A, ot.B, ot.C);
            foreach (int ui in src.Coplanar) {
                if (filter && boxes_meet(boxes, ui, x0, y0, z0, x1, y1, z1) == false)
                    continue;
                ++testsAcc;
                if (inside_coplanar(src, arr.Triangles[ui], ref c)) {
                    if (CoverMesh != null && on_left_out_edge(ot, src, ui, ref c) == false)
                        continue;
                    if (ui < ot.Source)
                        representative = false;
                    if (representative == false) {
                        if (stackOut != null)
                            stackOut.Clear();
                        continue;
                    }
                    if (stackOut == null)
                        stackOut = new List<int>(8);
                    if (stackOut.Count == 0)
                        stackOut.Add(ot.Source);
                    stackOut.Add(ui);
                }
            }
            return representative;
        }

        // RegionClipping: the stack lists every input triangle that contains the piece's centroid; a centroid on a flat edge of a region is in two
        // triangles of it, which are one member (one crossing of the stack): true if an earlier entry of the stack is in the region of triangle ti
        // (the source, the first entry, stands for its own region)
        bool region_listed_before(List<int> stack, int ti)
        {
            int r = arr.RegionKey(ti);
            foreach (int x in stack) {
                if (x == ti)
                    return false;
                if (arr.RegionKey(x) == r)
                    return true;
            }
            return false;
        }

        bool region_listed_before(int[] buf, int start, int count, int ti)
        {
            int r = arr.RegionKey(ti);
            for (int k = 0; k < count; ++k) {
                int x = buf[start + k];
                if (x == ti)
                    return false;
                if (arr.RegionKey(x) == r)
                    return true;
            }
            return false;
        }

        // #1630: the runs of pieces (start, end, as pairs in the list) of the input triangles that are walked: the pieces of a source are consecutive in the output,
        // and the arrangement kept the edge planes of its edges (RecordEdgeLines: it has at least CoplanarWalkMinCoplanar coplanar triangles)
        List<int> walked_sources(List<ExactMeshArrangement.OutputTriangle> output)
        {
            var runs = new List<int>();
            int n = output.Count;
            for (int s = 0; s < n; ) {
                int e = s + 1, source = output[s].Source;
                while (e < n && output[e].Source == source)
                    ++e;
                var src = arr.Triangles[source];
                if (e - s >= CoplanarWalkMinPieces && src.Coplanar.Count >= CoplanarWalkMinCoplanar && src.Coplanar.Count > 0 && arr.EdgeLinesOf(source) != null && arr.HasGhostClips(source) == false) {
                    runs.Add(s);
                    runs.Add(e);
                }
                s = e;
            }
            return runs;
        }

        [MethodImpl(JitHints.Optimize)]
        void coplanar_walk_compact(List<ExactMeshArrangement.OutputTriangle> output, int s, int e, double[] boxes, bool[] representative, out List<int> outPieces, out List<int> outData)
        {
            outPieces = new List<int>();
            outData = new List<int>();
            coplanar_walk(output, s, e, boxes, representative, null, false, outPieces, outData);
            if (outPieces.Count == 0) {
                outPieces = null;
                outData = null;
            }
        }

        /// <summary>
        /// #1630: the coplanar stacks of the pieces output[s .. e) of one input triangle: the first piece by the scan (coplanar_stack), the others from a neighbour across a
        /// shared edge. A coplanar triangle u contains a piece's centroid or not; two pieces that share an edge are on the same side of the boundary of u unless the
        /// edge lies on that boundary (the interiors of the two pieces and the edge's relative interior do not meet it: every segment of the boundary of u inside the
        /// source is a constraint of the triangulation, and an edge of a piece is on it only if it is a part of a constraint segment, and then the arrangement has
        /// recorded the edge plane of u for the edge), so the stack of the neighbour is the stack of the piece with the triangles whose edge planes are recorded for
        /// the edge tested again at the new centroid. The lists are built in ascending order as the scan builds them.
        /// </summary>
        [MethodImpl(JitHints.Optimize)]
        void coplanar_walk(List<ExactMeshArrangement.OutputTriangle> output, int s, int e, double[] boxes, bool[] representative, List<int>[] stack, bool keepNonRep, List<int> outPieces = null, List<int> outData = null)
        {
            int count = e - s, source = output[s].Source;
            var src = arr.Triangles[source];
            Dictionary<long, int[]> lines = arr.EdgeLinesOf(source);
            // the neighbours of each piece across its three edges (-1: none), and the key of the edge
            var neighbour = new int[3 * count];
            var edgeKey = new long[3 * count];
            var open = new Dictionary<long, int>(3 * count, EdgeKeyComparer.Instance);
            for (int i = 0; i < count; ++i) {
                ExactMeshArrangement.OutputTriangle ot = output[s + i];
                for (int k = 0; k < 3; ++k) {
                    int a = k == 0 ? ot.A : k == 1 ? ot.B : ot.C, b = k == 0 ? ot.B : k == 1 ? ot.C : ot.A;
                    long key = ExactMeshArrangement.EdgeKey(a, b);
                    int slot = 3 * i + k, other;
                    neighbour[slot] = -1;
                    edgeKey[slot] = key;
                    if (open.TryGetValue(key, out other)) {
                        neighbour[slot] = other / 3;
                        neighbour[other] = i;
                    }
                    else
                        open[key] = slot;
                }
            }
            List<int>[] walkStack = keepNonRep ? null : new List<int>[count];
            List<int> seed;
            representative[s] = coplanar_stack(s, output[s], boxes, out seed, true);
            if (keepNonRep)
                stack[s] = seed;
            else
                walkStack[0] = seed;
            var seen = new bool[count];
            var queue = new int[count];
            int head = 0, tail = 0;
            queue[tail++] = 0;
            seen[0] = true;
            long tests = 0;
            var members = new int[0];
            while (head < tail) {
                int p = queue[head++];
                for (int k = 0; k < 3; ++k) {
                    int q = neighbour[3 * p + k];
                    if (q < 0 || seen[q])
                        continue;
                    seen[q] = true;
                    queue[tail++] = q;
                    List<int> sp = keepNonRep ? stack[s + p] : walkStack[p];
                    int[] planes;
                    lines.TryGetValue(edgeKey[3 * p + k], out planes);
                    if (planes == null) {
                        // (no coplanar triangle has this edge on its boundary: the same side of every one of them)
                        List<int> copy = null;
                        if (sp != null) {
                            copy = new List<int>(sp.Count);
                            for (int m = 0; m < sp.Count; ++m)
                                copy.Add(sp[m]);
                        }
                        if (keepNonRep)
                            stack[s + q] = copy;
                        else
                            walkStack[q] = copy;
                        representative[s + q] = representative[s + p];
                        continue;
                    }
                    var oq = output[s + q];
                    var c = new ExactMeshArrangement.CentroidQuery(arr, oq.A, oq.B, oq.C);
                    // (the members of p's stack after the source, in ascending order, then the changes)
                    int size = sp == null ? 0 : sp.Count - 1;
                    if (members.Length < size + planes.Length)
                        members = new int[size + planes.Length];
                    for (int m = 0; m < size; ++m)
                        members[m] = sp[m + 1];
                    foreach (int ui in planes) {
                        // (a recorded plane is the edge plane of a clipped edge of u, so u is in src.Coplanar: clip_into adds it to the source's list whenever it adds a segment)
                        ++tests;
                        bool inside = inside_coplanar(src, arr.Triangles[ui], ref c);
                        int at = 0;
                        while (at < size && members[at] < ui)
                            ++at;
                        bool present = at < size && members[at] == ui;
                        if (inside && present == false) {
                            for (int m = size; m > at; --m)
                                members[m] = members[m - 1];
                            members[at] = ui;
                            ++size;
                        }
                        else if (inside == false && present) {
                            for (int m = at; m + 1 < size; ++m)
                                members[m] = members[m + 1];
                            --size;
                        }
                    }
                    if (size == 0) {
                        if (keepNonRep)
                            stack[s + q] = null;
                        else
                            walkStack[q] = null;
                        representative[s + q] = true;
                    }
                    else {
                        var list = new List<int>(size + 1);
                        list.Add(source);
                        for (int m = 0; m < size; ++m)
                            list.Add(members[m]);
                        if (keepNonRep)
                            stack[s + q] = list;
                        else
                            walkStack[q] = list;
                        representative[s + q] = members[0] > source;
                    }
                }
            }
            if (keepNonRep == false) {
                if (stack != null) {
                    for (int i = 0; i < count; ++i)
                        if (representative[s + i])
                            stack[s + i] = walkStack[i];
                } else if (outPieces != null) {
                    for (int i = 0; i < count; ++i) {
                        if (representative[s + i] && walkStack[i] != null) {
                            List<int> ws = walkStack[i];
                            outPieces.Add(s + i);
                            outData.Add(ws.Count);
                            for (int m = 0; m < ws.Count; ++m)
                                outData.Add(ws[m]);
                        }
                    }
                }
            }
            System.Threading.Interlocked.Add(ref coplanarTests, tests);
        }

        // #1047: per input triangle that has coplanar triangles (6 entries each: min x, y, z, max x, y, z; NaN for the others),
        // a box in grid coordinates that contains its exact corners, so the closed triangle; null where no triangle has
        // coplanar triangles (then coplanar_stack reads none). Serial: one pass over the triangles, cheap against the pieces
        [MethodImpl(JitHints.Optimize)]
        double[] coplanar_boxes()
        {
            int nt = arr.Triangles.Count;
            bool any = false;
            for (int t = 0; t < nt && any == false; ++t)
                any = arr.Triangles[t].Coplanar.Count > 0;
            if (any == false)
                return null;
            var boxes = new double[6 * nt];
            for (int t = 0; t < nt; ++t) {
                var T = arr.Triangles[t];
                if (T.Coplanar.Count == 0) {
                    for (int k = 0; k < 6; ++k)
                        boxes[6 * t + k] = double.NaN;
                    continue;
                }
                double x0, y0, z0, x1, y1, z1;
                points_box(T.Corners[0], T.Corners[1], T.Corners[2], out x0, out y0, out z0, out x1, out y1, out z1);
                boxes[6 * t] = x0; boxes[6 * t + 1] = y0; boxes[6 * t + 2] = z0;
                boxes[6 * t + 3] = x1; boxes[6 * t + 4] = y1; boxes[6 * t + 5] = z1;
            }
            return boxes;
        }

        // a box in grid coordinates that contains piece ot (its exact corners, so the closed triangle and its centroid)
        [MethodImpl(JitHints.Optimize)]
        void piece_box(ExactMeshArrangement.OutputTriangle ot, out double x0, out double y0, out double z0, out double x1, out double y1, out double z1)
        {
            points_box(ot.A, ot.B, ot.C, out x0, out y0, out z0, out x1, out y1, out z1);
        }

        // the box of the exact points a, b, c from their approximations and error bounds per coordinate (ApproxError), widened
        // so that the rounding of the bounds' sums cannot move them inside (a margin of 1e-9 of the error and 1e-14 of the
        // coordinate, far above the rounding of one subtraction, 2^-53 of the result); NaN coordinates (none in an
        // arrangement) make every comparison with the box false, which boxes_meet reads as meeting
        [MethodImpl(JitHints.Optimize)]
        void points_box(int a, int b, int c, out double x0, out double y0, out double z0, out double x1, out double y1, out double z1)
        {
            x0 = y0 = z0 = double.PositiveInfinity;
            x1 = y1 = z1 = double.NegativeInfinity;
            for (int k = 0; k < 3; ++k) {
                int id = k == 0 ? a : k == 1 ? b : c;
                Vector3d v = arr.Approx(id);
                double e = arr.ApproxError(id), lo, hi;
                widened(v.x, e, out lo, out hi); x0 = MathUtil.MinExact(x0, lo); x1 = MathUtil.MaxExact(x1, hi);
                widened(v.y, e, out lo, out hi); y0 = MathUtil.MinExact(y0, lo); y1 = MathUtil.MaxExact(y1, hi);
                widened(v.z, e, out lo, out hi); z0 = MathUtil.MinExact(z0, lo); z1 = MathUtil.MaxExact(z1, hi);
            }
        }

        // an interval [lo, hi] of doubles that contains [v - e, v + e] exactly (v a coordinate's approximation, e its error
        // bound): the bound and the coordinate widened by 1e-9 e + 1e-14 |v| + 1e-300, more than the rounding of the sums
        // (at most 2^-53 of their magnitude); NaN or infinite inputs give a NaN or infinite end (boxes_meet reads NaN as
        // meeting)
        [MethodImpl(JitHints.Optimize)]
        internal static void widened(double v, double e, out double lo, out double hi)
        {
            double m = e * (1 + 1e-9) + 1e-300 + 1e-14 * Math.Abs(v);
            lo = v - m;
            hi = v + m;
        }

        // whether the box of triangle u in boxes (coplanar_boxes) may meet the box (x0..z1): false only where they are
        // separated along an axis (a NaN anywhere gives true)
        [MethodImpl(JitHints.Optimize)]
        static bool boxes_meet(double[] boxes, int u, double x0, double y0, double z0, double x1, double y1, double z1)
        {
            int o = 6 * u;
            return !(boxes[o] > x1 || boxes[o + 3] < x0 || boxes[o + 1] > y1 || boxes[o + 4] < y0 || boxes[o + 2] > z1 || boxes[o + 5] < z0);
        }

        static readonly int[] noWinding = new int[0];

        // (#3507) the plane sides of the rays of 64 patches spread over firsts, scaled to all patches, against
        // CullDropSidesPerPiece per piece of the culled arrangement plus per triangle and box pair that the cull left out
        // (what the run without it has to pay on top); serial, so the same answer on every run
        bool rays_cost_more_than_the_cull_saves(int pieces, List<int>[] stack, CompactPieceStacks cStack, List<int> firsts, TriangleBoxTree closedTree, List<int> noOpen)
        {
            int samples = Math.Min(64, firsts.Count);
            long before = windingSides, beforeExact = windingExactSides;
            var candidates = new List<int>();
            for (int j = 0; j < samples; ++j) {
                int i = firsts[(int)((long)j * firsts.Count / samples)];
                List<int> st = cStack != null ? cStack.ToListOrNull(i) : stack[i];
                patch_winding(i, st, closedTree, noOpen, candidates);
            }
            long sides = windingSides - before;
            windingSides = before;
            windingExactSides = beforeExact;
            double scaled = (double)sides * firsts.Count / samples;
            // (the boxes are queried only where the rays are too dear for the pieces alone, and only up to the budget)
            double budget = CullDropSidesPerPiece == 0 ? double.MaxValue : (scaled - (double)CullDropSidesPerPiece * pieces) / CullLeftOutSides;
            return budget > 0 && scaled > 0 && arr.LeftOutByCull(budget) < budget;
        }

        // the nonzero winding numbers (pairs mesh, winding number) in front of piece i (a patch's first
        // representative piece) with its stack; candidates: a buffer
        [MethodImpl(JitHints.Optimize)]
        int[] patch_winding(int i, List<int> stack, TriangleBoxTree closedTree, List<int> openMeshes, List<int> candidates)
        {
            var ot = arr.Output[i];
            // (no error bound needed: the box corners are input doubles, the map from grid to input
            // coordinates is exact and its rounding to double monotone, so a point in the exact box rounds
            // into the double box; the pad only widens the query, front_winding tests the box exactly)
            // (the exact point and its doubles once per patch, not per candidate mesh; unreduced W > 0 avoids
            // GCD and arr.AddPoint shard locking, matching the other Center call sites)
            var center = new Center(centroid_point(ot, false));
            center.Input = arr.ToInputVector(center.P);
            Vector3d pv = center.Input;
            double pad = 1e-9 * (Math.Abs(pv.x) + Math.Abs(pv.y) + Math.Abs(pv.z)) + 1e-300;
            candidates.Clear();
            closedTree.Query(new AxisAlignedBox3d(pv - pad * Vector3d.One, pv + pad * Vector3d.One), candidates);
            // (only the closed meshes from the tree: an open mesh's box there is empty, but an infinite pad (coordinates near
            // 1e308) meets it too; the open meshes are evaluated on their own path, per piece, or by the caller's list)
            for (int k = candidates.Count - 1; k >= 0; --k)
                if (ExactWinding[candidates[k]] == false)
                    candidates.RemoveAt(k);
            candidates.AddRange(openMeshes);
            candidates.Sort();
            // (a generator per patch: the patches are evaluated in parallel)
            var rng = new FarRng(unchecked(Seed + 1000003 * i));
            var sparse = new List<int>();
            foreach (int m in candidates) {
                int wm;
                if (ExactWinding[m]) {
                    wm = front_winding(i, m, arr.Trees[m], rng, stack, center);
                } else {
                    wm = threshold_generalized(front_generalized_winding(i, m, stack));
                }
                if (wm != 0) {
                    sparse.Add(m);
                    sparse.Add(wm);
                }
            }
            return sparse.ToArray();
        }

        // Compact-stack counterpart of classify_decisions for closed inputs without open meshes, sheets, RecordStacks, or RetainClassification.
        // Mirrors classify_decisions identically while reading representative stacks from CompactPieceStacks without allocating List<int>[n].
        [MethodImpl(JitHints.Optimize)]
        void classify_decisions_compact(List<ExactMeshArrangement.OutputTriangle> output, CompactPieceStacks cStack, bool[] representative,
            int[] piecePatch, int[][] patchWinding, int nm, bool[] keep, bool[] flip)
        {
            int n = output.Count;
            bool[] outsideZeroOne = new bool[nm];
            int[][] front = RecordCertificate ? new int[n][] : null;
            bool[] alone = new bool[nm];
            bool askInsideOut = RefuseInsideOutInputs && WindingPredicate is null && TriangleWeights == null;
            insideOutEffect = null;

            int blocks = (WindingPredicate is null) ? ExactMeshEdgeGroups.Blocks(n) : 1;
            int per = ExactMeshEdgeGroups.Per(n, blocks);
            var blkOutside = new bool[blocks][];
            var blkAlone = new bool[blocks][];
            var blkInsideOut = (blocks > 1 && askInsideOut) ? new List<int>[blocks] : null;
            bool recordFront = front != null;
            bool parallel = blocks > 1;

            ExactMeshEdgeGroups.ForBlocks(blocks, [MethodImpl(JitHints.Optimize)] (int b) => {
                int lo = b * per, hi = Math.Min(n, lo + per);
                int[] winding = new int[nm];
                bool[] isTouched = new bool[nm];
                var touched = new List<int>();
                bool[] bOutside = parallel ? new bool[nm] : outsideZeroOne;
                bool[] bAlone = parallel ? new bool[nm] : alone;
                var negative = askInsideOut ? new List<int>() : null;
                int[] given = askInsideOut ? new int[nm] : null;
                int[] changeFront = (!parallel && askInsideOut) ? new int[nm] : null;
                int[] changeBack = (!parallel && askInsideOut) ? new int[nm] : null;
                List<int> bInsideOut = null;

                for (int i = lo; i < hi; ++i) {
                    if (representative[i] == false)
                        continue;
                    var ot = output[i];
                    int[] w = patchWinding[piecePatch[i]];
                    for (int k = 0; k < w.Length; k += 2)
                        dec_add(winding, isTouched, touched, w[k], w[k + 1]);
                    if (recordFront)
                        front[i] = (int[])winding.Clone();
                    foreach (int m in touched)
                        if (ExactWinding[m] && (winding[m] < 0 || winding[m] > 1)) {
                            bOutside[m] = true;
                            if (askInsideOut && winding[m] < 0 && negative.Contains(m) == false)
                                negative.Add(m);
                        }
                    bool inFront = inside(winding, touched);
                    int negativeInFront = askInsideOut ? negative.Count : 0;
                    bool frontTurned = negativeInFront > 0 ? dec_inside_turned(winding, touched, negative, given) : inFront;
                    if (frontTurned != inFront)
                        dec_note_alone(winding, isTouched, touched, negative, bAlone, inFront);

                    int[] sBuf; int sStart, sCount;
                    if (!cStack.TryGet(i, out sBuf, out sStart, out sCount)) {
                        dec_add(winding, isTouched, touched, ot.Mesh, arr.WeightOf(ot.Source));
                    } else {
                        for (int sk = 0; sk < sCount; ++sk) {
                            int ti = sBuf[sStart + sk];
                            var U = arr.Triangles[ti];
                            if (RegionClipping && region_listed_before(sBuf, sStart, sCount, ti))
                                continue;
                            int dot = same_plane_normal_dot_sign(ot.Source, ti);
                            dec_add(winding, isTouched, touched, U.Mesh, (dot > 0) ? arr.WeightOf(ti) : -arr.WeightOf(ti));
                        }
                    }
                    foreach (int m in touched)
                        if (ExactWinding[m] && (winding[m] < 0 || winding[m] > 1)) {
                            bOutside[m] = true;
                            if (askInsideOut && winding[m] < 0 && negative.Contains(m) == false)
                                negative.Add(m);
                        }
                    bool inBack = inside(winding, touched);
                    keep[i] = inFront != inBack;
                    flip[i] = inFront;
                    if (askInsideOut && negative.Count > 0) {
                        bool backTurned = dec_inside_turned(winding, touched, negative, given);
                        if (backTurned != inBack)
                            dec_note_alone(winding, isTouched, touched, negative, bAlone, inBack);
                        if (frontTurned != inFront || backTurned != inBack) {
                            if (parallel) {
                                (bInsideOut ?? (bInsideOut = new List<int>())).Add(i);
                            } else {
                                int changedFront = (frontTurned ? 1 : 0) - (inFront ? 1 : 0), changedBack = (backTurned ? 1 : 0) - (inBack ? 1 : 0);
                                for (int k = 0; k < negative.Count; ++k) {
                                    changeFront[negative[k]] = k < negativeInFront ? changedFront : 0;
                                    changeBack[negative[k]] = winding[negative[k]] < 0 ? changedBack : 0;
                                }
                                add_inside_out_effect(ot, cStack.ToListOrNull(i), changeFront, changeBack, negative, bAlone);
                            }
                        }
                        negative.Clear();
                    }
                    foreach (int m in touched) {
                        winding[m] = 0;
                        isTouched[m] = false;
                    }
                    touched.Clear();
                }

                if (parallel) {
                    blkOutside[b] = bOutside;
                    blkAlone[b] = bAlone;
                    if (blkInsideOut != null)
                        blkInsideOut[b] = bInsideOut;
                }
            });

            if (parallel) {
                for (int b = 0; b < blocks; ++b) {
                    bool[] bo = blkOutside[b], ba = blkAlone[b];
                    for (int m = 0; m < nm; ++m) {
                        if (bo[m]) outsideZeroOne[m] = true;
                        if (ba[m]) alone[m] = true;
                    }
                }
                if (blkInsideOut != null) {
                    bool anyIo = false;
                    for (int b = 0; b < blocks; ++b)
                        if (blkInsideOut[b] != null) { anyIo = true; break; }
                    if (anyIo) {
                        int[] winding = new int[nm];
                        bool[] isTouched = new bool[nm];
                        var touched = new List<int>();
                        var negative = new List<int>();
                        int[] given = new int[nm], changeFront = new int[nm], changeBack = new int[nm];
                        for (int b = 0; b < blocks; ++b) {
                            List<int> list = blkInsideOut[b];
                            if (list == null)
                                continue;
                            for (int li = 0; li < list.Count; ++li) {
                                int i = list[li];
                                var ot = output[i];
                                int[] w = patchWinding[piecePatch[i]];
                                for (int k = 0; k < w.Length; k += 2)
                                    dec_add(winding, isTouched, touched, w[k], w[k + 1]);
                                foreach (int m in touched)
                                    if (ExactWinding[m] && winding[m] < 0 && negative.Contains(m) == false)
                                        negative.Add(m);
                                bool inFront = inside(winding, touched);
                                int negativeInFront = negative.Count;
                                bool frontTurned = negativeInFront > 0 ? dec_inside_turned(winding, touched, negative, given) : inFront;
                                int[] sBuf; int sStart, sCount;
                                if (!cStack.TryGet(i, out sBuf, out sStart, out sCount)) {
                                    dec_add(winding, isTouched, touched, ot.Mesh, arr.WeightOf(ot.Source));
                                } else {
                                    for (int sk = 0; sk < sCount; ++sk) {
                                        int ti = sBuf[sStart + sk];
                                        var U = arr.Triangles[ti];
                                        if (RegionClipping && region_listed_before(sBuf, sStart, sCount, ti))
                                            continue;
                                        int dot = same_plane_normal_dot_sign(ot.Source, ti);
                                        dec_add(winding, isTouched, touched, U.Mesh, (dot > 0) ? arr.WeightOf(ti) : -arr.WeightOf(ti));
                                    }
                                }
                                foreach (int m in touched)
                                    if (ExactWinding[m] && winding[m] < 0 && negative.Contains(m) == false)
                                        negative.Add(m);
                                bool inBack = inside(winding, touched);
                                bool backTurned = dec_inside_turned(winding, touched, negative, given);
                                int changedFront = (frontTurned ? 1 : 0) - (inFront ? 1 : 0), changedBack = (backTurned ? 1 : 0) - (inBack ? 1 : 0);
                                for (int k = 0; k < negative.Count; ++k) {
                                    changeFront[negative[k]] = k < negativeInFront ? changedFront : 0;
                                    changeBack[negative[k]] = winding[negative[k]] < 0 ? changedBack : 0;
                                }
                                add_inside_out_effect(ot, cStack.ToListOrNull(i), changeFront, changeBack, negative, alone);
                                negative.Clear();
                                foreach (int m in touched) {
                                    winding[m] = 0;
                                    isTouched[m] = false;
                                }
                                touched.Clear();
                            }
                        }
                    }
                }
            }

            classifiedWithoutEffect = new List<int>();
            CertificateFront = front;
            WindingOutsideZeroOneOfInput = outsideZeroOne;
        }
    }

    /// <summary>
    /// Compact primitive-array storage for per-piece coplanar stacks (replaces List&lt;int&gt;[n] and per-piece List&lt;int&gt; heap objects).
    /// Uses a sparse lookup dictionary when fewer than 1/16 of pieces have stacks, or a flat int[n] offset table otherwise,
    /// backed by a single flat int[] slab of length-prefixed stack slices.
    /// </summary>
    internal sealed class CompactPieceStacks
    {
        public readonly bool Empty;
        readonly int[] denseOff;
        readonly Dictionary<int, int> sparseOff;
        readonly int[] data;

        CompactPieceStacks()
        {
            Empty = true;
        }

        CompactPieceStacks(int[] denseOff, Dictionary<int, int> sparseOff, int[] data)
        {
            this.denseOff = denseOff;
            this.sparseOff = sparseOff;
            this.data = data;
            Empty = false;
        }

        public static readonly CompactPieceStacks None = new CompactPieceStacks();

        public bool IsSparse => sparseOff != null;

        public static CompactPieceStacks Build(int n, List<int>[] blkPieces, List<int>[] blkData, List<int>[] walkPieces, List<int>[] walkData)
        {
            int totalNonNull = 0;
            int totalInts = 0;
            if (blkPieces != null) {
                for (int b = 0; b < blkPieces.Length; ++b) {
                    if (blkPieces[b] != null) {
                        totalNonNull += blkPieces[b].Count;
                        totalInts += blkData[b].Count;
                    }
                }
            }
            if (walkPieces != null) {
                for (int w = 0; w < walkPieces.Length; ++w) {
                    if (walkPieces[w] != null) {
                        totalNonNull += walkPieces[w].Count;
                        totalInts += walkData[w].Count;
                    }
                }
            }
            if (totalNonNull == 0)
                return None;

            var data = new int[totalInts];
            bool useSparse = n >= 4096 && (long)totalNonNull * 16L < n;
            int[] dense = useSparse ? null : new int[n];
            Dictionary<int, int> sparse = useSparse ? new Dictionary<int, int>(totalNonNull) : null;
            if (dense != null) {
                for (int i = 0; i < n; ++i)
                    dense[i] = -1;
            }

            int cur = 0;
            if (blkPieces != null) {
                for (int b = 0; b < blkPieces.Length; ++b) {
                    List<int> bp = blkPieces[b];
                    if (bp == null || bp.Count == 0)
                        continue;
                    List<int> bd = blkData[b];
                    int di = 0;
                    for (int k = 0; k < bp.Count; ++k) {
                        int p = bp[k];
                        int len = bd[di];
                        if (dense != null) dense[p] = cur;
                        else sparse[p] = cur;
                        data[cur++] = len;
                        for (int j = 0; j < len; ++j)
                            data[cur++] = bd[di + 1 + j];
                        di += 1 + len;
                    }
                }
            }
            if (walkPieces != null) {
                for (int w = 0; w < walkPieces.Length; ++w) {
                    List<int> wp = walkPieces[w];
                    if (wp == null || wp.Count == 0)
                        continue;
                    List<int> wd = walkData[w];
                    int di = 0;
                    for (int k = 0; k < wp.Count; ++k) {
                        int p = wp[k];
                        int len = wd[di];
                        if (dense != null) dense[p] = cur;
                        else sparse[p] = cur;
                        data[cur++] = len;
                        for (int j = 0; j < len; ++j)
                            data[cur++] = wd[di + 1 + j];
                        di += 1 + len;
                    }
                }
            }
            return new CompactPieceStacks(dense, sparse, data);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public int OffsetOf(int piece)
        {
            if (Empty) return -1;
            if (denseOff != null) return denseOff[piece];
            int off;
            return sparseOff.TryGetValue(piece, out off) ? off : -1;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool HasStack(int piece) => OffsetOf(piece) >= 0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool TryGet(int piece, out int[] buf, out int start, out int count)
        {
            int off = OffsetOf(piece);
            if (off < 0) {
                buf = null; start = 0; count = 0;
                return false;
            }
            buf = data;
            count = data[off];
            start = off + 1;
            return true;
        }

        [MethodImpl(JitHints.Optimize)]
        public bool SameStack(int a, int b)
        {
            if (Empty) return true;
            int oa = OffsetOf(a);
            int ob = OffsetOf(b);
            if (oa < 0 && ob < 0) return true;
            if (oa < 0 || ob < 0) return false;
            int len = data[oa];
            if (len != data[ob]) return false;
            for (int k = 1; k <= len; ++k)
                if (data[oa + k] != data[ob + k])
                    return false;
            return true;
        }

        public List<int> ToListOrNull(int piece)
        {
            int[] buf; int start, count;
            if (!TryGet(piece, out buf, out start, out count))
                return null;
            var res = new List<int>(count);
            for (int k = 0; k < count; ++k)
                res.Add(buf[start + k]);
            return res;
        }
    }
}
