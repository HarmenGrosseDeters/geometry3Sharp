// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;
using g3.CoreMathPort;

namespace g3
{
    // the domain of the refinement: hull, carving, region tags and dropped input
    public sealed partial class QualityMesh2
    {
        internal sealed partial class Refiner
        {
            static int Next(int e) => e % 3 == 2 ? e - 2 : e + 1;
            static long Key(int a, int c) => a < c ? ((long)a << 32) | (uint)c : ((long)c << 32) | (uint)a;

            /// <summary> vertex v lies on a hull chain: one of its constrained edges carries a hull source </summary>
            bool OnHullChain(int v)
            {
                foreach (int e in k.Star(v)) {
                    if (k.Seg[e] < 0) continue;
                    foreach (int src in k.Sources[k.Seg[e]]) if (b.sources[src].Hull) return true;
                }
                return false;
            }

            bool InDomain(int t) => k.Tag[t] >= 0 && !k.IsGhost(t);

            /// <summary> per vertex: in a triangle of the domain </summary>
            bool[] DomainVertices()
            {
                var result = new bool[k.VertexCount];
                for (int t = 0; t < k.TriangleSlots; ++t)
                    if (InDomain(t)) for (int j = 0; j < 3; ++j) result[k.V[3 * t + j]] = true;
                return result;
            }

            /// <summary>
            /// No silent deletion: a part of the domain narrower than the automatic tolerance can vanish in refinement (a sliver tail of a
            /// hull domain whose sides merged: the hull flood or the carve takes its triangles, and its input points and segments end up in
            /// no triangle; the oracle excuses a part whose twice area is at most tube times perimeter, OracleReport.VanishedPoints /
            /// VanishedSegments). Reported here: the input points in the domain before refinement and in no triangle after it, and the
            /// input segments with such an end point (a segment that only crosses a vanished part and keeps both ends is not named). The
            /// mesh is unchanged. (Off the snap grid; on it, the
            /// "snap grid:" diagnostics report collapsed and pinched parts.)
            /// </summary>
            void ReportDropped(bool[] domainBefore)
            {
                var domainAfter = DomainVertices();
                var points = new List<int>();
                for (int i = 0; i < b.n; ++i) {
                    int v = b.KV(i);
                    if (v < domainBefore.Length && domainBefore[v] && !domainAfter[v]) points.Add(i);
                }
                var droppedPoint = new HashSet<int>(points);
                var segments = new List<int>();
                var input = b.input.Segments ?? new List<Mesh2Segment>();
                for (int si = 0; si < input.Count; ++si) {
                    if (droppedPoint.Contains(input[si].A) || droppedPoint.Contains(input[si].B))
                        segments.Add(si);
                }
                if (points.Count == 0 && segments.Count == 0) return;
                b.DroppedInputPoints = points.ToArray();
                b.DroppedInputSegments = segments.ToArray();
                string List(List<int> ids) => ids.Count <= 20 ? string.Join(", ", ids) : string.Join(", ", ids.Take(20)) + ", ...";
                b.diagnostics.Add(points.Count + " input points are in no triangle (and " + segments.Count + " input segments end at one): their part of the domain is "
                    + "narrower than the automatic tolerance and vanished in refinement (points " + List(points) + "; segments " + List(segments) + ")");
            }

            /// <summary>
            /// the input segments (no ring, no hull source) with a constrained edge that has no domain triangle on either side and lies on
            /// the domain's boundary (the edge also carries a ring or hull source): a part that collapsed onto its boundary. A free
            /// segment outside the domain shares no edge with the boundary along that piece and does not count.
            /// </summary>
            HashSet<int> SegmentsWithoutArea()
            {
                var result = new HashSet<int>();
                int domainRings = b.outerRings + b.holeRings;
                for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                    int f = k.H[e];
                    if (f < e || k.Seg[e] < 0 || InDomain(e / 3) || InDomain(f / 3)) continue;
                    var srcs = k.Sources[k.Seg[e]];
                    if (!srcs.Any(src => b.sources[src].Hull || b.sources[src].Ring >= 0 && b.sources[src].Ring < domainRings)) continue;
                    foreach (int src in srcs) if (b.sources[src].Ring < 0 && !b.sources[src].Hull) result.Add(src);
                }
                return result;
            }

            /// <summary> test hook: constraints lifted and vertices deleted by carves, summed over runs on this thread </summary>
            [ThreadStatic] internal static long LiftedForTests, CarvedForTests;

            /// <summary>
            /// Removes what lies outside the domain before refinement (spec Q7: a hole removes everything inside its ring; O2: the
            /// output's triangles are judged against the output's vertices, owner 2026-11-03). A constraint with the outside on both
            /// sides is lifted if it is a piece of free segments (rings stay), and the triangulation made constrained Delaunay again across
            /// it; then every made vertex (a crossing, a hot pixel centre that snap rounding added) whose triangles all lie outside is
            /// deleted. Input points stay. Left in place, such content
            /// was split by the conforming queue, encroached on the domain's segments and blocked split points on the grid (T15),
            /// though nothing of it reaches the output.
            /// </summary>
            void CarveOutside()
            {
                var lifted = new List<long>();
                for (int e = 0; e < 3 * k.TriangleSlots; ++e) {
                    int f = k.H[e];
                    if (f < e || k.Seg[e] < 0) continue;
                    int t = e / 3, u = f / 3;
                    if (k.IsGhost(t) || k.IsGhost(u) || k.Tag[t] >= 0 || k.Tag[u] >= 0) continue;
                    // only pieces of free segments: a ring's edges stay, also where both sides are outside (a hole reaching beyond the
                    // outer ring, D5), so that ring parity (InsideFromScratch, the tag check) still sees every ring
                    if (k.Sources[k.Seg[e]].Any(src => b.sources[src].Ring >= 0)) continue;
                    k.UnconstrainSlice(e);
                    lifted.Add(Key(k.V[e], k.V[Next(e)]));
                }
                if (lifted.Count == 0) return;
                LiftedForTests += lifted.Count;
                k.RestoreDelaunay(lifted);
                // made vertices: those of the constrained phase, and on the grid the hot pixel centres snap rounding appended (input
                // points stay); DeleteVertex refuses a vertex on a constraint, on the hull, or with a triangle inside the domain
                int firstMadeInput = snap?.InputCount ?? int.MaxValue;
                for (int v = firstMadeInput == int.MaxValue ? k.N + 1 : 0; v < k.VertexCount; ++v)
                    if (v != k.Infinite && OutsideOnly(v) && k.DeleteVertex(v, firstMadeInput)) ++CarvedForTests;
            }

            bool OutsideOnly(int v)
            {
                bool any = false;
                foreach (int e in k.Star(v)) {
                    int t = e / 3;
                    if (k.IsGhost(t) || k.Tag[t] >= 0) return false;
                    any = true;
                }
                return any;
            }

            bool HasRegionArea()
            {
                foreach (var r in b.input.Regions ?? new List<Mesh2Region>()) if (r != null && r.MaxArea != null) return true;
                return false;
            }

            /// <summary> without outer rings the hull is the boundary (D13): its edges become constraints, so it does not grow </summary>
            ConstrainedTriangulation2Result ConstrainHull()
            {
                if (b.outerRings > 0 || b.OuterRingsCollapsed || b.ClassifyTriangle != null) return null;
                var pieces = new List<ConstrainedDelaunayMesh2.Builder.Piece>();
                // (on the grid the hull edges came in as snapped segments, hull sources already: only the flood below)
                for (int t = 0; t < k.TriangleSlots && !b.HullFromSegments; ++t) {
                    if (!k.IsGhost(t)) continue;
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        if (k.V[e] == k.Infinite || k.V[Next(e)] == k.Infinite || k.Seg[e] >= 0) continue;
                        // each hull edge its own source with its coordinates, so that splits are computed on the original edge
                        // e runs along the ghost, the domain on its right: stored reversed, the domain is on the left of A -> B
                        int a0 = k.V[Next(e)], b0 = k.V[e];
                        var pa0 = k.Pts[a0]; var pb0 = k.Pts[b0];
                        b.sources.Add(new ConstrainedDelaunayMesh2.Source { Ring = -1, Hull = true, AX = pa0.x, AY = pa0.y, BX = pb0.x, BY = pb0.y, VA = a0, VB = b0, Input = -1 });
                        pieces.Add(new ConstrainedDelaunayMesh2.Builder.Piece { U = a0, W = b0, Sources = new List<int> { b.sources.Count - 1 } });
                    }
                }
                // through the builder's piece insertion: a vertex within the tolerance of a hull edge becomes a vertex of the boundary
                // (O11; a point a few ulps inside a hull edge would otherwise encroach it for ever)
                var pending = new Stack<ConstrainedDelaunayMesh2.Builder.Piece>();
                long guard = 0;
                foreach (var piece in pieces) {
                    pending.Push(piece);
                    while (pending.Count > 0) {
                        if (++guard > 100000 + 16L * pieces.Count) return b.Fail(Triangulation2FailureKind.NodingLimit, null, "the hull edges did not settle");
                        var failure = b.InsertPiece(pending.Pop(), pending);
                        if (failure != null) return failure;
                    }
                }
                // what lies between such a boundary chain and the old hull edge is outside: reachable from a ghost without crossing a constraint
                var queue = new Queue<int>();
                for (int t = 0; t < k.TriangleSlots; ++t) if (k.IsGhost(t)) queue.Enqueue(t);
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        if (k.Seg[e] >= 0) continue;
                        int t2 = k.H[e] / 3;
                        if (k.IsGhost(t2) || k.Tag[t2] < 0) continue;
                        k.Tag[t2] = -1;
                        queue.Enqueue(t2);
                    }
                }
                return null;
            }

            /// <summary>
            /// the triangles of the domain, and the constrained edges that may be encroached: of the domain, and with Conforming of every
            /// triangle, since there a vertex anywhere encroaches (Encroached), and a constraint inside a hole that is encroached and left
            /// as it is hides a vertex across the hole from the domain's edges (found with the grid fuzz with holes: a segment inside a
            /// hole, between a hole edge and a vertex on the opposite hole edge, left the domain not Delaunay across the hole)
            /// </summary>
            void QueueAll()
            {
                for (int t = 0; t < k.TriangleSlots; ++t) {
                    if (InDomain(t)) triangles.Enqueue(t);
                    if (options.Conforming ? !k.IsGhost(t) : InDomain(t)) QueueEdges(t);
                }
            }

            void QueueEdges(int t)
            {
                for (int j = 0; j < 3; ++j) {
                    int e = 3 * t + j;
                    if (k.Seg[e] >= 0) segments.Enqueue(Key(k.V[e], k.V[Next(e)]));
                }
            }

            /// <summary> the piece a split lifted: its sources, its ends, and the tags on its left and right before the split </summary>
            struct LiftedPiece
            {
                internal List<int> Sources;
                internal Vector2d U, W;
                internal int Left, Right;
            }

            int TagOf(int t) => k.IsGhost(t) ? -1 : k.Tag[t];

            /// <summary> the tag the triangle of half-edge h takes from the lifted piece, if h lies on it; int.MinValue otherwise </summary>
            int TagFromPiece(int h, LiftedPiece? lifted)
            {
                if (lifted == null || k.Seg[h] < 0) return int.MinValue;
                var piece = lifted.Value;
                // only an edge with exactly the piece's sources: one that also carries another constraint (a split point that rounded
                // onto a constraint through the same end, at a tiny angle) closed the wedge between them, and its sides need not have
                // the tags the piece's sides had (found with the corpus run, earcut's water-huge)
                var own = k.Sources[k.Seg[h]];
                if (own.Count != piece.Sources.Count) return int.MinValue;
                foreach (int s in own) if (!piece.Sources.Contains(s)) return int.MinValue;
                // on the lifted piece: both ends between its ends (the pieces of a split lie on it, the other pieces of its source do not)
                // (in a scale by a power of two: the squares do not underflow at small magnitudes)
                var d0 = piece.W - piece.U;
                int ex = ScaleOf(d0.x, d0.y, 0, 0);
                var d = ScaleB(d0, -ex); double l2 = d.LengthSquared;
                var a = ScaleB(k.Point(k.V[h]) - piece.U, -ex); var c = ScaleB(k.Point(k.V[Next(h)]) - piece.U, -ex);
                double ta = a.Dot(d), tc = c.Dot(d);
                double slack = l2 * 1e-9;
                if (ta < -slack || tc < -slack || ta > l2 + slack || tc > l2 + slack) return int.MinValue;
                return (c - a).Dot(d) > 0 ? piece.Left : piece.Right;
            }

            /// <summary>
            /// tests only: after operations compare the tags with domain membership computed from scratch (slow). Per thread, so
            /// that a test switching it on does not reach meshers that other tests run in parallel (refinement runs on the calling thread)
            /// </summary>
            [ThreadStatic] internal static bool CheckTagsForTests;
            /// <summary> tests only: splits that rerouted a piece through a vertex already there (counted per thread) </summary>
            [ThreadStatic] internal static long ReroutesForTests;
            string lastOperation;
            long operations;

            // tests only: the check recomputes the domain from scratch, so it is quadratic in the number of operations when it runs after
            // each one. On meshes of this many triangles or more it runs after operations 1, 2, 4, 8, ... and at the end of refinement (a wrong tag that heals between two checks goes unseen there; smaller meshes are checked after every operation)
            const int DenseCheckBelowTriangles = 2000;

            void CheckTags()
            {
                ++operations;
                if (!CheckTagsForTests || (b.input.HoleSeeds?.Count ?? 0) > 0 || b.ClassifyTriangle != null) return;
                if (k.TriangleSlots >= DenseCheckBelowTriangles && (operations & (operations - 1)) != 0) return;
                CheckTagsNow();
            }

            void CheckTagsNow()
            {
                if (!CheckTagsForTests || (b.input.HoleSeeds?.Count ?? 0) > 0 || b.ClassifyTriangle != null) return;
                var inside = b.InsideFromScratch();
                // The rule "a ghost neighbour counts as outside" in Collect reads -1 and not the ghost's stored tag, because every ghost's tag
                // is -1; with that invariant the two are the same (so are ignoring the ghost, since the sliver is also tagged from the sides
                // of the lifted piece: both mutants survive the tag tests, evidence in the PR #447). A change that breaks it fails here.
                for (int t = 0; t < inside.Length; ++t)
                    if (k.IsGhost(t) && k.Tag[t] != -1)
                        throw new InvalidOperationException("tag of ghost triangle " + t + " is " + k.Tag[t] + ", not -1, after operation " + operations + ": " + lastOperation);
                for (int t = 0; t < inside.Length; ++t)
                    if (!k.IsGhost(t) && (k.Tag[t] >= 0) != inside[t])
                        throw new InvalidOperationException("tag of triangle " + t + " (" + string.Join(" ", new[] { k.V[3 * t], k.V[3 * t + 1], k.V[3 * t + 2] }.Select(q => q + "=(" + k.Pts[q].x.ToString("R") + ", " + k.Pts[q].y.ToString("R") + ")")) + ") is " + k.Tag[t]
                            + ", inside " + inside[t] + ", edges constrained " + k.Seg[3 * t] + " " + k.Seg[3 * t + 1] + " " + k.Seg[3 * t + 2]
                            + ", neighbour tags " + TagOf(k.H[3 * t] / 3) + " " + TagOf(k.H[3 * t + 1] / 3) + " " + TagOf(k.H[3 * t + 2] / 3)
                            + ", after operation " + operations + ": " + lastOperation);
            }

            int[] collectMark = new int[0], collectPrevTag = new int[0];
            int collectGen;
            readonly List<int> collectDirty = new List<int>();
            readonly Queue<int> collectQueue = new Queue<int>();

            /// <summary> after an insertion: the rewritten triangles may be bad, their constrained edges encroached </summary>
            void Collect(LiftedPiece? lifted = null)
            {
                // Tags change only across constraints. A split briefly lifts the constraint of the piece it splits, and the flips around
                // it may then cross the boundary, so the rewritten triangles take their tags anew: from the unchanged triangles they are
                // joined to by unconstrained edges (a breadth-first search into the rewritten region), and from the sides of the
                // pieces of the lifted piece, which keep the tags its sides had (a small hole or region enclosed by constraints has no
                // unchanged neighbour through an unconstrained edge; found by the review of M3). Any other rewritten triangle keeps its tag.
                int slots = k.TriangleSlots;
                if (collectMark.Length < slots) {
                    int cap = Math.Max(slots, 2 * collectMark.Length);
                    Array.Resize(ref collectMark, cap);
                    Array.Resize(ref collectPrevTag, cap);
                }
                int gen = NextGeneration(ref collectGen, collectMark);
                var dirty = collectDirty; dirty.Clear();
                var kDirty = k.Dirty;
                // (a slot a deletion freed after it was written is past the end now)
                for (int di = 0; di < kDirty.Count; ++di) {
                    int t = kDirty[di];
                    if (t >= slots || k.IsGhost(t) || collectMark[t] == gen) continue;
                    collectMark[t] = gen;
                    collectPrevTag[t] = k.Tag[t];
                    k.Tag[t] = int.MinValue;
                    dirty.Add(t);
                }
                var queue = collectQueue; queue.Clear();
                for (int di = 0; di < dirty.Count; ++di) {
                    int t = dirty[di];
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        int fromPiece = TagFromPiece(e, lifted);
                        if (fromPiece != int.MinValue) {
                            if (k.Tag[t] == int.MinValue) { k.Tag[t] = fromPiece; queue.Enqueue(t); }
                            continue;
                        }
                        if (k.Seg[e] >= 0) continue;
                        int t2 = k.H[e] / 3;
                        if (k.Tag[t2] == int.MinValue) continue;
                        // a ghost counts as an unchanged neighbour outside: a sliver left between a rerouted boundary piece and the old,
                        // now unconstrained hull edge is outside the domain (found with M3, F-39)
                        int tag = k.IsGhost(t2) ? -1 : k.Tag[t2];
                        if (k.Tag[t] == int.MinValue) { k.Tag[t] = tag; queue.Enqueue(t); }
                    }
                }
                while (queue.Count > 0) {
                    int t = queue.Dequeue();
                    for (int j = 0; j < 3; ++j) {
                        int e = 3 * t + j;
                        if (k.Seg[e] >= 0) continue;
                        int t2 = k.H[e] / 3;
                        if (k.IsGhost(t2) || k.Tag[t2] != int.MinValue) continue;
                        k.Tag[t2] = k.Tag[t];
                        queue.Enqueue(t2);
                    }
                }
                for (int di = 0; di < dirty.Count; ++di) {
                    int t = dirty[di];
                    if (k.Tag[t] == int.MinValue) k.Tag[t] = collectPrevTag[t];
                }
                CheckTags();
                for (int di = 0; di < kDirty.Count; ++di) {
                    int t = kDirty[di];
                    if (t >= slots || k.IsGhost(t)) continue;
                    triangles.Enqueue(t);
                    QueueEdges(t);
                }
                kDirty.Clear();
            }
        }
    }
}
