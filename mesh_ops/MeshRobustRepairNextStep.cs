using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// A sentence for the user on what to try next, "" if nothing is known to help. Text only: no result depends on it. So far NextStepWrapInput: the repair was refused, or its result has lost surface or a body
        /// (OuterSurface, OpenSurface or Body in ResultLosses), and the input has a wide opening, an open sheet or a long seam whose two sides do not join exactly. Not after a refusal with another cause (eg coordinates out of range, a filled hollow space, parts far apart),
        /// after a cancel, where a wrap of the file is on, has failed or cannot fit (WrapInput = SurfaceFilesAndFailures; parts far apart), or where the caller allows none (WrapInput = None, AlphaWrapFallback, NewSurfaceFallback, RefuseOpenSurfaces)
        /// </summary>
        public string NextStep { get; private set; } = "";
        /// <summary> NextStep: the wrap of the file as given goes around what a repair cannot close: wide openings, open sheets, parts that do not join exactly </summary>
        /// <summary> (run branch) what the step for hollow spaces did </summary>
        public static readonly List<string> Trace = new List<string>();
        /// <summary> (run branch) how often a moved copy of a wall was turned where it lies </summary>
        public double CopiesTurned => Trace.FindAll(t => t == "turned").Count;
        public const string NextStepWrapInput = "the file has wide openings, open sheets or parts that do not join exactly, which a repair cannot close or keep reliably. Next step: MeshRobustRepair.WrapInput = InputWraps.SurfaceFilesAndFailures gives an outer shape "
            + "that follows the file in place of the repair: a solid around its surfaces, with thin walls where the file is open. It closes narrow gaps (up to about 0.7 % of the diagonal) and can fill rooms with small doors";

        // NextStep: a wide opening, in diagonals of the input. (the repair closes smaller ones well, and the wrap makes a hollow body of a solid with one)
        internal const double WideOpeningShare = 0.05;
        // the reasons of a refusal that have nothing to do with openings: the next step would hide them. (not LostFarOpenPart: the wrap keeps an open part wherever it fits)
        static readonly string[] OtherCauses = { ScaleNotFinite, OutsideRange, NoArea, HollowFilled, InsideOutPartLost, NestingAmbiguous, ScaleDisparity, LostFarPart, OpenSurfaceInput, OpenSurfaceLost };

        // the last question, in the working frame, about the result that stands. losses: those that WrapInput = SurfaceFilesAndFailures asks for (without the single lost pieces found after it)
        string next_step(DMesh3 given, bool ok, Losses losses)
        {
            if ((ok && (losses & (Losses.OuterSurface | Losses.OpenSurface | Losses.Body)) == 0) || given == null || given.TriangleCount == 0 || InputWrapReason != "" || wrapOfFileFailed)
                return "";
            if (WrapInput == InputWraps.SurfaceFilesAndFailures || WrapInput == InputWraps.None || AlphaWrapFallback == false || NewSurfaceFallback == false || RefuseOpenSurfaces)
                return "";
            foreach (string cause in OtherCauses)
                if (ok == false && ResultReason.Contains(cause))
                    return "";
            double diagonal = MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            if (wrap_fits(given, diagonal) == false)
                return "";
            // (the reason LostFarOpenPart names an open part itself, however small: eg loose leaves)
            bool open = (ok == false && ResultReason.Contains(LostFarOpenPart)) || has_opening_wider_than(given, WideOpeningShare * diagonal);
            return open && CancelF() == false ? NextStepWrapInput : "";
        }

        // is there a closed walk of open edges with an opening wider than this? The width is four times the area (of the vector area, so a bent rim reads a little small) by the length: the diameter of a round hole,
        // twice the width of a slit, 0 for a crack. An edge is open if one triangle alone has it, by the positions of the corners: files store triangles loose, turned or twice, and bodies that touch share edges. A seam whose sides have different points, or points that differ in the last digits, reads as open too: the wrap closes it
        internal static bool has_opening_wider_than(DMesh3 m, double width)
        {
            var ids = new Dictionary<Vector3d, int>();
            var at = new List<Vector3d>();
            var known = new HashSet<Index3i>();
            var count = new Dictionary<Index2i, int>();
            var edges = new List<Index2i>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tri = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tri[k]) + Vector3d.Zero;     // (-0 as 0)
                    if (ids.TryGetValue(p, out int id) == false) {
                        ids[p] = id = at.Count;
                        at.Add(p);
                    }
                    tri[k] = id;
                }
                if (tri.a == tri.b || tri.b == tri.c || tri.c == tri.a)
                    continue;
                int low = Math.Min(tri.a, Math.Min(tri.b, tri.c)), high = Math.Max(tri.a, Math.Max(tri.b, tri.c));
                if (known.Add(new Index3i(low, tri.a + tri.b + tri.c - low - high, high)) == false)
                    continue;
                for (int k = 0; k < 3; ++k) {
                    int a = tri[k], b = tri[(k + 1) % 3];
                    var e = new Index2i(Math.Min(a, b), Math.Max(a, b));
                    if (count.TryGetValue(e, out int n) == false)
                        edges.Add(e);
                    count[e] = n + 1;
                }
            }
            edges.RemoveAll(e => count[e] != 1);
            var edgesAt = new Dictionary<int, List<int>>();
            for (int i = 0; i < edges.Count; ++i)
                for (int k = 0; k < 2; ++k) {
                    if (edgesAt.TryGetValue(edges[i][k], out List<int> list) == false)
                        edgesAt[edges[i][k]] = list = new List<int>();
                    list.Add(i);
                }
            var used = new bool[edges.Count];
            for (int first = 0; first < edges.Count; ++first) {
                if (used[first])
                    continue;
                used[first] = true;
                int start = edges[first].a, v = edges[first].b;
                Vector3d last = at[v] - at[start], area = Vector3d.Zero;
                double length = last.Length;
                while (v != start) {
                    // (an edge once walked is not asked again)
                    List<int> list = edgesAt[v];
                    while (list.Count > 0 && used[list[list.Count - 1]])
                        list.RemoveAt(list.Count - 1);
                    if (list.Count == 0)
                        break;
                    int edge = list[list.Count - 1];
                    used[edge] = true;
                    v = edges[edge].a == v ? edges[edge].b : edges[edge].a;
                    Vector3d p = at[v] - at[start];
                    area += 0.5 * last.Cross(p);
                    length += (p - last).Length;
                    last = p;
                }
                if (4 * area.Length > width * length)
                    return true;
            }
            return false;
        }
    }
}
