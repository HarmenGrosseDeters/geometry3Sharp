using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    internal sealed partial class DoubledParts
    {
        /// <summary>
        /// Walls of a part that face out of it on one piece of an edge and into it on another one. Beside a wall that is not split at a corner in the middle of its edge the part can lie on one side below that
        /// corner and on the other side above it. The walls then close up over their edges, but one of the two pieces is inside out, and a boolean would leave it out without a word. No choice of the two sides
        /// is right for such a wall: it would have to be split. Only a triangle without area makes such an edge (it joins the long one to the short ones), so other parts are not looked at
        /// </summary>
        static List<int> TwistedWalls(Patch part, List<Group> groups, Dictionary<Index2i, List<int>> edges, List<Vector3d> points, int[] face)
        {
            var twisted = new List<int>();
            HashSet<int> own = null;
            SolidBooleanPipeline.ResultCheck.WindingNumber winding = null;
            var seen = new HashSet<Index2i>();
            // (such a triangle need not belong to the part: it can be a patch of its own)
            foreach (int l in part.Triangles)
                for (int j = 0; j < 3; ++j) {
                    Index2i e = MeshRobustRepairRepeats.Edge(groups[l].Corners, j);
                    if (seen.Add(e) && edges[e].Exists(o => IsLine(groups[o].Corners, points)))
                        AlongLine(e);
                }
            return twisted;

            void AlongLine(Index2i e)
            {
                if (own == null) {
                    own = new HashSet<int>(part.Triangles);
                    winding = new SolidBooleanPipeline.ResultCheck.WindingNumber(MeshOf(part, groups, points, face));
                }
                List<Index2i> line = OnLine(e, groups, edges, points, new List<int>());
                seen.UnionWith(line);
                Index2i along = Longest(line, points);
                Vector3d a = points[along.a], b = points[along.b];
                double at(int p) => (points[p] - a).Dot(b - a) / a.DistanceSquared(b);
                var ends = new List<double>();
                foreach (Index2i f in line) {
                    ends.Add(at(f.a));
                    ends.Add(at(f.b));
                }
                ends.Sort();
                foreach (Index2i f in line)
                    foreach (int t in edges[f])
                        if (own.Contains(t) && IsLine(groups[t].Corners, points) == false && IsTwisted(t, f, at(f.a), at(f.b), ends, winding, groups, points))
                            twisted.Add(t);
            }
        }

        // is the part behind triangle t beside one piece of its edge e, and in front of it beside another one? (from, to: the ends of the edge on its line, ends: all corners there)
        static bool IsTwisted(int t, Index2i e, double from, double to, List<double> ends, SolidBooleanPipeline.ResultCheck.WindingNumber winding, List<Group> groups, List<Vector3d> points)
        {
            Vector3d a = points[e.a], b = points[e.b], c = points[ThirdCorner(groups[t].Corners, e)];
            bool behind = false, before = false;
            double low = Math.Min(from, to), high = Math.Max(from, to), last = low;
            int first = ends.BinarySearch(low);
            for (int k = Math.Max(first, 0); k < ends.Count && last < high; ++k) {
                if (!(ends[k] - last > AroundEdge.Touches))
                    continue;
                // (the piece of the triangle over this piece of the edge)
                Vector3d p = Vector3d.Lerp(a, b, (last - from) / (to - from)), q = Vector3d.Lerp(a, b, (ends[k] - from) / (to - from));
                bool full(int side) => Math.Abs(winding.At(Beside(p, q, c, side))) > 0.5;
                // (beside an edge with only one piece there is nothing to compare)
                if (last == low && high - ends[k] <= AroundEdge.Touches)
                    return false;
                if (full(-1))
                    behind = behind || full(1) == false;
                else
                    before = before || full(1);
                if (behind && before)
                    return true;
                last = ends[k];
            }
            return false;
        }

        // a closed part of two pieces that are as large, one of them inside out: it encloses nothing in sum, but it is no flat sheet
        static bool HoldsNothingByHalves(Patch p, List<Group> groups, Dictionary<Index2i, List<int>> edges, List<Vector3d> points, int[] face)
        {
            var one = new Patch { Triangles = p.Triangles, Turn = p.Triangles.ConvertAll(_ => 1) };
            return TwistedWalls(one, groups, edges, points, face).Count > 0;
        }

        // the longest of these edges
        static Index2i Longest(List<Index2i> line, List<Vector3d> points)
        {
            Index2i longest = line[0];
            foreach (Index2i f in line)
                if (points[f.a].DistanceSquared(points[f.b]) > points[longest.a].DistanceSquared(points[longest.b]))
                    longest = f;
            return longest;
        }
    }
}
