using System;

namespace g3
{
    public partial class Remesher
    {
        /// <summary>
        /// (GuardedRemesh, redoCollapsedParts) per vertex id: the part of the input it comes from, -1 for none or for a vertex of several parts. A
        /// split gives its new vertex the part of the edge; collapses and flips stay within a part
        /// </summary>
        internal int[] PartOfVertex;

        /// <summary> (GuardedRemesh) with PartOfVertex, per part: a cap of the target edge length of its edges (infinite: none) </summary>
        internal double[] PartEdgeLength;

        // (a vertex that the caller added is of no part)
        int part_of(int v) => v < PartOfVertex.Length ? PartOfVertex[v] : -1;

        void set_part_of_split(int vNew, int a, int b, int c)
        {
            int part = part_of(a) >= 0 ? part_of(a) : part_of(b) >= 0 ? part_of(b) : part_of(c);
            if (part < 0)       // (an open part, below -1)
                part = Math.Min(part_of(a), Math.Min(part_of(b), part_of(c)));
            int n = PartOfVertex.Length;
            if (vNew >= n) {
                Array.Resize(ref PartOfVertex, Math.Max(vNew + 1, 2 * n));
                for (int v = n; v < PartOfVertex.Length; ++v)
                    PartOfVertex[v] = -1;
            }
            PartOfVertex[vNew] = part;
        }

        void cap_by_part(int a, int b, ref double minLen, ref double maxLen)
        {
            int part = part_of(a) >= 0 ? part_of(a) : part_of(b);
            if (part < 0)
                return;
            minLen = Math.Min(minLen, 0.66 * PartEdgeLength[part]);
            maxLen = Math.Min(maxLen, 1.33 * PartEdgeLength[part]);
        }
    }
}
