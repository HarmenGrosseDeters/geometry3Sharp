using System.Collections.Generic;
using System.Diagnostics;

namespace g3
{
    /// <summary> Splits a boundary walk at the vertices it passes more than once, for MeshBoundaryLoops and MeshRegionBoundaryLoops </summary>
    internal static class BoundarySubloops
    {
        /// <summary>
        /// The simple loops of a closed walk that passes some vertices more than once (bowties): the shortest part between two passes of one
        /// is cut out first. loopV is changed. Returns null if the bowties are interleaved, so that no such part exists.
        /// </summary>
        internal static List<EdgeLoop> Extract(DMesh3 mesh, List<int> loopV, List<int> loopE, List<int> bowties)
        {
            List<EdgeLoop> subs = new List<EdgeLoop>();

            List<int> dupes = new List<int>();
            foreach (int bv in bowties) {
                if (count_in_list(loopV, bv) > 1)
                    dupes.Add(bv);
            }

            if (dupes.Count == 0) {
                subs.Add(new EdgeLoop(mesh) {
                    Vertices = loopV.ToArray(), Edges = loopE.ToArray(), BowtieVertices = bowties.ToArray()
                });
                return subs;
            }

            while (dupes.Count > 0) {
                int bi = 0, bv = 0;
                int start_i = -1, end_i = -1;
                int bv_shortest = -1;
                int shortest = int.MaxValue;
                for (; bi < dupes.Count; ++bi) {
                    bv = dupes[bi];
                    if (is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i)) {
                        int len = count_span(loopV, start_i, end_i);
                        if (len < shortest) {
                            bv_shortest = bv;
                            shortest = len;
                        }
                    }
                }
                if (bv_shortest == -1)
                    return null;
                if (bv != bv_shortest) {
                    bv = bv_shortest;
                    is_simple_bowtie_loop(loopV, dupes, bv, out start_i, out end_i);
                }

                Debug.Assert(loopV[start_i] == bv && loopV[end_i] == bv);

                EdgeLoop loop = new EdgeLoop(mesh);
                loop.Vertices = extract_span(loopV, start_i, end_i, true);
                loop.Edges = EdgeLoop.VertexLoopToEdgeLoop(mesh, loop.Vertices);
                loop.BowtieVertices = bowties.ToArray();
                subs.Add(loop);

                if (count_in_list(loopV, bv) < 2)
                    dupes.Remove(bv);
            }

            int nLeft = 0;
            for (int i = 0; i < loopV.Count; ++i) {
                if (loopV[i] != -1)
                    nLeft++;
            }
            if (nLeft > 0) {
                EdgeLoop loop = new EdgeLoop(mesh);
                loop.Vertices = new int[nLeft];
                int vi = 0;
                for (int i = 0; i < loopV.Count; ++i) {
                    if (loopV[i] != -1)
                        loop.Vertices[vi++] = loopV[i];
                }
                loop.Edges = EdgeLoop.VertexLoopToEdgeLoop(mesh, loop.Vertices);
                loop.BowtieVertices = bowties.ToArray();
                subs.Add(loop);
            }

            return subs;
        }

        // find a part of the walk between two passes of bowtieV that follow each other, without another vertex passed twice
        static bool is_simple_bowtie_loop(List<int> loopV, List<int> bowties, int bowtieV, out int start_i, out int end_i)
        {
            int first = find_index(loopV, 0, bowtieV);
            start_i = first;
            end_i = first;
            while (true) {
                int next = find_index(loopV, start_i + 1, bowtieV);
                end_i = (next == -1) ? first : next;        // the last part runs over the end of the list
                if (is_simple_path(loopV, bowties, bowtieV, start_i, end_i))
                    return true;
                if (next == -1)
                    return false;
                start_i = next;
            }
        }

        static bool is_simple_path(List<int> loopV, List<int> bowties, int bowtieV, int i1, int i2)
        {
            int N = loopV.Count;
            for (int i = i1; i != i2; i = (i + 1) % N) {
                int vi = loopV[i];
                if (vi == -1)
                    continue;
                if (vi != bowtieV && bowties.Contains(vi))
                    return false;
            }
            return true;
        }

        static int[] extract_span(List<int> loop, int i0, int i1, bool bMarkInvalid)
        {
            int num = count_span(loop, i0, i1);
            int[] a = new int[num];
            int ai = 0;
            int N = loop.Count;
            for (int i = i0; i != i1; i = (i + 1) % N) {
                if (loop[i] != -1) {
                    a[ai++] = loop[i];
                    if (bMarkInvalid)
                        loop[i] = -1;
                }
            }
            return a;
        }

        static int count_span(List<int> l, int i0, int i1)
        {
            int c = 0;
            int N = l.Count;
            for (int i = i0; i != i1; i = (i + 1) % N) {
                if (l[i] != -1)
                    c++;
            }
            return c;
        }

        static int find_index(List<int> loop, int start, int item)
        {
            for (int i = start; i < loop.Count; ++i)
                if (loop[i] == item)
                    return i;
            return -1;
        }

        static int count_in_list(List<int> loop, int item)
        {
            int c = 0;
            for (int i = 0; i < loop.Count; ++i)
                if (loop[i] == item)
                    c++;
            return c;
        }
    }
}
