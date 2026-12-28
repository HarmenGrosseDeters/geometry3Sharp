using System;
using System.Collections.Generic;
using System.Globalization;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Threading;

namespace g3
{
    // material of a cell from its winding vector
    public sealed partial class ExactMeshPartition
    {
        // the walls of the regions that an input goes round the wrong way: a piece with such a region of the input on one side only, seen from the other side
        static void add_inside_out(List<KeptPiece>[] walls, ExactMeshArrangement.OutputTriangle ot, int[] wFront, int[] wBack)
        {
            for (int m = 0; m < wFront.Length; ++m) {
                bool front = wFront[m] < 0;
                if (front == wBack[m] < 0) continue;
                if (walls[m] == null) walls[m] = new List<KeptPiece>();
                walls[m].Add(new KeptPiece { Tri = front ? new Index3i(ot.A, ot.C, ot.B) : new Index3i(ot.A, ot.B, ot.C), BackMat = 1, FrontMat = 0 });
            }
        }

        void compute_back_winding(ExactMeshArrangement arr, ExactMeshArrangement.OutputTriangle ot, int[] wFront, List<int> st, int[] wBack)
        {
            int nm = wFront.Length;
            for (int m = 0; m < nm; ++m)
                wBack[m] = wFront[m];
            if (st == null) {
                wBack[ot.Mesh] += 1;
                return;
            }
            var src = arr.Triangles[ot.Source];
            for (int k = 0; k < st.Count; ++k) {
                int ti = st[k];
                if (RegionClipping && region_listed_before(arr, st, ti))
                    continue;
                var U = arr.Triangles[ti];
                int dot = ExactLimbSigns.Dot(src.NX, src.NY, src.NZ, U.NX, U.NY, U.NZ);
                wBack[U.Mesh] += (dot > 0) ? 1 : -1;
            }
        }

        static bool[] winding_to_mask(int[] w)
        {
            int nm = w.Length;
            bool any = false;
            for (int m = 0; m < nm; ++m)
                if (w[m] > 0) { any = true; break; }
            if (!any) return null;
            var mask = new bool[nm];
            for (int m = 0; m < nm; ++m)
                mask[m] = w[m] > 0;
            return mask;
        }

        static void add_unique_mask(List<MaskEntry> list, Dictionary<int, List<int>> buckets, bool[] mask)
        {
            int h = 17;
            for (int m = 0; m < mask.Length; ++m)
                h = unchecked(h * 31 + (mask[m] ? 1 : 0));
            List<int> bucket;
            if (buckets.TryGetValue(h, out bucket)) {
                for (int bi = 0; bi < bucket.Count; ++bi) {
                    bool[] cur = list[bucket[bi]].Mask;
                    bool eq = true;
                    for (int m = 0; m < mask.Length; ++m)
                        if (cur[m] != mask[m]) { eq = false; break; }
                    if (eq) return;
                }
            } else {
                bucket = new List<int>(1);
                buckets[h] = bucket;
            }
            bucket.Add(list.Count);
            list.Add(new MaskEntry { Mask = mask });
        }

        static int find_mask_id(List<MaskEntry> sorted, bool[] mask)
        {
            int lo = 0, hi = sorted.Count - 1;
            var key = new MaskEntry { Mask = mask };
            while (lo <= hi) {
                int mid = (lo + hi) >> 1;
                int c = sorted[mid].CompareTo(key);
                if (c == 0) return mid + 1;
                if (c < 0) lo = mid + 1; else hi = mid - 1;
            }
            return 0;
        }

        int eval_material_direct(int[] w)
        {
            int nm = w.Length;
            if (Rule == PartitionMaterialRule.LowestIndexWins) {
                for (int m = 0; m < nm; ++m)
                    if (w[m] > 0) return m + 1;
                return 0;
            }
            if (Rule == PartitionMaterialRule.HighestIndexWins) {
                for (int m = nm - 1; m >= 0; --m)
                    if (w[m] > 0) return m + 1;
                return 0;
            }
            return MaterialOf((int[])w.Clone());
        }
    }
}
