using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using System.Diagnostics;

// Box tree: the sorted and parallel top-down builds and the bottom-up build from one-rings
namespace g3
{
    public partial class DMeshAABBTree3
    {
        class AxisComp : IComparer<Vector3d>
        {
            public int Axis = 0;
            // Compares by Height, Length, and Width.
            public int Compare(Vector3d a, Vector3d b) {
                return a[Axis].CompareTo(b[Axis]);
            }
        }

        // returns box id

        class boxes_set
        {
            public DVector<int> box_to_index = new DVector<int>();
            public DVector<Vector3d> box_centers = new DVector<Vector3d>();
            public DVector<Vector3d> box_extents = new DVector<Vector3d>();
            public DVector<int> index_list = new DVector<int>();
            public int iBoxCur = 0;
            public int iIndicesCur = 0;

            public void Reserve(int boxCap, int indexCap)
            {
                box_to_index.Reserve(boxCap);
                box_centers.Reserve(boxCap);
                box_extents.Reserve(boxCap);
                index_list.Reserve(indexCap);
            }
        }

        int split_tri_set_sorted(int[] triangles, Vector3d[] centers, int iStart, int iCount, int depth, int minTriCount,
            boxes_set tris, boxes_set nodes, out AxisAlignedBox3d box)
        {
            box = AxisAlignedBox3d.Empty;
            int iBox = -1;

            if ( iCount < minTriCount ) {
                // append new triangles box
                iBox = tris.iBoxCur++;
                tris.box_to_index.insert(tris.iIndicesCur, iBox);

                tris.index_list.insert(iCount, tris.iIndicesCur++);
                for (int i = 0; i < iCount; ++i) {
                    tris.index_list.insert(triangles[iStart+i], tris.iIndicesCur++);
                    box.Contain(mesh.GetTriBounds(triangles[iStart + i]));
                }

                tris.box_centers.insert(box.Center, iBox);
                tris.box_extents.insert(box.Extents, iBox);
                
                return -(iBox+1);
            }

            AxisComp c = new AxisComp() { Axis = depth % 3 };
            Array.Sort(centers, triangles, iStart, iCount, c);
            int mid = iCount / 2;
            int n0 = mid;
            int n1 = iCount - mid;

            // create child boxes
            AxisAlignedBox3d box1;
            int child0 = split_tri_set_sorted(triangles, centers, iStart, n0, depth + 1, minTriCount, tris, nodes, out box);
            int child1 = split_tri_set_sorted(triangles, centers, iStart+mid, n1, depth + 1, minTriCount, tris, nodes, out box1);
            box.Contain(box1);

            // append new box
            iBox = nodes.iBoxCur++;
            nodes.box_to_index.insert(nodes.iIndicesCur, iBox);

            nodes.index_list.insert(child0, nodes.iIndicesCur++);
            nodes.index_list.insert(child1, nodes.iIndicesCur++);

            nodes.box_centers.insert(box.Center, iBox);
            nodes.box_extents.insert(box.Extents, iBox);

            return iBox;
        }

        // The same tree as split_tri_set_midpoint(.., 0, count, 0, ..) makes, box by box, on several threads: the large sets are split one level after the other, the sets of a
        // level at once; the small ones that are left are built at once, each into boxes of its own; and these are put together in the order of the recursion.
        const int ParallelBuildSet = 8192;
        internal bool BuildOnOneThread;      // (tests; the same tree)
        class build_set { public int Start, Count, Depth, Root; public build_set Low, High; public boxes_set Tris, Nodes; public AxisAlignedBox3d Box; }

        int split_tri_set_parallel(int[] triangles, Vector3d[] centers, int count, int minTriCount, boxes_set tris, boxes_set nodes, out AxisAlignedBox3d box)
        {
            var root = new build_set { Count = count };
            var level = new List<build_set> { root };
            var small = new List<build_set>();
            int limit = Math.Max(ParallelBuildSet, minTriCount);
            while (level.Count > 0) {
                List<build_set> now = level;
                gParallel.ForEach(Interval1i.Range(now.Count), (k) => {
                    build_set s = now[k];
                    if (s.Count <= limit) return;
                    int n0 = split_midpoint(triangles, centers, s.Start, s.Count, s.Depth);
                    s.Low = new build_set { Start = s.Start, Count = n0, Depth = s.Depth + 1 };
                    s.High = new build_set { Start = s.Start + n0, Count = s.Count - n0, Depth = s.Depth + 1 };
                });
                level = new List<build_set>();
                foreach (build_set s in now) {
                    if (s.Low == null) small.Add(s);
                    else { level.Add(s.Low); level.Add(s.High); }
                }
            }
            gParallel.ForEach(Interval1i.Range(small.Count), (k) => {
                build_set s = small[k];
                s.Tris = new boxes_set(); s.Nodes = new boxes_set();
                s.Root = split_tri_set_midpoint(triangles, centers, s.Start, s.Count, s.Depth, minTriCount, s.Tris, s.Nodes, out s.Box);
            });
            // Pre-size tris to exact final leaf+internal size (build_top_down appends nodes into tris) and nodes to exact internal size.
            int totalLeafBoxes = 0, totalLeafIndices = 0;
            int totalNodeBoxes = Math.Max(0, small.Count - 1), totalNodeIndices = 2 * Math.Max(0, small.Count - 1);
            foreach (build_set s in small) {
                totalLeafBoxes += s.Tris.iBoxCur;
                totalLeafIndices += s.Tris.iIndicesCur;
                totalNodeBoxes += s.Nodes.iBoxCur;
                totalNodeIndices += s.Nodes.iIndicesCur;
            }
            tris.Reserve(totalLeafBoxes + totalNodeBoxes, totalLeafIndices + totalNodeIndices);
            nodes.Reserve(totalNodeBoxes, totalNodeIndices);
            return join_sets(root, tris, nodes, out box);
        }

        // (as deep as there are levels of large sets)
        static int join_sets(build_set s, boxes_set tris, boxes_set nodes, out AxisAlignedBox3d box)
        {
            if (s.Low == null) {
                int triBox = tris.iBoxCur, triIndex = tris.iIndicesCur, nodeBox = nodes.iBoxCur, nodeIndex = nodes.iIndicesCur;
                for (int i = 0; i < s.Tris.iBoxCur; ++i) append_box(tris, s.Tris.box_to_index[i] + triIndex, s.Tris.box_centers[i], s.Tris.box_extents[i]);
                for (int i = 0; i < s.Tris.iIndicesCur; ++i) tris.index_list.insert(s.Tris.index_list[i], tris.iIndicesCur++);
                for (int i = 0; i < s.Nodes.iBoxCur; ++i) append_box(nodes, s.Nodes.box_to_index[i] + nodeIndex, s.Nodes.box_centers[i], s.Nodes.box_extents[i]);
                for (int i = 0; i < s.Nodes.iIndicesCur; ++i) {
                    int child = s.Nodes.index_list[i];
                    nodes.index_list.insert(child < 0 ? child - triBox : child + nodeBox, nodes.iIndicesCur++);
                }
                box = s.Box;
                return s.Root < 0 ? s.Root - triBox : s.Root + nodeBox;
            }
            AxisAlignedBox3d box1;
            int child0 = join_sets(s.Low, tris, nodes, out box), child1 = join_sets(s.High, tris, nodes, out box1);
            box.Contain(box1);
            int iBox = append_box(nodes, nodes.iIndicesCur, box.Center, box.Extents);
            nodes.index_list.insert(child0, nodes.iIndicesCur++);
            nodes.index_list.insert(child1, nodes.iIndicesCur++);
            return iBox;
        }

        static int append_box(boxes_set set, int index, Vector3d center, Vector3d extents)
        {
            int iBox = set.iBoxCur++;
            set.box_to_index.insert(index, iBox); set.box_centers.insert(center, iBox); set.box_extents.insert(extents, iBox);
            return iBox;
        }









        // strategy here is:
        //  1) partition triangles by vertex one-rings into leaf boxes
        //      1a) first pass where we skip one-rings that have < 3 free tris
        //      1b) second pass where we handle any missed tris
        //  2) sequentially combine N leaf boxes into (N/2 + N%2) layer 2 boxes
        //  3) repeat until layer K has only 1 box, which is root of tree
        void build_by_one_rings(ClusterPolicy ePolicy)
        {
            box_to_index = new DVector<int>();
            box_centers = new DVector<Vector3d>();
            box_extents = new DVector<Vector3d>();
            int iBoxCur = 0;

            index_list = new DVector<int>();
            int iIndicesCur = 0;

            // replace w/ BitArray ?
            byte[] used_triangles = new byte[mesh.MaxTriangleID];
            Array.Clear(used_triangles, 0, used_triangles.Length);

            // temporary buffer
            int nMaxEdgeCount = mesh.GetMaxVtxEdgeCount();
            int[] temp_tris = new int[2*nMaxEdgeCount];

            // first pass: cluster by one-ring, but if # of free tris
            //  in a ring is small (< 3), push onto spill list to try again,
            //  because those tris might be picked up by a bigger cluster
            DVector<int> spill = new DVector<int>();
            foreach ( int vid in mesh.VertexIndices() ) {
                int tCount = add_one_ring_box(vid, used_triangles, temp_tris,
                    ref iBoxCur, ref iIndicesCur, spill, 3);
                if (tCount < 3)
                    spill.Add(vid);
            }

            // second pass: check any spill vertices. Most are probably gone 
            // now, but a few stray triangles might still exist
            int N = spill.Length;
            for ( int si = 0; si < N; ++si ) {
                int vid = spill[si];
                add_one_ring_box(vid, used_triangles, temp_tris,
                    ref iBoxCur, ref iIndicesCur, null, 0);
            }


            // [RMS] test code to make sure each triangle is in exactly one list
            //foreach ( int tid in mesh.TriangleIndices() ) {
            //    int n = used_triangles[tid];
            //    if (n != 1)
            //        Util.gBreakToDebugger();
            //}

            // keep track of where triangle lists end
            triangles_end = iIndicesCur;

            // this defines ClusterPolicy.Default
            //ClusterFunctionType clusterF = cluster_boxes;
            //ClusterFunctionType clusterF = cluster_boxes_matrix;
            ClusterFunctionType clusterF = cluster_boxes_nearsearch;

            if (ePolicy == ClusterPolicy.Fastest)
                clusterF = cluster_boxes;
            else if (ePolicy == ClusterPolicy.MinimalVolume)
                clusterF = cluster_boxes_matrix;
            else if (ePolicy == ClusterPolicy.FastVolumeMetric)
                clusterF = cluster_boxes_nearsearch;

            // ok, now repeatedly cluster current layer of N boxes into N/2 + N%2 boxes,
            // until we hit a 1-box layer, which is root of the tree
            int nPrevEnd = iBoxCur;
            int nLayerSize = clusterF(0, iBoxCur, ref iBoxCur, ref iIndicesCur);
            int iStart = nPrevEnd;
            int iCount = iBoxCur - nPrevEnd;
            while ( nLayerSize > 1 ) {
                nPrevEnd = iBoxCur;
                nLayerSize = clusterF(iStart, iCount, ref iBoxCur, ref iIndicesCur);
                iStart = nPrevEnd;
                iCount = iBoxCur - nPrevEnd;
            }

            root_index = iBoxCur - 1;
        }



        // Appends a box that contains free triangles in one-ring of vertex vid.
        // If tri count is < spill threshold, push onto spill list instead.
        // Returns # of free tris found.
        int add_one_ring_box(int vid, byte[] used_triangles, int[] temp_tris, 
            ref int iBoxCur, ref int iIndicesCur,
            DVector<int> spill, int nSpillThresh )
        {
            // collect free triangles
            int num_free = 0;
            foreach ( int tid in mesh.VtxTrianglesItr(vid) ) {
                if ( used_triangles[tid] == 0 ) 
                    temp_tris[num_free++] = tid;
            }

            // none free, get out
            if (num_free == 0)
                return 0;

            // if we only had a couple free triangles, wait and see if
            // they get picked up by another vert
            if (num_free < nSpillThresh) {
                spill.Add(vid);
                return num_free;
            }

            // append new box
            AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
            int iBox = iBoxCur++;
            box_to_index.insert(iIndicesCur, iBox);

            index_list.insert(num_free, iIndicesCur++);
            for (int i = 0; i < num_free; ++i) {
                index_list.insert(temp_tris[i], iIndicesCur++);
                used_triangles[temp_tris[i]]++;     // incrementing for sanity check below, just need to set to 1
                box.Contain(mesh.GetTriBounds(temp_tris[i]));
            }

            box_centers.insert(box.Center, iBox);
            box_extents.insert(box.Extents, iBox);
            return num_free;
        }


        public delegate int ClusterFunctionType(int iStart, int iCount, ref int iBoxCur, ref int iIndicesCur);

        // Turn a span of N boxes into N/2 boxes, by pairing boxes
        // Except, of course, if N is odd, then we get N/2+1, where the +1
        // box has a single child box (ie just a copy).
        // [TODO] instead merge that extra box into on of parents? Reduces tree depth by 1
        int cluster_boxes(int iStart, int iCount, ref int iBoxCur, ref int iIndicesCur)
        {
            int[] indices = new int[iCount];
            for (int i = 0; i < iCount; ++i)
                indices[i] = iStart + i;

            int nDim = 0;
            Array.Sort(indices, (a, b) => {
                double axis_min_a = box_centers[a][nDim] - box_extents[a][nDim];
                double axis_min_b = box_centers[b][nDim] - box_extents[b][nDim];
                return (axis_min_a == axis_min_b) ? 0 :
                            (axis_min_a < axis_min_b) ? -1 : 1;
            });

            int nPairs = iCount / 2;
            int nLeft = iCount - 2 * nPairs;

            // this is dumb! but lets us test the rest...
            for ( int pi = 0; pi < nPairs; pi++ ) {
                int i0 = indices[2*pi];
                int i1 = indices[2*pi + 1];

                Vector3d center, extent;
                get_combined_box(i0, i1, out center, out extent);

                // append new box
                int iBox = iBoxCur++;
                box_to_index.insert(iIndicesCur, iBox);

                index_list.insert(i0+1, iIndicesCur++);
                index_list.insert(i1+1, iIndicesCur++);

                box_centers.insert(center, iBox);
                box_extents.insert(extent, iBox);
            }

            // [todo] could we merge with last other box? need a way to tell
            //   that there are 3 children though...could use negative index for that?
            if ( nLeft > 0 ) {
                if (nLeft > 1)
                    Util.gBreakToDebugger();
                int iLeft = indices[2*nPairs];
                duplicate_box(iLeft, ref iBoxCur, ref iIndicesCur);
            }

            return nPairs + nLeft;
        }






        // Turn a span of N boxes into N/2 boxes, by pairing boxes
        // Except, of course, if N is odd, then we get N/2+1, where the +1
        // box has a single child box (ie just a copy).
        // [TODO] instead merge that extra box into on of parents? Reduces tree depth by 1
        int cluster_boxes_nearsearch(int iStart, int iCount, ref int iBoxCur, ref int iIndicesCur)
        {
            int[] indices = new int[iCount];
            for (int i = 0; i < iCount; ++i)
                indices[i] = iStart + i;

            Func<int, int, double> boxMetric = combined_box_volume;

            // sort indices by x axis
            // cycling axes (ie at each depth) seems to produce much worse results...
            int nDim = 0;
            Array.Sort(indices, (a, b) => {
                double axis_min_a = box_centers[a][nDim] - box_extents[a][nDim];
                double axis_min_b = box_centers[b][nDim] - box_extents[b][nDim];
                return (axis_min_a == axis_min_b) ? 0 :
                            (axis_min_a < axis_min_b) ? -1 : 1;
            });

            int nPairs = iCount / 2;
            int nLeft = iCount - 2 * nPairs;

            // bounded greedy clustering. 
            // Search ahead next N boxes in sorted-by-axis list, and find
            // the one that creates minimal box metric when combined with us.
            int N = Math.Max(1, BottomUpClusterLookahead);
            for ( int pi = 0; pi < iCount-1; pi++ ) {
                int i0 = indices[pi];
                if (i0 < 0)
                    continue;
                int nStop = Math.Min(N, iCount - pi - 1);
                // the first of the cheapest boxes that are not paired yet (a volume can overflow to infinity: still a box to pair with)
                int pj = -1;
                double best = 0;
                for ( int k = 0; k < nStop; ++k ) {
                    int ik = indices[pi + k + 1];
                    if (ik < 0)
                        continue;
                    double cost = boxMetric(i0, ik);
                    if (pj < 0 || cost < best) {
                        pj = pi + k + 1;
                        best = cost;
                    }
                }
                if (pj < 0)
                    continue;
                int i1 = indices[pj];

                Vector3d center, extent;
                get_combined_box(i0, i1, out center, out extent);

                // append new box
                int iBox = iBoxCur++;
                box_to_index.insert(iIndicesCur, iBox);

                index_list.insert(i0+1, iIndicesCur++);
                index_list.insert(i1+1, iIndicesCur++);

                box_centers.insert(center, iBox);
                box_extents.insert(extent, iBox);

                indices[pi] = -(indices[pi]+1);
                indices[pj] = -(indices[pj]+1);
            }

            // [todo] could we merge with last other box? need a way to tell
            //   that there are 3 children though...could use negative index for that?
            if (nLeft > 0) {
                int iLeft = -1;
                for (int i = 0; iLeft < 0 && i < indices.Length; ++i)
                    if (indices[i] >= 0)
                        iLeft = indices[i];
                duplicate_box(iLeft, ref iBoxCur, ref iIndicesCur);
            }

            return nPairs + nLeft;
        }








        // the first of the smallest values above the diagonal, among the rows and columns with indices[i] >= 0 (the boxes that are
        // not paired yet). A value can be infinite (a volume that overflows)
        static void find_smallest_upper(double[,] m, int[] indices, out int ii, out int jj)
        {
            ii = jj = -1;
            double v = 0;
            for (int i = 0; i < indices.Length; ++i) {
                if (indices[i] < 0)
                    continue;
                for (int j = i+1; j < indices.Length; ++j) {
                    if (indices[j] >= 0 && (ii < 0 || m[i,j] < v)) {
                        v = m[i, j];
                        ii = i;
                        jj = j;
                    }
                }
            }
        }


        // greedy-optimal clustering of boxes. Compute all-pairs distance matrix, and 
        // then incrementally pull out minimal pairs. This does a great job but it
        // gets insanely slow because the all-pairs matrix takes too long...
        //   (actually the real cost is probably find_smallest_upper_matrix, which maybe
        //    we could avoid by sorting rows? not sure...)
        int cluster_boxes_matrix(int iStart, int iCount, ref int iBoxCur, ref int iIndicesCur)
        {
            int[] indices = new int[iCount];
            for (int i = 0; i < iCount; ++i)
                indices[i] = iStart + i;

            Func<int, int, double> boxMetric = combined_box_volume;

            double[,] matrix = new double[iCount, iCount];
            for (int i = 0; i < iCount; ++i) {
                for (int j = i + 1; j < iCount; ++j) {
                    matrix[i, j] = boxMetric(indices[i], indices[j]);
                }
            }

            int nPairs = iCount / 2;
            int nLeft = iCount - 2 * nPairs;

            for (int k = 0; k < nPairs; ++k ) {
                int si, sj;
                find_smallest_upper(matrix, indices, out si, out sj);

                int i0 = indices[si];
                int i1 = indices[sj];

                Vector3d center, extent;
                get_combined_box(i0, i1, out center, out extent);

                // append new box
                int iBox = iBoxCur++;
                box_to_index.insert(iIndicesCur, iBox);

                index_list.insert(i0 + 1, iIndicesCur++);
                index_list.insert(i1 + 1, iIndicesCur++);

                box_centers.insert(center, iBox);
                box_extents.insert(extent, iBox);

                indices[si] = -(indices[si]+1);
                indices[sj] = -(indices[sj]+1);
            }

            // [todo] could we merge with last other box? need a way to tell
            //   that there are 3 children though...could use negative index for that?
            if (nLeft > 0) {
                int iLeft = -1;
                for (int i = 0; iLeft < 0 && i < indices.Length; ++i)
                    if (indices[i] >= 0)
                        iLeft = indices[i];
                duplicate_box(iLeft, ref iBoxCur, ref iIndicesCur);
            }

            return nPairs + nLeft;
        }






        void duplicate_box(int i, ref int iBoxCur, ref int iIndicesCur)
        {
            // duplicate box at this level... ?
            int iBox = iBoxCur++;
            box_to_index.insert(iIndicesCur, iBox);

            // negative index means only one child
            index_list.insert(-(i+1), iIndicesCur++);
                
            box_centers.insert(box_centers[i], iBox);
            box_extents.insert(box_extents[i], iBox);
        }




        // construct box that contains two boxes
        void get_combined_box(int b0, int b1, out Vector3d center, out Vector3d extent)
        {
            Vector3d c0 = box_centers[b0];
            Vector3d e0 = box_extents[b0];
            Vector3d c1 = box_centers[b1];
            Vector3d e1 = box_extents[b1];

            double minx = Math.Min(c0.x - e0.x, c1.x - e1.x);
            double maxx = Math.Max(c0.x + e0.x, c1.x + e1.x);
            double miny = Math.Min(c0.y - e0.y, c1.y - e1.y);
            double maxy = Math.Max(c0.y + e0.y, c1.y + e1.y);
            double minz = Math.Min(c0.z - e0.z, c1.z - e1.z);
            double maxz = Math.Max(c0.z + e0.z, c1.z + e1.z);

            center = new Vector3d(0.5 * (minx + maxx), 0.5 * (miny + maxy), 0.5 * (minz + maxz));
            extent = new Vector3d(0.5 * (maxx - minx), 0.5 * (maxy - miny), 0.5 * (maxz - minz));
        }
    }
}
