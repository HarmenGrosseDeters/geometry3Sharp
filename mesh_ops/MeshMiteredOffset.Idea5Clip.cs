// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class MeshMiteredOffset
    {
        /// <summary>
        /// Experiment (#2363): Outward Idea 5 whole-Covered culling + exact dyadic straddler clipping
        /// paired with cell-graph classification supporting culled triangles.
        /// </summary>
        internal bool OutwardIdea5Clip = true;
        internal long Idea5OctreeMs;

        static ExactMeshArrangement.Idea5CoveredClipper build_idea5_clipper(CertifiedOctree oct)
        {
            if (oct == null || oct.Root == null)
                return null;
            var nodes = new List<CertifiedOctNode>();
            var firstKid = new List<int>();
            nodes.Add(oct.Root);
            firstKid.Add(-1);
            for (int i = 0; i < nodes.Count; ++i) {
                CertifiedOctNode n = nodes[i];
                if (n.State == OctCellState.Internal && n.Kids != null) {
                    firstKid[i] = nodes.Count;
                    for (int k = 0; k < 8; ++k) {
                        nodes.Add(n.Kids[k]);
                        firstKid.Add(-1);
                    }
                }
            }
            int cnt = nodes.Count;
            var minX = new double[cnt]; var minY = new double[cnt]; var minZ = new double[cnt];
            var maxX = new double[cnt]; var maxY = new double[cnt]; var maxZ = new double[cnt];
            var state = new byte[cnt];
            var fk = firstKid.ToArray();
            bool hasCovered = false;
            for (int i = 0; i < cnt; ++i) {
                CertifiedOctNode n = nodes[i];
                minX[i] = n.Min.x; minY[i] = n.Min.y; minZ[i] = n.Min.z;
                maxX[i] = n.Max.x; maxY[i] = n.Max.y; maxZ[i] = n.Max.z;
                byte st = n.State == OctCellState.Internal ? (byte)0
                    : (n.State == OctCellState.Uncovered ? (byte)2 : (byte)1);
                state[i] = st;
                if (st == 1)
                    hasCovered = true;
            }
            if (!hasCovered)
                return null;
            return new ExactMeshArrangement.Idea5CoveredClipper(minX, minY, minZ, maxX, maxY, maxZ, state, fk);
        }
    }
}
