// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class SolidPlaneCut
    {
        /// <summary>
        /// Experimental. When true (default false), Compute() fills <see cref="KeptSources"/> and
        /// <see cref="RemovedSources"/>. The halves are the same meshes either way. CutEach() does not fill them.
        /// </summary>
        public bool TrackSources = false;

        /// <summary>
        /// Experimental. Per triangle of Kept, the triangle of Mesh (input 0) it comes from (see <see cref="SourceMap"/>),
        /// or null unless <see cref="TrackSources"/> is true and Compute() returned true. The triangles of the cut face are
        /// <see cref="SourceKind.New"/>. A triangle or a part of one is <see cref="SourceKind.On"/>, checked against Mesh
        /// within <see cref="SourceMap.Tolerance"/>. Where a corner moved (<see cref="LargestMove"/>), or a triangle covers
        /// several input triangles, it can be <see cref="SourceKind.Unknown"/>.
        /// </summary>
        public SourceMap KeptSources { get; private set; }

        /// <summary> Experimental. As <see cref="KeptSources"/>, for Removed; null also with ComputeRemoved false </summary>
        public SourceMap RemovedSources { get; private set; }

        // while Compute() runs with TrackSources: per half of the fast way, the ids of its cut face; per half of the exact
        // way, the map over Mesh and the half space box
        Dictionary<DMesh3, List<int>> cutFaces;
        Dictionary<DMesh3, SourceMap> exactSources;

        // the ids that the triangles of the cut face have in the compact copy of mesh
        static List<int> cut_face_ids(DMesh3 mesh, MeshPlaneCut cut)
        {
            var cap = new HashSet<int>();
            if (cut.LoopFillTriangles != null)
                foreach (int[] tids in cut.LoopFillTriangles)
                    if (tids != null)
                        cap.UnionWith(tids);
            var ids = new List<int>(cap.Count);
            int compact = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                if (cap.Contains(tid))
                    ids.Add(compact);
                ++compact;
            }
            return ids;
        }

        SourceMap sources_of(DMesh3 half, SourceTracker tracker)
        {
            SourceMap exact;
            if (exactSources.TryGetValue(half, out exact))
                return without_box(half, exact);
            List<int> cap;
            cutFaces.TryGetValue(half, out cap);
            return tracker.Trace(half, cap);
        }

        // (input 1 of the exact cut is the box of the half space: what lies on it is the cut face)
        static SourceMap without_box(DMesh3 half, SourceMap map)
        {
            var builder = new SourceMap.Builder(half.MaxTriangleID);
            var list = new List<TriangleProvenance>();
            foreach (int tid in half.TriangleIndices()) {
                SourceKind kind = map.Kind(tid);
                list.Clear();
                int box = 0;
                for (int i = 0; i < map.SourceCount(tid); ++i) {
                    TriangleProvenance p = map.Source(tid, i);
                    if (p.MeshIndex == 0)
                        list.Add(p);
                    else
                        ++box;
                }
                // (a triangle on both: a part of the cut face and a part of a face of Mesh, which neither claim covers)
                if (box > 0) {
                    kind = list.Count == 0 ? SourceKind.New : SourceKind.Unknown;
                    list.Clear();
                }
                builder.Add(tid, kind, list);
            }
            return builder.Build(map.Tolerance);
        }
    }
}
