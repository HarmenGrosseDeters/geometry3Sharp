using System;
using g3;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// FNV-1a hash of every observable field of a constrained mesh. The expected values in
    /// <c>MemoryCompaction_BitIdenticalHashes_MatchMaster</c> were computed with this class on master 7289bbdf, before the memory
    /// compaction (#2220 PR 1). It reads the same members on master and on the branch, so the file compiles against both.
    /// </summary>
    internal static class MemoryCompactionHash
    {
        public const ulong Offset = 14695981039346656037UL;

        public static ulong Of(ConstrainedTriangulation2Result res, Vector2d[] locateQueries = null)
        {
            const ulong Prime = 1099511628211UL;
            ulong h = Offset;
            void MixU64(ulong v) { h ^= v; h *= Prime; }
            void MixInt(int v) => MixU64((ulong)(uint)v);
            void MixDouble(double d) => MixU64((ulong)BitConverter.DoubleToInt64Bits(d));
            void MixString(string s)
            {
                if (s == null) { MixInt(-1); return; }
                MixInt(s.Length);
                for (int i = 0; i < s.Length; ++i) MixU64(s[i]);
            }

            MixInt((int)res.Status);
            MixInt((int)res.FailureKind);
            MixString(res.FailureDetail);
            MixInt(res.ProblemCoordinate.HasValue ? 1 : 0);
            if (res.ProblemCoordinate.HasValue) {
                MixDouble(res.ProblemCoordinate.Value.x);
                MixDouble(res.ProblemCoordinate.Value.y);
            }
            MixInt(res.Diagnostics?.Count ?? -1);
            if (res.Diagnostics != null)
                for (int i = 0; i < res.Diagnostics.Count; ++i) MixString(res.Diagnostics[i]);


            var m = res.Mesh;
            if (m == null) { MixInt(-1); return h; }
            return Mesh(h, m, locateQueries);
        }

        public static ulong OfMesh(ConstrainedMesh2 m, Vector2d[] locateQueries = null) => Mesh(Offset, m, locateQueries);

        static ulong Mesh(ulong h, ConstrainedMesh2 m, Vector2d[] locateQueries)
        {
            const ulong Prime = 1099511628211UL;
            void MixU64(ulong v) { h ^= v; h *= Prime; }
            void MixInt(int v) => MixU64((ulong)(uint)v);
            void MixDouble(double d) => MixU64((ulong)BitConverter.DoubleToInt64Bits(d));
            MixInt(m.InputCount);
            MixInt(m.Vertices.Count);
            for (int i = 0; i < m.Vertices.Count; ++i) { MixDouble(m.Vertices[i].x); MixDouble(m.Vertices[i].y); }
            MixInt(m.InputToVertex.Count);
            for (int i = 0; i < m.InputToVertex.Count; ++i) MixInt(m.InputToVertex[i]);
            MixInt(m.Triangles.Count);
            for (int i = 0; i < m.Triangles.Count; ++i) { MixInt(m.Triangles[i].a); MixInt(m.Triangles[i].b); MixInt(m.Triangles[i].c); }
            MixInt(m.Neighbours.Count);
            for (int i = 0; i < m.Neighbours.Count; ++i) { MixInt(m.Neighbours[i].a); MixInt(m.Neighbours[i].b); MixInt(m.Neighbours[i].c); }
            MixInt(m.TriangleLabels.Count);
            for (int i = 0; i < m.TriangleLabels.Count; ++i) MixInt(m.TriangleLabels[i]);
            MixInt(m.Subsegments.Count);
            for (int i = 0; i < m.Subsegments.Count; ++i) {
                var s = m.Subsegments[i];
                MixInt(s.A); MixInt(s.B); MixInt(s.Marker); MixInt(s.Locked ? 1 : 0);
                MixInt(s.Markers?.Length ?? -1);
                if (s.Markers != null) for (int j = 0; j < s.Markers.Length; ++j) MixInt(s.Markers[j]);
            }
            MixInt(m.Heights?.Count ?? -1);
            if (m.Heights != null) for (int i = 0; i < m.Heights.Count; ++i) MixDouble(m.Heights[i]);
            MixInt(m.SubsegmentSources?.Length ?? -1);
            if (m.SubsegmentSources != null) {
                for (int i = 0; i < m.SubsegmentSources.Length; ++i) {
                    var row = m.SubsegmentSources[i];
                    MixInt(row.Length);
                    for (int j = 0; j < row.Length; ++j) MixInt(row[j]);
                }
            }
            MixInt(m.SubsegmentSourceIds?.Length ?? -1);
            if (m.SubsegmentSourceIds != null) {
                for (int i = 0; i < m.SubsegmentSourceIds.Length; ++i) {
                    var row = m.SubsegmentSourceIds[i];
                    MixInt(row.Length);
                    for (int j = 0; j < row.Length; ++j) MixInt(row[j]);
                }
            }
            MixInt(m.SavedSources?.Length ?? -1);
            if (m.SavedSources != null) {
                for (int i = 0; i < m.SavedSources.Length; ++i) {
                    var q = m.SavedSources[i];
                    MixInt(q.Ring); MixInt(q.Marker); MixInt(q.Locked ? 1 : 0); MixInt(q.Hull ? 1 : 0);
                    MixDouble(q.AX); MixDouble(q.AY); MixDouble(q.BX); MixDouble(q.BY);
                    MixInt(q.VA); MixInt(q.VB); MixInt(q.Input);
                }
            }
            MixInt(m.ExistedBeforeRefinement?.Length ?? -1);
            if (m.ExistedBeforeRefinement != null)
                for (int i = 0; i < m.ExistedBeforeRefinement.Length; ++i) MixInt(m.ExistedBeforeRefinement[i] ? 1 : 0);
            if (locateQueries != null) {
                for (int i = 0; i < locateQueries.Length; ++i) {
                    bool found = m.TryLocate(locateQueries[i], out int tid);
                    MixInt(found ? 1 : 0); MixInt(tid);
                }
            }
            return h;
        }    }
}
