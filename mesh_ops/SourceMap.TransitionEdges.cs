// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
#nullable enable
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary>
    /// Rule used by <see cref="SourceMap.FindTransitionEdges"/> to classify interior edges where
    /// incident triangles come from different input operand sets.
    /// </summary>
    public enum TransitionEdgeMode : byte
    {
        /// <summary> Matches when O(t0) != O(t1), including coplanar-overlap boundaries. </summary>
        AnyOperandSetChange = 0,
        /// <summary> Matches when O(t0) != O(t1) and the two operand sets are disjoint. </summary>
        StrictOperandChange = 1
    }

    public sealed partial class SourceMap
    {
        /// <summary>
        /// Returns canonical ascending interior manifold edge IDs in <paramref name="mesh"/> whose
        /// adjacent triangles carry different non-empty input operand sets in this map.
        /// Triangles with <see cref="SourceKind.New"/> or <see cref="SourceKind.Unknown"/> are skipped.
        /// </summary>
        /// <remarks>
        /// Compares the full deduplicated set of valid <see cref="TriangleProvenance.MeshIndex"/> values
        /// across all entries of each triangle (never only <see cref="Primary"/>), so merged coplanar-fan
        /// boundaries such as {0} next to {0, 1} are detected under
        /// <see cref="TransitionEdgeMode.AnyOperandSetChange"/>. Note that after <c>SafeRounding</c>,
        /// <see cref="SourceKind.Carried"/> triangles can collapse mixed coplanar provenance to a single
        /// nearest source entry.
        /// </remarks>
        public int[] FindTransitionEdges(
            DMesh3 mesh,
            TransitionEdgeMode mode = TransitionEdgeMode.AnyOperandSetChange,
            double minDihedralDeviationDeg = 0.0)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            if (mesh.MaxTriangleID > MaxTriangleID)
                throw new ArgumentException("Mesh contains triangle IDs beyond SourceMap.MaxTriangleID.", nameof(mesh));
            if (mode != TransitionEdgeMode.AnyOperandSetChange && mode != TransitionEdgeMode.StrictOperandChange)
                throw new ArgumentOutOfRangeException(nameof(mode));
            if (double.IsNaN(minDihedralDeviationDeg) || minDihedralDeviationDeg < 0.0 || minDihedralDeviationDeg > 180.0)
                throw new ArgumentOutOfRangeException(nameof(minDihedralDeviationDeg), "Dihedral deviation must be finite and in [0, 180].");

            int maxTid = mesh.MaxTriangleID;
            var operandSets = new int[maxTid][];
            var scratch = new List<int>(8);
            for (int tid = 0; tid < maxTid; ++tid) {
                if (!mesh.IsTriangle(tid)) {
                    operandSets[tid] = EmptyInts;
                    continue;
                }
                SourceKind kind = Kind(tid);
                if (kind != SourceKind.On && kind != SourceKind.Carried) {
                    operandSets[tid] = EmptyInts;
                    continue;
                }
                int count = SourceCount(tid);
                if (count == 0) {
                    operandSets[tid] = EmptyInts;
                    continue;
                }
                scratch.Clear();
                for (int i = 0; i < count; ++i) {
                    TriangleProvenance prov = Source(tid, i);
                    if (prov.IsValid)
                        scratch.Add(prov.MeshIndex);
                }
                if (scratch.Count == 0) {
                    operandSets[tid] = EmptyInts;
                } else if (scratch.Count == 1) {
                    operandSets[tid] = new int[] { scratch[0] };
                } else {
                    scratch.Sort();
                    int unique = 1;
                    for (int i = 1; i < scratch.Count; ++i) {
                        if (scratch[i] != scratch[unique - 1])
                            scratch[unique++] = scratch[i];
                    }
                    var arr = new int[unique];
                    for (int i = 0; i < unique; ++i)
                        arr[i] = scratch[i];
                    operandSets[tid] = arr;
                }
            }

            bool filterAngle = minDihedralDeviationDeg > 0.0;
            double minRad = minDihedralDeviationDeg * (Math.PI / 180.0);
            var edges = new List<int>();
            int maxEid = mesh.MaxEdgeID;
            for (int eid = 0; eid < maxEid; ++eid) {
                if (!mesh.IsEdge(eid))
                    continue;
                Index2i et = mesh.GetEdgeT(eid);
                if (et.a == DMesh3.InvalidID || et.b == DMesh3.InvalidID)
                    continue;
                int[] o0 = operandSets[et.a];
                int[] o1 = operandSets[et.b];
                if (o0.Length == 0 || o1.Length == 0)
                    continue;
                if (ArraysEqual(o0, o1))
                    continue;
                if (mode == TransitionEdgeMode.StrictOperandChange && SortedArraysIntersect(o0, o1))
                    continue;
                if (filterAngle) {
                    if (!MeshEdgeBevel.TryComputeEdgeBendAngle(mesh, eid, out double alpha) || alpha < minRad)
                        continue;
                }
                edges.Add(eid);
            }
            return edges.ToArray();
        }

        static readonly int[] EmptyInts = new int[0];

        static bool ArraysEqual(int[] a, int[] b)
        {
            if (a.Length != b.Length)
                return false;
            for (int i = 0; i < a.Length; ++i) {
                if (a[i] != b[i])
                    return false;
            }
            return true;
        }

        static bool SortedArraysIntersect(int[] a, int[] b)
        {
            int i = 0, j = 0;
            while (i < a.Length && j < b.Length) {
                if (a[i] == b[j])
                    return true;
                if (a[i] < b[j])
                    ++i;
                else
                    ++j;
            }
            return false;
        }
    }
}
