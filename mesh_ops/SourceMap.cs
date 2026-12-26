// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;

namespace g3
{
    /// <summary> What an operation can say about where one triangle of its result comes from (experimental). </summary>
    public enum SourceKind : byte
    {
        /// <summary> the operation cannot tell; also an unused triangle id </summary>
        Unknown = 0,
        /// <summary> the triangle lies on the union of the listed input triangles, within <see cref="SourceMap.Tolerance"/> </summary>
        On = 1,
        /// <summary> the operation made the triangle; no input triangle is listed </summary>
        New = 2,
        /// <summary> the triangle stands for the listed input triangles, but the surface has moved: no distance is claimed </summary>
        Carried = 3
    }

    /// <summary>
    /// Experimental. For every triangle of a result mesh, which input triangles it comes from: a <see cref="SourceKind"/>
    /// and zero or more <see cref="TriangleProvenance"/> entries (input mesh, triangle id, orientation). Indexed by the
    /// result's triangle id. A triangle that an operation merged from several input triangles (a flat region) lists all of
    /// them, sorted by mesh and triangle id; a triangle that an operation split names the same entries in every part.
    /// </summary>
    public sealed partial class SourceMap
    {
        readonly SourceKind[] kinds;
        // the entries of triangle t are entries[start[t] .. start[t + 1])
        readonly int[] start;
        readonly TriangleProvenance[] entries;

        internal SourceMap(SourceKind[] kinds, int[] start, TriangleProvenance[] entries, double tolerance)
        {
            this.kinds = kinds;
            this.start = start;
            this.entries = entries;
            Tolerance = tolerance;
        }

        /// <summary> one above the largest triangle id the map covers (the result's <see cref="DMesh3.MaxTriangleID"/>) </summary>
        public int MaxTriangleID { get { return kinds.Length; } }

        /// <summary>
        /// Absolute distance within which every <see cref="SourceKind.On"/> triangle lies on the union of its listed input
        /// triangles. It is the rounding of the result's coordinates, plus how far a repair of the rounding moved it.
        /// </summary>
        public double Tolerance { get; }

        /// <summary> what is known about triangle tid; Unknown for ids outside the result </summary>
        public SourceKind Kind(int tid)
        {
            return tid >= 0 && tid < kinds.Length ? kinds[tid] : SourceKind.Unknown;
        }

        /// <summary> number of input triangles listed for triangle tid (0 for Unknown and New) </summary>
        public int SourceCount(int tid)
        {
            return tid >= 0 && tid < kinds.Length ? start[tid + 1] - start[tid] : 0;
        }

        /// <summary> the i-th listed input triangle of triangle tid, 0 &lt;= i &lt; SourceCount(tid) </summary>
        public TriangleProvenance Source(int tid, int i)
        {
            if (i < 0 || i >= SourceCount(tid))
                throw new ArgumentOutOfRangeException(nameof(i));
            return entries[start[tid] + i];
        }

        /// <summary> the first listed input triangle of triangle tid, or <see cref="TriangleProvenance.None"/> </summary>
        public TriangleProvenance Primary(int tid)
        {
            return SourceCount(tid) > 0 ? entries[start[tid]] : TriangleProvenance.None;
        }

        // collects a map triangle by triangle, in the order of the triangle ids
        internal sealed class Builder
        {
            readonly SourceKind[] kinds;
            readonly int[] start;
            readonly List<TriangleProvenance> entries;
            int next;

            public Builder(int maxTriangleID)
            {
                kinds = new SourceKind[maxTriangleID];
                start = new int[maxTriangleID + 1];
                entries = new List<TriangleProvenance>(maxTriangleID);
            }

            // tid ascending; ids passed over are Unknown
            public void Add(int tid, SourceKind kind, IReadOnlyList<TriangleProvenance> sources)
            {
                if (tid < next)
                    throw new InvalidOperationException("SourceMap.Builder: triangle ids must ascend");
                for (; next <= tid; ++next)
                    start[next] = entries.Count;
                kinds[tid] = kind;
                if (sources != null)
                    for (int i = 0; i < sources.Count; ++i)
                        entries.Add(sources[i]);
            }

            public SourceMap Build(double tolerance)
            {
                for (; next <= kinds.Length; ++next)
                    start[next] = entries.Count;
                return new SourceMap(kinds, start, entries.ToArray(), tolerance);
            }
        }
    }
}
