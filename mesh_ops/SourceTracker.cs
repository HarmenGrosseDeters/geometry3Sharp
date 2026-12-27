// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;

namespace g3
{
    // Identity and Compose: chains of operations. (Outside SourceMap.cs, which is part of the exact code: the kernel uses
    // neither)
    [Experimental("G3EXP003")]
    public sealed partial class SourceMap
    {
        /// <summary>
        /// The map of a mesh onto itself: every triangle is <see cref="SourceKind.On"/> itself, as input
        /// <paramref name="meshIndex"/>. It starts a chain for <see cref="Compose"/>.
        /// </summary>
        public static SourceMap Identity(DMesh3 mesh, int meshIndex = 0)
        {
            if (mesh == null)
                throw new ArgumentNullException(nameof(mesh));
            if (meshIndex < 0)
                throw new ArgumentOutOfRangeException(nameof(meshIndex));
            var builder = new Builder(mesh.MaxTriangleID);
            var own = new TriangleProvenance[1];
            foreach (int tid in mesh.TriangleIndices()) {
                own[0] = new TriangleProvenance { MeshIndex = meshIndex, SourceTriangle = tid };
                builder.Add(tid, SourceKind.On, own);
            }
            return builder.Build(0);
        }

        /// <summary>
        /// Chains this map onto the maps of its inputs. <paramref name="earlier"/>[i] is the map of the mesh that was input i
        /// of the operation this map comes from, in terms of the first inputs (<see cref="Identity"/> for a mesh that is one
        /// of them). The result speaks of the first inputs. A triangle is <see cref="SourceKind.Unknown"/> where one of the
        /// triangles it lists is, or where it lists both new and input surface; it is <see cref="SourceKind.Carried"/> where
        /// any step carried it. The tolerances add up.
        /// </summary>
        public SourceMap Compose(params SourceMap[] earlier)
        {
            if (earlier == null)
                throw new ArgumentNullException(nameof(earlier));
            var builder = new Builder(MaxTriangleID);
            var list = new List<TriangleProvenance>();
            var seen = new HashSet<TriangleProvenance>();
            double largest = 0;
            foreach (SourceMap map in earlier) {
                if (map == null)
                    throw new ArgumentException("an earlier map is null", nameof(earlier));
                largest = Math.Max(largest, map.Tolerance);
            }
            for (int tid = 0; tid < MaxTriangleID; ++tid) {
                list.Clear();
                seen.Clear();
                SourceKind kind = Kind(tid);
                bool made = false, unknown = false;
                for (int i = 0; i < SourceCount(tid) && !unknown; ++i) {
                    TriangleProvenance p = Source(tid, i);
                    if (p.MeshIndex >= earlier.Length)
                        throw new ArgumentException("no earlier map for input " + p.MeshIndex, nameof(earlier));
                    SourceMap map = earlier[p.MeshIndex];
                    SourceKind before = map.Kind(p.SourceTriangle);
                    unknown = before == SourceKind.Unknown;
                    made |= before == SourceKind.New;
                    if (before == SourceKind.Carried)
                        kind = SourceKind.Carried;
                    for (int j = 0; j < map.SourceCount(p.SourceTriangle); ++j) {
                        TriangleProvenance q = map.Source(p.SourceTriangle, j);
                        q.Reversed = q.Reversed != p.Reversed;
                        if (seen.Add(q))
                            list.Add(q);
                    }
                }
                if (made)
                    kind = list.Count > 0 ? SourceKind.Unknown : SourceKind.New;
                if (unknown || kind == SourceKind.Unknown) {
                    kind = SourceKind.Unknown;
                    list.Clear();
                }
                list.Sort(ExactMeshBoolean.compare_prov);
                builder.Add(tid, kind, list);
            }
            return builder.Build(Tolerance + largest);
        }
    }

    /// <summary>
    /// Experimental. Says after any operation which triangles of its inputs the triangles of a result come from, by their
    /// position: for operations that keep or split triangles, such as hole fills, plane cuts, removed or appended parts and
    /// compact copies. Construct it before the operation (it keeps a copy of the inputs, so they may be edited in place),
    /// then call <see cref="Trace"/> on the result. The operation itself is not touched.
    /// </summary>
    [Experimental("G3EXP003")]
    public sealed class SourceTracker
    {
        readonly DMesh3[] inputs;
        readonly double bound;
        SourceMatcher matcher;

        /// <summary> keeps a copy of each input mesh, with its triangle ids </summary>
        public SourceTracker(params DMesh3[] meshes)
        {
            if (meshes == null)
                throw new ArgumentNullException(nameof(meshes));
            inputs = new DMesh3[meshes.Length];
            for (int i = 0; i < meshes.Length; ++i) {
                if (meshes[i] == null)
                    throw new ArgumentException("mesh " + i + " is null", nameof(meshes));
                inputs[i] = new DMesh3(meshes[i]);
            }
            // (the rounding of a point put on an edge of a triangle)
            bound = SourceMatcher.LargestCoordinate(inputs) * Math.Pow(2, -48);
        }

        /// <summary>
        /// The <see cref="SourceMap"/> of <paramref name="result"/> over the meshes given to the constructor. A triangle that
        /// one input triangle holds (all corners within <see cref="SourceMap.Tolerance"/>) is <see cref="SourceKind.On"/> and
        /// lists it. The others are <see cref="SourceKind.Unknown"/>: moved, or covering several input triangles. Where
        /// several input triangles hold a triangle, the one with its id (single input), else one with exactly its corners, facing the
        /// same way, and among those the lowest input; two inputs with the same surface cannot be told apart. Triangles in
        /// <paramref name="newTriangles"/> are <see cref="SourceKind.New"/>: pass the ids the operation made, such as a
        /// hole fill's.
        /// </summary>
        public SourceMap Trace(DMesh3 result, IEnumerable<int> newTriangles = null)
        {
            if (result == null)
                throw new ArgumentNullException(nameof(result));
            if (matcher == null)
                matcher = new SourceMatcher(inputs, bound);
            var made = new HashSet<int>();
            if (newTriangles != null)
                foreach (int t in newTriangles)
                    made.Add(t);
            var builder = new SourceMap.Builder(result.MaxTriangleID);
            var own = new TriangleProvenance[1];
            var c = new Vector3d[3];
            foreach (int tid in result.TriangleIndices()) {
                if (made.Contains(tid)) {
                    builder.Add(tid, SourceKind.New, null);
                    continue;
                }
                result.GetTriVertices(tid, ref c[0], ref c[1], ref c[2]);
                // (the same id says something only about an edit of one mesh)
                own[0] = inputs.Length == 0 ? TriangleProvenance.None : matcher.Find(0, inputs.Length, inputs.Length == 1 ? tid : -1, c);
                if (own[0].IsValid)
                    builder.Add(tid, SourceKind.On, own);
            }
            return builder.Build(bound);
        }
    }
}
