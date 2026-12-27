// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;

namespace gs
{
    public partial class MeshAlphaWrap
    {
        int boxCornersInResult;

        DMesh3 extract()
        {
            DMesh3 mesh = DMesh3.WithoutNormals();
            boxCornersInResult = 0;
            var map = new Dictionary<int, int>();
            int failed = 0;
            foreach (int c in dt.CellIndices()) {
                if (label[c] != Inside) continue;
                for (int i = 0; i < 4; ++i) {
                    if (label_of(dt.Neighbour(c, i)) != Outside) continue;
                    Index3i f = dt.FacetVertices(c, i);
                    Index3i t = Index3i.Zero;
                    for (int j = 0; j < 3; ++j) {
                        if (!map.TryGetValue(f[j], out int vid)) {
                            vid = mesh.AppendVertex(dt.GetVertex(f[j]));
                            map[f[j]] = vid;
                            if (f[j] < 8) boxCornersInResult++;
                        }
                        t[j] = vid;
                    }
                    if (mesh.AppendTriangle(t) < 0) failed++;
                }
            }
            if (failed > 0 && MakeManifold) {
                Error = failed + " result triangles could not be added (non-manifold)";
                return null;
            }
            return mesh;
        }


        /// <summary>
        /// The inside cells of the last successful Compute() as a tetrahedral mesh (docs/algorithms/TET_MESHING.md, stage 0).
        /// The wrap surface is a union of facets of the triangulation, so the inside cells are a valid tetrahedral mesh of the
        /// wrapped volume whose boundary is exactly Result (same vertex positions, no rounding unless the input was moved, see below; with SnapToInput the boundary is the wrap
        /// before the snap, not the snapped Result). Delaunay, positive
        /// volumes exactly, but without any quality bound in the interior. Null if there is no successful Result, or if the input was moved
        /// (CenterInput) and the move back to world coordinates, which rounds, inverts or flattens a tet (exact Orient3d in both frames; seen for near-flat sliver
        /// tets of symmetric inputs of mm to cm size at UTM coordinates), or if a tet has a coordinate outside the exact predicate's range (0 or 2^-100 to 2^100 in magnitude, eg a model near 2^110): set CenterInput false for such a model. When it returns a mesh of a moved input its vertices are
        /// the rounded ones: the boundary equals Result, and the tets are positive, but the Delaunay property holds in the centred frame only.
        /// </summary>
        public TetMesh3 ExtractTetMesh()
        {
            if (Result == null || Status != WrapStatus.Success || dt == null)
                return null;
            bool centered = centerShift.x != 0 || centerShift.y != 0 || centerShift.z != 0;
            var tm = new TetMesh3();
            var map = new Dictionary<int, int>();
            Func<int, int> vid = (v) => {
                if (!map.TryGetValue(v, out int id)) { id = tm.Vertices.Count; tm.Vertices.Add(centered ? dt.GetVertex(v) + centerShift : dt.GetVertex(v)); map[v] = id; }
                return id;
            };
            foreach (int c in dt.CellIndices()) {
                if (label[c] != Inside) continue;
                Index4i cv = dt.GetCell(c);
                tm.Tets.Add(new Index4i(vid(cv.a), vid(cv.b), vid(cv.c), vid(cv.d)));
                for (int i = 0; i < 4; ++i) {
                    if (label_of(dt.Neighbour(c, i)) != Outside) continue;
                    Index3i f = dt.FacetVertices(c, i);
                    tm.BoundaryTriangles.Add(new Index3i(vid(f.a), vid(f.b), vid(f.c)));
                }
                // (a moved input: the move back rounds; a tet whose orientation changes (or degenerates) in the moved frame is not a valid tet there)
                if (centered && orientation_changed(cv, tm.Tets[tm.Tets.Count - 1], tm.Vertices)) return null;
            }
            return tm;
        }

        // true if the exact orientation of the tet differs between the frame of the wrap (dt) and the moved back vertices
        bool orientation_changed(Index4i cell, Index4i tet, List<Vector3d> moved)
        {
            return OrientationChanged(dt.GetVertex(cell.a), dt.GetVertex(cell.b), dt.GetVertex(cell.c), dt.GetVertex(cell.d), moved[tet.a], moved[tet.b], moved[tet.c], moved[tet.d]);
        }

        // true if the exact orientation of the tet (a, b, c, d) differs from that of (a2, b2, c2, d2), the same vertices in another frame
        internal static bool OrientationChanged(Vector3d a, Vector3d b, Vector3d c, Vector3d d, Vector3d a2, Vector3d b2, Vector3d c2, Vector3d d2)
        {
            // (the predicate needs every coordinate 0 or in [2^-100, 2^100], Expansion.InRange; the wrap's range rules do not bound the coordinates after the move back (a model near 2^110 can reach this guard), so a tet outside the range is refused as changed and ExtractTetMesh returns null)
            if (Expansion.InRange(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z) == false)
                return true;
            int before = AdaptivePredicates.Orient3d(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z, d.x, d.y, d.z);
            if (Expansion.InRange(a2.x, a2.y, a2.z, b2.x, b2.y, b2.z, c2.x, c2.y, c2.z, d2.x, d2.y, d2.z) == false)
                return true;
            int after = AdaptivePredicates.Orient3d(a2.x, a2.y, a2.z, b2.x, b2.y, b2.z, c2.x, c2.y, c2.z, d2.x, d2.y, d2.z);
            return before != after;
        }

        /// <summary> max-heap of gates (facet i of inside cell c, with the cell's stamp), by facet radius </summary>
        internal sealed class GateQueue
        {
            [System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Sequential)]
            internal struct GateEntry
            {
                public double Key;
                public uint CellFacet;
                public int Stamp;
                public GateEntry(double key, uint cellFacet, int stamp) { Key = key; CellFacet = cellFacet; Stamp = stamp; }
            }

            GateEntry[] heap = new GateEntry[256];
            int count = 0;
            public int Count { get { return count; } }
            public void Clear() { count = 0; }

            public void Push(double k, int c, int f, int s)
            {
                if ((uint)c >= (1u << 30)) throw new ArgumentOutOfRangeException(nameof(c));
                if ((uint)f >= 4u) throw new ArgumentOutOfRangeException(nameof(f));
                GateEntry[] h = heap;
                if (count == h.Length) {
                    Array.Resize(ref heap, 2 * count);
                    h = heap;
                }
                int i = count++;
                while (i > 0) {
                    int p = (i - 1) >> 1;
                    if (h[p].Key >= k) break;
                    h[i] = h[p];
                    i = p;
                }
                h[i] = new GateEntry(k, ((uint)c << 2) | (uint)f, s);
            }

            public void Pop(out double k0, out int c, out int f, out int s)
            {
                GateEntry[] h = heap;
                GateEntry top = h[0];
                k0 = top.Key;
                uint cf = top.CellFacet;
                c = (int)(cf >> 2);
                f = (int)(cf & 3u);
                s = top.Stamp;
                int n = --count;
                if (n == 0) return;
                GateEntry last = h[n];
                double k = last.Key;
                int i = 0;
                while (true) {
                    int l = (i << 1) + 1;
                    if (l >= n) break;
                    int r = l + 1;
                    int m = (r < n && h[r].Key > h[l].Key) ? r : l;
                    if (h[m].Key <= k) break;
                    h[i] = h[m];
                    i = m;
                }
                h[i] = last;
            }
        }
    }
}
