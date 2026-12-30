// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;

namespace g3
{
    // diagnostic counts of the polygons, for tests
    public partial class DualContouring
    {
        long gapMilliseconds;

        // Measurement only (benchmarks/DualContouringIntersections, design note DC_INTERSECTION_FREE.md): off by
        // default, no effect on the result. Counts, per dual polygon, the "concave envelope vertices" of Wang's
        // intersection-free criterion (C.C.L. Wang, Intersection-free dual contouring on uniform grids: an
        // approach based on convex/concave analysis, CUHK tech. report): the envelope of a grid edge e is the
        // union of the tetrahedra (v_i, v_i+1, e+, e-) of the cell vertices around it; the polygon's triangles
        // lie in it if no vertex is concave, with one concave vertex for the diagonal through it, with two an
        // edge vertex is needed.
        // (mutable statics: a test that sets them must run in a non-parallel collection)
        internal static bool CollectDiagnostics = false;
        /// called at the end of every Generate (also with CollectDiagnostics off, for timings)
        internal static Action<DualContouring> GenerateFinished = null;
        /// time of the self-intersection check and repair of the last Generate (ms), without the diagnostics
        internal long ResolveMilliseconds;
        internal class DiagnosticCounts
        {
            public int Polygons, TransitionPolygons, MultiPatchPolygons, DegeneratePolygons;
            public int[] Concave = new int[5];     // uniform single-patch quads by number of concave vertices
            public int OnPlane;                    // of those, quads with an exactly coplanar envelope test
            public int Vertices, MultiPatchVertices, VerticesNotStrictlyInCell, ResolveMovedVertices;
            // class of the polygon a triangle comes from (by its sorted vertex ids): 1 uniform single-patch quad,
            // triangle inside the envelope; 2 the same, outside it (wrong diagonal or two concave vertices);
            // 3 multi-patch; 4 transition; 5 degenerate quad
            public Dictionary<long, byte> TriangleClass = new Dictionary<long, byte>(EdgeKeyComparer.Instance);
            // triangles of the intersecting pairs found in the first resolve round, by class (index 0: unknown)
            public int[] IntersectingByClass = new int[6];
            // intersecting pairs of the first resolve round (each once), and those with both triangles inside
            // their envelopes (the criterion says: none)
            public int Pairs, CoveredPairs;
        }
        static long tri_key(int a, int b, int c)
        {
            System.Diagnostics.Debug.Assert(a >= 0 && b >= 0 && c >= 0 && a < (1 << 21) && b < (1 << 21) && c < (1 << 21));
            if (a > b) { int t = a; a = b; b = t; }
            if (b > c) { int t = b; b = c; c = t; }
            if (a > b) { int t = a; a = b; b = t; }
            return (long)a | ((long)b << 21) | ((long)c << 42);
        }
        void classify_all(int[] poly, byte cls)
        {
            for (int m = 0; m < 4; ++m)
                Diagnostics.TriangleClass[tri_key(poly[(m + 1) % 4], poly[(m + 2) % 4], poly[(m + 3) % 4])] = cls;
        }
        internal DiagnosticCounts Diagnostics;

        void diagnose_polygon(GridEdge e, int[] poly, Cell[] cells, bool transition, List<int> vertexPatches)
        {
            Diagnostics.Polygons++;
            if (transition) { Diagnostics.TransitionPolygons++; classify_all(poly, 4); return; }
            for (int q = 0; q < 4; ++q)
                for (int r = q + 1; r < 4; ++r)
                    if (poly[q] == poly[r]) { Diagnostics.DegeneratePolygons++; classify_all(poly, 5); return; }
            bool multi = false;
            for (int q = 0; q < 4; ++q) multi |= vertexPatches[poly[q]] > 1;
            if (multi) { Diagnostics.MultiPatchPolygons++; classify_all(poly, 3); return; }
            Vector3d[] v = { Mesh.GetVertex(poly[0]), Mesh.GetVertex(poly[1]), Mesh.GetVertex(poly[2]), Mesh.GetVertex(poly[3]) };
            int concaveAt;
            bool onPlane;
            int concave = ConcaveEnvelopeVertices(v, node_pos(e.Start), node_pos(e.End(F)), out concaveAt, out onPlane);
            Diagnostics.Concave[concave]++;
            // the triangle without vertex m has the diagonal (m+1, m+3)
            for (int m = 0; m < 4; ++m) {
                bool inside = concave == 0 || (concave == 1 && (concaveAt == (m + 1) % 4 || concaveAt == (m + 3) % 4));
                Diagnostics.TriangleClass[tri_key(poly[(m + 1) % 4], poly[(m + 2) % 4], poly[(m + 3) % 4])] = (byte)(inside ? 1 : 2);
            }
            if (onPlane) Diagnostics.OnPlane++;
        }
        /// <summary>
        /// Wang's test: the number of concave envelope vertices of the cell vertices v[0..3] around the grid edge
        /// from eMinus to ePlus (cells counter-clockwise around the direction eMinus to ePlus). v[i] is concave
        /// if it is not strictly above the oriented triangles (v[i-1], v[i+1], ePlus) and (v[i+1], v[i-1], eMinus);
        /// an exactly coplanar test counts as concave and sets onPlane. concaveAt: the last concave vertex.
        /// </summary>
        internal static int ConcaveEnvelopeVertices(Vector3d[] v, Vector3d eMinus, Vector3d ePlus, out int concaveAt, out bool onPlane)
        {
            int concave = 0;
            concaveAt = -1;
            onPlane = false;
            for (int i = 0; i < 4; ++i) {
                Vector3d p = v[i], s = v[(i + 3) % 4], n = v[(i + 1) % 4];
                int a = ExactPredicates.Orient3d(s, n, ePlus, p), b = ExactPredicates.Orient3d(n, s, eMinus, p);
                if (a == 0 || b == 0) onPlane = true;
                if (a != ConvexSign || b != ConvexSign) { concave++; concaveAt = i; }
            }
            return concave;
        }
        static readonly int ConvexSign = ExactPredicates.Orient3d(new Vector3d(1, -1, 0), new Vector3d(-1, 1, 0), new Vector3d(0, 0, 1), new Vector3d(1, 1, 0));
    }
}
