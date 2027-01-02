// Copyright (c) Ryan Schmidt (rms@gradientspace.com) - All Rights Reserved
// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Refines and fairs a triangulated hole (the steps after the triangulation in Liepa, Filling Holes in Meshes, SGP 2003), for SmoothedHoleFill.RefineAndFair.
    ///
    /// 1. Refine: the inner edges that are long against the edge length of the loop near them are split at their middle, and the pieces of one triangle are flipped
    ///    towards Delaunay. New vertices lie on the triangulation and no edge is flipped across its folds, so the surface does not move: it is as free of
    ///    intersections as before.
    /// 2. Fair: the new vertices go to the biharmonic surface that continues the mesh around the hole tangentially (BiharmonicHoleFill.solve_biharmonic).
    /// 3. Step back: where a triangle then intersects the mesh, is flat, or is folded against a neighbour, the vertices around it go back towards the triangulation,
    ///    half the way per round, and all the way if that is not enough.
    /// Measured on real models in #2749.
    /// </summary>
    internal sealed class HoleFillFairing
    {
        const double SplitFactor = 1.4;         // an edge longer than this times the loop's edge length around it is split
        const double MaxFoldDeg = 160;          // sharper than this between two neighbours is a fold
        const int FairIterations = 2;
        const int StepBackRounds = 12;
        /// <summary> a fill that would get larger is refused </summary>
        internal int MaxFillTriangles = 200000;

        /// <summary> the refined fill (after a failed Apply() what has to be removed), and its new vertices, ascending </summary>
        internal int[] FillTriangles, FillVertices;
        /// <summary> rounds of step 3 of the last Apply(), and how far each vertex of FillVertices is on the way from the triangulation (0) to the biharmonic surface (1) </summary>
        internal int StepBacks;
        internal double[] Steps;

        /// <summary> fill: the triangles of the triangulated hole of the loop </summary>
        /// <returns> false if there is nothing to refine, or the fill does not get sound on the way back to the triangulation </returns>
        internal bool Apply(DMesh3 mesh, int[] loop, int[] fill)
        {
            StepBacks = 0;
            Steps = null;
            HashSet<int> tris = new HashSet<int>(fill);
            List<int> added = new List<int>();
            bool refined = Refine(mesh, loop, tris, added);
            FillTriangles = sorted(tris);
            added.Sort();
            FillVertices = added.ToArray();
            if (!refined || added.Count == 0) return false;

            int n = added.Count;
            Vector3d[] flat = new Vector3d[n];
            for (int i = 0; i < n; ++i) flat[i] = mesh.GetVertex(added[i]);
            Vector3d[] fair = solve(mesh, loop, FillTriangles, FillVertices);
            if (fair == null) return false;
            if (!step_back(mesh, FillTriangles, tris, FillVertices, flat, fair))
                return false;
            HoleFillNormals.SetNewVertexNormals(mesh, FillVertices, FillTriangles);
            return true;
        }


        static int[] sorted(HashSet<int> set)
        {
            int[] a = new int[set.Count];
            set.CopyTo(a);
            Array.Sort(a);
            return a;
        }


        // step 1. fill: the triangles, also the new ones afterwards; added: the new vertices. False if there would be too many
        internal bool Refine(DMesh3 mesh, int[] loop, HashSet<int> fill, List<int> added)
        {
            Dictionary<int, int> parent = new Dictionary<int, int>();       // the triangle of the triangulation that a piece lies in
            foreach (int t in fill) parent[t] = t;
            // the edge length wanted at a vertex: of the loop there, and of a new vertex the mean of the edge it splits
            Dictionary<int, double> size = new Dictionary<int, double>();
            int n = loop.Length;
            for (int i = 0; i < n; ++i) {
                Vector3d v = mesh.GetVertex(loop[i]);
                size[loop[i]] = 0.5 * (v.Distance(mesh.GetVertex(loop[(i + 1) % n])) + v.Distance(mesh.GetVertex(loop[(i + n - 1) % n])));
            }
            for (int pass = 0; pass < 30; ++pass) {
                List<KeyValuePair<double, int>> work = new List<KeyValuePair<double, int>>();
                HashSet<int> queued = new HashSet<int>();
                foreach (int t in sorted(fill)) {
                    Index3i te = mesh.GetTriEdges(t);
                    for (int j = 0; j < 3; ++j) {
                        if (is_inner(mesh, te[j], fill, out Index2i et) == false || queued.Add(te[j]) == false) continue;
                        Index2i ev = mesh.GetEdgeV(te[j]);
                        double len = mesh.GetVertex(ev.a).Distance(mesh.GetVertex(ev.b));
                        // (only the longest edge of both triangles: the split of another one makes thin pieces)
                        if (len > SplitFactor * 0.5 * (size[ev.a] + size[ev.b]) && longest_edge(mesh, et.a) <= len * (1 + 1e-9) && longest_edge(mesh, et.b) <= len * (1 + 1e-9))
                            work.Add(new KeyValuePair<double, int>(len, te[j]));
                    }
                }
                work.Sort((x, y) => x.Key != y.Key ? y.Key.CompareTo(x.Key) : x.Value.CompareTo(y.Value));
                HashSet<int> touched = new HashSet<int>();
                int splits = 0;
                foreach (KeyValuePair<double, int> w in work) {
                    Index2i et = mesh.GetEdgeT(w.Value), ev = mesh.GetEdgeV(w.Value);
                    if (touched.Contains(et.a) || touched.Contains(et.b)) continue;
                    double s = 0.5 * (size[ev.a] + size[ev.b]);
                    if (mesh.SplitEdge(w.Value, out DMesh3.EdgeSplitInfo info) != MeshResult.Ok) continue;
                    added.Add(info.vNew);
                    size[info.vNew] = s;
                    fill.Add(info.eNewT2); fill.Add(info.eNewT3);
                    parent[info.eNewT2] = parent[et.a]; parent[info.eNewT3] = parent[et.b];
                    touched.Add(et.a); touched.Add(et.b); touched.Add(info.eNewT2); touched.Add(info.eNewT3);
                    ++splits;
                    if (fill.Count > MaxFillTriangles) return false;
                }
                if (splits == 0) break;
                for (int k = 0; k < 5; ++k)
                    if (flip_pass(mesh, fill, parent) == 0) break;
            }
            return true;
        }


        static int flip_pass(DMesh3 mesh, HashSet<int> fill, Dictionary<int, int> parent)
        {
            int flips = 0;
            foreach (int t in sorted(fill)) {
                Index3i te = mesh.GetTriEdges(t);
                for (int j = 0; j < 3; ++j) {
                    if (is_inner(mesh, te[j], fill, out Index2i et) == false || parent[et.a] != parent[et.b]) continue;
                    if (is_delaunay(mesh, te[j])) continue;
                    if (mesh.FlipEdge(te[j], out _) == MeshResult.Ok) { ++flips; break; }
                }
            }
            return flips;
        }


        static bool is_inner(DMesh3 mesh, int eid, HashSet<int> fill, out Index2i et)
        {
            et = mesh.GetEdgeT(eid);
            return et.b != DMesh3.InvalidID && fill.Contains(et.a) && fill.Contains(et.b);
        }

        static double longest_edge(DMesh3 mesh, int tid)
        {
            Vector3d a = mesh.GetTriVertex(tid, 0), b = mesh.GetTriVertex(tid, 1), c = mesh.GetTriVertex(tid, 2);
            return Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a)));
        }

        // the angles a, b opposite to the edge add up to at most 180 degrees: sin(a + b) >= 0 (without trigonometric functions, which differ between platforms). The two
        // triangles lie in one plane: where the sum is larger they form a convex quadrangle, so the edge can be flipped
        static bool is_delaunay(DMesh3 mesh, int eid)
        {
            Index2i ev = mesh.GetEdgeV(eid), ov = mesh.GetEdgeOpposingV(eid);
            Vector3d a = mesh.GetVertex(ev.a), b = mesh.GetVertex(ev.b), c = mesh.GetVertex(ov.a), d = mesh.GetVertex(ov.b);
            Vector3d ca = (a - c).Normalized, cb = (b - c).Normalized, da = (a - d).Normalized, db = (b - d).Normalized;
            return ca.Cross(cb).Length * da.Dot(db) + ca.Dot(cb) * da.Cross(db).Length >= -1e-6;
        }


        // the positions of the vertices on the biharmonic surface, null if the solve failed. Solved near the origin, scaled by a power of two
        static Vector3d[] solve(DMesh3 mesh, int[] loop, int[] fill, int[] vertices)
        {
            HashSet<int> used = new HashSet<int>(fill);
            foreach (int v in loop) foreach (int t in mesh.VtxTrianglesItr(v)) used.Add(t);
            DSubmesh3 sub = new DSubmesh3(mesh, sorted(used));
            DMesh3 local = sub.SubMesh;
            Vector3d origin = mesh.GetVertex(loop[0]);
            double extent = 0;
            foreach (int v in local.VertexIndices()) extent = Math.Max(extent, (local.GetVertex(v) - origin).MaxAbs);
            double scale = BiharmonicHoleFill.pow2_inv(extent);
            for (int v = 0; v < local.MaxVertexID; ++v)
                if (local.IsVertex(v)) local.SetVertex(v, (local.GetVertex(v) - origin) * scale);
            HashSet<int> localLoop = new HashSet<int>();
            foreach (int v in loop) localLoop.Add(sub.MapVertexToSubmesh(v));
            List<int> free = new List<int>(vertices.Length);
            foreach (int v in vertices) free.Add(sub.MapVertexToSubmesh(v));
            List<int> ascending = new List<int>(free);
            ascending.Sort();
            if (BiharmonicHoleFill.solve_biharmonic(local, localLoop, ascending, FairIterations) == false) return null;
            Vector3d[] p = new Vector3d[free.Count];
            for (int i = 0; i < p.Length; ++i) {
                p[i] = local.GetVertex(free[i]) / scale + origin;
                if (p[i].IsFinite == false) return null;
            }
            return p;
        }


        // move the vertices from flat to fair as far as the fill stays sound; false if it does not get sound
        bool step_back(DMesh3 mesh, int[] fill, HashSet<int> fillSet, int[] vertices, Vector3d[] flat, Vector3d[] fair)
        {
            int n = vertices.Length;
            Dictionary<int, int> index = new Dictionary<int, int>(n);
            for (int i = 0; i < n; ++i) index[vertices[i]] = i;
            double[] step = new double[n];
            for (int i = 0; i < n; ++i) step[i] = 1;
            Steps = step;
            // everything the fill can meet on the way: each vertex stays on the segment from flat to fair
            AxisAlignedBox3d reach = AxisAlignedBox3d.Empty;
            foreach (int t in fill) {
                Index3i tv = mesh.GetTriangle(t);
                for (int j = 0; j < 3; ++j) reach.Contain(mesh.GetVertex(tv[j]));
            }
            foreach (Vector3d p in fair) reach.Contain(p);
            List<int> near = SmoothedHoleFill.FillAndSurroundings(mesh, fill, fillSet, reach);

            for (int round = 0; round <= StepBackRounds; ++round) {
                StepBacks = round;
                for (int i = 0; i < n; ++i)
                    mesh.SetVertex(vertices[i], step[i] >= 1 ? fair[i] : flat[i] + step[i] * (fair[i] - flat[i]));
                HashSet<int> bad = unsound(mesh, fill, fillSet, near);
                if (bad.Count == 0) return true;
                HashSet<int> back = new HashSet<int>();
                foreach (int t in bad) {
                    Index3i tv = mesh.GetTriangle(t);
                    for (int j = 0; j < 3; ++j) if (index.ContainsKey(tv[j])) back.Add(tv[j]);
                }
                if (back.Count == 0) break;         // (only triangles between vertices of the loop: no step changes them)
                for (int k = 0; k < 2; ++k)
                    foreach (int v in sorted(back))
                        foreach (int w in mesh.VtxVerticesItr(v)) if (index.ContainsKey(w)) back.Add(w);
                foreach (int v in back) { int i = index[v]; step[i] = step[i] < 0.02 ? 0 : 0.5 * step[i]; }
                // no sudden change of the step between neighbours, which would make a new fold
                for (int k = 0; k < 3; ++k)
                    for (int i = 0; i < n; ++i) {
                        double least = 1;
                        foreach (int w in mesh.VtxVerticesItr(vertices[i])) if (index.TryGetValue(w, out int o)) least = Math.Min(least, step[o]);
                        step[i] = Math.Min(step[i], 1.5 * least + 0.05);
                    }
            }
            return false;
        }


        // the triangles of the fill that intersect another triangle (exact), are flat, or are folded against a neighbour
        static HashSet<int> unsound(DMesh3 mesh, int[] fill, HashSet<int> fillSet, List<int> near)
        {
            HashSet<int> bad = new HashSet<int>();
            DSubmesh3 sub = new DSubmesh3(mesh) { ComputeTriMaps = true };
            sub.Compute(near);
            foreach (Index2i pair in MeshRepairMetrics.SelfIntersectionPairs(sub.SubMesh)) {
                int a = sub.MapTriangleToBaseMesh(pair.a), b = sub.MapTriangleToBaseMesh(pair.b);
                if (fillSet.Contains(a)) bad.Add(a);
                if (fillSet.Contains(b)) bad.Add(b);
            }
            int[] one = new int[1];
            HoleFillDegenerate degenerate = HoleFillDegenerate.Of(mesh);
            Vector3d va = Vector3d.Zero, vb = Vector3d.Zero, vc = Vector3d.Zero;
            foreach (int t in fill) {
                one[0] = t;
                mesh.GetTriVertices(t, ref va, ref vb, ref vc);
                if (SmoothedHoleFill.CountSlivers(mesh, one) > 0 || (degenerate.Below(va, vb, vc) && HoleFillDegenerate.Spoils(mesh, one, fill))) { bad.Add(t); continue; }
                Vector3d normal = LiepaHoleFill.UnitTriNormal(mesh, t);
                Index3i nbrs = mesh.GetTriNeighbourTris(t);
                for (int j = 0; j < 3; ++j)
                    if (nbrs[j] != DMesh3.InvalidID && LiepaHoleFill.NormalAngleR(normal, LiepaHoleFill.UnitTriNormal(mesh, nbrs[j])) * MathUtil.Rad2Deg > MaxFoldDeg)
                        bad.Add(t);
            }
            return bad;
        }
    }
}
