using System;
using System.Collections.Generic;
using g3;

namespace g3
{
    public partial class ExactMeshBoolean
    {
        internal struct InsideOutPart { public int Mesh, Triangles; public double Volume, Area; public bool ClosedPart, Refused; public string Why; }
        internal List<InsideOutPart> InsideOutPartsForTests;
        double[] changedVolume, changedArea;
        internal string ChangedForTests;

        // the region where the result is another one with the absolute values: its boundary gets the piece, with the change in front of and behind it (-1, 0, 1)
        void add_changed_region(ExactMeshArrangement.OutputTriangle t, int front, int back, HashSet<int> meshes)
        {
            Vector3d o = arr.Meshes[0].CachedBounds.Center;
            Vector3d a = arr.PointToVector(t.A) - o, b = arr.PointToVector(t.B) - o, c = arr.PointToVector(t.C) - o;
            double v = a.Dot(b.Cross(c)) / 6, s = (b - a).Cross(c - a).Length / 2;
            foreach (int m in meshes) {
                changedVolume[2 * m] += v * ((back > 0 ? 1 : 0) - (front > 0 ? 1 : 0));
                changedVolume[2 * m + 1] += v * ((back < 0 ? 1 : 0) - (front < 0 ? 1 : 0));
                changedArea[m] += s;
            }
        }

        // of parts joined at an edge with four triangles: one that is closed by its own vertices (not by position), has a certainly negative volume and a negative side
        bool own_part_turned(DMesh3 mesh, List<int> joined, int[] triangleOf)
        {
            var done = new HashSet<int>();
            foreach (int root in joined) {
                if (done.Add(root) == false)
                    continue;
                var part = new List<int> { root };
                bool closed = true, seen = false;
                for (int k = 0; k < part.Count; ++k) {
                    seen |= negativeSource[triangleOf[part[k]]];
                    Index3i n = mesh.GetTriNeighbourTris(part[k]);
                    for (int j = 0; j < 3; ++j) {
                        if (n[j] < 0)
                            closed = false;
                        else if (done.Add(n[j]))
                            part.Add(n[j]);
                    }
                }
                if (closed && seen && negative_volume(mesh, part))
                    return true;
            }
            return false;
        }

        // RefuseInsideOutInputs
        int inside_out_parts(PreparedInput[] prepared)
        {
            InsideOutPartsForTests = new List<InsideOutPart>();
            int refused = 0;
            double size = 0;
            for (int m = 0; m < prepared.Length; ++m)
                size = Math.Max(size, prepared[m].Input.CachedBounds.DiagonalLength);
            double limit = RoundingMaxDisplacement * size;
            ChangedForTests = "";
            for (int m = 0; m < prepared.Length; ++m) {
                if (InsideOutMattersOfInput[m] == false)
                    continue;
                DMesh3 mesh = prepared[m].Input;
                double changed = Math.Abs(changedVolume[2 * m]) + Math.Abs(changedVolume[2 * m + 1]);
                Vector3d mid = mesh.CachedBounds.Center;
                double whole = Math.Abs(MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), v => mesh.GetVertex(v) - mid).x);
                ChangedForTests += string.Format("[{0} dV {1:G3} S {2:G3} V {3:G3}]", m, changed, changedArea[m], whole);
                if ((2 * changed <= limit * changedArea[m] || changedArea[m] <= limit * limit) && changed <= 1e-3 * whole)
                    continue;
                EdgeTable edges = EdgeTable.Build(mesh, weld_vertices(mesh));
                int[] tris, start;
                edge_components(mesh, edges, out tris, out start);
                var triangleOf = new int[mesh.MaxTriangleID];
                foreach (int ti in arr.MeshTriangles[m])
                    triangleOf[arr.Triangles[ti].Tid] = ti;
                bool attributed = false;
                foreach (int ti in arr.MeshTriangles[m])
                    attributed |= negativeSource[ti];
                var lists = new List<List<int>>();
                var open = new List<List<int>>();
                for (int c = 0; c + 1 < start.Length; ++c) {
                    var list = new List<int>();
                    bool closed = true;
                    for (int k = start[c]; k < start[c + 1]; ++k) {
                        int t = tris[k];
                        list.Add(t);
                        Index3i w = edges.Welded[t];
                        for (int j = 0; j < 3; ++j)
                            closed &= w[j] == w[(j + 1) % 3] || edges.Neighbour[3 * t + j] >= 0;
                    }
                    (closed ? lists : open).Add(list);
                }
                // the parts that are not closed by themselves (an edge with four triangles or more), joined across those edges
                int parts = lists.Count;
                if (open.Count > 0) {
                    var parent = new int[open.Count];
                    for (int i = 0; i < parent.Length; ++i) parent[i] = i;
                    var at = new Dictionary<long, int>();
                    for (int i = 0; i < open.Count; ++i)
                        foreach (int t in open[i]) {
                            Index3i w = edges.Welded[t];
                            for (int j = 0; j < 3; ++j) {
                                if (w[j] == w[(j + 1) % 3] || edges.Neighbour[3 * t + j] >= 0)
                                    continue;
                                long key = ExactMeshArrangement.EdgeKey(w[j], w[(j + 1) % 3]);
                                int other;
                                if (at.TryGetValue(key, out other))
                                    parent[find_root(parent, i)] = find_root(parent, other);
                                else
                                    at[key] = i;
                            }
                        }
                    var joined = new Dictionary<int, List<int>>();
                    for (int i = 0; i < open.Count; ++i) {
                        List<int> l;
                        int r = find_root(parent, i);
                        if (joined.TryGetValue(r, out l) == false) {
                            joined[r] = l = new List<int>();
                            lists.Add(l);
                        }
                        l.AddRange(open[i]);
                    }
                }
                for (int c = 0; c < lists.Count; ++c) {
                    List<int> list = lists[c];
                    bool seen = false;
                    int some = -1;
                    foreach (int t in list) {
                        seen |= negativeSource[triangleOf[t]];
                        if (some < 0 && arr.Triangles[triangleOf[t]].Degenerate == false)
                            some = triangleOf[t];
                    }
                    bool negative = negative_volume(mesh, list);
                    if (attributed == false && negative && some >= 0) {
                        try { seen = front_of_triangle(m, some) < 0; } catch (InvalidOperationException) { }
                    }
                    if (seen == false)
                        continue;
                    if (negative == false && c >= parts)
                        negative = own_part_turned(mesh, list, triangleOf);
                    Vector2d va = MeshMeasurements.VolumeArea(mesh, list, v => mesh.GetVertex(v) - mid);
                    InsideOutPartsForTests.Add(new InsideOutPart { Mesh = m, Triangles = list.Count, Volume = va.x, Area = va.y, ClosedPart = c < parts, Refused = negative, Why = (c < parts ? "" : "joined ") + (negative ? "turned" : "fold") });
                    if (negative)
                        refused++;
                }
            }
            return refused;
        }
    }
}
