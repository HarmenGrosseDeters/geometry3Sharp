using System;
using System.Collections.Generic;

namespace g3
{
    // The fill mesh of PlanarHoleFiller and PlanarSpansFiller, in the unit box of their Fill(): the constrained
    // Delaunay triangulation of the rings, of which the triangles with their center inside are kept.
    static class PlanarFillMesher
    {
        // gridded fills keep their grid vertices this far (in grid steps) from the rings
        const double GridClearance = 0.1;

        // ringVertices: per ring point the mesh vertex, InvalidID if it has none. cut[r]: every edge of ring r is a
        // boundary edge of the mesh. UVs and normals are those of the rect of side width the fillers used before.
        public static DMesh3 Mesh(IList<Polygon2d> rings, Func<Vector2d, bool> inside, float width, int nDivisions,
            out int[][] ringVertices, out bool[] cut)
        {
            var mesh = new DMesh3();
            mesh.EnableVertexNormals(-Vector3f.AxisY);
            mesh.EnableVertexUVs(Vector2f.Zero);
            mesh.EnableTriangleGroups();
            ringVertices = new int[rings.Count][];
            cut = new bool[rings.Count];

            var input = new ConstrainedMesh2Input();
            var first = new int[rings.Count];
            for (int r = 0; r < rings.Count; ++r) {
                first[r] = input.Points.Count;
                int n = rings[r].VertexCount;
                for (int i = 0; i < n; ++i)
                    input.Points.Add(rings[r][i]);
                for (int i = 0; i < n; ++i)
                    input.Segments.Add(new Mesh2Segment(first[r] + i, first[r] + (i + 1) % n));
                ringVertices[r] = new int[n];
                for (int i = 0; i < n; ++i)
                    ringVertices[r][i] = DMesh3.InvalidID;
            }
            if (nDivisions > 1)
                add_grid_points(input.Points, rings, inside, width, nDivisions);

            ConstrainedTriangulation2Result result = new ConstrainedDelaunayMesh2().Compute(input);
            ConstrainedMesh2 exact = result.Mesh;
            if (result.Status == Triangulation2Status.Failed || exact == null)
                return mesh;

            var meshID = new int[exact.Vertices.Count];
            for (int i = 0; i < meshID.Length; ++i)
                meshID[i] = DMesh3.InvalidID;
            foreach (Index3i t in exact.Triangles) {
                Vector2d center = (exact.Vertices[t.a] + exact.Vertices[t.b] + exact.Vertices[t.c]) / 3;
                if (inside(center) == false)
                    continue;
                Index3i ids = Index3i.Zero;
                for (int k = 0; k < 3; ++k) {
                    int v = t[k];
                    if (meshID[v] == DMesh3.InvalidID) {
                        Vector2d p = exact.Vertices[v];
                        meshID[v] = mesh.AppendVertex(new NewVertexInfo(new Vector3d(p.x, p.y, 0), -Vector3f.AxisY) {
                            bHaveUV = true,
                            uv = new Vector2f((float)(p.x / width + 0.5), (float)(p.y / width + 0.5))
                        });
                    }
                    ids[k] = meshID[v];
                }
                mesh.AppendTriangle(ids, 0);
            }

            for (int r = 0; r < rings.Count; ++r) {
                int n = rings[r].VertexCount;
                for (int i = 0; i < n; ++i) {
                    int v = exact.InputToVertex[first[r] + i];
                    if (v >= 0)
                        ringVertices[r][i] = meshID[v];
                }
                cut[r] = n > 2;
                for (int i = 0; i < n && cut[r]; ++i) {
                    int a = ringVertices[r][i], b = ringVertices[r][(i + 1) % n];
                    int eid = (a == DMesh3.InvalidID || b == DMesh3.InvalidID || a == b) ? DMesh3.InvalidID : mesh.FindEdge(a, b);
                    cut[r] = eid != DMesh3.InvalidID && mesh.IsBoundaryEdge(eid);
                }
            }
            return mesh;
        }

        // the points of the grid with nDivisions per side that lie inside and clear of all rings
        static void add_grid_points(IList<Vector2d> points, IList<Polygon2d> rings, Func<Vector2d, bool> inside,
            double width, int nDivisions)
        {
            double step = width / (nDivisions - 1), min = -width / 2, clear = GridClearance * step;
            var near = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Polygon2d ring in rings) {
                for (int i = 0; i < ring.VertexCount; ++i) {
                    Vector2d a = ring[i], b = ring[(i + 1) % ring.VertexCount];
                    var segment = new Segment2d(a, b);
                    int y0 = index(Math.Min(a.y, b.y) - clear, min, step, nDivisions);
                    int y1 = index(Math.Max(a.y, b.y) + clear, min, step, nDivisions) + 1;
                    for (int y = y0; y <= y1 && y < nDivisions; ++y) {
                        // the x range of the part of the edge within the clearance of this row
                        double py = min + y * step, t0 = 0, t1 = 1;
                        if (a.y != b.y) {
                            double s = (py - clear - a.y) / (b.y - a.y), e = (py + clear - a.y) / (b.y - a.y);
                            t0 = Math.Max(0, Math.Min(s, e));
                            t1 = Math.Min(1, Math.Max(s, e));
                            if (t0 > t1)
                                continue;
                        }
                        double xa = a.x + t0 * (b.x - a.x), xb = a.x + t1 * (b.x - a.x);
                        int x0 = index(Math.Min(xa, xb) - clear, min, step, nDivisions);
                        int x1 = index(Math.Max(xa, xb) + clear, min, step, nDivisions) + 1;
                        for (int x = x0; x <= x1 && x < nDivisions; ++x) {
                            var p = new Vector2d(min + x * step, py);
                            if (segment.DistanceSquared(p) <= clear * clear)
                                near.Add((long)y * nDivisions + x);
                        }
                    }
                }
            }
            for (int y = 0; y < nDivisions; ++y) {
                for (int x = 0; x < nDivisions; ++x) {
                    var p = new Vector2d(min + x * step, min + y * step);
                    if (near.Contains((long)y * nDivisions + x) == false && inside(p))
                        points.Add(p);
                }
            }
        }

        static int index(double v, double min, double step, int count)
        {
            return (int)MathUtil.Clamp(Math.Floor((v - min) / step), 0, count - 1);
        }
    }
}
