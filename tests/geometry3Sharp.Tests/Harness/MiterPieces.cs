using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Judge for spikes in a mitered offset (#3134), independent of the library's own cuts: every vertex of the result has to belong to a face prism, to the wedge over an edge or to the corner over
    /// a vertex of the input, each up to the offset planes of ALL faces that meet there. <see cref="MiteredOffsetOracle"/> bounds the distance only, by sqrt(3) * MiterLimit, and does not see a
    /// spike of several d on a flat face. For shapes without edges sharper than the miter limit
    /// </summary>
    internal sealed class MiterPieces
    {
        readonly DMesh3 mesh;
        readonly DMeshAABBTree3 tree;
        readonly double d, reach, side;
        // how far a corner may stand over the rim of an open sheet, in units of d
        const double RimSlack = 1.2;

        public MiterPieces(DMesh3 mesh, double d, double miterLimit, double side)
        {
            this.mesh = mesh;
            this.d = d;
            this.side = side;
            reach = 1.05 * Math.Sqrt(3) * miterLimit * d;
            tree = new DMeshAABBTree3(mesh, true);
        }

        /// <summary> the distance (in units of d) of the farthest vertex of the result that belongs to no piece within the tolerance; 0: there is none </summary>
        public static double LargestSpike(DMesh3 mesh, DMesh3 result, MeshMiteredOffset.OffsetModes mode, double d, double miterLimit, double tolerance = 0.05)
        {
            var sides = new List<MiterPieces>();
            if (mode != MeshMiteredOffset.OffsetModes.Inward) sides.Add(new MiterPieces(mesh, d, miterLimit, 1));
            if (mode != MeshMiteredOffset.OffsetModes.Outward) sides.Add(new MiterPieces(mesh, d, miterLimit, -1));
            double largest = 0;
            foreach (Vector3d x in result.Vertices())
            {
                double far = MeshQueries.TriangleDistance(mesh, sides[0].tree.FindNearestTriangle(x), x).Get() / d;
                if (far > Math.Max(largest, 1 + tolerance) && !sides.Any(s => s.Has(x, (1 + tolerance) * d)))
                    largest = far;
            }
            return largest;
        }

        bool Has(Vector3d x, double high)
        {
            var edges = new HashSet<int>();
            var vertices = new HashSet<int>();
            var box = new AxisAlignedBox3f(new Vector3f(x), (float)(1.001 * reach));
            tree.DoTraversal(new DMeshAABBTree3.TreeTraversal()
            {
                NextBoxF = (b, depth) => b.Intersects(box),
                NextTriangleF = t =>
                {
                    Index3i e = mesh.GetTriEdges(t), v = mesh.GetTriangle(t);
                    for (int k = 0; k < 3; k++) { edges.Add(e[k]); vertices.Add(v[k]); }
                },
            });
            return edges.Any(e => InWedge(e, x, high)) || vertices.Any(v => InCorner(v, x, high));
        }

        // over the edge, between the normals of its two faces, below both offset planes
        bool InWedge(int e, Vector3d x, double high)
        {
            Index2i t = mesh.GetEdgeT(e), v = mesh.GetEdgeV(e);
            Vector3d a = mesh.GetVertex(v.a), along = mesh.GetVertex(v.b) - a, n1 = side * mesh.GetTriNormal(t.a);
            double s = (x - a).Dot(along) / along.LengthSquared;
            Vector3d r = x - a - s * along;
            // the rim of an open sheet: a corner next to it may stand over it
            if (t.b == DMesh3.InvalidID)
                return s > -1e-4 && s < 1 + 1e-4 && r.Dot(n1) <= high && r.Dot(n1) >= 0 && (r - r.Dot(n1) * n1).Length <= RimSlack * high;
            Vector3d n2 = side * mesh.GetTriNormal(t.b);
            double c = n1.Dot(n2), k = 1 - c * c;
            double h1 = r.Dot(n1), h2 = r.Dot(n2);
            return s > -1e-4 && s < 1 + 1e-4 && h1 <= high && h2 <= high && k > 1e-12 && h1 - c * h2 >= -1e-3 * d * k && h2 - c * h1 >= -1e-3 * d * k;
        }

        // below the offset planes of all faces at the vertex, and in the cone of three of their normals
        bool InCorner(int v, Vector3d x, double high)
        {
            Vector3d r = x - mesh.GetVertex(v);
            List<Vector3d> n = mesh.VtxTrianglesItr(v).Select(t => side * mesh.GetTriNormal(t)).ToList();
            if (r.Length > reach || n.Any(m => m.Dot(r) > high)) return false;
            // the rim of an open sheet: the corner ends the ridges that run into the rim, and may stand over the rim by a little more than d
            if (mesh.IsBoundaryVertex(v)) return FromCone(n, r) <= RimSlack * high;
            double tol = 1e-5 * r.Length;
            for (int i = 0; i < n.Count; i++)
                for (int j = i + 1; j < n.Count; j++)
                    for (int k = j + 1; k < n.Count; k++)
                    {
                        double det = n[i].Dot(n[j].Cross(n[k]));
                        if (Math.Abs(det) > 1e-9 && r.Dot(n[j].Cross(n[k])) / det >= -tol && n[i].Dot(r.Cross(n[k])) / det >= -tol && n[i].Dot(n[j].Cross(r)) / det >= -tol)
                            return true;
                    }
            return false;
        }

        // the distance of r from the cone of the normals: from the sums a n1 + b n2 + c n3 with factors that are not negative
        static double FromCone(List<Vector3d> n, Vector3d r)
        {
            double nearest = r.Length;
            for (int i = 0; i < n.Count; i++)
            {
                nearest = Math.Min(nearest, (r - Math.Max(0, r.Dot(n[i])) * n[i]).Length);
                for (int j = i + 1; j < n.Count; j++)
                {
                    double c = n[i].Dot(n[j]), k = 1 - c * c;
                    if (k > 1e-12)
                    {
                        double a = (r.Dot(n[i]) - c * r.Dot(n[j])) / k, b = (r.Dot(n[j]) - c * r.Dot(n[i])) / k;
                        if (a >= 0 && b >= 0) nearest = Math.Min(nearest, (r - a * n[i] - b * n[j]).Length);
                    }
                    for (int l = j + 1; l < n.Count; l++)
                    {
                        double det = n[i].Dot(n[j].Cross(n[l]));
                        if (Math.Abs(det) > 1e-9 && r.Dot(n[j].Cross(n[l])) / det >= 0 && n[i].Dot(r.Cross(n[l])) / det >= 0 && n[i].Dot(n[j].Cross(r)) / det >= 0) return 0;
                    }
                }
            }
            return nearest;
        }
    }

    /// <summary> shapes on which the mitered offset had spikes (#3134) </summary>
    internal static class SpikeShapes
    {
        /// <summary>
        /// The bar with a chamfered edge of the report, 8 x 4 x 0.375, with one more vertex in the middle of its lower chamfer edge, moved by (along, into) in the plane of the flat bottom.
        /// Moved by 1e-4 it is still the same bar for any purpose, and so is its offset
        /// </summary>
        public static DMesh3 ChamferedBar(double along, double into)
        {
            var profile = new[] { new Vector2d(0, 0.25), new Vector2d(0, 0), new Vector2d(0.125, -0.125), new Vector2d(4, -0.125), new Vector2d(4, 0.25) };
            var m = new DMesh3();
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 5; j++)
                    m.AppendVertex(new Vector3d(4 * (i - 1) + (i == 1 && j == 2 ? along : 0), profile[j].x + (i == 1 && j == 2 ? into : 0), profile[j].y));
            for (int i = 0; i < 2; i++)
                for (int j = 0; j < 5; j++)
                {
                    int k = (j + 1) % 5;
                    m.AppendTriangle(5 * i + j, 5 * i + k, 5 * i + 5 + k);
                    m.AppendTriangle(5 * i + j, 5 * i + 5 + k, 5 * i + 5 + j);
                }
            for (int j = 1; j < 4; j++)
            {
                m.AppendTriangle(0, j + 1, j);
                m.AppendTriangle(10, 10 + j, 11 + j);
            }
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        /// <summary> the convex hull of random points: thin: a narrow bar with needle faces </summary>
        public static DMesh3 Hull(int seed, bool thin)
        {
            var r = new Random(seed);
            int n = thin ? 4 + r.Next(5) : 5 + r.Next(12);
            double sx = thin ? 0.3 + r.NextDouble() : 6, sy = thin ? 0.5 + 6 * r.NextDouble() : 6;
            var points = new Vector3d[n];
            for (int i = 0; i < n; i++) points[i] = new Vector3d((r.NextDouble() - 0.5) * sx, (r.NextDouble() - 0.5) * sy, (r.NextDouble() - 0.5) * 6);
            var m = new DMesh3(ConvexHull3.Compute(points), true);
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        /// <summary> what is left of such a hull without the faces on one side: an open sheet with sharp folds </summary>
        public static DMesh3 OpenSheet(int seed, bool thin)
        {
            DMesh3 m = Hull(seed, thin);
            var r = new Random(seed + 1);
            Vector3d n = new Vector3d(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5).Normalized;
            double at = (r.NextDouble() - 0.6) * 3;
            foreach (int t in m.TriangleIndices().ToArray())
                if ((m.GetTriCentroid(t) - m.CachedBounds.Center).Dot(n) < at) m.RemoveTriangle(t);
            return new DMesh3(m, true);
        }

        /// <summary>
        /// A rough height field over a grid, with noise in the plan too: an open sheet with folds that run into its rim, or (thickness above 0) a closed shell of that vertical thickness, whose rim is
        /// a narrow wall between sharp edges
        /// </summary>
        public static DMesh3 HeightField(int seed, double thickness)
        {
            var r = new Random(seed);
            int nx = 2 + r.Next(4), ny = 2 + r.Next(4), sheets = thickness > 0 ? 2 : 1;
            double height = 0.2 + 2.5 * r.NextDouble(), ly = 5 * (0.2 + r.NextDouble());
            var m = new DMesh3();
            var id = new int[2, nx + 1, ny + 1];
            for (int i = 0; i <= nx; i++)
                for (int j = 0; j <= ny; j++)
                {
                    bool inside = i > 0 && j > 0 && i < nx && j < ny;
                    double dx = inside ? 0.6 * (r.NextDouble() - 0.5) : 0, dy = inside ? 0.6 * (r.NextDouble() - 0.5) : 0, z = height * r.NextDouble();
                    for (int s = 0; s < sheets; s++)
                        id[s, i, j] = m.AppendVertex(new Vector3d(5.0 * (i + dx) / nx, ly * (j + dy) / ny, z - s * thickness));
                }
            for (int i = 0; i < nx; i++)
                for (int j = 0; j < ny; j++)
                {
                    bool turn = r.Next(2) == 0;
                    for (int s = 0; s < sheets; s++)
                    {
                        int a = id[s, i, j], b = id[s, i + 1, j], c = id[s, i + 1, j + 1], e = id[s, i, j + 1];
                        foreach (Index3i t in turn ? new[] { new Index3i(a, b, c), new Index3i(a, c, e) } : new[] { new Index3i(a, b, e), new Index3i(b, c, e) })
                            m.AppendTriangle(s == 0 ? t : new Index3i(t.a, t.c, t.b));
                    }
                }
            if (thickness <= 0) return m;
            foreach (int e in m.EdgeIndices().Where(m.IsBoundaryEdge).ToArray())
            {
                Index2i v = m.GetOrientedBoundaryEdgeV(e);
                if (v.a % 2 == 0)       // (the upper vertices are even, the lower one is the next)
                {
                    m.AppendTriangle(v.b, v.a, v.a + 1);
                    m.AppendTriangle(v.b, v.a + 1, v.b + 1);
                }
            }
            return m;
        }

        /// <summary> a closed shell of constant thickness over a slightly curved, noisy grid of long cells: convex and concave edges at every vertex </summary>
        public static DMesh3 Shell(int seed, double thickness, double steep = 1)
        {
            var r = new Random(seed);
            const int nx = 2, ny = 4;
            double cx = 0.02 * (r.NextDouble() - 0.3), cy = -0.05 * r.NextDouble(), noise = 0.6 * r.NextDouble(), ly = 0.3 + r.NextDouble();
            var m = new DMesh3();
            var id = new int[2, nx + 1, ny + 1];
            for (int s = 0; s < 2; s++)
                for (int i = 0; i <= nx; i++)
                    for (int j = 0; j <= ny; j++)
                    {
                        double x = 4 * (i - nx / 2.0) + 4 * noise * (r.NextDouble() - 0.5), y = ly * (j - ny / 2.0) + ly * noise * (r.NextDouble() - 0.5);
                        id[s, i, j] = m.AppendVertex(new Vector3d(x, y, steep * (cx * x * x + cy * y * y) + s * thickness));
                    }
            void Quad(int a, int b, int c, int e, bool turn)
            {
                m.AppendTriangle(turn ? b : a, turn ? c : b, turn ? e : c);
                m.AppendTriangle(turn ? b : a, turn ? e : c, turn ? a : e);
            }
            for (int i = 0; i < nx; i++)
                for (int j = 0; j < ny; j++)
                {
                    bool turn = r.Next(2) == 0;
                    Quad(id[0, i, j], id[0, i, j + 1], id[0, i + 1, j + 1], id[0, i + 1, j], turn);
                    Quad(id[1, i, j], id[1, i + 1, j], id[1, i + 1, j + 1], id[1, i, j + 1], turn);
                }
            for (int i = 0; i < nx; i++)
            {
                Quad(id[0, i, 0], id[0, i + 1, 0], id[1, i + 1, 0], id[1, i, 0], false);
                Quad(id[0, i + 1, ny], id[0, i, ny], id[1, i, ny], id[1, i + 1, ny], false);
            }
            for (int j = 0; j < ny; j++)
            {
                Quad(id[0, nx, j], id[0, nx, j + 1], id[1, nx, j + 1], id[1, nx, j], false);
                Quad(id[0, 0, j + 1], id[0, 0, j], id[1, 0, j], id[1, 0, j + 1], false);
            }
            if (Invariance.Volume(m) < 0) m.ReverseOrientation();
            return m;
        }

        /// <summary>
        /// A round plate on a round foot, both with many sides; the foot is twisted a little, so that every quad of its wall has a slight fold. The corner at the top of such a fold is open
        /// upwards: it runs into the plate and, if that is thin, out of its top (as on the real model 42882)
        /// </summary>
        public static DMesh3 FootedPlate(int sides, double twist, double thickness)
        {
            var m = new DMesh3();
            var rings = new[] { (r: 3.0, z: -6.0, turn: twist), (r: 3.0, z: 0.0, turn: 0.0), (r: 9.0, z: 0.0, turn: 0.0), (r: 9.0, z: thickness, turn: 0.0) };
            foreach (var ring in rings)
                for (int i = 0; i < sides; i++)
                {
                    double a = 2 * Math.PI * i / sides + ring.turn;
                    m.AppendVertex(new Vector3d(ring.r * Math.Cos(a), ring.r * Math.Sin(a), ring.z));
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -6)), top = m.AppendVertex(new Vector3d(0, 0, thickness));
            for (int i = 0; i < sides; i++)
            {
                int j = (i + 1) % sides;
                for (int k = 0; k < 3; k++)
                {
                    m.AppendTriangle(k * sides + i, k * sides + j, (k + 1) * sides + j);
                    m.AppendTriangle(k * sides + i, (k + 1) * sides + j, (k + 1) * sides + i);
                }
                m.AppendTriangle(bottom, j, i);
                m.AppendTriangle(top, 3 * sides + i, 3 * sides + j);
            }
            return m;
        }
    }
}
