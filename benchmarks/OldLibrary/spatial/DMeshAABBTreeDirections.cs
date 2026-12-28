using System;

namespace g3
{
    // Bounds of the boxes and triangles of the tree in ten directions besides the axes (a k-DOP: the 6 diagonals of the faces of a cube and its 4 space diagonals). A long thin
    // triangle that runs diagonally has an axis-parallel box that is nearly empty, so a search on a mesh of many of them tests hundreds of boxes and triangles that are far
    // away (#3147). Opt-in and internal: on an ordinary mesh the extra comparisons cost more than they save. The nearest triangle and the crossing counts are those of the search without them, bit for bit
    public partial class DMeshAABBTree3
    {
        const int Directions = 10;
        const double WalkMargin = 1.002;        // of the squared distance in DoTraversalNear
        const double PayingVisits = 100;        // boxes and triangles per search below which the bounds are not even built
        double[] boxBounds, triBounds;          // for each box / triangle ID: the smallest and largest value in each direction
        double boundsSize, boundsMag;           // the diagonal of the mesh's box, its largest coordinate

        internal bool HasDirectionBounds { get { return boxBounds != null; } }
        internal void DropDirectionBounds() { boxBounds = triBounds = null; }

        /// <summary>
        /// Builds the bounds and keeps them if they save more than half of the boxes and triangles that a search for the nearest triangle visits, counted (not timed, so it is the
        /// same everywhere) at 256 points at this distance from the surface. Not while other threads search
        /// </summary>
        internal bool UseDirectionBoundsIfTheyPay(double distance)
        {
            DropDirectionBounds();
            if (mesh_timestamp != mesh.ShapeTimestamp || mesh.TriangleCount == 0) return false;
            long without = 0, with = 0;
            int n = count_visits(distance, false, ref without);
            if (n == 0 || without < PayingVisits * n) return false;
            BuildDirectionBounds();
            count_visits(distance, true, ref with);
            if (2 * with < without) return true;
            DropDirectionBounds();
            return false;
        }

        int count_visits(double distance, bool bounds, ref long visits)
        {
            int step = Math.Max(1, mesh.MaxTriangleID / 256), n = 0;
            for (int t = step / 2; t < mesh.MaxTriangleID; t += step) {
                if (!mesh.IsTriangle(t)) continue;
                Vector3d p = mesh.GetTriCentroid(t) + distance * mesh.GetTriNormal(t);
                if (!p.IsFinite) continue;
                var q = new DirectionQuery(this, p, double.MaxValue);
                q.Off = !bounds;
                int tid = DMesh3.InvalidID;
                find_nearest_bounded(root_index, ref q, ref tid);
                visits += q.Visits; ++n;
            }
            return n;
        }

        internal void BuildDirectionBounds()
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.BuildDirectionBounds: mesh has been modified since tree construction");
            AxisAlignedBox3d box = mesh.CachedBounds;
            boundsSize = box.DiagonalLength;
            boundsMag = Math.Max(box.Max.MaxAbs, box.Min.MaxAbs);
            var tris = new double[2 * Directions * mesh.MaxTriangleID];
            foreach (int t in mesh.TriangleIndices()) {
                int o = 2 * Directions * t;
                Index3i v = mesh.GetTriangle(t);
                Along a = new Along(mesh.GetVertex(v.a)), b = new Along(mesh.GetVertex(v.b)), c = new Along(mesh.GetVertex(v.c));
                for (int j = 0; j < Directions; ++j) {
                    double lo = Math.Min(a[j], Math.Min(b[j], c[j])), hi = Math.Max(a[j], Math.Max(b[j], c[j]));
                    bool finite = MathUtil.IsFinite(lo) && MathUtil.IsFinite(hi);       // (else never left out)
                    tris[o + 2 * j] = finite ? lo : double.NegativeInfinity;
                    tris[o + 2 * j + 1] = finite ? hi : double.PositiveInfinity;
                }
            }
            var boxes = new double[2 * Directions * box_to_index.Length];
            build_box_bounds(root_index, boxes, tris);
            triBounds = tris;
            boxBounds = boxes;
        }

        void build_box_bounds(int iBox, double[] boxes, double[] tris)
        {
            int o = 2 * Directions * iBox, idx = box_to_index[iBox];
            clear_bounds(boxes, o);
            if (idx < triangles_end) {
                for (int i = 1; i <= index_list[idx]; ++i) join_bounds(boxes, o, tris, 2 * Directions * index_list[idx + i]);
                return;
            }
            int i0 = index_list[idx];
            int c1 = i0 < 0 ? -i0 - 1 : i0 - 1;
            build_box_bounds(c1, boxes, tris);
            join_bounds(boxes, o, boxes, 2 * Directions * c1);
            if (i0 < 0) return;
            int c2 = index_list[idx + 1] - 1;
            build_box_bounds(c2, boxes, tris);
            join_bounds(boxes, o, boxes, 2 * Directions * c2);
        }
        static void clear_bounds(double[] f, int o)
        {
            for (int j = 0; j < Directions; ++j) { f[o + 2 * j] = double.PositiveInfinity; f[o + 2 * j + 1] = double.NegativeInfinity; }
        }
        static void join_bounds(double[] f, int o, double[] g, int q)
        {
            for (int j = 0; j < 2 * Directions; j += 2) {
                f[o + j] = Math.Min(f[o + j], g[q + j]);
                f[o + j + 1] = Math.Max(f[o + j + 1], g[q + j + 1]);
            }
        }

        // the values of a point or a vector in the ten directions (not of unit length: sqrt(2) the first six, sqrt(3) the others)
        struct Along
        {
            public double A, B, C, D, E, F, G, H, I, J;
            public Along(Vector3d p)
            {
                A = p.x + p.y; B = p.x - p.y; C = p.x + p.z; D = p.x - p.z; E = p.y + p.z; F = p.y - p.z;
                G = A + p.z; H = A - p.z; I = B + p.z; J = B - p.z;
            }
            public double this[int k] {
                get { switch (k) { case 0: return A; case 1: return B; case 2: return C; case 3: return D; case 4: return E; case 5: return F; case 6: return G; case 7: return H; case 8: return I; default: return J; } }
            }
        }

        // A point and the square of the distance that still counts. What the bounds leave out is farther than that by more than the rounding of the values (Error) and of the
        // squared distances: those are differences of products of lengths up to the size of the mesh and the distance, so of nearly equal ones the farther can come out nearer
        struct DirectionQuery
        {
            public readonly Vector3d P;
            readonly Along at;
            readonly double size, error;
            public double Near;
            double reach2, reach3;
            public bool Off;                // (only counts)
            public long Visits;

            public DirectionQuery(DMeshAABBTree3 tree, Vector3d p, double near)
            {
                P = p; at = new Along(p);
                size = tree.boundsSize; error = 4e-15 * (tree.boundsMag + p.MaxAbs);
                Off = false; Visits = 0; Near = 0; reach2 = reach3 = 0;
                Set(near);
            }
            public void Set(double near)
            {
                Near = near;
                double r = size + Math.Sqrt(near), sq = near + 1e-13 * r * r;
                reach2 = Math.Sqrt(2 * sq) * (1 + 1e-14) + error;
                reach3 = Math.Sqrt(3 * sq) * (1 + 1e-14) + error;
            }
            public bool Farther(double[] f, int id)
            {
                if (Off) return false;
                int o = 2 * Directions * id;
                double r = reach2;
                if (f[o] - at.A > r || at.A - f[o + 1] > r || f[o + 2] - at.B > r || at.B - f[o + 3] > r || f[o + 4] - at.C > r || at.C - f[o + 5] > r
                    || f[o + 6] - at.D > r || at.D - f[o + 7] > r || f[o + 8] - at.E > r || at.E - f[o + 9] > r || f[o + 10] - at.F > r || at.F - f[o + 11] > r) return true;
                r = reach3;
                return f[o + 12] - at.G > r || at.G - f[o + 13] > r || f[o + 14] - at.H > r || at.H - f[o + 15] > r || f[o + 16] - at.I > r || at.I - f[o + 17] > r
                    || f[o + 18] - at.J > r || at.J - f[o + 19] > r;
            }
        }

        int find_nearest_bounded(Vector3d p, ref double nearestSqr)
        {
            var q = new DirectionQuery(this, p, nearestSqr);
            int tid = DMesh3.InvalidID;
            find_nearest_bounded(root_index, ref q, ref tid);
            nearestSqr = q.Near;
            return tid;
        }

        // find_nearest_tri, in the same order
        void find_nearest_bounded(int iBox, ref DirectionQuery q, ref int tID)
        {
            ++q.Visits;
            if (q.Farther(boxBounds, iBox)) return;
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                for (int i = 1; i <= n; ++i) {
                    int t = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(t) == false) continue;
                    if (q.Farther(triBounds, t)) continue;
                    ++q.Visits;
                    double sq = MeshQueries.TriDistanceSqr(mesh, t, q.P);
                    if (sq < q.Near) { q.Set(sq); tID = t; }
                }
                return;
            }
            int c1 = index_list[idx];
            if (c1 < 0) {
                c1 = -c1 - 1;
                if (box_distance_sqr(c1, q.P) <= q.Near) find_nearest_bounded(c1, ref q, ref tID);
                return;
            }
            c1 = c1 - 1;
            int c2 = index_list[idx + 1] - 1;
            double d1 = box_distance_sqr(c1, q.P), d2 = box_distance_sqr(c2, q.P);
            if (!(d1 < d2)) { int c = c1; c1 = c2; c2 = c; double d = d1; d1 = d2; d2 = d; }
            if (!(d1 < q.Near)) return;
            find_nearest_bounded(c1, ref q, ref tID);
            if (d2 < q.Near) find_nearest_bounded(c2, ref q, ref tID);
        }

        /// <summary>
        /// DoTraversal without the boxes and triangles that are certainly farther from p than the root of reachSq(), by a thousandth: the lower bound that the band certificate
        /// computes for a needle can be some 1e-4 below its distance (more for an extremely thin one), and leaving that one out can change the certificate slightly. It stays valid.
        /// reachSq may fall during the search. Needs the bounds
        /// </summary>
        internal void DoTraversalNear(TreeTraversal traversal, Vector3d p, Func<double> reachSq)
        {
            if (mesh_timestamp != mesh.ShapeTimestamp)
                throw new Exception("DMeshAABBTree3.DoTraversalNear: mesh has been modified since tree construction");
            double near = reachSq();
            var q = new DirectionQuery(this, p, WalkMargin * near);
            traversal_near(root_index, 0, traversal, ref q, ref near, reachSq);
        }
        void traversal_near(int iBox, int depth, TreeTraversal traversal, ref DirectionQuery q, ref double near, Func<double> reachSq)
        {
            if (!next_box(traversal, iBox, depth) || q.Farther(boxBounds, iBox)) return;
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int n = index_list[idx];
                for (int i = 1; i <= n; ++i) {
                    int t = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(t) == false) continue;
                    if (q.Farther(triBounds, t)) continue;
                    traversal.NextTriangleF(t);
                    double now = reachSq();
                    if (now != near) { near = now; q.Set(WalkMargin * now); }
                }
                return;
            }
            int i0 = index_list[idx];
            traversal_near(i0 < 0 ? -i0 - 1 : i0 - 1, depth + 1, traversal, ref q, ref near, reachSq);
            if (i0 > 0) traversal_near(index_list[idx + 1] - 1, depth + 1, traversal, ref q, ref near, reachSq);
        }

        // The ray from a point along a direction: between which parameters it is within the bounds. The bounds are widened by far more than the rounding of the values
        struct DirectionRay
        {
            readonly Along at, inverse;
            readonly double wide;
            public DirectionRay(DMeshAABBTree3 tree, Vector3d origin, Vector3d direction)
            {
                at = new Along(origin);
                inverse = new Along(direction);
                inverse.A = 1 / inverse.A; inverse.B = 1 / inverse.B; inverse.C = 1 / inverse.C; inverse.D = 1 / inverse.D; inverse.E = 1 / inverse.E; inverse.F = 1 / inverse.F;
                inverse.G = 1 / inverse.G; inverse.H = 1 / inverse.H; inverse.I = 1 / inverse.I; inverse.J = 1 / inverse.J;
                wide = 2e-13 * (tree.boundsMag + origin.MaxAbs);
            }
            public bool Misses(double[] f, int id)
            {
                double t0 = 0, t1 = double.PositiveInfinity;
                int o = 2 * Directions * id;
                return !(cut(f, o, at.A, inverse.A, ref t0, ref t1) && cut(f, o + 2, at.B, inverse.B, ref t0, ref t1) && cut(f, o + 4, at.C, inverse.C, ref t0, ref t1)
                    && cut(f, o + 6, at.D, inverse.D, ref t0, ref t1) && cut(f, o + 8, at.E, inverse.E, ref t0, ref t1) && cut(f, o + 10, at.F, inverse.F, ref t0, ref t1)
                    && cut(f, o + 12, at.G, inverse.G, ref t0, ref t1) && cut(f, o + 14, at.H, inverse.H, ref t0, ref t1) && cut(f, o + 16, at.I, inverse.I, ref t0, ref t1)
                    && cut(f, o + 18, at.J, inverse.J, ref t0, ref t1));
            }
            bool cut(double[] f, int o, double x, double inv, ref double t0, ref double t1)
            {
                if (!(Math.Abs(inv) < 1e3)) return true;    // (nearly along the planes: says nothing)
                double a = (f[o] - wide - x) * inv, b = (f[o + 1] + wide - x) * inv;
                if (a > b) { double c = a; a = b; b = c; }
                if (a > t0) t0 = a;
                if (b < t1) t1 = b;
                return !(t0 > t1);
            }
        }

        int count_crossings_bounded(int iBox, ref Ray3d ray, ref Vector3d lineDirection, ref DirectionRay r)
        {
            if (r.Misses(boxBounds, iBox)) return 0;
            int idx = box_to_index[iBox], hits = 0;
            if (idx < triangles_end) {
                int n = index_list[idx];
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                for (int i = 1; i <= n; ++i) {
                    int t = index_list[idx + i];
                    if (TriangleFilterF != null && TriangleFilterF(t) == false) continue;
                    if (r.Misses(triBounds, t)) continue;
                    mesh.GetTriVertices(t, ref a, ref b, ref c);
                    if (ExactRayTriangle.RayHitPerturbedDirection(ray.Origin, lineDirection, a, b, c) != ExactRayTriangle.Miss) hits++;
                }
                return hits;
            }
            int i0 = index_list[idx], c1 = i0 < 0 ? -i0 - 1 : i0 - 1;
            if (box_ray_intersect_t(c1, ray) <= double.MaxValue) hits += count_crossings_bounded(c1, ref ray, ref lineDirection, ref r);
            if (i0 < 0) return hits;
            int c2 = index_list[idx + 1] - 1;
            if (box_ray_intersect_t(c2, ray) <= double.MaxValue) hits += count_crossings_bounded(c2, ref ray, ref lineDirection, ref r);
            return hits;
        }
    }
}
