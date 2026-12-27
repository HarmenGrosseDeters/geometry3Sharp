using System;
using g3;

namespace gs
{
    // The band certificate asks for bounds of the distance to the input at tens of millions of points (#3201), and neighbouring points need the
    // same few input triangles. NearbyTriangles walks the tree once per block of space and keeps the triangles that can matter in it.
    public partial class MeshOffset
    {
        /// <summary> (tests) the number of bounds the lists gave on this thread since it was last reset (the rest asked the tree) </summary>
        [ThreadStatic] internal static long NearbyAnswersForTests;

        /// <summary>
        /// (per thread) lists of the input triangles near the blocks of a cubic grid, for the two questions of signed_distance_bounds: the nearest
        /// triangle, and a lower bound over all triangles. Both answers are those of the tree, bit for bit; where that is not sure
        /// (rounding far from the origin, a block with too many triangles), the caller asks the tree.
        ///
        /// A block has the centre c0 and the radius R; U is an upper bound of the distance from c0 to the input. The list holds every triangle whose box
        /// can be within Reach = U + 2 R (and a little) of c0. For a point p with |p - c0| = r, every other triangle is farther than
        /// Reach - r from p, so it neither is the nearest nor lowers the bound if Reach - r is above the distance of p (checked for each point).
        /// </summary>
        sealed class NearbyTriangles
        {
            const int Slots = 64;               // blocks kept per thread
            const int MaxPerBlock = 384;        // about where a list is no faster than the tree (an input much finer than the result)
            const int TrialBlocks = 128, MinPointsPerBlock = 6;     // fewer points per list do not pay for making it

            sealed class Block
            {
                public bool Used;
                public long I, J, K;
                public int Count;               // -1: too many triangles, ask the tree
                public Vector3d Centre;
                public double Reach, Mag, Tie;
                public Entry[] Tris = new Entry[32];
            }
            struct Entry
            {
                public Vector3d A, B, C, Min, Max;
                public int Id;
            }

            readonly DMesh3 mesh;
            readonly DMeshAABBTree3 tree;
            readonly DMeshAABBTree3.NearestOrder order;
            readonly double size, radius;
            readonly Block[] blocks = new Block[Slots];
            readonly DMeshAABBTree3.TreeTraversal gather;
            Block current;
            double reachSq;
            long points, made;
            int last;
            readonly int[] close = new int[MaxPerBlock];
            bool off;

            /// <summary> size: the edge of a block. Any size gives the same results </summary>
            public NearbyTriangles(DMesh3 mesh, DMeshAABBTree3 tree, DMeshAABBTree3.NearestOrder order, double size)
            {
                this.mesh = mesh;
                this.tree = tree;
                this.order = order;
                this.size = size;
                radius = 0.8661 * size;         // (above sqrt(3) / 2)
                off = !(size > 0) || double.IsInfinity(size) || tree.TriangleFilterF != null || !order.Valid;
                gather = new DMeshAABBTree3.TreeTraversal {
                    NextBoxDF = (box, depth) => current.Count >= 0 && box_lower_sq(box, current.Centre) <= reachSq,
                    NextTriangleF = add
                };
            }

            /// <summary> the indices 0 .. tris.Length - 1, ordered by the group of 4 x 4 x 4 blocks that a triangle's centre is in: those that a thread keeps, so a list is
            /// made about once. In a group they stay in their order, in which the next one is mostly a neighbour (so it is on the same side of the input) </summary>
            public static int[] ByBlock(DMesh3 surface, int[] tris, double size)
            {
                int[] order = new int[tris.Length];
                GroupKey[] key = new GroupKey[tris.Length];
                Vector3d min = surface.CachedBounds.Min;
                double group = 4 * size;
                min = new Vector3d(Math.Floor(min.x / group), Math.Floor(min.y / group), Math.Floor(min.z / group));
                for (int i = 0; i < order.Length; ++i) {
                    Vector3d c = surface.GetTriCentroid(tris[i]) / group - min;
                    order[i] = i;
                    key[i] = new GroupKey { Group = (number(c.x) << 42) | (number(c.y) << 21) | number(c.z), Index = i };
                }
                Array.Sort(key, order);
                return order;
            }
            static ulong number(double x) { return (x > 0) ? (ulong)Math.Min(x, 2097151.0) : 0; }

            struct GroupKey : IComparable<GroupKey>
            {
                public ulong Group;
                public int Index;
                public int CompareTo(GroupKey o) { return (Group != o.Group) ? Group.CompareTo(o.Group) : Index.CompareTo(o.Index); }
            }

            void add(int tid)
            {
                Block b = current;
                if (b.Count < 0) return;
                Entry e = new Entry { Id = tid };
                mesh.GetTriVertices(tid, ref e.A, ref e.B, ref e.C);
                if (tri_aabb_lower_sq(e.A, e.B, e.C, b.Centre) > reachSq) return;
                if (b.Count == MaxPerBlock) { b.Count = -1; return; }
                e.Min = new Vector3d(Math.Min(e.A.x, Math.Min(e.B.x, e.C.x)), Math.Min(e.A.y, Math.Min(e.B.y, e.C.y)), Math.Min(e.A.z, Math.Min(e.B.z, e.C.z)));
                e.Max = new Vector3d(Math.Max(e.A.x, Math.Max(e.B.x, e.C.x)), Math.Max(e.A.y, Math.Max(e.B.y, e.C.y)), Math.Max(e.A.z, Math.Max(e.B.z, e.C.z)));
                if (b.Count == b.Tris.Length) Array.Resize(ref b.Tris, 2 * b.Count);
                b.Tris[b.Count++] = e;
            }

            Block block_at(Vector3d p)
            {
                double x = Math.Floor(p.x / size), y = Math.Floor(p.y / size), z = Math.Floor(p.z / size);
                const double Max = 1L << 50;
                if (!(Math.Abs(x) < Max && Math.Abs(y) < Max && Math.Abs(z) < Max)) return null;
                long i = (long)x, j = (long)y, k = (long)z;
                int slot = (int)((i & 3) | ((j & 3) << 2) | ((k & 3) << 4));
                Block b = blocks[slot];
                if (b == null) blocks[slot] = b = new Block();
                if (b.Used && b.I == i && b.J == j && b.K == k) return b;
                if (++made > TrialBlocks && points < MinPointsPerBlock * made) { off = true; return null; }
                b.Used = true;
                b.I = i; b.J = j; b.K = k;
                fill(b, new Vector3d((x + 0.5) * size, (y + 0.5) * size, (z + 0.5) * size));
                return b;
            }

            void fill(Block b, Vector3d centre)
            {
                b.Centre = centre;
                b.Count = -1;
                double dsq;
                int near = tree.FindNearestTriangle(centre, out dsq);
                if (near == DMesh3.InvalidID) return;
                b.Reach = (triangle_upper(mesh, near, centre) + 2 * radius) * 1.0001;
                reachSq = ExactInterval.Up(b.Reach * b.Reach);
                if (!(reachSq > NormalSqLo && reachSq < NormalSqHi)) return;
                b.Count = 0;
                current = b;
                tree.DoTraversal(gather);
                // the squared distances are differences of products of the triangles' edges and the distance: what rounding can change in them
                double edge = 0, mag = Math.Max(Math.Abs(centre.x), Math.Max(Math.Abs(centre.y), Math.Abs(centre.z))) + b.Reach;
                for (int i = 0; i < b.Count; ++i) edge = Math.Max(edge, (b.Tris[i].Max - b.Tris[i].Min).Length);
                double len = edge + 2 * b.Reach;
                b.Mag = mag;
                b.Tie = 1e-13 * len * len;
            }

            /// <summary>
            /// uHi: the upper bound triangle_upper of the triangle that tree.FindNearestTriangle(p) returns; uLo: the smallest of uHi and the lower bounds
            /// of all triangles, as the tree gives it. False: not known here (nothing is set), ask the tree
            /// </summary>
            public bool TryBounds(Vector3d p, out double uLo, out double uHi)
            {
                uLo = uHi = 0;
                if (off) return false;
                points++;
                Block b = block_at(p);
                if (b == null || b.Count <= 0) return false;
                Entry[] tris = b.Tris;
                int n = b.Count, best = -1;
                double nearest = double.MaxValue, stop = double.MaxValue;
                bool several = false;
                if (last < n) stop = MeshQueries.TriDistanceSqr(ref tris[last].A, ref tris[last].B, ref tris[last].C, ref p) + b.Tie;
                int k = 0;
                for (int i = 0; i < n; ++i) {
                    if (box_gap_sq(ref tris[i], ref p) > stop) continue;
                    close[k++] = i;
                    double d = MeshQueries.TriDistanceSqr(ref tris[i].A, ref tris[i].B, ref tris[i].C, ref p);
                    if (d < nearest) { nearest = d; best = i; several = false; if (d + b.Tie < stop) stop = d + b.Tie; }
                    else if (d == nearest) several = true;
                }
                if (best < 0) return false;
                if (several) {      // (eg the two triangles of an edge: the search returns the one it visits first)
                    int first = best;
                    for (int j = 0; j < k; ++j) {
                        int i = close[j];
                        if (i <= first || box_gap_sq(ref tris[i], ref p) > stop) continue;
                        if (MeshQueries.TriDistanceSqr(ref tris[i].A, ref tris[i].B, ref tris[i].C, ref p) != nearest) continue;
                        if (!visited(ref tris[i], p, nearest, b.Mag)) return false;
                        if (order.Before(tris[i].Id, tris[best].Id, p)) best = i;
                    }
                }
                if (!visited(ref tris[best], p, nearest, b.Mag)) return false;
                last = best;
                Triangle3d tri = new Triangle3d(tris[best].A, tris[best].B, tris[best].C);
                Vector3d q, bary;
                DistPoint3Triangle3.DistanceSqr(ref p, ref tri, out q, out bary);
                double hi = CertifiedTriangleBounds.PointTriangleUpper(p, tri.V0, tri.V1, tri.V2, bary.y, bary.z);
                if (!((hi + CertifiedTriangleBounds.LengthUpper(p, b.Centre)) * 1.00001 < b.Reach)) return false;
                double lo = hi, loSq = ExactInterval.Up(hi * hi);
                // (a triangle left out above has a box farther than stop, so its lower bound is not below hi if stop is above the square of hi)
                bool all = !(loSq < stop * (1.0 - 1e-15));
                for (int j = 0; j < (all ? n : k); ++j) {
                    int i = all ? j : close[j];
                    if (box_gap_sq(ref tris[i], ref p) * (1.0 - 1e-15) >= loSq) continue;
                    if (tri_aabb_lower_sq(tris[i].A, tris[i].B, tris[i].C, p) >= loSq) continue;
                    tri = new Triangle3d(tris[i].A, tris[i].B, tris[i].C);
                    double l = triangle_lower_tri(ref tri, p);
                    if (l < lo) { lo = l; loSq = ExactInterval.Up(l * l); }
                }
                uLo = lo;
                uHi = hi;
                NearbyAnswersForTests++;
                return true;
            }

            /// <summary> what is done with a triangle; returns the squared reach that is still asked (negative: no more) </summary>
            public delegate double Visitor(ref Triangle3d tri);

            /// <summary> visits all triangles that can be within the square root of reachSq of p, and maybe others. False: they are not known here (none was visited), ask the tree </summary>
            public bool TryVisit(Vector3d p, double reachSq, Visitor visit)
            {
                if (off) return false;
                Block b = block_at(p);
                if (b == null || b.Count <= 0) return false;
                if (!((Math.Sqrt(reachSq) + CertifiedTriangleBounds.LengthUpper(p, b.Centre)) * 1.00001 < b.Reach)) return false;
                Entry[] tris = b.Tris;
                for (int i = 0; i < b.Count && reachSq >= 0; ++i) {
                    if (box_gap_sq(ref tris[i], ref p) * (1.0 - 1e-15) > reachSq) continue;
                    var tri = new Triangle3d(tris[i].A, tris[i].B, tris[i].C);
                    reachSq = visit(ref tri);
                }
                return true;
            }

            // the search visits a triangle whose boxes are all nearer than it is. They are, by the padding of the boxes, unless rounding is larger
            bool visited(ref Entry e, Vector3d p, double distSqr, double mag)
            {
                return order.BoxDistanceSqr(e.Id, p) + 6e-14 * Math.Sqrt(distSqr) * mag < distSqr;
            }

            static double box_gap_sq(ref Entry e, ref Vector3d p)
            {
                double x = (p.x < e.Min.x) ? (e.Min.x - p.x) : ((p.x > e.Max.x) ? (p.x - e.Max.x) : 0);
                double y = (p.y < e.Min.y) ? (e.Min.y - p.y) : ((p.y > e.Max.y) ? (p.y - e.Max.y) : 0);
                double z = (p.z < e.Min.z) ? (e.Min.z - p.z) : ((p.z > e.Max.z) ? (p.z - e.Max.z) : 0);
                return x * x + y * y + z * z;
            }
        }
    }
}
