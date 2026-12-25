using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;

namespace g3
{
    /// <summary>
    /// Find mesh triangles enclosed by a curve embedded in the mesh
    /// If a seed triangle in the enclosed region is not provided, then the
    /// smaller of the two largest connected-components is chosen as the "inside".
    /// The curve points can be far apart: between two points, the triangles nearest to the straight segment are taken.
    /// The triangles that the curve crosses (<see cref="PathTriangles"/>) are part of the result with a seed, and not
    /// part of it without one.
    /// </summary>
    public class MeshFacesFromLoop
    {
        public DMesh3 Mesh;

        DCurve3 Curve;
        int[] InitialLoopT;

        List<int> PathT;
        List<int> InteriorT;

        // false if the seed lies on the curve itself: it belongs to neither side, and only the path is selected
        internal bool SeedHasSide = true;

        public MeshFacesFromLoop(DMesh3 Mesh, DCurve3 SpaceCurve, ISpatial Spatial)
        {
            if (SpaceCurve == null)
                throw new ArgumentNullException(nameof(SpaceCurve));
            this.Mesh = Mesh;

            int N = SpaceCurve.VertexCount;
            Curve = SpaceCurve;
            InitialLoopT = new int[N];
            for (int i = 0; i < N; ++i)
                InitialLoopT[i] = Spatial.FindNearestTriangle(SpaceCurve[i]);

            find_path();
            find_interior_from_tris();
        }


        /// <summary>
        /// tSeed is a triangle on the enclosed side of the curve. If the curve crosses it, the side of its centroid is
        /// taken; where a point inside the curve is known, use the constructor with a seed point. A seed exactly on the curve
        /// has no side: only the path is selected.
        /// </summary>
        public MeshFacesFromLoop(DMesh3 Mesh, DCurve3 SpaceCurve, ISpatial Spatial, int tSeed)
            : this(Mesh, SpaceCurve, Spatial, tSeed, null)
        {
        }

        /// <summary>
        /// vSeed is a point on the mesh on the enclosed side of the curve; it may lie in a triangle that the curve crosses.
        /// </summary>
        public MeshFacesFromLoop(DMesh3 Mesh, DCurve3 SpaceCurve, ISpatial Spatial, Vector3d vSeed)
            : this(Mesh, SpaceCurve, Spatial, Spatial.FindNearestTriangle(vSeed), vSeed)
        {
        }

        // vSeed: the seed point in tSeed, if known
        internal MeshFacesFromLoop(DMesh3 Mesh, DCurve3 SpaceCurve, ISpatial Spatial, int tSeed, Vector3d? vSeed)
        {
            if (SpaceCurve == null)
                throw new ArgumentNullException(nameof(SpaceCurve));
            this.Mesh = Mesh;

            int N = SpaceCurve.VertexCount;
            Curve = SpaceCurve;
            InitialLoopT = new int[N];
            for (int i = 0; i < N; ++i)
                InitialLoopT[i] = Spatial.FindNearestTriangle(SpaceCurve[i]);

            find_path();
            find_interior_from_seed(tSeed, vSeed);
        }

        /// <summary>
        /// returns new array containing selected triangles 
        /// </summary>
        public int[] ToArray()
        {
            return InteriorT.ToArray();
        }

        public MeshFaceSelection ToSelection()
        {
            MeshFaceSelection selection = new MeshFaceSelection(Mesh);
            selection.Select(InteriorT);
            return selection;
        }

        public IList<int> PathTriangles {
            get { return PathT; }
        }
        public IList<int> InteriorTriangles {
            get { return InteriorT; }
        }


        // The connected components of the mesh without the path triangles that border on the path, each with its
        // triangles in the ring beside the path, in the order of the path.
        // assumes PathT contains set of triangles
        // that are fully connected, ie a flood-fill cannot escape!
        List<List<int>> find_regions_beside_path()
        {
            HashSet<int> path = new HashSet<int>(PathT);
            Dictionary<int, int> regionOf = new Dictionary<int, int>();
            List<List<int>> rings = new List<List<int>>();
            HashSet<int> inRing = new HashSet<int>();
            Stack<int> stack = new Stack<int>();
            foreach (int pathT in PathT) {
                Index3i nbrs = Mesh.GetTriNeighbourTris(pathT);
                for (int j = 0; j < 3; ++j) {
                    int t = nbrs[j];
                    if (t == DMesh3.InvalidID || path.Contains(t))
                        continue;
                    int region;
                    if (regionOf.TryGetValue(t, out region) == false) {
                        region = rings.Count;
                        rings.Add(new List<int>());
                        regionOf[t] = region;
                        stack.Push(t);
                        while (stack.Count > 0) {
                            Index3i around = Mesh.GetTriNeighbourTris(stack.Pop());
                            for (int k = 0; k < 3; ++k) {
                                int n = around[k];
                                if (n == DMesh3.InvalidID || path.Contains(n) || regionOf.ContainsKey(n))
                                    continue;
                                regionOf[n] = region;
                                stack.Push(n);
                            }
                        }
                    }
                    if (inRing.Add(t))
                        rings[region].Add(t);
                }
            }
            return rings;
        }


        void find_interior_from_tris()
        {
            List<List<int>> rings = find_regions_beside_path();
            if (rings.Count < 2)
                throw new Exception("MeshFacesFromLoop.find_interior: only found one connected component!");

            // Only consider the 2 components with the most triangles along the path: small pockets between two pieces
            // of the path are neither side. (Components of the mesh, not of the ring: holes beside the path split the
            // ring of one side into several pieces.)
            int first = -1, second = -1;
            for (int i = 0; i < rings.Count; ++i) {
                if (first == -1 || rings[i].Count > rings[first].Count) {
                    second = first;
                    first = i;
                } else if (second == -1 || rings[i].Count > rings[second].Count) {
                    second = i;
                }
            }

            // 'largest' flood fill is expensive...if we had a sense of tooth size we could reduce cost?
            HashSet<int> border_tris = new HashSet<int>(PathT);
            Func<int, bool> borderF = (tid) => { return border_tris.Contains(tid) == false; };
            MeshFaceSelection a = new MeshFaceSelection(Mesh), b = new MeshFaceSelection(Mesh);
            a.FloodFill(rings[first].ToArray(), borderF);
            b.FloodFill(rings[second].ToArray(), borderF);
            InteriorT = new List<int>(b.Count < a.Count ? b : a);
        }


        void find_interior_from_seed(int tSeed, Vector3d? vSeed)
        {
            MeshFaceSelection selection = new MeshFaceSelection(Mesh);
            selection.Select(PathT);
            if (Mesh.IsTriangle(tSeed)) {
                if (selection.IsSelected(tSeed) == false) {
                    selection.FloodFill(tSeed);
                } else {
                    // a flood from a path triangle would run to both sides of the curve
                    foreach (List<int> ring in rings_on_side_of(vSeed ?? Mesh.GetTriCentroid(tSeed), tSeed))
                        selection.FloodFill(ring.ToArray());
                }
            }

            InteriorT = new List<int>(selection);
        }


        // The rings (find_regions_beside_path) of the regions on the same side of the curve as point p of triangle t
        List<List<int>> rings_on_side_of(Vector3d p, int t)
        {
            List<List<int>> result = new List<List<int>>();
            CurveSides sides = new CurveSides(Curve);
            int seedSide = Math.Sign(sides.Side(p, surface_normal(t)));
            if (seedSide == 0) {
                SeedHasSide = false;
                return result;
            }

            HashSet<int> path = new HashSet<int>(PathT);
            foreach (List<int> ring in find_regions_beside_path()) {
                // Each ring triangle votes with a point near its edge on the path: single votes can be wrong where the
                // curve bends within a triangle or leaves the surface.
                int vote = 0;
                foreach (int tid in ring) {
                    Index3i edges = Mesh.GetTriEdges(tid), nbrs = Mesh.GetTriNeighbourTris(tid);
                    Vector3d normal = surface_normal(tid), center = Mesh.GetTriCentroid(tid);
                    for (int j = 0; j < 3; ++j) {
                        if (path.Contains(nbrs[j]) == false)
                            continue;
                        Index2i ev = Mesh.GetEdgeV(edges[j]);
                        Vector3d a = Mesh.GetVertex(ev.a), b = Mesh.GetVertex(ev.b);
                        vote += Math.Sign(sides.Side(0.5 * (0.5 * (a + b) + center), normal));
                    }
                }
                if (Math.Sign(vote) == seedSide)
                    result.Add(ring);
            }
            return result;
        }


        // The direction of the normal of triangle t (not normalized: only signs are taken of it). That of a needle is
        // rounding noise: the area-weighted normal of the triangles around it instead.
        Vector3d surface_normal(int t)
        {
            Index3i tv = Mesh.GetTriangle(t);
            Vector3d a = Mesh.GetVertex(tv.a), b = Mesh.GetVertex(tv.b), c = Mesh.GetVertex(tv.c);
            Vector3d normal = (b - a).Cross(c - a);
            double longest = Math.Max(a.DistanceSquared(b), Math.Max(b.DistanceSquared(c), c.DistanceSquared(a)));
            if (normal.Length > 1e-6 * longest)
                return normal;
            normal = Vector3d.Zero;
            for (int j = 0; j < 3; ++j) {
                foreach (int nbr in Mesh.VtxTrianglesItr(tv[j])) {
                    Index3i nv = Mesh.GetTriangle(nbr);
                    Vector3d v0 = Mesh.GetVertex(nv.a);
                    normal += (Mesh.GetVertex(nv.b) - v0).Cross(Mesh.GetVertex(nv.c) - v0);
                }
            }
            return normal;
        }


        // On which side of a closed curve a point of the surface lies, judged at the point's nearest point of the curve
        class CurveSides
        {
            readonly DCurve3 curve;     // closed, without repeated points; null if fewer than 2 are left
            readonly DCurve3BoxTree tree;

            public CurveSides(DCurve3 c)
            {
                List<Vector3d> points = new List<Vector3d>();
                for (int i = 0; i < c.VertexCount; ++i) {
                    if (points.Count == 0 || points[points.Count - 1] != c[i])
                        points.Add(c[i]);
                }
                while (points.Count > 1 && points[points.Count - 1] == points[0])
                    points.RemoveAt(points.Count - 1);
                if (points.Count < 2)
                    return;
                curve = new DCurve3(points, true);
                tree = new DCurve3BoxTree(curve);
            }

            // > 0: left of the curve, < 0: right of it, seen from the tip of the surface normal; 0: on the curve (up to
            // rounding, where the sign would be arbitrary)
            public double Side(Vector3d p, Vector3d normal)
            {
                if (curve == null)
                    return 0;
                int i;
                double t;
                tree.SquaredDistance(p, out i, out t);
                Segment3d seg = curve.GetSegment(i);
                Vector3d direction = seg.Direction, nearest = seg.PointAt(MathUtil.Clamp(t, -seg.Extent, seg.Extent));
                if (p.Distance(nearest) <= 1e-14 * (p.Length + seg.Extent))
                    return 0;
                // nearest to a corner: the bisector of the two segments separates the sides, not one segment's line
                int n = curve.VertexCount;
                if (t <= -seg.Extent)
                    direction += curve.GetSegment((i + n - 1) % n).Direction;
                else if (t >= seg.Extent)
                    direction += curve.GetSegment((i + 1) % n).Direction;
                return normal.Cross(direction).Dot(p - nearest);
            }
        }


        void find_path()
        {
            PathT = new List<int>();
            int t0 = InitialLoopT[0];
            if (!Mesh.IsTriangle(t0))
                throw new ArgumentOutOfRangeException(nameof(InitialLoopT), $"MeshFacesFromLoop: curve point 0 mapped to invalid triangle {t0}.");
            PathT.Add(t0);

            for (int i = 1; i <= InitialLoopT.Length; ++i) {
                int prevT = PathT[PathT.Count - 1];
                int nextT = InitialLoopT[i % InitialLoopT.Length];
                if (!Mesh.IsTriangle(nextT))
                    throw new ArgumentOutOfRangeException(nameof(InitialLoopT), $"MeshFacesFromLoop: curve point {i % InitialLoopT.Length} mapped to invalid triangle {nextT}.");

                // if in same tri, we can skip this vtx
                if (nextT == prevT)
                    continue;

                // if tri is nbr of prev tri, then path is connected
                Index3i nbrT = Mesh.GetTriNeighbourTris(prevT);
                if (nbrT.a == nextT || nbrT.b == nextT || nbrT.c == nextT) {
                    PathT.Add(nextT);
                    continue;
                }

                // otherwise we have to find a path
                PathT.AddRange(find_path(prevT, nextT, Curve[i - 1], Curve[i % InitialLoopT.Length]));
                PathT.Add(nextT);
            }

            if (PathT.Count > 1 && PathT[PathT.Count - 1] == PathT[0])
                PathT.RemoveAt(PathT.Count - 1);
        }


        // Returns the triangles connecting triangle t1 to t2 along the segment from a to b, without t1 and t2: the path of
        // neighbours with the smallest (length x distance to the segment). Triangles that the segment runs through have
        // distance 0, so on a flat part these are the path; on a curved one, the triangles nearest to the segment.
        List<int> find_path(int t1, int t2, Vector3d a, Vector3d b)
        {
            Segment3d segment = new Segment3d(a, b);
            // lengths relative to the segment: the path does not depend on the scale, and the costs stay in the range of float
            double scale = Math.Max(a.Distance(b), Mesh.GetTriCentroid(t1).Distance(Mesh.GetTriCentroid(t2)));
            if (!(scale > 0))
                scale = 1;

            Dictionary<int, double> distances = new Dictionary<int, double>();
            Func<int, double> distanceF = (tid) => {
                double d;
                if (distances.TryGetValue(tid, out d) == false) {
                    Triangle3d tri = new Triangle3d();
                    Mesh.GetTriVertices(tid, ref tri.V0, ref tri.V1, ref tri.V2);
                    d = new DistSegment3Triangle3(segment, tri).Get() / scale;
                    distances[tid] = d;
                }
                return d;
            };
            Func<int, int, float> costF = (ta, tb) => {
                double step = Mesh.GetTriCentroid(ta).Distance(Mesh.GetTriCentroid(tb)) / scale;
                // (the constant decides between triangles that all touch the segment: the shortest path)
                return (float)(step * (distanceF(ta) + distanceF(tb) + 1e-6));
            };

            DijkstraGraphDistance dijkstra = new DijkstraGraphDistance(Mesh.MaxTriangleID, true,
                Mesh.IsTriangle, costF, Mesh.TriTrianglesItr);
            dijkstra.AddSeed(t1, 0);
            dijkstra.ComputeToNode(t2);
            List<int> path = new List<int>();
            if (dijkstra.GetPathToSeed(t2, path) == false)
                throw new Exception("MeshFacesFromLoop.find_path : could not find path!!");

            path.RemoveAt(path.Count - 1);
            path.RemoveAt(0);
            path.Reverse();
            return path;
        }


    }
}
