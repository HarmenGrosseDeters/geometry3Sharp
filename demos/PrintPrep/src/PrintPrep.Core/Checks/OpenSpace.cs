using g3;

namespace PrintPrep.Core.Checks;

/// <summary>
/// Which places inside a file are open to the outside, and which are closed in but for a gap (#3248, comments 8017733743 and 8019468559)?
/// The widest way from a place to the outside that does not pass the surface has a narrowest point, of the clear radius w. d is the distance from the place to the surface.
/// If w is below d / 2 the place lies behind a gap: a body with a hole. Otherwise it stands in an opening: a scan without a bottom, a tube, a room without a wall.
/// Measured on a grid of 96 cells along the longest side. An opening below one cell counts as a gap (the strict side).
/// </summary>
public sealed class OpenSpace
{
    private const int Cells = 96, Reach = 2, SkyPlaces = 2000, SkyRays = 64, DarkRays = 1024;
    // (in a mixed order, so that an open place is known after a few)
    private static readonly Vector3d[] DarkWays = [.. VisibleSurface.Sphere(DarkRays).Select((d, i) => (d, i)).OrderBy(x => x.i * 389 % DarkRays).Select(x => x.d)];
    private static readonly Vector3d[] Around = VisibleSurface.Sphere(32), Ways = VisibleSurface.Sphere(SkyRays);

    /// <summary>In the corners of a vase 0.009 of all directions lead outside.</summary>
    private const double MinPlaceSky = 0.003;

    /// <summary>What one place that Bodies gives stands for.</summary>
    public double CellVolume => cell * cell * cell;

    private readonly DMeshAABBTree3 surface;
    private readonly Vector3d origin;
    private readonly double cell;
    private readonly int nx, ny, nz;
    private readonly float[] distance, widest;

    /// <summary>box: what is outside of it is outside.</summary>
    public OpenSpace(DMesh3 file, AxisAlignedBox3d box)
    {
        surface = new DMeshAABBTree3(file, true);
        cell = box.MaxDim / Cells;
        origin = box.Min - 2 * cell * Vector3d.One;
        (nx, ny, nz) = ((int)(box.Width / cell) + 5, (int)(box.Height / cell) + 5, (int)(box.Depth / cell) + 5);
        distance = new float[nx * ny * nz];
        widest = new float[distance.Length];
        Parallel.For(0, nz, z =>
        {
            for (int i = z * nx * ny; i < (z + 1) * nx * ny; i++)
            {
                Vector3d p = Node(i);
                distance[i] = (float)Math.Sqrt(MeshQueries.TriDistanceSqr(file, surface.FindNearestTriangle(p), p));
            }
        });
        FindWidestWays();
    }

    /// <summary>False if the place sees an open node of the grid within two cells: close to a wall it has no room of its own to be measured by.</summary>
    public bool IsBehindAGap(Vector3d p)
    {
        Vector3d at = (p - origin) / cell;
        int x = (int)Math.Round(at.x), y = (int)Math.Round(at.y), z = (int)Math.Round(at.z);
        for (int k = Math.Max(z - Reach, 0); k <= Math.Min(z + Reach, nz - 1); k++)
            for (int j = Math.Max(y - Reach, 0); j <= Math.Min(y + Reach, ny - 1); j++)
                for (int i = Math.Max(x - Reach, 0); i <= Math.Min(x + Reach, nx - 1); i++)
                {
                    int n = i + nx * (j + ny * k);
                    if (widest[n] >= 0.5 * distance[n] && widest[n] >= cell && !IsCut(p, Node(n))) return false;
                }
        return true;
    }

    /// <summary>
    /// The bodies of the file: what encloses(place) names, in connected pieces of grid nodes. A surface parts two of them, and so does a neck: a place narrower than half of the smaller one.
    /// Sky: the mean share of all directions in which a place in the body meets no surface. It is 0.17 in a cube without its top, 0.08 in a vase, 0.02 in a cube with a hole a third as wide
    /// and 0.001 in a plate with a small hole, however thin the plate is.
    /// </summary>
    public List<(List<Vector3d> Places, double Sky)> Bodies(Func<Vector3d, bool> encloses)
    {
        var enclosed = new bool[distance.Length];
        Parallel.For(0, nz, z => { for (int i = z * nx * ny; i < (z + 1) * nx * ny; i++) enclosed[i] = encloses(Node(i)); });
        // from the widest places down: a node starts a body or joins the ones beside it, and two bodies become one unless they meet at a neck
        int[] order = Enumerable.Range(0, distance.Length).Where(i => enclosed[i]).OrderByDescending(i => distance[i]).ThenBy(i => i).ToArray();
        var root = new int[distance.Length];     // the widest node of its body, over others of it; -1: not reached yet
        Array.Fill(root, -1);
        foreach (int a in order)
        {
            root[a] = a;
            foreach (int next in Neighbours(a).Where(n => root[n] >= 0).OrderByDescending(n => distance[n]).ThenBy(n => n))
            {
                int one = Root(a), other = Root(next);
                if (one == other) continue;
                // (where the clear balls of the two nodes meet, no surface is between them)
                if (distance[a] + distance[next] <= 1.0001 * cell && IsCut(Node(a), Node(next))) continue;
                (int wide, int small) = distance[one] > distance[other] || distance[one] == distance[other] && one < other ? (one, other) : (other, one);
                // (below two cells the grid shows no neck)
                if (distance[a] >= 0.5 * distance[small] || distance[small] < Reach * cell) root[small] = wide;
            }
        }
        var bodies = new List<(List<Vector3d>, double)>();
        foreach (IGrouping<int, int> nodes in order.GroupBy(Root))
        {
            List<Vector3d> places = nodes.Order().Select(Node).ToList();
            bodies.Add((places, Sky(places)));
        }
        return bodies;

        int Root(int i)
        {
            while (root[i] != i) i = root[i] = root[root[i]];
            return i;
        }
    }

    /// <summary>
    /// Is the place closed in: does less than 0.3 % of all directions lead outside, from the place and from its surroundings? True for most places in a body with a small hole, whatever the hole
    /// leads into. Under a closed shelf in an open body a place sees no sky either, but its surroundings do. (Surroundings: half way to what the place sees.)
    /// </summary>
    public bool IsDark(Vector3d place)
    {
        int free = 0;
        foreach (Vector3d d in DarkWays)
            if (surface.FindNearestHitTriangle(new Ray3d(place, d)) == DMesh3.InvalidID && ++free >= MinPlaceSky * DarkRays) return false;
        free = 0;
        foreach (Vector3d d in Around)
        {
            var ray = new Ray3d(place, d);
            int hit = surface.FindNearestHitTriangle(ray);
            if (hit == DMesh3.InvalidID) continue;
            Vector3d near = place + 0.5 * MeshQueries.TriangleIntersection(surface.Mesh, hit, ray).RayParameter * d;
            foreach (Vector3d e in Ways)
                if (surface.FindNearestHitTriangle(new Ray3d(near, e)) == DMesh3.InvalidID && ++free >= MinPlaceSky * Around.Length * Ways.Length) return false;
        }
        return true;
    }

    private double Sky(List<Vector3d> places)
    {
        var free = new int[Math.Min(places.Count, SkyPlaces)];
        var rnd = new Random(1);        // (even steps through the grid would fall on a few of its planes)
        int[] some = Array.ConvertAll(free, _ => rnd.Next(places.Count));
        if (places.Count <= SkyPlaces) some = [.. Enumerable.Range(0, places.Count)];
        Parallel.For(0, free.Length, i =>
        {
            Vector3d p = places[some[i]];
            foreach (Vector3d d in Ways)
                if (surface.FindNearestHitTriangle(new Ray3d(p, d)) == DMesh3.InvalidID) free[i]++;
        });
        return free.Sum() / (double)(free.Length * SkyRays);
    }

    // from the border inward, the widest way first: each node gets the widest of the narrowest places.
    // A step through the surface needs no test: one of its ends is within half a cell of it, and a way that narrow counts as closed
    private void FindWidestWays()
    {
        var queue = new PriorityQueue<int, float>();
        var done = new bool[distance.Length];
        for (int i = 0; i < distance.Length; i++)
        {
            int x = i % nx, y = i / nx % ny, z = i / nx / ny;
            if (x > 0 && y > 0 && z > 0 && x < nx - 1 && y < ny - 1 && z < nz - 1) continue;
            widest[i] = distance[i];
            queue.Enqueue(i, -widest[i]);
        }
        while (queue.TryDequeue(out int a, out _))
        {
            if (done[a]) continue;
            done[a] = true;
            foreach (int b in Neighbours(a)) Step(a, b);
        }

        void Step(int a, int b)
        {
            float way = Math.Min(widest[a], distance[b]);
            if (done[b] || way <= widest[b]) return;
            widest[b] = way;
            queue.Enqueue(b, -way);
        }
    }

    private IEnumerable<int> Neighbours(int a)
    {
        int x = a % nx, y = a / nx % ny, z = a / nx / ny;
        if (x > 0) yield return a - 1;
        if (x < nx - 1) yield return a + 1;
        if (y > 0) yield return a - nx;
        if (y < ny - 1) yield return a + nx;
        if (z > 0) yield return a - nx * ny;
        if (z < nz - 1) yield return a + nx * ny;
    }

    private Vector3d Node(int i) => origin + cell * new Vector3d(i % nx, i / nx % ny, i / nx / ny);

    private bool IsCut(Vector3d a, Vector3d b)
    {
        double length = a.Distance(b);
        return length > 0 && surface.FindNearestHitTriangle(new Ray3d(a, (b - a) / length), length) != DMesh3.InvalidID;
    }
}
