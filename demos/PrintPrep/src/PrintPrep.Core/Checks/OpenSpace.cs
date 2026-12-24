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
    private const int Cells = 96, Reach = 2;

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
            int x = a % nx, y = a / nx % ny, z = a / nx / ny;
            if (x > 0) Step(a, a - 1);
            if (x < nx - 1) Step(a, a + 1);
            if (y > 0) Step(a, a - nx);
            if (y < ny - 1) Step(a, a + nx);
            if (z > 0) Step(a, a - nx * ny);
            if (z < nz - 1) Step(a, a + nx * ny);
        }

        void Step(int a, int b)
        {
            float way = Math.Min(widest[a], distance[b]);
            if (done[b] || way <= widest[b]) return;
            widest[b] = way;
            queue.Enqueue(b, -way);
        }
    }

    private Vector3d Node(int i) => origin + cell * new Vector3d(i % nx, i / nx % ny, i / nx / ny);

    private bool IsCut(Vector3d a, Vector3d b)
    {
        double length = a.Distance(b);
        return length > 0 && surface.FindNearestHitTriangle(new Ray3d(a, (b - a) / length), length) != DMesh3.InvalidID;
    }
}
