using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text;
using g3;
using gs;

namespace G3Demos.Demos
{
    public sealed class DigChunksParams
    {
        public double WorldX = 24, WorldY = 24, WorldZ = 8;   // the world is the box [0, WorldX] x [0, WorldY] x [0, WorldZ]; dyadic sizes keep every plane exact
        public double Chunk = 4;                              // chunk edge; each axis uses min(Chunk, World); the world size must be a multiple of it
        public int TargetTris = 50000;                        // the growth phase digs until the world has this many triangles (all chunks, seam faces included)
        public int Digs = 24;                                 // measured digs after the growth phase
        public int Sides = 10;                                // sphere resolution (vertices per cube edge)
        public double Radius = 0.5;
        public int SeamEvery = 4;                             // every n-th dig (growth and measured) is aligned with a chunk plane (flush box or straddling sphere); 0 = never
        public bool Cull = true;                              // skip chunks whose bounds do not overlap the cutter's bounds
        public int MaxGrowDigs = 400;
    }

    /// <summary>
    /// Chunked world for the tunnel digger game (docs/internal/design/TUNNEL_DIGGER_GAME.md section 8, step 2): the world is a grid of closed
    /// blocks, each its own <see cref="DMesh3"/>; a dig is one exact Boolean difference per chunk whose bounds the cutter overlaps.
    /// The engine part (<see cref="ChunkedWorld"/>) is game independent: any closed cutter (a brush, later an excavator bucket) works.
    /// </summary>
    public sealed class ChunkedWorld
    {
        public readonly int Nx, Ny, Nz;
        public readonly double Cx, Cy, Cz;
        public readonly DMesh3[] Chunks;

        public ChunkedWorld(double worldX, double worldY, double worldZ, double chunk)
        {
            Cx = Math.Min(chunk, worldX); Cy = Math.Min(chunk, worldY); Cz = Math.Min(chunk, worldZ);
            Nx = (int)Math.Round(worldX / Cx); Ny = (int)Math.Round(worldY / Cy); Nz = (int)Math.Round(worldZ / Cz);
            if (Nx * Cx != worldX || Ny * Cy != worldY || Nz * Cz != worldZ)
                throw new ArgumentException("the world size must be a multiple of the chunk edge");
            Chunks = new DMesh3[Nx * Ny * Nz];
            for (int k = 0; k < Nz; ++k)
                for (int j = 0; j < Ny; ++j)
                    for (int i = 0; i < Nx; ++i)
                        Chunks[Index(i, j, k)] = Shapes.Box(new Vector3d((i + 0.5) * Cx, (j + 0.5) * Cy, (k + 0.5) * Cz), new Vector3d(Cx / 2, Cy / 2, Cz / 2), 2);
        }

        public ChunkedWorld(int nx, int ny, int nz, double cx, double cy, double cz, DMesh3[] chunks)
        {
            Nx = nx; Ny = ny; Nz = nz; Cx = cx; Cy = cy; Cz = cz; Chunks = chunks;
        }

        public int Index(int i, int j, int k) => (k * Ny + j) * Nx + i;

        public int TriangleCount { get { int n = 0; foreach (DMesh3 c in Chunks) n += c.TriangleCount; return n; } }

        /// <summary> The chunks whose closed bounds meet those of the cutter. A cutter that only touches a chunk's face (a flush box) is included: the exact Boolean imprints the cutter's footprint into that face, so the face's triangles conform to the opening in the neighbour and <see cref="VisibleTriangles"/> can tell the shared interface from the wall </summary>
        public List<int> Overlapping(AxisAlignedBox3d cb)
        {
            var list = new List<int>();
            int i0 = Math.Max(0, (int)Math.Ceiling(cb.Min.x / Cx) - 1), i1 = Math.Min(Nx - 1, (int)Math.Floor(cb.Max.x / Cx));
            int j0 = Math.Max(0, (int)Math.Ceiling(cb.Min.y / Cy) - 1), j1 = Math.Min(Ny - 1, (int)Math.Floor(cb.Max.y / Cy));
            int k0 = Math.Max(0, (int)Math.Ceiling(cb.Min.z / Cz) - 1), k1 = Math.Min(Nz - 1, (int)Math.Floor(cb.Max.z / Cz));
            for (int k = k0; k <= k1; ++k)
                for (int j = j0; j <= j1; ++j)
                    for (int i = i0; i <= i1; ++i)
                        list.Add(Index(i, j, k));
            return list;
        }

        /// <summary> Difference of every overlapped chunk with the cutter. A chunk whose Boolean fails stays unchanged and is reported in <paramref name="failures"/> </summary>
        public List<int> Dig(DMesh3 cutter, bool cull, List<string> failures)
        {
            AxisAlignedBox3d cb = cutter.GetBounds();
            List<int> touched;
            if (cull) touched = Overlapping(cb);
            else { touched = new List<int>(); for (int i = 0; i < Chunks.Length; ++i) touched.Add(i); }
            foreach (int idx in touched) {
                var eb = new ExactMeshBoolean(Chunks[idx], cutter, ExactMeshBoolean.Operations.Difference);
                if (eb.Compute()) Chunks[idx] = eb.Result;
                else failures.Add($"chunk {idx}: {eb.Status} {eb.Error}");
            }
            return touched;
        }

        /// <summary>
        /// The triangles of a chunk to draw: those not hidden between two chunks. A triangle in an inner grid plane is hidden when its centroid lies in a triangle
        /// of the neighbouring chunk's face in the same plane (both are the solid-solid interface). A face the neighbour no longer has (a cutter flush with the plane
        /// opened the neighbour) stays visible: it is the wall of the cavity.
        /// </summary>
        public List<int> VisibleTriangles(int idx) => VisibleTriangles(idx, Chunks[idx]);

        /// <summary> the same for a mesh derived from chunk <paramref name="idx"/> (for example the part of it behind a section plane); the neighbours are the world's chunks </summary>
        public List<int> VisibleTriangles(int idx, DMesh3 m)
        {
            int[] cell = { idx % Nx, idx / Nx % Ny, idx / (Nx * Ny) };
            int[] n = { Nx, Ny, Nz };
            double[] c = { Cx, Cy, Cz };
            var visible = new List<int>();
            var neighbourFaces = new Dictionary<(int axis, int q), List<(Vector3d a, Vector3d b, Vector3d c)>>();
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), cc = m.GetVertex(t.c);
                int axis = SeamAxis(a, b, cc, c, n, out int q);
                if (axis < 0) { visible.Add(tid); continue; }
                int nbCell = q == cell[axis] + 1 ? cell[axis] + 1 : q == cell[axis] ? cell[axis] - 1 : -1;
                if (nbCell < 0 || nbCell >= n[axis]) { visible.Add(tid); continue; }   // a face of the neighbour's plane that is not a shared plane of this chunk
                if (!neighbourFaces.TryGetValue((axis, q), out var faces)) {
                    int[] nc = (int[])cell.Clone(); nc[axis] = nbCell;
                    DMesh3 nm = Chunks[Index(nc[0], nc[1], nc[2])];
                    faces = new List<(Vector3d, Vector3d, Vector3d)>();
                    foreach (int ntid in nm.TriangleIndices()) {
                        Index3i nt = nm.GetTriangle(ntid);
                        Vector3d na = nm.GetVertex(nt.a), nb = nm.GetVertex(nt.b), nc2 = nm.GetVertex(nt.c);
                        if (SeamAxis(na, nb, nc2, c, n, out int nq) == axis && nq == q) faces.Add((na, nb, nc2));
                    }
                    neighbourFaces[(axis, q)] = faces;
                }
                Vector3d cen = (a + b + cc) / 3;
                bool covered = false;
                foreach (var f in faces)
                    if (InTriangle2D(cen, f.a, f.b, f.c, axis)) { covered = true; break; }
                if (!covered) visible.Add(tid);
            }
            return visible;
        }

        static int SeamAxis(Vector3d a, Vector3d b, Vector3d c, double[] step, int[] count, out int q)
        {
            q = 0;
            for (int axis = 0; axis < 3; ++axis) {
                double va = a[axis];
                if (b[axis] != va || c[axis] != va) continue;
                double r = va / step[axis];
                if (r == Math.Floor(r) && r > 0 && r < count[axis]) { q = (int)r; return axis; }
            }
            return -1;
        }

        static bool InTriangle2D(Vector3d p, Vector3d a, Vector3d b, Vector3d c, int dropAxis)
        {
            int i = dropAxis == 0 ? 1 : 0, j = dropAxis == 2 ? 1 : 2;
            double px = p[i], py = p[j];
            double d1 = (px - b[i]) * (a[j] - b[j]) - (a[i] - b[i]) * (py - b[j]);
            double d2 = (px - c[i]) * (b[j] - c[j]) - (b[i] - c[i]) * (py - c[j]);
            double d3 = (px - a[i]) * (c[j] - a[j]) - (c[i] - a[i]) * (py - a[j]);
            bool neg = d1 < 0 || d2 < 0 || d3 < 0, pos = d1 > 0 || d2 > 0 || d3 > 0;
            return !(neg && pos);
        }

        /// <summary> triangles that lie in a grid plane inside the world (visible faces of the neighbouring chunk's cut that need hiding); the outer faces are not counted </summary>
        public int SeamTriangles()
        {
            int n = 0;
            foreach (DMesh3 m in Chunks)
                foreach (int tid in m.TriangleIndices()) {
                    Index3i t = m.GetTriangle(tid);
                    Vector3d a = m.GetVertex(t.a), b = m.GetVertex(t.b), c = m.GetVertex(t.c);
                    if (OnInnerPlane(a.x, b.x, c.x, Cx, Nx) || OnInnerPlane(a.y, b.y, c.y, Cy, Ny) || OnInnerPlane(a.z, b.z, c.z, Cz, Nz))
                        ++n;
                }
            return n;
        }

        static bool OnInnerPlane(double a, double b, double c, double step, int count)
        {
            if (a != b || b != c) return false;
            double q = a / step;
            return q == Math.Floor(q) && q > 0 && q < count;
        }
    }

    public static class DigChunks
    {
        static double Next01(ref uint rng) { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) % 4096) / 4096.0; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<DigChunksParams>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new DigChunksParams();
            if (p.Digs < 4)
                return "dig-chunks: Digs must be at least 4";
            ChunkedWorld w;
            try { w = new ChunkedWorld(p.WorldX, p.WorldY, p.WorldZ, p.Chunk); } catch (ArgumentException e) { return "dig-chunks: " + e.Message; }
            uint rng = 12345;
            var failures = new List<string>();
            var growMs = new List<long>();
            var ms = new List<long>();
            var seamMs = new List<long>();
            var touchedCount = new List<int>();
            var trisAt = new List<int>();
            ulong chain = 14695981039346656037UL;
            var total = Stopwatch.StartNew();
            int growDigs = 0;
            int step = 0;
            // growth phase (timed, reported as a curve) then measured digs; both use the same cutter source
            while (true) {
                bool grow = w.TriangleCount < p.TargetTris && growDigs < p.MaxGrowDigs;
                if (!grow && ms.Count >= p.Digs) break;
                bool seam = p.SeamEvery > 0 && step % p.SeamEvery == p.SeamEvery - 1;
                DMesh3 cutter = MakeCutter(p, w, seam, step, ref rng);
                var sw = Stopwatch.StartNew();
                List<int> touched = w.Dig(cutter, p.Cull, failures);
                long t = sw.ElapsedMilliseconds;
                if (grow) { growMs.Add(t); ++growDigs; }
                else { ms.Add(t); if (seam) seamMs.Add(t); touchedCount.Add(touched.Count); trisAt.Add(w.TriangleCount); }
                foreach (int idx in touched)
                    foreach (int vid in w.Chunks[idx].VertexIndices()) {
                        Vector3d v = w.Chunks[idx].GetVertex(vid);
                        foreach (double d in new[] { v.x, v.y, v.z }) { chain ^= (ulong)BitConverter.DoubleToInt64Bits(d); chain *= 1099511628211UL; }
                    }
                ++step;
            }
            long totalMs = total.ElapsedMilliseconds;
            var sorted = ms.OrderBy(x => x).ToList();
            var sb = new StringBuilder();
            sb.Append($"dig-chunks world={p.WorldX}x{p.WorldY}x{p.WorldZ} chunk={p.Chunk} grid={w.Nx}x{w.Ny}x{w.Nz} cull={p.Cull} | grow digs={growDigs} ms={growMs.Sum()} | measured n={ms.Count} median={sorted[sorted.Count / 2]} p95={sorted[Math.Min(sorted.Count - 1, sorted.Count * 95 / 100)]} max={sorted[sorted.Count - 1]}");
            if (seamMs.Count > 0) { var s = seamMs.OrderBy(x => x).ToList(); sb.Append($" seam n={s.Count} median={s[s.Count / 2]} max={s[s.Count - 1]}"); }
            sb.Append($" | touched avg={touchedCount.Average():F1} max={touchedCount.Max()} | total={totalMs} ms");
            sb.Append($" | failed={failures.Count}").Append(failures.Count > 0 ? " (" + failures[0] + ")" : "");
            int bad = 0, nonManifold = 0, comps = 0;
            double vol = 0;
            foreach (DMesh3 c in w.Chunks) {
                MeshCheck chk = MeshCheck.Of(c, false);
                if (!chk.Closed || !chk.WindingClosed) ++bad;
                if (!chk.Manifold) ++nonManifold;
                comps += chk.Components;
                vol += chk.Volume;
            }
            sb.Append($" | tris end={w.TriangleCount} at start/end of measured={trisAt[0]}/{trisAt[trisAt.Count - 1]} seamTris={w.SeamTriangles()}");
            sb.Append($" | chunksNotClosed={bad} nonManifold={nonManifold} components={comps} vol={vol:G10} | chain={chain:x16} out={Shapes.Hash(w.Chunks)}");
            sb.Append(" | ms/dig=").Append(string.Join(",", ms));
            return sb.ToString();
        }

        /// <summary>
        /// Brush for digs: a sphere at a dyadic position (1/64), or on a seam step either a box with a face exactly in a chunk plane
        /// (the coplanar case) or a sphere centred on a chunk plane. All coordinates come from + - * / and correctly rounded square roots.
        /// </summary>
        public static DMesh3 MakeCutter(DigChunksParams p, ChunkedWorld w, bool seam, int step, ref uint rng)
        {
            double x = Math.Round(Next01(ref rng) * p.WorldX * 64) / 64;
            double y = Math.Round(Next01(ref rng) * p.WorldY * 64) / 64;
            double z = Math.Round(Next01(ref rng) * p.WorldZ * 64) / 64;
            if (!seam)
                return Shapes.Sphere(new Vector3d(x, y, z), p.Radius, p.Sides);
            // snap x to an inner x plane
            double plane = Math.Max(1, Math.Min(w.Nx - 1, Math.Round(x / w.Cx))) * w.Cx;
            if (w.Nx == 1) plane = w.Cx;
            if ((step / Math.Max(1, p.SeamEvery)) % 2 == 0)
                return Shapes.Box(new Vector3d(plane + p.Radius / 2, y, z), new Vector3d(p.Radius / 2, p.Radius, p.Radius), 2);   // flush box: its x-min face lies in the plane
            return Shapes.Sphere(new Vector3d(plane, y, z), p.Radius, p.Sides);
        }
    }
}
