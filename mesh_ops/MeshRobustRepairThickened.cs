using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // MarkLostSurface: Losses.ThickenedSurface where the wrap or the grid step made a plate of a surface without thickness (#3838)
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// MarkLostSurface: the share (0 to 1) of the input's area that is a surface without a solid on either side, eg a flat sheet, and has become a thin plate in the result: no closed result can keep it as it is.
        /// Above LostSurfaceMarkShare, ResultLosses has ThickenedSurface. NaN if not measured: only after a true Apply() whose result comes from the grid step or the alpha wrap, for an input that is not closed
        /// </summary>
        public double ThickenedSurfaceShare { get; private set; } = double.NaN;

        // in the working frame (a share does not depend on it). A cancel ends the mark only: the result is complete
        void mark_thickened_surface(DMesh3 given)
        {
            if (MeshRobustRepairThickened.IsMuchThicker(OrientedReference(given) ?? given, Mesh))
                ResultLosses |= Losses.ThickenedSurface;
            // (a sheet stored as a front and a back that share their rim is closed too, but not once equal positions are joined)
            if (given.IsClosed() && MeshRobustRepairSurfaceInput.weld(given).IsClosed())
                return;
            // (the timer still runs from the last phase of this instance: the repair before may have run in copies, whose time is not the mark's)
            phase_timer.Restart();
            ThickenedSurfaceShare = MeshRobustRepairThickened.Share(given, Mesh, CancelF);
            if (ThickenedSurfaceShare > LostSurfaceMarkShare)
                ResultLosses |= Losses.ThickenedSurface;
            end_phase("thickened_surface");
        }
    }

    /// <summary> How much surface without thickness became a thin plate (MeshRobustRepair.ThickenedSurfaceShare)? </summary>
    internal static class MeshRobustRepairThickened
    {
        /// <summary> both sides of a plate lie within this share of the input's diagonal of the surface </summary>
        internal const double MaxThickness = 0.02;
        /// <summary> and the plate itself this near: the contour of a grid can run a little beside the surface </summary>
        internal const double Beside = 0.005;
        /// <summary> a connected part is a sheet where at least this share of its area bounds no solid. In the wall of a thin solid with holes only the places behind a hole do not </summary>
        internal const double SheetPartShare = 0.3;
        /// <summary> or, for a sheet joined to a solid, this share of the surface around the point: in its plane, within this share of the diagonal </summary>
        internal const double SheetAround = 0.8, Around = 0.05;
        // (a wall that bounds a solid has a winding number near 1 on one side, without its sign; an open sheet about 1/2 on both)
        const double Solid = 0.75, Step = 1e-5;

        /// <summary>
        /// Has result much more volume than the solids of read, the welded input? Then a thin solid, eg a plate or a shell, became a thick one, which no loss of surface shows. false where the rims of read leave open what its solids are
        /// </summary>
        internal static bool IsMuchThicker(DMesh3 read, DMesh3 result)
        {
            var parts = new MeshConnectedComponents(read);
            parts.FindConnectedT();
            var volume = new double[parts.Count];
            var box = new AxisAlignedBox3d[parts.Count];
            var rimOf = new int[read.MaxVertexID];
            for (int v = 0; v < rimOf.Length; ++v)
                rimOf[v] = v;
            var unsure = new bool[parts.Count];
            double area = 0, lids = 0;
            for (int c = 0; c < parts.Count; ++c) {
                box[c] = AxisAlignedBox3d.Empty;
                Vector3d o = read.GetVertex(read.GetTriangle(parts[c].Indices[0]).a);
                var open = new List<Index2i>();
                double own = 0, ownLids = 0;
                foreach (int t in parts[c].Indices) {
                    Index3i tv = read.GetTriangle(t), te = read.GetTriEdges(t);
                    volume[c] += signed(read.GetVertex(tv.a) - o, read.GetVertex(tv.b) - o, read.GetVertex(tv.c) - o);
                    own += read.GetTriArea(t);
                    box[c].Contain(read.GetTriBounds(t));
                    for (int j = 0; j < 3; ++j)
                        if (read.IsBoundaryEdge(te[j]))
                            open.Add(new Index2i(tv[(j + 1) % 3], tv[j]));
                }
                // (each rim closed by a cone from its middle)
                foreach (Index2i e in open)
                    rimOf[MeshRobustRepair.root(rimOf, e.a)] = MeshRobustRepair.root(rimOf, e.b);
                var rims = new Dictionary<int, Vector4d>();
                foreach (Index2i e in open) {
                    int rim = MeshRobustRepair.root(rimOf, e.a);
                    Vector3d a = read.GetVertex(e.a);
                    rims.TryGetValue(rim, out Vector4d sum);
                    rims[rim] = sum + new Vector4d(a.x, a.y, a.z, 1);
                }
                foreach (Index2i e in open) {
                    Vector4d sum = rims[MeshRobustRepair.root(rimOf, e.a)];
                    Vector3d a = read.GetVertex(e.a), b = read.GetVertex(e.b), m = new Vector3d(sum.x, sum.y, sum.z) / sum.w;
                    volume[c] += signed(a - o, b - o, m - o);
                    ownLids += MathUtil.Area(a, b, m);
                }
                area += own;
                lids += ownLids;
                // (of a part that is mostly open the lids say little, eg half a cube: it counts as a solid with several times that volume, at most that of its box)
                unsure[c] = ownLids > MaxOwnLids * own;
                if (unsure[c])
                    volume[c] = Math.Min(3 * Math.Abs(volume[c]), box_volume(read, parts[c].Indices, box[c]));
            }
            if (!(lids <= MaxLids * area))
                return false;
            // (a part that runs against a larger one around it is the wall of a hollow space; every other one is a solid, also where it is inside out. Solids that overlap count twice, so a mark can be missing there, not wrong)
            // (only the largest are asked for being around it: a file can have a hundred thousand parts)
            var order = new int[parts.Count];
            for (int c = 0; c < order.Length; ++c)
                order[c] = c;
            Array.Sort(order, (c, d) => Math.Abs(volume[c]) != Math.Abs(volume[d]) ? Math.Abs(volume[d]).CompareTo(Math.Abs(volume[c])) : c.CompareTo(d));
            double solid = 0;
            for (int c = 0; c < parts.Count; ++c) {
                bool hollow = false;
                for (int k = 0; k < Math.Min(order.Length, 1000) && !hollow && !unsure[c]; ++k) {
                    int d = order[k];
                    hollow = Math.Abs(volume[d]) > Math.Abs(volume[c]) && volume[c] * volume[d] < 0 && box[d].Contains(box[c]);
                }
                solid += hollow ? -Math.Abs(volume[c]) : Math.Abs(volume[c]);
            }
            return MeshMeasurements.VolumeArea(result, result.TriangleIndices(), result.GetVertex).x > MuchThicker * solid;
        }
        // the smaller of the box along the axes and the one along the main directions of the vertices: a flat part that lies at an angle has a thin one too
        static double box_volume(DMesh3 mesh, int[] triangles, AxisAlignedBox3d box)
        {
            var at = new List<Vector3d>(3 * triangles.Length);
            foreach (int t in triangles)
                for (int j = 0; j < 3; ++j)
                    at.Add(mesh.GetTriVertex(t, j));
            var fit = new GaussPointsFit3(at);
            if (!fit.ResultValid)
                return box.Volume;
            var turned = AxisAlignedBox3d.Empty;
            foreach (Vector3d p in at) {
                Vector3d d = p - fit.Box.Center;
                turned.Contain(new Vector3d(d.Dot(fit.Box.AxisX), d.Dot(fit.Box.AxisY), d.Dot(fit.Box.AxisZ)));
            }
            return Math.Min(box.Volume, turned.Volume);
        }
        static double signed(Vector3d a, Vector3d b, Vector3d c) { return a.Dot(b.Cross(c)) / 6; }
        const double MuchThicker = 1.25, MaxLids = 0.5, MaxOwnLids = 0.3;       // (an open sheet alone is all lid: 1)

        /// <summary> the share; 0 for an input without area, NaN if cancelled </summary>
        internal static double Share(DMesh3 given, DMesh3 result, Func<bool> cancelF, bool parallel = true)
        {
            DMesh3 m = MeshRobustRepairSurfaceInput.weld(given);
            var s = new Samples();
            if (result.TriangleCount == 0 || s.Read(m, result, MeshRepairMetrics.TriangleBounds(m).DiagonalLength, cancelF, parallel) == false)
                return cancelF != null && cancelF() ? double.NaN : 0;
            int of = 0;
            for (int i = 0; i < s.Points.Length; ++i)
                of += s.Plate[i] && (s.SheetPart[i] || is_sheet_around(s.Points, s.Normals, s.Sheet, i, s.Diagonal)) ? 1 : 0;
            return of / (double)s.Points.Length;
        }

        /// <summary>
        /// The input without the sheets that make up most of it, turned as given; null if cancelled. The largest one goes first and the others are read again without it:
        /// a ground below an open body takes up to 1/2 from its winding number, and the body reads as a sheet too.
        /// So only a part goes that is a sheet without the others as well (a ground in tiles has none that is larger than the body). Until sheets are at most MostlySheets of the rest; after Rounds all that are sheets alone go at once
        /// </summary>
        internal static DMesh3 WithoutSheets(DMesh3 given, DMesh3 result, Func<bool> cancelF, bool parallel = true)
        {
            DMesh3 rest = MeshRobustRepairSurfaceInput.weld(given);
            double diagonal = MeshRepairMetrics.TriangleBounds(rest).DiagonalLength;
            for (int round = 0; round < Rounds; ++round) {
                var m = new DMesh3(rest);
                var s = new Samples();
                if (s.Read(m, result, diagonal, cancelF, parallel) == false)
                    return cancelF != null && cancelF() ? null : rest;
                int sheets = 0;
                foreach (bool sheet in s.SheetPart)
                    sheets += sheet ? 1 : 0;
                if (!(sheets > MeshRobustRepairWrapVolume.MostlySheets * s.Points.Length))
                    return rest;
                // (counted in samples: by area)
                var count = new int[s.Parts.Count];
                for (int i = 0; i < s.Points.Length; ++i)
                    count[s.Part[i]] += s.SheetPart[i] ? 1 : 0;
                var order = new List<int>();
                for (int c = 0; c < count.Length; ++c)
                    if (count[c] > 0)
                        order.Add(c);
                order.Sort((a, b) => count[a] != count[b] ? count[b].CompareTo(count[a]) : a.CompareTo(b));
                bool found = false;
                foreach (int c in order) {
                    if (cancelF != null && cancelF())
                        return null;
                    if (found && round < Rounds - 1)
                        break;
                    if (s.IsSheetAlone(m, c) == false)
                        continue;
                    found = true;
                    foreach (int t in s.Parts[c].Indices)
                        rest.RemoveTriangle(t);
                }
                if (found == false)
                    return rest;
            }
            return rest;
        }
        const int Rounds = 4;

        // points on a mesh, by area, and what each of them lies on
        class Samples
        {
            public Vector3d[] Points, Normals;
            public double Diagonal;
            public bool[] Plate;        // a thin plate of the result, no thin solid of the input
            public bool[] Sheet;        // no solid of the input on either side
            public bool[] SheetPart;    // its connected part is a sheet
            public int[] Part;
            public MeshConnectedComponents Parts;

            /// <summary> turns the parts of m; false if m has no area, or cancelled </summary>
            public bool Read(DMesh3 m, DMesh3 result, double diagonal, Func<bool> cancelF, bool parallel)
            {
                Diagonal = diagonal;
                new MeshRepairOrientation(m).OrientComponents();
                int[] triangles;
                if (m.TriangleCount == 0 || MeshRobustRepairSurfaceInput.sample(m, out Points, out Normals, out triangles) == false)
                    return false;
                var tree = new DMeshAABBTree3(m, true);
                var made = new DMeshAABBTree3(result, true);
                tree.FastWindingNumber(MeshRepairMetrics.TriangleBounds(m).Center);        // (builds its cache before the parallel queries)
                Plate = new bool[Points.Length];
                Sheet = new bool[Points.Length];
                double step = Step * diagonal;
                Action<int> ask = (i) => {
                    if (cancelF != null && (i & 63) == 0 && cancelF())
                        return;
                    Vector3d p = Points[i], n = Normals[i];
                    // (triangles too small for a normal have none)
                    if (!(n.LengthSquared > 0.5))
                        return;
                    if (Math.Abs(tree.FastWindingNumber(p + step * n)) >= Solid || Math.Abs(tree.FastWindingNumber(p - step * n)) >= Solid)
                        return;
                    double front, back;
                    Plate[i] = in_plate(made, p, n, diagonal, out front, out back) && another_wall(tree, p, n, front, back, step) == false;
                    Sheet[i] = Plate[i] || another_wall(tree, p, n, MaxThickness * diagonal, -MaxThickness * diagonal, step) == false;
                };
                if (parallel)
                    gParallel.ForEach(Interval1i.Range(Points.Length), ask);
                else
                    for (int i = 0; i < Points.Length; ++i)
                        ask(i);
                if (cancelF != null && cancelF())
                    return false;
                find_sheet_parts(m, triangles);
                return true;
            }

            /// <summary> part c of m bounds no solid with nothing else beside it (the points that lie on it, asked again) </summary>
            public bool IsSheetAlone(DMesh3 m, int c)
            {
                var alone = new DMeshAABBTree3(new DSubmesh3(m, Parts[c].Indices).SubMesh, true);
                double step = Step * Diagonal;
                int all = 0, sheets = 0;
                for (int i = 0; i < Points.Length; ++i) {
                    if (Part[i] != c)
                        continue;
                    ++all;
                    Vector3d p = Points[i], n = Normals[i];
                    if (!(n.LengthSquared > 0.5) || Math.Abs(alone.FastWindingNumber(p + step * n)) >= Solid || Math.Abs(alone.FastWindingNumber(p - step * n)) >= Solid)
                        continue;
                    sheets += Plate[i] || another_wall(alone, p, n, MaxThickness * Diagonal, -MaxThickness * Diagonal, step) == false ? 1 : 0;
                }
                return all > 0 && sheets >= SheetPartShare * all;
            }

            void find_sheet_parts(DMesh3 m, int[] triangles)
            {
                Parts = new MeshConnectedComponents(m);
                Parts.FindConnectedT();
                var part = new int[m.MaxTriangleID];
                for (int c = 0; c < Parts.Count; ++c) {
                    foreach (int t in Parts[c].Indices)
                        part[t] = c;
                }
                Part = new int[triangles.Length];
                var all = new int[Parts.Count];
                var sheets = new int[Parts.Count];
                for (int i = 0; i < triangles.Length; ++i) {
                    Part[i] = part[triangles[i]];
                    ++all[Part[i]];
                    sheets[Part[i]] += Sheet[i] ? 1 : 0;
                }
                SheetPart = new bool[triangles.Length];
                for (int i = 0; i < triangles.Length; ++i)
                    SheetPart[i] = sheets[Part[i]] >= SheetPartShare * all[Part[i]];
            }
        }

        static bool is_sheet_around(Vector3d[] points, Vector3d[] normals, bool[] sheet, int i, double diagonal)
        {
            int near = 0, sheets = 0;
            double radius = Around * diagonal;
            for (int j = 0; j < points.Length; ++j) {
                Vector3d d = points[j] - points[i];
                if (d.LengthSquared <= radius * radius && Math.Abs(d.Dot(normals[i])) <= Beside * diagonal) {
                    ++near;
                    sheets += sheet[j] ? 1 : 0;
                }
            }
            return sheets >= SheetAround * near;
        }

        // a second wall of the input in the same plate: the two bound a thin solid. Beside a hole in one of them the winding number does not say so
        static bool another_wall(DMeshAABBTree3 tree, Vector3d p, Vector3d n, double front, double back, double step)
        {
            return (front > step && hits_within(tree, p + step * n, n, front - step)) || (back < -step && hits_within(tree, p - step * n, -n, -back - step));
        }

        static bool hits_within(DMeshAABBTree3 tree, Vector3d from, Vector3d along, double length)
        {
            var ray = new Ray3d(from, along, true);
            int t = tree.FindNearestHitTriangle(ray, length);
            return t != DMesh3.InvalidID && MeshQueries.TriangleIntersection(tree.Mesh, t, ray).RayParameter <= length;
        }

        // along the normal, from outside: the result is entered and left again within MaxThickness on both sides of the point, and passes it no farther than Beside
        static bool in_plate(DMeshAABBTree3 made, Vector3d p, Vector3d n, double diagonal, out double front, out double back)
        {
            front = back = 0;
            double far = MaxThickness * diagonal, beside = Beside * diagonal;
            double at = far, entered = double.NaN;
            // (a few layers at most lie within this distance; more is no plate to tell)
            for (int hits = 0; hits < 16; ++hits) {
                var ray = new Ray3d(p + at * n, -n, true);
                int t = made.FindNearestHitTriangle(ray);
                if (t == DMesh3.InvalidID)
                    return false;
                double d = MeshQueries.TriangleIntersection(made.Mesh, t, ray).RayParameter;
                double hit = at - d;
                if (!(hit >= -far))
                    return false;
                if (made.Mesh.GetTriNormal(t).Dot(n) > 0)
                    entered = hit;
                else if (entered >= -beside && hit <= beside) {
                    front = entered;
                    back = hit;
                    return true;
                }
                else if (hit < -beside)
                    return false;
                at = hit - Step * diagonal * 0.01;
            }
            return false;
        }
    }
}
