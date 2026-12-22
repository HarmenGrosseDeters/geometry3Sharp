using System;
using System.Collections.Generic;
using gs;

namespace g3
{
    public static partial class GuardedRemesh
    {
        /// <summary> a closed part that keeps less than this share of its volume counts as collapsed </summary>
        const double MinPartVolumeShare = 0.5;

        /// <summary> finer runs for collapsed parts, at most </summary>
        const int MaxPartRounds = 3;

        /// <summary>
        /// As Run with a work budget and a report. With <paramref name="redoCollapsedParts"/> every closed connected part of the input is checked in the
        /// result: a part that is lost, inside out or keeps less than half its volume (typically one smaller than the target edge length) is given a finer
        /// target edge length through Remesher.TargetEdgeLengthF (half the previous one, and at most 3 volume / area of the part, halved again in each
        /// further round), and the whole procedure is run again, up to three times. A finer result replaces the one before only if it has fewer collapsed
        /// parts, no defect that neither the input nor the first result has, no new self-intersection and does not lie more than one edge length farther
        /// from the input. A field that <paramref name="make"/> sets is kept (the smaller value wins); <paramref name="run"/> must not replace it.
        /// The finer runs also move other parts a little, and they cost time and triangles. Without the option this is Run.
        /// </summary>
        public static GuardedRemeshStatus Run(DMesh3 mesh, Func<DMesh3, Remesher> make, Action<Remesher> run, int maxRerunTriangles, long maxRerunWork,
            bool redoCollapsedParts, out long rerunWork, out GuardedRemeshReport report)
        {
            if (!redoCollapsedParts)
                return Run(mesh, make, run, maxRerunTriangles, maxRerunWork, out rerunWork, out report);
            if (mesh == null) throw new ArgumentNullException(nameof(mesh));
            if (make == null) throw new ArgumentNullException(nameof(make));
            DMesh3 original = new DMesh3(mesh);
            GuardedRemeshStatus status = Run(mesh, make, run, maxRerunTriangles, maxRerunWork, out rerunWork, out report);
            var parts = new ClosedParts(original);
            List<int> bad = parts.Collapsed(mesh);
            report.CollapsedParts = bad.Count;
            if (bad.Count == 0)
                return status;

            // the target edge length of the kept run, read after run (run may be what sets it)
            double target = 0;
            {
                DMesh3 probe = new DMesh3(original);
                Remesher first = make(probe);
                run(first);
                target = first.MaxEdgeLength / 1.33;
            }
            MeshRobustRepair.Defects allowed = MeshRobustRepair.FindDefects(original, false) | MeshRobustRepair.FindDefects(mesh, false);
            bool crossed = MeshRepairMetrics.HasSelfIntersections(mesh);
            var limit = new double[parts.Count];
            for (int i = 0; i < limit.Length; ++i)
                limit[i] = double.PositiveInfinity;
            List<int> open = bad;
            for (int round = 0; round < MaxPartRounds && open.Count > 0; ++round) {
                foreach (int i in open)
                    limit[i] = Math.Min(0.5 * Math.Min(limit[i], target), parts.Radius(i) / (1 << round));
                DMesh3 next = new DMesh3(original);
                GuardedRemeshStatus nextStatus = Run(next, m => parts.Capped(make(m), limit), run, maxRerunTriangles, maxRerunWork,
                    out long nextWork, out GuardedRemeshReport nextReport);
                open = parts.Collapsed(next);
                if (open.Count < report.CollapsedParts && (crossed || !MeshRepairMetrics.HasSelfIntersections(next))
                        && no_worse(next, mesh, original, allowed, 1.33 * target)) {
                    mesh.Copy(next);
                    status = nextStatus;
                    rerunWork = nextWork;
                    nextReport.CollapsedParts = open.Count;
                    nextReport.PartRedoRounds = report.PartRedoRounds + 1;
                    report = nextReport;
                }
            }
            return status;
        }

        // the closed connected parts of the input with a volume
        sealed class ClosedParts
        {
            readonly DMesh3 input;
            readonly DMeshAABBTree3 tree;
            readonly int[] partOf;
            readonly List<double> volume = new List<double>(), radius = new List<double>();

            public ClosedParts(DMesh3 input)
            {
                this.input = input;
                partOf = new int[input.MaxTriangleID];
                for (int i = 0; i < partOf.Length; ++i)
                    partOf[i] = -1;
                var components = new MeshConnectedComponents(input);
                components.FindConnectedT();
                foreach (MeshConnectedComponents.Component c in components.Components) {
                    if (!closed(input, c.Indices))
                        continue;
                    Vector2d va = MeshMeasurements.VolumeArea(input, c.Indices, input.GetVertex);
                    if (!(Math.Abs(va.x) > 0 && va.y > 0))
                        continue;
                    foreach (int t in c.Indices)
                        partOf[t] = volume.Count;
                    volume.Add(va.x);
                    radius.Add(3 * Math.Abs(va.x) / va.y);
                }
                if (volume.Count > 0)
                    tree = new DMeshAABBTree3(input, true);
            }

            public int Count => volume.Count;
            public double Radius(int i) => radius[i];

            static bool closed(DMesh3 mesh, int[] triangles)
            {
                foreach (int t in triangles) {
                    Index3i edges = mesh.GetTriEdges(t);
                    if (mesh.IsBoundaryEdge(edges.a) || mesh.IsBoundaryEdge(edges.b) || mesh.IsBoundaryEdge(edges.c))
                        return false;
                }
                return true;
            }

            int part_at(Vector3d p) => partOf[tree.FindNearestTriangle(p)];

            // the parts whose share of the volume in result is below MinPartVolumeShare (a part is a component of the result by majority of its
            // triangle centroids; lost: 0, inside out: negative)
            public List<int> Collapsed(DMesh3 result)
            {
                var bad = new List<int>();
                if (Count == 0)
                    return bad;
                var kept = new double[Count];
                var components = new MeshConnectedComponents(result);
                components.FindConnectedT();
                var votes = new Dictionary<int, int>();
                foreach (MeshConnectedComponents.Component c in components.Components) {
                    votes.Clear();
                    int step = Math.Max(1, c.Indices.Length / 30);
                    for (int x = 0; x < c.Indices.Length; x += step) {
                        int p = part_at(result.GetTriCentroid(c.Indices[x]));
                        votes.TryGetValue(p, out int n);
                        votes[p] = n + 1;
                    }
                    int part = -1, most = 0;
                    foreach (KeyValuePair<int, int> v in votes)
                        if (v.Value > most || v.Value == most && v.Key < part) { part = v.Key; most = v.Value; }
                    if (part >= 0)
                        kept[part] += MeshMeasurements.VolumeArea(result, c.Indices, result.GetVertex).x;
                }
                for (int i = 0; i < Count; ++i)
                    if (!(kept[i] / volume[i] >= MinPartVolumeShare))
                        bad.Add(i);
                return bad;
            }

            // r with the field limit[part of the nearest input triangle], the smaller of it and the field r already has
            public Remesher Capped(Remesher r, double[] limit)
            {
                Func<Vector3d, double> own = r.TargetEdgeLengthF;
                var cap = (double[])limit.Clone();
                r.TargetEdgeLengthF = p => {
                    double t = own != null ? own(p) : double.PositiveInfinity;
                    int part = part_at(p);
                    if (part < 0 || double.IsPositiveInfinity(cap[part]))
                        return t;
                    return t > 0 && t < cap[part] ? t : cap[part];
                };
                return r;
            }
        }
    }
}
