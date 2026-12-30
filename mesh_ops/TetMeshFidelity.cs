// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using g3;

namespace gs
{
    /// <summary>
    /// How far a tet mesh is from the surface it was made from (#2964). TetStatus.Success of MeshTetrahedralization says that
    /// the tets are valid, not that they follow the input: they fill the alpha wrap, which lies outside the input by about one offset
    /// and bridges what is narrower than alpha. On a thin slab (6000 x 6000 x 70) the defaults give about 41 % more volume.
    /// Measure says how much it is for one result. Where the drift is the offset shell, as on that slab, a larger RelativeOffset makes it
    /// smaller (2400 instead of 600: about 10 %); RelativeAlpha and MaxSurfaceDeviation act on bridged concavities, not on the offset.
    /// </summary>
    public sealed partial class TetMeshFidelity
    {
        /// <summary>
        /// (volume of the tets - volume enclosed by the input) / volume enclosed by the input. The latter is the signed volume (the sum
        /// over all triangles), which is the solid's volume only for shells that do not overlap or nest, apart from cavities oriented
        /// inward: overlapping, nested equally oriented or oppositely oriented separate shells give a wrong reference. NaN if the input is
        /// not closed (by shared vertices), not consistently oriented or has a signed volume of 0. A cavity filled by
        /// FillEnclosedCavities counts as drift. Like the distances, meant for coordinates whose squares and cubes are normal numbers.
        /// </summary>
        public double VolumeDrift { get; private set; }
        /// <summary>
        /// the volume error for a limit (MeshTetrahedralization.MaxVolumeError), 0.05 for 5 %: the volume of the tets outside the input plus the volume of the input without
        /// tets, over the volume of the input. |VolumeDrift| where that is the same (closed, consistently oriented, one component that does not cross itself), else from
        /// ExcessVolume and MissingVolume, which exact booleans measure for a closed input before samples refuse it. Near the limit more samples are taken first, and exact booleans measure a closed input if these do not decide. NaN until Judge ran (Compute() calls it with a limit only: it costs a winding number tree)
        /// </summary>
        public double VolumeError { get; private set; } = double.NaN;
        /// <summary>
        /// the volume of the tets outside the input over the volume inside, by the winding number of the input at VolumeSamples points spread evenly over the tets: defined
        /// for open, overlapping and nested inputs too, but it does not see volume that is missing (MissingVolume). Standard error about 0.004 at 0.05. An input that encloses nothing
        /// (a single sheet) gives a very large value. NaN if not measured
        /// </summary>
        public double ExcessVolume { get; private set; } = double.NaN;
        internal const int VolumeSamples = 4000;
        // how far a volume error from samples can be off: four standard errors of outside over inside, counted at samples points (missing volume over the whole scatters less)
        internal static double SampleScatter(double error, int samples) { double e = Math.Min(Math.Max(error, 0), 1); return 4 * (1 + e) * Math.Sqrt(e / samples); }
        // is a volume error from samples so near the limit that they do not tell on which side it is
        internal bool VolumeInDoubt(double limit) { return VolumeBySamples && Math.Abs(VolumeError - limit) <= SampleScatter(VolumeError, samples_seen); }
        // samples_seen: those that measure; for missing volume the points inside, which are few in a part that fills little of its box (a thin plate across it)
        int samples = VolumeSamples, samples_seen = VolumeSamples;
        internal int SamplesTaken { get { return samples; } }
        internal int SamplesSeen { get { return samples_seen; } }
        internal const int MostSampleTimes = 16;
        // ExcessVolume, MissingVolume and VolumeError again with more samples, times VolumeSamples; result and input as given to Judge
        internal void SampleVolume(TetMesh3 result, DMesh3 input, TetInputStructures shared, int times)
        {
            samples = samples_seen = times * VolumeSamples; ExcessVolume = excess_volume(result, input, shared, times);
            if (MissingVolume > 0) {
                var parts = new MeshConnectedComponents(input); parts.FindConnectedT();
                double within = VolumeInside(result, ExcessVolume), gone = missing_volume(result.ToSurfaceMesh(), input, parts, within, shared, times, out int seen);
                if (gone > 0) samples_seen = Math.Min(samples, Math.Max(seen, 1));
                MissingVolume = gone > 0 ? gone / (within + gone) : gone;
                if (!double.IsNaN(SampledInputVolume)) SampledInputVolume = within + gone;
            }
            VolumeError = ExcessVolume * (1 - MissingVolume) + MissingVolume;
        }
        /// <summary>
        /// the share of the input's volume (winding number at least 1/2) that no tet covers: a wrap that goes through an opening leaves a thin shell of the part behind it.
        /// Sampled in the boxes of the open parts; 0 for a closed input whose tets have no less than its signed volume (a wrap cannot enter it). NaN if not measured, or if parts that fill very little of their boxes could hide more than 1 % of the solid
        /// </summary>
        public double MissingVolume { get; private set; } = double.NaN;
        internal const int MissingSamples = 100000, MissingInside = 4000, MissingLeast = 100, MissingBoxes = 1000;
        internal const double MissingUnseen = 0.01;
        // do faces of the input cross or touch (looked for at most once; a finer try takes the answer over)
        internal bool? InputCrosses;
        bool crosses(DMesh3 input) { return (InputCrosses = InputCrosses ?? MeshRepairMetrics.HasSelfIntersections(input)).Value; }
        // the input's volume by the samples; NaN for an input that is closed
        internal double SampledInputVolume = double.NaN;
        // VolumeError comes from samples: it scatters, and near triangles that are turned over it is wrong
        internal bool VolumeBySamples { get; private set; }
        /// <summary>
        /// the distance for a limit (MeshTetrahedralization.MaxRelativeDistance), in the input's units: the larger of the two vertex distances, without input vertices inside the
        /// solid (a part that lies in another one is not on its surface). NaN until Judge ran
        /// </summary>
        public double SurfaceDistance { get; private set; } = double.NaN;
        public enum TopologyResult
        {
            /// <summary> Judge did not run, or the input's solid has no topology to compare: open, not consistently oriented, a vertex or edge used twice, faces that cross, more than 64 parts </summary>
            NotComparable = 0,
            Same = 1,
            /// <summary> the boundary of the tets has another number of shells or another Euler number: a through hole filled, parts joined, or a narrow gap bridged in places, which adds holes (shells inside a part are not counted) </summary>
            Different = 2
        }
        /// <summary> are the through holes and the separate parts of the input still there; set by Judge </summary>
        public TopologyResult Topology { get; private set; }

        /// <summary> the largest distance of a boundary vertex of the tet mesh to the input surface </summary>
        public double MaxBoundaryVertexToInput { get; private set; }
        /// <summary>
        /// the largest distance of an input vertex to the boundary of the tet mesh. Vertices only: a concave region the wrap bridges
        /// without an input vertex in it does not show here (MeshDeviation measures the surfaces themselves)
        /// </summary>
        public double MaxInputVertexToBoundary { get; private set; }

        /// <summary> measures result against input (the mesh given to MeshTetrahedralization); neither is changed </summary>
        public static TetMeshFidelity Measure(TetMesh3 result, DMesh3 input) { return Measure(result, input, new TetInputStructures()); }
        internal static TetMeshFidelity Measure(TetMesh3 result, DMesh3 input, TetInputStructures shared)
        {
            if (result == null) throw new ArgumentNullException(nameof(result));
            if (input == null) throw new ArgumentNullException(nameof(input));
            var fidelity = new TetMeshFidelity {
                VolumeDrift = double.NaN, MaxBoundaryVertexToInput = double.NaN, MaxInputVertexToBoundary = double.NaN
            };
            DMesh3 boundary = result.ToSurfaceMesh();
            if (input.TriangleCount == 0 || boundary.TriangleCount == 0 || result.Tets.Count == 0)
                return fidelity;
            fidelity.MaxBoundaryVertexToInput = max_distance(VertexDistances(boundary, shared.Tree(input)));
            fidelity.MaxInputVertexToBoundary = max_distance(shared.Distances(input, result, boundary));
            if (input.IsClosed() && MeshRepairMetrics.InconsistentlyOrientedEdges(input) == 0) {
                // (relative to a vertex, so that coordinates far from the origin cancel)
                Vector3d o = result.Vertices[result.Tets[0].a];
                double tets = 0, enclosed = 0;
                foreach (Index4i t in result.Tets) {
                    Vector3d a = result.Vertices[t.a];
                    tets += (result.Vertices[t.b] - a).Dot((result.Vertices[t.c] - a).Cross(result.Vertices[t.d] - a));
                }
                Vector3d p = Vector3d.Zero, q = Vector3d.Zero, r = Vector3d.Zero;
                foreach (int tid in input.TriangleIndices()) {
                    input.GetTriVertices(tid, ref p, ref q, ref r);
                    enclosed += (p - o).Dot((q - o).Cross(r - o));
                }
                double volume = Math.Abs(enclosed);
                if (volume > 0)
                    fidelity.VolumeDrift = (Math.Abs(tets) - volume) / volume;
            }
            return fidelity;
        }

        /// <summary>
        /// sets VolumeError, ExcessVolume, MissingVolume, SurfaceDistance and Topology; result and input as given to Measure. For tets that cover a closed input or have its surface, as the wrap and
        /// KeepInputSurface give: with SurfaceTolerance the volumes that Compute() measured are right, and these are too low
        /// </summary>
        public void Judge(TetMesh3 result, DMesh3 input) { Judge(result, input, new TetInputStructures()); }
        internal void Judge(TetMesh3 result, DMesh3 input, TetInputStructures shared)
        {
            if (result == null) throw new ArgumentNullException(nameof(result));
            if (input == null) throw new ArgumentNullException(nameof(input));
            var parts = new MeshConnectedComponents(input); parts.FindConnectedT();
            DMesh3 boundary = result.ToSurfaceMesh();
            samples = samples_seen = VolumeSamples; ExcessVolume = excess_volume(result, input, shared, 1);
            double within = VolumeInside(result, ExcessVolume), drift = Math.Abs(VolumeDrift);
            bool closed = input.IsClosed();
            // (a wrap covers a closed input, so there the samples are needed only for other tets, or where a part crosses itself: the signed volume is above the solid)
            int seen = 0;
            double gone = closed && !(VolumeDrift < -0.015) ? 0 : missing_volume(boundary, input, parts, within, shared, 1, out seen);
            if (gone > 0) samples_seen = Math.Min(samples, Math.Max(seen, 1));
            MissingVolume = gone > 0 ? gone / (within + gone) : gone;
            VolumeError = ExcessVolume * (1 - MissingVolume) + MissingVolume; VolumeBySamples = true;
            SampledInputVolume = closed ? double.NaN : within + gone;
            // the signed volume is exact where it is the volume of the solid; a part that crosses itself counts some of it twice or as negative
            if (parts.Count == 1 && !double.IsNaN(drift) && !crosses(input)) { VolumeError = drift; VolumeBySamples = false; }
            if (input.TriangleCount == 0 || boundary.TriangleCount == 0) return;
            SurfaceDistance = Math.Max(MaxBoundaryVertexToInput, exposed_distance(input, shared.Distances(input, result, boundary), shared));
            Topology = compare_topology(input, parts, boundary);
        }

        // VolumeError, ExcessVolume and MissingVolume by exact booleans, for tets whose surface may lie inside the input as well as outside of it (SurfaceTolerance): there Judge is
        // too low, because it takes a closed input as covered and extra and missing volume cancel in the drift. solid is closed; the frame of both is free (ratios only).
        // As in Judge a part that is inside out counts as solid. NaN if a boolean does not finish; false if cancel gave true (then NaN too)
        // sides: those of solid (SidesOf), null: found here
        internal bool MeasureVolumesExactly(TetMesh3 result, DMesh3 solid, Func<bool> cancel = null, DMesh3[] sides = null)
        {
            VolumeError = ExcessVolume = MissingVolume = SampledInputVolume = double.NaN; VolumeBySamples = false;
            DMesh3 boundary = result.ToSurfaceMesh(); double input = 0, covered = 0, unit = unit_for(solid.GetBounds().DiagonalLength);
            if (boundary.TriangleCount != result.BoundaryTriangles.Count) return true;       // (an edge used more than twice)
            if (sides == null) {
                DMesh3 closed = welded(solid);
                if (closed.IsClosed() && MeshRepairMetrics.InconsistentlyOrientedEdges(closed) > 0) {
                    solid = MeshEnvelopeTetrahedralization.OrientClosedShells(closed, out _, out string refused);
                    if (refused != null) return true;
                }
            }
            for (int side = 0; side < 2; ++side) {
                DMesh3 part; if (sides != null) part = sides[side]; else if (!side_of(solid, side, cancel, out part)) return false;
                if (part == null) return true;
                if (part.TriangleCount == 0) continue;
                var both = new ExactMeshBoolean(boundary, part, ExactMeshBoolean.Operations.Intersection) { ReadOneSide = false, RefuseInsideOutInputs = false };
                if (!ComputeCancellable(both, cancel, out bool done)) return false;
                if (!done) return true;       // (OpenInput too: an open input has no volume of its own)
                input += SignedVolume(part, unit); covered += SignedVolume(both.Result, unit);
            }
            if (!(input > 0) || !(covered > 0)) return true;
            double extra = Math.Max(0, SignedVolume(boundary, unit) - covered), missing = Math.Max(0, input - covered);
            VolumeError = (extra + missing) / input; ExcessVolume = extra / covered; MissingVolume = missing / input;
            return true;
        }

        // where the winding number of m is positive (0) and where it is negative (1), as bodies with the front outside; null: the boolean failed
        static bool side_of(DMesh3 m, int side, Func<bool> cancel, out DMesh3 part) { var turned = new DMesh3(m, true); if (side == 1) turned.ReverseOrientation(); return ResolveCancellable(turned, cancel, out part); }
        // both of them; null: cancelled
        internal static DMesh3[] SidesOf(DMesh3 m, Func<bool> cancel)
        {
            DMesh3 closed = welded(m);
            if (closed.IsClosed() && MeshRepairMetrics.InconsistentlyOrientedEdges(closed) > 0) {
                m = MeshEnvelopeTetrahedralization.OrientClosedShells(closed, out _, out string refused);
                if (refused != null) return new DMesh3[2];
            }
            var sides = new DMesh3[2]; for (int side = 0; side < 2 && (side == 0 || sides[0] != null); ++side) if (!side_of(m, side, cancel, out sides[side])) return null;
            return sides;
        }

        // ExactMeshBoolean.Resolve with a cancel function; false: cancelled. part is null if the boolean fails
        internal static bool ResolveCancellable(DMesh3 mesh, Func<bool> cancel, out DMesh3 part)
        {
            var op = new ExactMeshBoolean(mesh, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false, Orientation = ExactMeshBoolean.OrientationModes.AreaMajority, AllowOpenMeshes = true };
            bool finished = ComputeCancellable(op, cancel, out bool done);
            part = done ? op.Result : null;
            return finished;
        }

        // op.Compute() that stops when cancel gives true; false: cancelled. A boolean knows a token only, and a cancel function may belong to the caller's thread: the boolean
        // runs on a thread of its own and this one asks. No other thread without a cancel function. The result is the same either way
        internal static bool ComputeCancellable(ExactMeshBoolean op, Func<bool> cancel, out bool done)
        {
            done = false;
            if (cancel == null) { done = op.Compute(); return true; }
            if (cancel()) return false;
            using (var source = new CancellationTokenSource()) {
                op.Cancellation = source.Token; bool serial = gParallel.SerialOnThisThread, stopped = false;
                Task<bool> run = Task.Factory.StartNew(() => { gParallel.SerialOnThisThread = serial; return op.Compute(); }, CancellationToken.None, TaskCreationOptions.LongRunning, TaskScheduler.Default);
                try {
                    while (!stopped && !((IAsyncResult)run).AsyncWaitHandle.WaitOne(CancelPollMilliseconds)) stopped = cancel();
                }
                finally {
                    // (also if cancel throws: the boolean must not go on reading the meshes)
                    if (!run.IsCompleted) source.Cancel();
                    ((IAsyncResult)run).AsyncWaitHandle.WaitOne();
                }
                done = run.GetAwaiter().GetResult() && !stopped;
                return !stopped;
            }
        }
        const int CancelPollMilliseconds = 20;

        internal void TakeVolumes(TetMeshFidelity f) { VolumeError = f.VolumeError; ExcessVolume = f.ExcessVolume; MissingVolume = f.MissingVolume; SampledInputVolume = f.SampledInputVolume; VolumeBySamples = f.VolumeBySamples; samples = f.samples; samples_seen = f.samples_seen; }

        // Judge against another solid than the input (FillEnclosedCavities: the input without its cavities)
        internal void JudgeAgainst(TetMesh3 result, DMesh3 solid)
        {
            var shared = new TetInputStructures(); TetMeshFidelity f = Measure(result, solid, shared); f.Judge(result, solid, shared);
            TakeVolumes(f); SurfaceDistance = f.SurfaceDistance; Topology = f.Topology;
        }

        // MaxInputVertexToBoundary over the vertices with the outside of the input on one side at least
        static double exposed_distance(DMesh3 input, List<(double distance, int v)> distances, TetInputStructures shared)
        {
            if (distances == null) return double.NaN;
            DMeshAABBTree3 own = null; var far = new List<(double distance, int v)>(distances);
            far.Sort((x, y) => x.distance != y.distance ? y.distance.CompareTo(x.distance) : x.v.CompareTo(y.v));
            double step = 1e-4 * input.GetBounds().DiagonalLength;
            foreach (var (d, v) in far) {
                Vector3d n = Vector3d.Zero, p = input.GetVertex(v);
                foreach (int t in input.VtxTrianglesItr(v)) { Index3i i = input.GetTriangle(t); n += (input.GetVertex(i.b) - input.GetVertex(i.a)).Cross(input.GetVertex(i.c) - input.GetVertex(i.a)); }
                double l = n.Length;
                own = own ?? shared.Tree(input);
                if (l > 0) n *= step / l;
                // no normal (a sheet folded onto itself, triangles without area): the three axes instead, so that such a sheet inside the solid does not count as surface
                for (int k = 0; k < (l > 0 ? 1 : 3); ++k) {
                    if (!(l > 0)) n = step * (k == 0 ? Vector3d.AxisX : k == 1 ? Vector3d.AxisY : Vector3d.AxisZ);
                    if (!(Math.Abs(own.FastWindingNumber(p + n)) >= 0.5 && Math.Abs(own.FastWindingNumber(p - n)) >= 0.5)) return d;
                }
            }
            return 0;
        }

        const int MaxParts = 64;
        TopologyResult compare_topology(DMesh3 input, MeshConnectedComponents parts, DMesh3 boundary)
        {
            if (parts.Count > MaxParts || !input.IsClosed() || MeshRepairMetrics.InconsistentlyOrientedEdges(input) != 0) return TopologyResult.NotComparable;
            foreach (int v in input.VertexIndices()) if (input.GetVtxTriangleCount(v) > 0 && input.IsBowtieVertex(v)) return TopologyResult.NotComparable;
            var result = new MeshConnectedComponents(boundary); result.FindConnectedT();
            int shells = 0, euler = 0, got = 0;
            foreach (MeshConnectedComponents.Component c in result) got += euler_number(boundary, c.Indices);
            var part = new int[parts.Count];
            for (int i = 0; i < parts.Count; ++i) { part[i] = euler_number(input, parts[i].Indices); euler += part[i]; }
            if (parts.Count == result.Count && euler == got) return TopologyResult.Same;
            // different counts: right for a solid whose shells cross or lie in each other, so only then these are looked at
            if (crosses(input)) return TopologyResult.NotComparable;
            euler = 0;
            var trees = new DMeshAABBTree3[parts.Count];
            for (int i = 0; i < parts.Count; ++i) trees[i] = new DMeshAABBTree3(new DSubmesh3(input, parts[i].Indices).SubMesh, autoBuild: true);
            for (int i = 0; i < parts.Count; ++i) {
                Vector3d p = input.GetVertex(input.GetTriangle(parts[i].Indices[0]).a); bool inside = false;
                for (int j = 0; j < parts.Count && !inside; ++j) inside = j != i && Math.Abs(trees[j].FastWindingNumber(p)) > 0.5;
                if (!inside) { ++shells; euler += part[i]; }
            }
            return shells == result.Count && euler == got ? TopologyResult.Same : TopologyResult.Different;
        }
        // vertices - edges + faces of a closed part
        static int euler_number(DMesh3 m, int[] triangles)
        {
            var v = new HashSet<int>();
            foreach (int t in triangles) { Index3i i = m.GetTriangle(t); v.Add(i.a); v.Add(i.b); v.Add(i.c); }
            return v.Count - triangles.Length / 2;       // (3 edges for every 2 triangles)
        }

        /// <summary> the volume of the tets that is inside the input, from the excess (outside over inside) </summary>
        internal static double VolumeInside(TetMesh3 m, double excess)
        {
            double six = 0; foreach (Index4i t in m.Tets) six += volume6(m, t);
            return six / 6 / (1 + excess);
        }
        // the sum of the volumes of the parts of a mesh, each taken positive: at least the volume of its solid (where the winding number is not 0), unless a part winds both ways. NaN unless every
        // edge is used equally often in both directions. Vertices at equal positions count as one (files with doubled vertices, edges used four times); a part is what hangs together by such edges
        internal static double LargestVolume(DMesh3 m)
        {
            var ids = new Dictionary<Vector3d, int>(); var edges = new Dictionary<Index2i, Index2i>();       // (edge: uses forward minus backward, a triangle at it)
            int id(int v) { Vector3d p = m.GetVertex(v) + Vector3d.Zero; if (!ids.TryGetValue(p, out int i)) ids[p] = i = ids.Count; return i; }
            var up = new int[m.MaxTriangleID]; int first = -1;
            for (int t = 0; t < up.Length; ++t) up[t] = t;
            int part(int t) { while (up[t] != t) t = up[t] = up[up[t]]; return t; }
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t); int a = id(tv.a), b = id(tv.b), c = id(tv.c);
                if (a == b || b == c || a == c) continue;                       // (no volume)
                if (first < 0) first = t;
                for (int k = 0; k < 3; ++k) {
                    int x = k == 0 ? a : k == 1 ? b : c, y = k == 0 ? b : k == 1 ? c : a; var key = new Index2i(Math.Min(x, y), Math.Max(x, y));
                    bool known = edges.TryGetValue(key, out Index2i use);
                    if (known) up[part(t)] = part(use.b);
                    edges[key] = new Index2i((known ? use.a : 0) + (x < y ? 1 : -1), t);
                }
            }
            if (first < 0) return double.NaN;
            foreach (Index2i use in edges.Values) if (use.a != 0) return double.NaN;
            var six = new double[m.MaxTriangleID]; Vector3d o = m.GetVertex(m.GetTriangle(first).a), p0 = o, q = o, r = o; double sum = 0;
            foreach (int t in m.TriangleIndices()) { m.GetTriVertices(t, ref p0, ref q, ref r); six[part(t)] += (p0 - o).Dot((q - o).Cross(r - o)); }
            foreach (double v in six) sum += Math.Abs(v);
            return sum / 6;
        }
        // products of three and four lengths leave the range of double for very large and very small inputs: a volume error of 5 % read 0 at 2^340. Measured in units of this power of 2 then, else in those of the input
        static double unit_for(double diagonal) { return diagonal > 1.6069380442589903e60 && diagonal <= double.MaxValue || diagonal > 1e-300 && diagonal < 6.2230152778611417e-61 ? ExactPoint3.ScaleB(1, -(int)Math.Floor(Math.Log(diagonal, 2))) : 1; }     // (2^200, 2^-200)

        /// <summary> the signed volume a closed mesh encloses, relative to one of its vertices (coordinates far from the origin cancel) </summary>
        /// <param name="unit"> the lengths are multiplied by it (see unit_for) </param>
        internal static double SignedVolume(DMesh3 m, double unit = 1)
        {
            double six = 0; Vector3d o = Vector3d.Zero, p = o, q = o, r = o; bool first = true;
            foreach (int t in m.TriangleIndices()) { m.GetTriVertices(t, ref p, ref q, ref r); if (first) { o = p; first = false; } Vector3d a = p - o, b = q - o, c = r - o; if (unit != 1) { a *= unit; b *= unit; c *= unit; } six += a.Dot(b.Cross(c)); }
            return six / 6;
        }

        static double volume6(TetMesh3 m, Index4i t)
        {
            Vector3d a = m.Vertices[t.a];
            return Math.Abs((m.Vertices[t.b] - a).Dot((m.Vertices[t.c] - a).Cross(m.Vertices[t.d] - a)));
        }

        // systematic samples in the volume of the tets (equal steps of the running volume), the place in the tet by a low-discrepancy sequence: no random numbers, no threads
        static double excess_volume(TetMesh3 m, DMesh3 input, TetInputStructures shared, int times)
        {
            if (m.Tets.Count == 0 || input.TriangleCount == 0) return double.NaN;
            DMeshAABBTree3 tree = shared.Tree(input);
            double total = 0, sum = 0; int next = 0, outside = 0, count = times * VolumeSamples;
            foreach (Index4i t in m.Tets) total += volume6(m, t);
            if (!(total > 0)) return double.NaN;
            foreach (Index4i t in m.Tets) {
                sum += volume6(m, t);
                for (; next < count && (next + 0.5) * total <= sum * count; ++next) {
                    // three numbers in [0, 1), sorted: the gaps are uniform barycentric coordinates
                    Vector3d s = sample(next, times); double x = s.x, y = s.y, z = s.z;
                    double lo = Math.Min(x, Math.Min(y, z)), hi = Math.Max(x, Math.Max(y, z)), mid = Math.Max(Math.Min(x, y), Math.Min(Math.Max(x, y), z));
                    Vector3d p = m.Vertices[t.a] * lo + m.Vertices[t.b] * (mid - lo) + m.Vertices[t.c] * (hi - mid) + m.Vertices[t.d] * (1 - hi);
                    if (Math.Abs(tree.FastWindingNumber(p)) < 0.5) ++outside;
                }
            }
            return outside / Math.Max(1.0, next - outside);
        }
        // the excess by samples and its scatter (four standard errors); NaN without samples
        internal static (double Excess, double Scatter) SampledExcess(TetMesh3 m, DMesh3 input, TetInputStructures shared)
        {
            double e = m == null ? double.NaN : excess_volume(m, input, shared, 1);
            return (e, 4 * (1 + e) * Math.Sqrt(e / VolumeSamples));
        }
        static double fraction(double x) { return x - Math.Floor(x); }
        // point n in the unit cube. The first set is a low-discrepancy sequence (steps: powers of the inverse of the root of x^4 = x + 1): mostly closer than random points, but it lies in planes, and
        // for a thin layer along them more of its points give the same wrong share (1.4 points off at 5 %, with 4,000 as with 16,000). So the larger sets are mixed bits of n, which scatter as SampleScatter says
        internal static Vector3d sample(int n, int times)
        {
            if (times == 1) return new Vector3d(fraction(0.5 + 0.8191725133961645 * n), fraction(0.5 + 0.6710436067037893 * n), fraction(0.5 + 0.5497004779019703 * n));
            return new Vector3d(mixed(3 * (ulong)n + 1), mixed(3 * (ulong)n + 2), mixed(3 * (ulong)n + 3));
        }
        // SplitMix64 (Steele, Lea, Flood 2014), to [0, 1)
        static double mixed(ulong i)
        {
            unchecked {
                ulong z = i * 0x9E3779B97F4A7C15UL;
                z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL; z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL; z ^= z >> 31;
                return (z >> 11) * (1.0 / (1UL << 53));
            }
        }

        // points in the boxes of the open parts, as many as their share of the volume; boxes that overlap count once. NaN = the points cannot tell: with no missing
        // point found in a box the missing volume there is, with 95 % certainty, below that of three points, and that is more than MissingUnseen of the solid (parts that fill
        // very little of their boxes)
        static double missing_volume(DMesh3 boundary, DMesh3 input, MeshConnectedComponents parts, double within, TetInputStructures shared, int times, out int all_inside)
        {
            all_inside = 0; if (boundary.TriangleCount == 0 || input.TriangleCount == 0) return double.NaN;
            var boxes = new List<AxisAlignedBox3d>(); bool all = input.IsClosed();
            foreach (MeshConnectedComponents.Component part in parts) {
                bool open = all; AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
                foreach (int t in part.Indices) { Index3i n = input.GetTriNeighbourTris(t); open |= n.a < 0 || n.b < 0 || n.c < 0; b.Contain(input.GetTriBounds(t)); }
                if (open && b.Volume > 0) boxes.Add(b);
            }
            // the largest boxes first; those beyond the limit are not sampled and count as unseen with their whole volume
            var order = new List<int>(); for (int k = 0; k < boxes.Count; ++k) order.Add(k);
            order.Sort((x, y) => boxes[x].Volume != boxes[y].Volume ? boxes[y].Volume.CompareTo(boxes[x].Volume) : x.CompareTo(y));
            DMeshAABBTree3 tree = shared.Tree(input); var tets = new DMeshAABBTree3(boundary, autoBuild: true);
            double missing = 0, unseen = 0, step = 0, sum = 0; int count = Math.Min(boxes.Count, MissingBoxes);
            for (int k = 0; k < order.Count; ++k) if (k < count) sum += boxes[order[k]].Volume; else unseen += boxes[order[k]].Volume;
            var over = new List<AxisAlignedBox3d>();
            for (int k = 0; k < count; ++k) {
                AxisAlignedBox3d b = boxes[order[k]]; int inside = 0, gone = 0, n = 0, seen = 0, most = Math.Max(MissingLeast, (int)(times * MissingSamples * (b.Volume / sum)));
                over.Clear(); for (int j = 0; j < k; ++j) if (boxes[order[j]].Intersects(b)) over.Add(boxes[order[j]]);
                for (; n < most && inside < times * MissingInside; ++n) {
                    Vector3d s = sample(n, times); var p = new Vector3d(b.Min.x + b.Width * s.x, b.Min.y + b.Height * s.y, b.Min.z + b.Depth * s.z);
                    bool before = false; for (int j = 0; j < over.Count && !before; ++j) before = over[j].Contains(p);
                    if (before) continue;
                    ++seen; if (Math.Abs(tree.FastWindingNumber(p)) < 0.5) continue;
                    ++inside; if (Math.Abs(tets.FastWindingNumber(p)) < 0.5) ++gone;
                }
                missing += b.Volume * gone / n; all_inside += inside;
                if (gone == 0 && seen > 0) step = Math.Max(step, b.Volume / n);
            }
            return unseen + 3 * step > MissingUnseen * (within + missing) ? double.NaN : missing;
        }

        // the distances of the vertices of the triangles of from to the surface of to; null: a vertex has no nearest triangle (non-finite coordinates)
        internal static List<(double distance, int v)> VertexDistances(DMesh3 from, DMesh3 to) { return VertexDistances(from, new DMeshAABBTree3(to, autoBuild: true)); }
        static List<(double distance, int v)> VertexDistances(DMesh3 from, DMeshAABBTree3 to)
        {
            var distances = new List<(double distance, int v)>(from.VertexCount);
            foreach (int v in from.VertexIndices()) {
                if (from.GetVtxTriangleCount(v) == 0) continue;
                if (to.FindNearestTriangleByClosestPoint(from.GetVertex(v), out double d) == DMesh3.InvalidID) return null;
                distances.Add((d, v));
            }
            return distances;
        }
        static double max_distance(List<(double distance, int v)> distances)
        {
            if (distances == null) return double.NaN;
            double max = 0; foreach (var (d, _) in distances) if (d > max) max = d;
            return max;
        }
    }
}
