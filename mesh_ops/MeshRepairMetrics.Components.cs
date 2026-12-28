// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using g3;
using g3.CoreMathPort;

// MeshRepairMetrics: connected parts (lost components, their boxes and sizes) and the region the samples are taken from
namespace gs
{
    public static partial class MeshRepairMetrics
    {
        /// <summary>
        /// Closed connected components of the input whose solid the result lost (the volume IoU does not notice a part below
        /// 1 - IoU of the volume, eg a screw of an assembly or a small separate shell). For each component, points are
        /// sampled in its box (up to 1024, 256 if none of them lies in the solid) until 32 lie in the input's solid (winding number of its oriented copy
        /// &gt; 0.5, as VolumeIoU); the component is lost if fewer than minCoverage of them lie in the result's solid.
        /// Open components (sheets, soup triangles: near them the input's solid is that of the parts around, which
        /// gave false alarms on Thingi10K) and components with fewer than 8 such points (walls thinner than about
        /// 1/100 of their box) are not judged, nor components whose box diagonal is below MinComponentDiagonal of the input's (specks that
        /// the repair removes on purpose, eg below MeshAutoRepair.MinEdgeLengthTol, and that a fallback would lose as
        /// well). At most maxComponents components, the largest boxes first (beyond that the smallest are not judged).
        /// "In the input's solid" is the solid of the whole input, so a box that holds other parts as well is judged by
        /// them too (a lost part can then count as kept). Deterministic (seed).
        /// </summary>
        /// <summary> LostComponents does not judge components whose box diagonal is below this fraction of the input's </summary>
        public const double MinComponentDiagonal = 1e-3;

        public static int LostComponents(DMesh3 input, DMesh3 result, double minCoverage = 0.5, int maxComponents = 1000, int seed = 1)
        {
            return LostComponents(new SolidReference(input), SolidInside(result), minCoverage, maxComponents, seed);
        }

        internal static int LostComponents(SolidReference reference, Func<Vector3d, bool> inResult, double minCoverage = 0.5, int maxComponents = 1000, int seed = 1,
            bool relativeToLargest = false)
        {
            DMesh3 input = reference.Mesh;
            if (input.TriangleCount == 0)
                return 0;
            Func<Vector3d, bool> inInput = reference.Inside;
            // (relativeToLargest: relative to the largest connected component (open ones too), not to all triangles, whose diagonal grows with the
            // distance between components: a part far from the rest would make every near part too small to be judged)
            List<AxisAlignedBox3d> all = reference.ComponentBoxes();
            double minDiagonal = MinComponentDiagonal * (relativeToLargest ? LargestComponentDiagonal(input) : TriangleBounds(input).DiagonalLength);
            var boxes = all.Where(b => b.Volume > 0 && b.DiagonalLength >= minDiagonal)
                .OrderByDescending(b => b.Volume).Take(maxComponents).ToList();
            int[] lost = new int[boxes.Count];
            gParallel.ForEach(Interval1i.Range(boxes.Count), (k) => {
                var rnd = new Random(seed + 7919 * k);
                AxisAlignedBox3d box = boxes[k];
                int inside = 0, covered = 0;
                for (int tries = 0; tries < 1024 && inside < 32 && (tries < 256 || inside > 0); ++tries) {
                    Vector3d p = box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
                    if (inInput(p) == false) continue;
                    inside++;
                    if (inResult(p)) covered++;
                }
                if (inside >= 8 && covered < minCoverage * inside)
                    lost[k] = 1;
            });
            return lost.Sum();
        }

        /// <summary>
        /// Component-count threshold for the uncertified component-box cover fallback (above this many components,
        /// uncertified sampling falls back to the scene bounds + SampleStrata; when the empty-rest solid-angle certificate
        /// succeeds and is tighter than the scene box with bounded box overlap, certified component-box sampling handles
        /// arbitrary component counts).
        /// </summary>
        public const int MaxSampledComponents = 64;

        // The region the samples are taken from: the bounds of the triangles (not the vertices: unused ones far away
        // would leave the solid without samples) of both meshes, expanded by 1%.
        // With #2142 lever 2a (docs/internal/design/VOLUME_EMPTY_REST_CERTIFICATE.md), VolumeEmptyRestCertificate builds a
        // conservative component-box cover for any component count: winding-closed components keep their exact triangle
        // AABB (r = 0), and open components get outward-rounded solid-angle halos certified to keep |w(p)| <= 0.40 < 0.50
        // everywhere outside the cover (rest stratum volume = 0 exactly). Above MaxSampledComponents, the certified
        // component-box cover is used directly via O(log C) CDF sampling when it is tighter than clip and box overlaps
        // are bounded; if heavily overlapping boxes still sit inside a much larger clip, SampleStrata uses the certified
        // boxes with restWeight = 0; otherwise the standard WholeBox + SampleStrata fallback is used.
        internal static SampleRegion sample_region(DMesh3 input, DMesh3 result, bool allowEmptyRestCertificate = true)
        {
            AxisAlignedBox3d clip = TriangleBounds(input);
            if (result != null && result.TriangleCount > 0)
                clip.Contain(TriangleBounds(result));
            clip.Expand(0.01 * clip.DiagonalLength);

            double clipVol = clip.Volume;
            if (allowEmptyRestCertificate && VolumeEmptyRestCertificate.TryBuild(input, result, clip, out List<AxisAlignedBox3d> certBoxes, out int totalComponents)) {
                Func<SampleStrata> fallbackStrata = totalComponents > 1 ? strata_source(clip, input, result) : null;
                if (certBoxes.Count == 0)
                    return new SampleRegion(clip) { StrataSource = fallbackStrata, WholeBox = totalComponents > MaxSampledComponents };

                // Check total box volume BEFORE building any overlap index so bloated open covers above MaxSampledComponents
                // bail out in O(C) without allocating earlierOverlaps lists.
                double sumVol = 0;
                for (int i = 0; i < certBoxes.Count; ++i)
                    sumVol += certBoxes[i].Volume;
                bool finiteSum = sumVol > 0 && !double.IsInfinity(sumVol);
                bool tighterThanClip = finiteSum && clipVol > 0 && sumVol < 0.75 * clipVol;

                if (!tighterThanClip && totalComponents > MaxSampledComponents)
                    return new SampleRegion(clip) { StrataSource = fallbackStrata, WholeBox = true };

                if (finiteSum && (tighterThanClip || totalComponents <= MaxSampledComponents)) {
                    var certRegion = new SampleRegion(certBoxes, indexOverlaps: true, maxEarlierOverlaps: 32) { CertifiedEmptyRest = true };
                    if (certRegion.MaxEarlierOverlaps <= 32) {
                        certRegion.StrataSource = fallbackStrata;
                        return certRegion;
                    }
                    if (tighterThanClip) {
                        return new SampleRegion(clip) {
                            StrataSource = strata_source_certified(clip, certBoxes),
                            WholeBox = true,
                            CertifiedEmptyRest = true
                        };
                    }
                }
                if (totalComponents > MaxSampledComponents)
                    return new SampleRegion(clip) { StrataSource = fallbackStrata, WholeBox = true };
                return new SampleRegion(clip) { StrataSource = fallbackStrata };
            }

            var boxes = new List<AxisAlignedBox3d>();
            int components = 0;
            if (component_cover(input, clip, boxes, ref components) == false || (result != null && component_cover(result, clip, boxes, ref components) == false))
                return new SampleRegion(clip) { StrataSource = strata_source(clip, input, result), WholeBox = true };
            // boxes inside others add nothing to the union (and identical ones would only lower the acceptance rate)
            var kept = new List<AxisAlignedBox3d>();
            for (int i = 0; i < boxes.Count; ++i) {
                bool inside = false;
                for (int j = 0; j < boxes.Count && inside == false; ++j)
                    inside = j != i && boxes[j].Contains(boxes[i]) && (boxes[i].Contains(boxes[j]) == false || j < i);
                if (inside == false)
                    kept.Add(boxes[i]);
            }
            // (the strata for the parts as well, #1994 / #2005: the expanded boxes around the components can be far larger than the parts, and the samples
            // of the region then hit a part a few times or not at all; the estimators take the strata where their pilot hits the solid more often per sample)
            Func<SampleStrata> source = components > 1 ? strata_source(clip, input, result) : null;
            return kept.Count == 0 ? new SampleRegion(clip) { StrataSource = source } : new SampleRegion(kept) { StrataSource = source };
        }

        // the strata of the box of both meshes (SampleStrata), built once on first use, for the whole-box fallback above MaxSampledComponents
        // components only: the estimators take them only where the region's own samples found no point in the input's solid (#1985). (Up to
        // MaxSampledComponents components the region is the boxes around them and stays as it was, also where it misses a tiny solid, eg the
        // cavity of an inside-out oriented copy that the closed-parts fallback of #1932 is meant to judge instead)
        static Func<SampleStrata> strata_source(AxisAlignedBox3d clip, DMesh3 input, DMesh3 result)
        {
            var lazy = new Lazy<SampleStrata>(() => SampleStrata.Build(clip, input, result));
            return () => lazy.Value;
        }

        static Func<SampleStrata> strata_source_certified(AxisAlignedBox3d clip, List<AxisAlignedBox3d> certifiedBoxes)
        {
            var lazy = new Lazy<SampleStrata>(() => SampleStrata.BuildCertified(clip, certifiedBoxes));
            return () => lazy.Value;
        }

        // adds the boxes around the components of mesh (see sample_region), clipped; false if it has too many components
        static bool component_cover(DMesh3 mesh, AxisAlignedBox3d clip, List<AxisAlignedBox3d> boxes, ref int componentCount)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            int n = comps.Count;
            componentCount += n;
            if (n > MaxSampledComponents)
                return false;
            foreach (var comp in comps.Components) {
                double area = 0;
                var box = AxisAlignedBox3d.Empty;
                foreach (int tid in comp.Indices) {
                    area += mesh.GetTriArea(tid);
                    box.Contain(mesh.GetTriBounds(tid));
                }
                if (!(area > 0))
                    continue;       // encloses nothing
                box.Expand(Math.Sqrt(n * area / (1.6 * Math.PI)));
                box = box.Intersect(clip);
                if (box.Width > 0 && box.Height > 0 && box.Depth > 0)       // (not box.Volume > 0: the volume of a part of 2^-600 underflows)
                    boxes.Add(box);
            }
            return true;
        }

        /// <summary>
        /// Bounds of the vertices of the triangles (CachedBounds includes unused vertices, which can lie far away and
        /// make thresholds relative to the diagonal meaningless); empty for a mesh without triangles
        /// </summary>
        public static AxisAlignedBox3d TriangleBounds(DMesh3 mesh)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (int tid in mesh.TriangleIndices())
                box.Contain(mesh.GetTriBounds(tid));
            return box;
        }

        // the connected components (vertices joined by triangles, union-find; the smaller root wins, so the same mesh
        // gives the same components) and the bounds of each one's triangles, in the order of their first triangle;
        // componentOf (if not null) per vertex id its component, 0 for a vertex in no triangle
        internal static List<AxisAlignedBox3d> ComponentBoxes(DMesh3 mesh, out int[] componentOf)
        {
            int nv = mesh.MaxVertexID;
            var parent = new int[nv];
            for (int v = 0; v < nv; ++v) parent[v] = v;
            Func<int, int> find = (v) => { while (parent[v] != v) { parent[v] = parent[parent[v]]; v = parent[v]; } return v; };
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                int ra = find(tv.a), rb = find(tv.b), rc = find(tv.c);
                int r = Math.Min(ra, Math.Min(rb, rc));
                parent[ra] = r; parent[rb] = r; parent[rc] = r;
            }
            componentOf = new int[nv];
            var index = new Dictionary<int, int>();
            var boxes = new List<AxisAlignedBox3d>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(t);
                int r = find(tv.a), c;
                if (index.TryGetValue(r, out c) == false) {
                    index[r] = c = boxes.Count;
                    boxes.Add(AxisAlignedBox3d.Empty);
                }
                AxisAlignedBox3d b = boxes[c];
                b.Contain(mesh.GetVertex(tv.a)); b.Contain(mesh.GetVertex(tv.b)); b.Contain(mesh.GetVertex(tv.c));
                boxes[c] = b;
            }
            for (int v = 0; v < nv; ++v) {
                int c;
                componentOf[v] = index.TryGetValue(find(v), out c) ? c : 0;
            }
            return boxes;
        }

        // the largest diagonal of the boxes (0 for none); NaN if one is not finite (coordinates that are not, or an
        // extent that overflows), whatever the order: tolerances relative to it are then NaN
        internal static double LargestDiagonal(List<AxisAlignedBox3d> boxes)
        {
            double size = 0;
            foreach (AxisAlignedBox3d bx in boxes) {
                double d = bx.DiagonalLength;
                if (!(d < double.PositiveInfinity)) size = double.NaN;
                else if (d > size) size = d;
            }
            return size;
        }

        // the diagonal of the largest connected component (see ComponentBoxes, LargestDiagonal): the scale of tolerances
        // that a small part far from the rest must not widen (SafeRounding, the cleanups of MeshRobustRepair)
        internal static double LargestComponentDiagonal(DMesh3 mesh)
        {
            int[] componentOf;
            return LargestDiagonal(ComponentBoxes(mesh, out componentOf));
        }

        // the diagonal of the largest part of a scene: a part is a group of components whose boxes, padded by 1e-3 of their own diagonals, meet (the
        // grouping of MeshRobustRepairLostParts and of the per-cluster repair), so a cracked surface or loose triangles that share corners are one part.
        // The scale of lengths by which a repair may move or remove surface: unlike the diagonal of all triangles it does not grow with the empty
        // space between parts. One part, or more than MaxPartPairs pairs to look at: exactly the diagonal of TriangleBounds
        internal static double LargestPartDiagonal(DMesh3 mesh)
        {
            int[] componentOf;
            List<AxisAlignedBox3d> boxes = ComponentBoxes(mesh, out componentOf);
            if (boxes.Count < 2)
                return TriangleBounds(mesh).DiagonalLength;
            int count = 0;
            int[] partOf = boxes.Count > MinPiecesToJoin ? parts_of_joined_pieces(mesh, boxes, componentOf, out count) : null;
            if (partOf == null)
                partOf = MeshRobustRepairSolidifyGuard.group(boxes, MeshRobustRepairLostParts.BoxPadding, out count, MaxPartPairs);
            if (count < 2)
                return TriangleBounds(mesh).DiagonalLength;
            var parts = new AxisAlignedBox3d[count];
            for (int i = 0; i < count; ++i)
                parts[i] = AxisAlignedBox3d.Empty;
            for (int i = 0; i < boxes.Count; ++i)
                parts[partOf[i]].Contain(boxes[i]);
            return LargestDiagonal(new List<AxisAlignedBox3d>(parts));
        }

        internal const int MinPiecesToJoin = 64, MaxJoinedPieces = 256;
        // pairs of boxes the sweep looks at (about 1.5 s); beyond it the parts are not told apart
        internal const long MaxPartPairs = 100000000;

        // The grouping of LargestPartDiagonal for many components, eg loose triangles, where the sweep over all their boxes is quadratic: components with a
        // vertex at the same position meet, so they are joined by position first. If the boxes of what remains do not meet each other, no two of their
        // components do and these are the parts. null: they do, or too many remain (the sweep decides)
        internal static int[] parts_of_joined_pieces(DMesh3 mesh, List<AxisAlignedBox3d> boxes, int[] componentOf, out int count)
        {
            int n = boxes.Count;
            count = 0;
            var parent = new int[n];
            for (int i = 0; i < n; ++i)
                parent[i] = i;
            Func<int, int> find = (i) => { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
            var at = new Dictionary<Vector3d, int>(mesh.VertexCount);
            foreach (int v in mesh.VertexIndices()) {
                if (mesh.GetVtxEdgeCount(v) == 0)
                    continue;
                int c = componentOf[v], other;
                Vector3d p = mesh.GetVertex(v);
                if (at.TryGetValue(p, out other) == false) {
                    at[p] = c;
                    continue;
                }
                int a = find(c), b = find(other);
                if (a != b)
                    parent[Math.Max(a, b)] = Math.Min(a, b);
            }
            var number = new Dictionary<int, int>();
            var padded = new List<AxisAlignedBox3d>();
            var partOf = new int[n];
            for (int i = 0; i < n; ++i) {
                int r = find(i), k;
                if (number.TryGetValue(r, out k) == false) {
                    if (padded.Count == MaxJoinedPieces)
                        return null;
                    number[r] = k = padded.Count;
                    padded.Add(AxisAlignedBox3d.Empty);
                }
                partOf[i] = k;
                double d = MeshRobustRepairLostParts.BoxPadding * MeshRobustRepairLostParts.diagonal(boxes[i]);
                AxisAlignedBox3d box = padded[k];
                box.Contain(boxes[i].Min - new Vector3d(d, d, d));
                box.Contain(boxes[i].Max + new Vector3d(d, d, d));
                padded[k] = box;
            }
            for (int i = 0; i < padded.Count; ++i)
                for (int j = 0; j < i; ++j)
                    if (MeshRobustRepairSolidifyGuard.meets(padded[i], padded[j]))
                        return null;
            count = padded.Count;
            return partOf;
        }

        // uniform random points in a union of boxes: a box picked by volume, a point in it, kept if no earlier box
        // contains it (so every point of the union has the same density); one box: a point in it, as before
        internal sealed class SampleRegion
        {
            readonly List<AxisAlignedBox3d> boxes;
            readonly double[] cumulative;
            readonly List<int>[] earlierOverlaps;     // per box, the boxes before it that meet it (null: test them all)
            /// <summary>
            /// the strata of the whole-box fallback of sample_region (above MaxSampledComponents components; null otherwise): taken by the
            /// estimators only where the region's own samples found no point in the input's solid (#1985)
            /// </summary>
            internal Func<SampleStrata> StrataSource;
            internal SampleStrata Strata => StrataSource?.Invoke();
            /// <summary> the region is the whole box of both meshes (above MaxSampledComponents components), not the boxes around the components </summary>
            internal bool WholeBox;
            /// <summary> true when VolumeEmptyRestCertificate proved that the complement in clip contains exact zero solid volume (#2142 lever 2a) </summary>
            internal bool CertifiedEmptyRest;
            /// <summary> sum of individual box volumes (exact union volume when boxes are disjoint, O(1) upper bound otherwise) </summary>
            internal double BoxVolumeSum => cumulative.Length > 0 ? cumulative[cumulative.Length - 1] : 0;
            /// <summary> maximum number of earlier boxes overlapping any single box (populated when indexOverlaps is true) </summary>
            internal int MaxEarlierOverlaps { get; private set; }

            public SampleRegion(AxisAlignedBox3d box) : this(new List<AxisAlignedBox3d>() { box }) { }

            /// <summary>
            /// indexOverlaps: find, per box, the earlier boxes that meet it (a sweep along x), so that many boxes cost a sample only the few it can lie in.
            /// Stops early (clearing earlierOverlaps and recording MaxEarlierOverlaps = maxEarlierOverlaps + 1) as soon as any box exceeds
            /// <paramref name="maxEarlierOverlaps"/>, keeping time and memory O(C log C + C * maxEarlierOverlaps) even on dense overlapping covers.
            /// </summary>
            public SampleRegion(List<AxisAlignedBox3d> boxes, bool indexOverlaps, int maxEarlierOverlaps = int.MaxValue) : this(boxes)
            {
                if (indexOverlaps == false || boxes.Count < 2)
                    return;
                var overlaps = new List<int>[boxes.Count];
                int[] order = Enumerable.Range(0, boxes.Count).OrderBy(i => boxes[i].Min.x).ThenBy(i => i).ToArray();
                var active = new List<int>();
                int maxOv = 0;
                foreach (int i in order) {
                    active.RemoveAll(j => boxes[j].Max.x < boxes[i].Min.x);
                    foreach (int j in active)
                        if (boxes[j].Intersects(boxes[i])) {
                            int hi = Math.Max(i, j), lo = Math.Min(i, j);
                            var list = overlaps[hi] ?? (overlaps[hi] = new List<int>());
                            list.Add(lo);
                            if (list.Count > maxOv) {
                                maxOv = list.Count;
                                if (maxOv > maxEarlierOverlaps) {
                                    MaxEarlierOverlaps = maxOv;
                                    return;
                                }
                            }
                        }
                    active.Add(i);
                }
                earlierOverlaps = overlaps;
                MaxEarlierOverlaps = maxOv;
            }

            public SampleRegion(List<AxisAlignedBox3d> boxes)
            {
                this.boxes = boxes;
                cumulative = new double[boxes.Count];
                double sum = 0;
                for (int i = 0; i < boxes.Count; ++i)
                    cumulative[i] = sum += boxes[i].Volume;
            }

            /// <summary>
            /// the volume of the union of the boxes, exactly up to rounding (coordinate compression in x and y, the z
            /// intervals merged per cell; O(1) when disjoint; above MaxSampledComponents returns the O(1) box-volume
            /// sum upper bound rather than O(C^3) coordinate compression)
            /// </summary>
            public double Volume()
            {
                if (boxes.Count == 1)
                    return boxes[0].Volume;
                if (earlierOverlaps != null && MaxEarlierOverlaps == 0)
                    return BoxVolumeSum;
                if (boxes.Count > MaxSampledComponents)
                    return BoxVolumeSum;
                var xs = boxes.SelectMany(b => new[] { b.Min.x, b.Max.x }).Distinct().OrderBy(v => v).ToArray();
                var ys = boxes.SelectMany(b => new[] { b.Min.y, b.Max.y }).Distinct().OrderBy(v => v).ToArray();
                double volume = 0;
                var zs = new List<Interval1d>();
                for (int i = 0; i + 1 < xs.Length; ++i) {
                    double xm = 0.5 * (xs[i] + xs[i + 1]);
                    for (int j = 0; j + 1 < ys.Length; ++j) {
                        double ym = 0.5 * (ys[j] + ys[j + 1]);
                        zs.Clear();
                        foreach (var b in boxes)
                            if (b.Min.x <= xm && xm <= b.Max.x && b.Min.y <= ym && ym <= b.Max.y)
                                zs.Add(new Interval1d(b.Min.z, b.Max.z));
                        if (zs.Count == 0) continue;
                        zs.Sort((u, v) => u.a.CompareTo(v.a));
                        double len = 0, lo = zs[0].a, hi = zs[0].b;
                        for (int k = 1; k < zs.Count; ++k) {
                            if (zs[k].a > hi) { len += hi - lo; lo = zs[k].a; hi = zs[k].b; }
                            else hi = Math.Max(hi, zs[k].b);
                        }
                        len += hi - lo;
                        volume += (xs[i + 1] - xs[i]) * (ys[j + 1] - ys[j]) * len;
                    }
                }
                return volume;
            }

            public bool Contains(Vector3d p)
            {
                foreach (var box in boxes)
                    if (box.Contains(p)) return true;
                return false;
            }

            public Vector3d Next(Random rnd)
            {
                if (boxes.Count == 1)
                    return point(boxes[0], rnd);
                while (true) {
                    double u = rnd.NextDouble() * cumulative[cumulative.Length - 1];
                    int k = Array.BinarySearch(cumulative, u);
                    k = k < 0 ? ~k : k + 1;
                    k = Math.Min(k, boxes.Count - 1);
                    Vector3d p = point(boxes[k], rnd);
                    bool earlier = false;
                    if (earlierOverlaps != null) {
                        List<int> meet = earlierOverlaps[k];
                        for (int m = 0; meet != null && m < meet.Count && earlier == false; ++m)
                            earlier = boxes[meet[m]].Contains(p);
                    } else {
                        for (int j = 0; j < k && earlier == false; ++j)
                            earlier = boxes[j].Contains(p);
                    }
                    if (earlier == false)
                        return p;
                }
            }

            static Vector3d point(AxisAlignedBox3d box, Random rnd)
            {
                return box.Min + new Vector3d(rnd.NextDouble() * box.Width, rnd.NextDouble() * box.Height, rnd.NextDouble() * box.Depth);
            }
        }
    }
}
