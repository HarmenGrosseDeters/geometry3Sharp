// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;

namespace gs
{
    /// <summary>
    /// Shared implementation of MeshWindingNumberSolidify and MeshWindingNumberBoolean: extracts the
    /// iso-surface of a field built from the winding numbers of one or more input meshes with dual
    /// contouring, using the input meshes for exact Hermite data, and post-processes the result.
    /// </summary>
    internal class WindingContouring
    {
        public DMesh3[] Meshes;
        /// <summary>
        /// the inputs as given (Meshes are their oriented copies, with inside-out parts flipped): the topology certificate
        /// compares the contour with the level set of the input's own winding number, in which an inside-out part (winding
        /// number -1 inside) is not on the level set
        /// </summary>
        internal DMesh3[] Inputs;
        public DMeshAABBTree3[] Spatials;
        /// <summary> combines the winding numbers of the inputs (null for a single input) </summary>
        public Func<double[], double> CombineF;
        public double Iso = 0.5;
        public int MaxEdgeHits = 8;
        public bool UseExactWinding;
        public Func<bool> CancelF = () => { return false; };

        // outputs of ContourAdaptive()
        public int NonManifoldTriangles;
        /// <summary>
        /// intersecting triangle pairs the hole fill of the last contour added (the holes where dual contouring left
        /// out a non-manifold polygon that no face vertex could avoid: rare, NonManifoldTriangles is mostly 0);
        /// SelfIntersectionFree is false if any
        /// </summary>
        public int HoleFillIntersections;
        public int WindingEvaluations;
        /// <summary>
        /// (internal: MeshRobustRepair's counted work) the octree nodes of the last contour (each evaluated or copied from a neighbour, so unlike
        /// WindingEvaluations independent of the thread schedule), summed like WindingEvaluations
        /// </summary>
        internal long WindingNodes;
        /// <summary> (tests) every octree a contour of this instance builds, coarse and fine, so that WindingNodes can be checked against them </summary>
        internal List<WindingNumberOctree> OctreesForTests;
        public int HiddenGapEdges;
        /// <summary> grid edges through material thinner than a cell (both ends outside), see HiddenWall </summary>
        public int HiddenWallEdges;
        /// <summary> hidden gap / wall edges at least MinFixableWidth wide (refining can resolve them) </summary>
        public int FixableEdges;
        /// <summary> narrowest fixable gap or wall (perpendicular width) of the last ContourAdaptive </summary>
        public double MinFixableFound = double.MaxValue;
        public double MinFixableWidth = 0;
        /// <summary> some of the hidden gaps / walls of the last ContourAdaptive (gap center, width), for diagnostics </summary>
        public List<KeyValuePair<Vector3d, double>> HiddenSamples = new List<KeyValuePair<Vector3d, double>>();
        /// <summary> time per phase (ms, summed over the refinement levels): octree, then the dual contouring phases </summary>
        public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();
        /// <summary> hidden gap edges at each refinement level of ContourRefined </summary>
        public List<int> GapEdgesPerLevel = new List<int>();
        /// <summary>
        /// true if the last contour is known to have no self-intersections (the dual contouring checked it
        /// exactly, and the hole fill after it was checked exactly too, see FinishHoles); false if it has some or
        /// was not checked. It says nothing about holes the fill could not close.
        /// </summary>
        public bool SelfIntersectionFree;

        /// <summary>
        /// compute the topology certificate of each contour (ContouringTopologyCertificate; a single clean input, see
        /// MeshWindingNumberSolidify.ComputeTopologyCertificate); off by default, no effect on the contour
        /// </summary>
        public bool ComputeTopologyCertificate;
        /// <summary> (tests) the cell tests of the certificate in parallel (the same result as serial, bit for bit) </summary>
        internal bool CertificateParallel = true;
        /// <summary> (tests) the fewest cells per chunk of the parallel path </summary>
        internal int CertificateMinChunk = 2048;
        /// <summary> the certificate of the last contour (ComputeTopologyCertificate) </summary>
        public ContouringCertificateStatus CertificateStatus = ContouringCertificateStatus.NotComputed;
        /// <summary> the cells of the last contour that the certificate does not certify, sorted (empty: certified) </summary>
        public List<ContouringUncertifiedCell> UncertifiedCells = new List<ContouringUncertifiedCell>();


        /// <summary>
        /// Prepares the inputs: copies them (compacted), flips inside-out ones and inside-out closed
        /// components (their winding number is -1 inside) and builds the trees and winding number caches.
        /// </summary>
        public WindingContouring(IEnumerable<DMesh3> inputs, Func<double[], double> combineF, double fastWindingBeta)
            : this(inputs, combineF, fastWindingBeta, false)
        {
        }

        /// <summary> As above; with useExactWinding the field is the exact ray-plus-boundary winding number (not an optional parameter: the 3-argument signature stays binary compatible) </summary>
        public WindingContouring(IEnumerable<DMesh3> inputs, Func<double[], double> combineF, double fastWindingBeta, bool useExactWinding)
        {
            UseExactWinding = useExactWinding;
            List<DMesh3> meshes = new List<DMesh3>();
            var originals = new List<DMesh3>();
            foreach (DMesh3 m in inputs) {
                originals.Add(m);
                meshes.Add(OrientedCopy(m));
            }
            Inputs = originals.ToArray();
            Meshes = meshes.ToArray();
            Spatials = new DMeshAABBTree3[Meshes.Length];
            for (int i = 0; i < Meshes.Length; ++i) {
                Spatials[i] = new DMeshAABBTree3(Meshes[i], true);
                if (useExactWinding) {
                    Spatials[i].WindingNumber(Vector3d.Zero);   // build exact cache once, before parallel use
                } else {
                    Spatials[i].FWNBeta = fastWindingBeta;
                    Spatials[i].FastWindingNumber(Vector3d.Zero);   // build the cache once, before parallel use
                }
            }
            CombineF = combineF;
        }


        /// <summary>
        /// Compacted copy with inside-out parts flipped, so that the winding number is +1 inside: closed
        /// components that are inside out for their nesting (eg a disjoint inverted part) on their own, then
        /// the whole if its signed volume with the open boundary loops capped is negative (InsideOutAsAWhole, #1994: the same in every frame and
        /// at every offset; before, the volume relative to the center, which for open parts is the flux through their holes and depends on the origin).
        /// </summary>
        public static DMesh3 OrientedCopy(DMesh3 m)
        {
            int flipped;
            return oriented_copy(m, false, out flipped);
        }

        /// <summary>
        /// OrientedCopy(m), and the number of closed components that the nonzero rule orients differently from the parity reading (#1609, #2609, as
        /// MeshRobustRepair.ComponentsFlippedByNesting counts them): the copy reads the solid as the nonzero winding number of the shells, so an outward
        /// shell inside another (an insert in a housing, a part modelled twice) is not a cavity and the shells merge, where the parity reading
        /// (MeshPostRepairCleanup.FindInvertedComponents: a shell inside an odd number of others is a cavity) is hollow there. 0 for an input without
        /// such a shell, and so for a real cavity (inward inside outward). Costs a second nesting test more than OrientedCopy(m)
        /// </summary>
        public static DMesh3 OrientedCopy(DMesh3 m, out int flippedByNesting)
        {
            return oriented_copy(m, true, out flippedByNesting);
        }

        /// <summary>
        /// OrientedCopy(m) using an optional per-Apply OrientationFlips cache. unchanged is true iff neither
        /// OrientationFlips nor InsideOutAsAWhole reversed any triangle on the compacted copy.
        /// </summary>
        internal static DMesh3 OrientedCopy(DMesh3 m, MeshPostRepairCleanup.InvertedComponentsCache cache, out bool unchanged)
        {
            DMesh3 copy = new DMesh3(m, true);
            List<int[]> flagged = (cache != null && m.IsCompact)
                ? MeshPostRepairCleanup.OrientationFlips(m, cache)
                : MeshPostRepairCleanup.OrientationFlips(copy, cache);
            foreach (int[] comp in flagged)
                foreach (int tid in comp)
                    copy.ReverseTriOrientation(tid);
            bool reversedWhole = ReverseIfInsideOut(copy);
            unchanged = flagged.Count == 0 && reversedWhole == false;
            return copy;
        }

        /// <summary>
        /// OrientedCopy(m) from the components OrientationFlips(m) already returned (m must have no unused triangle ids: its triangle ids are those of
        /// its compacted copy), so that OrientationFlips does not run again (any list of components to reverse works: the parity reading of the nesting
        /// is made so). The same mesh as OrientedCopy(m), bit for bit
        /// </summary>
        internal static DMesh3 OrientedCopy(DMesh3 m, List<int[]> flagged)
        {
            DMesh3 copy = new DMesh3(m, true);
            foreach (int[] comp in flagged)
                foreach (int tid in comp)
                    copy.ReverseTriOrientation(tid);
            ReverseIfInsideOut(copy);
            return copy;
        }

        /// <summary>
        /// Reverses a mesh that is inside out as a whole (InsideOutAsAWhole); true if it did. The orientation flips have run, so a closed component is
        /// oriented for its nesting among the closed ones: it is turned with the rest only if the open ones enclose it (their winding number at most of
        /// a few of its triangles is not near 0), and else keeps its direction
        /// </summary>
        static bool ReverseIfInsideOut(DMesh3 mesh)
        {
            if (InsideOutAsAWhole(mesh) == false)
                return false;
            TurnAsAWhole(mesh, true);
            return true;
        }

        /// <summary>
        /// The reversal of ReverseIfInsideOut. Without the flips (flipsHaveRun false, a mesh as given) the closed parts the open ones do not enclose keep
        /// their direction only together and only if their volume is positive: a solid with its hollow spaces as it should be, else turned with the rest
        /// </summary>
        internal static void TurnAsAWhole(DMesh3 mesh, bool flipsHaveRun)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            var closed = new List<int[]>();
            var open = new List<int>();
            foreach (MeshConnectedComponents.Component c in comps.Components) {
                if (ShellNesting.is_closed(mesh, c.Indices))
                    closed.Add(c.Indices);
                else
                    open.AddRange(c.Indices);
            }
            var keep = new List<int[]>();
            if (closed.Count > 0 && open.Count > 0) {
                var tree = new DMeshAABBTree3(new DSubmesh3(mesh, open).SubMesh, true);
                foreach (int[] tris in closed)
                    if (enclosed_by(tree, mesh, tris) == false)
                        keep.Add(tris);
            }
            if (flipsHaveRun == false && keep.Sum(tris => signed_volume(mesh, tris)) <= 0)
                keep.Clear();
            mesh.ReverseOrientation(false);
            foreach (int[] tris in keep)
                foreach (int t in tris)
                    mesh.ReverseTriOrientation(t);
        }

        // of a closed set of triangles (about its first corner)
        static double signed_volume(DMesh3 mesh, int[] tris)
        {
            Vector3d o = mesh.GetVertex(mesh.GetTriangle(tris[0]).a), a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            double six = 0;
            foreach (int t in tris) {
                mesh.GetTriVertices(t, ref a, ref b, ref c);
                six += (a - o).Dot((b - o).Cross(c - o));
            }
            return six / 6;
        }

        // does the surface of the tree wind around most of these triangles (up to nine of them, spread over the list)?
        static bool enclosed_by(DMeshAABBTree3 tree, DMesh3 mesh, int[] tris)
        {
            int samples = Math.Min(9, tris.Length), inside = 0;
            for (int i = 0; i < samples; ++i)
                if (Math.Abs(tree.WindingNumber(mesh.GetTriCentroid(tris[(int)((long)i * tris.Length / samples)]))) > 0.5)
                    inside++;
            return 2 * inside > samples;
        }

        /// <summary>
        /// Is the whole mesh inside out (to be reversed by OrientedCopy, #1994)? By the sign of its signed volume with every open boundary loop capped by a
        /// fan from the loop's centroid (the cone over a planar hole has no volume, so a nearly closed part counts as the solid it nearly encloses).
        /// The volume of the capped surface does not depend on the point it is measured from, so the decision is the same in every frame; the
        /// uncapped volume of an open part is the flux through its hole, hole area times the distance from that point, which for far-apart open
        /// parts swamps the solids and decides by the scene and the frame.
        ///
        /// Open means open by position: the corners are welded by exact coordinates for this, and a triangle edge whose reverse exists between the same two
        /// positions is interior, so a soup of a closed shell, or a mesh that is split along its creases (a box with a vertex per face), is closed and gets no
        /// caps (a cap per triangle would close each patch on its own, the volume would be 0, a tie, and an inside-out soup would stay inside out).
        ///
        /// The open edges are walked in a fixed order (by triangle, then the edge in it; the next edge at a position is the first unused one that leaves it),
        /// so the result does not depend on any hash order. A walk that cannot close (an edge that no other leaves from the end: inconsistent orientation, a
        /// bowtie used up) ends as a chain of its own, capped from its centroid like a loop: every open edge is capped exactly once, none is left out. The
        /// cap of such a chain depends on where the walk started, which does not change with the frame, but a mesh with an inconsistently oriented hole
        /// has no capped volume to speak of: its sign is not guaranteed to be the same in every frame (as for any mesh whose orientation disagrees with itself).
        ///
        /// Ties: a volume that is zero within the rounding error of its own sum does not reverse the mesh (a flat sheet has none; the orientation as
        /// given stays, in every frame). The bound, with u = 2^-53 and t_i the n terms (the mesh triangles and the cap triangles, each
        /// det(x, y, z) / 6 of its corners relative to the center):
        ///  - the sum: floating-point summation of n terms is off by at most (n - 1) u sum|t_i| (Higham, Accuracy and Stability, 4.2), (n + 1) u sum|t_i| is taken
        ///    (the two more cover the division by 6 and the last rounding). It is needed: many terms below half an ulp of the running sum are lost one by one,
        ///    and their total, not a single one, can decide the sign (SummationTerm_IsNeeded);
        ///  - each term: the determinant x . (y x z) is computed from the 3 differences p - c (relative error u each), a cross product (each component a
        ///    difference of 2 products) and a dot product of 3 products, 8 u |x||y||z| at most with the differences taken as given, so a term is off by 8 u |x||y||z| / 6;
        ///  - the corners: the rounding of the differences p - c, which each carry a relative error u of their own size, |p - c| &lt;= |p| + |c|: moving a corner by d
        ///    changes the term by at most |d| |y x z| / 6, with |d| &lt;= 2 sqrt(3) u M (M the larger of the largest absolute coordinate of the corner as given and
        ///    of the center, three coordinates of one corner at most 2 u M each), so 4 u M |y x z| / 6 for each of the three corners covers it. A coordinate that
        ///    came out of a rotation is known to a few ulps of its own, which this does not claim to cover: a sheet that a frame has turned is flat only
        ///    up to that, and the tie test with a rotated flat sheet (every frame of Similarity.All()) is what shows the margin is enough for the frames there are.
        /// The sum of the three is the bound: a volume within it is a tie, one below its negative reverses the mesh.
        /// All of it is computed in a frame of the mesh scaled by a power of two (exact) so that its largest coordinate is in [1, 2): the bound is 3 orders of
        /// magnitude above u times the volume's scale and does not overflow for coordinates near 1e103 (their cubes reach 1e308), nor underflow for tiny ones, and
        /// the decision is the same for a mesh and its 2^k scaled copy.
        ///
        /// A closed part that the open parts enclose together, running outward around it, does not count (#3930): the wall of a hollow runs inward, and where the shell around it is cut into
        /// pieces that enclose little by themselves (none, for the six loose faces of a box), its volume alone would turn the whole mesh inside out.
        /// </summary>
        internal static bool InsideOutAsAWhole(DMesh3 mesh)
        {
            if (!(CappedVolume(mesh, out double bound) < -bound))
                return false;
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            if (comps.Count < 3)            // (two pieces and the part in them)
                return true;
            var parts = comps.Components.Select(c => c.Indices).ToList();
            List<int> enclosed = MeshPostRepairCleanup.enclosed_by_open_together(mesh, parts, parts.Select(part => {
                var box = AxisAlignedBox3d.Empty;
                foreach (int t in part) box.Contain(mesh.GetTriBounds(t));
                return box;
            }).ToArray());
            if (enclosed.Count == 0)
                return true;
            var others = new HashSet<int>(mesh.TriangleIndices());
            foreach (int k in enclosed)
                others.ExceptWith(parts[k]);
            return CappedVolume(new DSubmesh3(mesh, others).SubMesh, out bound) < -bound;
        }

        // the volume and the bound of InsideOutAsAWhole, in its frame (both 0 if there is none)
        internal static double CappedVolume(DMesh3 mesh, out double bound)
        {
            bound = 0;
            const double u = 1.0 / 9007199254740992.0;        // 2^-53
            // the frame: a power of two that brings the largest coordinate into [1, 2) (two exact steps, as 2^-k alone can leave the range of a double)
            double max = 0;
            var ids_of = new int[mesh.MaxVertexID];     // (0: in no triangle, -1: no number yet, else 1 + the number of its position. Each corner is read once, not in each of its triangles)
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid);
                for (int k = 0; k < 3; ++k) {
                    if (ids_of[tv[k]] != 0)
                        continue;
                    ids_of[tv[k]] = -1;
                    Vector3d p = mesh.GetVertex(tv[k]);
                    max = Math.Max(max, Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))));
                }
            }
            if (!(max > 0) || double.IsInfinity(max))
                return 0;
            int e = binary_exponent(max);
            int e1 = e / 2, e2 = e - e1;
            double f1 = power_of_two(-e1), f2 = power_of_two(-e2);
            Func<Vector3d, Vector3d> frame = (p) => new Vector3d(p.x * f1 * f2, p.y * f1 * f2, p.z * f1 * f2);
            // the corners by exact position: one number per position (-0 and 0 are one position)
            var ids = new Dictionary<(double, double, double), int>(mesh.VertexCount);
            var pos = new List<Vector3d>(mesh.VertexCount);
            var tris = new List<Index3i>(mesh.TriangleCount);
            var box = AxisAlignedBox3d.Empty;
            // per edge of the mesh, whether a triangle runs along it from the smaller vertex id to the larger one (1) and the other way (2)
            var ways = new byte[mesh.MaxEdgeID];
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i tv = mesh.GetTriangle(tid), te = mesh.GetTriEdges(tid), w = Index3i.Zero;
                for (int k = 0; k < 3; ++k) {
                    int id = ids_of[tv[k]] - 1;
                    if (id < 0) {
                        Vector3d p = frame(mesh.GetVertex(tv[k]));
                        var key = (p.x + 0.0, p.y + 0.0, p.z + 0.0);
                        if (ids.TryGetValue(key, out id) == false) {
                            ids[key] = id = pos.Count;
                            pos.Add(p);
                        }
                        ids_of[tv[k]] = id + 1;
                        box.Contain(p);
                    }
                    w[k] = id;
                    ways[te[k]] |= (byte)(tv[k] < tv[(k + 1) % 3] ? 1 : 2);
                }
                tris.Add(w);
            }
            Vector3d c = box.Center;
            double cm = Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z)));
            double volume = 0, sumAbs = 0, termErrors = 0;
            long terms = 0;
            Action<int, int, int> add = (i0, i1, i2) => {
                Vector3d p0 = pos[i0], p1 = pos[i1], p2 = pos[i2];
                Vector3d x = p0 - c, y = p1 - c, z = p2 - c;
                double t = x.Dot(y.Cross(z)) / 6;
                volume += t; sumAbs += Math.Abs(t); ++terms;
                termErrors += 8 * u * x.Length * y.Length * z.Length / 6;
                termErrors += 4 * u * (Math.Max(Magnitude(p0), cm) * y.Cross(z).Length + Math.Max(Magnitude(p1), cm) * z.Cross(x).Length + Math.Max(Magnitude(p2), cm) * x.Cross(y).Length) / 6;
            };
            // the directed edges by position, and which have their reverse: the others are open. An edge of the mesh with a triangle on each side that agree has it; for the others it
            // is looked up among the edges between their ends (all edges of a large mesh in a table took most of the time)
            var ends = new bool[pos.Count];
            bool anyAlone = false;
            int at = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i te = mesh.GetTriEdges(tid), w = tris[at++];
                for (int k = 0; k < 3; ++k)
                    if (ways[te[k]] != 3)
                        anyAlone = ends[w[k]] = ends[w[(k + 1) % 3]] = true;
            }
            var there = new HashSet<(int, int)>();
            if (anyAlone)
                foreach (Index3i w in tris)
                    for (int k = 0; k < 3; ++k)
                        if (ends[w[k]] && ends[w[(k + 1) % 3]])
                            there.Add((w[k], w[(k + 1) % 3]));
            var openFrom = new List<(int a, int b)>();
            var starts = new Dictionary<int, List<int>>();
            at = 0;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i te = mesh.GetTriEdges(tid), w = tris[at++];
                add(w.a, w.b, w.c);
                for (int k = 0; k < 3; ++k) {
                    int a = w[k], b = w[(k + 1) % 3];
                    if (ways[te[k]] == 3 || a == b || there.Contains((b, a)))
                        continue;
                    if (starts.TryGetValue(a, out List<int> list) == false)
                        starts[a] = list = new List<int>();
                    list.Add(openFrom.Count);
                    openFrom.Add((a, b));
                }
            }
            var used = new bool[openFrom.Count];
            for (int first = 0; first < openFrom.Count; ++first) {
                if (used[first])
                    continue;
                var chain = new List<int>();
                int e0 = first;
                while (true) {
                    used[e0] = true; chain.Add(e0);
                    int next = -1;
                    if (starts.TryGetValue(openFrom[e0].b, out List<int> leaving))
                        foreach (int cand in leaving)
                            if (used[cand] == false) { next = cand; break; }
                    if (next < 0)
                        break;
                    e0 = next;
                }
                Vector3d q = Vector3d.Zero;
                foreach (int ce in chain)
                    q += pos[openFrom[ce].a];
                q /= chain.Count;
                int qi = pos.Count;
                pos.Add(q);
                foreach (int ce in chain)                        // the cap runs the other way round than the edge: (b, a, q)
                    add(openFrom[ce].b, openFrom[ce].a, qi);
            }
            bound = termErrors + (terms + 1) * u * sumAbs;
            return volume;
        }

        static double Magnitude(Vector3d p) { return Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))); }

        // the exponent of v > 0 (2^e <= v < 2^(e+1)), exact from the bits
        static int binary_exponent(double v)
        {
            long bits = BitConverter.DoubleToInt64Bits(v);
            int e = (int)((bits >> 52) & 0x7FF);
            if (e == 0)
                return binary_exponent(v * 18014398509481984.0) - 54;     // (subnormal: 2^54 v)
            return e - 1023;
        }

        // 2^e for -1022 <= e <= 1023, exact
        static double power_of_two(int e) { return BitConverter.Int64BitsToDouble((long)(e + 1023) << 52); }

        static DMesh3 oriented_copy(DMesh3 m, bool count, out int flippedByNesting)
        {
            DMesh3 copy = new DMesh3(m, true);
            flippedByNesting = count ? MeshPostRepairCleanup.CountFlippedByNesting(copy) : 0;
            foreach (int[] comp in MeshPostRepairCleanup.OrientationFlips(copy, null))
                foreach (int tid in comp)
                    copy.ReverseTriOrientation(tid);
            ReverseIfInsideOut(copy);
            return copy;
        }

        // Field(p) > Iso
        bool inside(Vector3d p)
        {
            return (Meshes.Length == 1 && UseExactWinding == false ? Spatials[0].FastWindingFor(p, Iso) : Field(p)) > Iso;
        }

        public double Field(Vector3d p)
        {
            if (Meshes.Length == 1)
                return UseExactWinding ? Spatials[0].WindingNumber(p) : Spatials[0].FastWindingNumber(p);
            double[] w = new double[Meshes.Length];
            if (UseExactWinding) {
                for (int i = 0; i < Meshes.Length; ++i)
                    w[i] = Spatials[i].WindingNumber(p);
            } else {
                for (int i = 0; i < Meshes.Length; ++i)
                    w[i] = Spatials[i].FastWindingNumber(p);
            }
            return CombineF(w);
        }


        /// <summary>
        /// (internal callers that do not read HiddenGapEdges / HiddenWallEdges / GapEdgesPerLevel / HiddenSamples,
        /// eg MeshRobustRepair) skip the hidden gap/wall edge check once maxLevels refinement has been reached;
        /// output mesh is bit-identical
        /// </summary>
        internal bool SkipFinalGapCheck;

        /// <summary>
        /// Octree over the field (winding number only near the surface), then sparse dual contouring of its
        /// leaf cells. The leaf grid is shifted by an odd fraction of a cell, so faces at round coordinates
        /// (common in CAD data) do not land on grid nodes, where inside/outside is ambiguous.
        /// </summary>
        public DMesh3 ContourAdaptive(double cellSize)
        {
            return contour_adaptive(cellSize, true);
        }

        DMesh3 contour_adaptive(double cellSize, bool detectHidden)
        {
            SelfIntersectionFree = false;
            clear_certificate();
            hiddenLayers.Clear();
            WindingNumberOctree octree = build_octree(cellSize);
            if (octree == null)
                return null;
            lastOctreeDepth = octree.MaxDepth;
            DualContouring dc = make_dual_contouring(octree, detectHidden);
            dc.Generate();
            foreach (var kv in dc.PhaseMilliseconds)
                add_phase(kv.Key, kv.Value);
            WindingEvaluations = octree.WindingEvaluations;
            WindingNodes = octree.NodeCount;
            return finish(dc);
        }

        WindingNumberOctree build_octree(double cellSize)
        {
            WindingNumberOctree built = build_octree_inner(cellSize);
            OctreesForTests?.Add(built);
            return built;
        }

        WindingNumberOctree build_octree_inner(double cellSize)
        {
            WindingNumberOctree octree = new WindingNumberOctree(Meshes, Spatials, CombineF) {
                TargetLeafCellSize = cellSize, WindingIso = Iso, UseExactWinding = UseExactWinding, CancelF = CancelF,
                GridOffset = new Vector3d(0.1371, 0.2713, 0.3891)
            };
            var timer = System.Diagnostics.Stopwatch.StartNew();
            octree.Build();
            add_phase("octree", timer.ElapsedMilliseconds);
            return (octree.Cancelled || CancelF()) ? null : octree;
        }

        // the distance of two points without squaring the components (which is zero below 1e-162 and infinity above 1e154)
        internal static double EdgeLength(Vector3d a, Vector3d b)
        {
            Vector3d d = b - a;
            double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
            if (!(m > 0) || double.IsInfinity(m))
                return m;
            return m * Math.Sqrt((d / m).LengthSquared);
        }

        DualContouring make_dual_contouring(WindingNumberOctree octree, bool detectHidden = true)
        {
            DualContouring dc = new DualContouring() {
                Implicit = new FieldImplicit() { Owner = this },
                IsoValue = Iso, CellSize = octree.LeafCellSize, CancelF = CancelF,
                QEFEigenTolerance = DualContouring.LegacyQEFEigenTolerance,   // pinned: the default changed with ExactHermite, this caller has its own HermiteF
                Simplify = false,   // pinned: uniform output
                Bounds = new AxisAlignedBox3d(octree.Origin, octree.Origin + octree.LeafCount * octree.LeafCellSize * Vector3d.One),
                CandidateCells = octree.SurfaceCells,
                NodeValueF = octree.NodeValue,
                UnpropagatedNodeValueF = octree.UnpropagatedNodeValue
            };
            // tolerances relative to the grid edge (coarse or fine)
            dc.HermiteF = (Vector3d a, Vector3d b, Vector3d p, out Vector3d point, out Vector3d normal) =>
                Hermite(EdgeLength(a, b), a, b, p, out point, out normal);
            dc.HermiteLazyF = (Vector3d a, Vector3d b, Func<Vector3d> crossingF, out Vector3d point, out Vector3d normal) =>
                HermiteLazy(EdgeLength(a, b), a, b, crossingF, out point, out normal);
            dc.RecordCertificateData = ComputeTopologyCertificate;
            if (detectHidden) {
                dc.HiddenGapF = (a, b) => HiddenGap(EdgeLength(a, b), a, b);
                dc.HiddenWallF = (a, b) => HiddenWall(EdgeLength(a, b), a, b);
            }
            return dc;
        }

        DMesh3 finish(DualContouring dc)
        {
            SelfIntersectionFree = false;
            HiddenGapEdges = dc.HiddenGapEdges;
            HiddenWallEdges = dc.HiddenWallEdges;
            classify_hidden(dc);
            TransitionErrors = dc.TransitionErrors;
            if (CancelF() || dc.Mesh == null)
                return null;
            NonManifoldTriangles = dc.NonManifoldTriangles;
            if (ComputeTopologyCertificate) {
                var timer = System.Diagnostics.Stopwatch.StartNew();
                certify(dc);
                add_phase("certificate", timer.ElapsedMilliseconds);
            }
            SelfIntersectionFree = FinishHoles(dc.Mesh, NonManifoldTriangles, dc.SelfIntersectionFree, out HoleFillIntersections);
            return dc.Mesh;
        }

        // (at the start of every contour: one that is cancelled or does not ask for the certificate has none, not that of the contour before)
        void clear_certificate()
        {
            CertificateBlocksTried = CertificateBlocksCertified = CertificateBlockCells = 0;
            CertificateBlocksGrown = CertificateGrownCells = CertificateClustersTakenIn = CertificateBlocksTakenIn = 0;
            CertificateBlockLeft = new int[5];
            UncertifiedCells = new List<ContouringUncertifiedCell>();
            CertificateStatus = ContouringCertificateStatus.NotComputed;
        }

        // The topology certificate of the contour of dc (docs/internal/design/CONTOURING_TOPOLOGY.md, section 7): the level set L of
        // the input's exact winding number at 1/2 (a clean input only: its components across which it steps 0 -> 1),
        // the exact tests of Theorem 3 on every cell L or the contour touches (ContouringTopologyCertificate), and the
        // mesh side of Theorem 2 (DualContouring.CertificateMeshCells / CertificateMeshFails). The contour is isotopic to
        // L if no cell is uncertified (Theorem 1); otherwise, on the certified cells, they differ by a deformation that
        // keeps every cell, face and edge in place (Theorem 1b).
        void certify(DualContouring dc)
        {
            clear_certificate();
            CertificateStatus = ContouringCertificateStatus.NotSupported;
            if (Meshes.Length != 1 || !(Iso > 0 && Iso < 1))
                return;
            var phaseTimer = System.Diagnostics.Stopwatch.StartNew();
            // (the input as given, not its oriented copy: the contour's field flips inside-out parts, the documented level set
            // does not, so where they differ the certificate must refuse)
            DMesh3 L = ContouringLevelSet.CleanCopy(Inputs[0]);
            add_phase("certificate.clean", phaseTimer.ElapsedMilliseconds); phaseTimer.Restart();
            CertificateStatus = ContouringCertificateStatus.InputNotClean;
            if (L == null)
                return;
            int components, levelSetComponents;
            bool[] inL = ContouringLevelSet.Classify(L, out components, out levelSetComponents);
            add_phase("certificate.levelset", phaseTimer.ElapsedMilliseconds); phaseTimer.Restart();
            CertificateStatus = ContouringCertificateStatus.LevelSetUndecided;
            if (inL == null)
                return;
            CertificateGrid grid = dc.ContourGrid();
            var cert = new ContouringTopologyCertificate(L, inL, grid);
            if (CheckPatchesForTests) check_patches(dc, grid);
            add_phase("certificate.bins", phaseTimer.ElapsedMilliseconds); phaseTimer.Restart();
            int B = grid.BinSize;
            // the cells: the contour's, and those L's triangles may meet (a refined bin: its fine cells). (The order only
            // decides the chunks of the parallel path; the uncertified cells are sorted at the end.)
            var contourCells = new HashSet<(Vector3i, int)>();
            var cells = new List<KeyValuePair<Vector3i, int>>();
            foreach (var kv in dc.ContourCells()) {
                contourCells.Add((kv.Key, kv.Value));
                cells.Add(kv);
            }
            int nContour = cells.Count;
            var meshSide = new HashSet<(Vector3i, int)>();
            foreach (var kv in dc.CertificateMeshCells) meshSide.Add((kv.Key, kv.Value));
            foreach (Vector3i bin in cert.Bins) {
                if (B > 1 && dc.IsRefinedCell(bin)) {
                    for (int z = 0; z < B; ++z) for (int y = 0; y < B; ++y) for (int x = 0; x < B; ++x) {
                        Vector3i c = B * bin + new Vector3i(x, y, z);
                        if (!contourCells.Contains((c, 1))) cells.Add(new KeyValuePair<Vector3i, int>(c, 1));
                    }
                } else if (!contourCells.Contains((B * bin, B)))
                    cells.Add(new KeyValuePair<Vector3i, int>(B * bin, B));
            }
            var isContour = new bool[cells.Count];
            for (int i = 0; i < nContour; ++i) isContour[i] = true;
            add_phase("certificate.setup", phaseTimer.ElapsedMilliseconds); phaseTimer.Restart();
            ContouringCertificateReason[] reasons = cert.Cells(cells, isContour, CertificateParallel, CertificateMinChunk);
            add_phase("certificate.cells", phaseTimer.ElapsedMilliseconds); phaseTimer.Restart();
            var refused = new List<int>();
            for (int i = 0; i < cells.Count; ++i) {
                if (reasons[i] == ContouringCertificateReason.None && isContour[i]
                    && (dc.CertificateMeshFails || meshSide.Contains((cells[i].Key, cells[i].Value))))
                    reasons[i] = ContouringCertificateReason.MeshSide;
                if (reasons[i] != ContouringCertificateReason.None) refused.Add(i);
            }
            if (CertificateBlocks && !dc.CertificateMeshFails && refused.Count > 0) {
                var timerB = System.Diagnostics.Stopwatch.StartNew();
                refused = certify_blocks(dc, cert, grid, cells, refused, meshSide);
                add_phase("certificate.blocks", timerB.ElapsedMilliseconds);
            }
            refused.Sort((ia, ib) => {
                Vector3i a = cells[ia].Key, b = cells[ib].Key;
                return a.z != b.z ? a.z.CompareTo(b.z) : a.y != b.y ? a.y.CompareTo(b.y) : a.x != b.x ? a.x.CompareTo(b.x) : cells[ia].Value.CompareTo(cells[ib].Value);
            });
            foreach (int i in refused) {
                var kv = cells[i];
                UncertifiedCells.Add(new ContouringUncertifiedCell() {
                    Box = new AxisAlignedBox3d(grid.Node(kv.Key), grid.Node(kv.Key + kv.Value * Vector3i.One)), Reason = reasons[i]
                });
            }
            CertificateStatus = UncertifiedCells.Count == 0 ? ContouringCertificateStatus.Certified : ContouringCertificateStatus.CellsUncertified;
        }

        /// <summary>
        /// (tests) the block test of the certificate (Theorem 6 of docs/internal/design/CONTOURING_TOPOLOGY.md, section 7.10): the
        /// uncertified cells are grouped into blocks, which are certified as a whole where the level set and the contour
        /// both meet them in disjoint disks; on by default with ComputeTopologyCertificate
        /// </summary>
        internal bool CertificateBlocks = true;
        /// <summary> blocks the certificate of the last contour tried, and of them certified, and their cells </summary>
        internal int CertificateBlocksTried, CertificateBlocksCertified, CertificateBlockCells;
        /// <summary> (probe) cells left refused by the block test, by why their cluster was not certified: 0 mesh side,
        /// 1 transition, 2 not a ball, 3 level-set count, 4 contour count </summary>
        internal int[] CertificateBlockLeft = new int[5];

        /// <summary>
        /// (tests) the growth of the block test (remark 3 of Theorem 6): a cluster that fails as it is (not a ball, or a
        /// count) is grown by one layer of cells at a time, at most this many times, and tried again; 0: no growth
        /// </summary>
        internal int CertificateGrowRounds = 2;
        /// <summary> blocks of the last contour certified only after growth, and their cells </summary>
        internal int CertificateBlocksGrown, CertificateGrownCells;
        /// <summary> (tests) clusters and certified blocks the grown blocks of the last contour took in </summary>
        internal int CertificateClustersTakenIn, CertificateBlocksTakenIn;

        // Theorem 6: the refused cells (indices into cells) grouped into clusters (cells of one size sharing a face, an edge or
        // a node), each cluster tested as one block; returns the cells still refused. A cluster is tried only if it is a
        // ball, holds no cell the mesh side refused, and lies with its neighbours on one lattice (all cells of one size, no
        // refinement transition in it or next to it). Its boundary faces then lie in certified cells outside it (a refused
        // cell across would belong to the cluster), which is condition 2 of the theorem; the block test is conditions 3 and 4.
        // A cluster that fails is grown (remark 3): by one layer of the cells around it, taking in whole every cluster and
        // every certified block the layer reaches, and tried again. A face on the grown block then has a grown cell inside
        // (not refused: certified, or met by neither L nor the contour) or a cell of a cluster inside and a cell outside that
        // is not refused (a refused one would be in that cluster): condition 2 again, and the blocks stay disjoint.
        List<int> certify_blocks(DualContouring dc, ContouringTopologyCertificate cert, CertificateGrid grid,
            List<KeyValuePair<Vector3i, int>> cells, List<int> refused, HashSet<(Vector3i, int)> meshSide)
        {
            CertificateBlocksTried = CertificateBlocksCertified = CertificateBlockCells = 0;
            CertificateBlocksGrown = CertificateGrownCells = 0;
            CertificateClustersTakenIn = CertificateBlocksTakenIn = 0;
            CertificateBlockLeft = new int[5];
            int B = grid.BinSize;
            // clusters per size, on the lattice of that size (keys: min / size)
            var bySize = new Dictionary<int, Dictionary<Vector3i, int>>();
            foreach (int i in refused) {
                int sz = cells[i].Value;
                Dictionary<Vector3i, int> d;
                if (!bySize.TryGetValue(sz, out d)) bySize[sz] = d = new Dictionary<Vector3i, int>();
                Vector3i m = cells[i].Key;
                d[new Vector3i(fdiv(m.x, sz), fdiv(m.y, sz), fdiv(m.z, sz))] = i;
            }
            var certified = new HashSet<int>();
            var tested = new HashSet<(Vector3i, int)>();
            foreach (var kv in cells) tested.Add((kv.Key, kv.Value));
            foreach (int sz in bySize.Keys.OrderBy(k => k)) {
                var d = bySize[sz];
                // the clusters (in the order of their first cell), and the cluster of each refused cell
                var clusters = new List<List<Vector3i>>();
                var clusterOf = new Dictionary<Vector3i, int>();
                foreach (Vector3i start in d.Keys.OrderBy(k => k.z).ThenBy(k => k.y).ThenBy(k => k.x)) {
                    if (clusterOf.ContainsKey(start)) continue;
                    var cluster = new List<Vector3i>();
                    var stack = new Stack<Vector3i>();
                    stack.Push(start); clusterOf[start] = clusters.Count;
                    while (stack.Count > 0) {
                        Vector3i c = stack.Pop();
                        cluster.Add(c);
                        for (int dz = -1; dz <= 1; ++dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                            Vector3i q = new Vector3i(c.x + dx, c.y + dy, c.z + dz);
                            if (d.ContainsKey(q) && !clusterOf.ContainsKey(q)) { clusterOf[q] = clusters.Count; stack.Push(q); }
                        }
                    }
                    clusters.Add(cluster);
                }
                // the certified blocks (cells, alive) and the block of each of their cells
                var blocks = new List<HashSet<Vector3i>>();
                var blockAlive = new List<bool>();
                var blockOf = new Dictionary<Vector3i, int>();
                var failed = new List<int>();
                var why = new int[clusters.Count];
                for (int ci = 0; ci < clusters.Count; ++ci) {
                    var keys = new HashSet<Vector3i>(clusters[ci]);
                    int r = try_block(dc, cert, grid, keys, sz, B, meshSide);
                    if (r < 0) {
                        foreach (Vector3i c in keys) blockOf[c] = blocks.Count;
                        blocks.Add(keys); blockAlive.Add(true);
                    } else { failed.Add(ci); why[ci] = r; }
                }
                // growth of the clusters that failed
                foreach (int ci in failed) {
                    if (blockOf.ContainsKey(clusters[ci][0])) continue;     // taken in by a grown block
                    var R = new HashSet<Vector3i>(clusters[ci]);
                    var takenBlocks = new HashSet<int>();
                    var takenClusters = new HashSet<int>();
                    for (int round = 0; round < CertificateGrowRounds && why[ci] != 0 && why[ci] != 1; ++round) {
                        var layer = new List<Vector3i>();
                        foreach (Vector3i c in R)
                            for (int dz = -1; dz <= 1; ++dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                                Vector3i q = new Vector3i(c.x + dx, c.y + dy, c.z + dz);
                                if (!R.Contains(q)) layer.Add(q);
                            }
                        // take in whole the clusters and certified blocks the layer reaches (until no more)
                        var queue = new Queue<Vector3i>(layer);
                        while (queue.Count > 0) {
                            Vector3i q = queue.Dequeue();
                            if (!R.Add(q)) continue;
                            int bk, cj;
                            if (blockOf.TryGetValue(q, out bk) && blockAlive[bk] && takenBlocks.Add(bk))
                                foreach (Vector3i c in blocks[bk]) if (!R.Contains(c)) queue.Enqueue(c);
                            if (clusterOf.TryGetValue(q, out cj) && cj != ci && takenClusters.Add(cj))
                                foreach (Vector3i c in clusters[cj]) if (!R.Contains(c)) queue.Enqueue(c);
                        }
                        if (R.Count > MaxGrownBlockCells) break;
                        // a grown cell the stage-1 tests did not see must be met by neither L (it is in no bin of L's
                        // triangles, the bins are closed) nor the contour (its node signs agree): no patch, no crossing
                        bool seen = true;
                        foreach (Vector3i c in R)
                            if (!d.ContainsKey(c) && !tested.Contains((sz * c, sz)) && !uniform_signs(grid, sz * c, sz)) { seen = false; break; }
                        if (!seen) break;
                        int r = try_block(dc, cert, grid, R, sz, B, meshSide);
                        if (r == 0 || r == 1) break;
                        if (r >= 0) continue;
                        // certified: R replaces the blocks it took in
                        foreach (int bk in takenBlocks) blockAlive[bk] = false;
                        CertificateBlocksTakenIn += takenBlocks.Count;
                        CertificateClustersTakenIn += takenClusters.Count;
                        foreach (Vector3i c in R) blockOf[c] = blocks.Count;
                        blocks.Add(R); blockAlive.Add(true);
                        CertificateBlocksGrown++;
                        break;
                    }
                }
                for (int bk = 0; bk < blocks.Count; ++bk) {
                    if (!blockAlive[bk]) continue;
                    CertificateBlocksCertified++;
                    foreach (Vector3i c in blocks[bk]) {
                        int i;
                        if (d.TryGetValue(c, out i)) { certified.Add(i); CertificateBlockCells++; } else CertificateGrownCells++;
                    }
                }
                foreach (int ci in failed)
                    if (!blockOf.ContainsKey(clusters[ci][0]) || !blockAlive[blockOf[clusters[ci][0]]])
                        CertificateBlockLeft[why[ci]] += clusters[ci].Count;
                if (CheckBlocksForTests) check_blocks(blocks, blockAlive, clusters, d, tested, grid, sz);
            }
            var left = new List<int>(refused.Count);
            foreach (int i in refused) if (!certified.Contains(i)) left.Add(i);
            return left;
        }

        /// <summary>
        /// (tests) check what Theorem 6 asks of the blocks certified (with growth): pairwise disjoint, every cluster wholly in
        /// one of them or in none, on every face on a block the cell inside or the cell outside is not refused, and every
        /// cell of a block that the stage-1 tests did not see has equal node signs; a violation throws. BlocksChecked counts the blocks checked.
        /// </summary>
        [ThreadStatic] internal static bool CheckBlocksForTests;
        [ThreadStatic] internal static int BlocksChecked;
        static void check_blocks(List<HashSet<Vector3i>> blocks, List<bool> alive, List<List<Vector3i>> clusters,
            Dictionary<Vector3i, int> refusedCells, HashSet<(Vector3i, int)> tested, CertificateGrid grid, int sz)
        {
            var owner = new Dictionary<Vector3i, int>();
            for (int bk = 0; bk < blocks.Count; ++bk) {
                if (!alive[bk]) continue;
                BlocksChecked++;
                foreach (Vector3i c in blocks[bk]) {
                    if (owner.ContainsKey(c)) throw new InvalidOperationException("blocks overlap at " + c);
                    owner[c] = bk;
                    // a cell the stage-1 tests did not see is met by neither L nor the contour
                    if (!refusedCells.ContainsKey(c) && !tested.Contains((sz * c, sz)) && !uniform_signs(grid, sz * c, sz))
                        throw new InvalidOperationException("an untested cell with a sign change in a block at " + c);
                }
                foreach (Vector3i c in blocks[bk])
                    for (int a = 0; a < 3; ++a)
                        for (int sgn = -1; sgn <= 1; sgn += 2) {
                            Vector3i nb = c; nb[a] += sgn;
                            if (!blocks[bk].Contains(nb) && refusedCells.ContainsKey(c) && refusedCells.ContainsKey(nb))
                                throw new InvalidOperationException("refused cells on both sides of a face on a block at " + c);
                        }
            }
            foreach (var cl in clusters) {
                int b0;
                bool any = owner.TryGetValue(cl[0], out b0);
                foreach (Vector3i c in cl) {
                    int b;
                    bool has = owner.TryGetValue(c, out b);
                    if (has != any || (has && b != b0)) throw new InvalidOperationException("a cluster split by the blocks at " + c);
                }
            }
        }

        static bool uniform_signs(CertificateGrid grid, Vector3i min, int sz)
        {
            bool s0 = grid.NodeInside(min);
            for (int o = 1; o < 8; ++o)
                if (grid.NodeInside(min + sz * new Vector3i(o & 1, (o >> 1) & 1, (o >> 2) & 1)) != s0) return false;
            return true;
        }

        // a cost cap: a grown block holds at most this many cells (the largest grown block of the stage-1 set at / 64 and
        // / 128 has 3051)
        const int MaxGrownBlockCells = 4096;

        // one block (lattice keys of cells of size sz): -1 certified, else why not (0 a mesh-side refusal in it, 1 a
        // refinement transition in it or next to it, 2 not a ball, 3 the level-set count, 4 the contour count)
        int try_block(DualContouring dc, ContouringTopologyCertificate cert, CertificateGrid grid, HashSet<Vector3i> keys, int sz,
            int B, HashSet<(Vector3i, int)> meshSide)
        {
            var cluster = new List<Vector3i>(keys);
            cluster.Sort((a, b) => a.z != b.z ? a.z.CompareTo(b.z) : a.y != b.y ? a.y.CompareTo(b.y) : a.x.CompareTo(b.x));
            if (!block_candidate(dc.IsRefinedCell, cluster, sz, B, meshSide)) {
                foreach (Vector3i c in cluster) if (meshSide.Contains((sz * c, sz))) return 0;
                return 1;
            }
            if (!ContouringTopologyCertificate.IsBall(keys)) return 2;
            var mins = new List<Vector3i>(cluster.Count);
            foreach (Vector3i c in cluster) mins.Add(sz * c);
            CertificateBlocksTried++;
            if (!cert.Block(mins, sz)) return 3;
            if (!ContouringTopologyCertificate.ContourBlock(grid, mins, sz)) return 4;
            return -1;
        }

        /// <summary>
        /// (tests) compare, for every cell of one size with no refinement transition next to it, the patches the block test
        /// reads from the pattern (ContouringTopologyCertificate.CellPatchCount) with the cell vertices DualContouring made;
        /// a difference throws. PatchCellsChecked / AmbiguousCellsChecked count the cells compared.
        /// </summary>
        [ThreadStatic] internal static bool CheckPatchesForTests;
        [ThreadStatic] internal static int PatchCellsChecked, AmbiguousCellsChecked, CoarsePatchCellsChecked;
        static void check_patches(DualContouring dc, CertificateGrid grid)
        {
            int B = grid.BinSize;
            var none = new HashSet<(Vector3i, int)>();
            foreach (var kv in dc.CellVertexCountsForTests()) {
                Vector3i min = kv.Key.Item1; int sz = kv.Key.Item2;
                // (the cells a block may hold: one size, no refinement transition in or next to them)
                var key = new List<Vector3i> { new Vector3i(fdiv(min.x, sz), fdiv(min.y, sz), fdiv(min.z, sz)) };
                if (!block_candidate(dc.IsRefinedCell, key, sz, B, none)) continue;
                bool ambiguous;
                int p = ContouringTopologyCertificate.CellPatchCount(grid, min, sz, out ambiguous);
                if (p != kv.Value) throw new InvalidOperationException("patches " + p + " != cell vertices " + kv.Value + " at " + min);
                PatchCellsChecked++;
                if (B > 1) CoarsePatchCellsChecked++;
                if (ambiguous) AmbiguousCellsChecked++;
            }
        }

        static int fdiv(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }

        // the cluster (lattice keys of cells of size sz) and its neighbours lie on one lattice of that size, and no cell of it
        // is refused by the mesh side
        internal static bool block_candidate(Func<Vector3i, bool> isRefinedBin, List<Vector3i> cluster, int sz, int B,
            HashSet<(Vector3i, int)> meshSide)
        {
            foreach (Vector3i c in cluster) {
                if (meshSide.Contains((sz * c, sz))) return false;
                if (B == 1) continue;
                for (int dz = -1; dz <= 1; ++dz) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                    Vector3i m = sz * new Vector3i(c.x + dx, c.y + dy, c.z + dz);
                    Vector3i bin = new Vector3i(fdiv(m.x, B), fdiv(m.y, B), fdiv(m.z, B));
                    bool refinedBin = isRefinedBin(bin);
                    if (sz == B ? refinedBin : !refinedBin) return false;
                    if (sz != B && sz != 1) return false;
                }
            }
            return true;
        }

        // FixableEdges, MinFixableFound and HiddenSamples from the hidden edges of the last crossing search;
        // returns the fixable ones
        List<DualContouring.HiddenEdge> classify_hidden(DualContouring dc)
        {
            var fixableList = new List<DualContouring.HiddenEdge>();
            double minFixable = double.MaxValue;
            HiddenSamples = new List<KeyValuePair<Vector3d, double>>();
            foreach (DualContouring.HiddenEdge he in dc.HiddenEdges) {
                KeyValuePair<Vector3d, double> layer;
                if (hiddenLayers.TryGetValue(new EdgePoints(he.A, he.B), out layer) == false)
                    continue;
                double width = layer.Value;
                if (width >= MinFixableWidth) {
                    fixableList.Add(he);
                    minFixable = Math.Min(minFixable, width);
                }
                if (HiddenSamples.Count < 10000)
                    HiddenSamples.Add(layer);
            }
            FixableEdges = fixableList.Count;
            MinFixableFound = minFixable;
            return fixableList;
        }

        void add_phase(string name, long ms)
        {
            long cur;
            PhaseMilliseconds[name] = PhaseMilliseconds.TryGetValue(name, out cur) ? cur + ms : ms;
        }

        /// <summary> refine only the regions around hidden gaps / walls (see ContourRefined); false: halve the cell size globally </summary>
        public bool LocalRefinement = true;
        /// <summary> local refinement: cells refined beyond the 4 cells around each hidden gap / wall edge </summary>
        public int RefineMargin = 1;
        /// <summary>
        /// local refinement: at most this many times the refined region is grown where the fine signs on its
        /// border had to be imposed (the coarse cells there miss part of a gap or wall, eg one that crosses a
        /// sign-changing grid edge)
        /// </summary>
        public int MaxGrowRounds = 2;
        /// <summary>
        /// local refinement: if the refined region would contain more than this fraction of the cells the
        /// surface passes through, the whole grid is refined instead (cheaper then)
        /// </summary>
        public double MaxLocalFraction = 0.5;
        /// <summary>
        /// (opt-in prototype, #2429) When true, local refinement keeps refining locally above MaxLocalFraction
        /// instead of falling back to the global grid (cell arithmetic: Schaefer, Ju &amp; Warren 2007; Ju &amp; Udeshi 2006).
        /// Default false (unchanged).
        /// </summary>
        public bool KeepLocalAboveMaxFraction = DefaultKeepLocalAboveMaxFraction;
        /// <summary>
        /// (opt-in prototype, #2429) When true, refinement steps one octree level at a time (k = 1) instead of
        /// jumping directly to the level implied by the narrowest hidden edge. Default false (unchanged).
        /// </summary>
        public bool StepOneLevelAtATime = DefaultStepOneLevelAtATime;
        /// <summary> (opt-in prototype, #2429) Thread-local default for KeepLocalAboveMaxFraction (benchmarks/tests). </summary>
        [ThreadStatic]
        internal static bool DefaultKeepLocalAboveMaxFraction;
        /// <summary>
        /// (#2429, #2546) When true (default, owner OK 2026-12-11), if the initial local refinement fits within MaxLocalFraction and a grow
        /// round pushes it above MaxLocalFraction, keep the local result (and any subsequent non-manifold
        /// rounds) instead of discarding it and rebuilding globally. A subsequent new refinement level above
        /// MaxLocalFraction still falls back globally to avoid an 8x fine rebuild. Set false on an instance or via
        /// <see cref="DefaultKeepLocalAfterGrow"/> (tests/benchmarks only) to restore the global fallback.
        /// </summary>
        internal bool KeepLocalAfterGrow = DefaultKeepLocalAfterGrow;

        [ThreadStatic]
        static bool disableKeepLocalAfterGrow;

        /// <summary>
        /// (#2429, #2546) Thread-local default for KeepLocalAfterGrow (default true; tests and benchmarks only).
        /// Set false on the current thread to restore the global-fallback path on grow-round overflow; this opt-out
        /// is per thread and is not passed on to worker threads (no worker thread reads it — WindingContouring reads the
        /// instance field initialized on the calling thread).
        /// </summary>
        internal static bool DefaultKeepLocalAfterGrow {
            get { return !disableKeepLocalAfterGrow; }
            set { disableKeepLocalAfterGrow = !value; }
        }
        /// <summary> (opt-in prototype, #2429) Thread-local default for StepOneLevelAtATime (benchmarks/tests). </summary>
        [ThreadStatic]
        internal static bool DefaultStepOneLevelAtATime;
        /// <summary> Diagnostics of the last ContourRefined run on the current thread (benchmarks/tests). </summary>
        [ThreadStatic]
        internal static RefinementStats LastRefinementStats;

        internal sealed class RefinementStats
        {
            public bool UsedGlobalFallback;
            public bool KeptLocalAfterGrow;
            public int CoarseSurfaceCells;
            public int InitialRegionSurfaceCells;
            public int FinalRegionSurfaceCells;
            public int FinalRefinedCells;
            public int RefineFactor = 1;
            public int CoarseDepth;
            public int FinalDepth;
            public int RefineSteps;
            public int GrowRounds;
            public int RawContourTriangles;
            public int TransitionErrors;
            public int NonManifoldTriangles;
            public Dictionary<string, long> PhaseMilliseconds = new Dictionary<string, long>();
            public double InitialLocalFraction => CoarseSurfaceCells > 0 ? (double)InitialRegionSurfaceCells / CoarseSurfaceCells : 0.0;
            public double FinalLocalFraction => CoarseSurfaceCells > 0 ? (double)FinalRegionSurfaceCells / CoarseSurfaceCells : 0.0;
        }

        /// <summary> local refinement: coarse cells refined by the last ContourRefined, and by which factor </summary>
        public int RefinedCells, RefineFactor = 1;
        /// <summary>
        /// local refinement: at most this many times the cells around polygons that dual contouring left out
        /// (non-manifold edges that no face vertex avoided, see DualContouring.NonManifoldCells) are refined and contoured again
        /// </summary>
        public int MaxNonManifoldRounds = 2;
        /// <summary> local refinement: how often the last ContourRefined refined for non-manifold edges </summary>
        public int NonManifoldRefinements;
        /// <summary> local refinement: fine crossings not assigned to a coarse patch (see DualContouring.TransitionErrors) </summary>
        public int TransitionErrors;
        int lastOctreeDepth;

        /// <summary>
        /// ContourAdaptive, refined for hidden gaps and walls (gaps or material thinner than a cell, which the
        /// node signs cannot see: the surfaces on both sides cut through each other, or thin walls vanish or
        /// break up). Dual contouring needs about two cells across a gap or wall, so the cell size is halved
        /// directly as often as the narrowest one needs for that (measured perpendicular to its surfaces),
        /// then checked again. Only gaps and walls the levels left can resolve count (at least
        /// cellSize / 2^maxLevels wide): narrower ones (eg nearly touching layers of open meshes) are not
        /// worth the work. Refinement is done for at least minEdges such edges; fewer are only reported in
        /// HiddenGapEdges / HiddenWallEdges. At most maxLevels halvings; cellSize returns the finest size used.
        ///
        /// With LocalRefinement, only the cells around the hidden gap / wall edges (RefineMargin more in each
        /// direction) are refined, the rest stays at the original cell size (see DualContouring.SetRefinement
        /// for the transition between them); the work for the refinement grows with the area of the refined
        /// regions only. Otherwise the cell size is halved everywhere, each level costs about 4x.
        /// </summary>
        public DMesh3 ContourRefined(ref double cellSize, int maxLevels, int minEdges = 1)
        {
            MinFixableWidth = cellSize / Math.Pow(2, maxLevels);
            SelfIntersectionFree = false;
            clear_certificate();
            GapEdgesPerLevel.Clear();
            PhaseMilliseconds.Clear();
            RefinedCells = 0; RefineFactor = 1; NonManifoldRefinements = 0;
            TransitionErrors = 0; NonManifoldTriangles = 0; lastOctreeDepth = 0;
            int evaluations = 0;
            long nodes = 0;
            var stats = new RefinementStats();
            LastRefinementStats = stats;
            bool hasCoarse = false;
            int coarseGapEdges = 0, coarseFixableEdges = 0;
            double coarseMinFixableFound = double.MaxValue;
            if (LocalRefinement) {
                bool tooLarge;
                DMesh3 local = contour_local(ref cellSize, maxLevels, minEdges, stats, out tooLarge,
                    out coarseGapEdges, out coarseFixableEdges, out coarseMinFixableFound);
                if (tooLarge == false) {
                    if (local == null)
                        LastRefinementStats = null;
                    return local;
                }
                // refining most of the surface: global refinement is cheaper (and needs no transitions);
                // keep the coarse hidden-edge scan so we jump directly to the refined level instead of repeating coarse
                hasCoarse = true;
                stats.UsedGlobalFallback = true;
                evaluations = WindingEvaluations;
                nodes = WindingNodes;
                GapEdgesPerLevel.Clear();
                RefinedCells = 0; RefineFactor = 1;
            }

            DMesh3 contour = null;
            int used = 0;
            int globalSteps = 0;
            if (hasCoarse) {
                GapEdgesPerLevel.Add(coarseGapEdges);
                FixableEdges = coarseFixableEdges;
                MinFixableFound = coarseMinFixableFound;
                bool jumped = false;
                if (FixableEdges >= Math.Max(1, minEdges) && used < maxLevels) {
                    int need = MathUtil.CeilLog2Saturating(2 * cellSize / MinFixableFound);
                    int k = StepOneLevelAtATime ? 1 : Math.Max(1, Math.Min(need, maxLevels - used));
                    double next = cellSize / Math.Pow(2, k);
                    if (WindingNumberOctree.RequiredDepth(WindingNumberOctree.Bounds(Meshes), next) <= WindingNumberOctree.MaxSupportedDepth) {
                        jumped = true;
                        cellSize = next;
                        used += k;
                        globalSteps++;
                        contour = contour_adaptive(cellSize, !SkipFinalGapCheck || used < maxLevels);
                        evaluations += WindingEvaluations;
                        nodes += WindingNodes;
                        GapEdgesPerLevel.Add(HiddenGapEdges + HiddenWallEdges);
                        if (contour != null)
                            stats.FinalDepth = lastOctreeDepth;
                    }
                }
                if (!jumped && !CancelF()) {
                    // defensive fallback if RequiredDepth(next) exceeded MaxSupportedDepth; no further refinement can follow
                    contour = contour_adaptive(cellSize, !SkipFinalGapCheck);
                    evaluations += WindingEvaluations;
                    nodes += WindingNodes;
                    GapEdgesPerLevel[0] = HiddenGapEdges + HiddenWallEdges;
                    if (contour != null)
                        stats.FinalDepth = lastOctreeDepth;
                }
            } else {
                contour = contour_adaptive(cellSize, !SkipFinalGapCheck || used < maxLevels);
                evaluations += WindingEvaluations;
                nodes += WindingNodes;
                GapEdgesPerLevel.Add(HiddenGapEdges + HiddenWallEdges);
                if (contour != null) {
                    if (stats.CoarseDepth == 0) stats.CoarseDepth = lastOctreeDepth;
                    stats.FinalDepth = lastOctreeDepth;
                }
            }
            while (contour != null && FixableEdges >= Math.Max(1, minEdges) && used < maxLevels) {
                int need = MathUtil.CeilLog2Saturating(2 * cellSize / MinFixableFound);
                int k = StepOneLevelAtATime ? 1 : Math.Max(1, Math.Min(need, maxLevels - used));
                double next = cellSize / Math.Pow(2, k);
                if (WindingNumberOctree.RequiredDepth(WindingNumberOctree.Bounds(Meshes), next) > WindingNumberOctree.MaxSupportedDepth)
                    break;
                cellSize = next;
                used += k;
                globalSteps++;
                contour = contour_adaptive(cellSize, !SkipFinalGapCheck || used < maxLevels);
                evaluations += WindingEvaluations;
                nodes += WindingNodes;
                GapEdgesPerLevel.Add(HiddenGapEdges + HiddenWallEdges);
                if (contour != null)
                    stats.FinalDepth = lastOctreeDepth;
            }
            WindingEvaluations = evaluations;
            WindingNodes = nodes;
            if (contour == null) {
                LastRefinementStats = null;
                return null;
            }
            stats.RefineFactor = used < 31 ? (1 << used) : int.MaxValue;
            stats.RefineSteps = globalSteps;
            stats.RawContourTriangles = contour.TriangleCount;
            stats.TransitionErrors = TransitionErrors;
            stats.NonManifoldTriangles = NonManifoldTriangles;
            stats.PhaseMilliseconds = new Dictionary<string, long>(PhaseMilliseconds);
            return contour;
        }

        DMesh3 contour_local(ref double cellSize, int maxLevels, int minEdges, RefinementStats stats, out bool tooLarge,
            out int coarseGapEdges, out int coarseFixableEdges, out double coarseMinFixableFound)
        {
            tooLarge = false;
            coarseGapEdges = 0;
            coarseFixableEdges = 0;
            coarseMinFixableFound = double.MaxValue;
            hiddenLayers.Clear();
            double coarse = cellSize;
            WindingNumberOctree octree = build_octree(coarse);
            if (octree == null)
                return null;
            stats.CoarseDepth = octree.MaxDepth;
            stats.FinalDepth = octree.MaxDepth;
            stats.CoarseSurfaceCells = octree.SurfaceCells.Count;
            DualContouring dc = make_dual_contouring(octree, !SkipFinalGapCheck || maxLevels > 0);
            dc.FindCrossings();
            if (CancelF())
                return null;
            List<DualContouring.HiddenEdge> fixableList = classify_hidden(dc);
            coarseGapEdges = dc.HiddenGapEdges + dc.HiddenWallEdges;
            coarseFixableEdges = FixableEdges;
            coarseMinFixableFound = MinFixableFound;
            GapEdgesPerLevel.Add(coarseGapEdges);

            AxisAlignedBox3d meshBounds = WindingNumberOctree.Bounds(Meshes);
            var fineOctrees = new List<WindingNumberOctree>();
            WindingNumberOctree fine = null;
            HashSet<Vector3i> region = new HashSet<Vector3i>();
            int used = 0, log2F = 0, growRounds = 0;
            bool recordedInitial = false, keptAfterGrow = false;
            var timer = new System.Diagnostics.Stopwatch();
            while (true) {
                bool newLevel = false;
                if (fixableList.Count >= Math.Max(1, minEdges) && used < maxLevels) {
                    // refine (further) around the fixable hidden edges, as far as the narrowest one needs
                    double cur = coarse / (1 << log2F);
                    int need = MathUtil.CeilLog2Saturating(2 * cur / MinFixableFound);
                    int k = StepOneLevelAtATime ? 1 : Math.Max(1, Math.Min(need, maxLevels - used));
                    if (octree.MaxDepth + log2F + k > WindingNumberOctree.MaxSupportedDepth)
                        break;
                    // (the finer grid must be representable too: its nodes must be separate doubles)
                    if (WindingNumberOctree.RequiredDepth(meshBounds, coarse / (double)(1L << (log2F + k))) == int.MaxValue)
                        break;
                    log2F += k;
                    used += k;
                    newLevel = true;
                    stats.RefineSteps++;
                    foreach (DualContouring.HiddenEdge he in fixableList)
                        add_to_region(region, octree, he.A, he.B);
                } else if (log2F > 0 && dc.ImposedCells.Count > 0 && growRounds < MaxGrowRounds) {
                    // the coarse grid misses something at the border of the refined region (the fine signs
                    // there had to be imposed): refine there too
                    growRounds++;
                    foreach (Vector3i c in dc.ImposedCells)
                        add_to_region(region, octree, c);
                } else
                    break;
                int inRegion = 0;
                foreach (Vector3i c in octree.SurfaceCells)
                    if (region.Contains(c)) inRegion++;
                if (!recordedInitial) {
                    stats.InitialRegionSurfaceCells = inRegion;
                    recordedInitial = true;
                }
                stats.FinalRegionSurfaceCells = inRegion;
                if (!KeepLocalAboveMaxFraction && inRegion > MaxLocalFraction * octree.SurfaceCells.Count) {
                    if (KeepLocalAfterGrow && !newLevel) {
                        keptAfterGrow = true;
                        stats.KeptLocalAfterGrow = true;
                    } else {
                        tooLarge = true;
                        stats.KeptLocalAfterGrow = false;
                        stats.GrowRounds = growRounds;
                        foreach (var kv in dc.PhaseMilliseconds)
                            add_phase(kv.Key, kv.Value);
                        WindingEvaluations = octree.WindingEvaluations;
                        WindingNodes = octree.NodeCount;
                        foreach (WindingNumberOctree fo in fineOctrees) {
                            WindingEvaluations += fo.WindingEvaluations;
                            WindingNodes += fo.NodeCount;
                        }
                        return null;
                    }
                }
                int F = 1 << log2F;
                timer.Restart();
                if (newLevel) {
                    fine = new WindingNumberOctree(Meshes, Spatials, CombineF) { WindingIso = Iso, UseExactWinding = UseExactWinding, CancelF = CancelF };
                    fineOctrees.Add(fine);
                    OctreesForTests?.Add(fine);
                }
                fine.RegionF = region_filter(region, F);
                fine.BuildOnGrid(octree.Origin, coarse / F, octree.MaxDepth + log2F);    // keeps the node values of the same grid
                add_phase("octree.fine", timer.ElapsedMilliseconds);
                if (CancelF())
                    return null;
                dc.SetRefinement(F, region, fine.SurfaceCells, fine.NodeValue);
                dc.UnpropagatedFineNodeValueF = fine.UnpropagatedNodeValue;
                if (SkipFinalGapCheck && used >= maxLevels) {
                    dc.HiddenGapF = null;
                    dc.HiddenWallF = null;
                }
                dc.FindCrossings();
                if (CancelF())
                    return null;
                fixableList = classify_hidden(dc);
                if (newLevel)
                    GapEdgesPerLevel.Add(dc.HiddenGapEdges + dc.HiddenWallEdges);
                else
                    GapEdgesPerLevel[GapEdgesPerLevel.Count - 1] = dc.HiddenGapEdges + dc.HiddenWallEdges;
            }
            dc.Generate();
            int refined = region.Count;      // (of the contour in dc: a round given up below has grown the region, not the contour)
            // polygons left out for non-manifold edges: refine around them (one level more if nothing is
            // refined yet, else grow the refined region) and contour again
            for (int round = 0; round < MaxNonManifoldRounds && dc.NonManifoldCells.Count > 0 && CancelF() == false; ++round) {
                bool newLevel = log2F == 0;
                if (newLevel && (used >= maxLevels || octree.MaxDepth + 1 > WindingNumberOctree.MaxSupportedDepth))
                    break;
                int before = region.Count;
                foreach (Vector3i c in dc.NonManifoldCells)
                    add_to_region(region, octree, c);
                if (region.Count == before)
                    break;
                int inRegion = 0;
                foreach (Vector3i c in octree.SurfaceCells)
                    if (region.Contains(c)) inRegion++;
                if (!KeepLocalAboveMaxFraction && !keptAfterGrow && inRegion > MaxLocalFraction * octree.SurfaceCells.Count)
                    break;
                stats.FinalRegionSurfaceCells = inRegion;
                if (newLevel) log2F = 1;
                refined = region.Count;
                int F = 1 << log2F;
                timer.Restart();
                if (newLevel) {
                    fine = new WindingNumberOctree(Meshes, Spatials, CombineF) { WindingIso = Iso, UseExactWinding = UseExactWinding, CancelF = CancelF };
                    fineOctrees.Add(fine);
                    OctreesForTests?.Add(fine);
                }
                fine.RegionF = region_filter(region, F);
                fine.BuildOnGrid(octree.Origin, coarse / F, octree.MaxDepth + log2F);
                add_phase("octree.fine", timer.ElapsedMilliseconds);
                if (CancelF())
                    return null;
                dc.SetRefinement(F, region, fine.SurfaceCells, fine.NodeValue);
                dc.UnpropagatedFineNodeValueF = fine.UnpropagatedNodeValue;
                if (SkipFinalGapCheck) {
                    // gap refinement has already exited above; callers that set SkipFinalGapCheck do not read hidden edges
                    dc.HiddenGapF = null;
                    dc.HiddenWallF = null;
                }
                dc.Generate();
                NonManifoldRefinements++;
            }
            foreach (var kv in dc.PhaseMilliseconds)
                add_phase(kv.Key, kv.Value);
            WindingEvaluations = octree.WindingEvaluations;
            WindingNodes = octree.NodeCount;
            foreach (WindingNumberOctree fo in fineOctrees) {
                WindingEvaluations += fo.WindingEvaluations;
                WindingNodes += fo.NodeCount;
            }
            RefinedCells = refined;
            RefineFactor = 1 << log2F;
            cellSize = coarse / RefineFactor;
            DMesh3 result = finish(dc);
            stats.FinalRefinedCells = RefinedCells;
            stats.RefineFactor = RefineFactor;
            stats.FinalDepth = octree.MaxDepth + log2F;
            stats.GrowRounds = growRounds;
            stats.RawContourTriangles = result?.TriangleCount ?? 0;
            stats.TransitionErrors = TransitionErrors;
            stats.NonManifoldTriangles = NonManifoldTriangles;
            stats.PhaseMilliseconds = new Dictionary<string, long>(PhaseMilliseconds);
            return result;
        }

        // the coarse cells around a hidden edge or face diagonal a-b (on a coarse edge: the 4 cells around it),
        // plus RefineMargin
        void add_to_region(HashSet<Vector3i> region, WindingNumberOctree octree, Vector3d a, Vector3d b)
        {
            Vector3d g = (0.5 * (a + b) - octree.Origin) / octree.LeafCellSize;
            Vector3d lo = Vector3d.Zero, hi = Vector3d.Zero;
            for (int d = 0; d < 3; ++d) {
                lo[d] = Math.Floor(g[d] - 0.25) - RefineMargin;
                hi[d] = Math.Floor(g[d] + 0.25) + RefineMargin;
            }
            add_region_box(region, lo, hi);
        }

        // a coarse cell plus RefineMargin
        void add_to_region(HashSet<Vector3i> region, WindingNumberOctree octree, Vector3i cell)
        {
            Vector3d center = new Vector3d(cell.x, cell.y, cell.z);
            add_region_box(region, center - RefineMargin, center + RefineMargin);
        }

        static void add_region_box(HashSet<Vector3i> region, Vector3d lo, Vector3d hi)
        {
            for (int d = 0; d < 3; ++d) {
                lo[d] = Math.Max(lo[d], int.MinValue);
                hi[d] = Math.Min(hi[d], int.MaxValue);
                if (!(lo[d] <= hi[d]))
                    return;
            }
            // The inclusive upper endpoint can be int.MaxValue; the loop counter must not wrap.
            for (long z = MathUtil.ToLongSaturating(lo.z); z <= MathUtil.ToLongSaturating(hi.z); ++z)
                for (long y = MathUtil.ToLongSaturating(lo.y); y <= MathUtil.ToLongSaturating(hi.y); ++y)
                    for (long x = MathUtil.ToLongSaturating(lo.x); x <= MathUtil.ToLongSaturating(hi.x); ++x)
                        region.Add(new Vector3i((int)x, (int)y, (int)z));
        }

        // octree cells (fine leaf coordinates, power-of-two sizes at aligned positions) that overlap the region
        // (coarse cells of F fine cells each)
        static Func<Vector3i, int, bool> region_filter(HashSet<Vector3i> region, int F)
        {
            var ancestors = new HashSet<long>(EdgeKeyComparer.Instance);
            foreach (Vector3i c in region) {
                if (c.x < 0 || c.y < 0 || c.z < 0)
                    continue;       // the octree has no cells there
                Vector3i m = F * c;
                for (int s = F, level = 0; s <= (1 << 21); s *= 2, level++)
                    if (ancestors.Add(ancestor_key(level, m / s)) == false)
                        break;
            }
            return (min, size) => {
                if (size >= F) {
                    int level = 0;
                    while ((F << level) < size) level++;
                    return ancestors.Contains(ancestor_key(level, min / size));
                }
                return region.Contains(min / F);
            };
        }
        static long ancestor_key(int level, Vector3i a)
        {
            return ((long)level << 60) | ((long)a.x << 40) | ((long)a.y << 20) | (long)a.z;
        }

        // end points of a grid edge, as passed to HiddenGap / HiddenWall
        struct EdgePoints : IEquatable<EdgePoints>
        {
            public Vector3d A, B;
            public EdgePoints(Vector3d a, Vector3d b) { A = a; B = b; }
            public bool Equals(EdgePoints o) { return A == o.A && B == o.B; }
            public override bool Equals(object o) { return o is EdgePoints && Equals((EdgePoints)o); }
            public override int GetHashCode() { unchecked { return A.GetHashCode() * 31 + B.GetHashCode(); } }
        }
        // (the middle of the gap or wall on the edge, and its width)
        System.Collections.Concurrent.ConcurrentDictionary<EdgePoints, KeyValuePair<Vector3d, double>> hiddenLayers = new System.Collections.Concurrent.ConcurrentDictionary<EdgePoints, KeyValuePair<Vector3d, double>>();


        // field gradient fallback for dual contouring where no Hermite data is found
        class FieldImplicit : ImplicitFunction3d
        {
            public WindingContouring Owner;
            public double Value(ref Vector3d pt) { return Owner.Field(pt); }
        }


        /// <summary>
        /// Hermite data for the grid edge a (inside) -> b (outside): preferably where the edge hits an input
        /// mesh (exact point on the edge), otherwise the nearest input point to the interpolated crossing p.
        /// Only surfaces where the field actually crosses the iso-value count, so interior shells (and, for
        /// booleans, the parts of one input inside the other) are ignored.
        /// </summary>
        public bool Hermite(double cellSize, Vector3d a, Vector3d b, Vector3d p, out Vector3d point, out Vector3d normal)
        {
            return HermiteLazy(cellSize, a, b, () => p, out point, out normal);
        }

        internal bool HermiteLazy(double cellSize, Vector3d a, Vector3d b, Func<Vector3d> crossingF, out Vector3d point, out Vector3d normal)
        {
            point = Vector3d.Zero; normal = Vector3d.Zero;
            Vector3d origin, dir;
            List<Hit> hits = collect_hits(cellSize, a, b, 0.01 * cellSize, out origin, out dir);

            // With a single surface on the edge, that surface is the boundary. With several, find where the
            // field crosses the iso-value between them and use the transition closest to p.
            int best = -1;
            Vector3d p = Vector3d.Zero;
            bool haveP = false;
            if (hits.Count == 1) {
                best = 0;
            } else if (hits.Count > 1) {
                p = crossingF();
                haveP = true;
                bool insideBefore = true;
                double bestDist = double.MaxValue;
                double tp = (p - origin).Dot(dir);
                for (int i = 0; i < hits.Count; ++i) {
                    bool insideAfter = (i == hits.Count - 1) ? false
                        : inside(origin + 0.5 * (hits[i].T + hits[i + 1].T) * dir);
                    if (insideBefore != insideAfter) {
                        double d = Math.Abs(hits[i].T - tp);
                        if (d < bestDist) { bestDist = d; best = i; }
                    }
                    insideBefore = insideAfter;
                }
            }
            if (best >= 0) {
                Vector3d n = Meshes[hits[best].Mesh].GetTriNormal(hits[best].Tri);
                if (n.LengthSquared > 0.5) {
                    point = origin + hits[best].T * dir; normal = n;
                    return true;
                }
            }

            if (!haveP)
                p = crossingF();
            point = p;
            // fallback: nearest input point
            double bestDistSqr = double.MaxValue;
            for (int mi = 0; mi < Meshes.Length; ++mi) {
                double distSqr;
                int tid = Spatials[mi].FindNearestTriangle(p, out distSqr, 1.5 * cellSize);
                if (tid == DMesh3.InvalidID || distSqr >= bestDistSqr)
                    continue;
                DistPoint3Triangle3 dist = MeshQueries.TriangleDistance(Meshes[mi], tid, p);
                Vector3d tn = Meshes[mi].GetTriNormal(tid);
                if (tn.LengthSquared < 0.5 || is_boundary(dist.TriangleClosest, tn, cellSize) == false)
                    continue;
                bestDistSqr = distSqr;
                point = dist.TriangleClosest; normal = tn;
            }
            return bestDistSqr < double.MaxValue;
        }

        // input surfaces along the segment a-b (extended by margin at both ends), from all meshes, sorted by T
        List<Hit> collect_hits(double cellSize, Vector3d a, Vector3d b, double margin, out Vector3d origin, out Vector3d dir)
        {
            // the direction from the largest component down: a.Distance(b) squares the components (zero below 1e-162, infinity above
            // 1e154), and an edge of two grid nodes that coincide has none; then there is nothing to hit
            Vector3d d = b - a;
            double m = Math.Max(Math.Abs(d.x), Math.Max(Math.Abs(d.y), Math.Abs(d.z)));
            if (!(m > 0) || double.IsInfinity(m)) {
                origin = a; dir = Vector3d.AxisX;
                return new List<Hit>();
            }
            Vector3d u = d / m;
            double ul = Math.Sqrt(u.LengthSquared);
            dir = u / ul;
            double len = m * ul;
            origin = a - margin * dir;
            double maxT = len + 2 * margin;
            List<Hit> hits = new List<Hit>();
            for (int mi = 0; mi < Meshes.Length && hits.Count < MaxEdgeHits; ++mi) {
                Ray3d ray = new Ray3d(origin, dir);
                double t0 = 0;
                while (hits.Count < MaxEdgeHits) {
                    int hit = Spatials[mi].FindNearestHitTriangle(ray, maxT - t0);
                    if (hit == DMesh3.InvalidID)
                        break;
                    IntrRay3Triangle3 intr = MeshQueries.TriangleIntersection(Meshes[mi], hit, ray);
                    if (intr.Find() == false)
                        break;
                    hits.Add(new Hit() { Mesh = mi, Tri = hit, T = t0 + intr.RayParameter });
                    double advance = intr.RayParameter + 1e-6 * cellSize;
                    t0 += advance;
                    ray = new Ray3d(ray.PointAt(advance), dir);
                }
            }
            hits.Sort((x, y) => x.T.CompareTo(y.T));
            return hits;
        }

        /// <summary>
        /// For a grid edge with both ends inside: true if the field drops below the iso-value between two
        /// roughly parallel input surfaces on the edge, ie the edge crosses a gap the node signs cannot see.
        /// Not counted: surfaces at a steeper angle, and the apex of a wedge where the surfaces actually meet
        /// (eg where the two inputs of a union meet at a small angle): near its apex a wedge is narrower than
        /// a cell at any cell size, so refining would not remove it, and dual contouring handles the crease.
        /// </summary>
        public bool HiddenGap(double cellSize, Vector3d a, Vector3d b)
        {
            return hidden_layer(cellSize, a, b, false);
        }

        /// <summary>
        /// For a grid edge with both ends outside: true if the field rises above the iso-value between two
        /// roughly parallel input surfaces on the edge, ie the edge crosses material thinner than a cell
        /// (sharp edges where the surfaces meet are not counted, as for HiddenGap).
        /// </summary>
        public bool HiddenWall(double cellSize, Vector3d a, Vector3d b)
        {
            return hidden_layer(cellSize, a, b, true);
        }

        bool hidden_layer(double cellSize, Vector3d a, Vector3d b, bool wall)
        {
            Vector3d origin, dir;
            List<Hit> hits = collect_hits(cellSize, a, b, 0, out origin, out dir);
            for (int i = 0; i + 1 < hits.Count; ++i) {
                if (hits[i + 1].T - hits[i].T < 1e-6 * cellSize)
                    continue;
                Vector3d n0 = Meshes[hits[i].Mesh].GetTriNormal(hits[i].Tri), n1 = Meshes[hits[i + 1].Mesh].GetTriNormal(hits[i + 1].Tri);
                if (Math.Abs(n0.Dot(n1)) < GapParallelCos)
                    continue;
                Vector3d p0 = origin + hits[i].T * dir, p1 = origin + hits[i + 1].T * dir, m = 0.5 * (p0 + p1);
                if (inside(m) != wall)
                    continue;
                if (surfaces_meet(hits[i].Mesh, p0, n0, hits[i + 1].Mesh, p1, n1, m, cellSize))
                    continue;
                // width perpendicular to the surfaces (the edge can cross them obliquely)
                double width = (hits[i + 1].T - hits[i].T) * 0.5 * (Math.Abs(dir.Dot(n0)) + Math.Abs(dir.Dot(n1)));
                hiddenLayers[new EdgePoints(a, b)] = new KeyValuePair<Vector3d, double>(m, width);
                return true;
            }
            return false;
        }
        const double GapParallelCos = 0.5;     // surfaces within 60 degrees of parallel

        // Do the surfaces through p0 and p1 meet near m (a wedge or sharp edge, not a gap or wall)? The
        // point of the line where their tangent planes meet that is closest to m must lie on both input
        // surfaces (up to the planes' deviation from curved surfaces, relative to its distance).
        bool surfaces_meet(int mesh0, Vector3d p0, Vector3d n0, int mesh1, Vector3d p1, Vector3d n1, Vector3d m, double cellSize)
        {
            Vector3d d = n0.Cross(n1);
            double dd = d.LengthSquared;
            if (dd < 1e-12)
                return false;       // parallel: they do not meet
            // a point on both planes: x = (h0 (n1 x d) + h1 (d x n0)) / |d|^2, with h = n . p
            double h0 = n0.Dot(p0), h1 = n1.Dot(p1);
            Vector3d x = (h0 * n1.Cross(d) + h1 * d.Cross(n0)) / dd;
            Vector3d dn = d / Math.Sqrt(dd);
            x += (m - x).Dot(dn) * dn;
            double tol = 0.25 * x.Distance(m) + 0.1 * cellSize;
            return surface_distance(mesh0, x, tol) <= tol && surface_distance(mesh1, x, tol) <= tol;
        }

        double surface_distance(int mesh, Vector3d p, double maxDist)
        {
            double distSqr;
            int tid = Spatials[mesh].FindNearestTriangle(p, out distSqr, maxDist);
            return (tid == DMesh3.InvalidID) ? double.MaxValue : Math.Sqrt(distSqr);
        }

        struct Hit
        {
            public int Mesh, Tri;
            public double T;
        }

        bool is_boundary(Vector3d q, Vector3d n, double cellSize)
        {
            double eps = 0.05 * cellSize;
            return inside(q + eps * n) != inside(q - eps * n);
        }


        /// <summary> (tests) how the last PostProcess checked the pre-reduce contour for self-intersections: 0 not needed, 1 skipped (known free), 2 modified subset only, 3 full </summary>
        [ThreadStatic] internal static int LastPostProcessContourSICheck;

        [ThreadStatic]
        static bool disableLocalizedReplay;

        /// <summary> (#2429, tests and benchmarks: false on the current thread) the localized replay applies the collapses of the first pass away from the marked region in place of reducing the whole contour again </summary>
        internal static bool ReplayReductionLog { get { return !reduceContourAgain; } set { reduceContourAgain = !value; } }
        [ThreadStatic] static bool reduceContourAgain;

        /// <summary>
        /// (#2429, #2452) When true on the current thread (default), PostProcess uses Reducer's localized self-intersection
        /// replay (mark ancestor vertices of Pass-1 SI pairs + margin rings, replay from contour with PreventSelfIntersections
        /// active only for collapses touching the marked region) instead of re-reducing the entire mesh with
        /// PreventSelfIntersections. Set false on the current thread (tests and benchmarks only) to restore the
        /// full-mesh Pass-2 checked path; this opt-out is per thread and is not passed on to worker threads (no worker
        /// thread reads it).
        /// </summary>
        internal static bool UseLocalizedReplay {
            get { return !disableLocalizedReplay; }
            set { disableLocalizedReplay = !value; }
        }

        /// <summary> Diagnostics of the last PostProcess localized-replay run on the current thread (benchmarks/tests). </summary>
        [ThreadStatic]
        internal static Reducer.LocalizedReplayStats LastReplayStats;

        /// <summary>
        /// Cleanup and reduction. The reducer uses unweighted plane quadrics (error = sum of squared distances
        /// to the original planes, so corners and edges only move within the tolerance of every adjacent
        /// plane), limits how far a collapse may turn a triangle (no folds) and how bad it may make one
        /// (no degenerate triangles). Returns a compacted copy.
        /// </summary>
        public static DMesh3 PostProcess(DMesh3 mesh, bool cleanup, double reduceTolerance, double cellSize,
            Func<bool> cancelF, Action<string> endPhase)
        {
            return PostProcess(mesh, cleanup, reduceTolerance, cellSize, cancelF, endPhase, false);
        }

        internal static DMesh3 PostProcess(DMesh3 mesh, bool cleanup, double reduceTolerance, double cellSize,
            Func<bool> cancelF, Action<string> endPhase, bool contourSelfIntersectionFree)
        {
            LastPostProcessContourSICheck = 0;
            HashSet<int> cleanupModified = null;
            if (cleanup) {
                var cleaner = new MeshPostRepairCleanup(mesh);
                if (contourSelfIntersectionFree && reduceTolerance > 0)
                    cleaner.ModifiedTriangles = cleanupModified = new HashSet<int>();
                cleaner.Apply();
                RemoveSplinters(mesh, cellSize);
                endPhase("cleanup");
            }
            if (reduceTolerance > 0 && cancelF() == false) {
                double tol = reduceTolerance * cellSize;
                List<int> liveModified = null;
                if (contourSelfIntersectionFree && cleanupModified != null && cleanupModified.Count > 0) {
                    foreach (int tid in cleanupModified) {
                        if (mesh.IsTriangle(tid))
                            (liveModified ?? (liveModified = new List<int>())).Add(tid);
                    }
                }
                bool contourFree = contourSelfIntersectionFree && (liveModified == null || liveModified.Count == 0);
                if (UseLocalizedReplay) {
                    int cancelHit = 0;
                    Func<bool> userCancel = cancelF;
                    Func<bool> latchedCancel = userCancel == null ? (Func<bool>)(() => false) : () => {
                        if (System.Threading.Volatile.Read(ref cancelHit) != 0) return true;
                        if (userCancel()) {
                            System.Threading.Volatile.Write(ref cancelHit, 1);
                            return true;
                        }
                        return false;
                    };
                    LastReplayStats = Reducer.ReduceToMaxQuadricErrorWithLocalizedReplay(
                        mesh,
                        tol * tol,
                        (r) => {
                            r.AreaWeightedQuadrics = false;
                            r.EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad);
                            r.MinCollapseTriangleQuality = 0.05;
                            r.Progress = new ProgressCancel(latchedCancel);
                        },
                        (m) => MeshRepairMetrics.SelfIntersectionPairsAtMost(m, int.MaxValue, default(System.Threading.CancellationToken), latchedCancel),
                        baselineSelfIntersections: contourFree ? 0 : -1,
                        marginRings: 3,
                        maxReplayRounds: 2,
                        cancelF: latchedCancel,
                        replayLog: ReplayReductionLog);
                    if (contourFree && LastReplayStats.InitialSelfIntersections > 0)
                        LastPostProcessContourSICheck = 1;
                } else {
                    LastReplayStats = null;
                    // reduce; if that pushed the surface through itself somewhere (the contour itself has no
                    // self-intersections), reduce again with every collapse checked (slower, so only then)
                    DMesh3 contour = new DMesh3(mesh);
                    reduce(mesh, tol, false);
                    bool needPass2;
                    if (contourFree) {
                        needPass2 = MeshRepairMetrics.HasSelfIntersections(mesh);
                        if (needPass2)
                            LastPostProcessContourSICheck = 1;
                    } else {
                        int after = MeshRepairMetrics.SelfIntersections(mesh);
                        if (after <= 0) {
                            needPass2 = false;
                        } else if (contourSelfIntersectionFree && liveModified != null) {
                            LastPostProcessContourSICheck = 2;
                            needPass2 = after > count_intersections_involving(contour, liveModified, cleanupModified, after);
                        } else {
                            LastPostProcessContourSICheck = 3;
                            needPass2 = after > MeshRepairMetrics.SelfIntersections(contour);
                        }
                    }
                    if (needPass2) {
                        mesh.Copy(contour);
                        reduce(mesh, tol, true);
                    }
                }
                endPhase("reduce");
            }
            return new DMesh3(mesh, true);
        }

        static bool boxes_overlap_closed(ref AxisAlignedBox3d a, ref AxisAlignedBox3d b)
        {
            return a.Min.x <= b.Max.x && a.Max.x >= b.Min.x &&
                   a.Min.y <= b.Max.y && a.Max.y >= b.Min.y &&
                   a.Min.z <= b.Max.z && a.Max.z >= b.Min.z;
        }

        // counts self-intersecting non-degenerate triangle pairs of mesh that involve at least one triangle
        // in liveSubset (each pair once, matching MeshRepairMetrics.SelfIntersections), stopping at stopAt
        static int count_intersections_involving(DMesh3 mesh, List<int> liveSubset, HashSet<int> subsetSet, int stopAt)
        {
            liveSubset.Sort();
            var tids = new List<int>(liveSubset.Count);
            var ids = new List<Index3i>(liveSubset.Count);
            var tris = new List<Triangle3d>(liveSubset.Count);
            var boxes = new List<AxisAlignedBox3d>(liveSubset.Count);
            foreach (int ta in liveSubset) {
                Index3i ia = mesh.GetTriangle(ta);
                Triangle3d A = new Triangle3d(mesh.GetVertex(ia.a), mesh.GetVertex(ia.b), mesh.GetVertex(ia.c));
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    continue;
                AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                tids.Add(ta); ids.Add(ia); tris.Add(A); boxes.Add(box);
            }
            if (tids.Count == 0)
                return 0;
            int pairs = 0;
            if (tids.Count <= 32) {
                foreach (int tb in mesh.TriangleIndices()) {
                    Index3i ib = mesh.GetTriangle(tb);
                    Triangle3d B = new Triangle3d(mesh.GetVertex(ib.a), mesh.GetVertex(ib.b), mesh.GetVertex(ib.c));
                    if (ExactTriangleIntersection.IsDegenerate(ref B))
                        continue;
                    AxisAlignedBox3d boxB = new AxisAlignedBox3d(B.V0); boxB.Contain(B.V1); boxB.Contain(B.V2);
                    for (int k = 0; k < tids.Count; ++k) {
                        int ta = tids[k];
                        if (tb == ta || (tb < ta && subsetSet.Contains(tb)))
                            continue;
                        AxisAlignedBox3d boxA = boxes[k];
                        if (!boxes_overlap_closed(ref boxA, ref boxB))
                            continue;
                        Triangle3d A = tris[k];
                        if (Remesher.pair_intersects(ids[k], ref A, ib, ref B)) {
                            if (++pairs >= stopAt)
                                return pairs;
                        }
                    }
                }
                return pairs;
            }
            var tree = new DMeshAABBTree3(mesh, true);
            for (int k = 0; k < tids.Count && pairs < stopAt; ++k) {
                int ta = tids[k];
                Index3i ia = ids[k];
                Triangle3d A = tris[k];
                AxisAlignedBox3d boxA = boxes[k];
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (b, depth) => pairs < stopAt && boxes_overlap_closed(ref b, ref boxA),
                    NextTriangleF = (tb) => {
                        if (pairs >= stopAt || tb == ta || (tb < ta && subsetSet.Contains(tb)))
                            return;
                        Index3i ib = mesh.GetTriangle(tb);
                        Triangle3d B = new Triangle3d(mesh.GetVertex(ib.a), mesh.GetVertex(ib.b), mesh.GetVertex(ib.c));
                        if (ExactTriangleIntersection.IsDegenerate(ref B) == false && Remesher.pair_intersects(ia, ref A, ib, ref B))
                            pairs++;
                    }
                });
            }
            return pairs;
        }


        static void reduce(DMesh3 mesh, double tol, bool preventSelfIntersections)
        {
            Reducer reducer = new Reducer(mesh) {
                AreaWeightedQuadrics = false, EdgeFlipTolerance = Math.Cos(60 * MathUtil.Deg2Rad), MinCollapseTriangleQuality = 0.05,
                PreventSelfIntersections = preventSelfIntersections, CheckSelfIntersections = false, PatchMode = ReducerPatchMode.Off, KeepShape = false
            };
            reducer.ReduceToMaxQuadricError(tol * tol);
        }

        /// <summary>
        /// Removes closed components without volume at the resolution: thinner than 2% of a cell on average
        /// (volume / area &lt; 0.01 cell; a slab of thickness t has t / 2) or smaller than 1% of a cell in
        /// volume. They come from nearly coincident surfaces, eg A minus a copy of A turned by a fraction of
        /// a degree, and are noise, not material. Returns the number removed.
        /// </summary>
        public static int RemoveSplinters(DMesh3 mesh, double cellSize)
        {
            var comps = new MeshConnectedComponents(mesh);
            comps.FindConnectedT();
            Vector3d center = mesh.CachedBounds.Center;
            int removed = 0;
            foreach (var c in comps.Components) {
                bool closed = true;
                foreach (int t in c.Indices) {
                    Index3i te = mesh.GetTriEdges(t);
                    if (mesh.IsBoundaryEdge(te.a) || mesh.IsBoundaryEdge(te.b) || mesh.IsBoundaryEdge(te.c)) { closed = false; break; }
                }
                if (closed == false)
                    continue;
                Vector2d va = MeshMeasurements.VolumeArea(mesh, c.Indices, (vid) => mesh.GetVertex(vid) - center);
                double vol = Math.Abs(va.x), area = va.y;
                if (vol < 0.01 * cellSize * cellSize * cellSize || vol < 0.01 * cellSize * area) {
                    foreach (int t in c.Indices)
                        mesh.RemoveTriangle(t, true, false);
                    removed++;
                }
            }
            return removed;
        }

        /// <summary>
        /// Dual contouring leaves out the rare quads that would make an edge non-manifold (an ambiguous face
        /// where both cells have a single patch). Fill the resulting small holes; bowties this can leave are
        /// removed by the cleanup pass.
        /// </summary>
        /// <summary>
        /// The holes dual contouring left (nonManifoldTriangles > 0): fills them with the fill checked exactly
        /// (FillSmallHolesChecked). Returns whether the contour is known to be free of self-intersections: the
        /// dual contouring's verdict, and no intersection added by the fill. (It may still have holes the fill
        /// could not close.) Shared with the non-adaptive path of MeshWindingNumberSolidify.
        /// </summary>
        public static bool FinishHoles(DMesh3 mesh, int nonManifoldTriangles, bool contourSelfIntersectionFree, out int fillIntersections)
        {
            fillIntersections = 0;
            if (nonManifoldTriangles > 0)
                fillIntersections = FillSmallHolesChecked(mesh);
            return contourSelfIntersectionFree && fillIntersections == 0;
        }

        /// <summary>
        /// FillSmallHoles, then an exact check of the triangles it added or changed against the whole mesh: returns
        /// the number of intersecting pairs that involve one of them (0: the fill added none). Changed triangles
        /// include those at the bowtie vertices FillSmallHoles splits: the split leaves coincident vertices with
        /// different ids, which touch, and MeshRepairMetrics.SelfIntersections counts that contact too, so the
        /// count agrees with it.
        /// </summary>
        public static int FillSmallHolesChecked(DMesh3 mesh)
        {
            var before = new Dictionary<int, Index3i>();
            foreach (int t in mesh.TriangleIndices())
                before[t] = mesh.GetTriangle(t);
            FillSmallHoles(mesh);
            var changed = new HashSet<int>();
            foreach (int t in mesh.TriangleIndices()) {
                Index3i old;
                // (the fillers do not move existing vertices; a triangle whose vertex ids changed, eg at a split
                // bowtie, is checked)
                if (before.TryGetValue(t, out old) == false || old != mesh.GetTriangle(t))
                    changed.Add(t);
            }
            if (changed.Count == 0)
                return 0;
            var tree = new DMeshAABBTree3(mesh, true);
            int pairs = 0;
            var order = new List<int>(changed);
            order.Sort();
            foreach (int ta in order) {
                Index3i ia = mesh.GetTriangle(ta);
                Triangle3d A = new Triangle3d(mesh.GetVertex(ia.a), mesh.GetVertex(ia.b), mesh.GetVertex(ia.c));
                if (ExactTriangleIntersection.IsDegenerate(ref A))
                    continue;
                AxisAlignedBox3d box = new AxisAlignedBox3d(A.V0); box.Contain(A.V1); box.Contain(A.V2);
                tree.DoTraversal(new DMeshAABBTree3.TreeTraversal() {
                    NextBoxDF = (b, depth) => b.Intersects(box),
                    NextTriangleF = (tb) => {
                        // a pair of two changed triangles is counted once
                        if (tb == ta || (tb < ta && changed.Contains(tb))) return;
                        Index3i ib = mesh.GetTriangle(tb);
                        Triangle3d B = new Triangle3d(mesh.GetVertex(ib.a), mesh.GetVertex(ib.b), mesh.GetVertex(ib.c));
                        if (ExactTriangleIntersection.IsDegenerate(ref B) == false && ExactTriangleIntersection.IntersectsBeyondShared(ia, ref A, ib, ref B))
                            pairs++;
                    }
                });
            }
            return pairs;
        }

        public static void FillSmallHoles(DMesh3 mesh)
        {
            // the holes' borders often run through bowtie vertices
            new MeshEditor(mesh).DisconnectAllBowties();
            MeshBoundaryLoops loops = null;
            try {
                loops = new MeshBoundaryLoops(mesh, true);
            } catch (Exception) {
            }
            if (loops != null) {
                foreach (EdgeLoop loop in loops) {
                    MinimalHoleFill fill = new MinimalHoleFill(mesh, loop) { CheckFill = false };   // (the contouring does not need a clean fill: kept as before, #2657)
                    if (fill.Apply() == false)
                        new SimpleHoleFiller(mesh, loop).Fill();
                }
            }
            fan_fill_remaining_holes(mesh);
        }

        // Fallback for holes the fillers could not close: walk the border edges into loops and fill each
        // with a fan, orienting every fan triangle to match the triangle on the other side of its border edge.
        static void fan_fill_remaining_holes(DMesh3 mesh)
        {
            HashSet<int> remaining = new HashSet<int>(MeshIterators.BoundaryEdges(mesh));
            while (remaining.Count > 0) {
                int start = remaining.First();
                List<int> loopEdges = new List<int>();
                int cur = start, vCur = mesh.GetEdgeV(start).b;
                while (true) {
                    loopEdges.Add(cur);
                    remaining.Remove(cur);
                    int next = -1;
                    foreach (int eid in mesh.VtxEdgesItr(vCur))
                        if (remaining.Contains(eid)) { next = eid; break; }
                    if (next < 0)
                        break;
                    Index2i nv = mesh.GetEdgeV(next);
                    vCur = (nv.a == vCur) ? nv.b : nv.a;
                    cur = next;
                }
                if (loopEdges.Count < 3)
                    continue;
                Vector3d center = Vector3d.Zero;
                foreach (int eid in loopEdges) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    center += 0.5 * (mesh.GetVertex(ev.a) + mesh.GetVertex(ev.b));
                }
                int c = mesh.AppendVertex(center / loopEdges.Count);
                List<int> fanTris = new List<int>(loopEdges.Count);
                foreach (int eid in loopEdges) {
                    Index2i ev = mesh.GetEdgeV(eid);
                    Index3i t = mesh.GetTriangle(mesh.GetEdgeT(eid).a);
                    // the existing triangle traverses the edge a->b or b->a; the new one goes the other way
                    bool aToB = IndexUtil.find_tri_ordered_edge(ev.a, ev.b, ref t) != DMesh3.InvalidID;
                    int tid = aToB
                        ? mesh.AppendTriangle(ev.b, ev.a, c)
                        : mesh.AppendTriangle(ev.a, ev.b, c);
                    if (tid >= 0)
                        fanTris.Add(tid);
                }
                HoleFillNormals.SetNewVertexNormal(mesh, c, fanTris);
            }
        }
    }
}
