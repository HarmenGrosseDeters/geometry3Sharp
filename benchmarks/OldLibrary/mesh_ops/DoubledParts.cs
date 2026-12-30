using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    /// <summary>
    /// Closed parts that a file stores with both sides of every triangle (#3729): the same three corner positions, bit for bit, as often with one orientation as with the
    /// other. The winding numbers of the two copies add up to 0, so for every operation that reads a solid by its winding number the part is not there. Files made for
    /// renderers that show front faces only have them. One copy of the triangles, the one that faces out of the part, is the solid (the one that faces in, where the rest of the file is inside out as a whole).
    ///
    /// A part is a set of such triangles connected over edges. It is read only if one copy of it encloses a volume: it is closed, or has a small opening.
    /// A leaf seen from both sides and the face where two solids touch enclose nothing in either reading and stay as they are, and so does a part that is solid in the file as given: a bolt
    /// that fills its hole cancels with the wall of the hole. Where walls meet in an edge of more than two triangles, their order around the edge gives the chambers between them
    /// (DoubledPartChambers): a wall between two filled chambers keeps both sides. One side of a part with an opening, or of one that cannot be oriented, is an ordinary defective input afterwards: refused or repaired as such.
    /// </summary>
    internal sealed partial class DoubledParts
    {
        /// <summary> parts read by one side, those of them that are open (OpenShare up to the limit), and those that cannot be oriented </summary>
        public int Parts, Open, NotOriented;
        /// <summary> the triangles that are not part of the reading: the copies that face into their part, and further copies </summary>
        public List<int> Drop = new List<int>();
        /// <summary> volume that the parts enclose (each by itself), and the area of one copy of them </summary>
        public double Volume, Area;
        /// <summary>
        /// of Parts: those that lie inside another one, are shut in between others, or stand in a hollow space of the file (one that is cut out in two pieces, a block and the rest around it, has the same
        /// triangles). The file does not say whether such a part is a solid or the wall of a hollow space
        /// </summary>
        public int Nested;
        /// <summary>
        /// a part with an opening was read whose walls meet in edges of more than two triangles: the side of each wall is a guess then. Or a space whose walls are stored with both sides
        /// in part only, or that hangs together with such ones, was left empty: it may be a solid. Or, at a triangle without area, a wall would have to face
        /// both ways (its edges are left open), or a block with a large opening was left out
        /// </summary>
        public bool Unclear;

        public bool Any { get { return Parts > 0; } }

        // a part whose volume is less than this share of area^1.5 is flat: the two sides of one sheet
        const double Flat = 1e-9;
        // the volume of a surface without volume by the rounding of its sums, as a share of size^3
        const double Rounding = 1e-14;
        // from this share of its walls stored with both sides on, a closed space that is empty in the file may be a solid
        const double UnclearShare = 0.1;

        /// <summary> null if the mesh has no two triangles with the same corners, which is so for almost every mesh </summary>
        public static DoubledParts Find(DMesh3 mesh, double maxOpenShare)
        {
            if (MeshRobustRepairRepeats.HasEqualKeys(mesh) == false)
                return null;
            // (always at a size of about 1, so that no step depends on the size: volumes are products of three lengths, infinite or 0 from about 2^340 or 2^-340 on, and Vector3d.Normalized takes an edge
            // below 2^-52 for a point)
            double scale = MeshRepairMetrics.unit_scale_for_mesh(mesh, true, 0, 0);
            if (scale == 1)
                return FindAtScale(mesh, maxOpenShare);
            var copy = new DMesh3(mesh);
            MeshRepairMetrics.ScaleVertices(copy, scale);
            DoubledParts found = FindAtScale(copy, maxOpenShare);
            if (found != null) {
                // (one division after the other: the power of the scale itself can be out of range)
                found.Volume = found.Volume / scale / scale / scale;
                found.Area = found.Area / scale / scale;
            }
            return found;
        }

        static DoubledParts FindAtScale(DMesh3 mesh, double maxOpenShare)
        {
            var ids = new Dictionary<Vector3d, int>();
            var points = new List<Vector3d>();
            var pos = new int[mesh.MaxVertexID];
            foreach (int vid in mesh.VertexIndices()) {
                Vector3d p = MeshRobustRepairRepeats.Position(mesh, vid);
                if (ids.TryGetValue(p, out int id) == false) {
                    ids[p] = id = points.Count;
                    points.Add(p);
                }
                pos[vid] = id;
            }

            // the triangles by their corners: the first copy of each orientation, and how often each is there
            var slot = new Dictionary<Index3i, int>();
            var groups = new List<Group>();
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                int a = pos[t.a], b = pos[t.b], c = pos[t.c];
                if (a == b || b == c || c == a)
                    continue;
                Index3i key = MeshRobustRepairRepeats.Sorted(a, b, c, out bool even);
                if (slot.TryGetValue(key, out int gi) == false) {
                    slot[key] = gi = groups.Count;
                    groups.Add(new Group { Corners = key, Copies = new List<int>(2) });
                }
                Group g = groups[gi];
                g.Copies.Add(even ? tid : ~tid);
                g.Net += even ? 1 : -1;
                groups[gi] = g;
            }
            // (the volume of the triangles that do not cancel, over one point of them)
            double given = 0;
            int first = groups.FindIndex(g => g.Net != 0);
            foreach (Group g in groups)
                if (g.Net != 0) {
                    Vector3d o = points[groups[first].Corners.a];
                    given += g.Net * (points[g.Corners.a] - o).Dot((points[g.Corners.b] - o).Cross(points[g.Corners.c] - o)) / 6;
                }
            if (groups.Exists(g => g.Both) == false)
                return null;

            var edges = new Dictionary<Index2i, List<int>>();
            for (int i = 0; i < groups.Count; ++i)
                for (int j = 0; j < 3; ++j) {
                    Index2i e = MeshRobustRepairRepeats.Edge(groups[i].Corners, j);
                    if (edges.TryGetValue(e, out List<int> on) == false)
                        edges[e] = on = new List<int>(2);
                    on.Add(i);
                }

            // the patches: connected over the edges of two triangles only, both of them cancelling or both not, so solids that share an edge are parts of their own
            var patches = new List<Patch>();
            var face = new int[groups.Count];       // 1: the even copy, -1: the odd one, 0: not seen
            for (int s = 0; s < groups.Count; ++s)
                if (face[s] == 0)
                    patches.Add(PatchFrom(s, groups, edges, points, face));

            var found = new DoubledParts();
            var given_at = new Lazy<SolidBooleanPipeline.ResultCheck.WindingNumber>(() => new SolidBooleanPipeline.ResultCheck.WindingNumber(new DMesh3(mesh)));
            var solids = new List<Patch>();
            // closed spaces that stay as the file has them. Where some of their walls have both sides (a lid, the wall to the next piece), the surface of the triangles that do not cancel does not enclose them
            var rooms = new List<Patch>();
            var noWalls = new List<Patch>();
            foreach (List<Patch> body in Bodies(patches, groups, edges)) {
                int before = solids.Count;
                List<Patch> open = body.FindAll(p => Cancels(p, groups));
                // (a solid with both sides that fills a hollow space, and a hollow space that is stored three times, are the same triangles, and nothing cancels. The space stays as the file has it,
                // and is marked)
                bool core = open.Count == 0 && body.Count == 1 && body[0].Closed && body[0].Oriented && body[0].Triangles.TrueForAll(i => groups[i].Both)
                    && Encloses(body[0].Volume, body, groups, points);
                if (open.Count == 0 && core == false && body.Exists(p => p.Triangles.Exists(i => groups[i].Both)) == false)
                    continue;
                DoubledPartChambers chambers = body.Count > 1 ? ChambersOf(body, groups, edges, points, face, noWalls) : null;
                if (chambers != null) {
                    var evidence = new Evidence(chambers, body, groups, points, face, given < 0 ? -1 : 1);
                    for (int c = 0; c < chambers.Count; ++c) {
                        if (chambers.IsSolid(c, Flat) == false)
                            continue;
                        bool enclosed = true;
                        var solid = new Patch { Triangles = new List<int>(), Closed = true, Volume = chambers.Volume[c], Area = chambers.Area[c], Turn = new List<int>() };
                        for (int k = 0; k < body.Count; ++k) {
                            int side = (chambers.Behind[k] == c ? 1 : 0) - (chambers.InFront[k] == c ? 1 : 0);
                            if (side == 0)
                                continue;
                            enclosed &= chambers.IsSolid(side > 0 ? chambers.InFront[k] : chambers.Behind[k], Flat);
                            foreach (int i in body[k].Triangles) {
                                solid.Triangles.Add(i);
                                solid.Turn.Add(side);
                            }
                        }
                        // (one piece of a room that was cut out in several: it has both sides only where the next piece begins)
                        if (evidence.Doubled(c) == false)
                            rooms.Add(solid);
                        if (evidence.Doubled(c) == false || IsEmpty(solid, groups, points, face, given_at.Value) == false)
                            continue;
                        // (a flat lid over a pocket is never more than half of the walls around it. Below that it can be a pocket with a lid: the file does not say, and where such walls are next to
                        // nothing it is a room)
                        if (evidence.Share[c] > 0.5) {
                            // (a guess must not change what the winding numbers give: a hollow cell behind the skin would be filled)
                            if (evidence.Mixed(c)) {
                                found.Unclear = true;
                                continue;
                            }
                            solids.Add(solid);
                            solid.Enclosed = enclosed;
                        } else {
                            found.Unclear |= evidence.MayBeSolid(c);
                            rooms.Add(solid);
                        }
                    }
                    var beside = new HashSet<Patch>();
                    for (int k = 0; k < body.Count; ++k)
                        if (chambers.IsSolid(chambers.Behind[k], Flat) || chambers.IsSolid(chambers.InFront[k], Flat))
                            beside.Add(body[k]);
                    open.RemoveAll(beside.Contains);
                }
                var rest = new List<Patch>();
                var read = new List<Patch>();
                if (core) {
                    body[0].Turn = body[0].Triangles.ConvertAll(_ => body[0].Volume > 0 ? 1 : -1);
                    found.Unclear |= IsEmpty(body[0], groups, points, face, given_at.Value);
                }
                foreach (Patch p in open) {
                    if (p.Oriented && p.Closed == false)
                        rest.Add(p);
                    else if (p.Oriented == false || Encloses(p.Volume, new List<Patch> { p }, groups, points) || HoldsNothingByHalves(p, groups, edges, points, face))
                        read.Add(p);
                }
                // a patch that is open by itself can be one wall of a solid with an opening. So all the open patches that hang together are looked at first, then each by itself
                if (rest.Count > 1 && OpenShare(groups, points, rest) <= maxOpenShare) {
                    double volume = MeasureTogether(rest, groups, points, face);
                    // (two flat sheets with the same outline have no opening, and hold nothing)
                    if (Encloses(volume, rest, groups, points))
                        read.AddRange(rest);
                } else {
                    foreach (Patch p in rest)
                        if (Encloses(p.Volume, new List<Patch> { p }, groups, points) && OpenShare(groups, points, new List<Patch> { p }) <= maxOpenShare)
                            read.Add(p);
                }
                foreach (Patch p in read) {
                    int side = p.Volume > 0 ? 1 : -1;
                    p.Turn = new List<int>(p.Triangles.Count);
                    foreach (int i in p.Triangles)
                        p.Turn.Add(side);
                    p.Volume = Math.Abs(p.Volume);
                    if (IsEmpty(p, groups, points, face, given_at.Value) == false)
                        continue;
                    solids.Add(p);
                    found.Unclear |= body.Count > 1 && (p.Closed == false || p.Oriented == false);
                }
                // (beside a solid and a triangle without area such a patch can be a block whose floor ends at the middle of a wall: it is missing if its opening is too large)
                found.Unclear |= solids.Count > before && rest.Exists(p => read.Contains(p) == false && p.Triangles.Exists(i => IsLine(groups[i].Corners, points) == false))
                    && body.Exists(p => p.Triangles.Exists(i => IsLine(groups[i].Corners, points)));
            }
            var twisted = new HashSet<int>();
            foreach (Patch p in solids) {
                twisted.UnionWith(TwistedWalls(p, groups, edges, points, face));
                found.Parts++;
                found.Open += p.Closed ? 0 : 1;
                found.NotOriented += p.Oriented ? 0 : 1;
                found.Volume += p.Volume;
                found.Area += p.Area;
            }
            // (a file whose other parts are inside out as a whole keeps its parts alike: a part that faces the other way inside them would be a hollow space)
            int with = given < -found.Volume ? -1 : 1;
            // how many solids lie behind the even copy of a triangle, less those in front of it. By so much the winding number has to rise behind it: a wall between two of them stays as it is, and
            // the wall between one and a solid that is stored once goes
            var behind = new int[groups.Count];
            foreach (Patch p in solids)
                for (int k = 0; k < p.Triangles.Count; ++k)
                    behind[p.Triangles[k]] += p.Turn[k] * face[p.Triangles[k]];
            var stay = new int[groups.Count];       // the copies of each triangle that stay: the even ones less the odd ones
            var changed = new bool[groups.Count];
            for (int i = 0; i < groups.Count; ++i) {
                stay[i] = groups[i].Net;
                if (behind[i] == 0)
                    continue;
                // (a wall that is there once and faces out of the part is right as it is, unless another solid is behind it)
                if (groups[i].Net * behind[i] * with > 0) {
                    found.Unclear |= Math.Abs(given_at.Value.At(Beside(groups[i].Corners, points, behind[i]))) > 0.5;
                    continue;
                }
                stay[i] = groups[i].Net + behind[i] * with;
                changed[i] = true;
            }
            if (noWalls.Count > 0)
                CloseEdges(noWalls, groups, edges, face, behind, stay, changed);
            // (one copy more or less of such a wall leaves its edges open, so the solid is refused)
            foreach (int i in twisted) {
                stay[i] = stay[i] != 0 ? 0 : groups[i].Net < 0 ? -1 : 1;
                changed[i] = true;
            }
            for (int i = 0; i < groups.Count; ++i)
                if (changed[i])
                    found.KeepCopies(groups[i], stay[i]);
            found.Unclear |= twisted.Count > 0;
            found.Drop.Sort();
            if (solids.Count > 0) {
                List<Patch> around = Surfaces(groups, edges, points);
                foreach (Patch room in rooms) {
                    SetBox(room, groups, points);
                    room.Winding = new Lazy<SolidBooleanPipeline.ResultCheck.WindingNumber>(() => new SolidBooleanPipeline.ResultCheck.WindingNumber(MeshOf(room, groups, points, face)));
                    around.Add(room);
                }
                found.Nested = CountNested(groups, points, face, solids, around);
            }
            return found.Any || found.Unclear ? found : null;
        }

        /// <summary>
        /// no triangle of the mesh is there twice by the positions of its corners, in either orientation, so Find finds nothing. A quick test for the many meshes like that (a false "no" is possible, a false
        /// "yes" is not: equal corners have equal keys)
        /// </summary>
        public static bool NoRepeats(DMesh3 mesh)
        {
            int size = 16;
            while (size < 2 * mesh.TriangleCount)
                size *= 2;
            var keys = new ulong[size];
            var corner = new ulong[mesh.MaxVertexID];
            foreach (int vid in mesh.VertexIndices())
                corner[vid] = Key(mesh.GetVertex(vid));
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                // (a sum: the same for every order of the corners)
                ulong key = corner[t.a] + corner[t.b] + corner[t.c];
                if (key == 0)
                    return false;
                int at = (int)((key ^ (key >> 32)) & (ulong)(size - 1));
                for (; keys[at] != 0; at = (at + 1) & (size - 1))
                    if (keys[at] == key)
                        return false;
                keys[at] = key;
            }
            return true;
        }

        // all copies of a group are dropped but |net| ones of the orientation of net
        void KeepCopies(Group g, int net)
        {
            int left = Math.Abs(net);
            foreach (int copy in g.Copies) {
                if (left > 0 && (copy >= 0) == (net > 0))
                    left--;
                else
                    Drop.Add(copy >= 0 ? copy : ~copy);
            }
        }

        // Triangles without area that belong to no wall close the edges between walls that are split at their corners and walls that are not. How many of their copies this takes
        // depends on which walls stay: at each edge as many triangles run one way as the other. Where such triangles only have edges with each other, one of them starts at a wall as if
        // the others were not there. A wrong start leaves open edges, so the solid is refused as before
        static void CloseEdges(List<Patch> patches, List<Group> groups, Dictionary<Index2i, List<int>> edges, int[] face, int[] behind, int[] stay, bool[] changed)
        {
            var open = new Dictionary<int, Patch>();
            foreach (Patch p in patches)
                foreach (int t in p.Triangles)
                    open[t] = p;
            var look = new Queue<Patch>(patches);
            void Settle(Patch p, int net)
            {
                foreach (int t in p.Triangles)
                    open.Remove(t);
                foreach (int t in p.Triangles) {
                    stay[t] = net * face[t];
                    changed[t] = true;
                    for (int j = 0; j < 3; ++j)
                        foreach (int o in edges[MeshRobustRepairRepeats.Edge(groups[t].Corners, j)])
                            if (open.TryGetValue(o, out Patch q))
                                look.Enqueue(q);
                }
            }
            void Follow()
            {
                while (look.Count > 0) {
                    Patch p = look.Dequeue();
                    if (open.ContainsKey(p.Triangles[0]) && Needed(p, groups, edges, face, behind, stay, open, false, out int net))
                        Settle(p, net);
                }
            }
            Follow();
            foreach (Patch p in patches)
                if (open.ContainsKey(p.Triangles[0]) && Needed(p, groups, edges, face, behind, stay, open, true, out int net)) {
                    Settle(p, net);
                    Follow();
                }
        }

        // from an edge of patch p where the number is known of all other triangles, or (start) from one with a wall of a part; false if there is none
        static bool Needed(Patch p, List<Group> groups, Dictionary<Index2i, List<int>> edges, int[] face, int[] behind, int[] stay, Dictionary<int, Patch> open, bool start, out int net)
        {
            net = 0;
            foreach (int t in p.Triangles)
                for (int j = 0; j < 3; ++j) {
                    Index2i e = MeshRobustRepairRepeats.Edge(groups[t].Corners, j);
                    int own = 0, others = 0;
                    bool known = true, part = false;
                    foreach (int o in edges[e]) {
                        int runs = Along(groups[o].Corners, e) ? 1 : -1;
                        if (open.TryGetValue(o, out Patch q) == false) {
                            others += runs * stay[o];
                            part |= behind[o] != 0;
                        } else if (q == p)
                            own += runs * face[o];
                        else
                            known = false;
                    }
                    if ((start ? part : known) && Math.Abs(own) == 1) {
                        net = -others * own;
                        return true;
                    }
                }
            return false;
        }

        static ulong Key(Vector3d p)
        {
            // (+ 0.0: -0 is the same place as 0)
            ulong h = Mix((ulong)BitConverter.DoubleToInt64Bits(p.x + 0.0));
            h = Mix(h ^ (ulong)BitConverter.DoubleToInt64Bits(p.y + 0.0));
            return Mix(h ^ (ulong)BitConverter.DoubleToInt64Bits(p.z + 0.0));
        }

        // (the last step of splitmix64)
        static ulong Mix(ulong h)
        {
            h += 0x9E3779B97F4A7C15UL;
            h = (h ^ (h >> 30)) * 0xBF58476D1CE4E5B9UL;
            h = (h ^ (h >> 27)) * 0x94D049BB133111EBUL;
            return h ^ (h >> 31);
        }

        /// <summary> a copy of the mesh with one side of every part that was read. The triangles that stay keep their ids </summary>
        public DMesh3 OneSide(DMesh3 mesh)
        {
            var m = new DMesh3(mesh);
            foreach (int tid in Drop)
                m.RemoveTriangle(tid);
            return m;
        }

        struct Group
        {
            public Index3i Corners;
            public List<int> Copies;        // tid: runs in the order of Corners, ~tid: against it
            public int Net;
            public bool Both { get { return Math.Abs(Net) < Copies.Count; } }       // it is there with both orientations
        }

        sealed class Patch
        {
            public List<int> Triangles;
            public List<int> Turn;          // for each of Triangles, once the part is read: 1 if the face that was given to it (face) looks out of the part, -1 if it looks in
            public bool Oriented = true, Closed;
            public bool Enclosed;           // other parts are on the far side of all its walls
            public double Volume, Area;
            public AxisAlignedBox3d Box;
            public Lazy<SolidBooleanPipeline.ResultCheck.WindingNumber> Winding;       // of Surfaces
        }

        static bool Cancels(Patch p, List<Group> groups) { return groups[p.Triangles[0]].Net == 0; }

        // whether a surface goes on over an edge with these triangles
        static bool GoesOn(List<int> on, List<Group> groups) { return on.Count == 2 && (groups[on[0]].Net == 0) == (groups[on[1]].Net == 0); }

        // the patch of group s, oriented from there on (face)
        static Patch PatchFrom(int s, List<Group> groups, Dictionary<Index2i, List<int>> edges, List<Vector3d> points, int[] face)
        {
            var patch = new Patch { Triangles = new List<int> { s } };
            List<int> part = patch.Triangles;
            var open = new Dictionary<Index2i, int>();
            face[s] = 1;
            for (int k = 0; k < part.Count; ++k)
                for (int j = 0; j < 3; ++j) {
                    Index2i e = MeshRobustRepairRepeats.Edge(groups[part[k]].Corners, j);
                    int runs = Along(groups[part[k]].Corners, e) ? face[part[k]] : -face[part[k]];
                    List<int> on = edges[e];
                    if (GoesOn(on, groups) == false) {
                        open.TryGetValue(e, out int sum);
                        open[e] = sum + runs;
                        continue;
                    }
                    // (two triangles face the same side if they run along their edge in opposite ways)
                    int o = on[0] == part[k] ? on[1] : on[0];
                    int want = Along(groups[o].Corners, e) ? -runs : runs;
                    if (face[o] == 0) {
                        face[o] = want;
                        part.Add(o);
                    } else
                        patch.Oriented &= face[o] == want;
                }
            // the volume over the middle of its opening, where it has one: a flat opening adds nothing then
            Vector3d at = Vector3d.Zero;
            int ends = 0;
            foreach (KeyValuePair<Index2i, int> e in open)
                if (e.Value != 0) {
                    at += points[e.Key.a] + points[e.Key.b];
                    ends += 2;
                }
            at = ends > 0 ? at / ends : points[groups[s].Corners.a];
            patch.Closed = ends == 0;
            foreach (int i in part) {
                Index3i t = groups[i].Corners;
                Vector3d a = points[t.a] - at, b = points[t.b] - at, c = points[t.c] - at;
                patch.Volume += face[i] * a.Dot(b.Cross(c)) / 6;
                patch.Area += (b - a).Cross(c - a).Length / 2;
            }
            return patch;
        }

        // is the volume of these patches together more than that of a flat sheet? For triangles whose corners lie on a line, area^1.5 is less than the rounding of the sums: only their size tells
        static bool Encloses(double volume, List<Patch> patches, List<Group> groups, List<Vector3d> points)
        {
            double area = 0;
            var box = AxisAlignedBox3d.Empty;
            foreach (Patch p in patches) {
                area += p.Area;
                foreach (int i in p.Triangles) {
                    box.Contain(points[groups[i].Corners.a]);
                    box.Contain(points[groups[i].Corners.b]);
                    box.Contain(points[groups[i].Corners.c]);
                }
            }
            double size = box.DiagonalLength;
            return Math.Abs(volume) > Math.Max(Flat * area * Math.Sqrt(area), Rounding * size * size * size);
        }

        // the volumes of patches that make a surface together, over the middle of all their corners: a flat one has none by itself
        static double MeasureTogether(List<Patch> patches, List<Group> groups, List<Vector3d> points, int[] face)
        {
            Vector3d at = Vector3d.Zero;
            int n = 0;
            foreach (Patch p in patches)
                foreach (int i in p.Triangles) {
                    Index3i t = groups[i].Corners;
                    at += (points[t.a] + points[t.b] + points[t.c]) / 3;
                    n++;
                }
            at /= n;
            double sum = 0;
            foreach (Patch p in patches) {
                p.Volume = 0;
                foreach (int i in p.Triangles) {
                    Index3i t = groups[i].Corners;
                    p.Volume += face[i] * (points[t.a] - at).Dot((points[t.b] - at).Cross(points[t.c] - at)) / 6;
                }
                sum += Math.Abs(p.Volume);
            }
            return sum;
        }

        // The walls around an edge whose triangles lie on its line in part (a triangle that closes a T-junction): such a triangle has no direction of its own and is no wall, it only leads on
        // to other edges on the same line. The walls around a point of the line are all triangles that leave it at one of these edges, and they can be others on another part of the line:
        // each part between two corners is looked at by itself
        sealed class AroundEdge
        {
            public const double Touches = 1e-9;
            readonly DoubledPartChambers chambers;
            readonly List<Group> groups;
            readonly Dictionary<Index2i, List<int>> edges;
            readonly List<Vector3d> points;
            readonly int[] face;
            readonly Dictionary<int, int> of;
            // the edges of the lines that were looked at
            readonly HashSet<Index2i> done = new HashSet<Index2i>();
            // of each patch: is there a wall in it, and beside which wall lies it if there is none
            readonly HashSet<int> walls = new HashSet<int>();
            readonly Dictionary<int, DoubledPartChambers.Wall> beside = new Dictionary<int, DoubledPartChambers.Wall>();

            /// <summary> some triangles are lines </summary>
            public bool Lines;

            public AroundEdge(DoubledPartChambers chambers, List<Group> groups, Dictionary<Index2i, List<int>> edges, List<Vector3d> points, int[] face, Dictionary<int, int> patches)
            {
                this.chambers = chambers;
                this.groups = groups;
                this.edges = edges;
                this.points = points;
                this.face = face;
                of = patches;
            }

            struct Span
            {
                public double From, To;
                public List<DoubledPartChambers.Wall> Walls;
            }

            // joins the walls around e and around the other edges on its line; false if their order is not clear on some part of it
            public bool Join(Index2i e)
            {
                if (done.Contains(e))
                    return true;
                Vector3d a = points[e.a], b = points[e.b];
                if (edges[e].TrueForAll(t => IsWall(t)))
                    return chambers.Join(a, b, WallsAt(e, a, b));
                Lines = true;
                var between = new List<int>();
                List<Index2i> line = OnLine(e, groups, edges, points, between);
                Index2i along = Longest(line, points);
                a = points[along.a];
                b = points[along.b];
                var spans = new List<Span>();
                var ends = new List<double>();
                double at(int p) => (points[p] - a).Dot(b - a) / a.DistanceSquared(b);
                foreach (Index2i f in line) {
                    done.Add(f);
                    double s = at(f.a), t = at(f.b);
                    ends.Add(s);
                    ends.Add(t);
                    List<DoubledPartChambers.Wall> here = WallsAt(f, a, b);
                    if (here.Count > 0)
                        spans.Add(new Span { From = Math.Min(s, t), To = Math.Max(s, t), Walls = here });
                }
                ends.Sort();
                spans.Sort((p, q) => p.From.CompareTo(q.From));
                var first = new DoubledPartChambers.Wall?[ends.Count];
                var open = new List<Span>();
                for (int k = 0, next = 0; k + 1 < ends.Count; ++k) {
                    if (!(ends[k + 1] - ends[k] > Touches))
                        continue;
                    double mid = 0.5 * (ends[k] + ends[k + 1]);
                    for (; next < spans.Count && spans[next].From < mid; ++next)
                        open.Add(spans[next]);
                    open.RemoveAll(s => s.To < mid);
                    if (open.Count == 0)
                        continue;
                    var around = new List<DoubledPartChambers.Wall>();
                    foreach (Span s in open)
                        around.AddRange(s.Walls);
                    if (chambers.Join(a, b, around) == false)
                        return false;
                    first[k] = around[0];
                }
                foreach (int t in between) {
                    Index3i c = groups[t].Corners;
                    double to = Math.Max(at(c.a), Math.Max(at(c.b), at(c.c)));
                    for (int k = ends.BinarySearch(Math.Min(at(c.a), Math.Min(at(c.b), at(c.c)))); k < ends.Count && ends[k] < to; ++k)
                        if (first[k].HasValue) {
                            beside[of[t]] = first[k].Value;
                            break;
                        }
                }
                return true;
            }

            // a patch without a wall has no room of its own: it lies in the one beside it
            public void Finish(Action<int> withoutWall)
            {
                foreach (KeyValuePair<int, DoubledPartChambers.Wall> p in beside)
                    if (walls.Contains(p.Key) == false) {
                        chambers.Attach(p.Key, p.Value);
                        withoutWall(p.Key);
                    }
            }

            bool IsWall(int t) { return IsLine(groups[t].Corners, points) == false; }

            // the triangles that leave the line a-b at its edge e
            List<DoubledPartChambers.Wall> WallsAt(Index2i e, Vector3d a, Vector3d b)
            {
                var at = new List<DoubledPartChambers.Wall>();
                bool same = (points[e.b] - points[e.a]).Dot(b - a) > 0;
                foreach (int t in edges[e])
                    if (IsWall(t)) {
                        at.Add(new DoubledPartChambers.Wall { Patch = of[t], Third = points[ThirdCorner(groups[t].Corners, e)], Along = (Along(groups[t].Corners, e) == face[t] > 0) == same });
                        walls.Add(of[t]);
                    }
                return at;
            }
        }

        // the edges that hang together with e over triangles that are lines (between)
        static List<Index2i> OnLine(Index2i e, List<Group> groups, Dictionary<Index2i, List<int>> edges, List<Vector3d> points, List<int> between)
        {
            var line = new List<Index2i> { e };
            var seen = new HashSet<Index2i> { e };
            var taken = new HashSet<int>();
            for (int k = 0; k < line.Count; ++k)
                foreach (int t in edges[line[k]])
                    if (IsLine(groups[t].Corners, points) && taken.Add(t)) {
                        between.Add(t);
                        for (int j = 0; j < 3; ++j) {
                            Index2i f = MeshRobustRepairRepeats.Edge(groups[t].Corners, j);
                            if (seen.Add(f))
                                line.Add(f);
                        }
                    }
            return line;
        }

        static int ThirdCorner(Index3i t, Index2i e) { return t.a != e.a && t.a != e.b ? t.a : t.b != e.a && t.b != e.b ? t.b : t.c; }

        // a triangle that closes a T-junction can be so high, as a share of its length (corners in single precision are off by so much)
        const double Low = 1e-7;

        // is the triangle a line up to this, with one corner between the two others? The walls of a thin layer can be as low, but two of their corners are close to each other
        static bool IsLine(Index3i t, List<Vector3d> points)
        {
            Vector3d a = points[t.a], b = points[t.b], c = points[t.c];
            for (int k = 0; k < 2 && (a.DistanceSquared(b) < b.DistanceSquared(c) || a.DistanceSquared(b) < c.DistanceSquared(a)); ++k)
                (a, b, c) = (b, c, a);
            double off = MeshAnalysisNormals.Unit(b - a).Cross(c - a).Length;
            return DoubledPartChambers.OffLine(c, a, b, Low) == false && (off < 0.01 * Math.Min(a.Distance(c), b.Distance(c)) || DoubledPartChambers.OffLine(c, a, b, 0) == false);
        }

        // the chambers between the patches of a body, null if the order of the triangles around an edge is not clear or a patch has no two sides
        static DoubledPartChambers ChambersOf(List<Patch> body, List<Group> groups, Dictionary<Index2i, List<int>> edges, List<Vector3d> points, int[] face, List<Patch> noWalls)
        {
            var of = new Dictionary<int, int>();
            var chambers = new DoubledPartChambers(body.Count);
            for (int k = 0; k < body.Count; ++k) {
                if (body[k].Oriented == false)
                    return null;
                foreach (int t in body[k].Triangles)
                    of[t] = k;
            }
            var seen = new HashSet<Index2i>();
            var around = new AroundEdge(chambers, groups, edges, points, face, of);
            foreach (Patch p in body)
                foreach (int t in p.Triangles)
                    for (int j = 0; j < 3; ++j) {
                        Index2i e = MeshRobustRepairRepeats.Edge(groups[t].Corners, j);
                        if (GoesOn(edges[e], groups) || seen.Add(e) == false)
                            continue;
                        if (around.Join(e) == false)
                            return null;
                    }
            var lines = new HashSet<int>();
            around.Finish(k => lines.Add(k));
            Vector3d at = points[groups[body[0].Triangles[0]].Corners.a];
            for (int k = 0; k < body.Count; ++k) {
                double volume = 0;
                foreach (int i in body[k].Triangles) {
                    Index3i t = groups[i].Corners;
                    volume += face[i] * (points[t.a] - at).Dot((points[t.b] - at).Cross(points[t.c] - at)) / 6;
                }
                chambers.Add(k, volume, body[k].Area);
            }
            // (a floor that ends at the middle of a wall leaves an opening there: the chambers on both sides of it are one. Between two blocks that does no harm, but beside the outside a block
            // would be missing without a word. Such a block and a part of the outside can also be a chamber that holds nothing)
            if (around.Lines) {
                int notSolid = 0;
                for (int c = 0; c < chambers.Count; ++c)
                    notSolid += chambers.IsSolid(c, Flat) ? 0 : 1;
                if (notSolid > 1)
                    return null;
                for (int k = 0; k < body.Count; ++k)
                    if (lines.Contains(k) == false && chambers.InFront[k] == chambers.Behind[k] && chambers.IsSolid(chambers.Behind[k], Flat) == false)
                        return null;
            }
            foreach (int k in lines)
                noWalls.Add(body[k]);
            return chambers;
        }

        // What the walls of the chambers of a body say: is a chamber a solid stored with both sides, or a room (a hollow space, a pocket with a lid)?
        //   both sides, nothing else beyond the wall: a solid (or a lid)
        //   three times: a solid with both sides on one that is stored once
        //   once, facing out of the chamber: a solid. Facing into it: a room
        //   both sides, another chamber beyond it (a partition): nothing. The walls that hollow cells share look like this, and so do the walls of a solid that stands in a hollow space
        sealed class Evidence
        {
            /// <summary> the share of the walls that speak for a solid </summary>
            public readonly double[] Share;
            readonly double[] walls, doubled, thrice, pairs, ofAll;
            readonly bool[] inOne, few, fourfold;

            // with -1: a file that is inside out as a whole
            public Evidence(DoubledPartChambers chambers, List<Patch> body, List<Group> groups, List<Vector3d> points, int[] face, int with)
            {
                int n = chambers.Count;
                Share = new double[n];
                walls = new double[n];
                doubled = new double[n];
                thrice = new double[n];
                pairs = new double[n];
                ofAll = new double[n];
                inOne = new bool[n];
                few = new bool[n];
                fourfold = new bool[n];
                var solid = new double[n];
                var partitions = new List<Index2i>();
                // (two hollow cells never have a wall between them that is there more than twice: at least on one side of such a wall is a solid. So it says nothing about the rooms around a chamber)
                var single = new List<Index2i>();
                var thin = new bool[n];
                // chambers with a wall that is not there with both sides
                var plain = new bool[n];
                for (int k = 0; k < body.Count; ++k)
                    if (chambers.Behind[k] != chambers.InFront[k] && body[k].Triangles.Exists(i => groups[i].Both == false))
                        plain[chambers.Behind[k]] = plain[chambers.InFront[k]] = true;
                // chambers with a wall that is there three times before a full chamber with such a plain wall: two of the three are their own
                var own = new bool[n];
                for (int k = 0; k < body.Count; ++k) {
                    int b = chambers.Behind[k], f = chambers.InFront[k];
                    if (b != f)
                        foreach (int i in body[k].Triangles)
                            if (groups[i].Both && groups[i].Net != 0) {
                                bool front = groups[i].Net * face[i] * with < 0;       // (the full side)
                                own[front ? b : f] |= plain[front ? f : b] || chambers.IsSolid(front ? f : b, Flat) == false;
                            }
                }
                for (int k = 0; k < body.Count; ++k) {
                    int b = chambers.Behind[k], f = chambers.InFront[k];
                    if (b == f)
                        continue;
                    if (Cancels(body[k], groups)) {
                        // (a wall that is there twice only is no wall of a hollow cell that was filled and cut again)
                        if (body[k].Triangles.Exists(i => groups[i].Copies.Count == 2)) {
                            pairs[b] += body[k].Area;
                            pairs[f] += body[k].Area;
                        }
                        if (chambers.IsSolid(b, Flat) && chambers.IsSolid(f, Flat)) {
                            partitions.Add(new Index2i(b, f));
                            if (body[k].Triangles.Exists(i => groups[i].Copies.Count == 2)) {
                                single.Add(new Index2i(b, f));
                                thin[b] = thin[f] = true;
                            } else
                                fourfold[b] = fourfold[f] = true;
                            continue;
                        }
                    }
                    foreach (int i in body[k].Triangles) {
                        Index3i t = groups[i].Corners;
                        if (IsLine(t, points))
                            continue;           // (no wall. Turned, it has the area of the rounding, and could be the only one with both sides)
                        double area = (points[t.b] - points[t.a]).Cross(points[t.c] - points[t.a]).Length / 2;
                        bool both = groups[i].Both;
                        // (behind: on the side that the face of the patch looks away from)
                        int net = groups[i].Net * face[i] * with;
                        // (a wall that is there three times, with a chamber on its full side that has both sides everywhere: the two sides are those of that chamber, a body that fills a hollow space
                        // exactly. On the empty side the wall counts like one that is stored once, unless that side has another wall that shows it to be a solid)
                        bool three = groups[i].Copies.Count == 3;
                        bool bothB = both && !(three && net < 0 && own[b] == false), bothF = both && !(three && net > 0 && own[f] == false);
                        if (groups[i].Net != 0) {
                            thrice[b] += both ? area : 0;
                            thrice[f] += both ? area : 0;
                        }
                        doubled[b] += both ? area : 0;
                        doubled[f] += both ? area : 0;
                        solid[b] += bothB || net > 0 ? area : 0;
                        solid[f] += bothF || net < 0 ? area : 0;
                        walls[b] += area;
                        walls[f] += area;
                    }
                }

                // the chambers that hang together over partitions, all of them and those with partitions only
                int[] all = new int[n], loose = new int[n];
                for (int c = 0; c < n; ++c)
                    all[c] = loose[c] = c;
                foreach (Index2i p in partitions)
                    all[root(all, p.a)] = root(all, p.b);
                foreach (Index2i p in single)
                    if (walls[p.a] == 0 && walls[p.b] == 0)
                        loose[root(loose, p.a)] = root(loose, p.b);
                double[] solidOfAll = new double[n], wallsOfAll = new double[n];
                for (int c = 0; c < n; ++c)
                    if (chambers.IsSolid(c, Flat)) {
                        solidOfAll[root(all, c)] += solid[c];
                        wallsOfAll[root(all, c)] += walls[c];
                    }
                // the rooms around such loose chambers
                var around = new HashSet<int>[n];
                foreach (Index2i p in single)
                    foreach (Index2i q in new[] { p, new Index2i(p.b, p.a) })
                        if (walls[q.a] == 0 && walls[q.b] > 0 && solid[q.b] <= 0.5 * walls[q.b]) {
                            int l = root(loose, q.a);
                            (around[l] ?? (around[l] = new HashSet<int>())).Add(q.b);
                        }
                for (int c = 0; c < n; ++c) {
                    int l = root(all, c);
                    ofAll[c] = wallsOfAll[l] > 0 ? solidOfAll[l] / wallsOfAll[l] : 1;
                    // (hollow cells side by side have several others around them; what stands in one room is a solid)
                    int rooms = around[root(loose, c)]?.Count ?? 0;
                    inOne[c] = walls[c] == 0 && (rooms == 1 || (thin[c] == false && fourfold[c]));
                    few[c] = walls[c] == 0 && rooms < 4;
                    Share[c] = walls[c] > 0 ? solid[c] / walls[c] : inOne[c] ? 1 : ofAll[c];
                }
            }

            static int root(int[] of, int c) { while (of[c] != c) c = of[c] = of[of[c]]; return c; }

            /// <summary>
            /// some of its walls are there with both sides, or all of them are partitions. (Two solids that are stored once and touch have a common wall with both sides too. Inside an inside-out part
            /// they are empty in the file as given, but they have no other wall like that)
            /// </summary>
            public bool Doubled(int c) { return doubled[c] > 0 || walls[c] == 0; }

            /// <summary>
            /// a chamber that is left empty may be a solid: some of its walls say so, or it has partitions only and one of them is there four times, or there are less than four rooms around it (a
            /// hollow cell with flat walls has at least four others around it, a solid that goes through a wall without thickness has two)
            /// </summary>
            public bool MayBeSolid(int c) { return Share[c] > UnclearShare || (walls[c] == 0 && (few[c] || fourfold[c])); }

            /// <summary>
            /// a chamber whose walls speak for a solid may still be a room, so it is not read: some of its walls say so, or those of the chambers that hang together with it (hollow cells behind the skin of a body, whose outer
            /// walls cancel with the skin, are the same triangles as solids side by side), or all its walls are there at least three times (it fills a hollow space, alone or with others, or the body itself is stored three times)
            /// </summary>
            public bool Mixed(int c)
            {
                if (inOne[c])
                    return false;
                return Share[c] < 1 - 1e-9 || (thrice[c] > 0 ? pairs[c] == 0 : ofAll[c] < 1 - 1e-9);
            }
        }

        // a point close to the middle of a triangle, on the side of its normal (side 1) or on the other one (-1)
        static Vector3d Beside(Index3i t, List<Vector3d> points, int side) { return Beside(points[t.a], points[t.b], points[t.c], side); }

        static Vector3d Beside(Vector3d a, Vector3d b, Vector3d c, int side)
        {
            Vector3d normal = (b - a).Cross(c - a), p = (a + b + c) / 3;
            double twice = normal.Length;
            return twice > 0 ? p + normal * (side * 1e-4 / Math.Sqrt(twice)) : p;
        }

        // is the part missing from the file as given? Its two sides cancel, but other surfaces of the file can go around it: then it is solid (or a hollow space of the winding number 0, which a
        // boolean cannot see). By points beside its triangles
        static bool IsEmpty(Patch part, List<Group> groups, List<Vector3d> points, int[] face, SolidBooleanPipeline.ResultCheck.WindingNumber given)
        {
            // (one place that is empty is enough: a part that lies in another one for the most part, but looks out of it, is missing there. Every wall is asked, because a sample goes by the number
            // of triangles, and the end that looks out can be the one with few of them. Only a part that is full all over pays for all of its walls)
            // (beside a triangle without area is no place in the part. Those are asked only if there are no others)
            var own = new HashSet<int>();
            foreach (int i in part.Triangles)
                foreach (int copy in groups[i].Copies)
                    own.Add(copy >= 0 ? copy : ~copy);
            foreach (bool line in new[] { false, true }) {
                bool any = false;
                for (int k = 0; k < part.Triangles.Count; ++k) {
                    int i = part.Triangles[k];
                    if (groups[i].Both == false || IsLine(groups[i].Corners, points) != line)
                        continue;
                    any = true;
                    // (inside the part. Where the copies cancel, the other side is the same)
                    Index3i t = groups[i].Corners;
                    if (given.IsEmptyBetween((points[t.a] + points[t.b] + points[t.c]) / 3, Beside(t, points, -part.Turn[k] * face[i]), own))
                        return true;
                }
                if (any)
                    return false;
            }
            return true;
        }

        // the patches that hang together over the edges where they end
        static List<List<Patch>> Bodies(List<Patch> patches, List<Group> groups, Dictionary<Index2i, List<int>> edges)
        {
            var of = new int[groups.Count];
            for (int i = 0; i < patches.Count; ++i)
                foreach (int t in patches[i].Triangles)
                    of[t] = i;
            var bodies = new List<List<Patch>>();
            var seen = new bool[patches.Count];
            for (int s = 0; s < patches.Count; ++s) {
                if (seen[s])
                    continue;
                var body = new List<Patch> { patches[s] };
                seen[s] = true;
                for (int k = 0; k < body.Count; ++k)
                    foreach (int t in body[k].Triangles)
                        for (int j = 0; j < 3; ++j)
                            foreach (int o in edges[MeshRobustRepairRepeats.Edge(groups[t].Corners, j)])
                                if (seen[of[o]] == false) {
                                    seen[of[o]] = true;
                                    body.Add(patches[of[o]]);
                                }
                bodies.Add(body);
            }
            return bodies;
        }

        // whether the triangle with the sorted corners t runs from e.a to e.b (e.a < e.b)
        static bool Along(Index3i t, Index2i e) { return !(t.a == e.a && t.c == e.b); }

        static double OpenShare(List<Group> groups, List<Vector3d> points, List<Patch> patches)
        {
            var m = DMesh3.WithoutNormals();
            foreach (Patch p in patches)
                foreach (int i in p.Triangles) {
                    Index3i t = groups[i].Corners;
                    m.AppendTriangle(m.AppendVertex(points[t.a]), m.AppendVertex(points[t.b]), m.AppendVertex(points[t.c]));
                }
            return SolidBooleanPipeline.OpenShare(m);
        }

        // the surfaces of the triangles that do not cancel, connected over the edges of two such triangles. An empty place inside one of them is a hollow space: the winding number of the others takes that of
        // this one away
        static List<Patch> Surfaces(List<Group> groups, Dictionary<Index2i, List<int>> edges, List<Vector3d> points)
        {
            var surfaces = new List<Patch>();
            var seen = new bool[groups.Count];
            for (int s = 0; s < groups.Count; ++s) {
                if (seen[s] || groups[s].Net == 0)
                    continue;
                var surface = new Patch { Triangles = new List<int> { s }, Box = AxisAlignedBox3d.Empty };
                seen[s] = true;
                for (int k = 0; k < surface.Triangles.Count; ++k) {
                    Index3i t = groups[surface.Triangles[k]].Corners;
                    surface.Box.Contain(points[t.a]);
                    surface.Box.Contain(points[t.b]);
                    surface.Box.Contain(points[t.c]);
                    for (int j = 0; j < 3; ++j) {
                        // (up to the third one: an edge with thousands of triangles is asked by each of them)
                        int other = -1, others = 0;
                        foreach (int o in edges[MeshRobustRepairRepeats.Edge(t, j)])
                            if (o != surface.Triangles[k] && groups[o].Net != 0) {
                                other = o;
                                if (++others > 1)
                                    break;
                            }
                        if (others == 1 && seen[other] == false) {
                            seen[other] = true;
                            surface.Triangles.Add(other);
                        }
                    }
                }
                surface.Winding = new Lazy<SolidBooleanPipeline.ResultCheck.WindingNumber>(() => new SolidBooleanPipeline.ResultCheck.WindingNumber(MeshOf(surface, groups, points)));
                surfaces.Add(surface);
            }
            return surfaces;
        }

        // (a surface runs as its triangles are left over, a part with Turn as it was read)
        static DMesh3 MeshOf(Patch surface, List<Group> groups, List<Vector3d> points, int[] face = null)
        {
            var m = DMesh3.WithoutNormals();
            var ids = new Dictionary<int, int>();
            int id(int p) { if (ids.TryGetValue(p, out int v) == false) ids[p] = v = m.AppendVertex(points[p]); return v; }
            for (int k = 0; k < surface.Triangles.Count; ++k) {
                int i = surface.Triangles[k];
                Index3i t = groups[i].Corners;
                if ((face == null ? groups[i].Net : surface.Turn[k] * face[i]) > 0)
                    m.AppendTriangle(id(t.a), id(t.b), id(t.c));
                else
                    m.AppendTriangle(id(t.a), id(t.c), id(t.b));
            }
            return m;
        }

        static void SetBox(Patch p, List<Group> groups, List<Vector3d> points)
        {
            p.Box = AxisAlignedBox3d.Empty;
            foreach (int k in p.Triangles) {
                p.Box.Contain(points[groups[k].Corners.a]);
                p.Box.Contain(points[groups[k].Corners.b]);
                p.Box.Contain(points[groups[k].Corners.c]);
            }
        }

        // the parts that begin inside another, larger part or stand in a hollow space. A count for the report: nothing is decided by it
        static int CountNested(List<Group> groups, List<Vector3d> points, int[] face, List<Patch> parts, List<Patch> surfaces)
        {
            foreach (Patch p in parts)
                SetBox(p, groups, points);
            int nested = 0;
            for (int i = 0; i < parts.Count; ++i) {
                if (parts[i].Enclosed) {
                    nested++;
                    continue;
                }
                // (just inside of the part: its walls can be walls of the other one)
                int own = parts[i].Triangles[0];
                Vector3d q = Beside(groups[own].Corners, points, -parts[i].Turn[0] * face[own]);
                if (surfaces.Exists(s => s.Box.Contains(parts[i].Box) && Math.Abs(s.Winding.Value.At(q)) > 0.5)) {
                    nested++;
                    continue;
                }
                for (int j = 0; j < parts.Count; ++j) {
                    if (j == i || !(parts[j].Volume > parts[i].Volume) || parts[j].Box.Contains(parts[i].Box) == false)
                        continue;
                    double w = 0;
                    for (int m = 0; m < parts[j].Triangles.Count; ++m) {
                        int k = parts[j].Triangles[m];
                        Index3i t = groups[k].Corners;
                        w += parts[j].Turn[m] * face[k] * MathUtil.TriSolidAngle(points[t.a], points[t.b], points[t.c], ref q);
                    }
                    if (Math.Abs(w) > 2 * Math.PI) {
                        nested++;
                        break;
                    }
                }
            }
            return nested;
        }
    }
}
