using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;

namespace G3Demos.Demos
{
    /// <summary>
    /// Exact connectivity of dug pieces: two closed solids are connected when their Intersection has volume (they overlap) or when their Union is one closed solid whose volume is the sum
    /// of both (they share a face: neighbouring rings of the boring machine); solids that only touch in an edge or a point are not connected. Union-find over the pairs whose
    /// closed bounds meet. Only exact Booleans and volumes, so the answer is the same bits everywhere.
    /// </summary>
    public static class Connectivity
    {
        public static bool Joined(DMesh3 a, DMesh3 b)
        {
            AxisAlignedBox3d ba = a.GetBounds(), bb = b.GetBounds();
            if (ba.Max.x < bb.Min.x || bb.Max.x < ba.Min.x || ba.Max.y < bb.Min.y || bb.Max.y < ba.Min.y || ba.Max.z < bb.Min.z || bb.Max.z < ba.Min.z) return false;   // closed bounds: touching boxes still pass
            double va = Shapes.Volume(a), vb = Shapes.Volume(b);
            var inter = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Intersection);
            if (inter.Compute() && OverlapJoined(inter.Result.TriangleCount, inter.Result.TriangleCount > 0 ? Shapes.Volume(inter.Result) : 0)) return true;
            var union = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            if (!union.Compute() || union.Result.TriangleCount == 0) return false;      // a refused Boolean never counts as joined
            MeshCheck chk = MeshCheck.Of(union.Result, false);
            return SolidJoined(chk.Closed, chk.Manifold, chk.Components, chk.Volume, va + vb);
        }

        /// <summary> the Intersection of two pieces decides alone when it has volume (they overlap) </summary>
        public static bool OverlapJoined(int triangles, double volume) => triangles > 0 && volume > 0;

        /// <summary> the Union of two pieces that only touch is one closed manifold solid of the summed volume exactly when they share a face (not an edge or a corner: those stay two components) </summary>
        public static bool SolidJoined(bool closed, bool manifold, int components, double volume, double expectedVolume) =>
            closed && manifold && components == 1 && Math.Abs(volume - expectedVolume) <= 1e-9 * Math.Max(1, expectedVolume);

        /// <summary> the component label of every piece </summary>
        public static int[] Components(IList<DMesh3> pieces)
        {
            int n = pieces.Count;
            var parent = Enumerable.Range(0, n).ToArray();
            int Find(int i) { while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; }
            for (int i = 0; i < n; ++i)
                for (int j = i + 1; j < n; ++j)
                    if (Find(i) != Find(j) && Joined(pieces[i], pieces[j])) parent[Find(i)] = Find(j);
            return Enumerable.Range(0, n).Select(Find).ToArray();
        }
    }

    /// <summary>
    /// Challenge mode (docs/internal/design/TUNNEL_DIGGER_GAME.md section 4d, roadmap item 5): connect the start chamber and the goal chamber of a seeded world with the least excavated volume.
    /// The score is exact: the excavated volume is the volume the chunks lost since the chambers were dug (the sum of exact Boolean results, checked against the per-dig ledger),
    /// plus a penalty of 10 m^3 for every water pocket breached on the way. Lower is better. The par is the lower bound for the boring machine's profile: its exact area times the
    /// distance between the two chambers' surfaces. Whether the chambers are connected is decided by <see cref="Connectivity"/> over everything dug (the chambers and every cutter).
    /// </summary>
    public sealed class Challenge
    {
        public const double Chamber = 0.75, PenaltyPerBreach = 10;
        public readonly uint Seed;
        public readonly GameWorld Game;
        public readonly Vector3d Start, Goal;
        public readonly double Initial, Baseline;               // world volume before anything, and what the two chambers removed
        public readonly TunnelProfile Profile = TunnelProfile.Regular(12, 0.5);
        public double LedgerTotal;                              // sum of Removed of the digs after the chambers

        public Challenge(uint seed, double length = 13, int pockets = 5, int veins = 3)
        {
            Seed = seed;
            Game = new GameWorld(16, 16, 8, 4);
            Game.CutterLog = new List<DMesh3>();
            uint rng = seed * 2654435761u + 977u;
            double Next() { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) % 4096) / 4096.0; }
            double y0 = Math.Round((5 + Next() * 6) * 16) / 16, y1 = Math.Round((5 + Next() * 6) * 16) / 16;
            double z0 = Math.Round((3 + Next() * 2.5) * 16) / 16, z1 = Math.Round((3 + Next() * 2.5) * 16) / 16;
            Start = new Vector3d(1.5, y0, z0); Goal = new Vector3d(1.5 + length, y1, z1);
            Initial = Game.World.Chunks.Sum(Shapes.Volume);
            var hints = new List<Vector3d>();
            for (int i = 3; i <= 9; ++i) { double t = i / 12.0; if (t * length > 2.5 && (1 - t) * length > 2.5) hints.Add(Start + (Goal - Start) * t); }
            Game.Geo = Geology.Generate(seed, 16, 16, 8, veins, pockets, hints);
            foreach (Vector3d c in new[] { Start, Goal }) {
                DigOutcome o = Game.DigCutter(Shapes.Sphere(c, Chamber, 10));
                if (!o.Ok) throw new InvalidOperationException("the chamber could not be dug: " + o.Status);
            }
            Game.Geo.OreMined = 0; Game.Geo.WaterReleased = 0;          // the chambers keep clear of the bodies; nothing to credit
            Baseline = Initial - Game.World.Chunks.Sum(Shapes.Volume);
        }

        public double Distance => TunnelSpline.Len(Goal - Start);

        /// <summary> the boring machine of the challenge: a straight bore from the start to the goal (or along the player's control points) </summary>
        public TunnelBore NewBore(IList<Vector3d> control = null) => new TunnelBore(Game, control ?? new[] { Start, Goal }, Profile, 0.0625);

        public DigOutcome Dig(Brush brush, Vector3d p, Vector3d dir)
        {
            DigOutcome o = Game.Dig(brush, p, dir);
            if (o.Ok) LedgerTotal += o.Removed;
            return o;
        }

        public DigOutcome DigCutter(DMesh3 cutter)
        {
            DigOutcome o = Game.DigCutter(cutter);
            if (o.Ok) LedgerTotal += o.Removed;
            return o;
        }

        public RingOutcome Advance(TunnelBore bore)
        {
            RingOutcome o = bore.Advance();
            if (o.Ok) LedgerTotal += o.Removed;
            return o;
        }

        /// <summary> the volume the chunks lost since the chambers (units^3, 1 unit = 1 m) </summary>
        public double Excavated => Initial - Game.World.Chunks.Sum(Shapes.Volume) - Baseline;

        /// <summary> the difference between that and the sum of the per-dig removed volumes: rounding of the chunk results only </summary>
        public double LedgerResidual => Excavated - LedgerTotal;

        public int Breaches => Game.Geo.Breaches;
        public double Penalty => PenaltyPerBreach * Breaches;
        public double Score => Excavated + Penalty;

        /// <summary> the area of the profile times the distance between the chambers' surfaces: no bore of this profile can do with less </summary>
        public double Par => Profile.Area * Math.Max(0, Distance - 2 * Chamber);

        /// <summary> par over the excavated volume (at most 1 for a bore of this profile; brush digs can lie above or below, they carve other shapes) </summary>
        public double Efficiency => Excavated > 0 ? Par / Excavated : 0;

        /// <summary> are the two chambers one open space? </summary>
        public bool Connected()
        {
            IList<DMesh3> log = Game.CutterLog;
            int[] comp = Connectivity.Components(log);
            return comp.Length >= 2 && comp[0] == comp[1];
        }

        /// <summary> the bands of the score over the par: up to 1.25 gold, up to 2 silver, up to 4 bronze, otherwise just connected </summary>
        public static string Rate(double ratio) => ratio <= 1.25 ? "gold" : ratio <= 2 ? "silver" : ratio <= 4 ? "bronze" : "connected";

        public string Rating(bool connected)
        {
            if (!connected) return "not connected";
            return Rate(Score / Math.Max(Par, 1e-9));
        }
    }

    /// <summary> a scripted challenge: a seeded world and a straight bore from the start to the goal (Probe case "challenge") </summary>
    public static class ChallengeScript
    {
        public sealed class Params { public uint Seed = 3; public double Length = 5; public int Stop = -1; }

        public static string Run(string json) => CultureScope.Invariant(() => RunCore(json));

        static string RunCore(string json)
        {
            var p = System.Text.Json.JsonSerializer.Deserialize<Params>(json, new System.Text.Json.JsonSerializerOptions { IncludeFields = true, PropertyNameCaseInsensitive = true }) ?? new Params();
            if (!(p.Length >= 3 && p.Length <= 13)) return "challenge invalid parameters: 3 <= Length <= 13";
            var ch = new Challenge(p.Seed, p.Length);
            TunnelBore bore = ch.NewBore();
            if (!bore.Valid) return "challenge invalid: " + bore.Reason;
            int bad = 0;
            int limit = p.Stop >= 0 ? p.Stop : bore.Rings;
            for (int i = 0; i < limit && bore.Advanced < bore.Rings; ++i) { RingOutcome o = ch.Advance(bore); if (!o.Ok || !o.ChunksSound) ++bad; }
            bool connected = ch.Connected();
            return $"challenge seed={p.Seed} rings={bore.Advanced}/{bore.Rings} bad={bad} connected={connected} excavated={ch.Excavated:G12} ledger={ch.LedgerResidual:E1} breaches={ch.Breaches} score={ch.Score:G12} par={ch.Par:G12} efficiency={ch.Efficiency:G6} rating={ch.Rating(connected)} out={ch.Game.WorldHash()} geoHash={ch.Game.Geo.Hash()}";
        }
    }
}
