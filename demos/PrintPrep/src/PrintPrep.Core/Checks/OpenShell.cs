using g3;

namespace PrintPrep.Core.Checks;

/// <summary>
/// May a closed skin that leaves the inside empty print as a thin-walled shell (#3248, comment 8021794203)? Yes for an open file, such as a scan without a bottom, a tube or a room without a wall.
/// No for a body that is closed but for a hole, also if it is one of several in the file: it has to come out solid.
/// </summary>
public static class OpenShell
{
    /// <summary>A body from which less than this share of all directions leads outside is closed but for a hole. A cube with a hole half as wide has 0.05, a vase 0.08.</summary>
    public const double MinSky = 0.07;
    /// <summary>So much of such bodies may be empty, in units of the part's volume: the share that a filled hollow space may have too (<see cref="FilledHollows"/>).</summary>
    public const double MaxEmptied = 0.001;

    /// <summary>Emptied: what is empty in bodies that are closed but for a hole and in closed-in places of open ones (OpenSpace.IsDark), in units of the part's volume. Sampled: LostVolume with openIsFine, for bodies too thin for the grid; null where Emptied decides.</summary>
    public sealed record Result(double Emptied, LostVolume.Result? Sampled)
    {
        public string Verdict => Sampled?.Verdict ?? "hollow";
    }

    public static Result Measure(DMesh3 input, DMesh3 skin)
    {
        (DMeshAABBTree3 file, DMeshAABBTree3 turned) = LostVolume.Windings(input);
        DMeshAABBTree3 part = LostVolume.Tree(skin);
        var space = new OpenSpace(input, skin.GetBounds());
        long emptied = 0;
        foreach ((List<Vector3d> places, double sky) in space.Bodies(p => Math.Abs(file.FastWindingNumber(p)) > 0.5 || Math.Abs(turned.FastWindingNumber(p)) > 0.5))
            if (sky < MinSky)
                Parallel.ForEach(places, p => { if (Math.Abs(part.FastWindingNumber(p)) < 0.5) Interlocked.Increment(ref emptied); });
            else        // an open body can hold a closed one that no neck parts from it, such as a plate with a hole: one place in eight, at random, is asked by itself
                Parallel.For(0, places.Count, i =>
                {
                    if ((uint)i * 2654435761u >> 29 == 0 && Math.Abs(part.FastWindingNumber(places[i])) < 0.5 && space.IsDark(places[i])) Interlocked.Add(ref emptied, 8);
                });
        double share = emptied * space.CellVolume / Math.Abs(MeshMeasurements.VolumeArea(skin, skin.TriangleIndices(), skin.GetVertex).x);
        return new Result(share, share > MaxEmptied ? null : LostVolume.Measure(input, skin, verdictOnly: true, openIsFine: space));
    }
}
