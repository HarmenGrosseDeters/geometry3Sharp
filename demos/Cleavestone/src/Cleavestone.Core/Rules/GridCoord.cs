using System;
using System.Collections.Generic;
using g3;

namespace Cleavestone.Core.Rules;

public readonly record struct GridCoord(int X, int Z)
{
    public Vector3d WorldCenter(double y = 0.0) => new(X + 0.5, y, Z + 0.5);

    public int ManhattanDistance(GridCoord other) => Math.Abs(X - other.X) + Math.Abs(Z - other.Z);

    public double EuclideanDistance(GridCoord other)
    {
        double dx = X - other.X;
        double dz = Z - other.Z;
        return Math.Sqrt(dx * dx + dz * dz);
    }

    public IEnumerable<GridCoord> Neighbors4()
    {
        yield return new GridCoord(X + 1, Z);
        yield return new GridCoord(X - 1, Z);
        yield return new GridCoord(X, Z + 1);
        yield return new GridCoord(X, Z - 1);
    }

    public override string ToString() => $"({X}, {Z})";
}

public readonly record struct GridNode(int X, int Z, int Layer)
{
    public GridCoord Coord => new(X, Z);

    public IEnumerable<GridCoord> Neighbors4()
    {
        yield return new GridCoord(X + 1, Z);
        yield return new GridCoord(X - 1, Z);
        yield return new GridCoord(X, Z + 1);
        yield return new GridCoord(X, Z - 1);
    }

    public override string ToString() => $"({X}, {Z}, L{Layer})";
}
