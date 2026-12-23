using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        internal sealed partial class ResultCheck
        {
            /// <summary>
            /// Where the operation or its result can have solid, as cubes of one size: a cube that no triangle of an input reaches is in it or outside, by the winding number at its centre; a cube
            /// that one reaches can be both. The others are left out, and the rest is halved again and again. A solid that is small or thin in the box of the inputs (most often that of an
            /// Intersection) gets many points this way where it got few
            /// </summary>
            internal sealed class Cells
            {
                /// <summary> no more halving where it would give more cubes, or more pairs of a cube and a triangle that may meet </summary>
                internal const int MaxCells = 1 << 13, MaxPairs = 1 << 21;
                const int MaxLevels = 24;

                public double Size;
                public List<Vector3d> Corners;
                public int Levels;

                public Vector3d Next(Random rnd)
                {
                    Vector3d c = Corners[rnd.Next(Corners.Count)];
                    double x = rnd.NextDouble(), y = rnd.NextDouble(), z = rnd.NextDouble();
                    return new Vector3d(c.x + Size * x, c.y + Size * y, c.z + Size * z);
                }

                // the last is the result. Inside: the solid as it is read by the check, any of the readings; Clear: nobody reads it in another way
                public struct Body { public DMesh3 Mesh; public Func<Vector3d, bool> Inside, Clear; }
                enum Kind : byte { Reached, Solid, Empty, Unclear }
                sealed class Cell { public Vector3d Corner; public List<int>[] Triangles; public Kind[] Kinds; }

                /// <summary> null for a cancel. No cubes: there is no solid, neither of the operation nor of the result </summary>
                public static Cells Of(List<Body> bodies, ExactMeshBoolean.Operations op, List<AxisAlignedBox3d> region, System.Threading.CancellationToken cancel, bool serial)
                {
                    AxisAlignedBox3d box = AxisAlignedBox3d.Empty;
                    foreach (AxisAlignedBox3d b in region)
                        box.Contain(b);
                    double size = box.MaxDim;
                    var root = new Cell { Corner = box.Center - 0.5 * size * Vector3d.One, Triangles = new List<int>[bodies.Count], Kinds = new Kind[bodies.Count] };
                    for (int i = 0; i < bodies.Count; ++i)
                        root.Triangles[i] = new List<int>(bodies[i].Mesh.TriangleIndices());
                    var cells = new List<Cell> { root };
                    int level = 0;
                    for (; level < MaxLevels && cells.Count > 0; ++level) {
                        size *= 0.5;
                        var halved = new List<Cell>[cells.Count];
                        List<Cell> from = cells;
                        double s = size;
                        gParallel.BlockStartEnd(0, from.Count - 1, (start, end) => {
                            for (int k = start; k <= end && !cancel.IsCancellationRequested; ++k)
                                halved[k] = Halve(from[k], s, bodies, op);
                        }, 1, serial);
                        if (cancel.IsCancellationRequested)
                            return null;
                        var next = new List<Cell>();
                        long pairs = 0;
                        foreach (List<Cell> h in halved) {
                            next.AddRange(h);
                            foreach (Cell c in h)
                                foreach (List<int> t in c.Triangles)
                                    pairs += t.Count;
                        }
                        // (the first halvings only spread the triangles)
                        if (next.Count > MaxCells || (pairs > MaxPairs && level > 2)) {
                            size *= 2;
                            break;
                        }
                        cells = next;
                    }
                    return new Cells { Size = size, Levels = level, Corners = cells.ConvertAll(c => c.Corner) };
                }

                static List<Cell> Halve(Cell cell, double size, List<Body> bodies, ExactMeshBoolean.Operations op)
                {
                    var kept = new List<Cell>();
                    for (int k = 0; k < 8; ++k) {
                        var c = new Cell { Corner = cell.Corner + size * new Vector3d(k & 1, (k >> 1) & 1, k >> 2), Triangles = new List<int>[bodies.Count], Kinds = new Kind[bodies.Count] };
                        Vector3d centre = c.Corner + 0.5 * size * Vector3d.One;
                        for (int i = 0; i < bodies.Count; ++i) {
                            c.Triangles[i] = cell.Triangles[i].FindAll(t => Reaches(bodies[i].Mesh, t, centre, 0.5 * size));
                            // (what was in it or outside as a whole stays so)
                            c.Kinds[i] = c.Triangles[i].Count > 0 ? Kind.Reached
                                : cell.Kinds[i] == Kind.Solid || cell.Kinds[i] == Kind.Empty ? cell.Kinds[i]
                                : !bodies[i].Clear(centre) ? Kind.Unclear : bodies[i].Inside(centre) ? Kind.Solid : Kind.Empty;
                        }
                        if (CanHaveSolid(c.Kinds, op))
                            kept.Add(c);
                    }
                    return kept;
                }

                static bool CanHaveSolid(Kind[] kinds, ExactMeshBoolean.Operations op)
                {
                    int inputs = kinds.Length - 1;
                    if (kinds[inputs] != Kind.Empty)
                        return true;
                    bool first = kinds[0] != Kind.Empty;
                    for (int i = 1; i < inputs; ++i)
                        first = op == ExactMeshBoolean.Operations.Union ? first || kinds[i] != Kind.Empty
                            : first && (op == ExactMeshBoolean.Operations.Intersection ? kinds[i] != Kind.Empty : kinds[i] != Kind.Solid);
                    return first;
                }

                // whether the triangle may meet the cube, by its box and its plane: never false where it does (Margin is far above the rounding)
                const double Margin = 1e-9;
                static bool Reaches(DMesh3 m, int t, Vector3d centre, double half)
                {
                    Index3i tv = m.GetTriangle(t);
                    Vector3d a = m.GetVertex(tv.a) - centre, b = m.GetVertex(tv.b) - centre, c = m.GetVertex(tv.c) - centre;
                    double h = half + Margin * (half + a.MaxAbs);
                    if (Math.Min(a.x, Math.Min(b.x, c.x)) > h || Math.Max(a.x, Math.Max(b.x, c.x)) < -h || Math.Min(a.y, Math.Min(b.y, c.y)) > h
                        || Math.Max(a.y, Math.Max(b.y, c.y)) < -h || Math.Min(a.z, Math.Min(b.z, c.z)) > h || Math.Max(a.z, Math.Max(b.z, c.z)) < -h)
                        return false;
                    Vector3d n = (b - a).Cross(c - a);
                    double reach = Math.Abs(n.x) + Math.Abs(n.y) + Math.Abs(n.z);
                    return Math.Abs(n.Dot(a)) <= h * reach + Margin * reach * a.MaxAbs;
                }
            }
        }
    }
}
