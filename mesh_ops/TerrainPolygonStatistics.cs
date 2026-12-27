// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using g3;
using System.Diagnostics.CodeAnalysis;

namespace gs
{
    /// <summary> outcome of <see cref="TerrainPolygonStatistics.Compute"/> </summary>
    public enum TerrainPolygonStatisticsStatus
    {
        /// <summary> every polygon has its numbers </summary>
        Ok,
        /// <summary> at least one polygon has another status than Ok; the others have their numbers </summary>
        PartialFailure,
        /// <summary> a null or empty input, or a Datum that does not fit; no results </summary>
        InvalidInput,
        /// <summary> a surface overlaps itself in plan; no results </summary>
        NotHeightField,
        /// <summary> a surface is outside the supported range of the terrain operations; no results </summary>
        OutOfRange,
        /// <summary> CancelF returned true; no results </summary>
        Cancelled
    }

    /// <summary> outcome for one polygon of <see cref="TerrainPolygonStatistics"/> </summary>
    public enum PolygonHeightStatisticsStatus
    {
        Ok,
        /// <summary> no covered area: the areas are set, the heights and integrals are NaN </summary>
        NoCoverage,
        /// <summary> a ring crosses or touches itself </summary>
        SelfCrossingRing,
        /// <summary> a hole is outside the outer ring, crosses it or another hole, shares a piece of an edge or lies inside another hole </summary>
        HoleOutsideOrCrossing,
        /// <summary> a ring encloses no area, or the holes leave none </summary>
        NoArea,
        /// <summary> a ring has fewer than 3 points </summary>
        TooFewPoints,
        /// <summary> a coordinate is not finite </summary>
        NonFinite,
        /// <summary> a coordinate has a magnitude above 2^200 </summary>
        OutOfRange
    }

    /// <summary>
    /// The numbers of one polygon. Each number is within the error bound of its kind of the exact value for the given doubles.
    /// </summary>
    public sealed class PolygonHeightStatistics
    {
        public PolygonHeightStatisticsStatus Status { get; internal set; }
        /// <summary> for a status other than Ok: the ring (0: outer, then the holes) and edge concerned </summary>
        public string Message { get; internal set; }
        /// <summary> plan area of the polygon without its holes </summary>
        public double PolygonArea { get; internal set; }
        /// <summary> the part of PolygonArea that all given surfaces cover </summary>
        public double CoveredArea { get; internal set; }
        /// <summary> PolygonArea without CoveredArea; exactly 0 where the surfaces cover the polygon </summary>
        public double UncoveredArea { get; internal set; }
        /// <summary> two surfaces: the area only the first covers (0 with one surface) </summary>
        public double FirstOnlyArea { get; internal set; }
        /// <summary> two surfaces: the area only the second covers </summary>
        public double SecondOnlyArea { get; internal set; }
        /// <summary> two surfaces: the area neither covers </summary>
        public double NeitherArea { get; internal set; }
        /// <summary> smallest height (two surfaces: difference second - first) on covered area </summary>
        public double Minimum { get; internal set; } = double.NaN;
        public double Maximum { get; internal set; } = double.NaN;
        /// <summary> area-weighted mean over the covered area </summary>
        public double Mean { get; internal set; } = double.NaN;
        /// <summary> integral over the covered area of height - Datum (two surfaces: of the difference) </summary>
        public double Integral { get; internal set; } = double.NaN;
        /// <summary> the integral where the integrand is positive </summary>
        public double PositivePart { get; internal set; } = double.NaN;
        /// <summary> minus the integral where the integrand is negative (not negative) </summary>
        public double NegativePart { get; internal set; } = double.NaN;
        /// <summary> bound for the six areas </summary>
        public double AreaErrorBound { get; internal set; }
        /// <summary> bound for Minimum, Maximum and Mean </summary>
        public double ValueErrorBound { get; internal set; } = double.NaN;
        /// <summary> bound for Integral, PositivePart and NegativePart </summary>
        public double IntegralErrorBound { get; internal set; } = double.NaN;
    }

    /// <summary>
    /// Areas, heights and integrals of one height field, or of the difference of two (second minus first), inside plan polygons with holes.
    /// Experimental: the interface may change. docs/guides/terrain-and-pointclouds.md has the rules.
    /// </summary>
    [Experimental("G3EXP005")]
    public sealed partial class TerrainPolygonStatistics
    {
        readonly bool two;

        public TerrainPolygonStatistics(DMesh3 surface, IReadOnlyList<GeneralPolygon2d> polygons)
        {
            First = surface; Polygons = polygons;
        }

        /// <summary> the difference second - first </summary>
        public TerrainPolygonStatistics(DMesh3 first, DMesh3 second, IReadOnlyList<GeneralPolygon2d> polygons)
        {
            First = first; Second = second; Polygons = polygons; two = true;
        }

        public DMesh3 First;
        /// <summary> null for one surface </summary>
        public DMesh3 Second;
        /// <summary> in the plan coordinates of UpAxis (x,y; z,x; y,z for Z, Y, X up); closed implicitly, any orientation </summary>
        public IReadOnlyList<GeneralPolygon2d> Polygons;
        /// <summary> the height the integrals of one surface are taken from; must be 0 with two </summary>
        public double Datum = 0;
        public TerrainUpAxis UpAxis = TerrainUpAxis.Z;
        /// <summary> return true to stop; called from several threads, one call at a time </summary>
        public Func<bool> CancelF = () => false;

        public TerrainPolygonStatisticsStatus Status { get; private set; }
        public string Message { get; private set; } = "";
        /// <summary> one per polygon, in the order of Polygons; empty if the call was refused or cancelled </summary>
        public IReadOnlyList<PolygonHeightStatistics> Results { get; private set; } = new PolygonHeightStatistics[0];

        bool Fail(TerrainPolygonStatisticsStatus status, string message)
        {
            Status = status; Message = message;
            return false;
        }

        readonly object cancelLock = new object();
        volatile bool cancelled;

        bool Stop()
        {
            if (cancelled)
                return true;
            lock (cancelLock) {
                if (!cancelled && CancelF != null && CancelF())
                    cancelled = true;
            }
            return cancelled;
        }

        /// <summary> computes Results; true if Status is Ok </summary>
        public bool Compute()
        {
            Results = new PolygonHeightStatistics[0];
            Message = "";
            cancelled = false;
            if (First == null || (two && Second == null))
                return Fail(TerrainPolygonStatisticsStatus.InvalidInput, "a surface is null");
            if (Polygons == null || Polygons.Count == 0)
                return Fail(TerrainPolygonStatisticsStatus.InvalidInput, "Polygons is null or empty");
            for (int i = 0; i < Polygons.Count; ++i)
                if (Polygons[i] == null || Polygons[i].Outer == null)
                    return Fail(TerrainPolygonStatisticsStatus.InvalidInput, "polygon " + i + " or its outer ring is null");
            if (!(Math.Abs(Datum) <= TerrainInputRange.MaxMagnitude))
                return Fail(TerrainPolygonStatisticsStatus.InvalidInput, "Datum is not finite or above 2^200");
            if (two && Datum != 0)
                return Fail(TerrainPolygonStatisticsStatus.InvalidInput, "Datum applies to one surface only");
            if (UpAxis != TerrainUpAxis.Z && UpAxis != TerrainUpAxis.Y && UpAxis != TerrainUpAxis.X)
                return Fail(TerrainPolygonStatisticsStatus.InvalidInput, "UpAxis is not a defined value");

            var meshes = two ? new[] { First, Second } : new[] { First };
            for (int s = 0; s < meshes.Length; ++s) {
                string name = s == 0 ? "First" : "Second";
                if (meshes[s].TriangleCount == 0)
                    return Fail(TerrainPolygonStatisticsStatus.InvalidInput, name + " has no triangles");
                string range = TerrainInputRange.Check(meshes[s], name);
                if (range != null)
                    return Fail(TerrainPolygonStatisticsStatus.OutOfRange, range);
                meshes[s] = Permuted(meshes[s], UpAxis);
                if (Stop())
                    return Fail(TerrainPolygonStatisticsStatus.Cancelled, "cancelled");
                if (TerrainVolumeDifference.XYOverlaps(meshes[s]) > 0)
                    return Fail(TerrainPolygonStatisticsStatus.NotHeightField, name + " overlaps itself in plan");
            }

            var rings = new Vector2d[Polygons.Count][][];
            for (int i = 0; i < Polygons.Count; ++i) {
                var p = Polygons[i];
                var list = new Vector2d[1 + p.Holes.Count][];
                for (int r = 0; r < list.Length; ++r)
                    list[r] = CleanRing(r == 0 ? p.Outer : p.Holes[r - 1]);
                rings[i] = list;
            }

            var frame = new Frame(meshes, rings, Datum);
            var surfaces = new Surface[meshes.Length];
            for (int s = 0; s < meshes.Length; ++s) {
                if (Stop())
                    return Fail(TerrainPolygonStatisticsStatus.Cancelled, "cancelled");
                surfaces[s] = new Surface(meshes[s], frame);
            }

            var results = new PolygonHeightStatistics[rings.Length];
            gParallel.ForEach(Interval1i.Range(rings.Length), i => {
                if (!Stop())
                    results[i] = Evaluate(rings[i], surfaces, frame);
            });
            if (Stop())
                return Fail(TerrainPolygonStatisticsStatus.Cancelled, "cancelled");

            Results = results;
            foreach (var r in results)
                if (r.Status != PolygonHeightStatisticsStatus.Ok)
                    return Fail(TerrainPolygonStatisticsStatus.PartialFailure, "at least one polygon is not Ok");
            Status = TerrainPolygonStatisticsStatus.Ok;
            return true;
        }

        // the up axis permuted to z by a cyclic permutation (exact, keeps the orientation and the ids)
        static DMesh3 Permuted(DMesh3 mesh, TerrainUpAxis up)
        {
            if (up == TerrainUpAxis.Z)
                return mesh;
            var copy = new DMesh3(mesh, false, false, false, false);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d v = copy.GetVertex(vid);
                copy.SetVertex(vid, up == TerrainUpAxis.Y ? new Vector3d(v.z, v.x, v.y) : new Vector3d(v.y, v.z, v.x));
            }
            return copy;
        }

        // the closing point and points repeated directly after themselves dropped
        static Vector2d[] CleanRing(Polygon2d polygon)
        {
            var list = new List<Vector2d>(polygon.VertexCount);
            for (int i = 0; i < polygon.VertexCount; ++i) {
                Vector2d v = polygon[i];
                if (list.Count == 0 || !Same(list[list.Count - 1], v))
                    list.Add(v);
            }
            while (list.Count > 1 && Same(list[0], list[list.Count - 1]))
                list.RemoveAt(list.Count - 1);
            return list.ToArray();
        }

        static bool Same(Vector2d a, Vector2d b) { return a.x == b.x && a.y == b.y; }
    }
}
