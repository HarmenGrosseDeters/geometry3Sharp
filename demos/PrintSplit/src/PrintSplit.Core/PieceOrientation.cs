using g3;

namespace PrintSplit.Core;

public sealed record FlatOrientation(
    bool FitsBuildVolume,
    Quaterniond Rotation,
    Vector3d Size,
    double BedContactArea,
    double OverhangFraction,
    Vector3d ChosenDownNormal,
    bool HasPinFacingDown);

/// <summary>
/// Computes principal cutting frames (via ContOrientedBox3) and chooses stable laid-flat orientations
/// (via cut faces, ConvexHull3 facets, OBB faces, and ConvexHull2 minimum-area XY alignment).
/// </summary>
public static class PieceOrientation
{
    public static (Vector3d U0, Vector3d U1, Vector3d U2, Vector3d Extents) ComputeCutFrame(DMesh3 mesh)
    {
        // Compute world AABB extents first.
        AxisAlignedBox3d worldBox = mesh.GetBounds();
        Vector3d worldExt = new(worldBox.Width, worldBox.Height, worldBox.Depth);
        double worldVol = worldExt.x * worldExt.y * worldExt.z;

        // Area-weighted vertex sampling for rotation-invariant PCA-OBB via ContOrientedBox3.
        Vector3d[] bestAxes = [Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ];
        double bestVol = worldVol;

        try
        {
            var pts = new List<Vector3d>(mesh.TriangleCount);
            var weights = new List<double>(mesh.TriangleCount);
            foreach (int tid in mesh.TriangleIndices())
            {
                double area = mesh.GetTriArea(tid);
                if (area > 0 && double.IsFinite(area))
                {
                    pts.Add(mesh.GetTriCentroid(tid));
                    weights.Add(area);
                }
            }

            if (pts.Count >= 4)
            {
                var obb = new ContOrientedBox3(pts, weights);
                if (obb.ResultValid)
                {
                    Vector3d ax = obb.Box.AxisX;
                    Vector3d ay = obb.Box.AxisY;
                    Vector3d az = obb.Box.AxisZ;
                    if (IsValidOrthonormalFrame(ax, ay, az))
                    {
                        Vector3d obbExt = MeasureExtents(mesh, ax, ay, az);
                        double obbVol = obbExt.x * obbExt.y * obbExt.z;
                        // Prefer OBB when it meaningfully tightens the bounding box (handles rotated parts);
                        // keep world axes on ties (within 1%) so axis-aligned parts stay exact.
                        if (obbVol < 0.99 * bestVol)
                        {
                            bestAxes = [ax.Normalized, ay.Normalized, az.Normalized];
                            bestVol = obbVol;
                        }
                    }
                }
            }
        }
        catch (Exception)
        {
            // Fall back cleanly to world axes if OBB fitting fails on degenerate inputs.
        }

        Vector3d ext = MeasureExtents(mesh, bestAxes[0], bestAxes[1], bestAxes[2]);
        var order = new (Vector3d axis, double len)[]
        {
            (bestAxes[0], ext.x),
            (bestAxes[1], ext.y),
            (bestAxes[2], ext.z)
        };
        Array.Sort(order, (a, b) => b.len.CompareTo(a.len));

        // Canonicalize signs and ensure right-handed frame.
        Vector3d u0 = CanonicalizeDirection(order[0].axis);
        Vector3d u1 = CanonicalizeDirection(order[1].axis);
        Vector3d u2 = u0.Cross(u1).Normalized;
        if (u2.LengthSquared < 0.5)
        {
            u0 = Vector3d.AxisX;
            u1 = Vector3d.AxisY;
            u2 = Vector3d.AxisZ;
            ext = MeasureExtents(mesh, u0, u1, u2);
            return (u0, u1, u2, ext);
        }

        Vector3d sortedExt = MeasureExtents(mesh, u0, u1, u2);
        return (u0, u1, u2, sortedExt);
    }

    public static bool FitsBuildVolume(
        DMesh3 piece,
        Vector3d buildVolume,
        IReadOnlyList<Vector3d>? preferredDownNormals = null,
        IReadOnlyList<Vector3d>? forbiddenDownNormals = null)
    {
        FlatOrientation flat = ChooseFlatOrientation(piece, buildVolume, preferredDownNormals, forbiddenDownNormals);
        return flat.FitsBuildVolume;
    }

    public static FlatOrientation ChooseFlatOrientation(
        DMesh3 piece,
        Vector3d buildVolume,
        IReadOnlyList<Vector3d>? preferredDownNormals = null,
        IReadOnlyList<Vector3d>? forbiddenDownNormals = null)
    {
        var candidates = new List<(Vector3d dir, bool isCutFace)>();
        void AddCandidate(Vector3d d, bool isCutFace)
        {
            double len = d.Length;
            if (!double.IsFinite(len) || len < 1e-12) return;
            Vector3d u = d / len;
            for (int i = 0; i < candidates.Count; i++)
            {
                if (candidates[i].dir.Dot(u) > 0.9995)
                {
                    if (isCutFace && !candidates[i].isCutFace)
                        candidates[i] = (candidates[i].dir, true);
                    return;
                }
            }
            candidates.Add((u, isCutFace));
        }

        // 1. Cut faces (flat by construction).
        if (preferredDownNormals != null)
        {
            foreach (Vector3d n in preferredDownNormals)
                AddCandidate(n, isCutFace: true);
        }

        // 2. Principal OBB faces.
        (Vector3d u0, Vector3d u1, Vector3d u2, _) = ComputeCutFrame(piece);
        AddCandidate(-u2, false);
        AddCandidate(u2, false);
        AddCandidate(-u1, false);
        AddCandidate(u1, false);
        AddCandidate(-u0, false);
        AddCandidate(u0, false);

        // 3. World axis faces.
        AddCandidate(-Vector3d.AxisZ, false);
        AddCandidate(Vector3d.AxisZ, false);
        AddCandidate(-Vector3d.AxisY, false);
        AddCandidate(Vector3d.AxisY, false);
        AddCandidate(-Vector3d.AxisX, false);
        AddCandidate(Vector3d.AxisX, false);

        // 4. Largest facets of exact 3D convex hull (ConvexHull3) for organic/oblique parts.
        AddConvexHullFacetCandidates(piece, AddCandidate, maxFacets: 10);

        Vector3d[] verts = new Vector3d[piece.VertexCount];
        int vi = 0;
        foreach (int vid in piece.VertexIndices())
            verts[vi++] = piece.GetVertex(vid);

        double totalArea = 0;
        var triData = new List<(Vector3d a, Vector3d b, Vector3d c, Vector3d n, double area)>(piece.TriangleCount);
        foreach (int tid in piece.TriangleIndices())
        {
            Index3i t = piece.GetTriangle(tid);
            double area = piece.GetTriArea(tid);
            if (area <= 0) continue;
            totalArea += area;
            triData.Add((piece.GetVertex(t.a), piece.GetVertex(t.b), piece.GetVertex(t.c), piece.GetTriNormal(tid), area));
        }

        double diag = Math.Max(1e-9, piece.GetBounds().DiagonalLength);
        double overhangThreshold = -Math.Cos(45.0 * Math.PI / 180.0);

        FlatOrientation? bestFitting = null;
        double bestFitScore = double.NegativeInfinity;

        FlatOrientation? bestFallback = null;
        double bestFallbackOverflow = double.PositiveInfinity;

        foreach (var (downDir, isCutFace) in candidates)
        {
            bool hasPinDown = false;
            if (forbiddenDownNormals != null)
            {
                foreach (Vector3d fn in forbiddenDownNormals)
                {
                    if (fn.Length > 1e-12 && downDir.Dot(fn.Normalized) > 0.90)
                    {
                        hasPinDown = true;
                        break;
                    }
                }
            }

            Quaterniond qDown = RotationFromTo(downDir, -Vector3d.AxisZ);
            (Quaterniond qTotal, Vector3d size, bool fits, double overflow) = AlignXYToBuildVolume(verts, qDown, buildVolume);

            // Compute bed contact area and overhang fraction in the rotated frame.
            double zMin = double.PositiveInfinity;
            for (int i = 0; i < verts.Length; i++)
            {
                double z = (qTotal * verts[i]).z;
                if (z < zMin) zMin = z;
            }
            double bedTol = Math.Max(1e-3, 1e-4 * diag);
            double bedArea = 0;
            double overhangArea = 0;
            foreach (var tri in triData)
            {
                Vector3d rn = qTotal * tri.n;
                if (rn.z < -0.995)
                {
                    double za = (qTotal * tri.a).z;
                    double zb = (qTotal * tri.b).z;
                    double zc = (qTotal * tri.c).z;
                    if (za <= zMin + bedTol && zb <= zMin + bedTol && zc <= zMin + bedTol)
                    {
                        bedArea += tri.area;
                        continue;
                    }
                }
                if (rn.z < overhangThreshold)
                    overhangArea += tri.area;
            }

            double overhangFrac = totalArea > 0 ? overhangArea / totalArea : 0;
            var candidate = new FlatOrientation(fits, qTotal, size, bedArea, overhangFrac, downDir, hasPinDown);

            if (fits)
            {
                // Higher score is better: strongly avoid pin-down, reward large flat bed contact, low overhang, low height, and cut faces.
                double bedShare = totalArea > 0 ? bedArea / totalArea : 0;
                double heightPenalty = size.z / Math.Max(1e-9, buildVolume.z);
                double score =
                    (hasPinDown ? -1000.0 : 0.0) +
                    (isCutFace && !hasPinDown ? 1.5 : 0.0) +
                    5.0 * bedShare -
                    2.5 * overhangFrac -
                    0.5 * heightPenalty;

                if (score > bestFitScore)
                {
                    bestFitScore = score;
                    bestFitting = candidate;
                }
            }
            else if (overflow < bestFallbackOverflow)
            {
                bestFallbackOverflow = overflow;
                bestFallback = candidate;
            }
        }

        return bestFitting ?? bestFallback ?? new FlatOrientation(false, Quaterniond.Identity, piece.GetBounds().Diagonal, 0, 0, -Vector3d.AxisZ, false);
    }

    private static (Quaterniond qTotal, Vector3d size, bool fits, double overflow) AlignXYToBuildVolume(
        Vector3d[] verts,
        Quaterniond qDown,
        Vector3d buildVolume)
    {
        var pts2 = new Vector2d[verts.Length];
        double zMin = double.PositiveInfinity, zMax = double.NegativeInfinity;
        for (int i = 0; i < verts.Length; i++)
        {
            Vector3d r = qDown * verts[i];
            pts2[i] = new Vector2d(r.x, r.y);
            if (r.z < zMin) zMin = r.z;
            if (r.z > zMax) zMax = r.z;
        }
        double h = Math.Max(0, zMax - zMin);

        // Candidate Z-rotation angles: 0, 90 deg, plus every edge angle of the 2D convex hull (ConvexHull2).
        var angles = new List<double> { 0.0, Math.PI * 0.5 };
        try
        {
            if (pts2.Length >= 3)
            {
                var hull2 = new ConvexHull2(pts2, 1e-12, QueryNumberType.QT_DOUBLE);
                if (hull2.Dimension == 2 && hull2.HullIndices != null && hull2.HullIndices.Length >= 3)
                {
                    int[] hi = hull2.HullIndices;
                    for (int i = 0; i < hi.Length; i++)
                    {
                        Vector2d a = pts2[hi[i]];
                        Vector2d b = pts2[hi[(i + 1) % hi.Length]];
                        Vector2d e = b - a;
                        if (e.LengthSquared > 1e-24)
                        {
                            double ang = -Math.Atan2(e.y, e.x);
                            angles.Add(ang);
                            angles.Add(ang + Math.PI * 0.5);
                        }
                    }
                }
            }
        }
        catch (Exception)
        {
            // Keep default 0 / 90 degree candidates.
        }

        // Deduplicate angles within 1e-4 rad.
        var uniqueAngles = new List<double>();
        foreach (double raw in angles)
        {
            double a = raw % Math.PI;
            if (a < 0) a += Math.PI;
            bool dup = false;
            foreach (double u in uniqueAngles)
            {
                if (Math.Abs(u - a) < 1e-4 || Math.Abs(Math.Abs(u - a) - Math.PI) < 1e-4)
                {
                    dup = true;
                    break;
                }
            }
            if (!dup) uniqueAngles.Add(a);
        }

        double bestAngle = 0.0;
        Vector3d bestSize = Vector3d.Zero;
        bool anyFits = false;
        double bestArea = double.PositiveInfinity;
        double bestOverflow = double.PositiveInfinity;
        const double eps = 1e-7;

        foreach (double ang in uniqueAngles)
        {
            double c = Math.Cos(ang), s = Math.Sin(ang);
            double xMin = double.PositiveInfinity, xMax = double.NegativeInfinity;
            double yMin = double.PositiveInfinity, yMax = double.NegativeInfinity;
            for (int i = 0; i < pts2.Length; i++)
            {
                double rx = c * pts2[i].x - s * pts2[i].y;
                double ry = s * pts2[i].x + c * pts2[i].y;
                if (rx < xMin) xMin = rx;
                if (rx > xMax) xMax = rx;
                if (ry < yMin) yMin = ry;
                if (ry > yMax) yMax = ry;
            }

            double w = Math.Max(0, xMax - xMin);
            double d = Math.Max(0, yMax - yMin);

            // Check both ang (w x d) and ang + 90 deg (d x w).
            for (int rot90 = 0; rot90 < 2; rot90++)
            {
                double curW = rot90 == 0 ? w : d;
                double curD = rot90 == 0 ? d : w;
                double curAng = rot90 == 0 ? ang : ang + Math.PI * 0.5;

                bool fits = curW <= buildVolume.x + eps && curD <= buildVolume.y + eps && h <= buildVolume.z + eps;
                double ov = Math.Max(0, curW - buildVolume.x) + Math.Max(0, curD - buildVolume.y) + Math.Max(0, h - buildVolume.z);
                double area = curW * curD;

                if (fits)
                {
                    if (!anyFits || area < bestArea - 1e-6)
                    {
                        anyFits = true;
                        bestArea = area;
                        bestOverflow = 0;
                        bestAngle = curAng;
                        bestSize = new Vector3d(curW, curD, h);
                    }
                }
                else if (!anyFits && ov < bestOverflow - 1e-9)
                {
                    bestOverflow = ov;
                    bestAngle = curAng;
                    bestSize = new Vector3d(curW, curD, h);
                }
            }
        }

        Quaterniond qZ = new Quaterniond(Vector3d.AxisZ, bestAngle * MathUtil.Rad2Deg);
        Quaterniond qTotal = qZ * qDown;
        return (qTotal, bestSize, anyFits, bestOverflow);
    }

    private static void AddConvexHullFacetCandidates(DMesh3 piece, Action<Vector3d, bool> add, int maxFacets)
    {
        try
        {
            var pts = new List<Vector3d>(piece.VertexCount);
            foreach (int vid in piece.VertexIndices())
                pts.Add(piece.GetVertex(vid));
            if (pts.Count < 4) return;

            var hull = new ConvexHull3(pts);
            if (!hull.Compute() || hull.Result == null || hull.Result.TriangleCount == 0)
                return;

            // Group coplanar hull triangles by normal direction and sum areas.
            var facets = new List<(Vector3d normal, double area)>();
            foreach (int tid in hull.Result.TriangleIndices())
            {
                Vector3d n = hull.Result.GetTriNormal(tid);
                double a = hull.Result.GetTriArea(tid);
                if (a <= 0 || n.LengthSquared < 0.5) continue;

                int found = -1;
                for (int i = 0; i < facets.Count; i++)
                {
                    if (facets[i].normal.Dot(n) > 0.999)
                    {
                        found = i;
                        break;
                    }
                }
                if (found >= 0)
                    facets[found] = (facets[found].normal, facets[found].area + a);
                else
                    facets.Add((n, a));
            }

            facets.Sort((a, b) => b.area.CompareTo(a.area));
            for (int i = 0; i < Math.Min(maxFacets, facets.Count); i++)
                add(facets[i].normal, false);
        }
        catch (Exception)
        {
            // ConvexHull3 is optional enhancement for oblique resting faces.
        }
    }

    public static Quaterniond RotationFromTo(Vector3d fromUnit, Vector3d toUnit)
    {
        Vector3d f = fromUnit.Normalized;
        Vector3d t = toUnit.Normalized;
        double dot = f.Dot(t);
        if (dot >= 1.0 - 1e-12)
            return Quaterniond.Identity;
        if (dot <= -1.0 + 1e-12)
        {
            Vector3d ortho = Math.Abs(f.x) < 0.9 ? Vector3d.AxisX.Cross(f).Normalized : Vector3d.AxisY.Cross(f).Normalized;
            return new Quaterniond(ortho, 180.0);
        }
        Vector3d axis = f.Cross(t).Normalized;
        double angleDeg = Math.Acos(Math.Clamp(dot, -1.0, 1.0)) * MathUtil.Rad2Deg;
        return new Quaterniond(axis, angleDeg);
    }

    public static Vector3d MeasureExtents(DMesh3 mesh, Vector3d u0, Vector3d u1, Vector3d u2)
    {
        double min0 = double.PositiveInfinity, max0 = double.NegativeInfinity;
        double min1 = double.PositiveInfinity, max1 = double.NegativeInfinity;
        double min2 = double.PositiveInfinity, max2 = double.NegativeInfinity;
        foreach (int vid in mesh.VertexIndices())
        {
            Vector3d v = mesh.GetVertex(vid);
            double p0 = v.Dot(u0), p1 = v.Dot(u1), p2 = v.Dot(u2);
            if (p0 < min0) min0 = p0; if (p0 > max0) max0 = p0;
            if (p1 < min1) min1 = p1; if (p1 > max1) max1 = p1;
            if (p2 < min2) min2 = p2; if (p2 > max2) max2 = p2;
        }
        return new Vector3d(
            Math.Max(0, max0 - min0),
            Math.Max(0, max1 - min1),
            Math.Max(0, max2 - min2));
    }

    private static bool IsValidOrthonormalFrame(Vector3d a, Vector3d b, Vector3d c)
    {
        if (!a.IsFinite || !b.IsFinite || !c.IsFinite) return false;
        if (a.LengthSquared < 0.5 || b.LengthSquared < 0.5 || c.LengthSquared < 0.5) return false;
        Vector3d ua = a.Normalized, ub = b.Normalized, uc = c.Normalized;
        return Math.Abs(ua.Dot(ub)) < 1e-4 && Math.Abs(ub.Dot(uc)) < 1e-4 && Math.Abs(uc.Dot(ua)) < 1e-4;
    }

    private static Vector3d CanonicalizeDirection(Vector3d v)
    {
        Vector3d u = v.Normalized;
        // Make largest-magnitude component positive for determinism.
        double ax = Math.Abs(u.x), ay = Math.Abs(u.y), az = Math.Abs(u.z);
        if (ax >= ay && ax >= az) return u.x < 0 ? -u : u;
        if (ay >= ax && ay >= az) return u.y < 0 ? -u : u;
        return u.z < 0 ? -u : u;
    }
}
