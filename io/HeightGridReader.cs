using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;

namespace g3
{
    /// <summary> Outcome of reading a height grid (<see cref="HeightGridReader"/>). </summary>
    public enum HeightGridStatus
    {
        Ok = 0,
        /// <summary> the file could not be opened or read </summary>
        IoError,
        /// <summary> no points / no values </summary>
        EmptyInput,
        /// <summary> XYZ: a line that is not "x y z" with finite x, y and a number or NaN as z </summary>
        BadLine,
        /// <summary> ESRI ASCII: a missing, repeated, unknown (a non-numeric token where the values should start) or invalid header entry </summary>
        BadHeader,
        /// <summary> ESRI ASCII: a data value that is not a number </summary>
        BadValue,
        /// <summary> XYZ: the points are not on one regular grid (spacing varies, or a point is off the nodes) </summary>
        NotOnGrid,
        /// <summary> the node spacing in x and y differs (cells must be square; <see cref="HeightGridReadOptions.GridTolerance"/>), or a cell size is given twice and differs </summary>
        NonSquareCells,
        /// <summary> XYZ: two points on the same node </summary>
        DuplicateNode,
        /// <summary> XYZ: the grid would have far more nodes than points (the points do not form a raster) </summary>
        TooSparse,
        /// <summary> the grid would have more nodes than <see cref="HeightGridReadOptions.MaxNodes"/> </summary>
        TooLarge,
        /// <summary> XYZ: fewer than two different x or y values, so that no spacing exists </summary>
        TooSmall,
        /// <summary> ESRI ASCII: fewer values than ncols * nrows </summary>
        Truncated,
        /// <summary> ESRI ASCII: more values than ncols * nrows </summary>
        ExtraData,
        /// <summary> GeoTIFF: unsupported compression, predictor, sample format, bit depth, multi-band, rotation, or BigTIFF </summary>
        UnsupportedFormat,
        /// <summary> GeoTIFF: the requested <see cref="HeightGridReadOptions.CellWindow"/> is empty or extends outside the raster </summary>
        InvalidWindow
    }

    public struct HeightGridReadResult
    {
        public HeightGridStatus Status;
        /// <summary> what is wrong, with the line number where there is one. If Ok: "", or what a caller should know about the
        /// grid (no node has a height, content of the file that was not used); several notes are separated by "; " </summary>
        public string Message;
        /// <summary> the grid if Status is Ok, else null </summary>
        public HeightGrid Grid;
        /// <summary> GeoTIFF: the file says that its positions are geographic (GTModelTypeGeoKey = 2): X0, Y0 and CellSize of
        /// <see cref="Grid"/> are angles of longitude and latitude, normally degrees, while the heights are lengths. Nothing is
        /// converted. Reproject such a grid before TINs, slopes, lines or volumes, which need x, y and z in one unit. False if the
        /// file does not say it; XYZ and ESRI ASCII files cannot say it. </summary>
        public bool GeographicPositions;
        public bool Ok { get { return Status == HeightGridStatus.Ok; } }

        public static HeightGridReadResult Fail(HeightGridStatus status, string message)
        {
            return new HeightGridReadResult() { Status = status, Message = message };
        }

        /// <summary> an Ok result; the Message says if no node has a height, after the notes of the caller </summary>
        internal static HeightGridReadResult Success(HeightGrid grid, double[] z, string notes = "")
        {
            bool empty = true;
            for (int k = 0; k < z.Length && empty; ++k) empty = double.IsNaN(z[k]);
            if (empty)
                notes = (notes.Length == 0 ? "" : notes + "; ") + "no node has a height: all " + z.Length + " values are no data";
            return new HeightGridReadResult() { Status = HeightGridStatus.Ok, Message = notes, Grid = grid };
        }
    }

    /// <summary>
    /// Rectangular sub-region of a height grid file in cell (node) indices: columns <c>[StartX, StartX + CountX)</c>
    /// west-to-east and rows <c>[StartY, StartY + CountY)</c> south-to-north, matching <see cref="HeightGrid"/>
    /// indexing where <c>(0, 0)</c> is the southwest node.
    /// </summary>
    public struct HeightGridCellWindow : IEquatable<HeightGridCellWindow>
    {
        public int StartX;
        public int StartY;
        public int CountX;
        public int CountY;

        public HeightGridCellWindow(int startX, int startY, int countX, int countY)
        {
            StartX = startX;
            StartY = startY;
            CountX = countX;
            CountY = countY;
        }

        public bool Equals(HeightGridCellWindow other)
        {
            return StartX == other.StartX && StartY == other.StartY
                && CountX == other.CountX && CountY == other.CountY;
        }

        public override bool Equals(object obj) { return obj is HeightGridCellWindow other && Equals(other); }

        public override int GetHashCode()
        {
            unchecked {
                int h = StartX;
                h = (h * 397) ^ StartY;
                h = (h * 397) ^ CountX;
                h = (h * 397) ^ CountY;
                return h;
            }
        }

        public static bool operator ==(HeightGridCellWindow a, HeightGridCellWindow b) { return a.Equals(b); }
        public static bool operator !=(HeightGridCellWindow a, HeightGridCellWindow b) { return !a.Equals(b); }

        public override string ToString()
        {
            return "[" + StartX + ".." + (StartX + (long)CountX - 1) + ", " + StartY + ".." + (StartY + (long)CountY - 1) + "] (" + CountX + "x" + CountY + ")";
        }
    }

    public class HeightGridReadOptions
    {
        /// <summary> a height equal to this is no data (NaN in the grid). XYZ files have no header for it; ESRI ASCII
        /// takes NODATA_value from its header, and this value is used if the header has none (or nan). null: none. </summary>
        public double? NoDataValue = null;
        /// <summary> the largest number of grid nodes read (guards memory). When <see cref="CellWindow"/> is set on a GeoTIFF,
        /// this limit applies to the window's node count rather than the whole file. Without a window, a GeoTIFF read from a
        /// file or stream may have at most 8 bytes per node of it, plus 16 MB. </summary>
        public long MaxNodes = 1L << 26;     // (capped at 2^27 whatever is set: arrays stay below 1 GB, and below the 2 GB limit of .NET Framework)
        /// <summary> GeoTIFF: optional rectangular cell (node) window to read instead of the whole raster. Columns run
        /// west-to-east and rows run south-to-north (matching <see cref="HeightGrid"/> node indices). Only strips or tiles
        /// touching the window are decoded, and <see cref="MaxNodes"/> applies to the window. Null reads the entire raster. </summary>
        public HeightGridCellWindow? CellWindow = null;
        /// <summary> XYZ: a grid with more than this many nodes per point read (and more than 1024) is rejected as TooSparse </summary>
        public int MaxNodesPerPoint = 64;
        /// <summary> XYZ and GeoTIFF: node positions may differ from the regular square lattice by this fraction of the cell size. That holds for the far end of the
        /// grid too: cells that are 1 by 1.0001 are square for 10 nodes, and are not for 10,000 </summary>
        public double GridTolerance = 1e-3;
        /// <summary> XYZ: the most points read (guards memory: about 100 bytes per point) </summary>
        public long MaxPoints = 1L << 26;
        /// <summary> XYZ: the longest line read; a longer one is a BadLine </summary>
        public int MaxLineLength = 4096;
    }

    /// <summary>
    /// Readers for height grids (DGM / DTM rasters). Heights are node values: node (i, j) of the <see cref="HeightGrid"/>
    /// is a point of the file (XYZ) or the center of a raster cell (ESRI ASCII). All readers return a status instead of
    /// throwing on bad input.
    /// <list type="bullet">
    /// <item>XYZ ASCII: one point per line, "x y z" separated by blanks, tabs, commas or semicolons (further columns are
    /// ignored; empty lines and lines starting with # are skipped). Numbers have a decimal point: a comma beside another separator that has no blank after it
    /// and no decimal point in the field before it may be a decimal comma ("1;2;3,5", "1.234,5"), and the line is a BadLine,
    /// unless such commas separate all of the first three columns ("1,2,3;4"). A line with an empty field ("1;2;;4") is a BadLine too. The points need not be sorted. They must lie on
    /// one regular square lattice; nodes without a point are NaN (gaps). Otherwise the status says why not.</item>
    /// <item>ESRI ASCII Grid (.asc): the header ncols, nrows, xllcorner | xllcenter, yllcorner | yllcenter, cellsize
    /// (or dx = dy), optional NODATA_value, then nrows rows of ncols values, north row first.</item>
    /// <item>GeoTIFF (.tif / .tiff): uncompressed, LZW, or Deflate-compressed (including floating-point Predictor = 3)
    /// 32-bit or 64-bit IEEE floating-point single-band rasters (stripped or tiled), with optional sub-region reading via
    /// <see cref="HeightGridReadOptions.CellWindow"/>, ModelPixelScaleTag + ModelTiepointTag or axis-aligned
    /// ModelTransformationTag, and optional GDAL_NODATA / GTRasterTypeGeoKey; geographic positions are reported
    /// (<see cref="HeightGridReadResult.GeographicPositions"/>).</item>
    /// </list>
    /// </summary>
    public static class HeightGridReader
    {
        static readonly char[] Separators = { ' ', '\t', ',', ';', '\r' };

        public static HeightGridReadResult ReadXyzFile(string path, HeightGridReadOptions options = null)
        {
            try {
                using (var reader = new StreamReader(path))
                    return ReadXyz(reader, options);
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, e.Message);
            }
        }

        public static HeightGridReadResult ReadEsriAsciiFile(string path, HeightGridReadOptions options = null)
        {
            try {
                using (var reader = new StreamReader(path))
                    return ReadEsriAscii(reader, options);
            } catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException) {
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, e.Message);
            }
        }

        /// <summary>
        /// Reads a single-band floating-point GeoTIFF DEM file into a <see cref="HeightGrid"/>.
        /// </summary>
        public static HeightGridReadResult ReadGeoTiffFile(string path, HeightGridReadOptions options = null)
        {
            return GeoTiffReader.ReadFile(path, options);
        }

        /// <summary>
        /// Reads a single-band floating-point GeoTIFF DEM from <paramref name="stream"/>.
        /// </summary>
        public static HeightGridReadResult ReadGeoTiff(Stream stream, HeightGridReadOptions options = null)
        {
            return GeoTiffReader.Read(stream, options);
        }

        /// <summary>
        /// Reads a single-band floating-point GeoTIFF DEM from an in-memory buffer <paramref name="bytes"/>.
        /// </summary>
        public static HeightGridReadResult ReadGeoTiff(byte[] bytes, HeightGridReadOptions options = null)
        {
            return GeoTiffReader.Read(bytes, options);
        }

        static bool TryNumber(string s, out double v)
        {
            return MeshIOUtil.TryParseDouble(s, out v);
        }

        // ---------------------------------------------------------------- XYZ

        public static HeightGridReadResult ReadXyz(TextReader reader, HeightGridReadOptions options = null)
        {
            if (reader == null) throw new ArgumentNullException(nameof(reader));
            if (options == null) options = new HeightGridReadOptions();
            if (options.CellWindow.HasValue)
                return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "CellWindow is only supported for GeoTIFF");
            var px = new List<double>(); var py = new List<double>(); var pz = new List<double>();
            int lineNo = 0;
            var sb = new StringBuilder();
            try {
                while (true) {
                    int c;
                    sb.Clear();
                    bool tooLong = false;
                    while ((c = reader.Read()) >= 0 && c != '\n') {
                        if (sb.Length < options.MaxLineLength) sb.Append((char)c); else tooLong = true;
                    }
                    if (c < 0 && sb.Length == 0 && !tooLong) break;
                    ++lineNo;
                    if (tooLong)
                        return HeightGridReadResult.Fail(HeightGridStatus.BadLine, "line " + lineNo + " is longer than " + options.MaxLineLength + " characters");
                    string line = sb.ToString();
                    string[] t = line.Split(Separators, StringSplitOptions.RemoveEmptyEntries);
                    if (t.Length == 0 || t[0][0] == '#') continue;
                    string unclear = UnclearSeparator(line);
                    if (unclear != null)
                        return HeightGridReadResult.Fail(HeightGridStatus.BadLine, "line " + lineNo + " " + unclear);
                    double x, y, z;
                    if (t.Length < 3 || !TryNumber(t[0], out x) || !TryNumber(t[1], out y) || !TryNumber(t[2], out z)
                        || double.IsNaN(x) || double.IsInfinity(x) || double.IsNaN(y) || double.IsInfinity(y) || double.IsInfinity(z))
                        return HeightGridReadResult.Fail(HeightGridStatus.BadLine, "line " + lineNo + " is not 'x y z' with finite x and y");
                    if (px.Count >= options.MaxPoints)
                        return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, "more than " + options.MaxPoints + " points");
                    px.Add(x); py.Add(y);
                    pz.Add(options.NoDataValue.HasValue && z == options.NoDataValue.Value ? double.NaN : z);
                    if (c < 0) break;
                }
            } catch (IOException e) {
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, e.Message);
            }
            int n = px.Count;
            if (n == 0)
                return HeightGridReadResult.Fail(HeightGridStatus.EmptyInput, "no points");

            double x0, dx, y0, dy;
            int nx, ny;
            if (!Lattice(px, options.GridTolerance, out x0, out dx, out nx, out string errX))
                return HeightGridReadResult.Fail(errX == null ? HeightGridStatus.TooSmall : HeightGridStatus.NotOnGrid, errX ?? "fewer than two different x values: no grid spacing");
            if (!Lattice(py, options.GridTolerance, out y0, out dy, out ny, out string errY))
                return HeightGridReadResult.Fail(errY == null ? HeightGridStatus.TooSmall : HeightGridStatus.NotOnGrid, errY ?? "fewer than two different y values: no grid spacing");
            if (Math.Abs(dx - dy) > options.GridTolerance * Math.Max(dx, dy))
                return HeightGridReadResult.Fail(HeightGridStatus.NonSquareCells, "spacing " + dx.ToString("R", CultureInfo.InvariantCulture) + " in x, " + dy.ToString("R", CultureInfo.InvariantCulture) + " in y");

            long nodes = (long)nx * ny;
            if (nodes > Math.Max(1024L, (long)options.MaxNodesPerPoint * n))
                return HeightGridReadResult.Fail(HeightGridStatus.TooSparse, n + " points on " + nx + " x " + ny + " nodes");
            if (nodes > Math.Min(options.MaxNodes, 1L << 27))
                return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, nx + " x " + ny + " nodes exceed MaxNodes " + options.MaxNodes);

            // one cell size for both directions: a small difference of the spacings adds up over the grid
            double cell = nx >= ny ? dx : dy, gridX0 = x0, gridY0 = y0;
            double size = 0;        // (the rounding of the largest coordinate is in the spacing too)
            for (int k = 0; k < n; ++k) size = Math.Max(size, Math.Max(Math.Abs(px[k]), Math.Abs(py[k])));
            double tol = options.GridTolerance * cell + 4 * size * 2.220446049250313e-16;
            if (!FitsCell(px, ref gridX0, dx, cell, tol) || !FitsCell(py, ref gridY0, dy, cell, tol))
                cell = CommonCell(px, x0, dx, py, y0, dy, tol, out gridX0, out gridY0);
            if (double.IsNaN(cell))
                return HeightGridReadResult.Fail(HeightGridStatus.NonSquareCells, "spacing " + dx.ToString("R", CultureInfo.InvariantCulture) + " in x, " + dy.ToString("R", CultureInfo.InvariantCulture)
                    + " in y: over " + nx + " x " + ny + " nodes this is more than GridTolerance");

            double[] zs = new double[nodes];
            for (long k = 0; k < nodes; ++k) zs[k] = double.NaN;
            var seen = new BitArray((int)nodes);
            for (int k = 0; k < n; ++k) {
                int i = MathUtil.ToIntSaturating(Math.Round((px[k] - x0) / dx)), j = MathUtil.ToIntSaturating(Math.Round((py[k] - y0) / dy));
                int idx = i + nx * j;
                if (seen[idx])
                    return HeightGridReadResult.Fail(HeightGridStatus.DuplicateNode, "two points at node (" + i + ", " + j + ")");
                seen[idx] = true;
                zs[idx] = pz[k];
            }
            return HeightGridReadResult.Success(new HeightGrid(zs, nx, ny, gridX0, gridY0, cell), zs);
        }

        /// <summary>
        /// null, or what makes the first three fields of a line unclear: a comma that may be a decimal comma, because other separators are there too, no blank follows it
        /// and the field has no decimal point (1.234,5 can be a number with a thousands point, 1234.500,5 cannot), or an empty field between commas or semicolons, whose
        /// place a later column would take
        /// </summary>
        static string UnclearSeparator(string line)
        {
            line = line.Trim(' ', '\t', '\r');
            bool inField = false, afterSeparator = true;        // (afterSeparator: only blanks since the last comma or semicolon, or since the start)
            int fields = 0, commas = 0, start = 0, point = -1;  // (commas: fields that are followed by a plain comma)
            string unclear = null;
            for (int k = 0; k < line.Length && fields < 3; ++k) {
                char c = line[k];
                if (Array.IndexOf(Separators, c) < 0) {
                    if (inField == false) {
                        start = (c == '-' || c == '+') ? k + 1 : k;
                        point = -1;
                    }
                    if (c == '.')
                        point = k;
                    inField = true;
                    afterSeparator = false;
                    continue;
                }
                if (c == ',' && k + 1 < line.Length && Array.IndexOf(Separators, line[k + 1]) < 0) {
                    if (inField)
                        ++commas;
                    if (inField == false || point < 0 || (k - point == 4 && point - start <= 3))
                        unclear = "has a comma without a blank after it beside other separators (decimal commas?)";
                }
                if (inField)
                    ++fields;
                if (c == ',' || c == ';') {
                    if (inField == false && afterSeparator)
                        return "has an empty field";
                    afterSeparator = true;
                }
                inField = false;
                // (a number has one decimal comma at most, so with two of them the commas separate)
                if (fields == 2 && commas == 2)
                    return null;
            }
            return unclear;
        }

        /// <summary>
        /// True if all values lie within tol of a lattice of spacing cell instead of their own step; origin is moved to the middle of the deviations if that is
        /// needed (values with jitter)
        /// </summary>
        static bool FitsCell(List<double> v, ref double origin, double step, double cell, double tol)
        {
            if (step == cell) return true;
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            foreach (double u in v) {
                double at = u - origin - Math.Round((u - origin) / step) * cell;
                lo = Math.Min(lo, at); hi = Math.Max(hi, at);
            }
            if (hi <= tol && -lo <= tol) return true;
            origin += lo + 0.5 * (hi - lo);
            return hi - lo <= 2 * tol;
        }

        /// <summary>
        /// The cell size with the smallest deviation from both lattices, with their origins; NaN if that is more than tol. For coordinates that are rounded by nearly the
        /// tolerance: the spacing between the ends of one direction holds the rounding of two values, which the other direction cannot bear as well
        /// </summary>
        static double CommonCell(List<double> px, double x0, double dx, List<double> py, double y0, double dy, double tol, out double gridX0, out double gridY0)
        {
            double[][] x = Extremes(px, x0, dx), y = Extremes(py, y0, dy);
            // (the spread of the deviations is a convex function of the cell size; each direction is best near its own spacing, so the best common one lies between them)
            double a = Math.Min(dx, dy), b = Math.Max(dx, dy);
            for (int k = 0; k < 100; ++k) {
                double c = a + (b - a) / 3, d = b - (b - a) / 3;
                if (Math.Max(Spread(x, c, out _), Spread(y, c, out _)) <= Math.Max(Spread(x, d, out _), Spread(y, d, out _))) b = d; else a = c;
            }
            double cell = 0.5 * (a + b);
            double sx = Spread(x, cell, out double midX), sy = Spread(y, cell, out double midY);
            gridX0 = x0 + midX; gridY0 = y0 + midY;
            return Math.Max(sx, sy) <= 2 * tol ? cell : double.NaN;
        }

        // per lattice position: the position, and the smallest and largest value there relative to the origin
        static double[][] Extremes(List<double> v, double origin, double step)
        {
            var at = new Dictionary<double, double[]>();
            foreach (double u in v) {
                double d = u - origin, position = Math.Round(d / step);
                if (at.TryGetValue(position, out double[] e)) { e[1] = Math.Min(e[1], d); e[2] = Math.Max(e[2], d); }
                else at[position] = new[] { position, d, d };
            }
            var list = new double[at.Count][];
            at.Values.CopyTo(list, 0);
            return list;
        }

        static double Spread(double[][] extremes, double cell, out double middle)
        {
            double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
            foreach (double[] e in extremes) { lo = Math.Min(lo, e[1] - e[0] * cell); hi = Math.Max(hi, e[2] - e[0] * cell); }
            middle = lo + 0.5 * (hi - lo);
            return hi - lo;
        }

        /// <summary>
        /// The regular lattice of one coordinate: origin = smallest value, count, and step = extent / (count - 1). The
        /// lattice position of each distinct value follows from its gap to the previous one in units of the typical
        /// gap (the smallest gap above the jitter), so that jitter within the tolerance does not
        /// accumulate. A lattice is recognised if adjacent positions occur somewhere; a position that no point shares
        /// with its neighbour column (eg x = 0, 2, 5) is not. False with error == null: fewer than two different
        /// values; with an error: not on a lattice.
        /// </summary>
        static bool Lattice(List<double> v, double tolerance, out double origin, out double step, out int count, out string error)
        {
            origin = 0; step = 0; count = 0; error = null;
            var set = new HashSet<double>(v);
            var u = new double[set.Count];
            set.CopyTo(u);
            Array.Sort(u);
            if (u.Length < 2) return false;
            var gaps = new double[u.Length - 1];
            for (int k = 1; k < u.Length; ++k) gaps[k - 1] = u[k] - u[k - 1];
            var sorted = (double[])gaps.Clone();
            Array.Sort(sorted);
            // typical gap: after the last jump in the sorted gaps by more than 0.25 / tolerance (jitter is at most 2 tolerance
            // of a cell, a real gap at least one cell), else the smallest gap
            double jump = Math.Max(20, 0.25 / Math.Max(tolerance, 1e-9));
            double[] candidates;
            double jumpTypical = sorted[0];
            for (int k = sorted.Length - 2; k >= 0; --k)
                if (sorted[k + 1] > jump * sorted[k]) { jumpTypical = sorted[k + 1]; break; }
            // (the smallest gap first: exact for clean data; the one after the last jump if jitter makes small gaps)
            // (a smallest gap below 2 tolerances of the jump's gap may be jitter: then that step is tried first, and the
            // smallest gap only as a fallback for data with a few far apart clusters, if the fine lattice is not absurd:
            // jittered values fit a lattice of their own spacing by chance)
            bool jitterLike = jumpTypical > sorted[0] && sorted[0] < 2 * tolerance * jumpTypical;
            if (jumpTypical > sorted[0] && !jitterLike)
                candidates = new[] { sorted[0], jumpTypical };
            else if (jitterLike)
                candidates = new[] { jumpTypical, sorted[0] };
            else
                candidates = new[] { sorted[0] };
            foreach (double typical in candidates) {
                bool fallback = jitterLike && typical == sorted[0];
                if (TryLattice(u, gaps, typical, tolerance, out origin, out step, out count, out error)) {
                    if (fallback && count > 64L * u.Length + 1024) {
                        error = "values are not on a lattice (jitter beyond the tolerance, or points of several far apart blocks)";
                        count = 0;
                        return false;
                    }
                    return true;
                }
            }
            return false;
        }

        static double MaxDeviation(double[] u, double[] pos, double origin, double step)
        {
            double worst = 0;
            for (int k = 0; k < u.Length; ++k)
                worst = Math.Max(worst, Math.Abs(u[k] - (origin + pos[k] * step)));
            return worst;
        }

        static bool TryLattice(double[] u, double[] gaps, double typical, double tolerance, out double origin, out double step, out int count, out string error)
        {
            origin = 0; step = 0; count = 0; error = null;
            var pos = new double[u.Length];
            double position = 0;
            for (int k = 1; k < u.Length; ++k) {
                position += Math.Round(gaps[k - 1] / typical);
                if (!(position < int.MaxValue - 1)) {
                    error = "values spread over more than 2^31 lattice positions";
                    return false;
                }
                pos[k] = position;
            }
            origin = u[0];
            double cells = pos[u.Length - 1];
            if (cells < 1) { error = "all values lie within one lattice position"; return false; }
            step = (u[u.Length - 1] - origin) / cells;
            double eps = 4 * Math.Max(Math.Abs(u[0]), Math.Abs(u[u.Length - 1])) * 2.220446049250313e-16;
            double tol = tolerance * step + eps;
            double worst = MaxDeviation(u, pos, origin, step);
            if (worst > tol) {
                // jittered data: the end points are off, fit all values (least squares of value against position)
                double mp = 0, mu = 0;
                for (int k = 0; k < u.Length; ++k) { mp += pos[k]; mu += u[k] - u[0]; }
                mp /= u.Length; mu /= u.Length;
                double spp = 0, spu = 0;
                for (int k = 0; k < u.Length; ++k) { spp += (pos[k] - mp) * (pos[k] - mp); spu += (pos[k] - mp) * (u[k] - u[0] - mu); }
                step = spu / spp;
                origin = u[0] + mu - step * mp;
                tol = tolerance * step + eps;
                worst = MaxDeviation(u, pos, origin, step);
            }
            // values that share a lattice position (spelling variants, jitter) lie within the tolerance of each other
            for (int k = 0, start = 0; step > 0 && k < u.Length; ++k) {
                if (pos[k] != pos[start]) start = k;
                if (u[k] - u[start] > tolerance * step + eps) { worst = double.PositiveInfinity; break; }
            }
            if (!(worst <= tol) || !(step > 0)) {
                error = "values are not on a lattice of spacing " + step.ToString("R", CultureInfo.InvariantCulture) + " (deviation " + worst.ToString("R", CultureInfo.InvariantCulture) + ")";
                return false;
            }
            count = MathUtil.ToIntSaturating(cells) + 1;
            return true;
        }

        // ---------------------------------------------------------------- ESRI ASCII

        sealed class Tokens
        {
            readonly TextReader r;
            readonly StringBuilder sb = new StringBuilder();
            public bool Overflow;       // the last token was longer than any number: it was cut
            public Tokens(TextReader reader) { r = reader; }
            public string Next()
            {
                sb.Clear();
                Overflow = false;
                int c;
                while ((c = r.Read()) >= 0 && char.IsWhiteSpace((char)c)) { }
                if (c < 0) return null;
                do {
                    sb.Append((char)c);
                    if (sb.Length > 1024) { Overflow = true; return sb.ToString(); }     // no number is this long: the callers reject it
                } while ((c = r.Read()) >= 0 && !char.IsWhiteSpace((char)c));
                return sb.ToString();
            }
        }

        static bool IsKey(string s)
        {
            switch (s.ToLowerInvariant()) {
                case "ncols": case "nrows": case "xllcorner": case "xllcenter": case "yllcorner": case "yllcenter":
                case "cellsize": case "dx": case "dy": case "nodata_value":
                    return true;
            }
            return false;
        }

        public static HeightGridReadResult ReadEsriAscii(TextReader reader, HeightGridReadOptions options = null)
        {
            if (reader == null) throw new ArgumentNullException(nameof(reader));
            if (options == null) options = new HeightGridReadOptions();
            if (options.CellWindow.HasValue)
                return HeightGridReadResult.Fail(HeightGridStatus.UnsupportedFormat, "CellWindow is only supported for GeoTIFF");
            var tokens = new Tokens(reader);
            var h = new Dictionary<string, double>();
            string tok;
            try {
                tok = tokens.Next();
                if (tok == null) return HeightGridReadResult.Fail(HeightGridStatus.EmptyInput, "empty file");
                if (tokens.Overflow) return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "a token is longer than 1024 characters");
                while (tok != null && IsKey(tok)) {
                    string key = tok.ToLowerInvariant();
                    string val = tokens.Next();
                    double v;
                    // (NODATA_value nan: the values without data are written as nan, which are no data anyway)
                    if (val == null || tokens.Overflow || !TryNumber(val, out v) || (double.IsNaN(v) && key != "nodata_value") || double.IsInfinity(v))
                        return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "header entry " + key + " has no valid number");
                    if (h.ContainsKey(key))
                        return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "header entry " + key + " is repeated");
                    h[key] = v;
                    tok = tokens.Next();
                    if (tokens.Overflow) return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "a token is longer than 1024 characters");
                }
            } catch (IOException e) {
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, e.Message);
            }

            double ncolsD, nrowsD;
            if (!h.TryGetValue("ncols", out ncolsD) || !h.TryGetValue("nrows", out nrowsD))
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "ncols / nrows missing");
            if (ncolsD < 1 || nrowsD < 1 || ncolsD != Math.Floor(ncolsD) || nrowsD != Math.Floor(nrowsD) || ncolsD > int.MaxValue || nrowsD > int.MaxValue)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "ncols / nrows must be positive integers");
            int nx = MathUtil.ToIntSaturating(ncolsD), ny = MathUtil.ToIntSaturating(nrowsD);
            long nodes = (long)nx * ny;
            if (nodes > Math.Min(options.MaxNodes, 1L << 27))
                return HeightGridReadResult.Fail(HeightGridStatus.TooLarge, nx + " x " + ny + " values exceed MaxNodes " + options.MaxNodes);

            double cell;
            if (h.TryGetValue("cellsize", out cell)) {
                double ddx, ddy;
                if ((h.TryGetValue("dx", out ddx) && ddx != cell) || (h.TryGetValue("dy", out ddy) && ddy != cell))
                    return HeightGridReadResult.Fail(HeightGridStatus.NonSquareCells, "cellsize and dx / dy differ");
            } else {
                double ddx, ddy;
                if (!h.TryGetValue("dx", out ddx) || !h.TryGetValue("dy", out ddy))
                    return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "cellsize missing");
                if (ddx != ddy)
                    return HeightGridReadResult.Fail(HeightGridStatus.NonSquareCells, "dx " + ddx.ToString("R", CultureInfo.InvariantCulture) + " differs from dy " + ddy.ToString("R", CultureInfo.InvariantCulture));
                cell = ddx;
            }
            if (!(cell > 0))
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "cellsize must be positive");

            double x0, y0, t;
            bool hasCornerX = h.TryGetValue("xllcorner", out t), hasCenterX = h.TryGetValue("xllcenter", out double cx);
            bool hasCornerY = h.TryGetValue("yllcorner", out double ty), hasCenterY = h.TryGetValue("yllcenter", out double cy);
            if (hasCornerX == hasCenterX || hasCornerY == hasCenterY)
                return HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "exactly one of xllcorner / xllcenter and one of yllcorner / yllcenter is needed");
            x0 = hasCenterX ? cx : t + cell / 2;
            y0 = hasCenterY ? cy : ty + cell / 2;

            double? noData = options.NoDataValue;
            if (h.TryGetValue("nodata_value", out double nd) && double.IsNaN(nd) == false) noData = nd;

            // the values grow with the input: a header that claims more than the file holds allocates nothing
            var vals = new List<double>((int)Math.Min(nodes, 1 << 16));
            try {
                while (vals.Count < nodes) {
                    if (tok == null)
                        return HeightGridReadResult.Fail(HeightGridStatus.Truncated, vals.Count + " of " + nodes + " values");
                    double v;
                    if (tokens.Overflow || !TryNumber(tok, out v) || double.IsInfinity(v))
                        return vals.Count == 0 && !tokens.Overflow
                            ? HeightGridReadResult.Fail(HeightGridStatus.BadHeader, "unknown header entry or no number where the values start: '" + (tok.Length > 32 ? tok.Substring(0, 32) : tok) + "'")
                            : HeightGridReadResult.Fail(HeightGridStatus.BadValue, "value " + (vals.Count + 1) + " is not a number");
                    vals.Add(noData.HasValue && v == noData.Value ? double.NaN : v);
                    tok = tokens.Next();
                }
                if (tok != null)
                    return HeightGridReadResult.Fail(HeightGridStatus.ExtraData, "more than " + nodes + " values");
            } catch (IOException e) {
                return HeightGridReadResult.Fail(HeightGridStatus.IoError, e.Message);
            }

            double[] z = new double[nodes];
            for (int r = 0; r < ny; ++r)                  // the file starts with the north row
                vals.CopyTo(r * nx, z, nx * (ny - 1 - r), nx);
            return HeightGridReadResult.Success(new HeightGrid(z, nx, ny, x0, y0, cell), z);
        }
    }
}
