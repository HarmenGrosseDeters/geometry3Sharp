using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net.Http;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using System.Xml;
using System.Xml.Linq;

namespace LigniteDesktop
{
    /// <summary> Single stratigraphic interval from a BoreholeML 3.0 log, sorted by depth from collar. </summary>
    public sealed class BoreholeInterval
    {
        public double FromM { get; init; }
        public double ToM { get; init; }
        public string RockCode { get; init; } = "";
        public string PrimaryLithology { get; init; } = "";
        public double PrimaryLithPctFrom { get; init; }
        public IReadOnlyList<string> ChronoStratigraphy { get; init; } = Array.Empty<string>();
        public string RockNameText { get; init; } = "";

        public double ThicknessM => ToM - FromM;

        public bool IsPrimaryLignite
        {
            get
            {
                if (!string.IsNullOrEmpty(RockCode))
                {
                    int comma = RockCode.IndexOf(',');
                    string first = (comma >= 0 ? RockCode.Substring(0, comma) : RockCode).Trim();
                    if (string.Equals(first, "BK", StringComparison.OrdinalIgnoreCase))
                        return true;
                }
                return string.Equals(PrimaryLithology, "Ko", StringComparison.Ordinal) && PrimaryLithPctFrom >= 40.0;
            }
        }
    }

    /// <summary> Parsed BoreholeML 3.0 borehole record (vertical collar + depth-sorted intervals). </summary>
    public sealed class BoreholeLog
    {
        public string Id { get; init; } = "";
        public string Bnum { get; init; } = "";
        public double Easting { get; init; }
        public double Northing { get; init; }
        public double CollarZ { get; init; }
        public double TotalLengthM { get; init; }
        public double MaxInclinationDeg { get; init; }
        public string CodingStandard { get; init; } = "";
        public int GapCount { get; init; }
        public int OverlapCount { get; init; }
        public bool WasUnsortedInXml { get; init; }
        public IReadOnlyList<BoreholeInterval> Intervals { get; init; } = Array.Empty<BoreholeInterval>();
    }

    /// <summary> Extracted main-seam roof and base pick in NHN elevation coordinates. </summary>
    public sealed class MainSeamPick
    {
        public string Bnum { get; init; } = "";
        public double X { get; init; }
        public double Y { get; init; }
        public double CollarZ { get; init; }
        public double RoofDepthM { get; init; }
        public double BaseDepthM { get; init; }
        public double RoofZ => CollarZ - RoofDepthM;
        public double BaseZ => CollarZ - BaseDepthM;
        public double ThicknessM => BaseDepthM - RoofDepthM;
        public string Stratigraphy { get; init; } = "";
    }

    /// <summary>
    /// Safe BoreholeML 3.0 XML parser and main-seam picker.
    /// Sorts intervals by depth (fixing out-of-order WFS XML) and tolerates uneven HY logs lacking a thick seam.
    /// Not validated for planning use: see <see cref="BoreholeSeamSurface"/> for the #3000 cross-validation status.
    /// Attribution: <see cref="Attribution"/> (<see cref="LicenseId"/>).
    /// </summary>
    public static class BoreholeMlParser
    {
        public const string Attribution = "© Geowissenschaftliche Daten: Bohrungen NRW @ Geologischer Dienst NRW, 2026";
        public const string LicenseId = "dl-de/by-2-0";
        public const string LicenseUrl = "https://www.govdata.de/dl-de/by-2-0";
        /// <summary> Maximum accepted XML document length in UTF-16 chars (~100x typical 43-164 KB logs). </summary>
        public const int MaxXmlChars = 16 * 1024 * 1024;

        static readonly XNamespace Bml = "http://www.infogeo.de/boreholeml/3.0";
        static readonly XNamespace Gml = "http://www.opengis.net/gml/3.2";
        static readonly XNamespace Gmd = "http://www.isotc211.org/2005/gmd";

        /// <summary> Parses a single BoreholeML 3.0 feature XML document (DTDs prohibited, size capped). </summary>
        public static BoreholeLog Parse(string xml)
        {
            if (xml == null || xml.Length == 0)
                throw new ArgumentException("BoreholeML XML is empty.", nameof(xml));
            if (xml.Length > MaxXmlChars)
                throw new InvalidDataException($"BoreholeML XML exceeds maximum length ({xml.Length} > {MaxXmlChars} chars).");
            if (string.IsNullOrWhiteSpace(xml))
                throw new ArgumentException("BoreholeML XML is empty.", nameof(xml));

            var settings = new XmlReaderSettings
            {
                DtdProcessing = DtdProcessing.Prohibit,
                XmlResolver = null,
                IgnoreComments = true,
                MaxCharactersInDocument = MaxXmlChars,
                MaxCharactersFromEntities = 0
            };
            XDocument doc;
            using (var sr = new StringReader(xml))
            using (var xr = XmlReader.Create(sr, settings))
                doc = XDocument.Load(xr);

            var bh = doc.Descendants(Bml + "Borehole").FirstOrDefault()
                ?? throw new InvalidDataException("No bml:Borehole element found in XML.");

            string id = (bh.Element(Bml + "id")?.Value ?? bh.Attribute(Gml + "id")?.Value ?? "").Trim();
            string bnum = id.StartsWith("DABO_", StringComparison.OrdinalIgnoreCase) ? id.Substring(5) : id;

            string posText = bh.Element(Bml + "location")?.Element(Gml + "Point")?.Element(Gml + "pos")?.Value?.Trim() ?? "";
            var posParts = posText.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
            if (posParts.Length < 3)
                throw new InvalidDataException($"Borehole {id}: missing 3D gml:pos coordinates.");

            double east = ParseDouble(posParts[0], "easting");
            double north = ParseDouble(posParts[1], "northing");
            double collarZ = ParseDouble(posParts[2], "collarZ");
            double totalLen = TryParseDouble(bh.Element(Bml + "totalLength")?.Value, out double tl) ? tl : 0.0;
            string coding = (bh.Element(Bml + "codingStandard")?.Value ?? "").Trim();

            double maxIncl = 0.0;
            foreach (var incEl in bh.Descendants(Bml + "inclination"))
            {
                if (TryParseDouble(incEl.Value, out double inc) && Math.Abs(inc) > maxIncl)
                    maxIncl = Math.Abs(inc);
            }

            var raw = new List<BoreholeInterval>();
            bool unsorted = false;
            double lastRawFrom = double.NegativeInfinity;

            foreach (var iv in bh.Descendants(Bml + "layer").Elements(Bml + "Interval"))
            {
                if (!TryParseDouble(iv.Element(Bml + "from")?.Value, out double fromM) ||
                    !TryParseDouble(iv.Element(Bml + "to")?.Value, out double toM))
                    continue;
                if (toM < fromM)
                    continue;

                if (fromM < lastRawFrom) unsorted = true;
                lastRawFrom = fromM;

                string rc = (iv.Element(Bml + "rockCode")?.Value ?? "").Trim();
                string rt = (iv.Element(Bml + "rockNameText")?.Element(Gmd + "LocalisedCharacterString")?.Value ?? "").Trim();

                string primaryLith = "";
                double primaryPct = 0.0;
                var firstLith = iv.Elements(Bml + "lithology").Elements(Bml + "Lithology").FirstOrDefault();
                if (firstLith != null)
                {
                    primaryLith = (firstLith.Element(Bml + "rockName")?.Value ?? "").Trim();
                    TryParseDouble(firstLith.Element(Bml + "percentageFrom")?.Value, out primaryPct);
                }

                // Prefer a Ko lithology with >= 40% if it isn't the first element.
                if (!string.Equals(primaryLith, "Ko", StringComparison.Ordinal) || primaryPct < 40.0)
                {
                    foreach (var l in iv.Elements(Bml + "lithology").Elements(Bml + "Lithology"))
                    {
                        string rn = (l.Element(Bml + "rockName")?.Value ?? "").Trim();
                        double pf = TryParseDouble(l.Element(Bml + "percentageFrom")?.Value, out double v) ? v : 0.0;
                        if (string.Equals(rn, "Ko", StringComparison.Ordinal) && pf >= 40.0)
                        {
                            primaryLith = rn;
                            primaryPct = pf;
                            break;
                        }
                    }
                }

                var strats = new List<string>();
                foreach (var s in iv.Elements(Bml + "stratigraphy").Elements(Bml + "Stratigraphy"))
                {
                    string cs = (s.Element(Bml + "chronoStratigraphy")?.Value ?? "").Trim();
                    if (!string.IsNullOrEmpty(cs) && !strats.Contains(cs))
                        strats.Add(cs);
                }

                raw.Add(new BoreholeInterval
                {
                    FromM = fromM,
                    ToM = toM,
                    RockCode = rc,
                    PrimaryLithology = primaryLith,
                    PrimaryLithPctFrom = primaryPct,
                    ChronoStratigraphy = strats,
                    RockNameText = rt
                });
            }

            raw.Sort((a, b) =>
            {
                int c = a.FromM.CompareTo(b.FromM);
                return c != 0 ? c : a.ToM.CompareTo(b.ToM);
            });

            int gaps = 0, overlaps = 0;
            if (raw.Count > 0)
            {
                double maxTo = raw[0].ToM;
                for (int i = 1; i < raw.Count; ++i)
                {
                    double diff = raw[i].FromM - maxTo;
                    if (diff > 0.05) ++gaps;
                    else if (diff < -0.05) ++overlaps;
                    if (raw[i].ToM > maxTo) maxTo = raw[i].ToM;
                }
            }

            return new BoreholeLog
            {
                Id = id,
                Bnum = bnum,
                Easting = east,
                Northing = north,
                CollarZ = collarZ,
                TotalLengthM = totalLen,
                MaxInclinationDeg = maxIncl,
                CodingStandard = coding,
                GapCount = gaps,
                OverlapCount = overlaps,
                WasUnsortedInXml = unsorted,
                Intervals = raw
            };
        }

        /// <summary>
        /// Picks the thickest contiguous primary lignite seam matching <paramref name="requiredStrat"/>
        /// (default <c>"N1"</c>, Miocene). Returns <c>null</c> gracefully when absent or thinner than
        /// <paramref name="minThicknessM"/> (common on shallow/uneven HY logs).
        /// </summary>
        public static MainSeamPick PickMainSeam(
            BoreholeLog log,
            double minThicknessM = 10.0,
            string requiredStrat = "N1",
            double mergeGapM = 0.1)
        {
            if (log == null) throw new ArgumentNullException(nameof(log));
            if (!double.IsFinite(minThicknessM) || minThicknessM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(minThicknessM));
            if (!double.IsFinite(mergeGapM) || mergeGapM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(mergeGapM));

            var coal = new List<BoreholeInterval>();
            foreach (var iv in log.Intervals)
            {
                if (!iv.IsPrimaryLignite) continue;
                if (!string.IsNullOrEmpty(requiredStrat) &&
                    !iv.ChronoStratigraphy.Any(s => string.Equals(s, requiredStrat, StringComparison.OrdinalIgnoreCase)))
                    continue;
                coal.Add(iv);
            }
            if (coal.Count == 0) return null;

            // Intervals are already sorted by (FromM, ToM) in Parse, re-sort defensively if constructed manually.
            coal.Sort((a, b) =>
            {
                int c = a.FromM.CompareTo(b.FromM);
                return c != 0 ? c : a.ToM.CompareTo(b.ToM);
            });

            var merged = new List<(double fromM, double toM, HashSet<string> strats)>();
            foreach (var iv in coal)
            {
                if (merged.Count > 0 && iv.FromM <= merged[merged.Count - 1].toM + mergeGapM)
                {
                    var last = merged[merged.Count - 1];
                    last.toM = Math.Max(last.toM, iv.ToM);
                    foreach (var s in iv.ChronoStratigraphy) last.strats.Add(s);
                    merged[merged.Count - 1] = last;
                }
                else
                {
                    var set = new HashSet<string>(iv.ChronoStratigraphy, StringComparer.OrdinalIgnoreCase);
                    merged.Add((iv.FromM, iv.ToM, set));
                }
            }

            (double fromM, double toM, HashSet<string> strats) best = default;
            double bestThick = -1.0;
            foreach (var m in merged)
            {
                double th = m.toM - m.fromM;
                if (th > bestThick)
                {
                    bestThick = th;
                    best = m;
                }
            }

            if (bestThick < minThicknessM) return null;

            return new MainSeamPick
            {
                Bnum = log.Bnum,
                X = log.Easting,
                Y = log.Northing,
                CollarZ = log.CollarZ,
                RoofDepthM = best.fromM,
                BaseDepthM = best.toM,
                Stratigraphy = string.Join(",", best.strats.OrderBy(s => s, StringComparer.Ordinal))
            };
        }

        static double ParseDouble(string s, string field)
        {
            if (!TryParseDouble(s, out double v))
                throw new InvalidDataException($"Invalid numeric value for {field}: '{s}'.");
            return v;
        }

        static bool TryParseDouble(string s, out double v)
        {
            return double.TryParse(s?.Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out v) && double.IsFinite(v);
        }
    }

    /// <summary>
    /// Runtime fetcher for GD NRW BoreholeML 3.0 WFS (<c>RESOURCEID=DABO_&lt;bnum&gt;</c>) with app-data caching
    /// and short-timeout retry (handling transient hangs on XtraServer). Never commits raw logs.
    /// </summary>
    public static class BoreholeWfsClient
    {
        public const string DefaultEndpoint = "https://www.bml3.nrw.de/service/bml";
        public const int MinValidCacheBytes = 500;
        /// <summary> Maximum accepted HTTP response or cached file size in bytes (~200x typical 43-164 KB logs). </summary>
        public const long MaxCacheBytes = 32L * 1024 * 1024;
        static readonly Regex DigitsOnly = new Regex("^[0-9]{1,12}$", RegexOptions.Compiled);

        public static string DefaultCacheDir => Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "G3Lignite", "boreholes");

        public static string ValidateBnum(string bnum)
        {
            string trimmed = (bnum ?? "").Trim();
            if (trimmed.StartsWith("DABO_", StringComparison.OrdinalIgnoreCase))
                trimmed = trimmed.Substring(5);
            if (!DigitsOnly.IsMatch(trimmed))
                throw new ArgumentException($"Invalid DABO borehole number '{bnum}'. Expected 1..12 ASCII digits.", nameof(bnum));
            return trimmed;
        }

        public static string BuildResourceUrl(string bnum, string endpoint = DefaultEndpoint)
        {
            string clean = ValidateBnum(bnum);
            string baseUri = (endpoint ?? DefaultEndpoint).TrimEnd('?');
            return $"{baseUri}?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature&TYPENAMES=bml:Borehole&RESOURCEID=DABO_{clean}";
        }

        /// <summary> Reads UTF-8 text from a stream, throwing <see cref="InvalidDataException"/> if it exceeds <paramref name="maxBytes"/>. </summary>
        internal static async Task<string> ReadUtf8CappedAsync(Stream stream, long maxBytes, string label, CancellationToken ct)
        {
            if (stream == null) throw new ArgumentNullException(nameof(stream));
            if (maxBytes <= 0) throw new ArgumentOutOfRangeException(nameof(maxBytes));

            using var ms = new MemoryStream();
            var buf = new byte[16384];
            long total = 0;
            while (true)
            {
                int read = await stream.ReadAsync(buf, 0, buf.Length, ct).ConfigureAwait(false);
                if (read == 0) break;
                total += read;
                if (total > maxBytes)
                    throw new InvalidDataException($"{label} exceeds maximum size (> {maxBytes} bytes).");
                ms.Write(buf, 0, read);
            }
            string text = System.Text.Encoding.UTF8.GetString(ms.GetBuffer(), 0, (int)ms.Length);
            if (text.Length > BoreholeMlParser.MaxXmlChars)
                throw new InvalidDataException($"{label} exceeds maximum length ({text.Length} > {BoreholeMlParser.MaxXmlChars} chars).");
            return text;
        }

        /// <summary>
        /// Fetches <c>DABO_&lt;bnum&gt;.xml</c> from the local app-data cache or WFS endpoint with retry on timeout/transient failure.
        /// Enforces <see cref="MaxCacheBytes"/> on both cache reads and HTTP responses.
        /// Writes cache entries atomically so interrupted downloads never corrupt the cache.
        /// </summary>
        public static async Task<string> FetchByResourceIdAsync(
            string bnum,
            string cacheDir = null,
            HttpClient http = null,
            string endpoint = DefaultEndpoint,
            int timeoutSeconds = 8,
            int maxAttempts = 3,
            CancellationToken ct = default)
        {
            string clean = ValidateBnum(bnum);
            if (timeoutSeconds < 1 || timeoutSeconds > 120)
                throw new ArgumentOutOfRangeException(nameof(timeoutSeconds));
            if (maxAttempts < 1 || maxAttempts > 10)
                throw new ArgumentOutOfRangeException(nameof(maxAttempts));

            string dir = string.IsNullOrWhiteSpace(cacheDir) ? DefaultCacheDir : cacheDir;
            Directory.CreateDirectory(dir);
            string cachePath = Path.Combine(dir, $"DABO_{clean}.xml");

            if (File.Exists(cachePath))
            {
                var fi = new FileInfo(cachePath);
                if (fi.Length > MaxCacheBytes)
                    throw new InvalidDataException($"Cached BoreholeML file exceeds maximum size ({fi.Length} > {MaxCacheBytes} bytes) for DABO_{clean}.");
                if (fi.Length >= MinValidCacheBytes)
                {
                    using var fs = new FileStream(cachePath, FileMode.Open, FileAccess.Read, FileShare.Read, 16384, useAsync: true);
                    return await ReadUtf8CappedAsync(fs, MaxCacheBytes, $"Cached DABO_{clean}", ct).ConfigureAwait(false);
                }
            }

            string url = BuildResourceUrl(clean, endpoint);
            bool ownsClient = http == null;
            HttpClient client = http ?? new HttpClient();
            try
            {
                Exception lastErr = null;
                for (int attempt = 1; attempt <= maxAttempts; ++attempt)
                {
                    ct.ThrowIfCancellationRequested();
                    using var linked = CancellationTokenSource.CreateLinkedTokenSource(ct);
                    linked.CancelAfter(TimeSpan.FromSeconds(timeoutSeconds));
                    bool readingPayload = false;
                    try
                    {
                        using var resp = await client.GetAsync(url, HttpCompletionOption.ResponseHeadersRead, linked.Token).ConfigureAwait(false);
                        resp.EnsureSuccessStatusCode();
                        if (resp.Content.Headers.ContentLength is long contentLength && contentLength > MaxCacheBytes)
                        {
                            readingPayload = true;
                            throw new InvalidDataException($"BoreholeML response exceeds maximum size ({contentLength} > {MaxCacheBytes} bytes) for DABO_{clean}.");
                        }

                        readingPayload = true;
                        using var stream = await resp.Content.ReadAsStreamAsync(linked.Token).ConfigureAwait(false);
                        string xml = await ReadUtf8CappedAsync(stream, MaxCacheBytes, $"BoreholeML response for DABO_{clean}", linked.Token).ConfigureAwait(false);
                        readingPayload = false;
                        if (xml.Length < MinValidCacheBytes || !xml.Contains("Borehole", StringComparison.Ordinal))
                            throw new InvalidDataException($"Unexpected short/non-BoreholeML response for DABO_{clean} ({xml.Length} chars).");

                        string tmp = cachePath + ".tmp." + Environment.ProcessId;
                        await File.WriteAllTextAsync(tmp, xml, ct).ConfigureAwait(false);
                        File.Move(tmp, cachePath, overwrite: true);
                        return xml;
                    }
                    catch (InvalidDataException) when (readingPayload)
                    {
                        throw;
                    }
                    catch (Exception ex) when (ex is TaskCanceledException || ex is HttpRequestException || ex is IOException || ex is InvalidDataException)
                    {
                        if (ct.IsCancellationRequested) throw;
                        lastErr = ex;
                        if (attempt < maxAttempts)
                            await Task.Delay(250 * attempt, ct).ConfigureAwait(false);
                    }
                }
                throw new IOException($"Failed to fetch DABO_{clean} after {maxAttempts} attempts: {lastErr?.Message}", lastErr);
            }
            finally
            {
                if (ownsClient) client.Dispose();
            }
        }
    }

    /// <summary> Summary of the pre-registered held-out cross-validation check. </summary>
    public sealed class SeamCvReport
    {
        public int TotalCount { get; init; }
        public int TrainCount { get; init; }
        public int HoldoutCount { get; init; }
        public int Seed { get; init; }
        public double RoofRmseM { get; init; }
        public double RoofMaeM { get; init; }
        public double RoofMaxAbsErrM { get; init; }
        public double BaseRmseM { get; init; }
        public double BaseMaeM { get; init; }
        public double BaseMaxAbsErrM { get; init; }
        public double PlaneRoofRmseM { get; init; }
        public double PlaneBaseRmseM { get; init; }
        public int ClampCount { get; init; }
        public bool Killed { get; init; }
        public string KillReason { get; init; } = "";
    }

    /// <summary>
    /// Detrended inverse-distance seam interpolator (least-squares plane + IDW residuals on centred coordinates).
    /// Zero external tuning against held-out epochs. Scale- and translation-invariant.
    /// <para>
    /// <b>Not validated for planning use</b> (default remains synthetic geology, <c>DgmTileStore.UseBoreholeSeam = false</c>).
    /// On issue #3000, the initial pre-registered 50-log Hambach cross-validation run (originally reported as
    /// <c>KILLED</c>) was reclassified after a data-quality amendment (#3000 comment 7889562693) to
    /// <c>stopped, cause not understood</c>; the amended rerun with DGM1 2022 collar <c>z</c> and split-seam
    /// flagging (&gt; 3 beds; #3000 comment 7889595383) still failed the unchanged kill formula
    /// (roof RMSE 49.13 m vs plane 84.53 m on all 47 logs; 201.84 m vs plane 201.44 m on compact logs, n = 10).
    /// </para>
    /// </summary>
    public sealed class BoreholeSeamSurface
    {
        readonly double _x0, _y0;
        readonly double _roofA, _roofBx, _roofBy;
        readonly double _baseA, _baseBx, _baseBy;
        readonly double[] _dx, _dy, _roofRes, _baseRes;
        readonly double _power, _eps;

        public double DipDeg { get; }
        public double DipBearingDeg { get; }
        public double PlaneRoofRmseM { get; }
        public double PlaneBaseRmseM { get; }
        public int SampleCount => _dx.Length;
        public string Attribution { get; } = BoreholeMlParser.Attribution;

        BoreholeSeamSurface(
            double x0, double y0,
            double ra, double rbx, double rby,
            double ba, double bbx, double bby,
            double[] dx, double[] dy, double[] rRes, double[] bRes,
            double power, double eps,
            double planeRoofRmse, double planeBaseRmse)
        {
            _x0 = x0; _y0 = y0;
            _roofA = ra; _roofBx = rbx; _roofBy = rby;
            _baseA = ba; _baseBx = bbx; _baseBy = bby;
            _dx = dx; _dy = dy; _roofRes = rRes; _baseRes = bRes;
            _power = power; _eps = eps;
            PlaneRoofRmseM = planeRoofRmse;
            PlaneBaseRmseM = planeBaseRmse;
            double slope = Math.Sqrt(rbx * rbx + rby * rby);
            DipDeg = Math.Atan(slope) * 180.0 / Math.PI;
            DipBearingDeg = (Math.Atan2(-rbx, -rby) * 180.0 / Math.PI + 360.0) % 360.0;
        }

        public static BoreholeSeamSurface Fit(
            IReadOnlyList<MainSeamPick> picks,
            double idwPower = 2.0,
            double smoothingM = 100.0)
        {
            if (picks == null) throw new ArgumentNullException(nameof(picks));
            if (picks.Count < 3) throw new ArgumentException("At least 3 non-collinear borehole picks are required.", nameof(picks));
            if (!double.IsFinite(idwPower) || idwPower <= 0.0)
                throw new ArgumentOutOfRangeException(nameof(idwPower));
            if (!double.IsFinite(smoothingM) || smoothingM < 0.0)
                throw new ArgumentOutOfRangeException(nameof(smoothingM));

            int n = picks.Count;
            double x0 = 0.0, y0 = 0.0;
            for (int i = 0; i < n; ++i)
            {
                var p = picks[i] ?? throw new ArgumentException($"Pick {i} is null.", nameof(picks));
                if (!double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.RoofZ) || !double.IsFinite(p.BaseZ))
                    throw new ArgumentException($"Pick {i} ({p.Bnum}) contains non-finite coordinates or elevations.", nameof(picks));
                x0 += p.X;
                y0 += p.Y;
            }
            x0 /= n;
            y0 /= n;

            var dx = new double[n];
            var dy = new double[n];
            var rz = new double[n];
            var bz = new double[n];
            for (int i = 0; i < n; ++i)
            {
                dx[i] = picks[i].X - x0;
                dy[i] = picks[i].Y - y0;
                rz[i] = picks[i].RoofZ;
                bz[i] = picks[i].BaseZ;
            }

            // Fit ordinary least-squares planes on centred coordinates.
            var (ra, rbx, rby) = FitPlane(dx, dy, rz);
            var (ba, bbx, bby) = FitPlane(dx, dy, bz);

            var rRes = new double[n];
            var bRes = new double[n];
            double rSq = 0.0, bSq = 0.0;
            for (int i = 0; i < n; ++i)
            {
                rRes[i] = rz[i] - (ra + rbx * dx[i] + rby * dy[i]);
                bRes[i] = bz[i] - (ba + bbx * dx[i] + bby * dy[i]);
                rSq += rRes[i] * rRes[i];
                bSq += bRes[i] * bRes[i];
            }

            return new BoreholeSeamSurface(
                x0, y0, ra, rbx, rby, ba, bbx, bby,
                dx, dy, rRes, bRes, idwPower, smoothingM,
                Math.Sqrt(rSq / n), Math.Sqrt(bSq / n));
        }

        public (double roofZ, double baseZ) SamplePlaneOnly(double x, double y)
        {
            double u = x - _x0, v = y - _y0;
            double r = _roofA + _roofBx * u + _roofBy * v;
            double b = _baseA + _baseBx * u + _baseBy * v;
            if (b > r - 0.1) b = r - 0.1;
            return (r, b);
        }

        public (double roofZ, double baseZ) Sample(double x, double y) => SampleCore(x, y, out _);

        public (double roofZ, double baseZ) SampleCore(double x, double y, out bool clamped)
        {
            double u = x - _x0, v = y - _y0;
            double rp = _roofA + _roofBx * u + _roofBy * v;
            double bp = _baseA + _baseBx * u + _baseBy * v;

            // Overflow-safe inverse-distance weights: scale all distances by max magnitude.
            double maxScale = _eps;
            for (int i = 0; i < _dx.Length; ++i)
            {
                double ax = Math.Abs(u - _dx[i]), ay = Math.Abs(v - _dy[i]);
                if (ax > maxScale) maxScale = ax;
                if (ay > maxScale) maxScale = ay;
            }
            if (!(maxScale > 0.0)) maxScale = 1.0;

            double epsS = _eps / maxScale;
            double epsS2 = epsS * epsS;
            double wSum = 0.0, rNum = 0.0, bNum = 0.0;
            for (int i = 0; i < _dx.Length; ++i)
            {
                double ex = (u - _dx[i]) / maxScale;
                double ey = (v - _dy[i]) / maxScale;
                double d2 = ex * ex + ey * ey + epsS2;
                if (d2 == 0.0)
                {
                    // Exact collocation with smoothingM == 0.
                    double rc = rp + _roofRes[i];
                    double bc = bp + _baseRes[i];
                    clamped = bc > rc - 0.1;
                    if (clamped) bc = rc - 0.1;
                    return (rc, bc);
                }
                double w = _power == 2.0 ? 1.0 / d2 : Math.Pow(d2, -0.5 * _power);
                wSum += w;
                rNum += w * _roofRes[i];
                bNum += w * _baseRes[i];
            }

            double r = rp + (wSum > 0.0 ? rNum / wSum : 0.0);
            double b = bp + (wSum > 0.0 ? bNum / wSum : 0.0);
            clamped = b > r - 0.1;
            if (clamped) b = r - 0.1;
            return (r, b);
        }

        /// <summary>
        /// Converts the interpolated seam roof/base into a 3-layer <see cref="GeologyModel"/>
        /// (overburden cls 1, main seam cls 3, underburden cls 1) compatible with <see cref="DgmTileStore"/>.
        /// </summary>
        public GeologyModel ToGeologyModel(
            double x0, double y0, double widthM, double heightM,
            double cellM = 200.0,
            double topElevationM = 250.0,
            double bottomElevationM = -1000.0)
        {
            if (!double.IsFinite(cellM) || !(cellM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(cellM));
            if (!double.IsFinite(widthM) || !(widthM > 0.0) || !double.IsFinite(heightM) || !(heightM > 0.0))
                throw new ArgumentOutOfRangeException(nameof(widthM));

            int nx = Math.Max(2, (int)Math.Ceiling(widthM / cellM) + 1);
            int ny = Math.Max(2, (int)Math.Ceiling(heightM / cellM) + 1);
            double stepX = widthM / (nx - 1);
            double stepY = heightM / (ny - 1);
            // GeoGrid uses a single Cell size; keep exact grid step when square, else uniform step.
            double cell = Math.Max(stepX, stepY);
            nx = Math.Max(2, (int)Math.Ceiling(widthM / cell) + 1);
            ny = Math.Max(2, (int)Math.Ceiling(heightM / cell) + 1);

            var gTop = new GeoGrid(0.0, 0.0, cell, nx, ny);
            var gRoof = new GeoGrid(0.0, 0.0, cell, nx, ny);
            var gBase = new GeoGrid(0.0, 0.0, cell, nx, ny);
            var gBot = new GeoGrid(0.0, 0.0, cell, nx, ny);

            for (int j = 0; j < ny; ++j)
            {
                double wy = y0 + j * cell;
                for (int i = 0; i < nx; ++i)
                {
                    double wx = x0 + i * cell;
                    var (rz, bz) = Sample(wx, wy);
                    int idx = j * nx + i;
                    gTop.Z[idx] = (float)topElevationM;
                    gRoof.Z[idx] = (float)rz;
                    gBase.Z[idx] = (float)bz;
                    gBot.Z[idx] = (float)bottomElevationM;
                }
            }

            var model = new GeologyModel
            {
                Basis = $"borehole-interpolated (detrended IDW, n={SampleCount}, dip={DipDeg:F2} deg @ {DipBearingDeg:F1} deg); {BoreholeMlParser.Attribution} ({BoreholeMlParser.LicenseId}, {BoreholeMlParser.LicenseUrl})"
            };
            model.Layers.Add(new GeoLayer { Name = "Overburden (borehole roof)", Cls = 1, Top = gTop, Base = gRoof });
            model.Layers.Add(new GeoLayer { Name = "Main seam N1 (borehole interpolated)", Cls = 3, Top = gRoof, Base = gBase });
            model.Layers.Add(new GeoLayer { Name = "Underburden (borehole base)", Cls = 1, Top = gBase, Base = gBot });
            return model;
        }

        /// <summary>
        /// Pre-registered held-out cross-validation: deterministic sort by Bnum, fixed-seed SplitMix64 shuffle,
        /// leave out 20%, compare detrended IDW vs training-split best-fit plane on held-out roof/base.
        /// Kill formula: held-out roof RMSE &gt; 15.0 m OR worse than training-split plane RMSE.
        /// </summary>
        public static SeamCvReport CrossValidate(
            IReadOnlyList<MainSeamPick> picks,
            int seed = 20261220,
            double holdoutFraction = 0.20,
            double idwPower = 2.0,
            double smoothingM = 100.0,
            double maxRoofRmseM = 15.0)
        {
            if (picks == null) throw new ArgumentNullException(nameof(picks));
            if (picks.Count < 5) throw new ArgumentException("At least 5 picks are required for 80/20 cross-validation.", nameof(picks));
            if (!double.IsFinite(holdoutFraction) || holdoutFraction <= 0.0 || holdoutFraction >= 1.0)
                throw new ArgumentOutOfRangeException(nameof(holdoutFraction));

            var ordered = picks.OrderBy(p => p.Bnum, StringComparer.Ordinal).ThenBy(p => p.X).ThenBy(p => p.Y).ToList();
            ulong state = unchecked((ulong)(uint)seed) ^ 0x9E3779B97F4A7C15UL;
            for (int i = ordered.Count - 1; i > 0; --i)
            {
                int j = (int)(NextSplitMix64(ref state) % (ulong)(i + 1));
                var tmp = ordered[i]; ordered[i] = ordered[j]; ordered[j] = tmp;
            }

            int holdoutCount = Math.Max(1, (int)Math.Round(ordered.Count * holdoutFraction));
            int trainCount = ordered.Count - holdoutCount;
            if (trainCount < 3) throw new InvalidOperationException("Training split has fewer than 3 logs.");

            var holdout = ordered.GetRange(0, holdoutCount);
            var train = ordered.GetRange(holdoutCount, trainCount);
            var model = Fit(train, idwPower, smoothingM);

            double rSq = 0.0, rAbs = 0.0, rMax = 0.0;
            double bSq = 0.0, bAbs = 0.0, bMax = 0.0;
            double prSq = 0.0, pbSq = 0.0;
            int clamps = 0;

            foreach (var h in holdout)
            {
                var (rz, bz) = model.SampleCore(h.X, h.Y, out bool clamped);
                if (clamped) ++clamps;
                var (prz, pbz) = model.SamplePlaneOnly(h.X, h.Y);

                double re = rz - h.RoofZ, be = bz - h.BaseZ;
                double pre = prz - h.RoofZ, pbe = pbz - h.BaseZ;

                rSq += re * re; rAbs += Math.Abs(re); rMax = Math.Max(rMax, Math.Abs(re));
                bSq += be * be; bAbs += Math.Abs(be); bMax = Math.Max(bMax, Math.Abs(be));
                prSq += pre * pre;
                pbSq += pbe * pbe;
            }

            double roofRmse = Math.Sqrt(rSq / holdoutCount);
            double baseRmse = Math.Sqrt(bSq / holdoutCount);
            double planeRoofRmse = Math.Sqrt(prSq / holdoutCount);
            double planeBaseRmse = Math.Sqrt(pbSq / holdoutCount);

            var reasons = new List<string>();
            if (roofRmse > maxRoofRmseM) reasons.Add($"roof RMSE {roofRmse:F2} m > {maxRoofRmseM:F1} m");
            if (roofRmse > planeRoofRmse) reasons.Add($"roof RMSE {roofRmse:F2} m > plane RMSE {planeRoofRmse:F2} m");

            return new SeamCvReport
            {
                TotalCount = ordered.Count,
                TrainCount = trainCount,
                HoldoutCount = holdoutCount,
                Seed = seed,
                RoofRmseM = roofRmse,
                RoofMaeM = rAbs / holdoutCount,
                RoofMaxAbsErrM = rMax,
                BaseRmseM = baseRmse,
                BaseMaeM = bAbs / holdoutCount,
                BaseMaxAbsErrM = bMax,
                PlaneRoofRmseM = planeRoofRmse,
                PlaneBaseRmseM = planeBaseRmse,
                ClampCount = clamps,
                Killed = reasons.Count > 0,
                KillReason = string.Join("; ", reasons)
            };
        }

        static ulong NextSplitMix64(ref ulong s)
        {
            s += 0x9E3779B97F4A7C15UL;
            ulong z = s;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        static (double a, double bx, double by) FitPlane(double[] x, double[] y, double[] z)
        {
            int n = x.Length;
            double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, syy = 0.0;
            double sz = 0.0, sxz = 0.0, syz = 0.0;
            // Scale coordinates to keep normal-equation matrix well-conditioned across any unit scale.
            double scale = 0.0;
            for (int i = 0; i < n; ++i)
            {
                scale = Math.Max(scale, Math.Max(Math.Abs(x[i]), Math.Abs(y[i])));
            }
            if (!(scale > 0.0))
                throw new ArgumentException("Borehole picks are degenerate (zero horizontal spread).");

            for (int i = 0; i < n; ++i)
            {
                double u = x[i] / scale, v = y[i] / scale, w = z[i];
                sx += u; sy += v;
                sxx += u * u; sxy += u * v; syy += v * v;
                sz += w; sxz += u * w; syz += v * w;
            }

            double[,] M = {
                { n,  sx,  sy,  sz },
                { sx, sxx, sxy, sxz },
                { sy, sxy, syy, syz }
            };

            double maxDiag = Math.Max(Math.Abs(M[0, 0]), Math.Max(Math.Abs(M[1, 1]), Math.Abs(M[2, 2])));
            double tol = 1e-12 * maxDiag;
            for (int col = 0; col < 3; ++col)
            {
                int piv = col;
                for (int r = col + 1; r < 3; ++r)
                    if (Math.Abs(M[r, col]) > Math.Abs(M[piv, col])) piv = r;
                if (Math.Abs(M[piv, col]) <= tol)
                    throw new ArgumentException("Borehole picks are collinear or nearly collinear; cannot fit plane.");
                if (piv != col)
                {
                    for (int c = col; c < 4; ++c)
                    {
                        double t = M[col, c]; M[col, c] = M[piv, c]; M[piv, c] = t;
                    }
                }
                for (int r = col + 1; r < 3; ++r)
                {
                    double f = M[r, col] / M[col, col];
                    for (int c = col; c < 4; ++c) M[r, c] -= f * M[col, c];
                }
            }

            double[] sol = new double[3];
            for (int i = 2; i >= 0; --i)
            {
                double sum = M[i, 3];
                for (int c = i + 1; c < 3; ++c) sum -= M[i, c] * sol[c];
                sol[i] = sum / M[i, i];
            }
            return (sol[0], sol[1] / scale, sol[2] / scale);
        }
    }
}
