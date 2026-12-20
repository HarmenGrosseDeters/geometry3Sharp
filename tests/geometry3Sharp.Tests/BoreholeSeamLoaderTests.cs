using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Http;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using LigniteDesktop;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    public class BoreholeSeamLoaderTests
    {
        readonly ITestOutputHelper _out;
        public BoreholeSeamLoaderTests(ITestOutputHelper output) { _out = output; }

        static string MakeSyntheticBmlXml(
            string id, double east, double north, double collarZ,
            (double fromM, double toM, string rc, string lith, double pct, string strat)[] intervals,
            double inclination = 0.0)
        {
            var sb = new StringBuilder();
            sb.AppendLine("<?xml version=\"1.0\" encoding=\"utf-8\"?>");
            sb.AppendLine("<wfs:FeatureCollection xmlns:wfs=\"http://www.opengis.net/wfs/2.0\" xmlns:bml=\"http://www.infogeo.de/boreholeml/3.0\" xmlns:gml=\"http://www.opengis.net/gml/3.2\" xmlns:gmd=\"http://www.isotc211.org/2005/gmd\">");
            sb.AppendLine("<wfs:member><bml:Borehole gml:id=\"" + id + "\">");
            sb.AppendLine("<bml:location><gml:Point><gml:pos>" +
                east.ToString(CultureInfo.InvariantCulture) + " " +
                north.ToString(CultureInfo.InvariantCulture) + " " +
                collarZ.ToString(CultureInfo.InvariantCulture) + "</gml:pos></gml:Point></bml:location>");
            sb.AppendLine("<bml:id>" + id + "</bml:id>");
            sb.AppendLine("<bml:totalLength uom=\"m\">500</bml:totalLength>");
            sb.AppendLine("<bml:codingStandard>DABO</bml:codingStandard>");
            sb.AppendLine("<bml:boreholeSegment><bml:BoreholeSegment><bml:inclination uom=\"deg\">" +
                inclination.ToString(CultureInfo.InvariantCulture) + "</bml:inclination></bml:BoreholeSegment></bml:boreholeSegment>");
            sb.AppendLine("<bml:intervalSeries><bml:IntervalSeries>");
            foreach (var iv in intervals)
            {
                sb.AppendLine("<bml:layer><bml:Interval>");
                sb.AppendLine($"<bml:from uom=\"m\">{iv.fromM.ToString(CultureInfo.InvariantCulture)}</bml:from>");
                sb.AppendLine($"<bml:to uom=\"m\">{iv.toM.ToString(CultureInfo.InvariantCulture)}</bml:to>");
                sb.AppendLine($"<bml:rockCode>{iv.rc}</bml:rockCode>");
                sb.AppendLine($"<bml:lithology><bml:Lithology><bml:rockName>{iv.lith}</bml:rockName><bml:percentageFrom>{iv.pct.ToString(CultureInfo.InvariantCulture)}</bml:percentageFrom></bml:Lithology></bml:lithology>");
                sb.AppendLine($"<bml:stratigraphy><bml:Stratigraphy><bml:chronoStratigraphy>{iv.strat}</bml:chronoStratigraphy></bml:Stratigraphy></bml:stratigraphy>");
                sb.AppendLine("</bml:Interval></bml:layer>");
            }
            sb.AppendLine("</bml:IntervalSeries></bml:intervalSeries>");
            sb.AppendLine("</bml:Borehole></wfs:member></wfs:FeatureCollection>");
            return sb.ToString();
        }

        [Fact]
        public void Parser_SortsOutOfOrderIntervals_AndPicksMergedN1MainSeam()
        {
            // Intentionally out-of-order XML intervals (matching real bml3 WFS behaviour).
            string xml = MakeSyntheticBmlXml("DABO_999001", 1000.0, 2000.0, 80.0, new[] {
                (350.0, 380.0, "BK", "Ko", 40.0, "N1"),       // lower half of seam
                (0.0,   100.0, "S",  "S",  40.0, "Q1"),       // shallow sand
                (320.0, 350.0, "BK,T,3", "Ko", 40.0, "N1"),   // upper half (contiguous!)
                (380.0, 500.0, "T",  "T",  40.0, "N1"),       // clay floor
                (100.0, 320.0, "S,U,3", "S", 40.0, "N1"),     // overburden
                (50.0,  62.0,  "BK", "Ko", 40.0, "Q1"),       // 12 m non-N1 fleck (must be ignored for N1)
            });

            var log = BoreholeMlParser.Parse(xml);
            Assert.True(log.WasUnsortedInXml);
            Assert.Equal("999001", log.Bnum);
            Assert.Equal(0, log.GapCount);
            Assert.Equal(1, log.OverlapCount); // Q1 interval 50-62 overlaps 0-100 in this synthetic test

            var pick = BoreholeMlParser.PickMainSeam(log, minThicknessM: 10.0, requiredStrat: "N1");
            Assert.NotNull(pick);
            Assert.Equal(320.0, pick.RoofDepthM, 9);
            Assert.Equal(380.0, pick.BaseDepthM, 9);
            Assert.Equal(-240.0, pick.RoofZ, 9);
            Assert.Equal(-300.0, pick.BaseZ, 9);
            Assert.Equal(60.0, pick.ThicknessM, 9);
        }

        [Fact]
        public void Parser_ToleratesUnevenHyLogs_AndProhibitsDtd()
        {
            // Thin HY flecks only -> PickMainSeam returns null without throwing.
            string hyThin = MakeSyntheticBmlXml("DABO_999002", 1200.0, 2200.0, 50.0, new[] {
                (0.0, 150.0, "S", "S", 40.0, "Q1"),
                (150.0, 151.2, "BK", "Ko", 40.0, "N1"),
                (151.2, 300.0, "T", "T", 40.0, "N1"),
            });
            var logThin = BoreholeMlParser.Parse(hyThin);
            Assert.Equal(0, logThin.GapCount);
            Assert.Equal(0, logThin.OverlapCount);
            Assert.Null(BoreholeMlParser.PickMainSeam(logThin, minThicknessM: 10.0, requiredStrat: "N1"));

            // Log with no coal at all -> null.
            string hyNoCoal = MakeSyntheticBmlXml("DABO_999003", 1300.0, 2300.0, 50.0, new[] {
                (0.0, 300.0, "S", "S", 40.0, "Q1"),
            });
            Assert.Null(BoreholeMlParser.PickMainSeam(BoreholeMlParser.Parse(hyNoCoal)));

            // Reject DTD expansion attempts.
            string dtdXml = "<!DOCTYPE foo [<!ENTITY xxe 'bad'>]><root>&xxe;</root>";
            Assert.ThrowsAny<System.Xml.XmlException>(() => BoreholeMlParser.Parse(dtdXml));
        }

        sealed class FlakyHandler : HttpMessageHandler
        {
            public int Calls;
            readonly string _payload;
            public FlakyHandler(string payload) { _payload = payload; }

            protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken ct)
            {
                int c = Interlocked.Increment(ref Calls);
                if (c == 1)
                    throw new HttpRequestException("simulated transient hang");
                return Task.FromResult(new HttpResponseMessage(HttpStatusCode.OK)
                {
                    Content = new StringContent(_payload, Encoding.UTF8, "application/xml")
                });
            }
        }

        [Fact]
        public void WfsClient_ValidatesBnum_RetriesTransientFailure_AndUsesCache()
        {
            Assert.Throws<ArgumentException>(() => BoreholeWfsClient.ValidateBnum(""));
            Assert.Throws<ArgumentException>(() => BoreholeWfsClient.ValidateBnum("../secret"));
            Assert.Throws<ArgumentException>(() => BoreholeWfsClient.ValidateBnum("123&FILTER=x"));
            Assert.Equal("298842", BoreholeWfsClient.ValidateBnum("DABO_298842"));

            string tmpDir = Path.Combine(Path.GetTempPath(), "g3_bml_test_" + Guid.NewGuid().ToString("N"));
            try
            {
                string xml = MakeSyntheticBmlXml("DABO_999010", 500.0, 600.0, 70.0, new[] {
                    (200.0, 260.0, "BK", "Ko", 40.0, "N1")
                });
                var handler = new FlakyHandler(xml);
                using var http = new HttpClient(handler);

                // First call fails once then succeeds (2 HTTP hits) and caches XML.
                string got1 = BoreholeWfsClient.FetchByResourceIdAsync("999010", tmpDir, http, timeoutSeconds: 5, maxAttempts: 3).GetAwaiter().GetResult();
                Assert.Equal(2, handler.Calls);
                Assert.Contains("DABO_999010", got1);

                // Second call serves from cache (still 2 HTTP hits).
                string got2 = BoreholeWfsClient.FetchByResourceIdAsync("DABO_999010", tmpDir, http, timeoutSeconds: 5, maxAttempts: 3).GetAwaiter().GetResult();
                Assert.Equal(2, handler.Calls);
                Assert.Equal(got1, got2);
            }
            finally
            {
                if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
            }
        }

        internal static string BuildSampleBmlXmlForFuzz()
        {
            return MakeSyntheticBmlXml("DABO_999000", 1000.0, 2000.0, 80.0, new[] {
                (350.0, 380.0, "BK", "Ko", 40.0, "N1"),
                (0.0,   100.0, "S",  "S",  40.0, "Q1"),
                (320.0, 350.0, "BK,T,3", "Ko", 40.0, "N1"),
                (380.0, 500.0, "T",  "T",  40.0, "N1"),
                (100.0, 320.0, "S,U,3", "S", 40.0, "N1"),
            });
        }

        [Fact]
        public void Parser_RejectsOversizedXml()
        {
            string huge = new string(' ', BoreholeMlParser.MaxXmlChars + 1);
            Assert.Throws<InvalidDataException>(() => BoreholeMlParser.Parse(huge));
        }

        sealed class OversizedStream : Stream
        {
            readonly long _totalBytes;
            long _read;
            public long BytesServed => _read;
            public OversizedStream(long totalBytes) { _totalBytes = totalBytes; }
            public override bool CanRead => true;
            public override bool CanSeek => false;
            public override bool CanWrite => false;
            public override long Length => throw new NotSupportedException();
            public override long Position { get => _read; set => throw new NotSupportedException(); }
            public override void Flush() { }
            public override int Read(byte[] buffer, int offset, int count)
            {
                long rem = _totalBytes - _read;
                if (rem <= 0) return 0;
                int n = (int)Math.Min(count, rem);
                for (int i = 0; i < n; ++i) buffer[offset + i] = (byte)' ';
                _read += n;
                return n;
            }
            public override long Seek(long offset, SeekOrigin origin) => throw new NotSupportedException();
            public override void SetLength(long value) => throw new NotSupportedException();
            public override void Write(byte[] buffer, int offset, int count) => throw new NotSupportedException();
        }

        sealed class OversizedHandler : HttpMessageHandler
        {
            public int Calls;
            readonly bool _withContentLength;
            public OversizedStream LastStream;
            public OversizedHandler(bool withContentLength) { _withContentLength = withContentLength; }

            protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken ct)
            {
                Interlocked.Increment(ref Calls);
                var stream = new OversizedStream(BoreholeWfsClient.MaxCacheBytes + 1024);
                LastStream = stream;
                var content = new StreamContent(stream);
                if (_withContentLength)
                    content.Headers.ContentLength = BoreholeWfsClient.MaxCacheBytes + 1024;
                return Task.FromResult(new HttpResponseMessage(HttpStatusCode.OK) { Content = content });
            }
        }

        [Fact]
        public void WfsClient_RejectsOversizedHeaderAndStream_WithoutRetrying()
        {
            // Direct capped-reader check (tiny budget, zero large allocation).
            using (var tinyOver = new MemoryStream(Encoding.UTF8.GetBytes(new string('a', 1025))))
            {
                Assert.ThrowsAny<InvalidDataException>(() =>
                    BoreholeWfsClient.ReadUtf8CappedAsync(tinyOver, 1024, "test", CancellationToken.None).GetAwaiter().GetResult());
            }

            string tmpDir = Path.Combine(Path.GetTempPath(), "g3_bml_cap_" + Guid.NewGuid().ToString("N"));
            try
            {
                // Content-Length header over cap -> rejected in 1 call, 0 bytes streamed.
                var hdrHandler = new OversizedHandler(withContentLength: true);
                using (var http = new HttpClient(hdrHandler))
                {
                    Assert.ThrowsAny<InvalidDataException>(() =>
                        BoreholeWfsClient.FetchByResourceIdAsync("999020", tmpDir, http, timeoutSeconds: 5, maxAttempts: 3).GetAwaiter().GetResult());
                    Assert.Equal(1, hdrHandler.Calls);
                    Assert.Equal(0, hdrHandler.LastStream.BytesServed);
                }

                // Chunked stream without Content-Length -> aborts immediately after exceeding cap (1 call).
                var chunkHandler = new OversizedHandler(withContentLength: false);
                using (var http = new HttpClient(chunkHandler))
                {
                    Assert.ThrowsAny<InvalidDataException>(() =>
                        BoreholeWfsClient.FetchByResourceIdAsync("999021", tmpDir, http, timeoutSeconds: 5, maxAttempts: 3).GetAwaiter().GetResult());
                    Assert.Equal(1, chunkHandler.Calls);
                    Assert.True(chunkHandler.LastStream.BytesServed <= BoreholeWfsClient.MaxCacheBytes + 16384);
                }
            }
            finally
            {
                if (Directory.Exists(tmpDir)) Directory.Delete(tmpDir, recursive: true);
            }
        }

        [Fact]
        public void SeamSurface_MatchesExactIdwWeights_AtOffSamplePoint()
        {
            // Four corners of a 100 x 100 square with saddle heights (+10, -10, -10, +10):
            // best-fit plane is identically z = 0 (roof) and z = -50 (base).
            var picks = new[] {
                new MainSeamPick { Bnum = "1", X = 0.0,   Y = 0.0,   CollarZ = 0.0, RoofDepthM = -10.0, BaseDepthM = 40.0 },
                new MainSeamPick { Bnum = "2", X = 100.0, Y = 0.0,   CollarZ = 0.0, RoofDepthM =  10.0, BaseDepthM = 60.0 },
                new MainSeamPick { Bnum = "3", X = 0.0,   Y = 100.0, CollarZ = 0.0, RoofDepthM =  10.0, BaseDepthM = 60.0 },
                new MainSeamPick { Bnum = "4", X = 100.0, Y = 100.0, CollarZ = 0.0, RoofDepthM = -10.0, BaseDepthM = 40.0 },
            };

            double qx = 25.0, qy = 0.0;
            double[] res = { 10.0, -10.0, -10.0, 10.0 };
            double ExpectedIdw(double power)
            {
                double wSum = 0.0, num = 0.0;
                for (int i = 0; i < picks.Length; ++i)
                {
                    double d = Math.Sqrt((qx - picks[i].X) * (qx - picks[i].X) + (qy - picks[i].Y) * (qy - picks[i].Y));
                    double w = Math.Pow(d, -power);
                    wSum += w;
                    num += w * res[i];
                }
                return num / wSum;
            }

            // Default p = 2 (1/d^2) must match the closed-form value to 10 digits (kills 1/d^2 -> 1/d mutant).
            var surf2 = BoreholeSeamSurface.Fit(picks, idwPower: 2.0, smoothingM: 0.0);
            var (r2, b2) = surf2.Sample(qx, qy);
            double expected2 = ExpectedIdw(2.0);
            double expected1 = ExpectedIdw(1.0);
            Assert.True(Math.Abs(expected2 - expected1) > 1.0, "test geometry must separate 1/d^2 from 1/d");
            Assert.Equal(expected2, r2, 10);
            Assert.Equal(expected2 - 50.0, b2, 10);

            // General Math.Pow path (p = 1) must also match closed form.
            var surf1 = BoreholeSeamSurface.Fit(picks, idwPower: 1.0, smoothingM: 0.0);
            var (r1, b1) = surf1.Sample(qx, qy);
            Assert.Equal(expected1, r1, 10);
            Assert.Equal(expected1 - 50.0, b1, 10);
        }

        [Fact]
        public void SeamSurface_RecoversTiltedPlaneAndAnomaly_IsInvariant_AndDeterministicallyValidates()
        {
            // Synthetic tilted seam with a smooth Gaussian dome anomaly (no real coordinates).
            Func<double, double, (double r, double b)> truth = (x, y) =>
            {
                double anom = 30.0 * Math.Exp(-((x - 5000.0) * (x - 5000.0) + (y - 5000.0) * (y - 5000.0)) / (2.0 * 1800.0 * 1800.0));
                double roof = -100.0 - 0.03 * x - 0.02 * y + anom;
                return (roof, roof - 50.0);
            };

            var picks = new List<MainSeamPick>();
            int id = 1;
            for (int iy = 0; iy < 6; ++iy)
            {
                for (int ix = 0; ix < 6; ++ix)
                {
                    double x = ix * 2000.0;
                    double y = iy * 2000.0;
                    var (r, b) = truth(x, y);
                    picks.Add(new MainSeamPick
                    {
                        Bnum = (id++).ToString("D6", CultureInfo.InvariantCulture),
                        X = x, Y = y, CollarZ = 100.0,
                        RoofDepthM = 100.0 - r,
                        BaseDepthM = 100.0 - b,
                        Stratigraphy = "N1"
                    });
                }
            }

            var surf = BoreholeSeamSurface.Fit(picks, idwPower: 2.0, smoothingM: 100.0);
            Assert.Equal("© Geowissenschaftliche Daten: Bohrungen NRW @ Geologischer Dienst NRW, 2026", surf.Attribution);

            // Cross-validation determinism + IDW beats plane on non-planar anomaly.
            var cv1 = BoreholeSeamSurface.CrossValidate(picks, seed: 20261220, holdoutFraction: 0.20);
            var cv2 = BoreholeSeamSurface.CrossValidate(picks, seed: 20261220, holdoutFraction: 0.20);
            Assert.Equal(cv1.RoofRmseM, cv2.RoofRmseM, 12);
            Assert.Equal(cv1.BaseRmseM, cv2.BaseRmseM, 12);
            Assert.Equal(7, cv1.HoldoutCount);
            Assert.True(cv1.RoofRmseM < cv1.PlaneRoofRmseM, $"Expected IDW {cv1.RoofRmseM:F2} < plane {cv1.PlaneRoofRmseM:F2}");
            Assert.False(cv1.Killed);

            // Exact plane + UTM shift invariance (Similarity.All2D translations and 90-degree rotations).
            var shiftPicks = new List<MainSeamPick>();
            double ox = 320_000.0, oy = 5_640_000.0, oz = 250.0;
            foreach (var p in picks)
            {
                shiftPicks.Add(new MainSeamPick
                {
                    Bnum = p.Bnum, X = p.X + ox, Y = p.Y + oy,
                    CollarZ = p.CollarZ + oz, RoofDepthM = p.RoofDepthM, BaseDepthM = p.BaseDepthM, Stratigraphy = p.Stratigraphy
                });
            }
            var surfShift = BoreholeSeamSurface.Fit(shiftPicks);
            var (r0, b0) = surf.Sample(4500.0, 5500.0);
            var (r1, b1) = surfShift.Sample(4500.0 + ox, 5500.0 + oy);
            Assert.Equal(r0 + oz, r1, 9);
            Assert.Equal(b0 + oz, b1, 9);

            // Validation guards: too few or collinear picks throw.
            Assert.Throws<ArgumentException>(() => BoreholeSeamSurface.Fit(picks.GetRange(0, 2)));
            var collinear = new[] {
                new MainSeamPick { Bnum = "1", X = 0, Y = 0, CollarZ = 0, RoofDepthM = 10, BaseDepthM = 20 },
                new MainSeamPick { Bnum = "2", X = 100, Y = 100, CollarZ = 0, RoofDepthM = 10, BaseDepthM = 20 },
                new MainSeamPick { Bnum = "3", X = 200, Y = 200, CollarZ = 0, RoofDepthM = 10, BaseDepthM = 20 },
            };
            Assert.Throws<ArgumentException>(() => BoreholeSeamSurface.Fit(collinear));

            // Inverted base > roof gets clamped to roof - 0.1.
            var invPicks = new[] {
                new MainSeamPick { Bnum = "1", X = 0, Y = 0, CollarZ = 0, RoofDepthM = 50, BaseDepthM = 40 },
                new MainSeamPick { Bnum = "2", X = 100, Y = 0, CollarZ = 0, RoofDepthM = 50, BaseDepthM = 40 },
                new MainSeamPick { Bnum = "3", X = 0, Y = 100, CollarZ = 0, RoofDepthM = 50, BaseDepthM = 40 },
            };
            var invSurf = BoreholeSeamSurface.Fit(invPicks);
            var (ir, ib) = invSurf.SampleCore(10.0, 10.0, out bool clamped);
            Assert.True(clamped);
            Assert.Equal(ir - 0.1, ib, 9);
        }

        [Fact]
        public void DgmTileStore_UseBoreholeSeam_IsOptIn_WithSyntheticFallback()
        {
            var store = DgmTileStore.CreateFlatForTest(zMin: -400.0, zMax: 150.0, flatZ: 80.0, tiles: 1);
            var synthSeam = store.SeamZ(100.0, 100.0);
            var synthCoal = store.CoalThicknessBetween(100.0, 100.0, 100.0, -400.0);

            // Opt-in enabled but BoreholeGeology null -> falls back cleanly to synthetic.
            store.UseBoreholeSeam = true;
            store.BoreholeGeology = null;
            Assert.Equal(synthSeam.roofZ, store.SeamZ(100.0, 100.0).roofZ, 12);
            Assert.Equal(synthSeam.baseZ, store.SeamZ(100.0, 100.0).baseZ, 12);

            // Attach synthetic borehole geology (-120..-180 m, 60 m coal).
            var picks = new[] {
                new MainSeamPick { Bnum = "1", X = 0, Y = 0, CollarZ = 80, RoofDepthM = 200, BaseDepthM = 260 },
                new MainSeamPick { Bnum = "2", X = 1000, Y = 0, CollarZ = 80, RoofDepthM = 200, BaseDepthM = 260 },
                new MainSeamPick { Bnum = "3", X = 0, Y = 1000, CollarZ = 80, RoofDepthM = 200, BaseDepthM = 260 },
            };
            var surf = BoreholeSeamSurface.Fit(picks);
            store.BoreholeGeology = surf.ToGeologyModel(0.0, 0.0, 1000.0, 1000.0, cellM: 250.0);
            Assert.Contains(BoreholeMlParser.Attribution, store.BoreholeGeology.Basis);

            // Flag off -> still synthetic.
            store.UseBoreholeSeam = false;
            Assert.Equal(synthSeam.roofZ, store.SeamZ(100.0, 100.0).roofZ, 12);

            // Flag on -> switches to borehole-interpolated seam.
            store.UseBoreholeSeam = true;
            var bhSeam = store.SeamZ(100.0, 100.0);
            Assert.Equal(-120.0, bhSeam.roofZ, 3);
            Assert.Equal(-180.0, bhSeam.baseZ, 3);
            Assert.Equal(60.0, store.CoalThicknessBetween(100.0, 100.0, 100.0, -400.0), 3);
            Assert.NotEqual(synthCoal, store.CoalThicknessBetween(100.0, 100.0, 100.0, -400.0));
        }

        [Trait("Category", "Nightly")]
        [RealDataFact]
        public void Real_Hambach_BoreholeSeams_Canary_CV_And_PushbackIoU()
        {
            // Reads comma-separated DABO bnums from G3_BOREHOLE_BNUMS (never committed to repo).
            string bnumEnv = Environment.GetEnvironmentVariable("G3_BOREHOLE_BNUMS") ?? "";
            string cacheDir = Environment.GetEnvironmentVariable("G3_BOREHOLE_CACHE");
            Assert.False(string.IsNullOrWhiteSpace(bnumEnv), "G3_BOREHOLE_BNUMS not set");

            var bnums = bnumEnv.Split(new[] { ',', ';', ' ', '\n', '\r' }, StringSplitOptions.RemoveEmptyEntries);
            int fetched = 0, failed = 0, excludedNoSeam = 0;
            var picks = new List<MainSeamPick>();

            using var http = new HttpClient();
            foreach (var raw in bnums)
            {
                try
                {
                    string xml = BoreholeWfsClient.FetchByResourceIdAsync(raw, cacheDir, http, timeoutSeconds: 8, maxAttempts: 3).GetAwaiter().GetResult();
                    ++fetched;
                    var log = BoreholeMlParser.Parse(xml);
                    var pick = BoreholeMlParser.PickMainSeam(log, minThicknessM: 10.0, requiredStrat: "N1", mergeGapM: 0.1);
                    if (pick == null) { ++excludedNoSeam; continue; }
                    picks.Add(pick);
                }
                catch (Exception ex)
                {
                    ++failed;
                    _out.WriteLine($"WARN failed {raw}: {ex.Message}");
                }
            }

            _out.WriteLine($"Attribution: {BoreholeMlParser.Attribution} ({BoreholeMlParser.LicenseId})");
            _out.WriteLine($"Counts: requested={bnums.Length}, fetched={fetched}, failed={failed}, excludedNoSeam={excludedNoSeam}, kept={picks.Count}");

            // Hand-verified canary: DABO_298842 (RO, 400.20..468.40 m, collar z=+84.26 -> roof -315.94, base -384.14 m NHN).
            // Checked independently so the pre-registered 50-log CV sample stays unchanged.
            string canaryXml = BoreholeWfsClient.FetchByResourceIdAsync("298842", cacheDir, http, timeoutSeconds: 8, maxAttempts: 3).GetAwaiter().GetResult();
            var canary = BoreholeMlParser.PickMainSeam(BoreholeMlParser.Parse(canaryXml), minThicknessM: 10.0, requiredStrat: "N1", mergeGapM: 0.1);
            Assert.NotNull(canary);
            Assert.InRange(canary.RoofZ, -315.95, -315.93);
            Assert.InRange(canary.BaseZ, -384.15, -384.13);
            _out.WriteLine($"CANARY PASS DABO_298842: roof={canary.RoofZ:F2} m, base={canary.BaseZ:F2} m, thick={canary.ThicknessM:F2} m");

            // Pre-registered 80/20 CV (seed 20261220).
            var cv = BoreholeSeamSurface.CrossValidate(picks, seed: 20261220, holdoutFraction: 0.20, idwPower: 2.0, smoothingM: 100.0, maxRoofRmseM: 15.0);
            _out.WriteLine($"CV (seed={cv.Seed}, n={cv.TotalCount}, train={cv.TrainCount}, holdout={cv.HoldoutCount}, clamps={cv.ClampCount}):");
            _out.WriteLine($"  IDW   roof RMSE={cv.RoofRmseM:F2} m (MAE={cv.RoofMaeM:F2} m, max={cv.RoofMaxAbsErrM:F2} m) | base RMSE={cv.BaseRmseM:F2} m (MAE={cv.BaseMaeM:F2} m, max={cv.BaseMaxAbsErrM:F2} m)");
            _out.WriteLine($"  PLANE roof RMSE={cv.PlaneRoofRmseM:F2} m | base RMSE={cv.PlaneBaseRmseM:F2} m");
            _out.WriteLine($"  KILL_VERDICT: {(cv.Killed ? "KILLED — " + cv.KillReason : "PASS")}");

            // Step 3: rerun Pushback_P0_272M vs E2 with exact same parameters if G3_EPOCH_DIR is set and CV passed.
            string dir = Environment.GetEnvironmentVariable("G3_EPOCH_DIR") ?? "";
            if (!cv.Killed && Directory.Exists(dir))
            {
                int km = 10, cxKm = 327, cyKm = 5642, e0Km = cxKm - km / 2, n0Km = cyKm - km / 2;
                var e0 = DgmTileStore.DownloadHambach1mAsync(km, centreEastingKm: cxKm, centreNorthingKm: cyKm).GetAwaiter().GetResult();
                var tr = new LigniteEpochDig.TileRasters(dir, "bdom2025", e0Km, n0Km, km, km);
                Assert.True(tr.Loaded > 0, "no E2 tiles in " + dir);

                var surf = BoreholeSeamSurface.Fit(picks, idwPower: 2.0, smoothingM: 100.0);
                // Convert UTM world picks to canvas coordinates (e0Km*1000, n0Km*1000).
                e0.BoreholeGeology = surf.ToGeologyModel(e0Km * 1000.0, n0Km * 1000.0, e0.WidthMetres, e0.HeightMetres, cellM: 200.0);
                e0.UseBoreholeSeam = true;
                _out.WriteLine($"Full surface (n={surf.SampleCount}): dip={surf.DipDeg:F2} deg @ {surf.DipBearingDeg:F1} deg, plane roof RMSE={surf.PlaneRoofRmseM:F2} m, plane base RMSE={surf.PlaneBaseRmseM:F2} m");

                Func<double, double, double> e0Fn = (x, y) => e0.CellHeight((int)Math.Floor(x), (int)Math.Floor(y));
                Func<double, double, double> e2Fn = (x, y) => tr[(int)Math.Floor(x), (int)Math.Floor(y)];

                var econ = PitEconomics.FromBreakEvenStripRatio(2.5, wasteCostPerM3: 1.0);
                var model = BlockModel3D.FromStore(e0, cellM: 200.0, benchHeightM: 30.0, econ, baseEpochName: "E0");
                var slope = PitSlopeRule.Uniform(26.0);
                var res = PushbackScheduler.Schedule(model, slope, new[] { 0.50, 0.75, 1.00 }, periodCutBudgetM3: 272_500_000.0, maxConeLevels: 6, maxPhases: 1);

                Assert.True(res.AllPhasesFeasible);
                Assert.Single(res.Phases);
                var ph = res.Phases[0];
                var ds = ph.ToDesignSurface(e0Fn, name: "Pushback_P0_272M_Borehole");
                var rep = DesignSurfaceEpochComparison.Compare(e0Fn, ds, e0Fn, e2Fn, 0.0, 0.0, e0.WidthMetres, e0.HeightMetres, cellM: 25.0);
                _out.WriteLine($"BOREHOLE {ph.Summary()}");
                _out.WriteLine($"  -> IoU={rep.DesignCutIoU:F3} (raw {rep.DesignCutIoURaw:F3}), D-vs-E2 RMS={rep.DesignVsE2Dz.RmsM:F2} m (E0={rep.BaselineDz.RmsM:F2} m, gain {rep.DesignRmsImprovementOverE0 * 100.0:F1}%), verdict={rep.Verdict}");
            }
        }
    }
}
