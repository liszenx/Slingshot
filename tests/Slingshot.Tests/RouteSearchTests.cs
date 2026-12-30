using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using Slingshot.Core;
using Xunit;
using Xunit.Abstractions;

namespace Slingshot.Tests
{
    public class RouteSearchTests
    {
        private readonly ITestOutputHelper _out;
        public RouteSearchTests(ITestOutputHelper o) { _out = o; }

        private static SearchRequest Request(Ephemeris eph, string target, DateTime from, double spanYears, int maxFlybys, double weight, ArrivalMode mode)
        {
            var req = new SearchRequest
            {
                Origin = eph.IndexOf("Earth"),
                Target = eph.IndexOf(target),
                Mode = mode,
                ParkingRadius = 6371e3 + 200e3,
                EarliestDeparture = RssFixture.UT(from.Year, from.Month, from.Day),
                DepartureSpan = spanYears * Units.Year,
                MaxFlybys = maxFlybys,
                TimeWeight = weight,
                MaxTripTime = 12 * Units.Year,
            };
            foreach (var n in new[] { "Venus", "Earth", "Mars", "Jupiter", "Saturn", "Uranus", "Mercury" })
                req.FlybyCandidates.Add(eph.IndexOf(n));
            return req;
        }

        private void Dump(Ephemeris eph, SearchResult res)
        {
            _out.WriteLine($"sequences tried: {res.SequencesTried}  error: {res.Error}");
            foreach (var t in res.Routes)
                _out.WriteLine($"{t.Tag,-28} {t.RouteString(eph),-45} dep {RssFixture.Date(t.DepartureTime):yyyy-MM-dd} " +
                               $"dv {t.TotalDv:F0} (dep {t.DepartureDv:F0} fb {t.FlybyDvTotal:F0} arr {t.ArrivalDv:F0}) tof {t.Tof / Units.Year:F2}y");
        }

        [Fact]
        public void Ephemeris_EarthIsNearOneAuAndMoonOrbitsEarth()
        {
            var eph = RssFixture.Build();
            double t = RssFixture.UT(1975, 1, 1);
            eph.StateRelativeTo(eph.IndexOf("Earth"), 0, t, out var r, out var v);
            Assert.InRange(r.Magnitude, 1.47e11, 1.53e11);
            Assert.InRange(v.Magnitude, 29000, 31000);
            // Earth on 1 Jan is near perihelion (Jan 3)
            Assert.InRange(r.Magnitude, 1.470e11, 1.475e11);
            Assert.InRange(eph.Find("Earth").Soi, 9.0e8, 9.4e8);
        }

        [Fact]
        public void Mars1975_DirectWindowMatchesViking()
        {
            var eph = RssFixture.Build();
            var req = Request(eph, "Mars", new DateTime(1975, 3, 1), 300.0 / 365.25, 0, 0.0, ArrivalMode.Flyby);
            req.MaxTripTime = 1.0 * Units.Year; // Viking-class transfer, not the slow multi-year paths
            var sw = Stopwatch.StartNew();
            var res = RouteSearch.Run(eph, req);
            _out.WriteLine($"time {sw.ElapsedMilliseconds} ms");
            Dump(eph, res);
            Assert.Null(res.Error);
            var best = res.Cheapest;
            var date = RssFixture.Date(best.DepartureTime);
            // Viking 1 launched 1975-08-20, Viking 2 1975-09-09; C3 ~ 11-13 km²/s²
            Assert.InRange(date, new DateTime(1975, 7, 1), new DateTime(1975, 10, 31));
            Assert.InRange(best.DepartureDv, 3400, 4100);
        }

        [Fact]
        public void Saturn1977_FindsJupiterAssistLikeVoyager()
        {
            var eph = RssFixture.Build();
            var req = Request(eph, "Saturn", new DateTime(1976, 6, 1), 3.0, 1, 0.6, ArrivalMode.Flyby);
            var sw = Stopwatch.StartNew();
            var res = RouteSearch.Run(eph, req);
            _out.WriteLine($"time {sw.ElapsedMilliseconds} ms");
            Dump(eph, res);
            Assert.Null(res.Error);
            int jup = eph.IndexOf("Jupiter");
            var ejs = res.Routes.Where(t => t.Sequence.Length == 3 && t.Sequence[1] == jup).OrderBy(t => t.Cost).FirstOrDefault();
            Assert.NotNull(ejs);
            var date = RssFixture.Date(ejs.DepartureTime);
            Assert.InRange(date, new DateTime(1977, 1, 1), new DateTime(1978, 6, 30));
            Assert.True(ejs.Tof < 4.5 * Units.Year, $"tof {ejs.Tof / Units.Year}");
            Assert.True(ejs.TotalDv < 8000);
        }

        [Fact]
        public void Jupiter_CaptureSearchCompletesWithGravityAssistOptions()
        {
            var eph = RssFixture.Build();
            var req = Request(eph, "Jupiter", new DateTime(1990, 1, 1), 3.0, 3, 0.2, ArrivalMode.Capture);
            req.CapturePeriapsisAlt = 1000e6; req.CaptureApoapsisAlt = 20000e6;
            var sw = Stopwatch.StartNew();
            var res = RouteSearch.Run(eph, req);
            _out.WriteLine($"time {sw.ElapsedMilliseconds} ms");
            Dump(eph, res);
            Assert.Null(res.Error);
            Assert.True(res.Cheapest.TotalDv < 7500, "cheapest Jupiter capture should beat ~7.5 km/s");
            Assert.True(sw.Elapsed.TotalSeconds < 120);
        }
    }
}
