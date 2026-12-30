using System;
using System.Linq;
using Slingshot.Core;
using Xunit;
using Xunit.Abstractions;

namespace Slingshot.Tests
{
    public class MoonAssistTests
    {
        private readonly ITestOutputHelper _out;
        public MoonAssistTests(ITestOutputHelper o) { _out = o; }

        private static SearchRequest Request(Ephemeris eph, string target, DateTime from, double span, int flybys)
        {
            var req = new SearchRequest
            {
                Origin = eph.IndexOf("Earth"), Target = eph.IndexOf(target), Mode = ArrivalMode.Capture,
                ParkingRadius = 6571e3, EarliestDeparture = RssFixture.UT(from.Year, from.Month, from.Day),
                DepartureSpan = span * Units.Year, MaxFlybys = flybys, TimeWeight = 0.3, MaxTripTime = 8 * Units.Year,
                CapturePeriapsisAlt = 500e3, CaptureApoapsisAlt = 2000e6
            };
            foreach (var n in new[] { "Venus", "Earth", "Mars", "Jupiter" }) req.FlybyCandidates.Add(eph.IndexOf(n));
            return req;
        }

        [Fact]
        public void Tables_JupiterMoonsCutTheCaptureBurn()
        {
            var eph = RssFixture.Build();
            var req = Request(eph, "Jupiter", new DateTime(1995, 1, 1), 1, 0);
            var tables = MoonAssist.BuildTables(eph, req);
            Assert.Equal(4, tables.Count); // Io, Europa, Ganymede, Callisto
            var jup = eph.Find("Jupiter");
            double rp = jup.Radius + 500e3, ra = jup.Radius + 2000e6;
            foreach (double vInf in new[] { 3000.0, 5600, 8000 })
            {
                double direct = Math.Sqrt(vInf * vInf + 2 * jup.Mu / rp) - MoonAssist.CaptureSpeed(jup.Mu, rp, ra);
                var line = $"v∞ {vInf / 1000:F1} km/s: direct {direct:F0} m/s";
                foreach (var t in tables)
                    line += $", {eph[t.Moon]} {t.Lookup(vInf, 0):F0}/{t.Lookup(vInf, 0.2):F0}";
                _out.WriteLine(line);
                // at least one moon must help by a useful amount (less for slow arrivals: there is less to take away)
                Assert.True(tables.Min(t => Math.Min(t.Lookup(vInf, 0), t.Lookup(vInf, 0.05))) < direct - 40, line);
            }
        }

        [Fact]
        public void Design_ApproachInTheMoonsPlane_IsFeasible()
        {
            var eph = RssFixture.Build();
            var jup = eph.Find("Jupiter"); var io = eph.Find("Io");
            double rp = jup.Radius + 500e3, ra = jup.Radius + 2000e6;
            double vCap = MoonAssist.CaptureSpeed(jup.Mu, rp, ra);
            double rm = io.Orbit.A, vmc = Math.Sqrt(jup.Mu / rm);
            var n = Vec3.UnitZ;
            foreach (double dec in new[] { 0.0, 0.02, 0.2 })
            {
                var sHat = new Vec3(Math.Cos(dec), 0, Math.Sin(dec));
                var p = MoonAssist.DesignApproach(sHat, 3000, n, _ => rm, N => Vec3.Cross(n, N) * vmc, jup.Mu, io.Mu,
                    eph.MinFlybyRadius(io.Index, 100e3), rp, vCap, eph.MinFlybyRadius(jup.Index, 100e3));
                double direct = Math.Sqrt(3000.0 * 3000 + 2 * jup.Mu / rp) - vCap;
                _out.WriteLine($"dec {dec:F2}: capture {p.CaptureDv:F0} m/s (direct {direct:F0}), approach periapsis {(p.PreRp - jup.Radius) / 1000:F0} km alt, Io pass {(p.MoonRp - io.Radius) / 1000:F0} km alt");
                Assert.True(p.Valid);
                Assert.True(p.CaptureDv < direct - 20);
                Assert.True(p.MoonRp >= eph.MinFlybyRadius(io.Index, 100e3) - 1);
            }
        }

        [Fact]
        public void Search_JupiterCapture_PicksAMoon()
        {
            var eph = RssFixture.Build();
            var req = Request(eph, "Jupiter", new DateTime(1995, 1, 1), 1.5, 0);
            var res = RouteSearch.Run(eph, req);
            Assert.Null(res.Error);
            var b = res.Balanced;
            _out.WriteLine($"{b.RouteString(eph)} dep {RssFixture.Date(b.DepartureTime):yyyy-MM-dd} arrival {b.ArrivalDv:F0} m/s (direct {b.ArrivalDvDirect:F0}) total {b.TotalDv:F0}");
            Assert.True(b.MoonAssist >= 0, "expected a moon-assisted capture");
            Assert.True(b.ArrivalDv < b.ArrivalDvDirect - MoonAssist.MinSaving);

            req.UseMoonAssist = false;
            var plain = RouteSearch.Run(eph, req);
            _out.WriteLine($"without moons: {plain.Balanced.RouteString(eph)} total {plain.Balanced.TotalDv:F0}");
            Assert.True(plain.Balanced.MoonAssist < 0);
            Assert.True(b.TotalDv < plain.Balanced.TotalDv);
        }

        [Fact]
        public void FlyJupiterMission_WithMoonAssistedCapture()
        {
            var eph = RssFixture.Build();
            var req = Request(eph, "Jupiter", new DateTime(1995, 1, 1), 1.5, 0);
            var res = RouteSearch.Run(eph, req);
            Assert.Null(res.Error);
            var tr = res.Balanced;
            var plan = MissionPlan.FromTrajectory(eph, tr, req, 7, "Clipper");
            Assert.True(plan.HasMoon, "plan should use a moon");
            _out.WriteLine($"{plan.Route} + {plan.MoonName}: plan Δv {plan.TotalDv:F0}, capture {plan.ArrivalDv:F0} (direct {plan.ArrivalDvDirect:F0})");
            foreach (var s in plan.Steps) _out.WriteLine($"  {RssFixture.Date(s.UT):yyyy-MM-dd HH:mm} {s.Title(plan)}");

            // the plan must survive a save/load
            plan = MissionPlan.Load(plan.Save());
            Assert.True(plan.HasMoon);

            var g = new MissionGuidance(eph, plan);
            Targeting.Log = null;
            var earth = eph.Find("Earth");
            var n = Flyby.PreferredCaptureNormal(plan.VInfOut[0]);
            var x = Vec3.Cross(n, Vec3.UnitZ).Normalized; var y = Vec3.Cross(n, x);
            double rPark = earth.Radius + 200e3;
            var ship = new ShipState(earth.Index, x * rPark, y * Math.Sqrt(earth.Mu / rPark), plan.Times[0] - 5 * Units.Day);
            var prop = g.Propagator;
            var rng = new Random(3);
            double spent = 0, capture = 0;
            int moon = eph.IndexOf(plan.MoonName);

            foreach (var step in plan.Steps)
            {
                if (!step.IsBurn) { step.Status = StepStatus.Done; continue; }
                var pr = g.PredictStep(step, ship);
                _out.WriteLine($"   coast: {eph[pr.Body]} entered {pr.Enc.Entered} rp {pr.Enc.PeriapsisRadius / 1000:F0} km (want {pr.PlanRp / 1000:F0}) miss {pr.Miss / 1000:F0} km  {pr.Enc.Note}"
                    + (pr.After != null ? $" → {eph[pr.AfterBody]} periapsis {(pr.After.PeriapsisRadius - eph[pr.AfterBody].Radius) / 1000:F0} km alt (want {(pr.AfterPlanRp - eph[pr.AfterBody].Radius) / 1000:F0})" : ""));
                var sol = g.PlanStep(step, ship, ship.T + 600);
                var dv = sol.DeltaV * (1 + 0.003 * (rng.NextDouble() * 2 - 1));
                dv = dv + Vec3.Cross(dv, new Vec3(rng.NextDouble(), rng.NextDouble(), rng.NextDouble()).Normalized) * 0.0017;
                var before = prop.StateAt(ship, sol.UT);
                ship = new ShipState(before.Body, before.R, before.V + dv, sol.UT);
                spent += sol.DeltaV.Magnitude;
                if (step.Kind == StepKind.Capture) capture = sol.DeltaV.Magnitude;
                step.Status = StepStatus.Done;
                _out.WriteLine($"{RssFixture.Date(sol.UT):yyyy-MM-dd HH:mm} {step.Title(plan),-45} dv {sol.DeltaV.Magnitude,8:F1} m/s  {sol.Message}  miss {sol.MissDistance / 1000:F1} km body {eph[sol.AimBody >= 0 ? sol.AimBody : 0]}");
            }
            var final = prop.StateAt(ship, ship.T + 3600);
            var jup = eph.Find("Jupiter");
            Assert.Equal(jup.Index, final.Body);
            var info = Kepler.Info(final.R, final.V, jup.Mu);
            _out.WriteLine($"final orbit: e {info.E:F3} rp {(info.Rp - jup.Radius) / 1000:F0} km alt, ra {(info.Ra - jup.Radius) / 1e6:F0} Mm alt; capture {capture:F0} m/s (direct would be {plan.ArrivalDvDirect:F0}); total {spent:F0} vs plan {plan.TotalDv:F0}");
            Assert.True(info.E < 1, "should be captured");
            Assert.InRange(info.Rp - jup.Radius, 0, 5000e3);
            Assert.True(capture < plan.ArrivalDvDirect - 30, "the moon flyby should shrink the capture burn");
            Assert.True(spent < plan.TotalDv + 400, "corrections should cost little");
        }
    }
}
