using System;
using System.Diagnostics;
using System.Linq;
using Slingshot.Core;
using Xunit;
using Xunit.Abstractions;

namespace Slingshot.Tests
{
    public class TargetingTests
    {
        private readonly ITestOutputHelper _out;
        public TargetingTests(ITestOutputHelper o) { _out = o; }

        /// <summary>Circular parking orbit whose plane contains the departure asymptote.</summary>
        private static ShipState Parking(Ephemeris eph, Vec3 vInf, double alt, double t)
        {
            var earth = eph.Find("Earth");
            double r = earth.Radius + alt;
            var n = Flyby.PreferredCaptureNormal(vInf);        // ⟂ vInf, closest to +Z
            var x = Vec3.Cross(n, Vec3.UnitZ);
            if (x.Magnitude < 1e-6) x = Vec3.UnitX;
            x = x.Normalized;
            var y = Vec3.Cross(n, x);
            double vc = Math.Sqrt(earth.Mu / r);
            return new ShipState(earth.Index, x * r, y * vc, t);
        }

        private static Trajectory Plan(Ephemeris eph, string target, DateTime from, double span, int flybys, double w, double maxTrip)
        {
            var req = new SearchRequest
            {
                Origin = eph.IndexOf("Earth"), Target = eph.IndexOf(target), Mode = ArrivalMode.Flyby,
                ParkingRadius = 6571e3, EarliestDeparture = RssFixture.UT(from.Year, from.Month, from.Day),
                DepartureSpan = span * Units.Year, MaxFlybys = flybys, TimeWeight = w, MaxTripTime = maxTrip * Units.Year
            };
            foreach (var n in new[] { "Venus", "Earth", "Mars", "Jupiter" }) req.FlybyCandidates.Add(eph.IndexOf(n));
            var res = RouteSearch.Run(eph, req);
            Assert.Null(res.Error);
            return res.Balanced;
        }

        [Fact]
        public void Departure_HitsMarsAimPoint()
        {
            var eph = RssFixture.Build();
            var plan = Plan(eph, "Mars", new DateTime(1975, 6, 1), 0.5, 0, 0, 1.0);
            var prop = new PatchedConicPropagator(eph);
            var aim = Aim.FromPlan(eph, plan, 1, ArrivalMode.Capture, 100e3);
            var park = Parking(eph, plan.VInfOut[0], 200e3, plan.DepartureTime - 3 * 3600);
            var sw = Stopwatch.StartNew();
            var sol = Targeting.SolveDeparture(prop, eph, park, plan.VInfOut[0], plan.DepartureTime, park.T, aim, plan.ArrivalTime + 60 * Units.Day);
            _out.WriteLine($"{sw.ElapsedMilliseconds} ms, iters {sol.Iterations}, {sol.Message}, dv {sol.DeltaV.Magnitude:F1} (plan {plan.DepartureDv:F1}), miss {sol.MissDistance / 1000:F1} km, dt {sol.TimeError / 3600:F2} h, rp {sol.Predicted.PeriapsisRadius / 1000:F0} km vs aim {aim.PeriapsisRadius / 1000:F0}");
            Assert.True(sol.Predicted.Entered, sol.Predicted.Note);
            Assert.True(sol.MissDistance < 100e3, "miss " + sol.MissDistance);
            Assert.InRange(sol.DeltaV.Magnitude, plan.DepartureDv - 150, plan.DepartureDv + 150);
        }

        [Fact]
        public void JupiterFlyby_ThenCorrectionReachesSaturn()
        {
            var eph = RssFixture.Build();
            var plan = Plan(eph, "Saturn", new DateTime(1977, 1, 1), 1.0, 1, 0.6, 6.0);
            _out.WriteLine(plan.RouteString(eph) + $" dep {RssFixture.Date(plan.DepartureTime):yyyy-MM-dd}");
            Assert.Equal(3, plan.Sequence.Length);
            var prop = new PatchedConicPropagator(eph);
            var aimJ = Aim.FromPlan(eph, plan, 1, ArrivalMode.Flyby, 100e3);
            var aimS = Aim.FromPlan(eph, plan, 2, ArrivalMode.Flyby, 100e3);
            var park = Parking(eph, plan.VInfOut[0], 200e3, plan.DepartureTime - 3 * 3600);

            var sw = Stopwatch.StartNew();
            var dep = Targeting.SolveDeparture(prop, eph, park, plan.VInfOut[0], plan.DepartureTime, park.T, aimJ, plan.Times[1] + 100 * Units.Day,
                null, aimS, plan.Times[2] + 200 * Units.Day);
            _out.WriteLine($"departure: {sw.ElapsedMilliseconds} ms {dep.Message} dv {dep.DeltaV.Magnitude:F1} aimed at body {dep.AimBody} miss {dep.MissDistance / 1000:F1} km");
            Assert.NotNull(dep.Intermediate);
            _out.WriteLine($"  Jupiter periapsis {dep.Intermediate.PeriapsisRadius / 1000:F0} km (plan {aimJ.PeriapsisRadius / 1000:F0}), Saturn rp {dep.Predicted.PeriapsisRadius / 1000:F0} km");
            Assert.Equal(aimS.Body, dep.AimBody);
            Assert.True(dep.MissDistance < 500e3, "Saturn miss after departure " + dep.MissDistance);

            // Simulate a 0.1% departure execution error, then fix it with a correction 120 days after Jupiter.
            var depBefore = prop.StateAt(park, dep.UT);
            var flown = new ShipState(depBefore.Body, depBefore.R, depBefore.V + dep.DeltaV * 1.001, dep.UT);
            var jup = prop.FindEncounter(flown, aimJ.Body, plan.Times[1] + 100 * Units.Day);
            Assert.True(jup.Entered);
            var free = prop.FindEncounter(flown, aimS.Body, plan.Times[2] + 200 * Units.Day);
            double freeMiss = aimS.Miss(free);
            _out.WriteLine($"with 0.1% burn error, uncorrected Saturn: entered {free.Entered} miss {freeMiss / 1000:F0} km");

            // Early correction (10 days after departure) aimed through Jupiter to Saturn: should be cheap.
            double tcmT = dep.UT + 10 * Units.Day;
            var before = prop.StateAt(flown, tcmT);
            Assert.Equal(eph.IndexOf("Sun"), before.Body);
            sw.Restart();
            var tcm = Targeting.SolveBurnThrough(prop, before, aimJ, aimS, Vec3.Zero, plan.Times[1] + 100 * Units.Day, plan.Times[2] + 200 * Units.Day, 100);
            _out.WriteLine($"TCM: {sw.ElapsedMilliseconds} ms {tcm.Message} dv {tcm.DeltaV.Magnitude:F2} m/s, aimed at {tcm.AimBody}, miss {tcm.MissDistance / 1000:F1} km, dt {tcm.TimeError / 3600:F1} h, Jupiter rp {tcm.Intermediate?.PeriapsisRadius / 1000:F0} km");
            Assert.True(tcm.Predicted.Entered);
            Assert.Equal(aimS.Body, tcm.AimBody);
            Assert.True(tcm.MissDistance < 100e3);
            Assert.True(tcm.DeltaV.Magnitude < 30, "early correction should be cheap");
        }

        [Fact]
        public void Capture_ProducesRequestedApoapsis()
        {
            double mu = 4.282837362069909e13;
            var peri = new ShipState(0, new Vec3(3.8e6, 0, 0), new Vec3(0, 5200, 0), 0);
            var sol = Targeting.SolveCapture(peri, mu, 20e6);
            var after = Kepler.Info(peri.R, peri.V + sol.DeltaV, mu);
            Assert.True(Math.Abs(after.Ra - 20e6) < 1000, $"ra {after.Ra}");
            Assert.True(sol.DeltaV.Magnitude > 0);
        }
    }
}
