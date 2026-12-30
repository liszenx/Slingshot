using System;
using System.Linq;
using Slingshot.Core;
using Xunit;
using Xunit.Abstractions;

namespace Slingshot.Tests
{
    public class MissionTests
    {
        private readonly ITestOutputHelper _out;
        public MissionTests(ITestOutputHelper o) { _out = o; }

        private (Ephemeris eph, MissionPlan plan, SearchRequest req, Trajectory tr) MakePlan(string target, DateTime from, double span, int flybys, double w, ArrivalMode mode)
        {
            var eph = RssFixture.Build();
            var req = new SearchRequest
            {
                Origin = eph.IndexOf("Earth"), Target = eph.IndexOf(target), Mode = mode,
                ParkingRadius = 6571e3, EarliestDeparture = RssFixture.UT(from.Year, from.Month, from.Day),
                DepartureSpan = span * Units.Year, MaxFlybys = flybys, TimeWeight = w, MaxTripTime = 8 * Units.Year,
                CapturePeriapsisAlt = 500e3, CaptureApoapsisAlt = 2000e6
            };
            foreach (var n in new[] { "Venus", "Earth", "Mars", "Jupiter" }) req.FlybyCandidates.Add(eph.IndexOf(n));
            var res = RouteSearch.Run(eph, req);
            Assert.Null(res.Error);
            var plan = MissionPlan.FromTrajectory(eph, res.Balanced, req, 42, "Test probe");
            return (eph, plan, req, res.Balanced);
        }

        [Fact]
        public void SaveLoad_RoundTrip()
        {
            var (eph, plan, _, _) = MakePlan("Mars", new DateTime(1975, 6, 1), 0.5, 0, 0, ArrivalMode.Capture);
            plan.Steps[0].Status = StepStatus.Done;
            var back = MissionPlan.Load(plan.Save());
            Assert.Equal(plan.Route, back.Route);
            Assert.Equal(plan.Times, back.Times);
            Assert.Equal(plan.Steps.Count, back.Steps.Count);
            Assert.Equal(StepStatus.Done, back.Steps[0].Status);
            Assert.Equal(plan.VInfOut[0].X, back.VInfOut[0].X);
        }

        [Fact]
        public void FlyWholeSaturnMission_StepByStep()
        {
            var (eph, plan, req, tr) = MakePlan("Saturn", new DateTime(1977, 1, 1), 1.0, 1, 0.6, ArrivalMode.Capture);
            _out.WriteLine($"{plan.Route}: {plan.Steps.Count} steps, plan Δv {plan.TotalDv:F0} m/s");
            foreach (var s in plan.Steps) _out.WriteLine($"  {RssFixture.Date(s.UT):yyyy-MM-dd} {s.Title(plan)}");

            var g = new MissionGuidance(eph, plan);
            var earth = eph.Find("Earth");
            // 200 km parking orbit inclined 28.5°, oriented so the departure is possible in-plane
            var n = Flyby.PreferredCaptureNormal(plan.VInfOut[0]);
            var x = Vec3.Cross(n, Vec3.UnitZ).Normalized; var y = Vec3.Cross(n, x);
            double rPark = earth.Radius + 200e3;
            var ship = new ShipState(earth.Index, x * rPark, y * Math.Sqrt(earth.Mu / rPark), plan.Times[0] - 5 * Units.Day);
            var prop = g.Propagator;
            var rng = new Random(1);
            double spent = 0;

            foreach (var step in plan.Steps)
            {
                if (!step.IsBurn) { step.Status = StepStatus.Done; continue; }
                {
                    int k = step.Kind == StepKind.PoweredFlyby ? step.Encounter - 1 : step.Encounter;
                    var coast = g.Predict(ship, k);
                    _out.WriteLine($"   coast to {plan.BodyNames[k]}: entered {coast.Entered} rp {coast.PeriapsisRadius / 1000:F0} km miss {g.Miss(coast, k) / 1000:F0} km dt {(coast.TPeriapsis - plan.Times[k]) / 3600:F1} h  {coast.Note}");
                }
                var sol = g.PlanStep(step, ship, ship.T + 600);
                Assert.False(double.IsNaN(sol.UT), sol.Message);
                // fly the burn with a 0.3% magnitude error and a 0.1° pointing error
                var dv = sol.DeltaV * (1 + 0.003 * (rng.NextDouble() * 2 - 1));
                dv = dv + Vec3.Cross(dv, new Vec3(rng.NextDouble(), rng.NextDouble(), rng.NextDouble()).Normalized) * 0.0017;
                var before = prop.StateAt(ship, sol.UT);
                ship = new ShipState(before.Body, before.R, before.V + dv, sol.UT);
                spent += sol.DeltaV.Magnitude;
                step.Status = StepStatus.Done;
                _out.WriteLine($"{RssFixture.Date(sol.UT):yyyy-MM-dd} {step.Title(plan),-40} dv {sol.DeltaV.Magnitude,8:F1} m/s  {sol.Message}  aim-miss {sol.MissDistance / 1000:F1} km at body {sol.AimBody} dt {sol.TimeError / 3600:F1} h, iters {sol.Iterations}");
            }
            // after the capture burn we should be bound to Saturn
            var final = prop.StateAt(ship, ship.T + 3600);
            var sat = eph.Find("Saturn");
            Assert.Equal(sat.Index, final.Body);
            var info = Kepler.Info(final.R, final.V, sat.Mu);
            _out.WriteLine($"final orbit around Saturn: e {info.E:F3} rp {(info.Rp - sat.Radius) / 1000:F0} km alt, ra {(info.Ra - sat.Radius) / 1e6:F0} Mm alt; total spent {spent:F0} m/s vs plan {plan.TotalDv:F0}");
            Assert.True(info.E < 1, "should be captured");
            Assert.InRange(info.Rp - sat.Radius, 0, 5000e3);
            Assert.True(spent < plan.TotalDv + 400, "corrections should cost little");
        }
    }
}
