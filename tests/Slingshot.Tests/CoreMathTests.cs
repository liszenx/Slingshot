using System;
using Slingshot.Core;
using Xunit;

namespace Slingshot.Tests
{
    public class CoreMathTests
    {
        const double MuEarth = 398600.4418e9;

        [Fact]
        public void Lambert_MatchesCurtisExample5_2()
        {
            // Curtis, Orbital Mechanics for Engineering Students, Example 5.2 (mu = 398600 km^3/s^2)
            var r1 = new Vec3(5000e3, 10000e3, 2100e3);
            var r2 = new Vec3(-14600e3, 2500e3, 7000e3);
            var sols = Lambert.Solve(r1, r2, 3600, 398600e9, 0);
            Assert.Single(sols);
            var v1 = sols[0].V1; var v2 = sols[0].V2;
            Assert.Equal(-5992.5, v1.X, 0); Assert.Equal(1925.4, v1.Y, 0); Assert.Equal(3245.6, v1.Z, 0);
            Assert.Equal(-3312.5, v2.X, 0); Assert.Equal(-4196.6, v2.Y, 0); Assert.Equal(-385.29, v2.Z, 0);
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        public void Lambert_SolutionsPropagateToTarget(int maxRevs)
        {
            var r1 = new Vec3(7000e3, 1000e3, 300e3);
            var r2 = new Vec3(-3000e3, 9000e3, 1500e3);
            double tof = 6 * 3600 * (maxRevs + 1);
            var sols = Lambert.Solve(r1, r2, tof, MuEarth, maxRevs);
            Assert.NotEmpty(sols);
            foreach (var s in sols)
            {
                Kepler.Propagate(r1, s.V1, tof, MuEarth, out var r, out var v);
                Assert.True((r - r2).Magnitude < 1.0, $"rev {s.Revolutions} low={s.LowPath} miss {(r - r2).Magnitude} m");
                Assert.True((v - s.V2).Magnitude < 1e-3, $"velocity mismatch {(v - s.V2).Magnitude}");
            }
        }

        [Fact]
        public void Lambert_HeliocentricLongTransfer()
        {
            const double muSun = 1.3271244004193938e20;
            var r1 = new Vec3(1.496e11, 0, 0);
            var r2 = new Vec3(-5.2e11, 6.0e11, 1e10);
            double tof = 2.5 * Units.Year;
            var sols = Lambert.Solve(r1, r2, tof, muSun, 0);
            Assert.Single(sols);
            Kepler.Propagate(r1, sols[0].V1, tof, muSun, out var r, out _);
            Assert.True((r - r2).Magnitude < 1000, $"miss {(r - r2).Magnitude}");
        }

        [Fact]
        public void Propagate_RoundTripEllipseAndHyperbola()
        {
            var r0 = new Vec3(7000e3, 0, 0);
            foreach (var v0 in new[] { new Vec3(0, 7500, 1000), new Vec3(0, 12000, 2000) })
            {
                Kepler.Propagate(r0, v0, 50000, MuEarth, out var r1, out var v1);
                Kepler.Propagate(r1, v1, -50000, MuEarth, out var r2, out var v2);
                Assert.True((r2 - r0).Magnitude < 0.01, $"pos {(r2 - r0).Magnitude}");
                Assert.True((v2 - v0).Magnitude < 1e-5);
                // energy conserved
                double e0 = v0.SqrMagnitude / 2 - MuEarth / r0.Magnitude;
                double e1 = v1.SqrMagnitude / 2 - MuEarth / r1.Magnitude;
                Assert.Equal(e0, e1, 3);
            }
        }

        [Fact]
        public void Elements_StateRoundTrip()
        {
            var el = new KeplerElements(9000e3, 0.2, 0.5, 1.2, 0.7, 0.3, 1000, MuEarth);
            el.StateAt(5000, out var r, out var v);
            var el2 = KeplerElements.FromState(r, v, 5000, MuEarth);
            el2.StateAt(12345, out var ra, out var va);
            el.StateAt(12345, out var rb, out var vb);
            Assert.True((ra - rb).Magnitude < 0.01);
            Assert.True((va - vb).Magnitude < 1e-5);
            // consistency with universal-variable propagation
            Kepler.Propagate(r, v, 12345 - 5000, MuEarth, out var rc, out _);
            Assert.True((rc - rb).Magnitude < 0.01);

            // hyperbolic + near-circular-equatorial cases
            var hyp = new KeplerElements(-20000e3, 1.4, 0.2, 0.1, 2.0, 0.5, 0, MuEarth);
            hyp.StateAt(3000, out var rh, out var vh);
            var hyp2 = KeplerElements.FromState(rh, vh, 3000, MuEarth);
            hyp2.StateAt(9000, out var rh2, out _); hyp.StateAt(9000, out var rh3, out _);
            Assert.True((rh2 - rh3).Magnitude < 0.1);

            var circ = KeplerElements.FromState(new Vec3(7000e3, 0, 0), new Vec3(0, Math.Sqrt(MuEarth / 7000e3), 0), 0, MuEarth);
            circ.StateAt(1000, out var rcc, out _);
            Kepler.Propagate(new Vec3(7000e3, 0, 0), new Vec3(0, Math.Sqrt(MuEarth / 7000e3), 0), 1000, MuEarth, out var rcp, out _);
            Assert.True((rcc - rcp).Magnitude < 0.01);
        }

        [Fact]
        public void Flyby_UnpoweredRecoversPeriapsis()
        {
            double vinf = 5000, rp = 7000e3;
            double e = 1 + rp * vinf * vinf / MuEarth;
            double delta = 2 * Math.Asin(1 / e);
            var vin = new Vec3(vinf, 0, 0);
            var vout = new Vec3(vinf * Math.Cos(delta), vinf * Math.Sin(delta), 0);
            var fb = Flyby.Powered(vin, vout, MuEarth, 6500e3);
            Assert.True(fb.Feasible);
            Assert.True(Math.Abs(rp - fb.Rp) < 100, $"rp {fb.Rp}");
            Assert.True(fb.DeltaV < 1e-3);
            // too sharp a turn for the safe altitude: flagged
            var tight = Flyby.Powered(vin, vout, MuEarth, 8000e3);
            Assert.False(tight.Feasible);
        }

        [Fact]
        public void Flyby_BPlaneRoundTrip()
        {
            var vInf = new Vec3(3000, -4000, 1000);
            var h = Flyby.PreferredCaptureNormal(vInf);
            double rp = 7000e3;
            var b = Flyby.AimB(vInf, h, rp, MuEarth);
            // Build an incoming state far away along the asymptote with that offset and check periapsis.
            var s = vInf.Normalized;
            var r0 = b - s * 1e12;
            // energy: v at r0
            double v0 = Math.Sqrt(vInf.SqrMagnitude + 2 * MuEarth / r0.Magnitude);
            var info = Kepler.Info(r0, s * v0, MuEarth);
            Assert.True(Math.Abs(info.Rp - rp) / rp < 0.01, $"rp {info.Rp}");
            Assert.True(Vec3.Dot(info.H.Normalized, h) > 0.99);
            Assert.True(Flyby.BPlaneOf(r0, s * v0, MuEarth, out var sHat, out var b2, out _));
            Assert.True((b2 - b).Magnitude / b.Magnitude < 0.02, $"b {b} vs {b2}");
        }
    }
}
