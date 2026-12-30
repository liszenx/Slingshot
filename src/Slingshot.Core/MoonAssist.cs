using System;
using System.Collections.Generic;

namespace Slingshot.Core
{
    /// <summary>One way to use a moon flyby on the way in to a planet so the capture burn gets smaller.</summary>
    public struct MoonPass
    {
        public bool Valid;
        public double CaptureDv;          // burn at the planet periapsis after the flyby (m/s)
        public double PreRp;              // planet periapsis radius of the approach hyperbola (before the flyby)
        public Vec3 Node;                 // unit vector: where the ship crosses the moon's orbit (planet frame)
        public Vec3 HHat;                 // approach hyperbola plane normal
        public double CrossRadius;        // m
        public double TimeCrossToPrePeri; // s from the crossing to the (never reached) approach periapsis
        public double TimeCrossToPeri;    // s from the crossing to the planet periapsis after the flyby
        public double MoonRp;             // flyby periapsis radius at the moon
        public double MoonVInf;           // speed relative to the moon
        public double Tp;                 // planned UT of the approach hyperbola's periapsis (guidance only)
        public double TCross;             // planned UT of the moon flyby (guidance only)
    }

    /// <summary>Capture-Δv lookup for one moon, used by the route search (v∞ × asymptote declination grid).</summary>
    public sealed class MoonTable
    {
        public int Moon;
        public Vec3 Normal;                 // moon orbit normal (planet frame = inertial axes)
        public double VStep, DecStep;
        public double[,] Dv;                // [vInf index, |dec| index]

        public double Lookup(double vInf, double absDec)
        {
            int nv = Dv.GetLength(0), nd = Dv.GetLength(1);
            double fv = vInf / VStep, fd = absDec / DecStep;
            if (fv >= nv - 1 || fv < 0) return double.PositiveInfinity;
            if (fd > nd - 1) fd = nd - 1;
            int iv = (int)fv, id = Math.Min((int)fd, nd - 2);
            double tv = fv - iv, td = fd - id;
            double a = Dv[iv, id], b = Dv[iv + 1, id], c = Dv[iv, id + 1], d = Dv[iv + 1, id + 1];
            if (double.IsInfinity(a) || double.IsInfinity(b) || double.IsInfinity(c) || double.IsInfinity(d))
            {
                // nearest cell only, so one infeasible corner doesn't poison its neighbours
                return Dv[tv < 0.5 ? iv : iv + 1, td < 0.5 ? id : id + 1];
            }
            return (a * (1 - tv) + b * tv) * (1 - td) + (c * (1 - tv) + d * tv) * td;
        }
    }

    /// <summary>
    /// Moon-assisted capture: on the way in, fly past a big moon so that it slows the ship (relative to the planet)
    /// and the burn at periapsis gets smaller. Galileo used Io this way, Europa Clipper uses Ganymede.
    /// </summary>
    public static class MoonAssist
    {
        /// <summary>Extra cost assumed by the route search for lining the moon up (phasing, corrections).</summary>
        public const double SearchAllowance = 25.0;
        /// <summary>A moon flyby is only used when it saves at least this much.</summary>
        public const double MinSaving = 40.0;

        /// <summary>Moons of a planet that are big enough to help and orbit between the capture periapsis and the SOI edge.</summary>
        public static List<int> Candidates(Ephemeris eph, int planet, double rpTarget)
        {
            var list = new List<int>();
            var p = eph[planet];
            foreach (int c in p.Children)
            {
                var m = eph[c];
                if (m.Mu < 1e11 || m.Orbit == null || m.Orbit.E > 0.2) continue;
                if (m.Orbit.Periapsis < 1.3 * rpTarget) continue;
                if (!double.IsInfinity(p.Soi) && m.Orbit.Apoapsis > 0.5 * p.Soi) continue;
                list.Add(c);
            }
            return list;
        }

        public static double CaptureSpeed(double muP, double rp, double ra)
        {
            double a = (rp + Math.Max(ra, rp)) / 2;
            return Math.Sqrt(muP * (2 / rp - 1 / a));
        }

        /// <summary>
        /// The best moon-relative outgoing velocity for a ship crossing the moon's orbit at position rHat*r with
        /// planet-frame velocity vShip while the moon moves at vMoon: after the flyby the planet periapsis must be rp,
        /// and the periapsis speed should be as close as possible to vCap (the speed of the wanted capture orbit).
        /// Returns false if no allowed flyby keeps the ship heading in.
        /// </summary>
        public static bool BestOutgoing(Vec3 rHat, double r, Vec3 vShip, Vec3 vMoon, double muP, double muM, double rMinM,
            double rp, double vCap, out Vec3 vRelOut, out double cost, out double turn, int samples = 140, int onlySide = 0)
        {
            vRelOut = Vec3.Zero; cost = double.PositiveInfinity; turn = 0;
            var vRel = vShip - vMoon;
            double vinf = vRel.Magnitude;
            if (vinf < 1 || rp >= r) return false;
            double dMax = 2 * Math.Asin(1.0 / (1.0 + rMinM * vinf * vinf / muM));
            double vMr = Vec3.Dot(vMoon, rHat);
            var hor = vMoon - rHat * vMr;
            double vM1 = hor.Magnitude;
            if (vM1 < 1e-6) return false;
            var e1 = hor / vM1;
            var e2 = Vec3.Cross(rHat, e1);
            double vMoonMag = vMoon.Magnitude;
            // the flyby changes the planet-frame speed by at most |Δv_rel| = 2 v∞ sin(δmax/2): scan only that window
            double w0 = vShip.Magnitude, reach = 2 * vinf * Math.Sin(dMax / 2) * 1.02 + 0.5;
            double wLo = Math.Max(Math.Max(1.0, Math.Abs(vMoonMag - vinf)), w0 - reach);
            double wHi = Math.Min(vMoonMag + vinf, w0 + reach);
            if (wHi <= wLo) return false;
            // Penalised objective: |periapsis speed - wanted| plus a steep charge for turning further than the moon
            // allows. It is continuous at the edge of what the moon can do (where the best answer usually sits),
            // so a golden-section search finds that edge precisely and the aim point moves smoothly.
            double Val(double w, out Vec3 vroOut, out double angOut, out double excessOut)
            {
                vroOut = Vec3.Zero; angOut = 0; excessOut = double.PositiveInfinity;
                double q = w * w - 2 * muP / r + 2 * muP / rp;
                if (q <= 0) return double.PositiveInfinity;
                double vh = rp * Math.Sqrt(q) / r;
                if (vh >= w) return double.PositiveInfinity;
                double vr = -Math.Sqrt(w * w - vh * vh); // heading in towards periapsis
                double cs = ((vr - vMr) * (vr - vMr) + vh * vh + vM1 * vM1 - vinf * vinf) / (2 * vh * vM1);
                if (cs > 1 || cs < -1) return double.PositiveInfinity;
                double sn = Math.Sqrt(1 - cs * cs);
                double vp = Math.Sqrt(w * w + 2 * muP / rp - 2 * muP / r);
                double cost = Math.Abs(vp - vCap);
                double bestVal = double.PositiveInfinity;
                for (int sgn = -1; sgn <= 1; sgn += 2)
                {
                    if (onlySide != 0 && sgn != onlySide) continue;
                    var vro = rHat * (vr - vMr) + e1 * (vh * cs - vM1) + e2 * (sgn * vh * sn);
                    double ang = Vec3.Angle(vRel, vro);
                    double excess = Math.Max(0, ang - dMax);
                    double val = cost + 2e5 * excess;
                    if (val < bestVal) { bestVal = val; vroOut = vro; angOut = ang; excessOut = excess; }
                }
                return bestVal;
            }

            double bestV = double.PositiveInfinity, bestW = 0;
            for (int i = 0; i < samples; i++)
            {
                double w = wLo + (wHi - wLo) * (i + 0.5) / samples;
                double v = Val(w, out _, out _, out _);
                if (v < bestV) { bestV = v; bestW = w; }
            }
            if (double.IsInfinity(bestV)) return false;
            double span = (wHi - wLo) / samples;
            double a = Math.Max(wLo, bestW - span), b = Math.Min(wHi, bestW + span);
            const double g = 0.6180339887498949;
            double c1 = b - g * (b - a), d1 = a + g * (b - a);
            double fc = Val(c1, out _, out _, out _), fd = Val(d1, out _, out _, out _);
            for (int i = 0; i < 60 && b - a > 1e-7; i++)
            {
                if (fc < fd) { b = d1; d1 = c1; fd = fc; c1 = b - g * (b - a); fc = Val(c1, out _, out _, out _); }
                else { a = c1; c1 = d1; fc = fd; d1 = a + g * (b - a); fd = Val(d1, out _, out _, out _); }
            }
            double wBest = 0.5 * (a + b);
            double fBest = Val(wBest, out var vBest, out var tBest, out var exBest);
            double fS = Val(bestW, out var vS, out var tS, out var exS);
            if (!(fBest <= fS) || exBest > 1e-6) { fBest = fS; vBest = vS; tBest = tS; exBest = exS; }
            if (exBest > 1e-6) return false; // the moon can't turn the ship onto the wanted periapsis
            vRelOut = vBest; cost = fBest; turn = Math.Min(tBest, dMax);
            return true;
        }

        /// <summary>Moon flyby periapsis radius that turns the relative velocity by 'turn'.</summary>
        public static double MoonRpForTurn(double turn, double vinf, double muM)
        {
            if (turn < 1e-9) return double.PositiveInfinity;
            return muM / (vinf * vinf) * (1.0 / Math.Sin(turn / 2) - 1.0);
        }

        /// <summary>
        /// Search the approach geometry (pre-flyby periapsis and which of the two orbit crossings) for an incoming
        /// asymptote sHat / vInf. moonRadiusAt / moonVelocityAt give the moon's orbit at a node direction.
        /// </summary>
        public static MoonPass DesignApproach(Vec3 sHat, double vInf, Vec3 moonNormal, Func<Vec3, double> moonRadiusAt,
            Func<Vec3, Vec3> moonVelocityAt, double muP, double muM, double rMinM, double rp, double vCap, double rpMinPlanet,
            Func<MoonPass, double> extraCost = null, int rpSamples = 22)
        {
            var best = new MoonPass { CaptureDv = double.PositiveInfinity };
            double bestScore = double.PositiveInfinity;
            var P = -sHat; // direction the ship comes from
            double pn = Vec3.Dot(P, moonNormal);
            var pin = P - moonNormal * pn;
            double pinMag = pin.Magnitude;
            Vec3 u = pinMag > 1e-9 ? pin / pinMag : Vec3.Cross(moonNormal, Vec3.UnitX).Normalized;
            if (u.Magnitude < 0.5) u = Vec3.Cross(moonNormal, Vec3.UnitY).Normalized;
            var wv = Vec3.Cross(moonNormal, u);
            double rmNominal = moonRadiusAt(u);
            // the approach periapsis may be as low as the periapsis the player asked for (never lower)
            double lo = Math.Log(Math.Max(Math.Min(rpMinPlanet, rp), 1)), hi = Math.Log(0.97 * rmNominal);
            if (hi <= lo) return best;

            void Eval(double rp0)
            {
                double v2Inf = vInf * vInf;
                double e0 = 1 + rp0 * v2Inf / muP;
                double h0 = rp0 * Math.Sqrt(v2Inf + 2 * muP / rp0);
                double p0 = h0 * h0 / muP;
                double nuInf = Math.Acos(-1.0 / e0);
                for (int side = -1; side <= 1; side += 2)
                {
                    // the crossing radius depends on where the node is (eccentric moon orbits): iterate
                    double rm = rmNominal;
                    Vec3 N = Vec3.Zero; double nuC = 0; bool ok = false;
                    for (int it = 0; it < 3; it++)
                    {
                        double cosNu = (p0 / rm - 1) / e0;
                        if (cosNu > 1 || cosNu < -1) { ok = false; break; }
                        nuC = Math.Acos(cosNu);
                        double alpha = nuInf - nuC;
                        if (alpha <= 1e-6) { ok = false; break; }
                        double cphi = pinMag > 1e-9 ? Math.Cos(alpha) / pinMag : 0;
                        if (cphi > 1 || cphi < -1) { ok = false; break; }
                        double phi = side * Math.Acos(cphi);
                        N = u * Math.Cos(phi) + wv * Math.Sin(phi);
                        rm = moonRadiusAt(N);
                        ok = true;
                    }
                    if (!ok) continue;
                    var hv = Vec3.Cross(P, N);
                    if (hv.Magnitude < 1e-9) continue;
                    var hHat = hv.Normalized;
                    double v2 = v2Inf + 2 * muP / rm;
                    double vh = h0 / rm;
                    if (vh * vh > v2) continue;
                    var tHat = Vec3.Cross(hHat, N);
                    var vShip = N * -Math.Sqrt(v2 - vh * vh) + tHat * vh;
                    var vMoon = moonVelocityAt(N);
                    if (!BestOutgoing(N, rm, vShip, vMoon, muP, muM, rMinM, rp, vCap, out var vro, out var cost, out var turn)) continue;
                    var pass = new MoonPass
                    {
                        Valid = true, CaptureDv = cost, PreRp = rp0, Node = N, HHat = hHat, CrossRadius = rm,
                        MoonVInf = vro.Magnitude, MoonRp = Math.Max(rMinM, MoonRpForTurn(turn, vro.Magnitude, muM))
                    };
                    double score = cost;
                    if (extraCost != null)
                    {
                        pass.TimeCrossToPrePeri = -Kepler.TimeSincePeriapsis(e0, -muP / v2Inf, muP, -nuC);
                        score += extraCost(pass);
                    }
                    if (score < bestScore)
                    {
                        bestScore = score;
                        // timing details for the winner only
                        pass.TimeCrossToPrePeri = -Kepler.TimeSincePeriapsis(e0, -muP / v2Inf, muP, -nuC);
                        var vAfter = vMoon + vro;
                        var info = Kepler.Info(N * rm, vAfter, muP);
                        pass.TimeCrossToPeri = info.E < 1 || info.A < 0 ? -Kepler.TimeSincePeriapsis(info.E, info.A, muP, info.Nu) : 0;
                        best = pass;
                    }
                }
            }

            for (int i = 0; i < rpSamples; i++) Eval(Math.Exp(lo + (hi - lo) * (i + 0.5) / rpSamples));
            // small turns only move the periapsis a little, so the useful approach periapsis is usually close to
            // the wanted one: sample that region densely too
            double dLo = Math.Max(lo, Math.Log(rp * 0.85)), dHi = Math.Min(hi, Math.Log(rp * 1.8));
            for (int i = 0; i < 2 * rpSamples && dHi > dLo; i++) Eval(Math.Exp(dLo + (dHi - dLo) * (i + 0.5) / (2 * rpSamples)));
            if (best.Valid)
            {
                double c = Math.Log(best.PreRp), step = Math.Min((hi - lo) / rpSamples, Math.Max(1e-4, (dHi - dLo) / (2 * rpSamples)));
                for (int i = -6; i <= 6; i++) if (i != 0) Eval(Math.Exp(Math.Max(lo, Math.Min(hi, c + step * i / 6.0))));
            }
            return best;
        }

        // ------------------------------------------------------------------ route-search tables

        /// <summary>Precompute capture-Δv tables for every useful moon of the request's target.</summary>
        public static List<MoonTable> BuildTables(Ephemeris eph, SearchRequest req)
        {
            var tables = new List<MoonTable>();
            var planet = eph[req.Target];
            double rp = planet.Radius + req.CapturePeriapsisAlt;
            double ra = planet.Radius + Math.Max(req.CaptureApoapsisAlt, req.CapturePeriapsisAlt);
            if (!double.IsInfinity(planet.Soi)) ra = Math.Min(ra, 0.9 * planet.Soi);
            double vCap = CaptureSpeed(planet.Mu, rp, ra);
            double rpMin = eph.MinFlybyRadius(req.Target, req.FlybyMargin);
            foreach (int m in Candidates(eph, req.Target, rp))
            {
                var mb = eph[m];
                double rmA = mb.Orbit.A;
                double vmc = Math.Sqrt(planet.Mu / rmA);
                var n = Vec3.UnitZ;
                double rMinM = eph.MinFlybyRadius(m, req.FlybyMargin);
                const double vStep = 300, decStep = 10 * Math.PI / 180;
                int nv = 46, nd = 10;
                var t = new MoonTable { Moon = m, Normal = mb.Orbit.Normal, VStep = vStep, DecStep = decStep, Dv = new double[nv, nd] };
                for (int id = 0; id < nd; id++)
                {
                    double dec = id * decStep;
                    var sHat = new Vec3(Math.Cos(dec), 0, Math.Sin(dec));
                    for (int iv = 0; iv < nv; iv++)
                    {
                        double vInf = Math.Max(50, iv * vStep);
                        var pass = DesignApproach(sHat, vInf, n, _ => rmA, N => Vec3.Cross(n, N) * vmc,
                            planet.Mu, mb.Mu, rMinM, rp, vCap, rpMin, null, 14);
                        t.Dv[iv, id] = pass.Valid ? pass.CaptureDv : double.PositiveInfinity;
                    }
                }
                tables.Add(t);
            }
            return tables;
        }

        // ------------------------------------------------------------------ guidance helpers

        /// <summary>Time nearest to tNear at which a body on these elements passes true anomaly nu.</summary>
        public static double TimeAtTrueAnomaly(KeplerElements o, double nu, double tNear)
        {
            double e = o.E;
            double E = 2.0 * Math.Atan(Math.Sqrt((1 - e) / (1 + e)) * Math.Tan(nu / 2.0));
            double M = E - e * Math.Sin(E);
            double t = o.Epoch + (M - o.MeanAnomalyAtEpoch) / o.MeanMotion;
            double T = o.Period;
            return t + Math.Round((tNear - t) / T) * T;
        }

        private static double NuOf(KeplerElements o, Vec3 dir) => Math.Atan2(Vec3.Dot(dir, o.PerifocalQ), Vec3.Dot(dir, o.PerifocalP));

        /// <summary>
        /// Approach design against the moon's real orbit, including timing: the approach periapsis time is set so
        /// the moon is at the crossing point. Picks the crossing that is cheapest once the cost of shifting the
        /// arrival time (shiftRate m/s per second of shift) is included.
        /// </summary>
        public static MoonPass DesignActual(Ephemeris eph, int planet, int moon, Vec3 sHat, double vInf, double tpNear,
            double rp, double ra, double margin, double shiftRate)
        {
            var p = eph[planet];
            var m = eph[moon];
            var o = m.Orbit;
            if (!double.IsInfinity(p.Soi)) ra = Math.Min(ra, 0.9 * p.Soi);
            double vCap = CaptureSpeed(p.Mu, rp, ra);
            double Radius(Vec3 N) { double nu = NuOf(o, N); return o.A * (1 - o.E * o.E) / (1 + o.E * Math.Cos(nu)); }
            Vec3 Vel(Vec3 N)
            {
                double nu = NuOf(o, N);
                double k = Math.Sqrt(o.Mu / (o.A * (1 - o.E * o.E)));
                return o.PerifocalP * (-k * Math.Sin(nu)) + o.PerifocalQ * (k * (o.E + Math.Cos(nu)));
            }
            double TpFor(MoonPass ps)
            {
                double tMoon = TimeAtTrueAnomaly(o, NuOf(o, ps.Node), tpNear - ps.TimeCrossToPrePeri);
                return tMoon + ps.TimeCrossToPrePeri;
            }
            var pass = DesignApproach(sHat, vInf, o.Normal, Radius, Vel, p.Mu, m.Mu, eph.MinFlybyRadius(moon, margin), rp, vCap,
                eph.MinFlybyRadius(planet, margin), ps => shiftRate * Math.Abs(TpFor(ps) - tpNear));
            if (pass.Valid)
            {
                pass.Tp = TpFor(pass);
                pass.TCross = pass.Tp - pass.TimeCrossToPrePeri;
            }
            return pass;
        }

        /// <summary>
        /// The B vector to aim for at the moon, given where the ship actually meets it: the flyby that leaves the
        /// planet periapsis at rp with the capture burn as small as possible.
        /// </summary>
        public static Vec3 DesiredBAtMoon(Ephemeris eph, int planet, int moon, EncounterResult enc, double rp, double ra, double margin)
        {
            var p = eph[planet];
            var m = eph[moon];
            if (!double.IsInfinity(p.Soi)) ra = Math.Min(ra, 0.9 * p.Soi);
            double vCap = CaptureSpeed(p.Mu, rp, ra);
            double rMinM = eph.MinFlybyRadius(moon, margin);
            m.Orbit.StateAt(enc.TPeriapsis, out var rM, out var vM);
            double vinf = Math.Max(enc.VInf, 1);
            var vRel = enc.SHat * vinf;
            double r = rM.Magnitude;
            Vec3 vro = Vec3.Zero; double turn = 0;
            // The two mirror-image flybys usually cost almost the same. Choosing between them by cost alone makes
            // the aim point jump from one side of the moon to the other between predictions, so when they are
            // close, keep the one nearer to where the ship is already heading.
            bool okA = BestOutgoing(rM / r, r, vM + vRel, vM, p.Mu, m.Mu, rMinM, rp, vCap, out var vA, out var cA, out var tA, 140, -1);
            bool okB = BestOutgoing(rM / r, r, vM + vRel, vM, p.Mu, m.Mu, rMinM, rp, vCap, out var vB, out var cB, out var tB, 140, 1);
            if (okA && okB && Math.Abs(cA - cB) < 15)
            {
                double dA = (BFor(vRel, vA, tA, vinf, m.Mu, rMinM, m.Soi) - enc.B).Magnitude;
                double dB = (BFor(vRel, vB, tB, vinf, m.Mu, rMinM, m.Soi) - enc.B).Magnitude;
                if (dA <= dB) { vro = vA; turn = tA; } else { vro = vB; turn = tB; }
            }
            else if (okA && (!okB || cA <= cB)) { vro = vA; turn = tA; }
            else if (okB) { vro = vB; turn = tB; }
            else
            {
                // no flyby reaches the wanted periapsis: brake as hard as allowed (turn towards -vMoon)
                var target = -vM.Normalized * vinf;
                turn = Math.Min(Vec3.Angle(vRel, target), 2 * Math.Asin(1.0 / (1.0 + rMinM * vinf * vinf / m.Mu)));
                vro = target;
            }
            return BFor(vRel, vro, turn, vinf, m.Mu, rMinM, m.Soi);
        }

        private static Vec3 BFor(Vec3 vRel, Vec3 vro, double turn, double vinf, double muM, double rMinM, double soiM)
        {
            var h = Vec3.Cross(vRel, vro);
            Vec3 hHat = h.Magnitude > 1e-9 ? h.Normalized : Flyby.PreferredCaptureNormal(vRel);
            double rpM = Math.Max(rMinM, MoonRpForTurn(turn, vinf, muM));
            if (!double.IsInfinity(soiM)) rpM = Math.Min(rpM, 0.5 * soiM);
            return Flyby.AimB(vRel, hHat, rpM, muM);
        }
    }
}
