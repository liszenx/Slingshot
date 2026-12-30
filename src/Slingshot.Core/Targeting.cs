using System;

namespace Slingshot.Core
{
    /// <summary>Where we want to pass a body: a point in its B-plane plus a periapsis time.</summary>
    public sealed class Aim
    {
        public int Body;
        public double BT, BR;          // m
        public double TPeriapsis;      // UT
        public double PeriapsisRadius; // m (informational)
        public bool MatchTime = true;
        public int SkipEntries;        // pass through this body this many times first (resonant returns)
        public bool LeaveFirst;        // the ship starts inside this body's SOI and must leave before the encounter counts
        public double MinPeriapsis;    // safe periapsis radius at this body
        public double Mu;              // body's gravitational parameter
        public Vec3 HHat;              // wanted orientation of the flyby plane (angular momentum direction)
        public bool PreferCapturePlane;// final arrival: plane as close to prograde-equatorial as possible
        /// <summary>Optional: computes the wanted B vector from the predicted encounter (moon-assisted capture).</summary>
        public Func<EncounterResult, Vec3> DesiredBFor;

        /// <summary>
        /// The B vector that gives the wanted periapsis radius and plane for the ship's ACTUAL approach
        /// (direction and speed), so the periapsis stays right even when the arrival speed drifts from the plan.
        /// </summary>
        public Vec3 DesiredB(Vec3 sHat, double vInf)
        {
            var h = PreferCapturePlane ? Flyby.PreferredCaptureNormal(sHat) : HHat;
            return Flyby.AimB(sHat * Math.Max(vInf, 1.0), h, PeriapsisRadius, Mu);
        }

        /// <summary>B-plane error (T, R components, metres) of a predicted encounter.</summary>
        public void Error(EncounterResult enc, out double dT, out double dR)
        {
            var bd = DesiredBFor != null ? DesiredBFor(enc) : DesiredB(enc.SHat, enc.VInf);
            Flyby.BPlaneFrame(enc.SHat, out var t, out var r);
            dT = enc.BT - Vec3.Dot(bd, t);
            dR = enc.BR - Vec3.Dot(bd, r);
        }

        public double Miss(EncounterResult enc)
        {
            if (enc == null || enc.SHat.SqrMagnitude < 0.5) return double.PositiveInfinity;
            Error(enc, out var a, out var b);
            return Math.Sqrt(a * a + b * b);
        }

        /// <summary>Closest-approach radius the aim asks for, for this predicted approach.</summary>
        public double WantedPeriapsis(EncounterResult enc)
        {
            if (DesiredBFor == null || enc == null || enc.SHat.SqrMagnitude < 0.5) return PeriapsisRadius;
            return Flyby.RpFromB(DesiredBFor(enc).Magnitude, Math.Max(enc.VInf, 1), Mu);
        }

        public Aim Clone() => (Aim)MemberwiseClone();

        public override string ToString() => $"aim body {Body} BT {BT / 1000:F0} km BR {BR / 1000:F0} km rp {PeriapsisRadius / 1000:F0} km";

        /// <summary>Aim point at encounter k of a planned trajectory.</summary>
        public static Aim FromPlan(Ephemeris eph, Trajectory tr, int k, ArrivalMode mode, double minFlybyMargin)
        {
            int body = tr.Sequence[k];
            var b = eph[body];
            Vec3 vIn = tr.VInfIn[k];
            bool final = k == tr.Sequence.Length - 1;
            Vec3 hHat;
            double rp = tr.FlybyRp[k];
            if (!final)
            {
                var n = Vec3.Cross(tr.VInfIn[k], tr.VInfOut[k]);
                hHat = n.Magnitude > 1e-9 ? n.Normalized : Flyby.PreferredCaptureNormal(vIn);
                rp = Math.Max(rp, eph.MinFlybyRadius(body, minFlybyMargin));
                if (rp > 0.5 * b.Soi) rp = 0.5 * b.Soi; // nearly no turn wanted: still pass inside the SOI
            }
            else
            {
                hHat = Flyby.PreferredCaptureNormal(vIn);
            }
            var B = Flyby.AimB(vIn, hHat, rp, b.Mu);
            Flyby.BPlaneFrame(vIn.Normalized, out var tHat, out var rHat);
            return new Aim
            {
                Body = body,
                LeaveFirst = k > 0 && tr.Sequence[k - 1] == body,
                MinPeriapsis = eph.MinFlybyRadius(body, minFlybyMargin),
                Mu = b.Mu,
                HHat = hHat,
                PreferCapturePlane = final,
                BT = Vec3.Dot(B, tHat),
                BR = Vec3.Dot(B, rHat),
                TPeriapsis = tr.Times[k],
                PeriapsisRadius = rp,
                // Arrival date at the final body is free: forcing the point-flyby model's date wastes fuel.
                MatchTime = !final
            };
        }
    }

    public sealed class BurnSolution
    {
        public double UT;
        public Vec3 DeltaV;             // inertial frame of the body the ship orbits at UT
        public int Body;
        public EncounterResult Predicted;
        public double MissDistance;     // |B - B_aim| in m
        public double TimeError;        // s
        public bool Converged;
        public int Iterations;
        public string Message = "";
        public EncounterResult Intermediate;   // flyby passed on the way when targeting through it
        public int AimBody;
    }

    /// <summary>Differential-correction targeting on the patched-conic propagator.</summary>
    public static class Targeting
    {
        public static double TimeWeight = 0.3;
        public static Action<string> Log;

        private static double[] Residual(EncounterResult enc, Aim aim)
        {
            if (enc.SHat.SqrMagnitude < 0.5) return new[] { 1e15, 1e15, 0.0 }; // never got near: hopeless
            double vInf = Math.Max(enc.VInf, 100);
            aim.Error(enc, out var dT, out var dR);
            return new[]
            {
                dT,
                dR,
                aim.MatchTime ? TimeWeight * (enc.TPeriapsis - aim.TPeriapsis) * vInf : 0.0
            };
        }

        private static double Norm(double[] f) => Math.Sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);

        /// <summary>
        /// Find the impulsive Δv at 'before' (state at burn time) that reaches the aim point.
        /// </summary>
        public static BurnSolution SolveBurn(PatchedConicPropagator prop, ShipState before, Aim aim, Vec3 dvGuess,
            double tMax, double maxStep = 500, int maxIter = 40, Func<bool> cancelled = null)
        {
            var sol = new BurnSolution { UT = before.T, Body = before.Body };
            sol.AimBody = aim.Body;
            EncounterResult Eval(Vec3 dv) =>
                prop.FindEncounter(new ShipState(before.Body, before.R, before.V + dv, before.T), aim.Body, tMax, aim.SkipEntries, aim.LeaveFirst);

            Vec3 x = dvGuess;
            var enc = Eval(x);
            var f = Residual(enc, aim);
            double fn = Norm(f);
            double lambda = 1e-3;
            double tol = Math.Max(1000.0, 1e-4 * Math.Sqrt(aim.BT * aim.BT + aim.BR * aim.BR));
            int it;
            for (it = 0; it < maxIter; it++)
            {
                if (cancelled != null && cancelled()) { sol.Message = "Cancelled"; break; }
                if (Math.Abs(f[0]) < tol && Math.Abs(f[1]) < tol && Math.Abs(f[2]) < tol * 3) { sol.Converged = true; break; }

                // forward-difference Jacobian (3x3), columns = d f / d dv_i
                double h = Math.Max(0.005, 2e-6 * x.Magnitude);
                var J = new double[3, 3];
                for (int j = 0; j < 3; j++)
                {
                    var dx = j == 0 ? new Vec3(h, 0, 0) : j == 1 ? new Vec3(0, h, 0) : new Vec3(0, 0, h);
                    var fj = Residual(Eval(x + dx), aim);
                    for (int i = 0; i < 3; i++) J[i, j] = (fj[i] - f[i]) / h;
                }

                bool accepted = false;
                for (int tries = 0; tries < 12; tries++)
                {
                    var step = LmStep(J, f, lambda);
                    double sm = step.Magnitude;
                    if (sm > maxStep) step = step * (maxStep / sm);
                    var xn = x + step;
                    var encN = Eval(xn);
                    var fnv = Residual(encN, aim);
                    double fnn = Norm(fnv);
                    if (fnn < fn)
                    {
                        x = xn; enc = encN; f = fnv; fn = fnn;
                        lambda = Math.Max(lambda / 4, 1e-9);
                        accepted = true;
                        break;
                    }
                    lambda *= 8;
                }
                if (!accepted) { sol.Message = "Stalled"; break; }
            }
            sol.Iterations = it;
            sol.DeltaV = x;
            sol.Predicted = enc;
            sol.MissDistance = Math.Sqrt(f[0] * f[0] + f[1] * f[1]);
            sol.TimeError = enc.TPeriapsis - aim.TPeriapsis;
            if (!sol.Converged && sol.Message.Length == 0)
                sol.Message = sol.MissDistance < 50 * tol ? "Close (not fully converged)" : "Did not converge";
            if (sol.Converged) sol.Message = "OK";
            return sol;
        }

        /// <summary>
        /// Target the next flyby, then refine so the trajectory continues through that flyby to the one after it.
        /// Patched conics with large SOIs (Jupiter's is 48 million km) bend the path differently from the
        /// point-flyby model used by the route search, so aiming only at the first flyby leaves a large miss later.
        /// </summary>
        public static BurnSolution SolveBurnThrough(PatchedConicPropagator prop, ShipState before, Aim aim, Aim aimAfter,
            Vec3 dvGuess, double tMax, double tMaxAfter, double maxStep = 500, Func<bool> cancelled = null)
        {
            if (aimAfter == null) return SolveBurn(prop, before, aim, dvGuess, tMax, maxStep, 40, cancelled);

            int skipAfter = aimAfter.SkipEntries + (aimAfter.Body == aim.Body ? 1 : 0);
            var aim2 = aimAfter.Clone();
            aim2.SkipEntries = skipAfter;
            aim2.LeaveFirst = aimAfter.LeaveFirst && before.Body == aimAfter.Body;

            bool SafeThrough(BurnSolution s)
            {
                if (s.Predicted == null || !s.Predicted.Entered) return false;
                var mid = prop.FindEncounter(new ShipState(before.Body, before.R, before.V + s.DeltaV, before.T), aim.Body, tMax, aim.SkipEntries, aim.LeaveFirst);
                s.Intermediate = mid;
                return mid.Entered && !mid.Impact && mid.PeriapsisRadius >= aim.MinPeriapsis * 0.98;
            }

            // 1) Already close to a good path (typical for later corrections): aim straight through.
            var direct = SolveBurn(prop, before, aim2, dvGuess, tMaxAfter, Math.Min(maxStep, 50), 40, cancelled);
            Log?.Invoke($"direct: conv {direct.Converged} msg {direct.Message} miss {direct.MissDistance / 1000:F1} km dt {direct.TimeError / 3600:F2} h dv {direct.DeltaV.Magnitude:F2} entered {direct.Predicted?.Entered} iters {direct.Iterations}");
            if (direct.Converged && SafeThrough(direct)) return direct;
            Log?.Invoke($"  safe? mid entered {direct.Intermediate?.Entered} rp {direct.Intermediate?.PeriapsisRadius / 1000:F0} km min {aim.MinPeriapsis / 1000:F0}");

            // 2) Otherwise hit the planned flyby point first, then refine through it.
            var s1 = SolveBurn(prop, before, aim, dvGuess, tMax, maxStep, 40, cancelled);
            if (s1.Predicted == null || !s1.Predicted.Entered) return s1;
            var s2 = SolveBurn(prop, before, aim2, s1.DeltaV, tMaxAfter, Math.Min(maxStep, 100), 60, cancelled);
            Log?.Invoke($"s1: {s1.Message} dv {s1.DeltaV.Magnitude:F1}; s2: conv {s2.Converged} {s2.Message} miss {s2.MissDistance / 1000:F1} km dt {s2.TimeError / 3600:F2} h dv {s2.DeltaV.Magnitude:F1}");
            if (s2.Converged && SafeThrough(s2)) return s2;

            // 3) Line up the aim point but let the arrival date float.
            if (aim2.MatchTime)
            {
                aim2.MatchTime = false;
                var s3 = SolveBurn(prop, before, aim2, s2.Predicted != null && s2.Predicted.Entered ? s2.DeltaV : s1.DeltaV, tMaxAfter, Math.Min(maxStep, 100), 60, cancelled);
                Log?.Invoke($"s3 (time free): conv {s3.Converged} miss {s3.MissDistance / 1000:F1} km dv {s3.DeltaV.Magnitude:F1}");
                if (s3.Converged && SafeThrough(s3)) { s3.Message = "OK (arrival date shifted)"; return s3; }
            }
            s1.Message += " (could not also line up the following flyby)";
            return s1;
        }

        /// <summary>Levenberg–Marquardt step: (JᵀJ + λ diag(JᵀJ)) δ = -Jᵀf.</summary>
        private static Vec3 LmStep(double[,] J, double[] f, double lambda)
        {
            var A = new double[3, 3];
            var g = new double[3];
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    double s = 0;
                    for (int k = 0; k < 3; k++) s += J[k, i] * J[k, j];
                    A[i, j] = s;
                }
                double gs = 0;
                for (int k = 0; k < 3; k++) gs += J[k, i] * f[k];
                g[i] = -gs;
            }
            double maxDiag = Math.Max(A[0, 0], Math.Max(A[1, 1], A[2, 2]));
            for (int i = 0; i < 3; i++) A[i, i] += lambda * Math.Max(A[i, i], 1e-6 * maxDiag) + 1e-30;
            var d = Solve3(A, g);
            return new Vec3(d[0], d[1], d[2]);
        }

        private static double[] Solve3(double[,] A, double[] b)
        {
            // Gaussian elimination with partial pivoting
            var m = new double[3, 4];
            for (int i = 0; i < 3; i++) { for (int j = 0; j < 3; j++) m[i, j] = A[i, j]; m[i, 3] = b[i]; }
            for (int c = 0; c < 3; c++)
            {
                int p = c;
                for (int r = c + 1; r < 3; r++) if (Math.Abs(m[r, c]) > Math.Abs(m[p, c])) p = r;
                if (p != c) for (int k = 0; k < 4; k++) { double t = m[c, k]; m[c, k] = m[p, k]; m[p, k] = t; }
                double piv = m[c, c];
                if (Math.Abs(piv) < 1e-300) return new double[3];
                for (int r = 0; r < 3; r++)
                {
                    if (r == c) continue;
                    double fct = m[r, c] / piv;
                    for (int k = c; k < 4; k++) m[r, k] -= fct * m[c, k];
                }
            }
            return new[] { m[0, 3] / m[0, 0], m[1, 3] / m[1, 1], m[2, 3] / m[2, 2] };
        }

        // ------------------------------------------------------------------
        // Departure from a parking orbit
        // ------------------------------------------------------------------

        /// <summary>Outgoing asymptote direction and v∞ of a hyperbolic state.</summary>
        public static bool OutgoingAsymptote(Vec3 r, Vec3 v, double mu, out Vec3 vInfVec)
        {
            var info = Kepler.Info(r, v, mu);
            vInfVec = Vec3.Zero;
            if (info.E <= 1) return false;
            double vInf = Math.Sqrt(Math.Max(0, v.SqrMagnitude - 2 * mu / r.Magnitude));
            var eHat = info.EVec / info.E;
            var pHat = Vec3.Cross(info.H.Normalized, eHat);
            var s = eHat * (-1.0 / info.E) + pHat * Math.Sqrt(1 - 1.0 / (info.E * info.E));
            vInfVec = s * vInf;
            return true;
        }

        /// <summary>
        /// Plan the departure burn from a (roughly circular) parking orbit.
        /// Stage 1 matches the planned v∞ vector analytically; stage 2 retargets the first encounter's B-plane.
        /// </summary>
        public static BurnSolution SolveDeparture(PatchedConicPropagator prop, Ephemeris eph, ShipState parking,
            Vec3 vInfPlanned, double tDepart, double earliestBurn, Aim firstAim, double tMax, Func<bool> cancelled = null,
            Aim secondAim = null, double tMaxSecond = 0)
        {
            var body = eph[parking.Body];
            double mu = body.Mu;
            var pInfo = Kepler.Info(parking.R, parking.V, mu);
            double period = 2 * Math.PI * Math.Sqrt(Math.Abs(pInfo.A * pInfo.A * pInfo.A) / mu);
            double vInf = vInfPlanned.Magnitude;
            var vHat = vInfPlanned.Normalized;

            // ---- scan burn times over two parking orbits around the planned departure ----
            double t0 = Math.Max(earliestBurn, tDepart - period);
            double bestScore = double.MaxValue, bestT = t0;
            Vec3 bestDv = Vec3.Zero;
            int samples = 144;
            for (int i = 0; i <= samples; i++)
            {
                double tb = t0 + 2 * period * i / samples;
                Kepler.Propagate(parking.R, parking.V, tb - parking.T, mu, out var r, out var v);
                double rm = r.Magnitude;
                var rHat = r / rm;
                double vp = Math.Sqrt(vInf * vInf + 2 * mu / rm);
                double e = 1 + rm * vInf * vInf / mu;
                double nuInf = Math.Acos(-1.0 / e);
                var u = vHat - rHat * Vec3.Dot(vHat, rHat);
                if (u.Magnitude < 1e-6) continue;
                u = u.Normalized;
                // must leave in the same sense as we orbit (prograde-ish burn)
                if (Vec3.Dot(u, v) < 0) continue;
                double theta = Vec3.Angle(rHat, vHat);
                var dv = u * vp - v;
                double score = dv.Magnitude + vp * Math.Abs(theta - nuInf) * 2;
                if (score < bestScore) { bestScore = score; bestT = tb; bestDv = dv; }
            }

            Kepler.Propagate(parking.R, parking.V, bestT - parking.T, mu, out var rb, out var vb);

            // ---- stage 1: match the v∞ vector (analytic, fast) ----
            Vec3 x = bestDv;
            for (int it = 0; it < 30; it++)
            {
                if (!OutgoingAsymptote(rb, vb + x, mu, out var vi)) { x = x * 1.05; continue; }
                var f = vi - vInfPlanned;
                if (f.Magnitude < 0.01) break;
                double h = 0.01;
                var J = new double[3, 3];
                for (int j = 0; j < 3; j++)
                {
                    var dx = j == 0 ? new Vec3(h, 0, 0) : j == 1 ? new Vec3(0, h, 0) : new Vec3(0, 0, h);
                    OutgoingAsymptote(rb, vb + x + dx, mu, out var vj);
                    var fj = vj - vInfPlanned;
                    J[0, j] = (fj.X - f.X) / h; J[1, j] = (fj.Y - f.Y) / h; J[2, j] = (fj.Z - f.Z) / h;
                }
                var step = LmStep(J, new[] { f.X, f.Y, f.Z }, 1e-6);
                if (step.Magnitude > 300) step = step * (300 / step.Magnitude);
                x = x + step;
            }

            // ---- stage 2: target the first encounter ----
            var before = new ShipState(parking.Body, rb, vb, bestT);
            return SolveBurnThrough(prop, before, firstAim, secondAim, x, tMax, tMaxSecond, 200, cancelled);
        }

        // ------------------------------------------------------------------
        // Capture
        // ------------------------------------------------------------------

        /// <summary>Retrograde burn at periapsis that leaves the ship in an orbit with the given apoapsis radius.</summary>
        public static BurnSolution SolveCapture(ShipState periapsis, double mu, double apoapsisRadius)
        {
            double rp = periapsis.R.Magnitude;
            double ra = Math.Max(apoapsisRadius, rp);
            double a = (rp + ra) / 2;
            double vWanted = Math.Sqrt(mu * (2 / rp - 1 / a));
            var vHat = periapsis.V.Normalized;
            return new BurnSolution
            {
                UT = periapsis.T,
                Body = periapsis.Body,
                DeltaV = vHat * (vWanted - periapsis.V.Magnitude),
                Converged = true,
                Message = "OK"
            };
        }
    }
}
