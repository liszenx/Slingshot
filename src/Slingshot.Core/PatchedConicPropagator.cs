using System;
using System.Collections.Generic;

namespace Slingshot.Core
{
    /// <summary>A spacecraft state relative to a body.</summary>
    public struct ShipState
    {
        public int Body;
        public Vec3 R, V;
        public double T;

        public ShipState(int body, Vec3 r, Vec3 v, double t) { Body = body; R = r; V = v; T = t; }
        public override string ToString() => $"body {Body} t {T:F0} r {R} v {V}";
    }

    /// <summary>Result of following a trajectory until it meets (or misses) a target body.</summary>
    public sealed class EncounterResult
    {
        public bool Entered;            // entered the target's sphere of influence
        public bool Impact;             // periapsis below the surface
        public double TPeriapsis;       // UT of periapsis (or closest approach if missed)
        public double PeriapsisRadius;  // m from body centre (closest approach distance if missed)
        public Vec3 SHat;               // incoming asymptote direction
        public Vec3 B;                  // B vector
        public double VInf;
        public ShipState EntryState;    // planetocentric state at SOI entry
        public ShipState PeriapsisState;
        public List<int> BodiesVisited = new List<int>();
        public string Note = "";
        public double BT, BR;

        public void ComputeBPlaneComponents()
        {
            Flyby.BPlaneFrame(SHat, out var t, out var r);
            BT = Vec3.Dot(B, t); BR = Vec3.Dot(B, r);
        }
    }

    /// <summary>
    /// Follows a ship through sphere-of-influence patches the same way KSP's patched-conic solver does:
    /// two-body arcs, switching central body at SOI boundaries.
    /// </summary>
    public sealed class PatchedConicPropagator
    {
        private enum Transition { None, Enter, Exit }

        private readonly Ephemeris _eph;
        public double MinStep = 30.0;   // s
        public int MaxSteps = 400000;

        public PatchedConicPropagator(Ephemeris eph) { _eph = eph; }

        private sealed class Tracker
        {
            public int Target = -1;
            public double BestD = double.MaxValue, BestT;
            public ShipState BestFrameState; // a ship state in the frame where the target orbits
            public bool Has;
        }

        /// <summary>
        /// Advance along the current conic until the ship enters a child SOI, leaves the current SOI, or tLimit.
        /// 'ignore' is a child body we have just left; it is skipped until the ship is clearly outside it.
        /// </summary>
        private ShipState Advance(ShipState s, double tLimit, ref int ignore, Tracker tr, out Transition kind)
        {
            kind = Transition.None;
            var body = _eph[s.Body];
            var info = Kepler.Info(s.R, s.V, body.Mu);

            double tExit = double.PositiveInfinity;
            if (!double.IsInfinity(body.Soi) && body.ParentIndex >= 0 && (info.E >= 1 || info.Ra > body.Soi))
                tExit = SoiExitTime(s, info, body.Mu, body.Soi);
            double tEnd = Math.Min(tLimit, tExit);

            var kids = new List<int>();
            double sMax = info.E < 1 ? info.Ra : double.PositiveInfinity;
            foreach (int c in body.Children)
            {
                var cb = _eph[c];
                double cMin = cb.Orbit.Periapsis - cb.Soi, cMax = cb.Orbit.Apoapsis + cb.Soi;
                if (cMax < info.Rp || cMin > sMax) continue;
                kids.Add(c);
            }

            double vShipMax = info.E < 1 || info.A < 0
                ? Math.Sqrt(Math.Max(0, body.Mu * (2.0 / info.Rp - 1.0 / info.A)))
                : s.V.Magnitude;
            if (!(vShipMax > 0)) vShipMax = s.V.Magnitude + 1;

            bool track = tr != null && tr.Target >= 0 && _eph[tr.Target].ParentIndex == s.Body;
            double trackStep = double.PositiveInfinity;
            if (track)
            {
                double tp = _eph[tr.Target].Orbit.Period;
                trackStep = Math.Max(MinStep, Math.Min(tp, info.E < 1 ? 2 * Math.PI * Math.Sqrt(info.A * info.A * info.A / body.Mu) : tp) / 3000.0);
            }

            double t = s.T, prevT = t;
            int steps = 0;
            while (steps++ < MaxSteps)
            {
                Kepler.Propagate(s.R, s.V, t - s.T, body.Mu, out var r, out var v);
                double dtMin = double.PositiveInfinity;
                int entered = -1;
                foreach (int c in kids)
                {
                    var cb = _eph[c];
                    cb.Orbit.StateAt(t, out var rc, out _);
                    double d = (r - rc).Magnitude;
                    if (track && c == tr.Target && d < tr.BestD)
                    {
                        tr.BestD = d; tr.BestT = t; tr.Has = true;
                        tr.BestFrameState = new ShipState(s.Body, r, v, t);
                    }
                    if (c == ignore)
                    {
                        if (d > cb.Soi * 1.05) ignore = -1;
                        else
                        {
                            // moving away from a body we just left: bound the step so we re-arm in time
                            double dtA = (cb.Soi * 1.05 - d) / (vShipMax + cb.MaxOrbitalSpeed);
                            if (dtA < dtMin) dtMin = Math.Max(dtA, MinStep);
                            continue;
                        }
                    }
                    if (d < cb.Soi) { entered = c; break; }
                    double dt = (d - cb.Soi) / (vShipMax + cb.MaxOrbitalSpeed);
                    if (dt < dtMin) dtMin = dt;
                }
                if (entered >= 0)
                {
                    double lo = prevT, hi = t;
                    var cb = _eph[entered];
                    for (int i = 0; i < 80 && hi - lo > 0.01; i++)
                    {
                        double mid = 0.5 * (lo + hi);
                        Kepler.Propagate(s.R, s.V, mid - s.T, body.Mu, out var rm, out _);
                        cb.Orbit.StateAt(mid, out var rcm, out _);
                        if ((rm - rcm).Magnitude < cb.Soi) hi = mid; else lo = mid;
                    }
                    Kepler.Propagate(s.R, s.V, hi - s.T, body.Mu, out var re, out var ve);
                    cb.Orbit.StateAt(hi, out var rce, out var vce);
                    kind = Transition.Enter;
                    return new ShipState(entered, re - rce, ve - vce, hi);
                }
                if (t >= tEnd) break;
                prevT = t;
                double step = double.IsInfinity(dtMin) ? (tEnd - t) : Math.Max(MinStep, dtMin);
                if (step > trackStep) step = trackStep;
                if (t + step > tEnd) step = tEnd - t;
                if (step <= 0) break;
                t += step;
            }

            if (tExit <= tLimit && !double.IsInfinity(tExit))
            {
                Kepler.Propagate(s.R, s.V, tExit - s.T, body.Mu, out var r, out var v);
                body.Orbit.StateAt(tExit, out var rb, out var vb);
                kind = Transition.Exit;
                ignore = s.Body;
                return new ShipState(body.ParentIndex, r + rb, v + vb, tExit);
            }
            Kepler.Propagate(s.R, s.V, tEnd - s.T, body.Mu, out var rf, out var vf);
            return new ShipState(s.Body, rf, vf, tEnd);
        }

        /// <summary>
        /// Propagate from start until the ship reaches the target's SOI, or until tMax.
        /// If the target is never entered, the closest approach (pseudo B-plane) is returned instead.
        /// </summary>
        public EncounterResult FindEncounter(ShipState start, int target, double tMax, int skipEntries = 0, bool leaveFirst = false)
        {
            var res = new EncounterResult();
            if (start.Body == target && skipEntries == 0 && !leaveFirst) return MeasureInside(start, target, res);
            var tr = new Tracker { Target = target };
            var s = start;
            int ignore = -1;
            for (int patch = 0; patch < 40 && s.T < tMax; patch++)
            {
                var next = Advance(s, tMax, ref ignore, tr, out var kind);
                if (kind == Transition.None) break;
                res.BodiesVisited.Add(next.Body);
                if (kind == Transition.Enter)
                {
                    ignore = -1;
                    if (next.Body == target && skipEntries-- <= 0) return MeasureInside(next, target, res);
                    var cb = _eph[next.Body];
                    var ci = Kepler.Info(next.R, next.V, cb.Mu);
                    if (ci.Rp < cb.Radius) { res.Impact = true; res.Note = "Would hit " + cb; break; }
                    if (ci.E < 1 && ci.Ra < cb.Soi) { res.Note = "Captured by " + cb; break; }
                }
                s = next;
            }
            res.Entered = false;
            if (tr.Has) RefineClosestApproach(tr, res);
            else
            {
                res.PeriapsisRadius = double.PositiveInfinity;
                if (res.Note.Length == 0) res.Note = "Never reaches " + _eph[target];
            }
            return res;
        }

        /// <summary>The ship's state at time t in whatever SOI it is in then.</summary>
        public ShipState StateAt(ShipState start, double t)
        {
            var s = start;
            int ignore = -1;
            for (int patch = 0; patch < 40; patch++)
            {
                var next = Advance(s, t, ref ignore, null, out var kind);
                if (kind == Transition.None) return next;
                if (kind == Transition.Enter) ignore = -1;
                s = next;
            }
            Kepler.Propagate(s.R, s.V, t - s.T, _eph[s.Body].Mu, out var r, out var v);
            return new ShipState(s.Body, r, v, t);
        }

        /// <summary>Encounter quantities for a ship that is already inside the body's SOI.</summary>
        public EncounterResult Measure(ShipState s) => MeasureInside(s, s.Body, new EncounterResult());

        /// <summary>
        /// Follow the ship out of the SOI it is in (no other bodies are checked) and return its state in the
        /// parent's frame at the boundary. Returns false if it never leaves (captured).
        /// </summary>
        public bool LeaveSoi(ShipState s, out ShipState outside)
        {
            outside = s;
            var b = _eph[s.Body];
            if (b.ParentIndex < 0 || double.IsInfinity(b.Soi)) return false;
            var info = Kepler.Info(s.R, s.V, b.Mu);
            if (info.E < 1 && info.Ra < b.Soi) return false;
            double tEx = SoiExitTime(s, info, b.Mu, b.Soi);
            if (double.IsInfinity(tEx)) return false;
            Kepler.Propagate(s.R, s.V, tEx - s.T, b.Mu, out var r, out var v);
            b.Orbit.StateAt(tEx, out var rb, out var vb);
            outside = new ShipState(b.ParentIndex, r + rb, v + vb, tEx);
            return true;
        }

        private EncounterResult MeasureInside(ShipState s, int target, EncounterResult res)
        {
            var tb = _eph[target];
            var info = Kepler.Info(s.R, s.V, tb.Mu);
            res.Entered = true;
            res.EntryState = s;
            if (info.E > 1)
            {
                Flyby.BPlaneOf(s.R, s.V, tb.Mu, out res.SHat, out res.B, out res.VInf);
            }
            else
            {
                res.SHat = s.V.Normalized;
                res.VInf = 0;
                var h = Vec3.Cross(s.R, s.V);
                res.B = Vec3.Cross(res.SHat, h.Normalized) * info.Rp;
            }
            res.PeriapsisRadius = info.Rp;
            res.Impact = info.Rp < tb.Radius;
            double tSince = Kepler.TimeSincePeriapsis(info.E, info.A, tb.Mu, info.Nu);
            double tp = s.T - tSince;
            if (info.E < 1 && info.Nu > 0)
                tp += 2 * Math.PI * Math.Sqrt(info.A * info.A * info.A / tb.Mu);
            res.TPeriapsis = tp;
            Kepler.Propagate(s.R, s.V, tp - s.T, tb.Mu, out var rp, out var vp);
            res.PeriapsisState = new ShipState(target, rp, vp, tp);
            res.ComputeBPlaneComponents();
            return res;
        }

        /// <summary>Golden-section refinement of the closest approach to the target.</summary>
        private void RefineClosestApproach(Tracker tr, EncounterResult res)
        {
            var s = tr.BestFrameState;
            var body = _eph[s.Body];
            var tb = _eph[tr.Target];
            double span = Math.Max(5 * Units.Day, tb.Orbit.Period / 1500.0);
            double a = tr.BestT - span, b = tr.BestT + span;
            double Dist(double t)
            {
                Kepler.Propagate(s.R, s.V, t - s.T, body.Mu, out var r, out _);
                tb.Orbit.StateAt(t, out var rc, out _);
                return (r - rc).Magnitude;
            }
            const double g = 0.6180339887498949;
            double c = b - g * (b - a), d = a + g * (b - a);
            double fc = Dist(c), fd = Dist(d);
            for (int i = 0; i < 120 && b - a > 1.0; i++)
            {
                if (fc < fd) { b = d; d = c; fd = fc; c = b - g * (b - a); fc = Dist(c); }
                else { a = c; c = d; fc = fd; d = a + g * (b - a); fd = Dist(d); }
            }
            double tca = 0.5 * (a + b);
            Kepler.Propagate(s.R, s.V, tca - s.T, body.Mu, out var rs, out var vs);
            tb.Orbit.StateAt(tca, out var rt, out var vt);
            var rel = rs - rt; var vrel = vs - vt;
            res.SHat = vrel.Normalized;
            res.B = rel - res.SHat * Vec3.Dot(rel, res.SHat);
            res.VInf = vrel.Magnitude;
            res.TPeriapsis = tca;
            res.PeriapsisRadius = rel.Magnitude;
            res.ComputeBPlaneComponents();
        }

        /// <summary>Time at which the ship leaves a sphere of radius soi (it must currently be inside).</summary>
        public static double SoiExitTime(ShipState s, ConicInfo info, double mu, double soi)
        {
            double e = info.E;
            double cosNu = (info.P / soi - 1.0) / Math.Max(e, 1e-12);
            if (cosNu > 1) return double.PositiveInfinity;
            cosNu = Math.Max(-1, cosNu);
            double nuExit = Math.Acos(cosNu);
            double tNow = Kepler.TimeSincePeriapsis(e, info.A, mu, info.Nu);
            double tEx = Kepler.TimeSincePeriapsis(e, info.A, mu, nuExit);
            double dt = tEx - tNow;
            if (dt < 0 && e < 1)
                dt += 2 * Math.PI * Math.Sqrt(info.A * info.A * info.A / mu);
            return s.T + Math.Max(0, dt);
        }
    }
}
