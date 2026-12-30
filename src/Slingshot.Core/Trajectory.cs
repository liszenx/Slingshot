using System;
using System.Collections.Generic;
using System.Linq;

namespace Slingshot.Core
{
    public enum ArrivalMode { Flyby, Capture }

    /// <summary>Everything the route search needs to know about the mission the player wants.</summary>
    public sealed class SearchRequest
    {
        public int Origin;                 // body the vessel is parked around
        public int Target;                 // destination body
        public ArrivalMode Mode = ArrivalMode.Capture;
        public double CapturePeriapsisAlt = 500e3;   // m above surface (also flyby closest approach)
        public double CaptureApoapsisAlt = 500e3;    // m above surface
        public double ParkingRadius = 6571e3;        // m (vessel orbit SMA)
        public bool UseParkingPlane;                 // charge for asymptote out of the parking plane
        public Vec3 ParkingNormal = Vec3.UnitZ;
        public double EarliestDeparture;             // UT seconds
        public double DepartureSpan = 3 * Units.Year;
        public double MaxTripTime = 12 * Units.Year;
        public int MaxFlybys = 2;
        public double TimeWeight = 0.3;              // 0 = fuel only, 1 = strongly prefer short trips
        public double FlybyMargin = 100e3;           // m above atmosphere
        public List<int> FlybyCandidates = new List<int>();
        public int Seed = 12345;
        public bool UseMoonAssist = true;            // capture: allow a moon flyby on the way in
        public List<MoonTable> MoonTables;           // filled by RouteSearch.Run

        /// <summary>Value of time in m/s per year implied by the slider.</summary>
        public double TimeValuePerYear => 2500.0 * TimeWeight * TimeWeight;
    }

    public static class Units
    {
        public const double Day = 86400.0;
        public const double Year = 365.25 * Day;
    }

    /// <summary>A fully evaluated multiple-gravity-assist trajectory.</summary>
    public sealed class Trajectory
    {
        public int[] Sequence;          // origin, flyby bodies..., target
        public double[] Times;          // UT at each body (Times[0] = departure)
        public Vec3[] VInfIn;           // hyperbolic excess velocity arriving at each body (heliocentric frame)
        public Vec3[] VInfOut;          // hyperbolic excess velocity leaving each body
        public double[] FlybyRp;        // periapsis radius at each body (index 0 unused)
        public double[] FlybyDv;        // powered-flyby burn at each body (index 0 / last unused)
        public bool[] FlybyFeasible;
        public int[] LegRevolutions;
        public double DepartureDv, FlybyDvTotal, ArrivalDv, TotalDv;
        public double DepartureOutOfPlane;   // rad between asymptote and parking plane
        public double DepartureDeclination;  // rad, asymptote declination
        public double Tof;
        public double Penalty;
        public double Cost;
        public bool Feasible;
        public string Tag = "";
        public int MoonAssist = -1;          // moon flown past just before capture (-1 = none)
        public double ArrivalDvDirect;       // capture burn without the moon flyby

        public double DepartureTime => Times[0];
        public double ArrivalTime => Times[Times.Length - 1];
        public double C3 => VInfOut[0].SqrMagnitude;

        public string RouteString(Ephemeris eph) => string.Join(" → ", Sequence.Select(i => eph[i].ToString()).ToArray())
            + (MoonAssist >= 0 ? $" (+{eph[MoonAssist]} assist)" : "");
    }

    /// <summary>Evaluates a fixed body sequence for a vector x = [t0, tof1, ..., tofN].</summary>
    public sealed class TrajectoryEvaluator
    {
        private readonly Ephemeris _eph;
        private readonly SearchRequest _req;
        private readonly int[] _seq;
        private readonly int _star;
        private readonly double _muStar;
        public readonly double[] Lower, Upper;

        // scratch (one evaluator per thread)
        private readonly List<LambertSolution>[] _sols;
        private readonly Vec3[] _rb, _vb;

        public int[] Sequence => _seq;

        public TrajectoryEvaluator(Ephemeris eph, SearchRequest req, int[] seq)
        {
            _eph = eph; _req = req; _seq = seq;
            _star = eph[seq[0]].ParentIndex;
            _muStar = eph[_star].Mu;
            int legs = seq.Length - 1;
            _sols = new List<LambertSolution>[legs];
            for (int i = 0; i < legs; i++) _sols[i] = new List<LambertSolution>(8);
            _rb = new Vec3[seq.Length];
            _vb = new Vec3[seq.Length];

            Lower = new double[seq.Length];
            Upper = new double[seq.Length];
            Lower[0] = req.EarliestDeparture;
            Upper[0] = req.EarliestDeparture + req.DepartureSpan;
            for (int i = 0; i < legs; i++)
            {
                LegTofBounds(seq[i], seq[i + 1], out Lower[i + 1], out Upper[i + 1]);
                Upper[i + 1] = Math.Min(Upper[i + 1], Math.Max(req.MaxTripTime, Lower[i + 1] * 1.5));
            }
        }

        public void LegTofBounds(int a, int b, out double lo, out double hi)
        {
            double aa = _eph[a].Orbit.A, ab = _eph[b].Orbit.A;
            if (a == b)
            {
                double p = _eph[a].Orbit.Period;
                lo = 0.45 * p; hi = 3.2 * p;
            }
            else
            {
                double at = (aa + ab) / 2;
                double th = Math.PI * Math.Sqrt(at * at * at / _muStar);
                lo = 0.2 * th; hi = 3.0 * th;
            }
            lo = Math.Max(lo, 5 * Units.Day);
        }

        private int MaxRevsFor(int leg)
        {
            if (_seq[leg] == _seq[leg + 1]) return 3;
            return 1;
        }

        public double Evaluate(double[] x) => Evaluate(x, null);

        /// <summary>Returns the scalar cost; fills a Trajectory if one is supplied.</summary>
        public double Evaluate(double[] x, Trajectory fill)
        {
            int n = _seq.Length;
            int legs = n - 1;
            double t = x[0];
            for (int i = 0; i < n; i++)
            {
                if (i > 0) t += x[i];
                _eph.StateRelativeTo(_seq[i], _star, t, out _rb[i], out _vb[i]);
            }
            for (int i = 0; i < legs; i++)
            {
                Lambert.SolveInto(_rb[i], _rb[i + 1], x[i + 1], _muStar, MaxRevsFor(i), _sols[i]);
                if (_sols[i].Count == 0) return 1e9;
            }

            // Dynamic programming over Lambert branches.
            // cost[i][k] = best cost up to and including leg i using solution k.
            const int MaxSol = 8;
            var cost = new double[legs, MaxSol];
            var prev = new int[legs, MaxSol];
            for (int k = 0; k < _sols[0].Count && k < MaxSol; k++)
            {
                cost[0, k] = DepartureCost(_sols[0][k].V1 - _vb[0], out _, out _);
                prev[0, k] = -1;
            }
            for (int i = 1; i < legs; i++)
            {
                for (int k = 0; k < _sols[i].Count && k < MaxSol; k++)
                {
                    double best = double.MaxValue; int arg = -1;
                    for (int j = 0; j < _sols[i - 1].Count && j < MaxSol; j++)
                    {
                        var vin = _sols[i - 1][j].V2 - _vb[i];
                        var vout = _sols[i][k].V1 - _vb[i];
                        var fb = Flyby.Powered(vin, vout, _eph[_seq[i]].Mu, _eph.MinFlybyRadius(_seq[i], _req.FlybyMargin));
                        double c = cost[i - 1, j] + fb.DeltaV + fb.Penalty;
                        if (c < best) { best = c; arg = j; }
                    }
                    cost[i, k] = best; prev[i, k] = arg;
                }
            }
            double bestTotal = double.MaxValue; int bestK = -1;
            int last = legs - 1;
            for (int k = 0; k < _sols[last].Count && k < MaxSol; k++)
            {
                double c = cost[last, k] + ArrivalCost(_sols[last][k].V2 - _vb[n - 1]);
                if (c < bestTotal) { bestTotal = c; bestK = k; }
            }

            double tof = 0;
            for (int i = 1; i < n; i++) tof += x[i];
            double timePenalty = _req.TimeValuePerYear * tof / Units.Year;
            double over = tof - _req.MaxTripTime;
            double tofPenalty = over > 0 ? 5000.0 * over / Units.Year + 500 : 0;
            double total = bestTotal + timePenalty + tofPenalty;

            if (fill != null)
            {
                var choice = new int[legs];
                choice[last] = bestK;
                for (int i = last; i > 0; i--) choice[i - 1] = prev[i, choice[i]];
                Fill(fill, x, choice, tof);
                fill.Cost = total;
                fill.Penalty += tofPenalty;
                if (over > 0) fill.Feasible = false;
            }
            return total;
        }

        private void Fill(Trajectory tr, double[] x, int[] choice, double tof)
        {
            int n = _seq.Length, legs = n - 1;
            tr.Sequence = (int[])_seq.Clone();
            tr.Times = new double[n];
            tr.VInfIn = new Vec3[n];
            tr.VInfOut = new Vec3[n];
            tr.FlybyRp = new double[n];
            tr.FlybyDv = new double[n];
            tr.FlybyFeasible = new bool[n];
            tr.LegRevolutions = new int[legs];
            double t = x[0];
            for (int i = 0; i < n; i++) { if (i > 0) t += x[i]; tr.Times[i] = t; }
            for (int i = 0; i < legs; i++)
            {
                var s = _sols[i][choice[i]];
                tr.VInfOut[i] = s.V1 - _vb[i];
                tr.VInfIn[i + 1] = s.V2 - _vb[i + 1];
                tr.LegRevolutions[i] = s.Revolutions;
            }
            tr.Feasible = true;
            tr.Penalty = 0;
            tr.DepartureDv = DepartureCost(tr.VInfOut[0], out tr.DepartureOutOfPlane, out tr.DepartureDeclination);
            tr.FlybyDvTotal = 0;
            for (int i = 1; i < n - 1; i++)
            {
                var fb = Flyby.Powered(tr.VInfIn[i], tr.VInfOut[i], _eph[_seq[i]].Mu, _eph.MinFlybyRadius(_seq[i], _req.FlybyMargin));
                tr.FlybyRp[i] = fb.Rp;
                tr.FlybyDv[i] = fb.DeltaV;
                tr.FlybyFeasible[i] = fb.Feasible;
                tr.FlybyDvTotal += fb.DeltaV;
                tr.Penalty += fb.Penalty;
                if (!fb.Feasible) tr.Feasible = false;
            }
            var tgt = _eph[_seq[n - 1]];
            tr.FlybyRp[n - 1] = tgt.Radius + _req.CapturePeriapsisAlt;
            tr.FlybyFeasible[0] = tr.FlybyFeasible[n - 1] = true;
            tr.ArrivalDv = ArrivalCost(tr.VInfIn[n - 1], out tr.MoonAssist, out tr.ArrivalDvDirect);
            if (tr.MoonAssist >= 0) tr.ArrivalDv -= MoonAssist.SearchAllowance; // the allowance only steers the search
            tr.TotalDv = tr.DepartureDv + tr.FlybyDvTotal + tr.ArrivalDv;
            tr.Tof = tof;
        }

        /// <summary>Burn from the parking orbit to the required departure hyperbola.</summary>
        public double DepartureCost(Vec3 vInf, out double outOfPlane, out double declination)
        {
            var o = _eph[_seq[0]];
            double r = _req.ParkingRadius;
            double vInfM = vInf.Magnitude;
            double vc = Math.Sqrt(o.Mu / r);
            double vp = Math.Sqrt(vInfM * vInfM + 2 * o.Mu / r);
            declination = vInfM > 0 ? Math.Asin(Math.Max(-1, Math.Min(1, vInf.Z / vInfM))) : 0;
            outOfPlane = 0;
            if (_req.UseParkingPlane && vInfM > 0)
            {
                outOfPlane = Math.Asin(Math.Min(1, Math.Abs(Vec3.Dot(_req.ParkingNormal, vInf / vInfM))));
                return Math.Sqrt(vc * vc + vp * vp - 2 * vc * vp * Math.Cos(outOfPlane));
            }
            return vp - vc;
        }

        public double ArrivalCost(Vec3 vInf) => ArrivalCost(vInf, out _, out _);

        /// <summary>Capture burn for an arrival v∞, using the best moon flyby when that is cheaper.</summary>
        public double ArrivalCost(Vec3 vInf, out int moon, out double direct)
        {
            moon = -1;
            direct = DirectCaptureCost(vInf);
            if (_req.Mode == ArrivalMode.Flyby || _req.MoonTables == null || _req.MoonTables.Count == 0) return direct;
            double best = direct;
            double vm = vInf.Magnitude;
            var sHat = vm > 0 ? vInf / vm : Vec3.UnitX;
            foreach (var t in _req.MoonTables)
            {
                double dec = Math.Asin(Math.Min(1, Math.Abs(Vec3.Dot(sHat, t.Normal))));
                double c = t.Lookup(vm, dec) + MoonAssist.SearchAllowance;
                if (c < best - MoonAssist.MinSaving + MoonAssist.SearchAllowance && c < best) { best = c; moon = t.Moon; }
            }
            return best;
        }

        public double DirectCaptureCost(Vec3 vInf)
        {
            if (_req.Mode == ArrivalMode.Flyby) return 0;
            var tg = _eph[_seq[_seq.Length - 1]];
            double rp = tg.Radius + _req.CapturePeriapsisAlt;
            double ra = Math.Max(rp, tg.Radius + _req.CaptureApoapsisAlt);
            if (!double.IsInfinity(tg.Soi)) ra = Math.Min(ra, 0.9 * tg.Soi);
            double a = (rp + ra) / 2;
            double v2 = vInf.SqrMagnitude;
            return Math.Sqrt(v2 + 2 * tg.Mu / rp) - Math.Sqrt(tg.Mu * (2 / rp - 1 / a));
        }
    }
}
