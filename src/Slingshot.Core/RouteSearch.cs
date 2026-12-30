using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace Slingshot.Core
{
    /// <summary>Progress shared between the search thread and the UI.</summary>
    public sealed class SearchProgress
    {
        private int _done, _total;
        public volatile string Phase = "";
        public volatile bool CancelRequested;
        public int Done => _done;
        public int Total => _total;
        public double Fraction => _total == 0 ? 0 : Math.Min(1.0, (double)_done / _total);
        internal void SetTotal(int t) { Interlocked.Exchange(ref _total, t); Interlocked.Exchange(ref _done, 0); }
        internal void Step() => Interlocked.Increment(ref _done);
    }

    public sealed class SearchResult
    {
        public List<Trajectory> Routes = new List<Trajectory>();   // sorted by the player's weighted cost
        public List<Trajectory> Pareto = new List<Trajectory>();   // Δv vs time front
        public Trajectory Cheapest, Fastest, Balanced;
        public int SequencesTried;
        public string Error;
    }

    /// <summary>Finds good gravity-assist routes from origin to target.</summary>
    public static class RouteSearch
    {
        public static List<int[]> GenerateSequences(Ephemeris eph, SearchRequest req)
        {
            var list = new List<int[]>();
            double aO = eph[req.Origin].Orbit.A, aT = eph[req.Target].Orbit.A;
            double lo = 0.5 * Math.Min(aO, aT), hi = 1.05 * Math.Max(aO, aT);
            var cands = req.FlybyCandidates.Where(c => { double a = eph[c].Orbit.A; return a >= lo && a <= hi; }).ToList();
            bool outward = aT >= aO;

            var cur = new List<int>();
            void Recurse(int depth)
            {
                // emit origin + cur + target
                var seq = new List<int> { req.Origin };
                seq.AddRange(cur);
                seq.Add(req.Target);
                if (Plausible(eph, seq, outward, aO)) list.Add(seq.ToArray());
                if (depth == req.MaxFlybys) return;
                foreach (var c in cands)
                {
                    cur.Add(c);
                    Recurse(depth + 1);
                    cur.RemoveAt(cur.Count - 1);
                }
            }
            Recurse(0);
            return list;
        }

        private static bool Plausible(Ephemeris eph, List<int> seq, bool outward, double aO)
        {
            int n = seq.Count;
            // no three identical consecutive bodies; at most one resonant (same-body) leg
            int sameLegs = 0;
            for (int i = 1; i < n; i++)
            {
                if (seq[i] == seq[i - 1]) sameLegs++;
                if (i >= 2 && seq[i] == seq[i - 1] && seq[i] == seq[i - 2]) return false;
            }
            if (sameLegs > 1) return false;
            // Origin -> target directly when origin == target makes no sense
            if (n == 2 && seq[0] == seq[1]) return false;
            // once we pass the origin's orbit heading outward (inward), keep going that way
            bool passed = false;
            double prevA = 0;
            for (int i = 1; i < n; i++)
            {
                double a = eph[seq[i]].Orbit.A;
                if (!passed)
                {
                    if (outward ? a > aO * 1.0001 : a < aO * 0.9999) { passed = true; prevA = a; }
                }
                else
                {
                    if (outward ? a < prevA * 0.9999 : a > prevA * 1.0001) return false;
                    prevA = a;
                }
            }
            return true;
        }

        public static SearchResult Run(Ephemeris eph, SearchRequest req, SearchProgress progress = null)
        {
            progress = progress ?? new SearchProgress();
            var result = new SearchResult();
            try
            {
                if (req.Mode == ArrivalMode.Capture && req.UseMoonAssist)
                {
                    progress.Phase = "Checking moons for a capture assist";
                    req.MoonTables = MoonAssist.BuildTables(eph, req);
                }
                else req.MoonTables = null;
                var seqs = GenerateSequences(eph, req);
                result.SequencesTried = seqs.Count;
                if (seqs.Count == 0) { result.Error = "No candidate routes"; return result; }

                // ---- Stage 1: quick screen of every sequence ----
                progress.Phase = $"Screening {seqs.Count} routes";
                int stage2Count = Math.Min(seqs.Count, 12);
                progress.SetTotal(seqs.Count + stage2Count * 3);
                var screen = new (int[] seq, double cost)[seqs.Count];
                Func<bool> cancelled = () => progress.CancelRequested;
                Parallel.For(0, seqs.Count, new ParallelOptions { MaxDegreeOfParallelism = Workers() }, i =>
                {
                    if (progress.CancelRequested) return;
                    var ev = new TrajectoryEvaluator(eph, req, seqs[i]);
                    var rng = new Random(req.Seed + i * 7919);
                    int dim = ev.Lower.Length;
                    var best = DifferentialEvolution.Minimize(ev.Evaluate, ev.Lower, ev.Upper, 12 * dim, 60, rng, null, cancelled);
                    // prefer fewer flybys slightly when costs tie (simpler missions)
                    screen[i] = (seqs[i], best.F + 30.0 * (seqs[i].Length - 2));
                    progress.Step();
                });
                if (progress.CancelRequested) { result.Error = "Cancelled"; return result; }

                var top = screen.OrderBy(s => s.cost).Take(stage2Count).Select(s => s.seq).ToList();
                // always include the direct route for reference
                var direct = seqs.FirstOrDefault(s => s.Length == 2);
                if (direct != null && !top.Any(s => s.Length == 2)) top.Add(direct);

                // ---- Stage 2: thorough optimisation with three time weights ----
                progress.Phase = "Optimising best routes";
                var weights = new[] { 0.0, req.TimeWeight, Math.Min(1.0, Math.Max(0.6, req.TimeWeight + 0.4)) };
                var jobs = new List<(int[] seq, double w)>();
                foreach (var s in top) foreach (var w in weights.Distinct()) jobs.Add((s, w));
                progress.SetTotal(jobs.Count);
                var archive = new List<Trajectory>[jobs.Count];
                Parallel.For(0, jobs.Count, new ParallelOptions { MaxDegreeOfParallelism = Workers() }, j =>
                {
                    if (progress.CancelRequested) return;
                    var (seq, w) = jobs[j];
                    var r2 = Clone(req); r2.TimeWeight = w;
                    var ev = new TrajectoryEvaluator(eph, r2, seq);
                    var rng = new Random(req.Seed + 104729 * (j + 1));
                    int dim = ev.Lower.Length;
                    var pop = new List<DifferentialEvolution.Member>();
                    DifferentialEvolution.Member best = null;
                    for (int restart = 0; restart < 2; restart++)
                    {
                        var b = DifferentialEvolution.Minimize(ev.Evaluate, ev.Lower, ev.Upper, 20 * dim, 250, rng, pop, cancelled);
                        if (best == null || b.F < best.F) best = b;
                    }
                    // Re-evaluate members with the player's weight so tags are comparable.
                    var evUser = new TrajectoryEvaluator(eph, req, seq);
                    var local = new List<Trajectory>();
                    foreach (var m in pop.OrderBy(m => m.F).Take(25))
                    {
                        var tr = new Trajectory();
                        evUser.Evaluate(m.X, tr);
                        if (tr.Feasible) local.Add(tr);
                    }
                    archive[j] = local;
                    progress.Step();
                });
                if (progress.CancelRequested) { result.Error = "Cancelled"; return result; }

                var all = archive.Where(a => a != null).SelectMany(a => a).ToList();
                if (all.Count == 0) { result.Error = "No feasible route found in this window. Try a longer search span or more flybys."; return result; }

                result.Pareto = ParetoFront(all);
                result.Cheapest = all.OrderBy(t => t.TotalDv).First();
                double dvCap = result.Cheapest.TotalDv * 1.5 + 1000;
                result.Fastest = result.Pareto.Where(t => t.TotalDv <= dvCap).OrderBy(t => t.Tof).First();
                result.Balanced = all.OrderBy(t => t.Cost).First();

                // distinct routes: one per (sequence, departure within 60 days)
                var routes = new List<Trajectory>();
                foreach (var t in all.OrderBy(t => t.Cost))
                {
                    if (routes.Any(r => r.Sequence.SequenceEqual(t.Sequence) && Math.Abs(r.DepartureTime - t.DepartureTime) < 60 * Units.Day)) continue;
                    routes.Add(t);
                    if (routes.Count >= 15) break;
                }
                foreach (var special in new[] { result.Cheapest, result.Fastest, result.Balanced })
                    if (!routes.Contains(special)) routes.Add(special);
                routes = routes.OrderBy(t => t.Cost).ToList();
                result.Cheapest.Tag += "Cheapest ";
                result.Fastest.Tag += "Fastest ";
                result.Balanced.Tag += "Balanced ";
                result.Routes = routes;
            }
            catch (Exception ex)
            {
                result.Error = ex.GetType().Name + ": " + ex.Message;
            }
            return result;
        }

        /// <summary>Worker threads for the search (0 = all cores but one). The KSP plugin uses half the cores.</summary>
        public static int MaxWorkers = 0;

        private static int Workers() => MaxWorkers > 0 ? MaxWorkers : Math.Max(1, Environment.ProcessorCount - 1);

        public static List<Trajectory> ParetoFront(List<Trajectory> all)
        {
            var sorted = all.OrderBy(t => t.Tof).ThenBy(t => t.TotalDv).ToList();
            var front = new List<Trajectory>();
            double bestDv = double.MaxValue;
            foreach (var t in sorted)
            {
                if (t.TotalDv < bestDv - 1e-6) { front.Add(t); bestDv = t.TotalDv; }
            }
            return front;
        }

        public static SearchRequest Clone(SearchRequest r)
        {
            return new SearchRequest
            {
                Origin = r.Origin, Target = r.Target, Mode = r.Mode,
                CapturePeriapsisAlt = r.CapturePeriapsisAlt, CaptureApoapsisAlt = r.CaptureApoapsisAlt,
                ParkingRadius = r.ParkingRadius, UseParkingPlane = r.UseParkingPlane, ParkingNormal = r.ParkingNormal,
                EarliestDeparture = r.EarliestDeparture, DepartureSpan = r.DepartureSpan, MaxTripTime = r.MaxTripTime,
                MaxFlybys = r.MaxFlybys, TimeWeight = r.TimeWeight, FlybyMargin = r.FlybyMargin,
                FlybyCandidates = new List<int>(r.FlybyCandidates), Seed = r.Seed,
                UseMoonAssist = r.UseMoonAssist, MoonTables = r.MoonTables
            };
        }
    }
}
