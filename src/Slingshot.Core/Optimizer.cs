using System;
using System.Collections.Generic;

namespace Slingshot.Core
{
    /// <summary>Box-constrained differential evolution (rand/1/bin with dither) plus a pattern-search polish.</summary>
    public static class DifferentialEvolution
    {
        public sealed class Member
        {
            public double[] X;
            public double F;
        }

        public static Member Minimize(Func<double[], double> f, double[] lo, double[] hi, int popSize, int generations,
            Random rng, List<Member> finalPopulation = null, Func<bool> cancelled = null, IList<double[]> seeds = null)
        {
            int dim = lo.Length;
            popSize = Math.Max(popSize, 5);
            var pop = new Member[popSize];
            for (int i = 0; i < popSize; i++)
            {
                var x = new double[dim];
                if (seeds != null && i < seeds.Count)
                {
                    Array.Copy(seeds[i], x, dim);
                    Clamp(x, lo, hi);
                }
                else
                {
                    for (int d = 0; d < dim; d++) x[d] = lo[d] + rng.NextDouble() * (hi[d] - lo[d]);
                }
                pop[i] = new Member { X = x, F = Safe(f(x)) };
            }

            var trial = new double[dim];
            int bestIdx = BestIndex(pop);
            for (int g = 0; g < generations; g++)
            {
                if (cancelled != null && (g & 7) == 0 && cancelled()) break;
                for (int i = 0; i < popSize; i++)
                {
                    int a, b, c;
                    do a = rng.Next(popSize); while (a == i);
                    do b = rng.Next(popSize); while (b == i || b == a);
                    do c = rng.Next(popSize); while (c == i || c == a || c == b);
                    double F = 0.5 + 0.5 * rng.NextDouble();
                    const double CR = 0.9;
                    int jr = rng.Next(dim);
                    // Mix rand/1 with current-to-best for faster convergence
                    bool toBest = rng.NextDouble() < 0.3;
                    for (int d = 0; d < dim; d++)
                    {
                        if (d == jr || rng.NextDouble() < CR)
                        {
                            double v = toBest
                                ? pop[i].X[d] + F * (pop[bestIdx].X[d] - pop[i].X[d]) + F * (pop[b].X[d] - pop[c].X[d])
                                : pop[a].X[d] + F * (pop[b].X[d] - pop[c].X[d]);
                            // bounce back inside the box
                            if (v < lo[d]) v = lo[d] + rng.NextDouble() * (pop[i].X[d] - lo[d]);
                            if (v > hi[d]) v = hi[d] - rng.NextDouble() * (hi[d] - pop[i].X[d]);
                            trial[d] = v;
                        }
                        else trial[d] = pop[i].X[d];
                    }
                    double ft = Safe(f(trial));
                    if (ft <= pop[i].F)
                    {
                        Array.Copy(trial, pop[i].X, dim);
                        pop[i].F = ft;
                        if (ft < pop[bestIdx].F) bestIdx = i;
                    }
                }
            }

            var best = new Member { X = (double[])pop[bestIdx].X.Clone(), F = pop[bestIdx].F };
            Polish(f, best, lo, hi, 400, cancelled);
            if (finalPopulation != null)
            {
                finalPopulation.AddRange(pop);
                finalPopulation.Add(best);
            }
            return best;
        }

        /// <summary>Compass (pattern) search around the best point to squeeze out the last m/s.</summary>
        public static void Polish(Func<double[], double> f, Member m, double[] lo, double[] hi, int maxEvals, Func<bool> cancelled = null)
        {
            int dim = m.X.Length;
            var step = new double[dim];
            for (int d = 0; d < dim; d++) step[d] = (hi[d] - lo[d]) * 0.01;
            var x = (double[])m.X.Clone();
            int evals = 0;
            while (evals < maxEvals)
            {
                if (cancelled != null && cancelled()) return;
                bool improved = false;
                for (int d = 0; d < dim && evals < maxEvals; d++)
                {
                    foreach (int sgn in new[] { 1, -1 })
                    {
                        double old = x[d];
                        x[d] = Math.Max(lo[d], Math.Min(hi[d], old + sgn * step[d]));
                        double fv = Safe(f(x));
                        evals++;
                        if (fv < m.F)
                        {
                            m.F = fv; Array.Copy(x, m.X, dim); improved = true; break;
                        }
                        x[d] = old;
                    }
                }
                if (!improved)
                {
                    bool allTiny = true;
                    for (int d = 0; d < dim; d++)
                    {
                        step[d] *= 0.5;
                        if (step[d] > (hi[d] - lo[d]) * 1e-7) allTiny = false;
                    }
                    if (allTiny) return;
                }
            }
        }

        private static double Safe(double v) => double.IsNaN(v) || double.IsInfinity(v) ? 1e12 : v;

        private static int BestIndex(Member[] pop)
        {
            int b = 0;
            for (int i = 1; i < pop.Length; i++) if (pop[i].F < pop[b].F) b = i;
            return b;
        }

        private static void Clamp(double[] x, double[] lo, double[] hi)
        {
            for (int d = 0; d < x.Length; d++) x[d] = Math.Max(lo[d], Math.Min(hi[d], x[d]));
        }
    }
}
