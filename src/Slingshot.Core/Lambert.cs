using System;
using System.Collections.Generic;

namespace Slingshot.Core
{
    public struct LambertSolution
    {
        public Vec3 V1, V2;
        public int Revolutions;
        public bool LowPath;
    }

    /// <summary>
    /// Lambert's problem solved with Izzo's (2015) algorithm: Householder iterations on the
    /// x variable, supporting multi-revolution transfers. Prograde transfers (h_z &gt; 0) only.
    /// </summary>
    public static class Lambert
    {
        /// <summary>
        /// Solve for all prograde solutions with up to maxRevs complete revolutions.
        /// Returns an empty list if the geometry is degenerate or tof is not positive.
        /// </summary>
        public static List<LambertSolution> Solve(Vec3 r1, Vec3 r2, double tof, double mu, int maxRevs)
        {
            var result = new List<LambertSolution>(1 + 2 * maxRevs);
            SolveInto(r1, r2, tof, mu, maxRevs, result);
            return result;
        }

        public static void SolveInto(Vec3 r1, Vec3 r2, double tof, double mu, int maxRevs, List<LambertSolution> result)
        {
            result.Clear();
            if (!(tof > 0)) return;
            Vec3 c = r2 - r1;
            double cn = c.Magnitude, r1n = r1.Magnitude, r2n = r2.Magnitude;
            if (cn < 1e-9 * (r1n + r2n)) return; // same point: undefined
            double s = (r1n + r2n + cn) * 0.5;
            Vec3 ir1 = r1 / r1n, ir2 = r2 / r2n;
            Vec3 ih = Vec3.Cross(ir1, ir2);
            double ihn = ih.Magnitude;
            if (ihn < 1e-12)
            {
                // 180 deg transfer: plane undefined; pick the plane closest to the xy plane.
                Vec3 perp = Vec3.Cross(ir1, Vec3.UnitZ);
                if (perp.Magnitude < 1e-9) perp = Vec3.Cross(ir1, Vec3.UnitX);
                ih = Vec3.Cross(perp, ir1).Normalized; // ensures some normal ~ +z
                if (ih.Z < 0) ih = -ih;
            }
            else ih = ih / ihn;

            double lambda = Math.Sqrt(Math.Max(0.0, 1.0 - Math.Min(1.0, cn / s)));
            Vec3 it1, it2;
            if (ih.Z < 0)
            {
                lambda = -lambda;
                it1 = Vec3.Cross(ir1, ih);
                it2 = Vec3.Cross(ir2, ih);
            }
            else
            {
                it1 = Vec3.Cross(ih, ir1);
                it2 = Vec3.Cross(ih, ir2);
            }
            it1 = it1.Normalized; it2 = it2.Normalized;

            double T = Math.Sqrt(2.0 * mu / (s * s * s)) * tof;
            double gamma = Math.Sqrt(mu * s / 2.0);
            double rho = (r1n - r2n) / cn;
            double sigma = Math.Sqrt(Math.Max(0.0, 1.0 - rho * rho));

            int mMax = (int)Math.Floor(T / Math.PI);
            double T00 = Math.Acos(lambda) + lambda * Math.Sqrt(1.0 - lambda * lambda);
            if (mMax > 0 && T < T00 + mMax * Math.PI)
            {
                if (ComputeTMin(lambda, mMax, out double tMin) && T < tMin) mMax--;
            }
            mMax = Math.Min(mMax, maxRevs);

            for (int m = 0; m <= mMax; m++)
            {
                if (m == 0)
                {
                    double x0 = InitialGuess(T, lambda, 0, true);
                    if (Householder(x0, T, lambda, 0, out double x))
                        result.Add(Build(x, lambda, gamma, rho, sigma, r1n, r2n, ir1, ir2, it1, it2, 0, true));
                }
                else
                {
                    for (int branch = 0; branch < 2; branch++)
                    {
                        bool low = branch == 0;
                        double x0 = InitialGuess(T, lambda, m, low);
                        if (Householder(x0, T, lambda, m, out double x))
                            result.Add(Build(x, lambda, gamma, rho, sigma, r1n, r2n, ir1, ir2, it1, it2, m, low));
                    }
                }
            }
        }

        private static LambertSolution Build(double x, double lambda, double gamma, double rho, double sigma,
            double r1n, double r2n, Vec3 ir1, Vec3 ir2, Vec3 it1, Vec3 it2, int m, bool low)
        {
            double y = ComputeY(x, lambda);
            double vr1 = gamma * ((lambda * y - x) - rho * (lambda * y + x)) / r1n;
            double vr2 = -gamma * ((lambda * y - x) + rho * (lambda * y + x)) / r2n;
            double vt1 = gamma * sigma * (y + lambda * x) / r1n;
            double vt2 = gamma * sigma * (y + lambda * x) / r2n;
            return new LambertSolution
            {
                V1 = ir1 * vr1 + it1 * vt1,
                V2 = ir2 * vr2 + it2 * vt2,
                Revolutions = m,
                LowPath = low
            };
        }

        private static double ComputeY(double x, double l) => Math.Sqrt(Math.Max(0.0, 1.0 - l * l * (1.0 - x * x)));

        private static double ComputePsi(double x, double y, double l)
        {
            if (x >= -1 && x < 1) return Math.Acos(Math.Max(-1, Math.Min(1, x * y + l * (1 - x * x))));
            if (x > 1)
            {
                double arg = (y - x * l) * Math.Sqrt(x * x - 1);
                return Math.Log(arg + Math.Sqrt(arg * arg + 1)); // asinh
            }
            return 0.0;
        }

        private static double Hyp2F1b(double x)
        {
            if (x >= 1.0) return double.PositiveInfinity;
            double res = 1.0, term = 1.0;
            for (int ii = 0; ii < 1000; ii++)
            {
                term = term * (3 + ii) * (1 + ii) / (2.5 + ii) * x / (ii + 1);
                double old = res;
                res += term;
                if (old == res) break;
            }
            return res;
        }

        /// <summary>Non-dimensional time of flight as function of x.</summary>
        private static double TofY(double x, double y, double l, int m)
        {
            if (m == 0 && x > Math.Sqrt(0.6) && x < Math.Sqrt(1.4))
            {
                double eta = y - l * x;
                double s1 = (1 - l - x * eta) * 0.5;
                double q = 4.0 / 3.0 * Hyp2F1b(s1);
                return (eta * eta * eta * q + 4 * l * eta) * 0.5;
            }
            double psi = ComputePsi(x, y, l);
            double omx2 = 1 - x * x;
            return ((psi + m * Math.PI) / Math.Sqrt(Math.Abs(omx2)) - x + l * y) / omx2;
        }

        private static double D1(double x, double y, double T, double l) =>
            (3 * T * x - 2 + 2 * l * l * l * x / y) / (1 - x * x);

        private static double D2(double x, double y, double T, double dT, double l) =>
            (3 * T + 5 * x * dT + 2 * (1 - l * l) * l * l * l / (y * y * y)) / (1 - x * x);

        private static double D3(double x, double y, double dT, double ddT, double l) =>
            (7 * x * ddT + 8 * dT - 6 * (1 - l * l) * Math.Pow(l, 5) * x / Math.Pow(y, 5)) / (1 - x * x);

        private static bool ComputeTMin(double l, int m, out double tMin)
        {
            tMin = 0;
            if (l == 1.0)
            {
                tMin = TofY(0.0, ComputeY(0.0, l), l, m);
                return true;
            }
            // Halley iterations on dT/dx = 0
            double x = 0.1;
            for (int i = 0; i < 50; i++)
            {
                double y = ComputeY(x, l);
                double T = TofY(x, y, l, m);
                double d1 = D1(x, y, T, l);
                double d2 = D2(x, y, T, d1, l);
                if (d2 == 0) return false;
                double d3 = D3(x, y, d1, d2, l);
                double xn = x - 2 * d1 * d2 / (2 * d2 * d2 - d1 * d3);
                if (double.IsNaN(xn)) return false;
                if (Math.Abs(xn - x) < 1e-13) { x = xn; break; }
                x = xn;
            }
            tMin = TofY(x, ComputeY(x, l), l, m);
            return !double.IsNaN(tMin);
        }

        private static double InitialGuess(double T, double l, int m, bool low)
        {
            if (m == 0)
            {
                double T0 = Math.Acos(l) + l * Math.Sqrt(1 - l * l);
                double T1 = 2 * (1 - l * l * l) / 3;
                if (T >= T0) return Math.Pow(T0 / T, 2.0 / 3.0) - 1;
                if (T < T1) return 2.5 * T1 / T * (T1 - T) / (1 - Math.Pow(l, 5)) + 1;
                return Math.Exp(Math.Log(2) * Math.Log(T / T0) / Math.Log(T1 / T0)) - 1;
            }
            double aL = Math.Pow((m * Math.PI + Math.PI) / (8 * T), 2.0 / 3.0);
            double x0l = (aL - 1) / (aL + 1);
            double aR = Math.Pow((8 * T) / (m * Math.PI), 2.0 / 3.0);
            double x0r = (aR - 1) / (aR + 1);
            return low ? Math.Max(x0l, x0r) : Math.Min(x0l, x0r);
        }

        private static bool Householder(double x0, double T0, double l, int m, out double x)
        {
            x = x0;
            for (int i = 0; i < 60; i++)
            {
                double y = ComputeY(x, l);
                double T = TofY(x, y, l, m);
                double f = T - T0;
                double d1 = D1(x, y, T, l);
                double d2 = D2(x, y, T, d1, l);
                double d3 = D3(x, y, d1, d2, l);
                double xn = x - f * ((d1 * d1 - f * d2 / 2) / (d1 * (d1 * d1 - f * d2) + d3 * f * f / 6));
                if (double.IsNaN(xn) || double.IsInfinity(xn)) return false;
                if (m > 0 && (xn <= -1 || xn >= 1))
                {
                    // multi-rev solutions must stay elliptic; damp the step
                    xn = (x + Math.Max(-0.999999, Math.Min(0.999999, xn))) / 2;
                }
                if (xn <= -1) xn = (x - 1) / 2; // keep within domain
                if (Math.Abs(xn - x) < 1e-12) { x = xn; return true; }
                x = xn;
            }
            return false;
        }
    }
}
