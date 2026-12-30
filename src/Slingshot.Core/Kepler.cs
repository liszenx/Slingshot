using System;

namespace Slingshot.Core
{
    /// <summary>Two-body (Kepler) maths: universal-variable propagation and anomaly conversions.</summary>
    public static class Kepler
    {
        public const double TwoPi = 2.0 * Math.PI;

        // ---------- Stumpff functions ----------
        public static double StumpffC(double z)
        {
            if (z > 1e-6) return (1.0 - Math.Cos(Math.Sqrt(z))) / z;
            if (z < -1e-6) return (Math.Cosh(Math.Sqrt(-z)) - 1.0) / (-z);
            return 0.5 - z / 24.0 + z * z / 720.0;
        }

        public static double StumpffS(double z)
        {
            if (z > 1e-6) { double s = Math.Sqrt(z); return (s - Math.Sin(s)) / (s * s * s); }
            if (z < -1e-6) { double s = Math.Sqrt(-z); return (Math.Sinh(s) - s) / (s * s * s); }
            return 1.0 / 6.0 - z / 120.0 + z * z / 5040.0;
        }

        /// <summary>
        /// Propagate a two-body state by dt seconds (any sign) using universal variables.
        /// Works for elliptic, parabolic and hyperbolic orbits.
        /// </summary>
        public static void Propagate(Vec3 r0, Vec3 v0, double dt, double mu, out Vec3 r, out Vec3 v)
        {
            if (dt == 0) { r = r0; v = v0; return; }
            double r0m = r0.Magnitude;
            double v0m2 = v0.SqrMagnitude;
            double sqrtMu = Math.Sqrt(mu);
            double rv = Vec3.Dot(r0, v0);
            double alpha = 2.0 / r0m - v0m2 / mu; // 1/a

            // For ellipses reduce dt modulo the period: improves convergence, exact physically.
            if (alpha > 1e-15)
            {
                double period = TwoPi / Math.Sqrt(mu * alpha * alpha * alpha);
                if (Math.Abs(dt) > period)
                    dt = dt - period * Math.Truncate(dt / period);
                if (dt == 0) { r = r0; v = v0; return; }
            }

            // Initial guess
            double chi;
            if (alpha > 1e-15)
            {
                chi = sqrtMu * dt * alpha;
            }
            else if (alpha < -1e-15)
            {
                double a = 1.0 / alpha;
                double sgn = Math.Sign(dt);
                double num = -2.0 * mu * alpha * dt;
                double den = rv + sgn * Math.Sqrt(-mu * a) * (1.0 - r0m * alpha);
                double arg = num / den;
                chi = (arg > 0) ? sgn * Math.Sqrt(-a) * Math.Log(arg) : sgn * Math.Sqrt(-a);
            }
            else
            {
                // near-parabolic: use a rough guess
                chi = sqrtMu * dt / r0m;
            }

            double rvOverSqrtMu = rv / sqrtMu;
            double oneMinusAlphaR0 = 1.0 - alpha * r0m;
            double c = 0, s = 0, psi = 0;

            // Universal Kepler equation F(chi) = 0. dF/dchi = r > 0, so F is strictly increasing in chi:
            // keep a bracket [lo, hi] and fall back to bisection whenever a Newton step leaves it.
            double F(double x, out double rr)
            {
                double ps = x * x * alpha;
                double cc = StumpffC(ps), ss = StumpffS(ps);
                double x2 = x * x;
                rr = x2 * cc + rvOverSqrtMu * x * (1.0 - ps * ss) + r0m * (1.0 - ps * cc);
                double val = rvOverSqrtMu * x2 * cc + oneMinusAlphaR0 * x2 * x * ss + r0m * x - sqrtMu * dt;
                if (double.IsNaN(val)) val = x > 0 ? double.PositiveInfinity : double.NegativeInfinity; // overflow far out
                return val;
            }

            double scale = Math.Max(Math.Abs(chi), sqrtMu * Math.Abs(dt) / r0m);
            if (!(scale > 0) || double.IsInfinity(scale)) scale = 1;
            double lo, hi;
            if (dt > 0)
            {
                lo = 0; hi = scale;
                for (int k = 0; k < 200 && F(hi, out _) < 0; k++) { lo = hi; hi *= 2; }
            }
            else
            {
                hi = 0; lo = -scale;
                for (int k = 0; k < 200 && F(lo, out _) > 0; k++) { hi = lo; lo *= 2; }
            }
            if (!(chi > lo && chi < hi)) chi = 0.5 * (lo + hi);

            bool converged = false;
            for (int i = 0; i < 200; i++)
            {
                double f = F(chi, out double rr);
                if (f == 0) { converged = true; break; }
                if (f < 0) lo = chi; else hi = chi;
                double newChi = chi - f / rr;
                if (newChi == chi) { converged = true; break; }       // as exact as doubles allow
                bool newton = newChi > lo && newChi < hi;
                if (!newton) newChi = 0.5 * (lo + hi);
                double step = Math.Abs(newChi - chi);
                chi = newChi;
                double tol = 1e-14 * Math.Max(1.0, Math.Abs(chi));
                if ((newton && step < tol) || hi - lo < tol) { converged = true; break; }
            }

            psi = chi * chi * alpha;
            c = StumpffC(psi);
            s = StumpffS(psi);
            double chiSq = chi * chi;
            double fl = 1.0 - chiSq / r0m * c;
            double gl = dt - chiSq * chi / sqrtMu * s;
            r = r0 * fl + v0 * gl;
            double rmag = r.Magnitude;
            double fdot = sqrtMu / (rmag * r0m) * (alpha * chiSq * chi * s - chi);
            double gdot = 1.0 - chiSq / rmag * c;
            v = r0 * fdot + v0 * gdot;
            if (!converged)
            {
                // fall back: accept result (rare); callers treat states as best effort
            }
        }

        // ---------- Anomaly helpers ----------

        public static double SolveEccentricAnomaly(double M, double e)
        {
            M = WrapPi(M);
            double E = e < 0.8 ? M : (M >= 0 ? Math.PI : -Math.PI);
            for (int i = 0; i < 50; i++)
            {
                double f = E - e * Math.Sin(E) - M;
                double fp = 1 - e * Math.Cos(E);
                double d = f / fp;
                E -= d;
                if (Math.Abs(d) < 1e-14) break;
            }
            return E;
        }

        public static double SolveHyperbolicAnomaly(double M, double e)
        {
            double H = Math.Log(2 * Math.Abs(M) / e + 1.8) * Math.Sign(M);
            if (M == 0) return 0;
            for (int i = 0; i < 100; i++)
            {
                double f = e * Math.Sinh(H) - H - M;
                double fp = e * Math.Cosh(H) - 1;
                double d = f / fp;
                H -= d;
                if (Math.Abs(d) < 1e-14 * Math.Max(1, Math.Abs(H))) break;
            }
            return H;
        }

        public static double WrapPi(double a)
        {
            a = a % TwoPi;
            if (a > Math.PI) a -= TwoPi;
            else if (a < -Math.PI) a += TwoPi;
            return a;
        }

        public static double Wrap2Pi(double a)
        {
            a = a % TwoPi;
            if (a < 0) a += TwoPi;
            return a;
        }

        /// <summary>Signed time since periapsis for a conic at true anomaly nu (elliptic or hyperbolic).</summary>
        public static double TimeSincePeriapsis(double e, double a, double mu, double nu)
        {
            if (e < 1.0)
            {
                double E = 2.0 * Math.Atan(Math.Sqrt((1 - e) / (1 + e)) * Math.Tan(nu / 2.0));
                double M = E - e * Math.Sin(E);
                double n = Math.Sqrt(mu / (a * a * a));
                return M / n;
            }
            else
            {
                double H = 2.0 * Atanh(Math.Sqrt((e - 1) / (e + 1)) * Math.Tan(nu / 2.0));
                double M = e * Math.Sinh(H) - H;
                double n = Math.Sqrt(mu / (-a * -a * -a));
                return M / n;
            }
        }

        public static double Atanh(double x) => 0.5 * Math.Log((1 + x) / (1 - x));

        /// <summary>Basic conic quantities from a state vector.</summary>
        public static ConicInfo Info(Vec3 r, Vec3 v, double mu)
        {
            var ci = new ConicInfo();
            double rm = r.Magnitude;
            ci.H = Vec3.Cross(r, v);
            ci.EVec = Vec3.Cross(v, ci.H) / mu - r / rm;
            ci.E = ci.EVec.Magnitude;
            double energy = v.SqrMagnitude / 2 - mu / rm;
            ci.A = Math.Abs(energy) > 1e-30 ? -mu / (2 * energy) : double.PositiveInfinity;
            ci.P = ci.H.SqrMagnitude / mu;
            ci.Rp = ci.P / (1 + ci.E);
            ci.Ra = ci.E < 1 ? ci.P / (1 - ci.E) : double.PositiveInfinity;
            // true anomaly
            if (ci.E > 1e-10)
            {
                double cosNu = Vec3.Dot(ci.EVec, r) / (ci.E * rm);
                cosNu = Math.Max(-1, Math.Min(1, cosNu));
                double nu = Math.Acos(cosNu);
                if (Vec3.Dot(r, v) < 0) nu = -nu;
                ci.Nu = nu;
            }
            else
            {
                ci.Nu = 0; // circular: periapsis undefined, treat current point as periapsis
            }
            return ci;
        }
    }

    public struct ConicInfo
    {
        public Vec3 H;      // specific angular momentum vector
        public Vec3 EVec;   // eccentricity vector
        public double E;    // eccentricity
        public double A;    // semi-major axis (negative for hyperbola)
        public double P;    // semi-latus rectum
        public double Rp;   // periapsis radius
        public double Ra;   // apoapsis radius (inf if open)
        public double Nu;   // current true anomaly (rad, -pi..pi)
    }

    /// <summary>
    /// Classical orbital elements in the same convention KSP uses (angles stored in radians here).
    /// Position = R3(-LAN) R1(-inc) R3(-argPe) * perifocal.
    /// </summary>
    public sealed class KeplerElements
    {
        public double A, E, Inc, Lan, ArgPe, MeanAnomalyAtEpoch, Epoch, Mu;
        // perifocal basis vectors
        private Vec3 _p, _q;
        private double _n;

        public KeplerElements(double a, double e, double incRad, double lanRad, double argPeRad,
            double meanAnomalyAtEpochRad, double epoch, double mu)
        {
            A = a; E = e; Inc = incRad; Lan = lanRad; ArgPe = argPeRad;
            MeanAnomalyAtEpoch = meanAnomalyAtEpochRad; Epoch = epoch; Mu = mu;
            double cO = Math.Cos(Lan), sO = Math.Sin(Lan);
            double ci = Math.Cos(Inc), si = Math.Sin(Inc);
            double cw = Math.Cos(ArgPe), sw = Math.Sin(ArgPe);
            _p = new Vec3(cO * cw - sO * sw * ci, sO * cw + cO * sw * ci, sw * si);
            _q = new Vec3(-cO * sw - sO * cw * ci, -sO * sw + cO * cw * ci, cw * si);
            _n = Math.Sqrt(mu / Math.Abs(a * a * a));
        }

        public Vec3 PerifocalP => _p;
        public Vec3 PerifocalQ => _q;
        public Vec3 Normal => Vec3.Cross(_p, _q);
        public double MeanMotion => _n;
        public double Period => E < 1 ? Kepler.TwoPi / _n : double.PositiveInfinity;
        public double Periapsis => A * (1 - E);
        public double Apoapsis => E < 1 ? A * (1 + E) : double.PositiveInfinity;

        public double TrueAnomalyAt(double t)
        {
            double M = MeanAnomalyAtEpoch + _n * (t - Epoch);
            if (E < 1)
            {
                double Ea = Kepler.SolveEccentricAnomaly(M, E);
                return 2 * Math.Atan2(Math.Sqrt(1 + E) * Math.Sin(Ea / 2), Math.Sqrt(1 - E) * Math.Cos(Ea / 2));
            }
            double H = Kepler.SolveHyperbolicAnomaly(M, E);
            return 2 * Math.Atan(Math.Sqrt((E + 1) / (E - 1)) * Math.Tanh(H / 2));
        }

        public void StateAt(double t, out Vec3 r, out Vec3 v)
        {
            double nu = TrueAnomalyAt(t);
            double p = A * (1 - E * E);
            double cn = Math.Cos(nu), sn = Math.Sin(nu);
            double rad = p / (1 + E * cn);
            r = _p * (rad * cn) + _q * (rad * sn);
            double k = Math.Sqrt(Mu / p);
            v = _p * (-k * sn) + _q * (k * (E + cn));
        }

        public Vec3 PositionAt(double t)
        {
            StateAt(t, out var r, out _);
            return r;
        }

        /// <summary>Build elements from a state vector at time t (handles circular / equatorial degeneracy).</summary>
        public static KeplerElements FromState(Vec3 r, Vec3 v, double t, double mu)
        {
            var h = Vec3.Cross(r, v);
            double hm = h.Magnitude;
            double inc = Math.Acos(Math.Max(-1, Math.Min(1, h.Z / hm)));
            var nodeVec = Vec3.Cross(Vec3.UnitZ, h);
            double nm = nodeVec.Magnitude;
            double lan = nm > 1e-12 * hm ? Math.Atan2(nodeVec.Y, nodeVec.X) : 0.0;
            var info = Kepler.Info(r, v, mu);
            double e = info.E;
            // reference direction for argument of periapsis: ascending node (or x-axis if equatorial)
            Vec3 nHat = nm > 1e-12 * hm ? nodeVec / nm : new Vec3(Math.Cos(lan), Math.Sin(lan), 0);
            Vec3 hHat = h / hm;
            Vec3 mHat = Vec3.Cross(hHat, nHat);
            double argPe, nu;
            double argLat = Math.Atan2(Vec3.Dot(r, mHat), Vec3.Dot(r, nHat));
            if (e > 1e-11)
            {
                argPe = Math.Atan2(Vec3.Dot(info.EVec, mHat), Vec3.Dot(info.EVec, nHat));
                nu = argLat - argPe;
            }
            else
            {
                argPe = 0; nu = argLat;
            }
            nu = Kepler.WrapPi(nu);
            double a = info.A;
            double M;
            if (e < 1)
            {
                double E = 2.0 * Math.Atan(Math.Sqrt((1 - e) / (1 + e)) * Math.Tan(nu / 2.0));
                M = E - e * Math.Sin(E);
            }
            else
            {
                double H = 2.0 * Kepler.Atanh(Math.Sqrt((e - 1) / (e + 1)) * Math.Tan(nu / 2.0));
                M = e * Math.Sinh(H) - H;
            }
            return new KeplerElements(a, e, inc, lan, argPe, M, t, mu);
        }
    }
}
