using System;

namespace Slingshot.Core
{
    public struct FlybyResult
    {
        public double Rp;          // periapsis radius required (m)
        public double DeltaV;      // powered periapsis burn (m/s), 0 for a pure gravity assist
        public double TurnAngle;   // rad
        public bool Feasible;      // rp >= rMin
        public double Penalty;     // extra cost (m/s) when infeasible
        public Vec3 PlaneNormal;   // unit normal of the flyby hyperbola (direction of h)
    }

    /// <summary>Patched-conic gravity-assist models and B-plane helpers.</summary>
    public static class Flyby
    {
        /// <summary>
        /// Powered flyby: find the periapsis radius rp such that the incoming hyperbola (|vIn|) and the
        /// outgoing hyperbola (|vOut|), joined at a common periapsis, turn vIn into vOut. The burn at
        /// periapsis is |sqrt(vOut²+2mu/rp) - sqrt(vIn²+2mu/rp)|.
        /// </summary>
        public static FlybyResult Powered(Vec3 vInfIn, Vec3 vInfOut, double mu, double rMin)
        {
            var res = new FlybyResult();
            double vi = vInfIn.Magnitude, vo = vInfOut.Magnitude;
            double delta = Vec3.Angle(vInfIn, vInfOut);
            res.TurnAngle = delta;
            var n = Vec3.Cross(vInfIn, vInfOut);
            res.PlaneNormal = n.Magnitude > 1e-12 ? n.Normalized : Vec3.UnitZ;

            if (vi < 1e-6 || vo < 1e-6)
            {
                res.Rp = rMin; res.DeltaV = Math.Abs(vo - vi); res.Feasible = true; return res;
            }

            // turn(rp) = asin(1/eIn) + asin(1/eOut), decreasing in rp
            double Turn(double rp) =>
                Math.Asin(1.0 / (1.0 + rp * vi * vi / mu)) + Math.Asin(1.0 / (1.0 + rp * vo * vo / mu));

            double maxTurn = Turn(rMin);
            double rpSol;
            if (delta > maxTurn)
            {
                // Can't turn enough above the safe altitude: solve anyway (rp below rMin) for a penalty.
                rpSol = SolveRp(delta, vi, vo, mu, 1.0, rMin, Turn);
                res.Feasible = false;
                double deficit = delta - maxTurn;
                // Rotating the v-infinity vector by the missing angle with an impulsive burn at SOI.
                res.Penalty = 2.0 * Math.Min(vi, vo) * Math.Sin(deficit / 2.0) + 1000.0 * deficit;
            }
            else
            {
                if (delta < 1e-12) rpSol = 1e30;
                else rpSol = SolveRp(delta, vi, vo, mu, rMin, 1e30, Turn);
                res.Feasible = true;
            }

            res.Rp = rpSol;
            double rpForDv = Math.Max(rpSol, 1.0);
            res.DeltaV = Math.Abs(Math.Sqrt(vo * vo + 2 * mu / rpForDv) - Math.Sqrt(vi * vi + 2 * mu / rpForDv));
            if (rpSol >= 1e29) res.DeltaV = Math.Abs(vo - vi);
            return res;
        }

        private static double SolveRp(double delta, double vi, double vo, double mu, double lo, double hi, Func<double, double> turn)
        {
            // bisection in log space (turn is monotonic decreasing in rp)
            double a = Math.Log(lo), b = Math.Log(hi);
            for (int i = 0; i < 200; i++)
            {
                double m = 0.5 * (a + b);
                double t = turn(Math.Exp(m));
                if (t > delta) a = m; else b = m;
                if (b - a < 1e-12) break;
            }
            return Math.Exp(0.5 * (a + b));
        }

        /// <summary>Impact parameter |B| for a hyperbola with periapsis rp and hyperbolic excess speed vInf.</summary>
        public static double BFromRp(double rp, double vInf, double mu) => rp * Math.Sqrt(1.0 + 2.0 * mu / (rp * vInf * vInf));

        /// <summary>Periapsis radius from impact parameter.</summary>
        public static double RpFromB(double b, double vInf, double mu)
        {
            double k = mu / (vInf * vInf);
            return -k + Math.Sqrt(k * k + b * b);
        }

        /// <summary>B-plane basis for incoming asymptote direction S: T = S×K (normalized), R = S×T.</summary>
        public static void BPlaneFrame(Vec3 sHat, out Vec3 tHat, out Vec3 rHat)
        {
            var t = Vec3.Cross(sHat, Vec3.UnitZ);
            if (t.Magnitude < 1e-9) t = Vec3.Cross(sHat, Vec3.UnitX);
            tHat = t.Normalized;
            rHat = Vec3.Cross(sHat, tHat);
        }

        /// <summary>
        /// The B vector that produces a hyperbola with periapsis rp, incoming excess velocity vInfIn and
        /// angular momentum along hHat (hHat must be perpendicular to vInfIn).
        /// </summary>
        public static Vec3 AimB(Vec3 vInfIn, Vec3 hHat, double rp, double mu)
        {
            var s = vInfIn.Normalized;
            // remove any component of h along s
            var hp = (hHat - s * Vec3.Dot(hHat, s)).Normalized;
            var dir = Vec3.Cross(s, hp); // B direction: h ∝ B × S  =>  B ∝ S × h
            return dir * BFromRp(rp, vInfIn.Magnitude, mu);
        }

        /// <summary>Preferred capture plane: as close as possible to prograde equatorial (h along +Z).</summary>
        public static Vec3 PreferredCaptureNormal(Vec3 vInfIn)
        {
            var s = vInfIn.Normalized;
            var kPerp = Vec3.UnitZ - s * Vec3.Dot(Vec3.UnitZ, s);
            if (kPerp.Magnitude < 1e-6) kPerp = Vec3.UnitX - s * Vec3.Dot(Vec3.UnitX, s);
            return kPerp.Normalized;
        }

        /// <summary>
        /// B-plane quantities of a planetocentric hyperbolic state (r, v). Returns false if not hyperbolic.
        /// </summary>
        public static bool BPlaneOf(Vec3 r, Vec3 v, double mu, out Vec3 sHat, out Vec3 b, out double vInf)
        {
            var info = Kepler.Info(r, v, mu);
            sHat = Vec3.Zero; b = Vec3.Zero; vInf = 0;
            if (info.E <= 1.0) return false;
            double e = info.E;
            vInf = Math.Sqrt(Math.Max(0, v.SqrMagnitude - 2 * mu / r.Magnitude));
            var eHat = info.EVec / e;
            var hHat = info.H.Normalized;
            var pHat = Vec3.Cross(hHat, eHat);
            sHat = eHat * (1.0 / e) + pHat * Math.Sqrt(1.0 - 1.0 / (e * e));
            double bMag = info.H.Magnitude / vInf;
            b = Vec3.Cross(sHat, hHat).Normalized * bMag;
            return true;
        }
    }
}
