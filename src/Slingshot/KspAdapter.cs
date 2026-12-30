using System;
using System.Collections.Generic;
using KSP.Localization;
using Slingshot.Core;
using UnityEngine;

namespace Slingshot
{
    /// <summary>Converts between KSP objects and the Unity-free core model.</summary>
    internal static class KspAdapter
    {
        private const double Deg2Rad = Math.PI / 180.0;

        /// <summary>Node-axis sign convention (radial, normal); verified against KSP the first time a node is placed.</summary>
        private static int _radialSign = 1, _normalSign = 1;
        private static bool _conventionVerified;

        public static KeplerElements Elements(Orbit o) =>
            new KeplerElements(o.semiMajorAxis, o.eccentricity, o.inclination * Deg2Rad, o.LAN * Deg2Rad,
                o.argumentOfPeriapsis * Deg2Rad, o.meanAnomalyAtEpoch, o.epoch, o.referenceBody.gravParameter);

        /// <summary>Snapshot every body's on-rails orbit. Safe to use from worker threads afterwards.</summary>
        public static Ephemeris BuildEphemeris()
        {
            var eph = new Ephemeris();
            var map = new Dictionary<CelestialBody, int>();
            foreach (var cb in FlightGlobals.Bodies)
            {
                string display;
                try { display = cb.displayName.LocalizeRemoveGender(); }
                catch { display = cb.bodyName; }
                var bd = new BodyData
                {
                    Name = cb.bodyName,
                    DisplayName = string.IsNullOrEmpty(display) ? cb.bodyName : display,
                    Mu = cb.gravParameter,
                    Radius = cb.Radius,
                    Soi = cb.sphereOfInfluence,
                    AtmosphereDepth = cb.atmosphere ? cb.atmosphereDepth : 0
                };
                map[cb] = eph.Add(bd);
            }
            foreach (var cb in FlightGlobals.Bodies)
            {
                var bd = eph[map[cb]];
                var parent = cb.referenceBody;
                if (cb.orbit == null || parent == null || parent == cb || !map.ContainsKey(parent))
                {
                    bd.ParentIndex = -1;
                    bd.Soi = double.PositiveInfinity;
                    continue;
                }
                bd.ParentIndex = map[parent];
                bd.Orbit = Elements(cb.orbit);
                if (double.IsNaN(bd.Soi) || bd.Soi <= 0) bd.Soi = Ephemeris.LaplaceSoi(cb.orbit.semiMajorAxis, cb.gravParameter, parent.gravParameter);
            }
            eph.Finish();
            return eph;
        }

        /// <summary>Logs how well our element-based positions match KSP's own (should be ~0).</summary>
        public static void LogEphemerisCheck(Ephemeris eph)
        {
            double ut = Planetarium.GetUniversalTime();
            double worst = 0; string worstName = "";
            foreach (var cb in FlightGlobals.Bodies)
            {
                if (cb.orbit == null || cb.referenceBody == null || cb.referenceBody == cb) continue;
                var b = eph.Find(cb.bodyName);
                if (b?.Orbit == null) continue;
                var mine = b.Orbit.PositionAt(ut);
                var k = cb.orbit.getRelativePositionAtUT(ut);
                double err = (mine - new Vec3(k.x, k.y, k.z)).Magnitude / Math.Max(1, mine.Magnitude);
                if (err > worst) { worst = err; worstName = cb.bodyName; }
            }
            Debug.Log($"[Slingshot] Ephemeris check: {eph.Bodies.Count} bodies, worst relative position error {worst:E2} ({worstName})");
        }

        public static int BodyIndex(Ephemeris eph, CelestialBody cb) => eph.IndexOf(cb.bodyName);

        public static ShipState VesselState(Vessel v, Ephemeris eph, double ut)
        {
            var o = v.orbit;
            Elements(o).StateAt(ut, out var r, out var vel);
            return new ShipState(BodyIndex(eph, o.referenceBody), r, vel, ut);
        }

        /// <summary>The star the vessel's planet orbits, or null if the vessel isn't around a planet.</summary>
        public static CelestialBody StarOf(CelestialBody planet)
        {
            var p = planet?.referenceBody;
            if (p == null || p == planet) return null;
            if (p.isStar || p.orbit == null || p.referenceBody == null || p.referenceBody == p) return p;
            return null;
        }

        // ------------------------------------------------------------------ maneuver nodes

        public static ManeuverNode FindNode(Vessel v, double ut)
        {
            var s = v.patchedConicSolver;
            if (s == null) return null;
            foreach (var n in s.maneuverNodes)
                if (Math.Abs(n.UT - ut) < 1.0) return n;
            return null;
        }

        public static void RemoveNode(Vessel v, double ut)
        {
            var n = FindNode(v, ut);
            if (n != null) v.patchedConicSolver.RemoveManeuverNode(n);
        }

        public static int OtherNodeCount(Vessel v, double ut)
        {
            var s = v.patchedConicSolver;
            if (s == null) return 0;
            int c = 0;
            foreach (var n in s.maneuverNodes) if (Math.Abs(n.UT - ut) >= 1.0) c++;
            return c;
        }

        /// <summary>
        /// Place a node with an inertial Δv vector. Δv is frame-independent (frames only differ by translation),
        /// so we decompose it on KSP's own predicted patch at that time.
        /// </summary>
        public static ManeuverNode PlaceNode(Vessel v, double ut, Vec3 dv, out string warning)
        {
            warning = null;
            var solver = v.patchedConicSolver;
            if (solver == null) throw new InvalidOperationException("Maneuver nodes are not available (upgrade the Tracking Station / Mission Control).");
            EnsurePatchLimit(solver, 6);

            RemoveNode(v, ut);
            var node = solver.AddManeuverNode(ut);
            var patch = node.patch ?? v.orbit;
            Elements(patch).StateAt(ut, out var r, out var vel);
            var pro = vel.Normalized;
            var nrm = Vec3.Cross(r, vel).Normalized;
            var rad = Vec3.Cross(pro, nrm);
            double lr = Vec3.Dot(dv, rad), ln = Vec3.Dot(dv, nrm), lp = Vec3.Dot(dv, pro);

            Apply(node, solver, ut, lr * _radialSign, ln * _normalSign, lp);
            if (!_conventionVerified && node.nextPatch != null && dv.Magnitude > 1)
            {
                double best = Error(node, ut, vel + dv); int bestR = _radialSign, bestN = _normalSign;
                foreach (var (sr, sn) in new[] { (1, 1), (1, -1), (-1, 1), (-1, -1) })
                {
                    if (sr == _radialSign && sn == _normalSign) continue;
                    Apply(node, solver, ut, lr * sr, ln * sn, lp);
                    double e = Error(node, ut, vel + dv);
                    if (e < best) { best = e; bestR = sr; bestN = sn; }
                }
                _radialSign = bestR; _normalSign = bestN;
                Apply(node, solver, ut, lr * _radialSign, ln * _normalSign, lp);
                _conventionVerified = best < 0.02 * dv.Magnitude + 0.5;
                Debug.Log($"[Slingshot] Node axis convention radial {_radialSign} normal {_normalSign}, residual {best:F3} m/s (verified {_conventionVerified})");
                if (!_conventionVerified) warning = $"Node check residual {best:F1} m/s: please compare the node with the planned Δv.";
            }
            return node;
        }

        private static readonly System.Reflection.FieldInfo PatchLimitField =
            typeof(PatchedConicSolver).GetField("patchLimit", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public);

        /// <summary>Show enough conic patches for the flyby chain to be visible in map view.</summary>
        public static void EnsurePatchLimit(PatchedConicSolver solver, int limit)
        {
            try
            {
                if (PatchLimitField != null && (int)PatchLimitField.GetValue(solver) < limit) PatchLimitField.SetValue(solver, limit);
                if (solver.maxTotalPatches < limit * 2) solver.maxTotalPatches = limit * 2;
            }
            catch { /* not critical */ }
        }

        private static void Apply(ManeuverNode node, PatchedConicSolver solver, double ut, double radial, double normal, double prograde)
        {
            var dvLocal = new Vector3d(radial, normal, prograde);
            node.DeltaV = dvLocal;
            try { node.OnGizmoUpdated(dvLocal, ut); } catch { /* gizmo not attached: fine */ }
            solver.UpdateFlightPlan();
        }

        private static double Error(ManeuverNode node, double ut, Vec3 wantedVel)
        {
            if (node.nextPatch == null) return double.MaxValue;
            Elements(node.nextPatch).StateAt(ut, out _, out var v2);
            return (v2 - wantedVel).Magnitude;
        }

        // ------------------------------------------------------------------ formatting

        public static string Date(double ut) => KSPUtil.PrintDate(ut, true, false);

        public static string Duration(double s)
        {
            if (double.IsNaN(s) || double.IsInfinity(s)) return "—";
            bool neg = s < 0; s = Math.Abs(s);
            string r;
            if (s >= Units.Year) r = $"{Math.Floor(s / Units.Year)}y {Math.Floor(s % Units.Year / Units.Day)}d";
            else if (s >= Units.Day) r = $"{Math.Floor(s / Units.Day)}d {Math.Floor(s % Units.Day / 3600)}h";
            else if (s >= 3600) r = $"{Math.Floor(s / 3600)}h {Math.Floor(s % 3600 / 60)}m";
            else r = $"{Math.Floor(s / 60)}m {Math.Floor(s % 60)}s";
            return neg ? "-" + r : r;
        }

        public static string Km(double m) => double.IsInfinity(m) || double.IsNaN(m) ? "—" : (m / 1000).ToString("N0") + " km";
        public static string Ms(double v) => v.ToString("N0") + " m/s";
    }
}
