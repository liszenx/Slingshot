using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using Slingshot.Core;
using CoreTrajectory = Slingshot.Core.Trajectory;
using UnityEngine;

namespace Slingshot
{
    /// <summary>New-mission form and the route results list.</summary>
    public partial class SlingshotApp
    {
        // inputs
        private int _targetSel = -1;
        private bool _capture = true;
        private string _pe = "500", _ap = "500", _delayDays = "0", _spanYears = "3", _maxTripYears = "12", _margin = "100";
        private int _maxFlybys = 2;
        private float _timeWeight = 0.3f;
        private bool _usePlane = true;
        private bool _useMoons = true;

        // search state
        private Thread _searchThread;
        private SearchProgress _progress;
        private volatile SearchResult _pendingResult;
        private SearchResult _result;
        private SearchRequest _lastReq;
        private int _routeSel = -1;
        private Vector2 _routeScroll;
        private string _searchError = "";

        private const double MinFlybyMu = 1e13;      // big enough to bend a trajectory usefully (Mercury and up)
        private const double MaxPlanetSma = 1e13;    // ~67 AU: ignore far-away bodies (other star systems)

        private CelestialBody Origin => Vessel?.mainBody;

        private List<CelestialBody> Planets()
        {
            var star = KspAdapter.StarOf(Origin);
            if (star == null) return new List<CelestialBody>();
            return FlightGlobals.Bodies
                .Where(b => b.referenceBody == star && b != star && b.orbit != null && b.orbit.semiMajorAxis < MaxPlanetSma && b.orbit.eccentricity < 1)
                .OrderBy(b => b.orbit.semiMajorAxis)
                .ToList();
        }

        private bool InParkingOrbit(out string why)
        {
            var v = Vessel;
            why = null;
            if (v == null) { why = "No active vessel."; return false; }
            var o = v.orbit;
            if (v.Landed || v.Splashed || v.situation == global::Vessel.Situations.PRELAUNCH)
            {
                why = "On the ground: routes are planned for a 200 km circular parking orbit.";
                return false;
            }
            if (o.eccentricity >= 1) { why = "Already escaping; a new route search assumes a parking orbit."; return false; }
            double atm = v.mainBody.atmosphere ? v.mainBody.atmosphereDepth : 0;
            if (o.PeA < atm) { why = "Periapsis is inside the atmosphere: get to a stable parking orbit first."; return false; }
            return true;
        }

        private void DrawNewMission()
        {
            var v = Vessel;
            var origin = Origin;
            var star = KspAdapter.StarOf(origin);
            GUILayout.Label(v != null ? v.vesselName : "(no vessel)", _bold);
            if (star == null)
            {
                GUILayout.Label($"Slingshot plans from orbit around a planet. {origin?.displayName} doesn't orbit a star; move to orbit around a planet first.", _warn);
                return;
            }
            bool parked = InParkingOrbit(out var why);
            if (parked)
            {
                var o = v.orbit;
                GUILayout.Label($"Parking orbit around {origin.bodyName}: {KspAdapter.Km(o.PeA)} × {KspAdapter.Km(o.ApA)}, inclination {o.inclination:F1}°", _small);
            }
            else GUILayout.Label(why, _warn);

            if (CurrentPlan != null && GUILayout.Button("← Back to current mission")) { SetPage(Page.Tracker); return; }

            // ---- destination
            var planets = Planets().Where(b => b != origin).ToList();
            GUILayout.Space(4);
            GUILayout.Label("Where to?", _bold);
            var names = planets.Select(b => b.bodyName).ToArray();
            if (names.Length == 0) { GUILayout.Label("No other planets found."); return; }
            _targetSel = GUILayout.SelectionGrid(Mathf.Clamp(_targetSel, -1, names.Length - 1), names, 4);

            GUILayout.Label("At the destination:");
            _capture = GUILayout.Toolbar(_capture ? 0 : 1, new[] { "Capture into orbit", "Fly past" }) == 0;

            GUILayout.BeginHorizontal();
            GUILayout.Label(_capture ? "Periapsis altitude (km)" : "Closest approach (km)", GUILayout.Width(170));
            _pe = GUILayout.TextField(_pe, GUILayout.Width(90));
            if (_capture)
            {
                GUILayout.Label("  Apoapsis (km)", GUILayout.Width(100));
                _ap = GUILayout.TextField(_ap, GUILayout.Width(90));
            }
            GUILayout.EndHorizontal();
            if (_capture)
            {
                if (GUILayout.Button((_useMoons ? "[x] " : "[ ] ") + "Fly past a moon on the way in to shrink the capture burn", _rowSel))
                    _useMoons = !_useMoons;
            }

            // ---- window
            GUILayout.Space(4);
            GUILayout.Label("When", _bold);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Leave no earlier than (days from now)", GUILayout.Width(250));
            _delayDays = GUILayout.TextField(_delayDays, GUILayout.Width(70));
            GUILayout.EndHorizontal();
            double earliest = Now + Math.Max(ParseD(_delayDays, 0) * Units.Day, 3600);
            GUILayout.Label("  → " + KspAdapter.Date(earliest), _small);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Search launch dates over (years)", GUILayout.Width(250));
            _spanYears = GUILayout.TextField(_spanYears, GUILayout.Width(70));
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            GUILayout.Label("Longest acceptable trip (years)", GUILayout.Width(250));
            _maxTripYears = GUILayout.TextField(_maxTripYears, GUILayout.Width(70));
            GUILayout.EndHorizontal();

            // ---- route options
            GUILayout.Space(4);
            GUILayout.Label("Route", _bold);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Max gravity assists", GUILayout.Width(170));
            _maxFlybys = GUILayout.SelectionGrid(_maxFlybys, new[] { "0", "1", "2", "3" }, 4);
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            GUILayout.Label("Fuel", GUILayout.Width(40));
            _timeWeight = GUILayout.HorizontalSlider(_timeWeight, 0f, 1f);
            GUILayout.Label("Time", GUILayout.Width(40));
            GUILayout.EndHorizontal();
            double perYear = 2500.0 * _timeWeight * _timeWeight;
            GUILayout.Label(_timeWeight < 0.05 ? "Cheapest possible, however long it takes." :
                $"One year shorter is worth {perYear:N0} m/s of Δv.", _small);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Flyby safety margin above atmosphere (km)", GUILayout.Width(300));
            _margin = GUILayout.TextField(_margin, GUILayout.Width(70));
            GUILayout.EndHorizontal();
            GUI.enabled = parked;
            if (GUILayout.Button(((_usePlane && parked) ? "[x] " : "[ ] ") + "Depart from my current orbit plane (untick if you'll relaunch into a better plane)", _rowSel))
                _usePlane = !_usePlane;
            if (!parked) _usePlane = false;
            GUI.enabled = true;

            GUILayout.Space(6);
            bool running = _searchThread != null && _searchThread.IsAlive;
            if (!running)
            {
                GUI.enabled = _targetSel >= 0;
                if (GUILayout.Button(_targetSel >= 0 ? $"Find routes to {names[_targetSel]}" : "Pick a destination")) StartSearch(planets[_targetSel], planets, parked);
                GUI.enabled = true;
                if (_result != null && GUILayout.Button("Show last results")) SetPage(Page.Results);
            }
            else
            {
                GUILayout.Label($"{_progress.Phase}… {_progress.Fraction * 100:F0}%");
                if (GUILayout.Button("Cancel")) _progress.CancelRequested = true;
            }
            if (!string.IsNullOrEmpty(_searchError)) GUILayout.Label(_searchError, _warn);
        }

        private void StartSearch(CelestialBody target, List<CelestialBody> planets, bool parked)
        {
            var v = Vessel;
            var origin = Origin;
            var req = new SearchRequest
            {
                Origin = KspAdapter.BodyIndex(_eph, origin),
                Target = KspAdapter.BodyIndex(_eph, target),
                Mode = _capture ? ArrivalMode.Capture : ArrivalMode.Flyby,
                CapturePeriapsisAlt = Math.Max(0, ParseD(_pe, 500)) * 1000,
                CaptureApoapsisAlt = Math.Max(0, ParseD(_ap, 500)) * 1000,
                EarliestDeparture = Now + Math.Max(ParseD(_delayDays, 0) * Units.Day, 3600),
                DepartureSpan = Math.Max(0.1, ParseD(_spanYears, 3)) * Units.Year,
                MaxTripTime = Math.Max(0.1, ParseD(_maxTripYears, 12)) * Units.Year,
                MaxFlybys = _maxFlybys,
                TimeWeight = _timeWeight,
                FlybyMargin = Math.Max(0, ParseD(_margin, 100)) * 1000,
                UseMoonAssist = _capture && _useMoons,
                Seed = Environment.TickCount
            };
            if (parked)
            {
                req.ParkingRadius = v.orbit.semiMajorAxis;
                req.UseParkingPlane = _usePlane;
                req.ParkingNormal = KspAdapter.Elements(v.orbit).Normal;
            }
            else
            {
                req.ParkingRadius = origin.Radius + (origin.atmosphere ? origin.atmosphereDepth : 0) + 200e3;
                req.UseParkingPlane = false;
            }
            if (req.CaptureApoapsisAlt < req.CapturePeriapsisAlt) req.CaptureApoapsisAlt = req.CapturePeriapsisAlt;
            foreach (var p in planets.Concat(new[] { origin }).Distinct())
                if (p.gravParameter >= MinFlybyMu) req.FlybyCandidates.Add(KspAdapter.BodyIndex(_eph, p));

            _lastReq = req;
            _progress = new SearchProgress();
            _pendingResult = null;
            _searchError = "";
            var eph = _eph;
            var progress = _progress;
            _searchThread = new Thread(() =>
            {
                var res = RouteSearch.Run(eph, req, progress);
                _pendingResult = res;
            }) { IsBackground = true, Priority = System.Threading.ThreadPriority.BelowNormal, Name = "Slingshot route search" };
            _searchThread.Start();
            Debug.Log($"[Slingshot] Searching routes {origin.bodyName} → {target.bodyName}, {req.FlybyCandidates.Count} flyby candidates, up to {req.MaxFlybys} assists");
        }

        private void UpdateSearch()
        {
            var r = _pendingResult;
            if (r == null) return;
            _pendingResult = null;
            if (r.Error != null)
            {
                _searchError = r.Error;
                Debug.Log("[Slingshot] Search ended: " + r.Error);
                return;
            }
            _result = r;
            _routeSel = r.Routes.IndexOf(r.Balanced);
            Debug.Log($"[Slingshot] Search done: {r.Routes.Count} routes from {r.SequencesTried} sequences");
            if (_visible) SetPage(Page.Results);
        }

        private void DrawResults()
        {
            var r = _result;
            if (r == null) { SetPage(Page.NewMission); return; }
            GUILayout.Label($"{r.Routes.Count} routes (searched {r.SequencesTried} planet sequences). Click one for details.", _small);

            GUILayout.BeginHorizontal();
            GUILayout.Label("", _bold, GUILayout.Width(110));
            GUILayout.Label("Route", _bold, GUILayout.Width(250));
            GUILayout.Label("Depart", _bold, GUILayout.Width(140));
            GUILayout.Label("Total Δv", _bold, GUILayout.Width(90));
            GUILayout.Label("Trip", _bold, GUILayout.Width(80));
            GUILayout.EndHorizontal();

            _routeScroll = GUILayout.BeginScrollView(_routeScroll, GUILayout.Height(260));
            for (int i = 0; i < r.Routes.Count; i++)
            {
                var t = r.Routes[i];
                GUILayout.BeginHorizontal();
                bool sel = i == _routeSel;
                if (GUILayout.Toggle(sel, t.Tag.Trim(), _rowSel, GUILayout.Width(110)) && !sel) _routeSel = i;
                GUILayout.Label(t.RouteString(_eph), GUILayout.Width(250));
                GUILayout.Label(KspAdapter.Date(t.DepartureTime), GUILayout.Width(140));
                GUILayout.Label(KspAdapter.Ms(t.TotalDv), GUILayout.Width(90));
                GUILayout.Label(KspAdapter.Duration(t.Tof), GUILayout.Width(80));
                GUILayout.EndHorizontal();
            }
            GUILayout.EndScrollView();

            if (_routeSel >= 0 && _routeSel < r.Routes.Count)
            {
                var t = r.Routes[_routeSel];
                GUILayout.Space(4);
                GUILayout.Label(t.RouteString(_eph), _bold);
                GUILayout.Label($"Departure burn {KspAdapter.Ms(t.DepartureDv)} · powered flybys {KspAdapter.Ms(t.FlybyDvTotal)} · arrival {KspAdapter.Ms(t.ArrivalDv)} · total {KspAdapter.Ms(t.TotalDv)}");
                GUILayout.Label($"Leaves {KspAdapter.Date(t.DepartureTime)} with v∞ {t.VInfOut[0].Magnitude / 1000:F2} km/s (C3 {t.C3 / 1e6:F1} km²/s²), asymptote declination {t.DepartureDeclination * 180 / Math.PI:F1}°", _small);
                for (int k = 1; k < t.Sequence.Length; k++)
                {
                    var b = _eph[t.Sequence[k]];
                    bool last = k == t.Sequence.Length - 1;
                    string what = last ? (_lastReq != null && _lastReq.Mode == ArrivalMode.Capture
                            ? (t.MoonAssist >= 0 ? $"fly past {_eph[t.MoonAssist]} first, then capture" : "capture") : "fly past") :
                        $"flyby at {KspAdapter.Km(t.FlybyRp[k] - b.Radius)} altitude" + (t.FlybyDv[k] > 5 ? $", burn {KspAdapter.Ms(t.FlybyDv[k])} at periapsis" : "");
                    GUILayout.Label($"  {KspAdapter.Date(t.Times[k])}  {b}: {what} (arrive at {t.VInfIn[k].Magnitude / 1000:F2} km/s)", _small);
                }
                if (t.MoonAssist >= 0)
                    GUILayout.Label($"{_eph[t.MoonAssist]} flyby cuts the capture burn from about {KspAdapter.Ms(t.ArrivalDvDirect)} to {KspAdapter.Ms(t.ArrivalDv)}. The exact flyby is lined up by the course corrections on the way.", _good);
                if (_lastReq != null && _lastReq.UseParkingPlane && t.DepartureOutOfPlane > 5 * Math.PI / 180)
                    GUILayout.Label($"Your orbit plane is {t.DepartureOutOfPlane * 180 / Math.PI:F0}° off the departure direction; this costs extra Δv (included above). Launching into a better plane would save fuel.", _warn);
            }

            GUILayout.Space(6);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("← Change search")) SetPage(Page.NewMission);
            GUI.enabled = _routeSel >= 0 && Vessel != null;
            if (GUILayout.Button("Fly this route")) AcceptRoute(r.Routes[_routeSel]);
            GUI.enabled = true;
            GUILayout.EndHorizontal();
        }

        private void AcceptRoute(CoreTrajectory t)
        {
            var v = Vessel;
            if (v == null || SlingshotScenario.Instance == null) return;
            var plan = MissionPlan.FromTrajectory(_eph, t, _lastReq, v.persistentId, v.vesselName);
            SlingshotScenario.Instance.Plans[v.persistentId] = plan;
            _prediction = null;
            _status = "Mission created. First step: the departure burn.";
            SetPage(Page.Tracker);
            Debug.Log($"[Slingshot] Mission {plan.Route} accepted for {v.vesselName}: {plan.Steps.Count} steps");
        }
    }
}
