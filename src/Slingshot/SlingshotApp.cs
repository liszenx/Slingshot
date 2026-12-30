using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using KSP.UI.Screens;
using Slingshot.Core;
using UnityEngine;

namespace Slingshot
{
    /// <summary>The flight-scene add-on: toolbar button, planner windows, background jobs.</summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public partial class SlingshotApp : MonoBehaviour
    {
        private enum Page { NewMission, Results, Tracker }

        private const int WindowId = 0x5115A7;
        private ApplicationLauncherButton _button;
        private static Texture2D _icon;
        private bool _visible;
        private Page _page = Page.NewMission;
        private Rect _rect = new Rect(220, 110, 470, 100);
        private GUIStyle _bold, _small, _warn, _good, _rowSel;

        private Ephemeris _eph;
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

        // ---------------------------------------------------------------- lifecycle

        public void Start()
        {
            try
            {
                _eph = KspAdapter.BuildEphemeris();
                KspAdapter.LogEphemerisCheck(_eph);
            }
            catch (Exception e)
            {
                Debug.LogError("[Slingshot] Could not read the solar system: " + e);
            }
            RouteSearch.MaxWorkers = Math.Max(1, Environment.ProcessorCount / 2);
            GameEvents.onGUIApplicationLauncherReady.Add(OnLauncherReady);
            GameEvents.onVesselChange.Add(OnVesselChange);
            if (ApplicationLauncher.Ready) OnLauncherReady();
        }

        public void OnDestroy()
        {
            GameEvents.onGUIApplicationLauncherReady.Remove(OnLauncherReady);
            GameEvents.onVesselChange.Remove(OnVesselChange);
            if (_button != null && ApplicationLauncher.Instance != null)
                ApplicationLauncher.Instance.RemoveModApplication(_button);
            _button = null;
            if (_progress != null) _progress.CancelRequested = true;
            _cancelJobs = true;
        }

        private void OnLauncherReady()
        {
            if (_button != null || ApplicationLauncher.Instance == null) return;
            _button = ApplicationLauncher.Instance.AddModApplication(
                () => { _visible = true; ChoosePage(); },
                () => { _visible = false; },
                null, null, null, null,
                ApplicationLauncher.AppScenes.FLIGHT | ApplicationLauncher.AppScenes.MAPVIEW,
                Icon());
        }

        private void OnVesselChange(Vessel v)
        {
            _prediction = null;
            _status = "";
            ChoosePage();
        }

        private void ChoosePage()
        {
            var plan = CurrentPlan;
            if (plan != null) SetPage(Page.Tracker);
            else if (_page == Page.Tracker) SetPage(Page.NewMission);
        }

        private void SetPage(Page p)
        {
            _page = p;
            _rect.height = 100; // let GUILayout shrink the window to fit
            _rect.width = p == Page.Results ? 780 : p == Page.Tracker ? 560 : 470;
        }

        private static Texture2D Icon()
        {
            if (_icon != null) return _icon;
            const int S = 38;
            _icon = new Texture2D(S, S, TextureFormat.ARGB32, false);
            var clear = new Color(0, 0, 0, 0);
            for (int x = 0; x < S; x++) for (int y = 0; y < S; y++) _icon.SetPixel(x, y, clear);
            // planet
            for (int x = 0; x < S; x++) for (int y = 0; y < S; y++)
                if ((x - 19) * (x - 19) + (y - 17) * (y - 17) <= 30) _icon.SetPixel(x, y, new Color(0.55f, 0.8f, 1f));
            // slingshot path: hyperbola-like arc around the planet
            for (double t = -2.2; t <= 2.2; t += 0.01)
            {
                int x = (int)Math.Round(19 + 11 * Math.Sinh(t) / Math.Cosh(t) * 1.4);
                int y = (int)Math.Round(17 + 13 - 9 * Math.Cosh(t) / 1.6);
                for (int dx = 0; dx < 2; dx++) for (int dy = 0; dy < 2; dy++)
                    if (x + dx >= 0 && x + dx < S && y + dy >= 0 && y + dy < S) _icon.SetPixel(x + dx, y + dy, Color.white);
            }
            _icon.Apply();
            return _icon;
        }

        private static Vessel Vessel => FlightGlobals.ActiveVessel;
        private static double Now => Planetarium.GetUniversalTime();

        private MissionPlan CurrentPlan
        {
            get
            {
                var v = Vessel;
                if (v == null || SlingshotScenario.Instance == null) return null;
                return SlingshotScenario.Instance.Plans.TryGetValue(v.persistentId, out var p) ? p : null;
            }
        }

        public void Update()
        {
            if (_eph == null) return;
            UpdateSearch();
            UpdateTracker();
        }

        // ---------------------------------------------------------------- GUI

        public void OnGUI()
        {
            if (!_visible || _eph == null) return;
            GUI.skin = HighLogic.Skin;
            if (_bold == null)
            {
                _bold = new GUIStyle(GUI.skin.label) { fontStyle = FontStyle.Bold };
                _small = new GUIStyle(GUI.skin.label) { fontSize = Math.Max(10, GUI.skin.label.fontSize - 2), wordWrap = true };
                _warn = new GUIStyle(GUI.skin.label) { wordWrap = true };
                _warn.normal.textColor = new Color(1f, 0.75f, 0.3f);
                _good = new GUIStyle(GUI.skin.label) { wordWrap = true };
                _good.normal.textColor = new Color(0.5f, 1f, 0.5f);
                _rowSel = new GUIStyle(GUI.skin.button) { alignment = TextAnchor.MiddleLeft };
            }
            string title = _page == Page.NewMission ? "Slingshot · New mission" : _page == Page.Results ? "Slingshot · Routes" : "Slingshot · Mission";
            _rect = GUILayout.Window(WindowId, _rect, DrawWindow, title, GUILayout.Width(_rect.width));
        }

        private void DrawWindow(int id)
        {
            try
            {
                switch (_page)
                {
                    case Page.NewMission: DrawNewMission(); break;
                    case Page.Results: DrawResults(); break;
                    case Page.Tracker: DrawTracker(); break;
                }
            }
            catch (Exception e)
            {
                GUILayout.Label("Error: " + e.Message, _warn);
                Debug.LogException(e);
            }
            GUI.DragWindow();
        }

        private static double ParseD(string s, double fallback) =>
            double.TryParse(s, NumberStyles.Float, Inv, out var d) && !double.IsNaN(d) ? d : fallback;
    }
}
