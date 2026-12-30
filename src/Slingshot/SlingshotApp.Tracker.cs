using System;
using System.Linq;
using System.Threading.Tasks;
using Slingshot.Core;
using UnityEngine;

namespace Slingshot
{
    /// <summary>Mission tracker: step list, node planning, MechJeb execution, live course prediction.</summary>
    public partial class SlingshotApp
    {
        private volatile bool _cancelJobs;
        private Task<BurnSolution> _planJob;
        private MissionStep _planStep;
        private Task<MissionGuidance.StepPrediction> _predictJob;
        private MissionGuidance.StepPrediction _prediction;
        private MissionStep _predictionStep, _predictJobStep;
        private bool _wasAtMoon;
        private float _nextPredict;
        private string _status = "";
        private MissionStep _executingStep;
        private bool _sawExecuting;
        private Vector2 _stepScroll;
        private bool _confirmAbandon;
        private BurnSolution _lastSolution;

        // ---------------------------------------------------------------- background updates

        private void UpdateTracker()
        {
            var plan = CurrentPlan;
            var v = Vessel;
            if (plan == null || v == null) return;
            double now = Now;

            // finished node-planning job
            if (_planJob != null && _planJob.IsCompleted)
            {
                var step = _planStep;
                if (_planJob.IsFaulted)
                {
                    _status = "Planning failed: " + _planJob.Exception?.GetBaseException().Message;
                    Debug.LogException(_planJob.Exception);
                }
                else ApplySolution(plan, step, _planJob.Result);
                _planJob = null; _planStep = null;
            }

            // MechJeb execution tracking
            if (_executingStep != null)
            {
                bool running = MechJebBridge.IsExecuting(v);
                if (running) _sawExecuting = true;
                bool nodeGone = KspAdapter.FindNode(v, _executingStep.NodeUT) == null;
                if (!running && nodeGone && (_sawExecuting || now > _executingStep.NodeUT))
                {
                    _executingStep.Status = StepStatus.Done;
                    _status = $"Burn complete: {_executingStep.Title(plan)}. Check the next step.";
                    _executingStep = null;
                    _prediction = null;
                    _nextPredict = 0;
                }
                else if (!running && _sawExecuting && !nodeGone)
                {
                    _status = "MechJeb stopped before the node was finished. Re-plan the step or finish it manually.";
                    _executingStep = null;
                }
            }

            // keep statuses honest
            foreach (var s in plan.Steps)
            {
                if (s.Status == StepStatus.NodePlanned && s != _executingStep && KspAdapter.FindNode(v, s.NodeUT) == null)
                {
                    // node vanished: executed by hand (time passed) or deleted (still in the future)
                    s.Status = now > s.NodeUT ? StepStatus.Done : StepStatus.Pending;
                }
                if (!s.IsBurn && s.IsOpen && now > s.UT + 2 * Units.Day) s.Status = StepStatus.Done;
            }

            // moon flyby: done once the ship has been inside the moon's sphere of influence and left it
            if (plan.HasMoon)
            {
                bool atMoon = v.mainBody != null && v.mainBody.bodyName == plan.MoonName;
                if (_wasAtMoon && !atMoon)
                    foreach (var s in plan.Steps)
                        if (s.Kind == StepKind.MoonFlyby && s.IsOpen) { s.Status = StepStatus.Done; _prediction = null; _status = $"{plan.MoonName} flyby done. Plan the capture burn."; }
                _wasAtMoon = atMoon;
                // e.g. the game was reloaded after the flyby: past its time and back around the planet
                if (!atMoon && v.mainBody != null && v.mainBody.bodyName == plan.Target)
                    foreach (var s in plan.Steps)
                        if (s.Kind == StepKind.MoonFlyby && s.IsOpen && now > s.UT + 3600) s.Status = StepStatus.Done;
            }

            // live course prediction (every 2 s of real time while the tracker is open)
            if (_predictJob != null && _predictJob.IsCompleted)
            {
                if (!_predictJob.IsFaulted && _predictJob.Result != null)
                {
                    _prediction = _predictJob.Result;
                    _predictionStep = _predictJobStep;
                    // the arrival date is free, so keep passive moon/capture step times in step with the prediction
                    var pe = _prediction.Enc;
                    if (_predictionStep != null && pe != null && pe.Entered && !_predictionStep.IsBurn && _predictionStep.Kind == StepKind.MoonFlyby)
                        _predictionStep.UT = pe.TPeriapsis;
                    if (_predictionStep != null && _predictionStep.Kind == StepKind.Capture && pe != null && pe.Entered && _predictionStep.Status == StepStatus.Pending)
                        _predictionStep.UT = pe.TPeriapsis;
                }
                _predictJob = null;
            }
            var next = plan.NextStep;
            if (_visible && _page == Page.Tracker && _predictJob == null && next != null && next.Kind != StepKind.Departure && Time.realtimeSinceStartup > _nextPredict)
            {
                _nextPredict = Time.realtimeSinceStartup + 2f;
                var ship = KspAdapter.VesselState(v, _eph, now);
                var eph = _eph;
                _predictJobStep = next;
                _predictJob = Task.Run(() => new MissionGuidance(eph, plan).PredictStep(next, ship));
            }
        }

        private void PlanNode(MissionPlan plan, MissionStep step)
        {
            var v = Vessel;
            if (v == null || _planJob != null) return;
            if (v.patchedConicSolver == null) { _status = "Maneuver nodes aren't available yet (upgrade Tracking Station / Mission Control)."; return; }
            double now = Now;
            var ship = KspAdapter.VesselState(v, _eph, now);
            double earliest = now + 180;
            var eph = _eph;
            _planStep = step;
            _status = "Computing burn…";
            _cancelJobs = false;
            _planJob = Task.Run(() => new MissionGuidance(eph, plan).PlanStep(step, ship, earliest, () => _cancelJobs));
        }

        private void ApplySolution(MissionPlan plan, MissionStep step, BurnSolution sol)
        {
            _lastSolution = sol;
            var v = Vessel;
            if (double.IsNaN(sol.UT)) { _status = sol.Message; return; }
            if (v == null) return;
            if (sol.DeltaV.Magnitude < 0.05) { _status = sol.Message + " (no node placed)"; return; }
            if (sol.UT < Now + 30) { _status = "The burn time already passed while computing; try again."; return; }
            if (step.NodeUT > 0) KspAdapter.RemoveNode(v, step.NodeUT);
            KspAdapter.PlaceNode(v, sol.UT, sol.DeltaV, out var warning);
            step.NodeUT = sol.UT;
            step.LastDv = sol.DeltaV.Magnitude;
            step.Status = StepStatus.NodePlanned;

            var tgt = _eph[sol.AimBody >= 0 && sol.AimBody < _eph.Bodies.Count ? sol.AimBody : 0];
            string pred = "";
            if (sol.Predicted != null && sol.Predicted.Entered)
                pred = $" Predicted {tgt} periapsis {KspAdapter.Km(sol.Predicted.PeriapsisRadius - tgt.Radius)} altitude.";
            if (sol.Intermediate != null && sol.Intermediate.Entered)
            {
                var mid = _eph[sol.Intermediate.PeriapsisState.Body];
                pred += $" Passes {mid} at {KspAdapter.Km(sol.Intermediate.PeriapsisRadius - mid.Radius)}.";
            }
            _status = $"Node placed: {KspAdapter.Ms(sol.DeltaV.Magnitude)} at {KspAdapter.Date(sol.UT)} ({sol.Message}).{pred}";
            if (!sol.Converged) _status += " The aim isn't perfect yet; a later correction will clean it up.";
            if (warning != null) _status += " " + warning;
            int others = KspAdapter.OtherNodeCount(v, sol.UT);
            if (others > 0) _status += $" Note: {others} other node(s) exist; MechJeb executes the earliest first.";
            Debug.Log($"[Slingshot] {step.Title(plan)}: dv {sol.DeltaV.Magnitude:F2} m/s at UT {sol.UT:F0}, {sol.Message}, miss {sol.MissDistance:F0} m");
        }

        private void Execute(MissionPlan plan, MissionStep step)
        {
            var v = Vessel;
            if (KspAdapter.FindNode(v, step.NodeUT) == null) { _status = "The node is gone; plan it again."; step.Status = StepStatus.Pending; return; }
            if (MechJebBridge.ExecuteNextNode(v, this, out var err))
            {
                _executingStep = step;
                _sawExecuting = false;
                _status = "MechJeb is executing the burn (it will warp, turn, burn and stop).";
            }
            else _status = err;
        }

        // ---------------------------------------------------------------- drawing

        private void DrawTracker()
        {
            var plan = CurrentPlan;
            var v = Vessel;
            if (plan == null || v == null) { SetPage(Page.NewMission); return; }
            double now = Now;

            GUILayout.Label($"{plan.Route}  ({(plan.Mode == ArrivalMode.Capture ? "capture" : "flyby")})", _bold);
            GUILayout.Label($"Planned Δv {KspAdapter.Ms(plan.TotalDv)} (departure {KspAdapter.Ms(plan.DepartureDv)}, flybys {KspAdapter.Ms(plan.FlybyDvTotal)}, arrival {KspAdapter.Ms(plan.ArrivalDv)}) · trip {KspAdapter.Duration(plan.Tof)}", _small);
            if (plan.HasMoon)
                GUILayout.Label($"{plan.MoonName} flyby before capture: saves about {KspAdapter.Ms(plan.ArrivalDvDirect - plan.ArrivalDv)}", _small);

            var step = plan.NextStep;
            GUILayout.Space(4);
            if (step == null)
            {
                GUILayout.Label("Mission complete!", _good);
            }
            else
            {
                GUILayout.Label("Next: " + step.Title(plan), _bold);
                double when = step.Status == StepStatus.NodePlanned ? step.NodeUT : step.UT;
                string late = when < now && step.IsBurn ? " (overdue: it will be planned for as soon as possible)" : "";
                GUILayout.Label($"{KspAdapter.Date(when)} · in {KspAdapter.Duration(when - now)}{late}", _small);
                if (step.LastDv > 0) GUILayout.Label($"Last computed burn: {KspAdapter.Ms(step.LastDv)}", _small);

                DrawPrediction(plan, step);

                GUILayout.BeginHorizontal();
                bool busy = _planJob != null;
                GUI.enabled = step.IsBurn && !busy;
                if (GUILayout.Button(busy ? "Computing…" : step.Status == StepStatus.NodePlanned ? "Re-plan node" : "Plan node")) PlanNode(plan, step);
                GUI.enabled = step.Status == StepStatus.NodePlanned && _executingStep == null;
                if (GUILayout.Button("Execute with MechJeb")) Execute(plan, step);
                GUI.enabled = _executingStep != null;
                if (GUILayout.Button("Abort")) { MechJebBridge.Abort(v); _executingStep = null; _status = "MechJeb aborted."; }
                GUI.enabled = true;
                GUILayout.EndHorizontal();

                GUILayout.BeginHorizontal();
                double warpTo = (step.Status == StepStatus.NodePlanned ? step.NodeUT : step.UT) - (step.IsBurn ? 600 : 3600);
                GUI.enabled = warpTo > now + 10 && TimeWarp.fetch != null;
                if (GUILayout.Button("Warp to step")) TimeWarp.fetch.WarpTo(warpTo, 8, 2.5);
                GUI.enabled = true;
                if (GUILayout.Button("Skip step")) { if (step.NodeUT > 0) KspAdapter.RemoveNode(v, step.NodeUT); step.Status = StepStatus.Skipped; _prediction = null; }
                if (GUILayout.Button("Mark done")) { step.Status = StepStatus.Done; _prediction = null; }
                GUILayout.EndHorizontal();
                if (!MechJebBridge.Installed) GUILayout.Label("MechJeb not found: nodes are placed for you to fly by hand.", _warn);
            }

            if (!string.IsNullOrEmpty(_status)) GUILayout.Label(_status, _small);

            GUILayout.Space(4);
            GUILayout.Label("Steps", _bold);
            _stepScroll = GUILayout.BeginScrollView(_stepScroll, GUILayout.Height(180));
            foreach (var s in plan.Steps)
            {
                string mark = s.Status == StepStatus.Done ? "[x]" : s.Status == StepStatus.Skipped ? "[-]" : s.Status == StepStatus.NodePlanned ? "[N]" : s == step ? "[>]" : "[ ]";
                string dv = s.LastDv > 0 ? $"  {KspAdapter.Ms(s.LastDv)}" : "";
                GUILayout.Label($"{mark}  {KspAdapter.Date(s.Status == StepStatus.NodePlanned ? s.NodeUT : s.UT)}   {s.Title(plan)}{dv}", s == step ? _bold : _small);
            }
            GUILayout.EndScrollView();

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Find a new route")) SetPage(Page.NewMission);
            if (GUILayout.Button(_confirmAbandon ? "Click again to abandon" : "Abandon mission"))
            {
                if (_confirmAbandon)
                {
                    foreach (var s in plan.Steps) if (s.Status == StepStatus.NodePlanned) KspAdapter.RemoveNode(v, s.NodeUT);
                    SlingshotScenario.Instance.Plans.Remove(v.persistentId);
                    _confirmAbandon = false;
                    _status = "";
                    SetPage(Page.NewMission);
                }
                else _confirmAbandon = true;
            }
            GUILayout.EndHorizontal();
        }

        private void DrawPrediction(MissionPlan plan, MissionStep step)
        {
            if (step.Kind == StepKind.Departure)
            {
                GUILayout.Label($"Waiting in parking orbit. Plan the departure node any time before {KspAdapter.Date(plan.Times[0])}.", _small);
                return;
            }
            var pr = _prediction;
            if (pr == null || _predictionStep != step || pr.Enc == null) { GUILayout.Label("Predicting course…", _small); return; }
            if (pr.Body < 0 || pr.Body >= _eph.Bodies.Count) return;
            var body = _eph[pr.Body];
            var p = pr.Enc;
            if (p.Entered)
            {
                double alt = p.PeriapsisRadius - body.Radius;
                string line = $"Coasting: closest approach to {body} {KspAdapter.Km(alt)} (aim {KspAdapter.Km(pr.PlanRp - body.Radius)}) on {KspAdapter.Date(p.TPeriapsis)}";
                bool ok;
                if (pr.After != null && pr.AfterBody >= 0)
                {
                    var pb = _eph[pr.AfterBody];
                    line += $", then {pb} periapsis {KspAdapter.Km(pr.After.PeriapsisRadius - pb.Radius)} (want {KspAdapter.Km(pr.AfterPlanRp - pb.Radius)})";
                    ok = pr.Miss < Math.Max(150e3, 0.003 * pr.AfterPlanRp);
                }
                else
                {
                    line += $", aim error {KspAdapter.Km(pr.Miss)}";
                    ok = pr.Miss < Math.Max(1000e3, 0.05 * pr.PlanRp);
                }
                if (!string.IsNullOrEmpty(p.Note)) line += ". " + p.Note;
                var style = p.Impact || alt < 0 ? _warn : ok ? _good : _warn;
                GUILayout.Label(p.Impact ? line + " — IMPACT! Plan a correction." : line, style);
            }
            else
            {
                GUILayout.Label($"Coasting: misses {body}'s sphere of influence (closest {KspAdapter.Km(p.PeriapsisRadius)}). {p.Note} Plan a correction.", _warn);
            }
        }
    }
}
