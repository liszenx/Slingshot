using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace Slingshot.Core
{
    public enum StepKind { Departure, Correction, PoweredFlyby, FlybyPass, Capture, Arrival, MoonFlyby }
    public enum StepStatus { Pending, NodePlanned, Done, Skipped }

    public sealed class MissionStep
    {
        public StepKind Kind;
        public double UT;              // scheduled time (burn steps: earliest time to burn)
        public int Encounter;          // index into the plan's sequence that this step works towards
        public StepStatus Status;
        public double LastDv;          // m/s of the last computed burn
        public double NodeUT;          // UT of the node we placed (0 = none)

        public bool IsBurn => Kind == StepKind.Departure || Kind == StepKind.Correction || Kind == StepKind.PoweredFlyby || Kind == StepKind.Capture;
        public bool IsOpen => Status == StepStatus.Pending || Status == StepStatus.NodePlanned;

        public string Title(MissionPlan plan)
        {
            string body = plan.BodyNames[Encounter];
            switch (Kind)
            {
                case StepKind.Departure: return $"Departure burn → {body}";
                case StepKind.Correction:
                    return plan.HasMoon && Encounter == plan.Count - 1 ? $"Course correction → {plan.MoonName} flyby" : $"Course correction → {body}";
                case StepKind.MoonFlyby: return $"Gravity assist at {plan.MoonName} (shrinks the capture burn)";
                case StepKind.PoweredFlyby: return $"Powered flyby burn at {plan.BodyNames[Encounter - 1]}";
                case StepKind.FlybyPass: return $"Gravity assist at {body}";
                case StepKind.Capture: return $"Capture burn at {body}";
                default: return $"Arrive at {body}";
            }
        }
    }

    /// <summary>A chosen route turned into a sequence of steps, saved with the vessel.</summary>
    public sealed class MissionPlan
    {
        public uint VesselId;
        public string VesselName = "";
        public ArrivalMode Mode;
        public double CapturePeriapsisAlt, CaptureApoapsisAlt, FlybyMargin = 100e3;
        public string[] BodyNames;
        public double[] Times;
        public Vec3[] VInfIn, VInfOut;
        public double[] FlybyRp, FlybyDv;
        public double DepartureDv, FlybyDvTotal, ArrivalDv, TotalDv, Tof;
        public List<MissionStep> Steps = new List<MissionStep>();
        // moon-assisted capture
        public string MoonName = "";
        public double MoonTime, MoonRp, CaptureTime, ArrivalDvDirect;
        public bool HasMoon => !string.IsNullOrEmpty(MoonName);

        public int Count => BodyNames.Length;
        public string Target => BodyNames[BodyNames.Length - 1];
        public string Route => string.Join(" → ", BodyNames);

        public static MissionPlan FromTrajectory(Ephemeris eph, Trajectory tr, SearchRequest req, uint vesselId, string vesselName)
        {
            var p = new MissionPlan
            {
                VesselId = vesselId,
                VesselName = vesselName,
                Mode = req.Mode,
                CapturePeriapsisAlt = req.CapturePeriapsisAlt,
                CaptureApoapsisAlt = req.CaptureApoapsisAlt,
                FlybyMargin = req.FlybyMargin,
                BodyNames = tr.Sequence.Select(i => eph[i].Name).ToArray(),
                Times = (double[])tr.Times.Clone(),
                VInfIn = (Vec3[])tr.VInfIn.Clone(),
                VInfOut = (Vec3[])tr.VInfOut.Clone(),
                FlybyRp = (double[])tr.FlybyRp.Clone(),
                FlybyDv = (double[])tr.FlybyDv.Clone(),
                DepartureDv = tr.DepartureDv,
                FlybyDvTotal = tr.FlybyDvTotal,
                ArrivalDv = tr.ArrivalDv,
                TotalDv = tr.TotalDv,
                Tof = tr.Tof,
            };
            if (tr.MoonAssist >= 0 && req.Mode == ArrivalMode.Capture)
            {
                var d = p.DesignMoon(eph, tr.MoonAssist);
                if (d.Valid)
                {
                    p.MoonName = eph[tr.MoonAssist].Name;
                    p.MoonTime = d.TCross;
                    p.MoonRp = d.MoonRp;
                    p.CaptureTime = d.TCross + d.TimeCrossToPeri;
                    p.ArrivalDvDirect = tr.ArrivalDvDirect;
                }
                else
                {
                    // the detailed design disagrees with the search's table: plan a normal capture
                    p.TotalDv += tr.ArrivalDvDirect - p.ArrivalDv;
                    p.ArrivalDv = tr.ArrivalDvDirect;
                }
            }
            p.BuildSteps(eph);
            return p;
        }

        public double CaptureRadius(Ephemeris eph) => eph.Find(Target).Radius + CapturePeriapsisAlt;
        public double CaptureApoapsisRadius(Ephemeris eph) => eph.Find(Target).Radius + Math.Max(CaptureApoapsisAlt, CapturePeriapsisAlt);

        /// <summary>Moon-flyby geometry for the planned arrival (deterministic: guidance gets the same answer).</summary>
        public MoonPass DesignMoon(Ephemeris eph, int moon)
        {
            int k = Count - 1;
            int planet = eph.IndexOf(BodyNames[k]);
            var vIn = VInfIn[k];
            double leg = Math.Max(Units.Day, Times[k] - Times[k - 1]);
            return MoonAssist.DesignActual(eph, planet, moon, vIn.Normalized, vIn.Magnitude, Times[k],
                CaptureRadius(eph), CaptureApoapsisRadius(eph), FlybyMargin, vIn.Magnitude / leg);
        }

        /// <summary>Rebuild the trajectory object (body indices) against an ephemeris.</summary>
        public Trajectory ToTrajectory(Ephemeris eph)
        {
            var seq = BodyNames.Select(eph.IndexOf).ToArray();
            if (seq.Any(i => i < 0)) throw new InvalidOperationException("A body in this mission no longer exists: " + Route);
            return new Trajectory
            {
                Sequence = seq, Times = Times, VInfIn = VInfIn, VInfOut = VInfOut, FlybyRp = FlybyRp, FlybyDv = FlybyDv,
                DepartureDv = DepartureDv, FlybyDvTotal = FlybyDvTotal, ArrivalDv = ArrivalDv, TotalDv = TotalDv, Tof = Tof,
                Feasible = true
            };
        }

        public bool IsPoweredFlyby(int k) => k > 0 && k < Count - 1 && FlybyDv[k] > 5.0;

        public void BuildSteps(Ephemeris eph)
        {
            Steps.Clear();
            int n = Count;
            double Clamp(double v, double lo, double hi) => Math.Max(lo, Math.Min(hi, v));
            const double D = Units.Day;

            Steps.Add(new MissionStep { Kind = StepKind.Departure, UT = Times[0], Encounter = 1 });
            double last = Times[0];
            void AddTcm(double ut, int enc)
            {
                double tEnd = HasMoon && enc == n - 1 ? MoonTime : Times[enc];
                if (ut <= last + 1.5 * D || ut >= tEnd - 0.5 * D) return;
                Steps.Add(new MissionStep { Kind = StepKind.Correction, UT = ut, Encounter = enc });
                last = ut;
            }

            for (int k = 1; k < n; k++)
            {
                double leg = Times[k] - Times[k - 1];
                // first correction on the leg: shortly after leaving the previous body
                double start = Times[k - 1];
                if (k == 1) start += Clamp(0.03 * leg, 3 * D, 15 * D);
                else
                {
                    var prev = eph.Find(BodyNames[k - 1]);
                    double vOut = Math.Max(VInfOut[k - 1].Magnitude, 500);
                    double soiTime = prev != null && !double.IsInfinity(prev.Soi) ? 1.2 * prev.Soi / vOut : 0;
                    start += Math.Max(Clamp(0.03 * leg, 3 * D, 20 * D), soiTime + 2 * D);
                }
                double tArrive = HasMoon && k == n - 1 ? MoonTime : Times[k];
                AddTcm(start, k);
                AddTcm(tArrive - Clamp(0.15 * leg, 10 * D, 60 * D), k);
                AddTcm(tArrive - Clamp(0.03 * leg, 2 * D, 10 * D), k);
                if (HasMoon && k == n - 1) AddTcm(tArrive - 1.0 * D, k); // the moon needs a precise last touch

                if (k < n - 1)
                {
                    if (IsPoweredFlyby(k))
                        Steps.Add(new MissionStep { Kind = StepKind.PoweredFlyby, UT = Times[k], Encounter = k + 1 });
                    else
                        Steps.Add(new MissionStep { Kind = StepKind.FlybyPass, UT = Times[k], Encounter = k });
                }
                else
                {
                    if (HasMoon)
                    {
                        Steps.Add(new MissionStep { Kind = StepKind.MoonFlyby, UT = MoonTime, Encounter = k });
                        Steps.Add(new MissionStep { Kind = StepKind.Capture, UT = CaptureTime, Encounter = k });
                    }
                    else
                        Steps.Add(new MissionStep { Kind = Mode == ArrivalMode.Capture ? StepKind.Capture : StepKind.Arrival, UT = Times[k], Encounter = k });
                }
                last = Times[k];
            }
        }

        public MissionStep NextStep => Steps.FirstOrDefault(s => s.IsOpen);

        // ---------------- persistence (plain key/value pairs, the plugin maps them to ConfigNodes) --------------

        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        private static string D(double v) => v.ToString("R", Inv);
        private static string V(Vec3 v) => $"{D(v.X)},{D(v.Y)},{D(v.Z)}";
        private static double PD(string s) => double.Parse(s, Inv);
        private static Vec3 PV(string s) { var p = s.Split(','); return new Vec3(PD(p[0]), PD(p[1]), PD(p[2])); }

        public List<KeyValuePair<string, string>> Save()
        {
            var kv = new List<KeyValuePair<string, string>>();
            void Add(string k, string v) => kv.Add(new KeyValuePair<string, string>(k, v));
            Add("vesselId", VesselId.ToString(Inv));
            Add("vesselName", VesselName);
            Add("mode", Mode.ToString());
            Add("pe", D(CapturePeriapsisAlt));
            Add("ap", D(CaptureApoapsisAlt));
            Add("margin", D(FlybyMargin));
            Add("dv", string.Join(";", new[] { DepartureDv, FlybyDvTotal, ArrivalDv, TotalDv, Tof }.Select(D).ToArray()));
            if (HasMoon) Add("moon", string.Join(";", new[] { MoonName, D(MoonTime), D(MoonRp), D(CaptureTime), D(ArrivalDvDirect) }));
            for (int i = 0; i < Count; i++)
                Add("enc", string.Join(";", new[] { BodyNames[i], D(Times[i]), V(VInfIn[i]), V(VInfOut[i]), D(FlybyRp[i]), D(FlybyDv[i]) }));
            foreach (var s in Steps)
                Add("step", string.Join(";", new[] { s.Kind.ToString(), D(s.UT), s.Encounter.ToString(Inv), s.Status.ToString(), D(s.LastDv), D(s.NodeUT) }));
            return kv;
        }

        public static MissionPlan Load(IEnumerable<KeyValuePair<string, string>> kv)
        {
            var p = new MissionPlan();
            var enc = new List<string[]>();
            foreach (var e in kv)
            {
                switch (e.Key)
                {
                    case "vesselId": p.VesselId = uint.Parse(e.Value, Inv); break;
                    case "vesselName": p.VesselName = e.Value; break;
                    case "mode": p.Mode = (ArrivalMode)Enum.Parse(typeof(ArrivalMode), e.Value); break;
                    case "pe": p.CapturePeriapsisAlt = PD(e.Value); break;
                    case "ap": p.CaptureApoapsisAlt = PD(e.Value); break;
                    case "margin": p.FlybyMargin = PD(e.Value); break;
                    case "dv":
                        var d = e.Value.Split(';').Select(PD).ToArray();
                        p.DepartureDv = d[0]; p.FlybyDvTotal = d[1]; p.ArrivalDv = d[2]; p.TotalDv = d[3]; p.Tof = d[4];
                        break;
                    case "enc": enc.Add(e.Value.Split(';')); break;
                    case "moon":
                        var mf = e.Value.Split(';');
                        p.MoonName = mf[0]; p.MoonTime = PD(mf[1]); p.MoonRp = PD(mf[2]); p.CaptureTime = PD(mf[3]); p.ArrivalDvDirect = PD(mf[4]);
                        break;
                    case "step":
                        var f = e.Value.Split(';');
                        p.Steps.Add(new MissionStep
                        {
                            Kind = (StepKind)Enum.Parse(typeof(StepKind), f[0]),
                            UT = PD(f[1]),
                            Encounter = int.Parse(f[2], Inv),
                            Status = (StepStatus)Enum.Parse(typeof(StepStatus), f[3]),
                            LastDv = PD(f[4]),
                            NodeUT = f.Length > 5 ? PD(f[5]) : 0
                        });
                        break;
                }
            }
            int n = enc.Count;
            p.BodyNames = new string[n]; p.Times = new double[n]; p.VInfIn = new Vec3[n]; p.VInfOut = new Vec3[n];
            p.FlybyRp = new double[n]; p.FlybyDv = new double[n];
            for (int i = 0; i < n; i++)
            {
                var f = enc[i];
                p.BodyNames[i] = f[0]; p.Times[i] = PD(f[1]); p.VInfIn[i] = PV(f[2]); p.VInfOut[i] = PV(f[3]);
                p.FlybyRp[i] = PD(f[4]); p.FlybyDv[i] = PD(f[5]);
            }
            return p;
        }
    }

    /// <summary>Turns a mission step into a concrete burn, using the ship's current state.</summary>
    public sealed class MissionGuidance
    {
        private readonly Ephemeris _eph;
        private readonly PatchedConicPropagator _prop;
        private readonly MissionPlan _plan;
        private readonly Trajectory _tr;

        private readonly int _moon = -1;
        private Aim _phaseAim;

        public MissionGuidance(Ephemeris eph, MissionPlan plan)
        {
            _eph = eph; _plan = plan; _prop = new PatchedConicPropagator(eph);
            _tr = plan.ToTrajectory(eph);
            if (plan.HasMoon) _moon = eph.IndexOf(plan.MoonName);
        }

        private int Final => _plan.Count - 1;
        private int Planet => _tr.Sequence[Final];
        private bool Moon => _moon >= 0;
        private string MoonLabel => Moon ? _eph[_moon].ToString() : "";
        private double RpTarget => _plan.CaptureRadius(_eph);
        private double RaTarget => _plan.CaptureApoapsisRadius(_eph);

        /// <summary>Planet aim that times the arrival so the moon is where the ship crosses its orbit.</summary>
        private Aim PhaseAim(MoonPass d, Vec3 sHat, double vInf)
        {
            var pb = _eph[Planet];
            var B = Flyby.AimB(sHat * vInf, d.HHat, d.PreRp, pb.Mu);
            Flyby.BPlaneFrame(sHat, out var tHat, out var rHat);
            return new Aim
            {
                Body = Planet, BT = Vec3.Dot(B, tHat), BR = Vec3.Dot(B, rHat), TPeriapsis = d.Tp, PeriapsisRadius = d.PreRp,
                MatchTime = true, MinPeriapsis = _eph.MinFlybyRadius(Planet, _plan.FlybyMargin), Mu = pb.Mu, HHat = d.HHat,
                LeaveFirst = Final > 0 && _tr.Sequence[Final - 1] == Planet
            };
        }

        /// <summary>Aim at the moon itself: the B vector is recomputed from each predicted approach.</summary>
        public Aim MoonAim(double rpWanted)
        {
            var mb = _eph[_moon];
            int planet = Planet, moon = _moon;
            double ra = RaTarget, margin = _plan.FlybyMargin;
            var eph = _eph;
            return new Aim
            {
                Body = moon, Mu = mb.Mu, MatchTime = false, MinPeriapsis = eph.MinFlybyRadius(moon, margin),
                PeriapsisRadius = _plan.MoonRp, BT = _plan.MoonRp, TPeriapsis = _plan.MoonTime,
                DesiredBFor = enc => MoonAssist.DesiredBAtMoon(eph, planet, moon, enc, rpWanted, ra, margin)
            };
        }

        public PatchedConicPropagator Propagator => _prop;

        public Aim AimAt(int k)
        {
            if (k == Final && Moon)
            {
                if (_phaseAim == null)
                {
                    var d = _plan.DesignMoon(_eph, _moon);
                    var vIn = _plan.VInfIn[k];
                    _phaseAim = d.Valid ? PhaseAim(d, vIn.Normalized, vIn.Magnitude) : Aim.FromPlan(_eph, _tr, k, _plan.Mode, _plan.FlybyMargin);
                }
                return _phaseAim;
            }
            return Aim.FromPlan(_eph, _tr, k, _plan.Mode, _plan.FlybyMargin);
        }

        /// <summary>Latest time worth propagating to when looking for encounter k.</summary>
        public double TMax(int k)
        {
            double leg = k > 0 ? _plan.Times[k] - _plan.Times[k - 1] : 0;
            return _plan.Times[k] + Math.Max(60 * Units.Day, 0.4 * leg);
        }

        private Aim AfterAim(int k) => k + 1 < _plan.Count && !_plan.IsPoweredFlyby(k) ? AimAt(k + 1) : null;

        /// <summary>Where the ship will pass encounter k if it just coasts.</summary>
        public EncounterResult Predict(ShipState now, int k)
        {
            var aim = AimAt(k);
            return _prop.FindEncounter(now, aim.Body, TMax(k), 0, aim.LeaveFirst && now.Body == aim.Body);
        }

        /// <summary>How far the coasting prediction is from the plan's aim point at encounter k.</summary>
        public double Miss(EncounterResult enc, int k)
        {
            return AimAt(k).Miss(enc);
        }

        /// <summary>What the tracker shows for a step: the predicted encounter and how far it is from the aim.</summary>
        public sealed class StepPrediction
        {
            public EncounterResult Enc;
            public int Body;
            public double Miss, PlanRp;
            public EncounterResult After;   // moon steps: planet periapsis after the moon flyby
            public int AfterBody = -1;
            public double AfterPlanRp;
        }

        public StepPrediction PredictStep(MissionStep step, ShipState now)
        {
            int k = step.Kind == StepKind.PoweredFlyby ? step.Encounter - 1 : step.Encounter;
            if (Moon && k == Final)
            {
                if (step.Kind == StepKind.Capture)
                {
                    var c = PredictCapture(now);
                    return new StepPrediction { Enc = c, Body = Planet, PlanRp = RpTarget, Miss = c.Entered ? Math.Abs(c.PeriapsisRadius - RpTarget) : double.PositiveInfinity };
                }
                var em = _prop.FindEncounter(now, _moon, TMax(k));
                var pr = new StepPrediction { Enc = em, Body = _moon, PlanRp = MoonAim(RpTarget).WantedPeriapsis(em), Miss = MoonAim(RpTarget).Miss(em) };
                if (em.Entered && !em.Impact)
                {
                    // what matters is the planet periapsis the flyby leads to
                    var after = PredictCapture(now);
                    if (after.Entered && after.PeriapsisState.Body == Planet)
                    {
                        pr.After = after; pr.AfterBody = Planet; pr.AfterPlanRp = RpTarget;
                        pr.Miss = Math.Abs(after.PeriapsisRadius - RpTarget);
                    }
                }
                return pr;
            }
            var e = Predict(now, k);
            var a = AimAt(k);
            return new StepPrediction { Enc = e, Body = a.Body, PlanRp = a.PeriapsisRadius, Miss = a.Miss(e) };
        }

        /// <summary>
        /// The planet periapsis the ship will reach, flying through the moon flyby first if it is on course for it.
        /// </summary>
        public EncounterResult PredictCapture(ShipState now)
        {
            if (!Moon) return Predict(now, Final);
            EncounterResult encM;
            if (now.Body == _moon) encM = _prop.FindEncounter(now, _moon, now.T + 1);
            else
            {
                var direct = Predict(now, Final);
                if (!direct.Entered) return direct;
                encM = _prop.FindEncounter(now, _moon, direct.TPeriapsis);
                if (!encM.Entered)
                {
                    if (now.Body != Planet) direct.Note = $"No {MoonLabel} flyby on this course: the capture is planned without it.";
                    return direct;
                }
            }
            if (encM.Impact) { encM.Note = $"Would hit {MoonLabel}! Plan a correction."; return encM; }
            if (!_prop.LeaveSoi(encM.EntryState, out var outside) || outside.Body != Planet)
            {
                encM.Entered = false; encM.Note = $"Captured by {MoonLabel}?"; return encM;
            }
            var res = _prop.Measure(outside);
            res.Note = $"after the {MoonLabel} flyby";
            var atPe = _prop.StateAt(outside, res.TPeriapsis - 1);
            if (atPe.Body != Planet) res.Note += $"; passes through {_eph[atPe.Body]}'s sphere of influence on the way in";
            return res;
        }

        /// <summary>
        /// Course correction towards a moon-assisted capture. First time the arrival so the moon is at the crossing,
        /// then aim at the moon's B-plane so the planet periapsis after the flyby is the wanted one.
        /// </summary>
        private BurnSolution SolveToMoon(ShipState before, Func<bool> cancelled)
        {
            int k = Final;
            double tMax = TMax(k);
            Vec3 guess = Vec3.Zero;
            BurnSolution sA = null;
            for (int pass = 0; pass < 2; pass++)
            {
                var start = new ShipState(before.Body, before.R, before.V + guess, before.T);
                var encP = _prop.FindEncounter(start, Planet, tMax, 0, false);
                Vec3 sHat; double vInf, tpNear;
                if (encP.SHat.SqrMagnitude > 0.5 && encP.VInf > 1) { sHat = encP.SHat; vInf = encP.VInf; tpNear = encP.TPeriapsis; }
                else { sHat = _plan.VInfIn[k].Normalized; vInf = _plan.VInfIn[k].Magnitude; tpNear = _plan.Times[k]; }
                double lead = Math.Max(Units.Day, tpNear - before.T);
                var d = MoonAssist.DesignActual(_eph, Planet, _moon, sHat, vInf, tpNear, RpTarget, RaTarget, _plan.FlybyMargin, vInf / lead);
                if (!d.Valid) break;
                var s = Targeting.SolveBurn(_prop, before, PhaseAim(d, sHat, vInf), guess, tMax, 200, 40, cancelled);
                Targeting.Log?.Invoke($"moon phase pass {pass}: {s.Message} dv {s.DeltaV.Magnitude:F2} miss {s.MissDistance / 1000:F0} km dt {s.TimeError / 60:F1} min");
                if (sA != null && !s.Converged && sA.Converged) break;
                sA = s;
                guess = s.DeltaV;
                if (cancelled != null && cancelled()) break;
            }
            if (sA == null) return Fail($"No usable {MoonLabel} flyby from this course. Skip the moon steps to capture without it.");

            // B) aim at the moon. Each candidate is judged by the planet periapsis it actually leads to.
            double minMoon = _eph.MinFlybyRadius(_moon, _plan.FlybyMargin);
            double tolRp = Math.Max(50e3, 0.002 * RpTarget);
            double CapErr(Vec3 dv, out bool safe)
            {
                safe = false;
                var st = new ShipState(before.Body, before.R, before.V + dv, before.T);
                var em = _prop.FindEncounter(st, _moon, tMax);
                if (!em.Entered || em.Impact || em.PeriapsisRadius < 0.98 * minMoon) return double.PositiveInfinity;
                var cap = PredictCapture(st);
                if (!cap.Entered || cap.Impact) return double.PositiveInfinity;
                safe = true;
                return Math.Abs(cap.PeriapsisRadius - RpTarget);
            }

            double coastErr = CapErr(Vec3.Zero, out _);
            double rpEff = RpTarget;
            BurnSolution best = null;
            double bestErr = double.PositiveInfinity;
            Vec3 seed = sA.DeltaV;
            for (int it = 0; it < 6; it++)
            {
                var s = Targeting.SolveBurn(_prop, before, MoonAim(rpEff), seed, tMax, 50, 40, cancelled);
                double err = CapErr(s.DeltaV, out bool safe);
                Targeting.Log?.Invoke($"moon aim {it}: {s.Message} dv {s.DeltaV.Magnitude:F2} miss {s.MissDistance / 1000:F1} km, periapsis error {err / 1000:F0} km");
                if (!safe) break;
                if (err < bestErr) { bestErr = err; best = s; }
                if (err < tolRp) break;
                if (!s.Converged && it > 0) break;
                var cap = PredictCapture(new ShipState(before.Body, before.R, before.V + s.DeltaV, before.T));
                rpEff *= RpTarget / cap.PeriapsisRadius;
                seed = s.DeltaV;
                if (cancelled != null && cancelled()) break;
            }
            if (coastErr < tolRp && (best == null || best.DeltaV.Magnitude > 0.2 || coastErr <= bestErr))
            {
                return new BurnSolution
                {
                    UT = before.T, Body = before.Body, DeltaV = Vec3.Zero, Converged = true, AimBody = _moon,
                    Message = $"Already on course for the {MoonLabel} flyby: you can skip this correction"
                };
            }
            if (best != null && bestErr < double.PositiveInfinity && (bestErr < coastErr || double.IsInfinity(coastErr)))
            {
                best.AimBody = _moon;
                best.Message = bestErr < tolRp
                    ? $"OK ({MoonLabel} flyby lined up)"
                    : $"{MoonLabel} flyby lined up; periapsis after it is off by {bestErr / 1000:F0} km, the next correction tidies it";
                return best;
            }
            sA.Message = (sA.Converged ? "OK" : sA.Message) + $"; arrival timed for the {MoonLabel} flyby, a later correction fine-tunes it";
            sA.AimBody = Planet;
            return sA;
        }

        public BurnSolution PlanStep(MissionStep step, ShipState now, double earliestBurn, Func<bool> cancelled = null)
        {
            switch (step.Kind)
            {
                case StepKind.Departure:
                {
                    int origin = _tr.Sequence[0];
                    if (now.Body != origin)
                        return Fail($"The ship must be in orbit around {_eph[origin]} to plan the departure.");
                    var info = Kepler.Info(now.R, now.V, _eph[origin].Mu);
                    if (info.E >= 1) return Fail("The ship is already escaping; use a course correction instead.");
                    var aim1 = AimAt(1);
                    var aim2 = AfterAim(1);
                    return Targeting.SolveDeparture(_prop, _eph, now, _plan.VInfOut[0], _plan.Times[0], earliestBurn, aim1, TMax(1),
                        cancelled, aim2, aim2 != null ? TMax(2) : 0);
                }
                case StepKind.Correction:
                {
                    double tb = Math.Max(step.UT, earliestBurn);
                    var before = _prop.StateAt(now, tb);
                    if (Moon && step.Encounter == Final) return SolveToMoon(before, cancelled);
                    var aim = AimAt(step.Encounter);
                    var after = AfterAim(step.Encounter);
                    return Targeting.SolveBurnThrough(_prop, before, aim, after, Vec3.Zero, TMax(step.Encounter),
                        after != null ? TMax(step.Encounter + 1) : 0, 200, cancelled);
                }
                case StepKind.PoweredFlyby:
                {
                    int k = step.Encounter - 1; // the flyby body
                    var enc = Predict(now, k);
                    if (!enc.Entered) return Fail($"Not on course to {_plan.BodyNames[k]} yet; run a course correction first.");
                    var peri = enc.PeriapsisState;
                    double vin = _plan.VInfIn[k].Magnitude, vout = _plan.VInfOut[k].Magnitude;
                    var guess = peri.V.Normalized * (Math.Sign(vout - vin) * _plan.FlybyDv[k]);
                    var aim = AimAt(step.Encounter);
                    var after = AfterAim(step.Encounter);
                    return Targeting.SolveBurnThrough(_prop, peri, aim, after, guess, TMax(step.Encounter),
                        after != null ? TMax(step.Encounter + 1) : 0, 300, cancelled);
                }
                case StepKind.Capture:
                {
                    int k = step.Encounter;
                    var enc = Moon ? PredictCapture(now) : Predict(now, k);
                    if (!enc.Entered) return Fail($"Not on course to {_plan.BodyNames[k]} yet; run a course correction first.");
                    if (enc.Impact) return Fail($"Current course hits {_plan.BodyNames[k]}! Run a course correction.");
                    var body = _eph[_tr.Sequence[k]];
                    double ra = body.Radius + Math.Max(_plan.CaptureApoapsisAlt, _plan.CapturePeriapsisAlt);
                    if (!double.IsInfinity(body.Soi)) ra = Math.Min(ra, 0.9 * body.Soi);
                    var sol = Targeting.SolveCapture(enc.PeriapsisState, body.Mu, ra);
                    sol.Predicted = enc;
                    sol.AimBody = body.Index;
                    return sol;
                }
                default:
                    return Fail("This step has no burn.");
            }
        }

        private static BurnSolution Fail(string msg) => new BurnSolution { Message = msg, Converged = false, UT = double.NaN };
    }
}
