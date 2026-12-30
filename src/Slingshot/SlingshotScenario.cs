using System;
using System.Collections.Generic;
using Slingshot.Core;
using UnityEngine;

namespace Slingshot
{
    /// <summary>Stores each vessel's mission plan inside the save file.</summary>
    [KSPScenario(ScenarioCreationOptions.AddToAllGames, GameScenes.FLIGHT, GameScenes.TRACKSTATION, GameScenes.SPACECENTER)]
    public class SlingshotScenario : ScenarioModule
    {
        public static SlingshotScenario Instance { get; private set; }
        public readonly Dictionary<uint, MissionPlan> Plans = new Dictionary<uint, MissionPlan>();

        public override void OnAwake()
        {
            base.OnAwake();
            Instance = this;
        }

        private void OnDestroy()
        {
            if (Instance == this) Instance = null;
        }

        public override void OnSave(ConfigNode node)
        {
            base.OnSave(node);
            foreach (var plan in Plans.Values)
            {
                var n = node.AddNode("MISSION");
                foreach (var kv in plan.Save())
                    n.AddValue(kv.Key, Sanitize(kv.Value));
            }
        }

        public override void OnLoad(ConfigNode node)
        {
            base.OnLoad(node);
            Plans.Clear();
            foreach (var n in node.GetNodes("MISSION"))
            {
                try
                {
                    var kv = new List<KeyValuePair<string, string>>();
                    foreach (ConfigNode.Value v in n.values) kv.Add(new KeyValuePair<string, string>(v.name, v.value));
                    var plan = MissionPlan.Load(kv);
                    Plans[plan.VesselId] = plan;
                }
                catch (Exception e)
                {
                    Debug.LogWarning("[Slingshot] Could not load a saved mission: " + e.Message);
                }
            }
        }

        private static string Sanitize(string s) =>
            (s ?? "").Replace("{", "(").Replace("}", ")").Replace("//", "/").Replace("\n", " ").Replace("\r", " ");
    }
}
