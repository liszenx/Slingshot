using System;
using System.Reflection;
using UnityEngine;

namespace Slingshot
{
    /// <summary>
    /// Talks to MechJeb's maneuver-node executor through reflection, so Slingshot works (with manual burns)
    /// even when MechJeb isn't installed, and doesn't break when MechJeb is updated.
    /// </summary>
    internal static class MechJebBridge
    {
        private static bool _init;
        private static MethodInfo _getMaster;
        private static FieldInfo _nodeField;
        private static MethodInfo _executeOne, _abort;
        private static PropertyInfo _enabled;

        private static void Init()
        {
            if (_init) return;
            _init = true;
            try
            {
                foreach (var la in AssemblyLoader.loadedAssemblies)
                {
                    var ext = la.assembly.GetType("MuMech.VesselExtensions");
                    if (ext == null) continue;
                    _getMaster = ext.GetMethod("GetMasterMechJeb", BindingFlags.Public | BindingFlags.Static);
                    var core = la.assembly.GetType("MuMech.MechJebCore");
                    _nodeField = core?.GetField("Node", BindingFlags.Public | BindingFlags.Instance);
                    var exec = la.assembly.GetType("MuMech.MechJebModuleNodeExecutor");
                    _executeOne = exec?.GetMethod("ExecuteOneNode", BindingFlags.Public | BindingFlags.Instance);
                    _abort = exec?.GetMethod("Abort", BindingFlags.Public | BindingFlags.Instance);
                    _enabled = exec?.GetProperty("Enabled", BindingFlags.Public | BindingFlags.Instance);
                    break;
                }
                Debug.Log($"[Slingshot] MechJeb bridge: {(Installed ? "found node executor" : "MechJeb not found")}");
            }
            catch (Exception e)
            {
                Debug.LogWarning("[Slingshot] MechJeb bridge failed: " + e);
                _getMaster = null;
            }
        }

        public static bool Installed
        {
            get
            {
                Init();
                return _getMaster != null && _nodeField != null && _executeOne != null;
            }
        }

        private static object Executor(Vessel v)
        {
            if (!Installed || v == null) return null;
            try
            {
                var core = _getMaster.Invoke(null, new object[] { v });
                return core == null ? null : _nodeField.GetValue(core);
            }
            catch (Exception e)
            {
                Debug.LogWarning("[Slingshot] MechJeb lookup failed: " + e.Message);
                return null;
            }
        }

        public static bool VesselHasMechJeb(Vessel v) => Executor(v) != null;

        /// <summary>Ask MechJeb to execute the next maneuver node (rotate, warp, burn, stop).</summary>
        public static bool ExecuteNextNode(Vessel v, object controller, out string error)
        {
            error = null;
            if (!Installed) { error = "MechJeb is not installed. Fly the node manually."; return false; }
            var exec = Executor(v);
            if (exec == null) { error = "This vessel has no MechJeb core part (or MechJeb isn't unlocked yet)."; return false; }
            try
            {
                _executeOne.Invoke(exec, new[] { controller });
                return true;
            }
            catch (Exception e)
            {
                error = "MechJeb refused: " + (e.InnerException?.Message ?? e.Message);
                return false;
            }
        }

        public static bool IsExecuting(Vessel v)
        {
            var exec = Executor(v);
            if (exec == null || _enabled == null) return false;
            try { return (bool)_enabled.GetValue(exec, null); } catch { return false; }
        }

        public static void Abort(Vessel v)
        {
            var exec = Executor(v);
            if (exec == null || _abort == null) return;
            try { _abort.Invoke(exec, null); } catch (Exception e) { Debug.LogWarning("[Slingshot] MechJeb abort failed: " + e.Message); }
        }
    }
}
