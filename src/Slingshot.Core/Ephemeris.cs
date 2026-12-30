using System;
using System.Collections.Generic;

namespace Slingshot.Core
{
    /// <summary>Immutable description of one celestial body, enough to reproduce its on-rails motion.</summary>
    public sealed class BodyData
    {
        public string Name;
        public string DisplayName;
        public int Index;
        public int ParentIndex = -1;   // -1 = root (no orbit)
        public double Mu;
        public double Radius;
        public double Soi = double.PositiveInfinity;
        public double AtmosphereDepth;
        public KeplerElements Orbit;   // relative to parent; null for root
        public readonly List<int> Children = new List<int>();

        // cached for encounter screening
        public double MaxOrbitalSpeed;

        public override string ToString() => DisplayName ?? Name;
    }

    /// <summary>
    /// Thread-safe snapshot of the solar system. Bodies move on fixed Kepler orbits, exactly as
    /// KSP does without Principia.
    /// </summary>
    public sealed class Ephemeris
    {
        public readonly List<BodyData> Bodies = new List<BodyData>();
        private readonly Dictionary<string, int> _byName = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);

        public int Add(BodyData b)
        {
            b.Index = Bodies.Count;
            Bodies.Add(b);
            _byName[b.Name] = b.Index;
            if (!string.IsNullOrEmpty(b.DisplayName) && !_byName.ContainsKey(b.DisplayName))
                _byName[b.DisplayName] = b.Index;
            return b.Index;
        }

        /// <summary>Call after all bodies are added: links children and caches derived values.</summary>
        public void Finish()
        {
            foreach (var b in Bodies) b.Children.Clear();
            foreach (var b in Bodies)
            {
                if (b.ParentIndex >= 0)
                {
                    Bodies[b.ParentIndex].Children.Add(b.Index);
                    var o = b.Orbit;
                    double rp = o.Periapsis;
                    b.MaxOrbitalSpeed = Math.Sqrt(o.Mu * (2.0 / rp - 1.0 / o.A));
                }
            }
        }

        public BodyData this[int i] => Bodies[i];

        public int IndexOf(string name) => _byName.TryGetValue(name, out int i) ? i : -1;

        public BodyData Find(string name)
        {
            int i = IndexOf(name);
            return i >= 0 ? Bodies[i] : null;
        }

        /// <summary>State of body relative to its parent.</summary>
        public void RelativeState(int body, double t, out Vec3 r, out Vec3 v)
        {
            var b = Bodies[body];
            if (b.Orbit == null) { r = Vec3.Zero; v = Vec3.Zero; return; }
            b.Orbit.StateAt(t, out r, out v);
        }

        /// <summary>State of body relative to an ancestor (or itself → zero).</summary>
        public void StateRelativeTo(int body, int ancestor, double t, out Vec3 r, out Vec3 v)
        {
            r = Vec3.Zero; v = Vec3.Zero;
            int cur = body;
            while (cur != ancestor)
            {
                var b = Bodies[cur];
                if (b.ParentIndex < 0)
                    throw new ArgumentException($"{Bodies[ancestor].Name} is not an ancestor of {Bodies[body].Name}");
                b.Orbit.StateAt(t, out var rr, out var vv);
                r += rr; v += vv;
                cur = b.ParentIndex;
            }
        }

        public bool IsAncestor(int ancestor, int body)
        {
            int cur = body;
            while (cur >= 0)
            {
                if (cur == ancestor) return true;
                cur = Bodies[cur].ParentIndex;
            }
            return false;
        }

        /// <summary>Minimum safe flyby periapsis radius for a body.</summary>
        public double MinFlybyRadius(int body, double marginMeters)
        {
            var b = Bodies[body];
            return b.Radius + b.AtmosphereDepth + Math.Max(marginMeters, 0.01 * b.Radius);
        }

        /// <summary>Laplace sphere of influence, as KSP computes it.</summary>
        public static double LaplaceSoi(double a, double mu, double parentMu) => a * Math.Pow(mu / parentMu, 0.4);
    }
}
