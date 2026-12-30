# Slingshot

**Slingshot** is an in-game multiple-gravity-assist (MGA) interplanetary mission planner and patched-conic guidance mod for **Kerbal Space Program 1.12**, built for **Real Solar System (RSS) / Realism Overhaul (RO)**.

From your parking orbit (or on the launchpad), Slingshot searches gravity-assist chains (such as *Earth → Venus → Earth → Jupiter* or *Earth → Jupiter → Saturn*), checks whether a flyby of a large arrival moon (like Ganymede, Io, Callisto, Titan, or Triton) shrinks your capture burn, converts your chosen trajectory into a step-by-step flight plan saved with your vessel, places exact finite-SOI maneuver nodes, and optionally hands every burn to **MechJeb2**.

---

## Features

- **Automatic Gravity-Assist Route Search**: Explores direct and multi-flyby planetary sequences (0–3 assists, including resonant same-planet returns) using multi-revolution Lambert arcs and parallel differential evolution, keeping a Δv-vs-trip-time Pareto front.
- **Moon-Assisted Capture**: Automatically evaluates large moons at the destination (e.g., Galilean moons, Titan, Triton) to shave capture Δv — the same technique used by *Galileo* (Io) and *Europa Clipper* (Ganymede).
- **Finite-SOI Patched-Conic Guidance**: Targets burns through real spheres of influence using a Levenberg–Marquardt differential corrector, aiming *through* flybys (critical for massive SOIs like Jupiter's 48 million km) so you actually arrive at the next planet.
- **Step-by-Step Mission Tracker**: Schedules departure, mid-course corrections, powered/unpowered flybys, moon flybys, and capture burns automatically, with live coasting predictions (closest approach, aim error, post-moon periapsis, and impact warnings).
- **Optional MechJeb2 Execution**: Integrates with MechJeb2 via runtime reflection — one click warps, orients, burns, and stops. Works completely standalone if MechJeb2 isn't installed (places standard KSP maneuver nodes for manual flight).
- **Zero Hard Dependencies**: Single self-contained `Slingshot.dll` using stock KSP UI and toolbar.
- **Per-Vessel Save Persistence**: Active mission plans and step progress are stored directly inside your KSP save file via `ScenarioModule`.

---

## Download & Installation

> **Important:** The source repository intentionally excludes compiled `.dll` files (see [`.gitignore`](.gitignore)). To play the mod without compiling it yourself, download the packaged zip from **Releases** rather than using GitHub's *Code → Download ZIP* button.

### Requirements
- **Kerbal Space Program 1.12.x** (`1.12.0` – `1.12.99`, tested on `1.12.5`)
- **Real Solar System (RSS)** / **Realism Overhaul (RO)** *(recommended — see [Planet Pack Compatibility](#planet-pack-compatibility))*
- **No Principia** *(Slingshot matches KSP's on-rails patched-conic orbits, not N-body integration)*
- **MechJeb2** *(optional — for automatic maneuver node execution)*
- In Career / RP-1 saves, Tracking Station & Mission Control must be upgraded enough to unlock maneuver nodes.

### Install Steps
1. Go to the [Releases](https://github.com/liszenx/Slingshot/releases) page and download the latest `Slingshot-vX.Y.Z.zip`.
2. Open the zip and copy the `GameData/Slingshot` folder into your KSP installation's `GameData/` directory so the layout looks like:
   ```text
   Kerbal Space Program/
   └── GameData/
       └── Slingshot/
           ├── Slingshot.version
           └── Plugins/
               └── Slingshot.dll
   ```
3. Launch KSP. In the Flight or Map view, click the **Slingshot** icon (blue planet with white hyperbolic arc) on the stock app toolbar.

### Uninstall
Delete `GameData/Slingshot`. Existing saves will continue to load safely (KSP ignores unused `SlingshotScenario` data).

### Planet Pack Compatibility
Slingshot reads the active solar system dynamically from `FlightGlobals.Bodies` at flight startup rather than hardcoding RSS orbits. However, its screening thresholds are tuned for real-scale systems:
- Candidate flyby planets must orbit the same star with `a < 10¹³ m` (~67 AU), `e < 1`, and `μ ≥ 10¹³ m³/s²` (in RSS, Mercury through Neptune all qualify; in stock Kerbol scale, only Jool exceeds `10¹³ m³/s²`, so direct transfers work but planetary gravity-assist chains are limited).
- Arrival moon-assist candidates require `μ ≥ 10¹¹ m³/s²`, `e ≤ 0.2`, periapsis `≥ 1.3 × target capture periapsis`, and apoapsis `≤ 0.5 × planet SOI`.

---

## How to Use

### 1. Plan a New Mission
1. Launch your probe into a stable parking orbit around your departure planet (or open Slingshot on the pad — on the ground, routes are estimated for a circular parking orbit 200 km above the atmosphere).
2. Click the **Slingshot** toolbar button to open **New mission**:
   - **Where to?**: Pick any destination planet orbiting the same star.
   - **At the destination**: Choose **Capture into orbit** (set target periapsis and apoapsis altitudes in km) or **Fly past** (set closest-approach altitude in km).
   - **Moon-assisted capture**: For captures, leave **Fly past a moon on the way in to shrink the capture burn** checked to let Slingshot evaluate arrival moon assists.
   - **When**:
     - *Leave no earlier than (days from now)* — minimum 1 hour ahead.
     - *Search launch dates over (years)* — width of the launch window to explore.
     - *Longest acceptable trip (years)* — upper limit on total time of flight.
   - **Route**:
     - *Max gravity assists* — `0` (direct only) up to `3` planetary flybys.
     - *Fuel ↔ Time slider* — fully left searches pure minimum Δv regardless of duration; sliding right values time saved at up to `2,500 m/s per year` (`2500 × w²`).
     - *Flyby safety margin above atmosphere (km)* — minimum clearance above each body's atmosphere (default `100 km`, floored at `1%` of body radius).
     - *Depart from my current orbit plane* — when checked, includes the Δv penalty of departing out-of-plane from your actual parking orbit; uncheck if you plan to relaunch into an optimal plane.
3. Click **Find routes to \<Planet\>**. The search runs in the background (typically 5–60 seconds depending on assists and CPU cores) and can be cancelled at any time.

### 2. Pick a Route
The **Routes** screen lists up to 15 distinct options (deduplicated per planet sequence within 60-day launch windows), tagging:
- **Cheapest** — lowest total Δv found.
- **Fastest** — shortest trip time on the Pareto front within `1.5 × cheapest + 1,000 m/s`.
- **Balanced** — best trade-off for your *Fuel ↔ Time* slider setting.

Click any route to inspect:
- Breakdown of **Departure Δv**, **Powered flyby Δv**, **Arrival Δv**, and **Total Δv**.
- Departure date, hyperbolic excess speed `v∞`, characteristic energy `C3` (`km²/s²`), and asymptote declination.
- Every encounter's date, flyby altitude, any required periapsis burn, and arrival `v∞`.
- Moon-assist savings (direct capture Δv vs. moon-assisted capture Δv) and an out-of-plane warning if your parking orbit is more than `5°` off the departure asymptote.

Click **Fly this route** to lock in the mission and switch to the **Mission Tracker**.

### 3. Fly the Mission (Mission Tracker)
Slingshot builds a complete step checklist for the vessel and persists it in your save file:

| Marker | Meaning |
| :---: | :--- |
| `[>]` | Current active step |
| `[N]` | Maneuver node placed on your flight plan |
| `[x]` | Completed step |
| `[-]` | Skipped step |
| `[ ]` | Upcoming step |

For each burn step:
- **Plan node / Re-plan node** computes the exact finite-SOI burn on a background thread and places the maneuver node (automatically increasing KSP's conic patch display limit to at least 6 so multi-flyby chains are visible in map view).
- **Execute with MechJeb** hands the planned node to MechJeb2's Maneuver Node Executor (warps, turns, burns, and stops). Use **Abort** to stop MechJeb at any time. Without MechJeb2, fly the placed node manually — Slingshot automatically marks it done once executed.
- **Warp to step** warps to 10 minutes before a burn (or 1 hour before a passive flyby).
- **Skip step / Mark done** lets you bypass tiny unneeded corrections or manually advance a step.

While the tracker is open, a **live coasting prediction** refreshes every 2 seconds showing where you will pass the next body (altitude, aim error, post-moon planet periapsis, or SOI-miss / impact warnings).

#### Automatic Course Corrections (TCMs)
Slingshot automatically schedules corrections on each leg:
1. Shortly after departure or SOI exit from the previous flyby (cleaning up burn execution errors early while cheap).
2. On mid-approach (~15% of leg duration before arrival, clamped to 10–60 days).
3. On final approach (~3% of leg duration before arrival, clamped to 2–10 days).
4. For moon-assisted captures, an additional precision correction **1 day before the moon flyby**.

If the coast prediction shows you are already on target (or the solver reports `< 0.05 m/s`), simply click **Skip step**.

#### Moon-Assisted Capture Workflow
Routes using a moon end in `(+<Moon> assist)` (e.g., `Earth → Venus → Earth → Jupiter (+Ganymede assist)`):
1. **Course corrections → \<Moon\> flyby**: Early corrections time your arrival at the planet so the moon is waiting at the orbit crossing; later corrections aim directly at the moon's B-plane so that your post-flyby planet periapsis matches the altitude you requested.
2. **Gravity assist at \<Moon\>**: Passive step — no burn needed. It checks itself off automatically once you enter and leave the moon's SOI.
3. **Capture burn at \<Planet\>**: Planned at planet periapsis from the post-flyby trajectory.

> **Tip:** Moon-assist savings are largest for fast arrivals or higher capture periapses. For very low periapses deep inside Jupiter's gravity well, the Oberth effect already makes the direct capture burn very efficient, so a moon flyby typically saves ~70–130 m/s there and much more at higher periapses.

---

## How It Works Under the Hood

Slingshot is split into a **Unity-free orbital mechanics core** (`Slingshot.Core`) and a thin **KSP UI/integration adapter** (`Slingshot`).

### 1. Ephemeris & Two-Body Propagation
- `KspAdapter.BuildEphemeris()` snapshots every body's Keplerian elements (`a, e, i, Ω, ω, M₀, epoch, μ`), radius, atmosphere depth, and SOI into a thread-safe `Ephemeris`. On startup, `LogEphemerisCheck` verifies reconstructed body positions against KSP's `orbit.getRelativePositionAtUT` and logs the worst relative error.
- `Kepler.Propagate` solves the universal-variable Kepler equation with Stumpff functions (`C(z)`, `S(z)`), elliptic period modulo reduction, and Newton–Raphson steps safeguarded by strict bracketing/bisection across elliptic, near-parabolic, and hyperbolic orbits.

### 2. Multi-Revolution Lambert Solver & Powered Flyby Model
- `Lambert.SolveInto` implements **Izzo's (2015)** Householder solver on the `x` variable, including Halley iteration for minimum multi-rev transfer time `T_min` and a hypergeometric `₂F₁` series near parabolic transfers. Planet-to-planet legs allow up to 1 complete revolution; resonant same-planet legs allow up to 3 revolutions.
- `Flyby.Powered` joins incoming and outgoing hyperbolic excess velocities (`v∞,in`, `v∞,out`) at a common periapsis via log-space bisection on the turning angle `δ(r_p) = arcsin(1/e_in) + arcsin(1/e_out)`. When `|v∞,in| == |v∞,out|` and the turn fits above safe altitude, the periapsis burn is `0 m/s`; otherwise, it computes the minimum periapsis burn or adds a smooth penalty if the turn exceeds what the safe altitude permits.

### 3. Two-Stage Global Route Optimizer
`RouteSearch.Run` finds trajectories in two parallel stages:
1. **Sequence Generation & Pruning**: Enumerates candidate planet sequences up to `MaxFlybys`, filtering out bodies far outside the origin–target radial range (`[0.5·min(a), 1.05·max(a)]`), forbidding three identical consecutive bodies, allowing at most one resonant same-planet leg, and enforcing monotonic radial progression once past the origin's orbit.
2. **Stage 1 — Fast Screening**: Every sequence is evaluated across all Lambert branch combinations using dynamic programming and optimized with **Differential Evolution** (`rand/1/bin` mixed 30% with `current-to-best`, dithered `F ∈ [0.5, 1.0]`, `CR = 0.9`, box bounce-back, followed by a compass pattern-search polish) for `60` generations (`12 × dim` population). The top 12 sequences advance (always keeping the direct transfer for comparison).
3. **Stage 2 — Deep Multi-Objective Refinement**: Each surviving sequence is optimized across three time weights (`0.0`, user slider `w`, and `max(0.6, w + 0.4)`) with 2 restarts (`250` generations, `20 × dim` population + polish). Feasible solutions are re-scored at the player's weight and distilled into a Δv-vs-TOF **Pareto front**.

### 4. Moon-Assisted Capture Design
- **Search phase**: `MoonAssist.BuildTables` precomputes a `46 × 10` lookup grid (`v∞` in `300 m/s` steps × `|declination|` in `10°` steps) per candidate moon using golden-section search (`BestOutgoing`) over achievable post-flyby speeds that still hit the requested planet periapsis. A moon is only selected when it beats direct capture by at least `40 m/s` (after a `25 m/s` allowance for phasing/corrections).
- **Guidance phase**: `MoonAssist.DesignActual` solves the approach against the moon's real eccentric/inclined orbit (balancing phasing Δv vs. capture Δv). `MissionGuidance.SolveToMoon` first times the planetary arrival to place the moon at the orbit crossing, then iteratively targets the moon's B-plane (`DesiredBAtMoon`, using hysteresis between near-equal mirror-image flyby sides to prevent aim oscillation) until the resulting post-flyby planet periapsis hits `RpTarget`.

### 5. Finite-SOI Patched-Conic Targeting
Because point-flyby route searches ignore finite SOI sizes (Jupiter's SOI is ~48 million km), Slingshot never copies route-search Δv blindly onto a node:
- `PatchedConicPropagator` advances a vessel along two-body arcs with adaptive collision-safe time steps `(d - SOI) / (v_ship,max + v_body,max)`, refines SOI entries to `0.01 s` via 80-step bisection, computes exact analytical `SoiExitTime`, and uses golden-section closest-approach refinement on misses (pseudo B-plane) so the solver always has a smooth gradient even when far off target.
- `Targeting.SolveBurn` runs a damped **Levenberg–Marquardt** differential corrector using forward-difference `3 × 3` Jacobians on B-plane errors `(ΔB·T, ΔB·R)` and weighted periapsis time error.
- `Targeting.SolveBurnThrough` targets *through* the next flyby directly to the encounter *after* it (checking that the intermediate flyby stays safe above minimum altitude).
- `Targeting.SolveDeparture` scans 144 burn times over two parking orbits, solves analytically for the planned outgoing `v∞` asymptote, then refines the burn through the full patched-conic propagator.
- `KspAdapter.PlaceNode` decomposes the inertial Δv onto KSP's own predicted orbit patch and auto-verifies KSP's radial/normal sign convention against `node.nextPatch` on the first burn placed.

---

## Project Architecture

```text
Slingshot/
├── Slingshot.slnx                         # .NET solution (Core, Plugin, Tests)
├── Directory.Build.props                  # Shared version (0.2.0), C# 9, default KSPDir
├── GameData/
│   └── Slingshot/
│       ├── Slingshot.version              # KSP-AVC version metadata
│       └── Plugins/                       # Build output target for Slingshot.dll (gitignored)
├── src/
│   ├── Slingshot.Core/                    # Unity-free maths & guidance (net472;net10.0)
│   │   ├── Vec3.cs                        # Double-precision 3D vector
│   │   ├── Ephemeris.cs                   # Thread-safe solar system snapshot & Laplace SOI
│   │   ├── Kepler.cs                      # Universal-variable propagation & orbital elements
│   │   ├── Lambert.cs                     # Izzo (2015) multi-revolution Lambert solver
│   │   ├── Flyby.cs                       # Powered flyby solver & B-plane geometry
│   │   ├── Optimizer.cs                   # Differential Evolution + pattern-search polish
│   │   ├── Trajectory.cs                  # SearchRequest, Trajectory, DP TrajectoryEvaluator
│   │   ├── RouteSearch.cs                 # Sequence pruning, 2-stage search, Pareto front
│   │   ├── MoonAssist.cs                  # Moon-assist tables, orbit crossing & B-plane design
│   │   ├── PatchedConicPropagator.cs      # KSP-equivalent finite-SOI patched-conic propagator
│   │   ├── Targeting.cs                   # LM B-plane differential corrector & departure/capture
│   │   └── MissionPlan.cs                 # Step generation, persistence & MissionGuidance
│   └── Slingshot/                         # KSP 1.12 plugin (net472, embeds Slingshot.Core)
│       ├── Slingshot.csproj               # Compiles Core sources into a single Slingshot.dll
│       ├── SlingshotApp.cs                # KSPAddon lifecycle, toolbar icon, IMGUI window host
│       ├── SlingshotApp.Search.cs         # New Mission form, background search, Results UI
│       ├── SlingshotApp.Tracker.cs        # Mission Tracker UI, async node planning & live predictions
│       ├── SlingshotScenario.cs           # ScenarioModule save/load persistence per vessel
│       ├── KspAdapter.cs                  # KSP Orbit/Ephemeris conversion & maneuver node placement
│       └── MechJebBridge.cs               # Reflection bridge to MechJeb2 NodeExecutor
└── tests/
    └── Slingshot.Tests/                   # xUnit test suite (net10.0, no KSP required)
        ├── RssFixture.cs                  # Real Solar System bodies from RSSKopernicus configs
        ├── CoreMathTests.cs               # Curtis 5.2 Lambert, multi-rev, Kepler, flyby, B-plane
        ├── RouteSearchTests.cs            # Viking 1975, Voyager 1977, Jupiter capture searches
        ├── TargetingTests.cs              # Mars departure, Jupiter→Saturn through-flyby & TCM, capture
        ├── MissionTests.cs                # Save/load round-trip & full Saturn mission with burn errors
        └── MoonAssistTests.cs             # Galilean moon tables, approach design & full moon-assist mission
```

`Slingshot.csproj` compiles `..\Slingshot.Core\**\*.cs` directly into the plugin assembly so the mod distributes as a **single DLL** (`Slingshot.dll`), while `Slingshot.Core` multi-targets `net472;net10.0` so the entire orbital mechanics and mission-simulation test suite runs on modern .NET without requiring KSP or Unity installed.

---

## Building from Source & Running Tests

### Prerequisites
- **.NET 10 SDK** (or compatible SDK supporting `net10.0` and `Microsoft.NETFramework.ReferenceAssemblies` for `net472`).
- **KSP 1.12 installation** *(only required to build `src/Slingshot`; NOT required to build `Slingshot.Core` or run unit tests)*.

### Run Unit Tests (No KSP Needed)
```bash
dotnet test tests/Slingshot.Tests
```
Runs 22 xUnit tests (~35–45 seconds) validating:
- Lambert solutions against Curtis Example 5.2 and multi-revolution round-trips.
- Universal-variable elliptic/hyperbolic propagation, orbital element conversions, and B-plane round-trips.
- Historical RSS mission windows (**Viking 1975** Earth → Mars, **Voyager 1977** Earth → Jupiter → Saturn) and multi-flyby Jupiter captures.
- End-to-end simulated missions (Earth → Jupiter → Saturn capture and Earth → Jupiter with Galilean moon-assisted capture) with injected `0.3%` magnitude and `0.1°` pointing execution errors.

### Build the KSP Plugin
By default, [`Directory.Build.props`](Directory.Build.props) points `KSPDir` to the default Steam path on Windows (`C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program`). Override it via `-p:KSPDir="..."` if your KSP install is elsewhere:

```bash
dotnet build src/Slingshot -c Release -p:KSPDir="D:\Games\Kerbal Space Program"
```

The post-build target automatically copies the compiled plugin to:
```text
GameData/Slingshot/Plugins/Slingshot.dll
```

---

## Current Limitations (v0.2)

- **Cruise bodies**: Interplanetary legs consider planets only (`μ ≥ 10¹³ m³/s²`, `a < 67 AU`), plus one arrival moon flyby — multi-moon tours (e.g., Jovian moon-hopping) are not planned yet.
- **No Deep-Space Maneuvers (DSMs)**: Mid-leg burns between planetary flybys aren't part of the route-search model (only powered periapsis flybys and course corrections).
- **No surface-launch timing**: Get into a parking orbit first, ideally close to the plane needed for departure (the route details warn if your current orbit plane incurs extra Δv).
- **Impulsive burn model**: Finite-burn / low-thrust gravity losses aren't modeled during node computation; subsequent course corrections absorb the residual error.
- **Patched conics only**: Assumes fixed on-rails Keplerian planets (incompatible with Principia N-body dynamics).

---

## Contributing

Contributions, bug reports, and ideas are welcome!

1. Fork the repository and create a feature branch (`git checkout -b feature/my-change`).
2. Keep orbital mechanics, search, and guidance logic inside `src/Slingshot.Core` (zero Unity/KSP dependencies) so it remains fast and unit-testable.
3. Add or update xUnit tests in `tests/Slingshot.Tests` and verify `dotnet test tests/Slingshot.Tests` passes.
4. Open a Pull Request describing what changed and why.

---

## License

Released under the **MIT License** — see [LICENSE](LICENSE) for details.
