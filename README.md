<p align="center">
  <img src="docs/images/sawyer-logo.png" width="96" alt="Sawyer">
</p>

<h1 align="center">Sawyer</h1>

<p align="center">
  <b>Robot-aware milling for Grasshopper.</b><br>
  Toolpaths that know they will be cut by a six-axis arm, not a CNC router.<br>
  <sub>by Hendrik Benz</sub>
</p>

<p align="center">
  <a href="https://github.com/HenriBenz/Sawyer/actions"><img src="https://github.com/HenriBenz/Sawyer/actions/workflows/build.yml/badge.svg" alt="Build"></a>
  <a href="https://www.food4rhino.com/en/app/sawyer-0"><img src="https://img.shields.io/badge/food4rhino-Sawyer-6aa84f" alt="Food4Rhino"></a>
  <img src="https://img.shields.io/badge/Rhino-8-black" alt="Rhino 8">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-blue" alt="MIT license"></a>
</p>

---

Sawyer is a free, open-source Grasshopper plug-in for milling with industrial robots. It makes
2.5D toolpaths (profiles, pockets, drilling, helical bores) and then does the part a CNC CAM program can't:
it chooses the spindle's rotation about its own axis for every move, so the arm stays away from
joint limits and the wrist singularity, never flips configuration, and moves as little as possible.
The result goes straight into [Robots](https://github.com/visose/Robots), which writes the program
for KUKA, ABB, Stäubli and the other industrial arms Robots supports.

<p align="center"><img src="docs/images/overview.png" width="760" alt="KUKA KR10 with a trim router over the helical bore toolpaths Sawyer made for a workbench top"></p>
<p align="center"><sub>Helical bores for 20 mm bench-dog holes on a KUKA KR10: roughing and finishing helices in blue, rapid moves in red.</sub></p>

## Why another CAM plug-in?

A milling cutter is round. A CNC machine doesn't care how it is rotated; a six-axis robot does,
because that free rotation decides whether a path is reachable, how close the wrist gets to its
singularity and how far the cable winds up. Sawyer treats that rotation as the robot's to choose:

| | Plane-based CAM | Sawyer |
|---|---|---|
| Output | Planes or G-code | Planes **and** ready Robots targets |
| Rotation about the tool axis | Fixed (usually world X) | Optimised over the whole path |
| Reach, limits, singularities | Found later in simulation | Checked while planning, reported per move |
| Feeds | Separate | mm/min feeds become robot speeds |
| Cable and hose | Not considered | Joint windows (e.g. A6 ±90°) |

Sawyer also accepts toolpaths from other tools (Boring Beetle, Bark Beetle, your own scripts) through
**Import Planes**, so you can keep your CAM and use Sawyer only for the robot side.

## Components

| | Component | What it does |
|---|---|---|
| <img src="src/Sawyer.Grasshopper/Resources/Icons/CreateMillTool.png"> | **Create Mill Tool** | Cutter shape, size, stick-out, flutes and feeds; feed from spindle speed and chip load |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/ProfileComponent.png"> | **Profile** | Inside, outside or along curves, in depth passes; sloped walls with a tilted tool (undercut or draft) |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/PocketComponent.png"> | **Pocket** | Clears closed outlines from the inside out, ramped entry, finishing passes for walls and floor |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/DrillComponent.png"> | **Drill** | Plunge or peck drilling in any direction |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/BoreComponent.png"> | **Bore** | Round holes larger than the cutter by helical interpolation, with an optional finishing pass |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/ImportPlanesComponent.png"> | **Import Planes** | Ordered tool planes from any other tool |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/SpindleToolComponent.png"> | **Spindle Tool** | Robots tool from a calibrated collet plane, the spindle's slide in its holder and the stick-out |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/ToolRollComponent.png"> | **Tool Roll** | Best rotation about the tool axis for every move |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/ToRobotsComponent.png"> | **To Robots** | Robots targets with feeds, rapids, zones and a home pose |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/JoinToolpaths.png"> | **Join Toolpaths** | Several operations with one cutter, in order |
| <img src="src/Sawyer.Grasshopper/Resources/Icons/DeconstructToolpath.png"> | **Deconstruct Toolpath** | Plain planes, move kinds and feeds, e.g. for KUKA\|prc |

## In use

<table>
  <tr>
    <td width="50%"><img src="docs/images/bore-closeup.png" alt="Close-up of the router over the bore helices"></td>
    <td width="50%"><img src="docs/images/cell.png" alt="The robot cell with the table plate and the grid of holes"></td>
  </tr>
  <tr>
    <td><sub>Close-up: the cutter on its helix, the next holes waiting.</sub></td>
    <td><sub>The cell: a KUKA KR10 R1100 sixx on its table, holes on a 200 mm grid.</sub></td>
  </tr>
</table>

Validated on that cell with a Makita trim router: 20 mm bench-dog holes, roughed at 18 mm and finished at 20 mm.

## Install

1. Install [Robots](https://www.food4rhino.com/en/app/robots) from the Rhino Package Manager.
2. Install **Sawyer** from the Package Manager (`_PackageManager`, search "Sawyer").
3. Restart Rhino. The components are in the **Sawyer** tab.

<p><img src="docs/images/ribbon.png" alt="The Sawyer tab in the Grasshopper ribbon"></p>

Sawyer is a pre-release for now: tick *Include pre-releases* in the Package Manager to find it.

<p><img src="docs/images/package-manager.png" width="600" alt="Sawyer 0.1.0-beta.1 in Rhino's Package Manager with Include pre-releases ticked"></p>

Requirements: Rhino 8 for Windows (Mac untested), Robots 2.4 or later.

## Getting started

```
Create Mill Tool ─┐
Curves / points ──┼─> Profile / Drill / Bore ──> Tool Roll ─────────> To Robots ──> Create Program (Robots)
                  │                              ▲   ▲                 ▲
Load Robot System ┴──────────────────────────────┘   └─ Robots tool ───┘
```

<p align="center"><img src="docs/images/definition.png" width="900" alt="Grasshopper definition: Create Mill Tool, Bore, Tool Roll, To Robots and the Robots program and simulation"></p>
<p align="center"><sub>The bore definition: mill tool, Bore with a finishing pass, Tool Roll with its joint report, To Robots, then Robots' Create Program and Program Simulation.</sub></p>

A getting-started definition with every component is planned for the examples folder.

### Conventions

* Units are millimetres and degrees; feeds are mm/min (as on CNC machines).
* A tool plane's origin is the cutter tip and its Z axis points **from the collet to the tip**.
  Sawyer detects Robots tools whose TCP Z points the other way and flips its planes to match.
* Toolpaths stay in world coordinates; a Robots frame (work base) is applied when converting.
* Climb or conventional milling assumes a clockwise spindle (seen from above), like every router.

## Safety

Sawyer writes motion for a real machine. Run every new program in reduced speed (T1) first, with
the spindle off, as an air cut above the part. Check reach and collisions in Robots' simulation,
keep the spindle's own switch in reach, and know where your emergency stop is. You are responsible
for your cell.

## Roadmap

- [x] Profile, Drill, Bore, Import Planes
- [x] Tool roll optimiser (rotation about the cutter axis), joint windows for cables
- [x] Robots bridge with feeds, rapids, zones and home pose
- [x] Finishing pass for Bore (own allowance, feed, pitch and direction)
- [x] Feed from spindle speed, flutes and chip load
- [x] Pocket with roughing and finishing passes (wall and floor stock)
- [x] Sloped walls in Profile: the robot tilts the cutter (undercuts and draft angles)
- [ ] Finish allowance for Profile; islands in Pocket
- [ ] Tabs (bridges) and ramps for profiles
- [ ] Engraving and V-carving
- [ ] 3D milling: from one direction (parallel, contour) or following surface normals around a part, chosen by reach and finish
- [ ] Swarf (side-of-cutter) finishing
- [ ] Stock simulation and holder collision
- [ ] Cobots (UR, Franka) and external axes

## Build from source

```bash
dotnet build Sawyer.slnx -c Release
dotnet test tests/Sawyer.Tests        # needs Rhino 8 installed (headless tests with Rhino.Testing)
```

The plug-in is `src/Sawyer.Grasshopper/bin/Release/net8.0/Sawyer.gha` (plus `Sawyer.dll`).
Copy both to `%APPDATA%\Grasshopper\Libraries\Sawyer\` to try a local build.

## Contributing

Issues and pull requests are welcome. Please keep the core (`src/Sawyer`) free of Grasshopper and
robot-library dependencies, add a test for new geometry, and describe how you checked a change on
a real or simulated robot.

## License

[MIT](LICENSE) © 2026 Hendrik Benz. Sawyer builds on [Robots](https://github.com/visose/Robots) by Vicente Soler (MIT).
