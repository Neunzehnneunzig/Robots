# PAROL6 (`Parol` manufacturer)

This fork adds the **PAROL6** open-source desktop arm
([PCrnjak/PAROL6](https://github.com/PCrnjak/PAROL6-Desktop-robot-arm)) as a
first-class manufacturer in visose/Robots, with a postprocessor that emits a
runnable [PAROL6-python-API](https://github.com/PCrnjak/PAROL6-python-API) program.

> **Hardware safety:** the emitted program / driver can drive a real arm
> (`--real`, `connect_hardware`, `simulator(False)`). Treat that as an explicit,
> deliberate action — default to the simulator / `DryRunRobotClient`.

## What was added (5 edits + a postprocessor)

- `Parol` in the `Manufacturers` enum (`RobotSystems/RobotSystem.cs`).
- `RobotArms/RobotParol.cs` — `NumericalKinematics(this)` (standard DH); **identity**
  `DegreeToRadian`/`RadianToDegree` (so joint values are the real PAROL6 angles);
  `DefaultAlpha` = PAROL6 DH, `DefaultTheta` = the standby home where meshes are authored.
- `RobotSystems/SystemParol.cs` — a `CobotSystem`; `SaveCode` writes `<Name>.py`.
- `PostProcessors/ParolPostProcessor.cs` — emits the Python program (below).
- `Parol` wired into both `IO/FileIO.cs` switches (`CreateRobotSystem`, `CreateMechanism`).

PAROL6 is a 6-DOF spherical wrist (a4=a5=0, d5=0). Its DH (from `PAROL6_ROBOT.py`,
`RevoluteDH`, offset 0) is identical to the plugin's standard DH, so **plugin command ==
commander joint angle == `move_j` input (degrees)** — validated against the PAROL6 URDF
to 0.0011 mm. `joint.Sign` is only used by UR's `OffsetWristKinematics`, so it is left
identity here.

## Library files

`Documents\Robots\Parol6.{xml,3dm}`:

- `Parol6.xml` — `manufacturer="Parol"`, real `a`/`d`, **real joint limits**
  (`PAROL6_ROBOT.py Joint_limits_degree`); `alpha`/`theta`/`sign` omitted → `RobotParol`
  defaults.
- `Parol6.3dm` — the `PAROL6_URDF` link meshes re-baked at the in-range **standby** home
  `[0, -90, 180, 0, 0, 180]°` (the URDF zero pose is outside the real joint limits), on
  layers `RobotArm.Parol.Parol6` / `0…6`.

## Postprocessor output

Each program target → one PAROL6-python-API call:

| Source | Emitted |
| --- | --- |
| Joint target | `c.move_j([j1…j6 deg], duration[, r], wait=True)` |
| Cartesian + Linear | `c.move_l([x,y,z mm, rx,ry,rz deg] XYZ-euler, …)` |
| fly-by `Zone` | blend radius `r = Zone.Distance` (mm) |
| `Commands.Custom(Parol, "…")` | the command text, inline (gripper tools: `SSG-48 / MSG / PNEUMATIC / VACUUM`) |
| `--stream` flag | `run_servo()` — the joint path streamed via `servo_j` |

`Save Program` writes `<Name>.py`; run it with `python <Name>.py` (simulator),
`--stream` (servo), or `--real` (hardware — deliberate).

## Validation (FK/IK)

The `Parol` kinematics are cross-validated against an **independent** implementation —
PAROL6-python-API's `DryRunRobotClient` (Pinocchio over the PAROL6 URDF), fully offline,
over 50 random in-limit configs:

- **FK** agrees to **~1 µm / 3×10⁻⁵°** (float64 noise) up to a *constant* flange-frame
  transform — the two models compute the same kinematics.
- **IK** round-trip (`FK→pose→IK→FK`) is exact (sub-µm), 0 solver errors over 50.

The constant flange-frame offset (visose `Planes[last]` vs the URDF flange:
`[-45.25, 0, -25.8] mm`, `[180, 0, 180]°`) means **`move_j` joint export is exact**, but
**`move_l` Cartesian export must reconcile this offset** (bake it into the `Parol` tool /
postprocessor) before driving Cartesian moves on hardware. Details + scripts:
`PAROL6_Tier2/validation/VALIDATION.md` on the author's bench.

## Build / install

The repo pins .NET 10; this fork builds on SDK 9 with `LangVersion=preview` (for the
C# 14 `field` keyword) — see `global.json` / `Directory.Build.props`.

```
dotnet build src/Robots/Robots.Rhino.csproj -c Release
# -> artifacts/bin/Robots.Rhino/release/Robots.dll
```

Install = copy that DLL over the package `Robots.dll` (`%AppData%\McNeel\Rhinoceros\
packages\8.0\Robots\<version>\`) **with Rhino closed** (it locks the file). The stock
`.gha` is unchanged and loads the fork DLL. Rhino auto-updates the plugin on start, so a
version bump re-displaces the fork — rebase onto the new version and reinstall.

Branches: `parol-tier2` (Robots 2.0.0), `parol-py-postprocessor` (postprocessor dev),
`parol-2.1.0` (current, rebased onto Robots 2.1.0).
