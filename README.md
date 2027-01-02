# cad2yaps

Turn an Onshape robot into a [MuJoCo](https://mujoco.org) robot for [YAPS](https://github.com/Yet-Another-Software-Suite/YAPS), an FRC robot simulator, with its mechanisms moving and its real mass.

1. **[cad2ascope](https://github.com/FRC1076/cad2ascope)** reads the Onshape export. It finds the moving mechanisms, puts the robot in the WPILib frame, and adds up mass and inertia.
2. **cad2yaps** (this repo) reads the folder cad2ascope made and writes a MuJoCo model.

Status: **early.** YAPS 0.12.0 can load the robot, drive it and move its mechanisms ([how to](#use-it-in-yaps)). Your own elevator or arm code can run them with [motor voltages](#run-your-own-mechanism-code).

## In the browser

**https://yaps.cad2tools.org** does both steps. Drop in the zip that Onshape exports, choose which parts move together or spin, and download a zip with a robot that opens in MuJoCo's viewer. The page lists the robot's mechanisms, however many there are, with what the CAD says about each one. Everything runs in the browser, so the CAD is not uploaded. The page opens each robot in MuJoCo's own web build before offering it, and says if the robot leans.

## On your computer

You need [uv](https://docs.astral.sh/uv/) and a robot folder made by cad2ascope 0.5.0 or newer. Older versions leave out the mass.

Open a terminal in the folder where you ran cad2ascope, and run this. Put your robot folder, such as `assets/advantagescope/Robot_My_Robot`, in place of `<cad2ascope robot folder>`:

```bash
uvx --python 3.12 --from "cad2yaps @ https://github.com/FRC1076/cad2yaps/archive/main.zip" cad2yaps <cad2ascope robot folder> -o out --robot-mass 52
```

uv gets cad2yaps for you, so you don't need to download this code or install Git. Keep `--python 3.12`: without it, uv may pick a Python that is too new. The first run needs the internet. To run it later without internet, put `--offline` right after `uvx`.

| Option | What it does |
| --- | --- |
| `--robot-mass KG` | The robot's real mass. Use it when parts have no material in Onshape, because those parts weigh almost nothing in the export. The missing mass goes into those parts. |
| `--velocity SIGNAL` | This signal spins at a speed, like a roller or flywheel. Without it, every signal moves to a position. Repeat it for more than one. |
| `--motor SIGNAL=COUNT,REDUCTION[,RADIUS]` | Gives this signal real motors, so that your robot code can run it in YAPS. [How to](#run-your-own-mechanism-code). Repeat it for more than one. |
| `--rotor-inertia SIGNAL=KG_M2` | The inertia of one motor's rotor, for a signal with `--motor`. Without it, cad2yaps uses a guess and says so. |
| `--drive swerve=[MOTOR,]REDUCTION` | Prints the line of Java that tells YAPS your swerve's drive motor and gearing, like `--drive swerve=KrakenX60Foc,6.75`. It doesn't change `robot.xml`. [More](#use-it-in-yaps). |
| `--openings SIGNAL` | Keeps the real openings of this signal's parts, so that a hook can go around a bar. Use `chassis` for the part with the wheels. [More](#openings). Repeat it for more than one. |
| `--portable` | Puts the meshes in a `meshes` folder and names them relative to `robot.xml`, so you can move or zip the result. The web page always does this. |
| `--visual` | Adds the colored CAD shapes, for looking at the robot in MuJoCo's viewer. YAPS doesn't need them. |

It writes:

- `robot.xml`: the robot on a flat floor. It names the mesh files by full path, so run cad2yaps again instead of moving the folder, or use `--portable`.
- `signals.json`: for each signal, its `actuator_id`, units, range and starting value.
- `base.stl` and `component_N.stl`: simplified collision shapes. With `--openings`, a part has many, named like `component_0_open_3.stl`.

It also prints how many wheels it found and how far apart they are, from the parts of the chassis that touch the floor. Use that for `withTrackWidth` in [YAPS](#use-it-in-yaps). A robot folder made by cad2ascope 0.10.1 or older has only the simplified wheels, so there the number is good to about a centimeter. If the number of wheels is wrong, something else in the CAD touches the floor, so measure the robot.

The last line it prints is the robot's height, for [YAPS](#use-it-in-yaps). It is left out when the height is 0.

To look at the robot in MuJoCo's viewer, convert it with `--visual`, then run:

```bash
uv run --python 3.12 --with mujoco==4.1.0 python -m mujoco.viewer --mjcf=out/robot.xml
```

The sliders under **Control** move the mechanisms. Press **3** to show or hide the collision shapes, and **2** for the CAD shapes.

## Drive it

`cad2yaps-drive` drives the robot around in MuJoCo's viewer with a gamepad or the keyboard, without YAPS or robot code:

```bash
uvx --python 3.12 --from "cad2yaps[drive] @ https://github.com/FRC1076/cad2yaps/archive/main.zip" cad2yaps-drive out
```

If you made the robot on the web page, you don't need this repo. With [uv](https://docs.astral.sh/uv/) installed, this drives the zip as you downloaded it. The page fills in the file's name for you:

```bash
uvx --python 3.12 --from "cad2yaps[drive] @ https://github.com/FRC1076/cad2yaps/archive/main.zip" cad2yaps-drive "~/Downloads/My_Robot-mujoco.zip"
```

The first run of `cad2yaps-drive` needs the internet. To drive without it later, such as at a competition, put `--offline` right after `uvx`.

Convert the robot with `--visual` to see its own colors; without it, the robot is gray. The light and the checkered floor are there either way.

It opens the viewer and a small control window that lists the controls, which match `cad2ascope drive` with a few more ways to turn. The control window stays on top, at the bottom right. A gamepad works with either window in front. The keyboard works while the control window is the active one, so click it again after you use the viewer.

- **A tank drive,** such as the Kitbot's, needs `--tank` at the end of the command. The left stick then drives the way the robot points, whatever the camera shows. The robot can't drive sideways, and slides only a little in a hard turn.
- **Driving** a swerve follows the camera: pushing the stick drives away from you, even after you orbit the view.
- **Turning** is on the right stick, or hold X or Y. On the keyboard it is Q and E, or the Left and Right arrows. The control window shows the heading and turning speed.
- **Mechanisms** move one at a time. All the `--velocity` signals are one pick, and they spin only while you hold a trigger.
- **Physics** is real for weight and mechanisms, so a top-heavy robot can tip over. The drivetrain is an ideal swerve or tank drive that speeds up at 6 m/s² to 4 m/s; it does not model your motors or tires.
- **If the robot leans,** something in the CAD sticks out below the wheels, such as a cube at the origin. Leave it out with `mesh.exclude_names` in the cad2ascope config.

## Use it in YAPS

This describes YAPS [0.12.0](https://github.com/Yet-Another-Software-Suite/YAPS/tree/02ccb52) and its `SimWorld` class. YAPS is still changing quickly, so names may differ in other versions. The examples ran against 0.12.0 with this repo's test robot, which has a two-stage elevator and a wrist:

```java
RobotModel model =
    RobotModel.fromMjcf(Path.of("out/robot.xml"), "robot")
        .withOriginHeightMeters(-0.1000); // your robot's number, which cad2yaps prints
RobotSimConfig config =
    new RobotSimConfig().withTrackWidth(Meters.of(0.60)).withRobotModel(model);

try (SimWorld world = new SimWorld(new SimWorldConfig(config))) {
  SimRobot robot = world.getRobot(0);
  robot.setMotorCommand("wrist", 0.1745); // its "start" in signals.json
  robot.setMotorCommand("elevator", 0.3);
  for (int i = 0; i < 100; i++) {
    world.simIterate(); // 20 ms
  }
  System.out.println(robot.getJointPosition("j_elevator_stage1")); // 0.145
}
```

- **The height** tells YAPS how far the robot's origin is above the carpet when its wheels touch. YAPS doesn't read it from `robot.xml`, and uses 0 if you leave it out. The robot then sits too low or too high, with no error, and one that sits too low can drag on the carpet and barely move. cad2yaps prints the line to copy, and the web page shows it. If you see no line, the height is 0 and you don't need one. The number is negative when the origin is below the wheels, as in this test robot. It is measured from the wheels in your CAD, so it is wrong if you left them out. If a mechanism hangs lower than the wheels, it is measured from that.
- **Your drivetrain** goes in `RobotSimConfig`: wheels, motors, gearing and current limits. For the drive motors, cad2yaps can print the line to add: `--drive swerve=KrakenX60Foc,6.75` gives `.withDriveMotor(DCMotor.getKrakenX60Foc(1)).withGearing(6.75)`. The number is the motor turns for one turn of the wheel. The motors are [the same as for mechanisms](#run-your-own-mechanism-code). Without this line, YAPS uses exactly these: a Kraken X60 with FOC and 6.75. YAPS doesn't simulate the turning motors. It turns the wheels to their angles at once. YAPS has only four-wheel swerve. A tank drive that never steers its wheels slides sideways too easily there. The mass comes from `robot.xml`, so `withMass` has no effect.
- **Commands** are signal values, the same numbers your robot code uses. Ratios, directions and zero offsets are already built in. `signals.json` lists the signals and their joints. A joint can move less than its signal: here each of the two stages moves half of the 0.3 m, and sags about 5 mm.
- **Starting values:** send each signal's `start` value before the first step. MuJoCo starts every command at 0, so a mechanism with a zero offset would move to 0 on its own.
- **Robot code** can run the four drive modules in YAPS, and [your mechanisms](#run-your-own-mechanism-code) too.
- **Works with** game pieces (`withGamePieceCount`), obstacles (`withObstacles`) and every field, such as the 2026 field with `withSeasonField("rebuilt")`.
- **Doesn't work with** more than one robot, or `withHeadless`. YAPS stops with an error that gives the reason.
- **Climbing:** the 2026 Towers are solid boxes unless you ask for steel rungs with [`ClimbDetail.HIGH_FIDELITY`](https://github.com/Yet-Another-Software-Suite/YAPS/blob/02ccb52/docs/api-reference/arena-field-config.md#climbdetail). Give the mechanism that lifts the robot [its real motors](#run-your-own-mechanism-code). Without them, it can be far stronger or weaker than yours. In our test, a robot that climbed with a 120 A limit stayed on the floor with 40 A. YAPS has no ratchet, so a robot that hung on its motors fell when they got 0 volts. Use [`--openings`](#openings) for the hook, or it is a solid block. Read about [collision shapes and bumpers](#what-is-not-real-yet) before you trust a climb.

### Openings

Normally, each mechanism is one solid shape, as if wrapped tightly in plastic, and a hook can't go around anything. Name the signal of the mechanism that hooks or grabs to keep its real openings:

```bash
uvx --python 3.12 --from "cad2yaps @ https://github.com/FRC1076/cad2yaps/archive/main.zip" cad2yaps <cad2ascope robot folder> -o out --openings climber
```

Every piece of CAD in it then gets its own shape. A piece with an opening of its own, like a hook cut from one plate or a closed frame, is cut into a few simpler shapes. In YAPS 0.12.0, this repo's test robot with such a hook on its elevator lifted itself 0.42 m on a steel bar. Without the option it couldn't get the bar into the hook.

- **Use it only where you need it.** It takes longer to convert, and YAPS runs slower. On one robot, the climber took about 5 seconds longer on an old computer and got 19 shapes. The chassis took about 35 seconds and got 200, and YAPS then ran at 10 times real time instead of 14.
- **For the chassis,** use `--openings chassis`. Something can then swing in over the frame.
- **Left out:** pieces shorter than 4 cm, like screws. There are at most 200 shapes for one mechanism or for the chassis, and the biggest pieces come first. cad2yaps says what it left out.
- **Not exact:** the shapes follow a round opening only roughly, and a small opening in a big piece can stay filled. So can a pocket with a bottom, like a bucket. To see them, convert with `--visual` and press **3** and **2** [in the viewer](#on-your-computer).
- **On the web page,** open "Does something hook or grab?" in step 2 and tick the parts.

### Run your own mechanism code

With `setMotorCommand`, the mechanism just goes where you say. With `--motor`, your robot code gives the motors a voltage and reads their encoder, as on the real robot. The mechanism has to fight gravity, and it drains the battery.

The CAD doesn't say which motors you have, so tell cad2yaps for each signal: how many motors and which kind, the gear reduction (motor turns for one turn of the spool, arm or wheel), and the radius of the spool, sprocket or pulley. Measure where the rope, chain or belt wraps around, and take half of that diameter. For a sprocket or pulley, use the pitch diameter from its product page. The radius is in meters, or give a unit, like `0.9in` or `23mm`. Something that turns, like an arm or a flywheel, has no radius. These numbers are only examples:

```bash
uvx --python 3.12 --from "cad2yaps @ https://github.com/FRC1076/cad2yaps/archive/main.zip" cad2yaps <cad2ascope robot folder> -o out --robot-mass 52 --motor elevator=2xKrakenX60Foc,10,0.0229 --motor wrist=1xKrakenX60Foc,50
```

It prints a line of Java for each one. The motors it knows are `KrakenX60`, `KrakenX60Foc`, `KrakenX44`, `KrakenX44Foc`, `Falcon500`, `Falcon500Foc`, `Minion`, `Neo`, `Neo2`, `Neo550`, `NeoVortex`, `CIM`, `MiniCIM`. The NEO V1.1 is `Neo`, because REV publishes the same numbers for it as for the V1. For any other motor, give only how many, like `wrist=1,50`, and change `MOTOR` in the line to yours. The ones with `Foc` are for code that turns on FOC. This example ran with this repo's test robot, converted without `--robot-mass`:

```java
double reduction = 10, radius = 0.0229; // the same numbers as in the command
MechanismMotor elevator =
    MechanismMotor.slide("elevator", "j_elevator_stage1", DCMotor::getKrakenX60Foc, 2, 10, Meters.of(0.01145));
MechanismMotor wrist =
    MechanismMotor.hinge("wrist", "j_wrist", DCMotor::getKrakenX60Foc, 1, 50);

RobotModel model =
    RobotModel.fromMjcf(Path.of("out/robot.xml"), "robot")
        .withOriginHeightMeters(-0.1000); // your robot's number, which cad2yaps prints
RobotSimConfig config =
    new RobotSimConfig()
        .withTrackWidth(Meters.of(0.60))
        .withRobotModel(model)
        .withMechanisms(elevator, wrist);

PIDController elevatorPid = new PIDController(60, 0, 0); // volts per meter
PIDController wristPid = new PIDController(20, 0, 0); // volts per radian
try (SimWorld world = new SimWorld(new SimWorldConfig(config))) {
  for (int i = 0; i < 150; i++) {
    double height = elevator.getState().rotorPositionRad() / reduction * radius;
    double angle = wrist.getState().rotorPositionRad() / 50;
    elevator.setVoltage(elevatorPid.calculate(height, 0.3));
    wrist.setVoltage(wristPid.calculate(angle, 0.5));
    world.simIterate(); // 20 ms
  }
  System.out.println(elevator.getState().rotorPositionRad() / reduction * radius); // 0.299
}
```

- **YAPS version:** this needs YAPS 0.12.0 or later.
- **The last number in the line** can differ from yours. YAPS counts in the movement of one joint, and here the first stage moves half as far as the elevator, so 0.0229 became 0.01145. In your robot code, keep your real numbers.
- **Directions and zero:** positive volts make the signal rise, and the rotor reads 0 where the signal is 0.
- **TalonFX or SPARK:** use `withAdapter` in place of `setVoltage`, so that your motor controller's own code runs the motor. YAPS explains it in [MechanismMotor](https://github.com/Yet-Another-Software-Suite/YAPS/blob/02ccb52/docs/api-reference/mechanism-sim.md).
- **Current limit:** add `withStatorCurrentLimit`, with the number from your motor controller's settings. Without it, YAPS allows 120 A for each motor.
- **Rotor inertia:** a motor's rotor is light, but it spins so much faster than the mechanism that it can matter more than the elevator's own weight. We found no published number for FRC motors, so cad2yaps guesses 0.00005 kg m² unless you use `--rotor-inertia`.
- **`cad2yaps-drive` can't drive a robot with motors.** Convert the robot a second time without `--motor` for that.
- **On the web page,** step 4 asks for the same numbers, with the diameter instead of the radius. It guesses the kind of motor from the part names in your CAD, but it has only seen real exports with Kraken X60, Kraken X44 and CIM motors, so check it. The drivetrain is there too. The zip then has both robots: `robot.xml` with sliders, for MuJoCo's viewer and `cad2yaps-drive`, and `robot-motors.xml` for YAPS.

## What is not real yet

- **Motors.** Without `--motor`, the gains and motor inertia are placeholders: every mechanism follows its command about equally fast, with no limit on force. With it, the motor's strength, speed and current come from WPILib's numbers in YAPS, but the rotor inertia is a guess and there is no friction in the gearbox.
- **Collision shapes.** The chassis is one solid shape, and so is each mechanism, as if wrapped tightly in plastic. That fills every gap and opening. An intake can't hold a game piece, a hook can't go around a bar, and something that should swing in over the frame hits an invisible wall. [`--openings`](#openings) keeps the openings of the parts you name. Mechanisms don't collide with each other or with the chassis.
- **Bumpers.** They are there only if they are in your CAD. Without them, the robot fits through gaps that the real one may not.
- **Wheels.** The chassis slides on its hull. YAPS or `cad2yaps-drive` does the driving. The bottom 2 cm of the chassis touches only the floor in `robot.xml`, so the CAD's wheels don't drag in a simulator that adds its own.

## Work on the code

To change cad2yaps, you need a copy of its code. You don't need Git to get one: on [its GitHub page](https://github.com/FRC1076/cad2yaps), choose **Code > Download ZIP**, unzip it, and open a terminal in the unzipped folder (the one with `pyproject.toml`). There, `uv run` uses your copy:

```bash
uv run cad2yaps <cad2ascope robot folder> -o out
```

```bash
uv run --extra drive cad2yaps-drive out
```

## The web page

The page is `web/`. The look it shares with the other cad2 tools (`theme.css`, `mechanisms.js` and `fonts/`) isn't here: `scripts/build-web.py` copies it from the cad2ascope version pinned in `pyproject.toml`. To change it, change cad2ascope, then pin the release that has the change. `cover.svg` and `icon.svg` (the icon in browser tabs) are placeholder drawings for a student to replace. `web/count.js` counts how the page gets used, only on yaps.cad2tools.org, and [cad2tools.org/privacy](https://cad2tools.org/privacy) lists everything it counts. Add new things there first, and never put a name from someone's CAD in an `id` or `class`, because Cloudflare's visit counter reports those. `src/cad2yaps/web.py` runs under [Pyodide](https://pyodide.org) (Python in the browser). Building the page does need Git, and a copy made with `git clone`. To build and try it:

```bash
uv run --all-extras python scripts/build-web.py
```

```bash
uv run python -m http.server 8765 -d _site
```

Then open http://localhost:8765. The first build compiles one library, which takes a few minutes. `.github/workflows/pages.yml` publishes the page when `main` changes. The page contains cad2yaps's Python code.

Robot models contain team CAD. Never commit them here.

## AI assistance

cad2yaps was built by [FRC Team 1076 PiHi Samurai](https://github.com/FRC1076) using [Claude Code](https://claude.com/claude-code). It is released under a [BSD 3-Clause license](LICENSE), and is free for any team to use. Please don't use cad2yaps if you're uncomfortable using tools built with AI assistance.
