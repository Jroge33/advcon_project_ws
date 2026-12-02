# Torque-based speed control of a TurtleBot 4

This ME7673 project studies how sliding-mode control (SMC) and proportional–integral
control (PI) track straight-line speed under a braking disturbance. It narrows
the midterm proposal's planar trajectory-tracking study to forward motion
and chassis pitch. A standalone nonlinear model tests the effect of pitch
feedback. An effort-actuated Gazebo model tests braking disturbance rejection.

To run the project, start with [Setup](#setup), then choose the
[standalone Python experiments](#straight-line-torque-controller-experiment) or the
[matched Gazebo comparison](#run-the-comparison). The main comparison figure can
also be [regenerated from the saved data](#regenerate-the-main-figures) using Python.

The final presentation is in [`presentation/`](presentation) as a
[PDF](presentation/TurtleBot_4_Torque_Control.pdf) and a
[PowerPoint file](presentation/TurtleBot_4_Torque_Control.pptx).

## Setup

Clone the repository and run the commands from its root.

```sh
git clone https://github.com/Jroge33/advcon_project_ws.git
cd advcon_project_ws
```

### Python environment

Use Python 3.11 or newer for the standalone simulations and plots, including
plots from saved Gazebo data. Create and activate a virtual environment, then
install the dependencies listed in [`sim/requirements.txt`](sim/requirements.txt).

```sh
python3 -m venv .venv
. .venv/bin/activate
python3 -m pip install -r sim/requirements.txt
```

On Windows, activate the environment with `.venv\Scripts\activate`. Use
`py` or `python` in place of `python3` if `python3` is not found.

### Gazebo on an Apple Silicon Mac

For new Gazebo simulations, use the ARM64 Ubuntu image in
[`sim/Dockerfile`](sim/Dockerfile). It supplies ROS 2 Jazzy and Gazebo Harmonic.
With Homebrew installed, run these commands from the repository root.

```sh
brew install colima docker docker-buildx
colima start turtlebot4 --vm-type vz --cpu 4 --memory 6 --mount "$PWD:w" \
  --ssh-config=false --activate=false
DOCKER_CONTEXT=colima-turtlebot4 "$(brew --prefix)/lib/docker/cli-plugins/docker-buildx" \
  build --load -t advcon-turtlebot4:jazzy sim
```

The `colima-turtlebot4` context is used by the Gazebo commands below. The
container mounts the repository at `/workspace`, so files written to
`results/` appear on the host. If the VM is stopped in a later session,
start the existing profile with `colima start turtlebot4`.

### Gazebo on Ubuntu or Windows

These steps have not been tested on Ubuntu or Windows. See [AI use and contributions](#ai-use-and-contributions).

The same image builds on x86-64 and ARM64 hosts. On Ubuntu, install
[Docker Engine](https://docs.docker.com/engine/install/ubuntu/). On Windows,
install [Docker Desktop](https://docs.docker.com/desktop/setup/install/windows-install/)
with the WSL 2 backend. On Windows, run every command in this README from an
Ubuntu terminal under WSL, because the commands use bash syntax.

Build the image and create a Docker context with the name used below, so
the Gazebo commands work unchanged. On Ubuntu, add your user to the `docker`
group or prefix the Docker commands with `sudo`.

```sh
docker build -t advcon-turtlebot4:jazzy sim
docker context create colima-turtlebot4 --docker "host=unix:///var/run/docker.sock"
```

On any platform, check that the image can run the project script.

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py --help
```

### Regenerate the main figures

Run these commands with the Python environment active. The first command
regenerates the original Gazebo plot and metrics from the four saved runs.
The second regenerates the standalone pitch-feedback plot and CSVs.

```sh
python3 sim/compare_controllers.py results/controller_comparison
python3 sim/compare_pitch_feedback.py --output results/pitch_feedback
```

To regenerate the rolling-resistance figure, run the four
[rolling-resistance cases](#compensate-for-rolling-resistance) and use the
plotting command in that section.

## Model and stability analysis

The state is $(x,v,\phi,q)$ with axle displacement $x$, forward speed $v$, pitch
$\phi$ measured from the settled pose, and pitch rate $q$. Positive pitch moves an
elevated COM forward. The control input is total wheel torque $u=\tau_L+\tau_R$,
with both wheels receiving $u/2$. The tracked output is $v$. The reduced model assumes
level ground, rolling wheels, a rigid chassis and payload, and continuous ground
contact near trim. It omits yaw, roll, drivetrain dynamics, and longitudinal drag.

| Reduced-model parameter | Value | Basis |
|---|---:|---|
| Effective forward mass $M$ | 5.688 kg | 5.488 kg CAD assembly plus 0.20 kg reflected wheel inertia |
| Pitching chassis mass $m$ | 4.978 kg | CAD mass after subtracting components represented separately in Gazebo |
| Chassis-only COM up $h$ and forward $d$ | 0.3252 m, 0.02554 m | CAD mass split at the nominal axle geometry |
| Chassis pitch inertia $I$ about axle | 1.716 kg·m² | CAD axle moment with separately modeled parts removed, rounded |
| Drive-wheel radius $r$ | 0.03575 m | Create 3 simulator geometry |
| Support stiffness $k$ and damping $c$ | 40 N·m/rad, 9 N·m·s/rad | Provisional, uncalibrated |
| Per-wheel controller limit | ±0.30 N·m | Simulation assumption |

For the full CAD selection, the nominal COM is 0.29492 m above and 0.02339 m
ahead of the axle. The Gazebo controller adjusts the chassis COM coordinates
to its measured settled pitch before evaluating the reduced equations.

### Derivation

Define $a(\phi)=d\cos\phi+h\sin\phi$ and $b(\phi)=h\cos\phi-d\sin\phi$.
The chassis COM is at $(x+a,b)$ relative to the nominal axle height. Its
longitudinal velocity is $v+bq$ and its vertical velocity is $-aq$.
Including reflected wheel inertia in $M$ and using axle-referenced $I$ gives
the kinetic energy and effective potential

$$
T=\tfrac12 M v^2+mbvq+\tfrac12 Iq^2,
\qquad U=mg(b+d\phi)+\tfrac12 k\phi^2.
$$

The linear term in $U$ represents the local support preload that balances gravity
at the settled pose. The generalized forces are $u/r$ in translation and $-u-cq$
in pitch. The $-u$ term is the motor reaction on the chassis. Applying the
Euler–Lagrange equations yields $\dot x=v$, $\dot\phi=q$, and

$$
\begin{bmatrix}M&mb\\mb&I\end{bmatrix}
\begin{bmatrix}\dot v\\\dot q\end{bmatrix}=
\begin{bmatrix}u/r+ma q^2\\-u+mg(a-d)-k\phi-cq\end{bmatrix}.
$$

The mass determinant is $\Delta=MI-m^2b^2$. Since $b^2\le h^2+d^2$,
the default determinant has a lower bound of approximately 7.12 (in SI units).
The code checks positive definiteness before running. Inverting this matrix gives
$\dot v=f_v+g_v u$ with $g_v=(I/r+mb)/\Delta>0$ for these parameters.

### Open-loop equilibria and pitch dynamics

With zero torque and zero disturbance, equilibria have $v=q=0$ and solve
$mg(a-d)-k\phi=0$. The bound $k>mg\sqrt{h^2+d^2}$ makes the right-hand side
strictly decreasing, so $\phi=0$ is the unique pitch equilibrium of these equations.
Every $x$ is allowed. The no-drag linearization has a stable pitch pair from

$$
(I-m^2h^2/M)\ddot\phi+c\dot\phi+(k-mgh)\phi=0.
$$

It also has two zero eigenvalues associated with translation. A small initial
velocity at $\phi=q=0$ persists and causes unbounded position drift, so an
individual fixed-position open-loop equilibrium is unstable. The reduced pitch
mode decays locally, with poles $-3.58\pm2.52j\,\mathrm{s^{-1}}$ for the
default parameters.

On ideal speed tracking at constant reference speed, eliminating wheel torque
gives pitch inertia $I+rmh$ in place of $I-m^2h^2/M$. Since both $c$ and $k-mgh$
are positive here, the linearized internal pitch dynamics are locally
asymptotically stable, with poles $-2.54\pm2.68j\,\mathrm{s^{-1}}$.
During ramps, reference acceleration forces this mode.
This local result assumes continuous contact and feasible actuator torque.

### Sliding-mode torque law

Let $s=v-v_r$, $V=s^2/2$, $K=3\,\mathrm{s^{-1}}$, and
$\epsilon=0.01\,\mathrm{m/s}$. With matched acceleration residual $w$,
request total torque

$$
u=\frac{\dot v_r-f_v-Ks-\eta\operatorname{sat}(s/\epsilon)}{g_v}.
$$

For continuous-time feedback and feasible torque, substitution gives
$\dot V=-Ks^2-\eta s\operatorname{sat}(s/\epsilon)+sw$. If
$|w|\le\bar w<\eta$, then outside the boundary layer
$\dot V\le-Ks^2-(\eta-\bar w)|s|<0$. Inside the layer the scalar error has
ultimate bound $\bar w/(K+\eta/\epsilon)$, with nominal convergence to zero.
The Python disturbance case uses $\eta=\bar w+0.12\,\mathrm{m/s^2}$.
The Gazebo run uses $\eta=0.45\,\mathrm{m/s^2}$ as a tuning value. Its measured
response includes sampling, filtering, and contact mismatch, and no bound on
all those residuals has been established. The Lyapunov result applies to
forward speed error in the reduced model under its stated assumptions.

## Optional stock TurtleBot 4 demo

After [Gazebo setup](#gazebo-on-an-apple-silicon-mac), launch the stock
velocity-commanded simulator from the repository root. The project’s
wheel-torque experiments launch their own Gazebo world.

```sh
docker --context colima-turtlebot4 run -d --init --name advcon-turtlebot4 \
  -p 127.0.0.1:6080:6080 -v "$PWD:/workspace" advcon-turtlebot4:jazzy
```

Open [Gazebo in your browser](http://localhost:6080/vnc.html?autoconnect=1&resize=scale).
The desktop endpoint is bound to localhost. The default world is `maze`. Set
`-e TB4_WORLD=warehouse` on the `docker run` command to change worlds.

Check the sim clock and the robot's odometry from a second terminal:

```sh
docker --context colima-turtlebot4 exec advcon-turtlebot4 bash -c \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /clock --once'
docker --context colima-turtlebot4 exec advcon-turtlebot4 bash -c \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /odom --once'
```

The simulated robot starts docked. To try a short drive, enter the container:

```sh
docker --context colima-turtlebot4 exec -it advcon-turtlebot4 bash
source /opt/ros/jazzy/setup.bash
ros2 action send_goal /undock irobot_create_msgs/action/Undock '{}'
ros2 topic pub --times 80 -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{twist: {linear: {x: 0.10}}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped '{}'
```

Use `docker --context colima-turtlebot4 logs -f advcon-turtlebot4` to watch
startup. Use `docker --context colima-turtlebot4 stop advcon-turtlebot4` to stop
the sim and `docker --context colima-turtlebot4 start advcon-turtlebot4` to resume
with the same configuration.

## Simulation code

| File | Responsibility |
|---|---|
| [`sim/controllers.py`](sim/controllers.py) | Sliding-mode and PI wheel-torque laws |
| [`sim/model.py`](sim/model.py) | Reduced-order translation and pitch dynamics |
| [`sim/straight_line.py`](sim/straight_line.py) | Standalone Python experiment and shared speed reference |
| [`sim/compare_pitch_feedback.py`](sim/compare_pitch_feedback.py) | Standalone comparison of PI and SMC with fixed or live pitch inputs |
| [`sim/check_caster_contact.py`](sim/check_caster_contact.py) | Gazebo experiment, controller gains, and data collection |
| [`sim/compare_controllers.py`](sim/compare_controllers.py) | Metrics and plots from Gazebo run data |
| [`sim/compare_rolling_resistance.py`](sim/compare_rolling_resistance.py) | Metrics and plot for the rolling-resistance comparison |

Git tracks the three main comparison figures, the CSV data for the original
Gazebo comparison, and the reduced-model off-reference run. The commands
below regenerate the other CSVs locally. Generated presentation files are
stored in `output/`.

## Straight-line torque-controller experiment

This standalone experiment integrates the nonlinear forward–pitch equations
with both wheels receiving equal torque. It runs with Python 3.11+ and does
not require Gazebo or ROS. It starts at 4° pitch, ramps to 0.18 m/s over 3 s,
holds that speed for 4 s, then ramps back to rest. The controller samples
every 2 ms and holds each torque constant until the next sample.

```sh
python3 sim/straight_line.py --output results/straight_line_cad
python3 sim/straight_line.py --initial-speed 0.09 --output results/straight_line_cad_off_reference
python3 sim/straight_line.py --acceleration-disturbance 0.04 --output results/straight_line_cad_disturbed
```

Each run writes a plot and CSV to its output directory. The disturbance case
adds a bounded 1 Hz residual to the forward acceleration equation, in m/s².
The off-reference case starts at 4° pitch and 0.09 m/s against a stationary
reference. The sampled simulation applies a per-wheel torque limit and records
clipped commands.

### Test the effect of pitch feedback

Start the same nonlinear plant at 4° pitch, zero speed, and zero pitch rate.
Run PI and two versions of SMC with the standard speed reference, 100 Hz
controller updates, 2 ms integration steps, and a ±0.30 N·m limit per wheel.
Use the original Gazebo gains in each controller. There is no injected brake
pulse or rolling resistance in this test.

The fixed-model SMC evaluates its acceleration model at zero pitch and pitch
rate. It uses the actual forward speed for feedback. The pitch-aware SMC
evaluates the model using the current pitch and pitch rate. Both drive the
same nonlinear plant. The comparison reports speed error and wheel torque
in the first second, along with full-run RMS error.

```sh
python3 sim/compare_pitch_feedback.py
```

The script writes the trajectories, metrics, and comparison plot to
`results/pitch_feedback/`.
See the [pitch-feedback results](#standalone-pitch-feedback-comparison).

## Gazebo torque-control experiments

Gazebo uses the Create 3 geometry and a rigid-body representation of the
modified assembly. The CAD assembly mass is 12.099 lb, with a nominal center
of mass 0.29492 m above and 0.02339 m ahead of the drive axle. Use
`--com-forward` to override the longitudinal offset.

To verify direct wheel effort on the same model, run the equal-torque pulse:

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
  --torque-pulse --output results/torque_pulse_004
```

In this mode, Gazebo applies 0.04 N·m to each wheel for 0.50 simulated seconds
and then receives zero torque commands. The velocity controller is disabled.
The pulse run records commanded torque, wheel angular velocity, and base pose.

Run the same speed ramp using closed-loop sliding-mode wheel torque:

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
  --smc --output results/gazebo_smc
```

The effort-only controller runs at 100 Hz of simulation time. It estimates
forward speed and pitch rate from Gazebo pose and uses pitch relative to the
settled pose. The nominal model uses the CAD-derived sprung mass, axle inertia,
and offset COM. Its assumed support stiffness and damping are 40 N·m/rad and
9 N·m·s/rad. The switching gain is an initial tuning value of 0.45 m/s², with
0.01 m/s boundary-layer width and a simulated 0.30 N·m per-wheel limit. The
run writes speed, pitch, and wheel torque to `tracking.csv`.

### PI baseline and braking disturbance

Both controllers use the same Gazebo plant, speed reference, pose feedback,
100 Hz update rate, and ±0.30 N·m per-wheel command limit. The PI baseline
uses nominal acceleration feedforward, per-wheel gains of $K_p=0.90$ and
$K_i=2.50$ in SI units, and freezes the integral if the error would drive a
saturated command further into its limit. Gains were checked on the nominal
ramp and held fixed during the disturbance runs.

The disturbed cases add −0.025 N·m per wheel from 5.00 to 5.50 s, after applying
the actuator command limit. This models a braking disturbance at the wheel
joints. The CSV logs separate controller effort, disturbance, and net torque.
Recovery is the time after the pulse until speed stays within 0.01 m/s of
the reference for 0.25 s during the hold.

#### Controller block diagrams

```mermaid
flowchart LR
    subgraph smc["Sliding-mode control"]
        direction TB
        SRef["Speed and acceleration reference"]
        SErr["Sliding variable s = v − vᵣ"]
        SReach["Reaching law −Ks − η sat(s/ε)"]
        SModel["Forward model fᵥ and gᵥ"]
        SInv["Model inversion and split into<br/>equal wheel torques"]
        SLimit["Per-wheel torque limit"]
        SBot["Gazebo robot"]
        SFeedback["Pose-derived speed, pitch, and pitch rate"]

        SRef -->|desired speed| SErr --> SReach --> SInv
        SRef -->|desired acceleration| SInv
        SModel --> SInv --> SLimit -->|wheel torque| SBot
        SBot -->|pose| SFeedback
        SFeedback -->|speed| SErr
        SFeedback -->|pitch and pitch rate| SModel
    end

    subgraph pi["PI with acceleration feedforward"]
        direction TB
        PRef["Speed and acceleration reference"]
        PErr["Speed error e = vᵣ − v"]
        PProp["Proportional correction Kₚe"]
        PInt["Integral correction Kᵢ∫e dt"]
        PFeed["Feedforward from nominal torque gain"]
        PSum["Sum per-wheel torque"]
        PLimit["Per-wheel torque limit"]
        PBot["Gazebo robot"]
        PFeedback["Pose-derived speed"]

        PRef -->|desired speed| PErr
        PErr --> PProp --> PSum
        PErr --> PInt --> PSum
        PRef -->|desired acceleration| PFeed --> PSum
        PSum --> PLimit -->|wheel torque| PBot
        PLimit -. saturation status for anti-windup .-> PInt
        PBot -->|pose| PFeedback -->|speed| PErr
    end
```

Both loops track forward speed. SMC uses live pitch and pitch rate to update
the forward-acceleration model before calculating torque. PI uses the torque
gain evaluated at the settled pitch for feedforward. In the disturbance runs,
the brake torque is added to each wheel after the command limit.

#### Run the comparison

After [Gazebo setup](#gazebo-on-an-apple-silicon-mac), run the four fresh
simulations below. Activate the Python environment for the plotting step.
These runs write to a separate directory from the saved comparison.

```sh
(
  set -e
  output=results/controller_comparison_replay
  for controller in smc pi; do
    docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
      advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
      "--$controller" --output "$output/${controller}_nominal"
    docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
      advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
      "--$controller" --brake-disturbance \
      --output "$output/${controller}_disturbed"
  done
  python3 sim/compare_controllers.py "$output"
)
```

The comparison script reads the CSV logs from all four case directories and
writes `metrics.csv` and
`comparison.png` in `results/controller_comparison_replay/`.

### Tune the SMC switching gain

Use `--smc-switching-gain` to try a different $\eta$ in m/s². The default is
0.45 m/s², as used for the published comparison. Omit `--brake-disturbance`
for a nominal run. With the pulse enabled, use `--brake-torque` to try a
different braking magnitude in N·m per wheel. The default pulse is 0.025 N·m
per wheel and lasts 0.5 s.

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
  --smc --smc-switching-gain 0.75 --brake-disturbance \
  --output results/smc_tuning/disturbed_0.75
```

In a Gazebo sweep from 0.30 to 0.90 m/s², 0.75 m/s² was the lowest tested
gain that stayed inside the ±0.01 m/s speed-error band during the standard
pulse. At that gain, peak error was 0.0098 m/s and peak commanded torque was
0.0551 N·m per wheel. With a 0.035 N·m pulse, 0.75 m/s² returned to the band
by the end of the pulse. Increasing the gain to 0.90 m/s² reduced the peak
error on that stronger pulse from 0.0132 to 0.0113 m/s and increased peak
commanded torque from 0.0568 to 0.0672 N·m per wheel. These measurements come
from one run per setting and pulse magnitude.

### Tune the SMC boundary-layer width

Use `--smc-boundary-layer` to set $\epsilon$ in m/s. Hold the switching gain
at 0.75 m/s² and compare widths of 0.010, 0.0125, and 0.015 m/s. The recovery
criterion stays at ±0.01 m/s for every width.

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
  --smc --smc-switching-gain 0.75 --smc-boundary-layer 0.0125 --brake-disturbance \
  --output results/smc_boundary_layer/standard_0.0125
```

For the stronger pulse, add `--brake-torque 0.035`. For a nominal run, omit
`--brake-disturbance`. Use a separate output directory for each run.

The sweep kept $K=3\,\mathrm{s^{-1}}$ and used the sum of absolute changes
in commanded wheel torque over the first 0.75 s after the pulse as a measure
of torque variation. With the stronger pulse, increasing the width from
0.010 to 0.0125 m/s reduced that variation by 31%, increased peak speed error
from 0.0137 to 0.0160 m/s, and increased recovery time from 0 to 0.03 s.
The default width remains 0.010 m/s.

### Compensate for rolling resistance

The nominal Gazebo hold required about 0.0165 N·m per wheel at 0.18 m/s.
Balancing that torque against the drive-wheel radius gives an effective
longitudinal resistance of about 0.923 N. With compensation enabled, the
SMC model adds a force of $-R\tanh(v/0.01)$, where $R$ is the estimated
resistance in newtons and $v$ is the measured speed in m/s. The force
opposes motion and goes to zero at rest.

```sh
run_smc() {
  case_name=$1
  shift
  docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
    advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
    --smc --output "results/smc_rolling_resistance/$case_name" "$@"
}

run_smc original_nominal &&
run_smc compensated_nominal --smc-rolling-resistance &&
run_smc original_disturbed --brake-disturbance &&
run_smc compensated_disturbed --smc-rolling-resistance --brake-disturbance &&
python3 sim/compare_rolling_resistance.py results/smc_rolling_resistance
```

Activate the Python environment for the last command. It writes the
comparison figure and metrics to `results/smc_rolling_resistance/`.

Use `--smc-rolling-resistance NEWTONS` to supply a different estimate. Omit
the option to reproduce the original controller. Add `--brake-disturbance`
to test the same model with the braking pulse.

See the [rolling-resistance results](#rolling-resistance-compensation).

### Watch a controller run live

Run this from the repository root with the Colima VM and the simulation image
available.

```sh
docker --context colima-turtlebot4 run --rm --init -it \
  -p 127.0.0.1:6081:6080 -v "$PWD:/workspace" advcon-turtlebot4:jazzy \
  xvfb-run -a -s "-screen 0 1280x800x24 +extension GLX" \
  bash sim/launch-desktop.sh python3 -u -B sim/check_caster_contact.py \
  --smc --gui --output results/gazebo_smc_live
```

Open [the live Gazebo viewer](http://localhost:6081/vnc.html?autoconnect=1&resize=scale)
and click **Play** in the upper-left of Gazebo. At the configured target of
0.8× real time, the experiment takes about 20 seconds. Rendering can slow it
down. The viewer stays open after the CSV is saved. Press **Ctrl+C** in the
terminal to close it.

Use `--pi` for the PI run and add `--brake-disturbance` to either controller
to watch the braking test. Choose a separate `--output` directory for each run
you want to keep. Gazebo displays the stock Create 3 geometry with the
modified robot's CAD mass properties. The camera mast is represented in the
chassis inertia and center of mass.

## Results

### Original Gazebo braking comparison

![Gazebo comparison showing nominal and disturbed speed and commanded wheel torque](results/controller_comparison/comparison.png)

| Gazebo metric | SMC | PI |
|---|---:|---:|
| Nominal RMS speed error | 0.0041 m/s | 0.0023 m/s |
| Disturbed RMS speed error | 0.0066 m/s | 0.0050 m/s |
| Peak speed error during the pulse and recovery | 0.0324 m/s | 0.0234 m/s |
| Post-pulse recovery | 0.15 s | 0.48 s |
| Peak commanded torque per wheel, disturbed | 0.0394 N·m | 0.0478 N·m |

PI had the smaller braking dip and overshot after the pulse. The original SMC
returned to the recovery band sooner and requested less peak torque. Both
used the same speed reference, braking pulse, and torque limit, with
pose-derived feedback. Neither controller saturated. The standard speed
ramp barely excited pitch, so the braking comparison primarily measured
disturbance rejection. The standalone experiment below starts at a 4° tilt
to test what pitch feedback adds. [Run the matched comparison](#run-the-comparison).

### Standalone pitch-feedback comparison

In the separate standalone test, all three controllers started at 4° pitch
and zero forward speed on the same nonlinear plant. The two SMC versions
used the same gains. The fixed-model version evaluated its acceleration
model at the settled pose, while the pitch-aware version used live pitch
and pitch rate.

![First-second speed error, pitch, and wheel torque for PI and both SMC variants from a 4° initial tilt](results/pitch_feedback/comparison.png)

| Controller | Peak speed error (m/s) | RMS speed error (m/s) | Peak torque per wheel (N·m) |
|---|---:|---:|---:|
| PI | 0.01383 | 0.00742 | 0.01435 |
| Fixed-model SMC | 0.00613 | 0.00248 | 0.02088 |
| Pitch-aware SMC | 0.00019 | 0.00008 | 0.02732 |

The table covers the first second. Live pitch feedback reduced peak speed
error by about 97% relative to fixed-model SMC. It allowed the controller to
apply corrective torque while the initial speed error was still zero. The
pitch-aware version used more peak torque, and all three stayed within the
torque limit. This comparison isolates pitch feedback under exact measurements,
matched dynamics, and continuous ground contact. [Regenerate the pitch-feedback plot](#test-the-effect-of-pitch-feedback).

The separate [off-reference run](results/straight_line_cad_off_reference/straight_line.png)
started at both 4° pitch and 0.09 m/s against a stationary reference. It had
0.00776 m/s full-run RMS speed error and 0.0556 N·m peak torque per wheel.

### Rolling-resistance compensation

This follow-up compared the original and compensated SMC at the same gains,
speed reference, disturbance, and torque limit. The compensation used a
0.923 N resistance estimate from the nominal Gazebo hold.

![Gazebo speed and wheel torque during nominal and disturbed holds for the original and compensated SMC](results/smc_rolling_resistance/comparison.png)

| Gazebo metric | Original SMC | Compensated SMC |
|---|---:|---:|
| Mean hold speed against a 0.18000 m/s target | 0.17522 m/s | 0.17984 m/s |
| Nominal RMS speed error | 0.00410 m/s | 0.00083 m/s |
| Peak speed error during the pulse and recovery | 0.0324 m/s | 0.0097 m/s |
| Post-pulse recovery | 0.15 s | 0.00 s |
| Peak commanded torque per wheel, disturbed | 0.0394 N·m | 0.0496 N·m |

The compensation supplied most of the holding torque at the reference speed,
reducing the steady deficit and the braking dip. The compensated case met the
0.25 s recovery dwell starting at pulse release. It requested more peak
torque and stayed within the command limit. These measurements are from one
run per controller and condition. [Run the resistance comparison](#compensate-for-rolling-resistance).

## AI use and contributions

### Tools used

- **OpenAI Codex** (coding agent)
- **Claude Code** (coding agent)

### What AI was used for

| Area | AI use |
| --- | --- |
| Code | Codex helped to debug parts of the simulation and plotting code in [`sim/`](sim) to my specifications. |
| Theory | Explaining concepts, checking derivations against the literature, and suggesting textbook references for the stability analysis and the friction model. |
| README | Refining the wording and organization. Claude Code checked the reference details. |
| Setup instructions | Claude Code wrote the [Ubuntu and Windows setup instructions](#gazebo-on-ubuntu-or-windows) and the Windows notes in [Python environment](#python-environment). Those instructions have not been tested on Ubuntu or Windows. |
| Slides | Claude Code was used to apply the ICORE template to the background of my slides. |

### My contributions

- **Model:** the Euler–Lagrange derivation of the forward–pitch equations, including the forward COM offset and the caster support.
- **Robot parameters:** the modified TurtleBot 4 CAD model and its mass properties.
- **Stability analysis:** the equilibria, linearization, zero dynamics, and the Lyapunov argument for the SMC with a boundary layer.
- **Controller design:** choosing SMC and the PI baseline, the sliding surface, and the gains.
- **Experiments:** the braking-pulse test, the 4° pitch test, rolling-resistance compensation, and the evaluation metrics.
- **Code:** writing the code myself and using AI to debug and write validation tests.
- **Results:** interpreting the figures and drawing the conclusions.

## References

- [R. Dhaouadi and A. Abu Hatab, "Dynamic modelling of differential-drive mobile robots using Lagrange and Newton-Euler methodologies: A unified framework," *Advances in Robotics & Automation*, 2(2), 1000107, 2013](https://doi.org/10.4172/2168-9695.1000107). Differential-drive dynamics.
- [J. Zhang, T. Zhao, B. Guo, and S. Dian, "Fuzzy fractional-order PID control for two-wheeled self-balancing robots on inclined road surface," *Systems Science & Control Engineering*, 10(1), 289–299, 2022](https://doi.org/10.1080/21642583.2021.2001768). Lagrange model of the translation–pitch dynamics. With zero slope, its Eqs. (7)–(8) are this project's equations of motion without the forward COM offset d and the caster support k, c. The paper writes body pitch as θ and the slope angle as φ.
- H. K. Khalil, *Nonlinear Systems*, 3rd ed., Prentice Hall, 2002. Linearization (§4.3),
  ultimate boundedness (§4.8), zero dynamics and minimum-phase systems (§13.2), and
  sliding mode control (§14.1).
- J.-J. E. Slotine and W. Li, *Applied Nonlinear Control*, Prentice Hall, 1991. Sliding
  surfaces (§7.1) and the boundary-layer approximation of switching control (§7.2).
- [H. Olsson, K. J. Åström, C. Canudas de Wit, M. Gäfvert, and P. Lischinsky, "Friction models and friction compensation," *European Journal of Control*, 4(3), 176–195, 1998](https://doi.org/10.1016/S0947-3580(98)70113-X). Smooth Coulomb friction model used for rolling-resistance compensation.
- K. J. Åström and T. Hägglund, *Advanced PID Control*, ISA, 2006 (ISBN 978-1-55617-942-6). Integrator windup and conditional-integration anti-windup used in the PI baseline.
- [iRobot Create 3 simulation model and wheel properties](https://github.com/iRobotEducation/create3_sim/tree/jazzy/irobot_create_common/irobot_create_description/urdf)
- [Gazebo Harmonic joint-force input](https://gazebosim.org/api/sim/8/jointforcecmdcomponent.html)
