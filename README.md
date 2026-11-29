# Torque-based speed control of a TurtleBot 4

This ME7673 project studies how sliding-mode control (SMC) and proportional–integral
control (PI) track straight-line speed under a braking disturbance. It narrows the
midterm proposal's planar trajectory-tracking study to longitudinal motion and pitch
so wheel torque and caster contact can be studied explicitly. Validation uses a
standalone nonlinear model and an effort-actuated Gazebo approximation of the modified
TurtleBot 4.

## Model and stability analysis

The state is $(x,v,\phi,q)$ with axle displacement $x$, forward speed $v$, pitch
$\phi$ measured from the settled pose, and pitch rate $q$. Positive pitch moves an
elevated COM forward. The control input is total wheel torque $u=\tau_L+\tau_R$,
with both wheels receiving $u/2$. The tracked output is $v$. The reduced model assumes
level ground, rolling wheels, a rigid chassis and payload, and continuous caster
contact near trim. It omits yaw, roll, drivetrain dynamics, and longitudinal drag.

| Reduced-model parameter | Value | Basis |
|---|---:|---|
| Effective forward mass $M$ | 5.688 kg | 5.488 kg CAD assembly plus 0.20 kg reflected wheel inertia |
| Pitching chassis mass $m$ | 4.978 kg | CAD mass minus the separately modeled wheels, wheel-drop links, and caster |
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
the reduced speed error under its assumptions. It does not certify Gazebo
contact, position tracking, or the independent pitch dynamics.

## TurtleBot 4 simulation on an Apple Silicon Mac

The simulator runs in an ARM64 Ubuntu container with ROS 2 Jazzy and Gazebo
Harmonic. On a Mac with Homebrew, install the container tools once:

```sh
brew install colima docker docker-buildx
colima start turtlebot4 --vm-type vz --cpu 4 --memory 6 --mount "$PWD:w" \
  --ssh-config=false --activate=false
```

Run the commands from this repository's root. Calling Homebrew's Buildx
binary directly avoids needing to edit your Docker configuration.

```sh
DOCKER_CONTEXT=colima-turtlebot4 "$(brew --prefix)/lib/docker/cli-plugins/docker-buildx" \
  build --load -t advcon-turtlebot4:jazzy sim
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

This is the stock velocity-commanded TurtleBot 4 setup. Direct wheel-torque
control for the project needs an effort-actuated simulator configuration.

## Simulation code

| File | Responsibility |
|---|---|
| [`sim/controllers.py`](sim/controllers.py) | Sliding-mode and PI wheel-torque laws |
| [`sim/model.py`](sim/model.py) | Reduced-order translation and pitch dynamics |
| [`sim/straight_line.py`](sim/straight_line.py) | Standalone Python experiment and shared speed reference |
| [`sim/caster_dynamics.py`](sim/caster_dynamics.py) | Standalone compliant-caster model replay using logged Gazebo torques |
| [`sim/check_caster_contact.py`](sim/check_caster_contact.py) | Gazebo experiment, controller gains, and data collection |
| [`sim/compare_controllers.py`](sim/compare_controllers.py) | Metrics and plots from Gazebo run data |

Git tracks the CSV data and figures for the four Gazebo comparison runs and
the reduced-model off-reference run. Other experiments generate local results
using the commands below. Generated presentation files are stored in `output/`.

## Straight-line torque-controller experiment

This standalone experiment integrates the nonlinear forward–pitch equations
with both wheels receiving equal torque. It runs with Python 3.11+ and does
not require Gazebo or ROS. It starts at 4° pitch, ramps to 0.18 m/s over 3 s,
holds that speed for 4 s, then ramps back to rest. The controller samples
every 2 ms and holds each torque constant until the next sample.

```sh
python3 -m pip install -r sim/requirements.txt
python3 sim/straight_line.py --output results/straight_line_cad
python3 sim/straight_line.py --initial-speed 0.09 --output results/straight_line_cad_off_reference
python3 sim/straight_line.py --acceleration-disturbance 0.04 --output results/straight_line_cad_disturbed
```

Each run writes a plot and CSV to its output directory. The disturbance case
adds a bounded 1 Hz residual to the forward acceleration equation, in m/s².
The off-reference case starts at 4° pitch and 0.09 m/s against a stationary
reference. The sampled simulation applies a per-wheel torque limit and records
clipped commands. Caster contact is assumed throughout.

## Gazebo caster-contact check

The headless check reuses the stock Create 3 drive wheels, wheel-drop joints,
and caster collision geometry. It approximates the modified assembly as a rigid
body using a total mass of 12.099 lb, a nominal COM height of 0.29492 m above
the axle, a COM 0.02339 m toward the caster, and the diagonal of the mapped
CAD inertia tensor. The model treats the CAD mass as the complete robot mass
and accounts separately for the drive wheels, wheel-drop links, and caster.
Use `--com-forward` to override the longitudinal offset. After settling,
Gazebo's velocity controller runs the same
straight-line speed reference as the Python experiment. The test records
caster contact messages, world-frame caster clearance, and wheel odometry.

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
  --output results/caster_cad
```

Positive caster clearance indicates separation from the flat floor. Contact
messages and clearance are sampled separately. This test does not establish
a minimum normal force or validate contact under the torque-input SMC.

To verify direct wheel effort on the same model, run the equal-torque pulse:

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
  --torque-pulse --output results/torque_pulse_004
```

In this mode, Gazebo applies 0.04 N·m to each wheel for 0.50 simulated seconds
and then receives zero torque commands. The velocity controller is disabled.
The CSV files record commanded torque, wheel angular velocity, base pose,
and caster clearance and contact timestamps.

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
run writes `tracking.csv`, `contacts.csv`, and `clearance.csv`.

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

```sh
for controller in smc pi; do
  docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
    advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
    "--$controller" --output "results/controller_comparison/${controller}_nominal"
  docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
    advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
    "--$controller" --brake-disturbance \
    --output "results/controller_comparison/${controller}_disturbed"
done
python3 sim/compare_controllers.py results/controller_comparison
```

The comparison script writes `metrics.csv` and `comparison.png`.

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

### Test a faster speed ramp

Use `--ramp-time` to shorten the acceleration and deceleration ramps while
keeping the 0.18 m/s target and 4 s hold. A 0.3 s ramp has ten times the peak
reference acceleration of the standard 3 s ramp. Gazebo records pitch
relative to the settled pose, caster clearance, and contact timestamps.

```sh
docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
  advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
  --smc --smc-switching-gain 0.75 --ramp-time 0.6 \
  --output results/gazebo_ramp_pitch/ramp_0.6
```

The optional braking pulse starts 2 s into the hold for any ramp duration.
The published controller comparison uses the standard 3 s ramp.

The 0.6 s ramp was the fastest tested with contact reported every 2 ms.
Its peak pitch was below 0.0001°. The 0.45 s ramp recorded a 0.27 s gap
in contact and 0.22 mm of peak clearance. The 0.3 s and 0.1 s ramps
produced 1.55° and 5.02° of peak pitch, respectively, with caster lift.
Those runs went beyond the continuous-contact assumption of the reduced model.

### Model caster lift and touchdown

The standalone compliant-caster variant keeps the longitudinal and pitch
states and assumes a fixed drive-axle height. It replaces the pitch support
preload, spring, and damper with a normal force applied at the caster.
If $g_c$ is signed caster clearance, compression is $\delta=\max(0,-g_c)$.
While compressed, the force is
$N_c=k_c\delta\max(0,1+d_c\dot\delta)$. The caster moment about the drive
axle is $-a_c(\phi)N_c$, where $a_c$ is the horizontal caster lever arm.
Gravity acts in both regimes. The rest compression makes the caster force
balance the gravitational pitch moment at trim.
[Compliant contact formulation](https://drake.mit.edu/doxygen_cxx/group__compliant__contact.html)

The assumed caster stiffness is $10^7$ N/m and the dissipation coefficient
is 50 s/m. An effective rolling resistance of 0.923 N was estimated from
the steady wheel torque in the standard Gazebo run. It enters the
longitudinal force equation and is smoothed near zero speed.

From a fresh checkout, generate the four Gazebo input logs. Then replay the
same logged wheel torque in the standalone model to compare speed, pitch,
and clearance.

```sh
for ramp in 0.6 0.45 0.3 0.1; do
  docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
    advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
    --smc --smc-switching-gain 0.75 --ramp-time "$ramp" \
    --output "results/gazebo_ramp_pitch/ramp_$ramp"
done
python3 sim/caster_dynamics.py \
  results/gazebo_ramp_pitch/ramp_0.6 results/gazebo_ramp_pitch/ramp_0.45 \
  results/gazebo_ramp_pitch/ramp_0.3 results/gazebo_ramp_pitch/ramp_0.1 \
  --output results/compliant_caster
```

Both models kept the caster down at 0.6 s and predicted lift for the shorter
ramps. The fixed-axle replay underestimated peak clearance at 0.3 s
(0.50 mm versus 3.40 mm in Gazebo) and missed the repeated bounces.
The replay uses the logged per-wheel torque as an input. The default Gazebo
SMC uses the original continuous-contact equations.

### Compare the SMC with and without caster lift in its model

`--smc-caster-aware` switches the controller to the caster-up equations
when pose-derived clearance exceeds 0.01 mm. In that mode it drops the
modeled caster preload, spring, and damper moments and keeps the full gravity
moment. Both modes use the same gains, mass properties, and wheel torque
limit. The original speed-error stability argument is for continuous contact.

```sh
for ramp in 0.6 0.3; do
  for model in original caster_aware; do
    options=()
    if [ "$model" = caster_aware ]; then options=(--smc-caster-aware); fi
    docker --context colima-turtlebot4 run --rm -v "$PWD:/workspace" \
      advcon-turtlebot4:jazzy python3 -B sim/check_caster_contact.py \
      --smc --smc-switching-gain 0.75 --ramp-time "$ramp" "${options[@]}" \
      --output "results/smc_model_comparison/${model}_$ramp"
  done
done
```

`suspension.csv` reports each drive-wheel joint's extension in millimeters.
It includes the settling period as negative time. `caster_model.csv`
records which model the SMC actually used at each update.

The 0.6 s pair used the grounded model throughout and had the same tracking
error. In three 0.3 s pairs, switching models reduced peak hold error from
about 0.0223 m/s to 0.0075–0.0095 m/s and peak caster clearance from about
10.9 mm to 1.52 mm. Full-run RMS error improved in one trial and worsened in
two. Neither version reached the torque limit. Both wheel-drop joints
settled at the compression stop and moved by less than 0.06 mm during the
tests, so this comparison used the same fixed-height approximation for
both controller models.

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

![Gazebo comparison showing nominal and disturbed speed and commanded wheel torque](results/controller_comparison/comparison.png)

| Gazebo metric | SMC | PI |
|---|---:|---:|
| Nominal RMS speed error | 0.0041 m/s | 0.0023 m/s |
| Disturbed RMS speed error | 0.0066 m/s | 0.0050 m/s |
| Peak speed error during the pulse and recovery | 0.0324 m/s | 0.0234 m/s |
| Post-pulse recovery | 0.15 s | 0.48 s |
| Peak commanded torque per wheel, disturbed | 0.0394 N·m | 0.0478 N·m |

PI reduced the speed dip and steady speed error. It overshot after the pulse,
while SMC returned to the recovery band sooner with less peak torque. Neither
controller saturated. The caster reported contact every 2 ms in all four runs.
Pitch barely moved in Gazebo, so these runs cannot identify support stiffness
or damping. The [reduced-model off-reference run](results/straight_line_cad_off_reference/straight_line.png)
shows pitch decay under the assumed support model, with 0.00776 m/s RMS speed
error and 0.0556 N·m peak per-wheel torque. The Gazebo comparison evaluates one
disturbance profile on an approximate model using pose-derived feedback. The
results establish a tradeoff for those conditions.

## References

- [Dhaouadi and Hatab, differential-drive dynamics (2013)](https://doi.org/10.4172/2168-9695.1000107)
- [Zhang et al., Euler–Lagrange translation–pitch derivation (2022)](https://doi.org/10.1080/21642583.2021.2001768)
- [iRobot Create 3 simulation model and wheel properties](https://github.com/iRobotEducation/create3_sim/tree/jazzy/irobot_create_common/irobot_create_description/urdf)
- [Gazebo Harmonic joint-force input](https://gazebosim.org/api/sim/8/jointforcecmdcomponent.html) and [contact sensing](https://gazebosim.org/docs/harmonic/sensors/)

## Presentation outline

The talk is budgeted for 12 minutes, followed by 3 minutes of questions.
Use these numbers as slide numbers and rehearse the transitions against the
cumulative times.

| Slide | Time | Content and speaking cue |
|---|---:|---|
| 1. Torque-based speed tracking | 0:35 | Introduce the modified TurtleBot 4 and the question of tracking under wheel braking. |
| 2. Scope and experimental setup | 1:00 | Explain the shift from planar trajectory tracking to straight-line speed with a pitch state. Describe the offset COM and common wheel torque. |
| 3. Nonlinear forward–pitch model | 2:00 | Show the mass matrix and mark $mb(\phi)$ and the chassis reaction torque. Identify CAD-derived mass properties and provisional support parameters. |
| 4. Open-loop and internal pitch stability | 1:40 | Explain why the no-drag equilibrium family permits position drift. Contrast the open-loop pitch pair with the ideal constant-speed internal pitch pair. |
| 5. SMC law and speed-error certificate | 1:40 | Show $V=s^2/2$ and the bound on $\dot V$. State the boundary layer, disturbance, and actuator feasibility conditions. |
| 6. Off-reference nonlinear test | 1:10 | Show the corrected reduced-model plot. Point out 4° initial pitch, 0.09 m/s initial speed error, and decay during the hold. |
| 7. Matched Gazebo comparison | 2:35 | Show the speed and torque traces. Mark the braking pulse and explain the RMS error, peak error, recovery time, and effort tradeoff. |
| 8. Conclusions and limits | 1:20 | Summarize the controller tradeoff. Report caster contact coverage and explain why the almost-flat pitch trace leaves support parameters uncalibrated. |
