# Model and stability analysis

This page documents the reduced forward–pitch model, its open-loop
equilibria and internal pitch dynamics, and the Lyapunov analysis of the
sliding-mode speed controller. The [main README](../README.md) covers setup,
experiments, and results. Sources are listed in the
[README references](../README.md#references).

- [Model and parameters](#model-and-parameters)
- [Derivation](#derivation)
- [Open-loop equilibria and pitch dynamics](#open-loop-equilibria-and-pitch-dynamics)
- [Sliding-mode torque law](#sliding-mode-torque-law)

## Model and parameters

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

## Derivation

Define $a(\phi)=d\cos\phi+h\sin\phi$ and $b(\phi)=h\cos\phi-d\sin\phi$.
The chassis COM is at $(x+a,b)$ relative to the nominal axle height. Its
longitudinal velocity is $v+bq$ and its vertical velocity is $-aq$.
Including reflected wheel inertia in $M$ and using axle-referenced $I$ gives
the kinetic energy and effective potential

```math
T=\tfrac12 M v^2+mbvq+\tfrac12 Iq^2,
\qquad U=mg(b+d\phi)+\tfrac12 k\phi^2.
```

The linear term in $U$ represents the local support preload that balances gravity
at the settled pose. The generalized forces are $u/r$ in translation and $-u-cq$
in pitch. The $-u$ term is the motor reaction on the chassis. Applying the
Euler–Lagrange equations yields $\dot x=v$, $\dot\phi=q$, and

```math
\begin{bmatrix}M&mb\\mb&I\end{bmatrix}
\begin{bmatrix}\dot v\\\dot q\end{bmatrix}=
\begin{bmatrix}u/r+ma q^2\\-u+mg(a-d)-k\phi-cq\end{bmatrix}.
```

The mass determinant is $\Delta=MI-m^2b^2$. Since $b^2\le h^2+d^2$,
the default determinant has a lower bound of approximately 7.12 (in SI units).
The code checks positive definiteness before running. Inverting this matrix gives
$\dot v=f_v+g_v u$ with $g_v=(I/r+mb)/\Delta>0$ for these parameters.

## Open-loop equilibria and pitch dynamics

With zero torque and zero disturbance, equilibria have $v=q=0$ and solve
$mg(a-d)-k\phi=0$. The bound $k>mg\sqrt{h^2+d^2}$ makes the right-hand side
strictly decreasing, so $\phi=0$ is the unique pitch equilibrium of these equations.
Every $x$ is allowed. The no-drag linearization has a stable pitch pair from

```math
(I-m^2h^2/M)\ddot\phi+c\dot\phi+(k-mgh)\phi=0.
```

It also has two zero eigenvalues associated with translation. A small initial
velocity at $\phi=q=0$ persists and causes unbounded position drift, so an
individual fixed-position open-loop equilibrium is unstable. The reduced pitch
mode decays locally, with poles $-3.58\pm2.52j\thinspace \mathrm{s^{-1}}$ for the
default parameters.

On ideal speed tracking at constant reference speed, eliminating wheel torque
gives pitch inertia $I+rmh$ in place of $I-m^2h^2/M$. Since both $c$ and $k-mgh$
are positive here, the linearized internal pitch dynamics are locally
asymptotically stable, with poles $-2.54\pm2.68j\thinspace \mathrm{s^{-1}}$.
During ramps, reference acceleration forces this mode.
This local result assumes continuous contact and feasible actuator torque.

## Sliding-mode torque law

Let $s=v-v_r$, $V=s^2/2$, $K=3\thinspace \mathrm{s^{-1}}$, and
$\epsilon=0.01\thinspace \mathrm{m/s}$. With matched acceleration residual $w$,
request total torque

```math
u=\frac{\dot v_r-f_v-Ks-\eta\,\mathrm{sat}(s/\epsilon)}{g_v}.
```

For continuous-time feedback and feasible torque, substitution gives
$\dot V=-Ks^2-\eta s\thinspace \mathrm{sat}(s/\epsilon)+sw$. If
$|w|\le\bar w<\eta$, then outside the boundary layer
$\dot V\le-Ks^2-(\eta-\bar w)|s|<0$. Inside the layer the scalar error has
ultimate bound $\bar w/(K+\eta/\epsilon)$, with nominal convergence to zero.
The Python disturbance case uses $\eta=\bar w+0.12\thinspace \mathrm{m/s^2}$.
The Gazebo run uses $\eta=0.45\thinspace \mathrm{m/s^2}$ as a tuning value. Its measured
response includes sampling, filtering, and contact mismatch, and no bound on
all those residuals has been established. The Lyapunov result applies to
forward speed error in the reduced model under its stated assumptions.
