# BrakeLab

**A braking and drivetrain digital twin, built step by step from a quarter-car ABS model
to a hardware-in-the-loop controller.**

BrakeLab models everything that slows and drives a car's rear axle: tyres, friction
brakes, electric regeneration, the gearbox, clutch, drive shafts and differential. The
question it builds towards is the one race and road engineers face in every braking
zone: how do you recover the most energy and downshift fast while keeping the car stable?

This repository is at **phase 1**: a quarter-car emergency-stop model with a Pacejka
tyre and three ABS strategies, compared on four road surfaces.

![Stopping distance relative to the ideal](docs/figures/stopping_distance.png)

## Phase 1 results

Emergency stop from 100 km/h, road car corner (400 kg), driver stamps on the brake at
t = 0. "vs. ideal" compares against a perfect stop held exactly at the tyre's grip
peak, with aerodynamic drag included.

| Surface | Controller | Stopping distance (m) | vs. ideal | Mean decel (g) | Time wheel locked |
| --- | --- | ---: | ---: | ---: | ---: |
| dry asphalt | No ABS | 42.9 | +10% | 0.92 | 96% |
| dry asphalt | Rule-based ABS | 42.0 | +8% | 0.94 | 0% |
| dry asphalt | PI slip control | 40.2 | +3% | 0.98 | 0% |
| dry asphalt | PI slip control, known surface | 39.5 | +2% | 0.99 | 0% |
| wet asphalt | No ABS | 60.8 | +29% | 0.64 | 97% |
| wet asphalt | Rule-based ABS | 56.0 | +18% | 0.69 | 0% |
| wet asphalt | PI slip control | 48.8 | +3% | 0.79 | 0% |
| wet asphalt | PI slip control, known surface | 47.9 | +1% | 0.81 | 0% |
| snow | No ABS | 133.2 | +5% | 0.29 | 99% |
| snow | Rule-based ABS | 148.9 | +18% | 0.26 | 0% |
| snow | PI slip control | 150.4 | +19% | 0.26 | 0% |
| snow | PI slip control, known surface | 127.1 | +0% | 0.31 | 0% |
| ice | No ABS | 369.3 | +4% | 0.10 | 100% |
| ice | Rule-based ABS | 414.7 | +17% | 0.09 | 0% |
| ice | PI slip control | 462.1 | +30% | 0.08 | 0% |
| ice | PI slip control, known surface | 356.5 | +0% | 0.11 | 0% |

What this shows:

- **On dry and wet asphalt, slip control wins clearly.** A PI slip controller stops
  within 3% of the physical limit, against 10% (dry) and 29% (wet) for a locked wheel.
  The wheel never locks, so in a real car the driver could still steer.
- **The classic rule-based ABS cycles.** Its release, hold and re-apply phases make
  slip oscillate at around 10 Hz (see the dry-stop trace below), which costs a few
  metres but needs no tyre knowledge at all. That is why early production ABS used it.
- **One fixed slip target fails on snow and ice.** Grip peaks at about 0.18 slip on dry
  asphalt but 0.31 on snow and 0.39 on ice. A controller tuned for 0.12 gives up 19 to
  30% of stopping distance there, and is even beaten by a locked wheel in a straight
  line. The same controller, told the true surface, lands within 2% of ideal on every surface. **Closing
  that gap with an online friction estimator is a natural machine-learning extension**
  (see the roadmap).

![Pacejka tyre curves](docs/figures/tyre_curves.png)

![Dry stop trace](docs/figures/stop_dry.png)

More traces: [wet](docs/figures/stop_wet.png), [ice](docs/figures/stop_ice.png).

## How the model works

**Tyre.** The Pacejka Magic Formula gives the friction coefficient as a function of
longitudinal slip (0 = free rolling, 1 = locked):

```
mu(slip) = D * sin(C * atan(B*slip - E*(B*slip - atan(B*slip))))
```

The coefficients for dry, wet, snow and ice are the widely used textbook set.

**Quarter car.** One wheel carries a quarter of the vehicle mass. Three states, integrated
with a 0.1 ms step:

```
m * dv/dt     = -Fx - F_drag              vehicle
J * domega/dt =  Fx * R - T_brake         wheel
dT/dt         = (T_cmd - T) / tau         brake actuator (lag + rate limit)
```

**Controllers** run at 1 kHz like a brake ECU and see wheel speed plus a vehicle speed
reference (optionally with noise):

| Controller | Idea |
| --- | --- |
| No ABS | Driver demand goes straight to the brake. |
| Rule-based ABS | Release when slip passes 0.20, hold when the wheel spins back up, re-apply fast to 90% of the lock torque, then probe slowly. |
| PI slip control | Holds slip at 0.12 with PI feedback, a feed-forward torque and conditional anti-windup. |
| PI slip control, known surface | Same, but targets the true grip peak. An upper bound for what a friction estimator could achieve. |

**Checks** (in `tests/`): a locked wheel matches the sliding-friction formula within 3%,
no controller beats physics, ABS never locks on dry or wet, the PI controller holds
its target within 0.01 slip, results change by under 1% when the step size is quartered,
and the controller survives speed-sensor noise.

## Quick start

```bash
git clone https://github.com/sandesh-saidapur/automotive.git
cd automotive
pip install -e ".[dev]"

brakelab compare                         # road car, 100 km/h, writes docs/figures/
brakelab compare --car race --speed 300  # open-wheel race car corner
pytest                                   # run the checks
```

Or from Python:

```python
from brakelab import ROAD_CAR, SURFACES, PISlipController, simulate

result = simulate(ROAD_CAR, SURFACES["wet"], PISlipController(), initial_speed=27.8)
print(f"{result.stopping_distance:.1f} m")
```

## Roadmap

| Phase | What gets added | Status |
| --- | --- | --- |
| 1 | Quarter car, Pacejka tyre, rule-based and PI ABS, surface comparison | Done |
| 2 | Bicycle then 7-DOF model, load transfer, downforce, front/rear brake balance, disc and pad temperature | Next |
| 3 | Drivetrain: engine and motor torque maps, 8-speed gearbox, clutch, torsional drive shafts, limited-slip differential | |
| 4 | Shift strategy and seamless shift: torque interruption vs. none, gear ratio optimisation, downshifts and engine braking in braking zones, correlation against real F1 telemetry (FastF1) | |
| 5 | Brake-by-wire and energy recovery: blend regeneration, friction and engine braking under a power limit while keeping brake balance stable | |
| 6 | Gearbox health monitoring: synthetic test-bench data (speed, torque, oil temperature) with injected faults and an ML anomaly detector | |
| 7 | Hardware in the loop: controller in C on a microcontroller, talking to the simulation over CAN; unit tests, MISRA-style checks, ISO 26262 safety concept | |
| 8 | Showcase: live web dashboard, gearbox CAD layout, optional small test rig, technical write-up | |

Side quest that fits phase 2: **an online tyre friction estimator** (recursive least squares
or a small neural network on slip and deceleration signals) so the slip controller finds
the grip peak by itself on any surface.

## Project layout

```
src/brakelab/
  tyre.py         Pacejka Magic Formula and surface presets
  vehicle.py      Quarter-car parameters (road car and race car)
  controllers.py  No ABS, rule-based ABS, PI slip controller
  simulation.py   Fixed-step simulation, metrics, ideal stopping distance
  scenarios.py    Controller x surface comparison and Markdown table
  plotting.py     Figures
  cli.py          `brakelab compare`
tests/            Physics and controller checks
docs/figures/     Generated plots
```

## Limitations (for now)

- One wheel, straight line, constant wheel load: no load transfer, downforce or steering yet.
- Vehicle speed is given to the controller rather than estimated from wheel speeds.
- Tyre parameters are generic textbook values, not fitted to a specific tyre.

## License

MIT
