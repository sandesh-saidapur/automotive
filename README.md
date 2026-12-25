# BrakeLab

**A braking and drivetrain digital twin, built step by step from a quarter-car ABS model
to a hardware-in-the-loop controller.**

BrakeLab models everything that slows and drives a car's rear axle: tyres, friction
brakes, electric regeneration, the gearbox, clutch, drive shafts and differential. The
question it builds towards is the one race and road engineers face in every braking
zone: how do you recover the most energy and downshift fast while keeping the car stable?

This repository is at **phase 8**, the last planned phase:

- **Phase 1:** a quarter-car emergency-stop model with a Pacejka tyre and three ABS
  strategies, compared on four road surfaces.
- **Phase 2:** a two-axle car with load transfer, downforce and drag, brake balance,
  an F1-style driver braking at the limit without ABS, and brake disc temperatures
  with cold-carbon weakness and road-brake fade.
- **Phase 2b:** braking while turning. A combined-slip tyre with load sensitivity and
  a single-track car model that can yaw, slide and spin.
- **Phase 3:** the drivetrain. Engine and MGU-K torque maps, an 8-speed gearbox,
  torsional drive shafts, open, limited-slip and locked differentials, and gear shifts
  with and without torque interruption.
- **Phase 4:** a lap-time simulator. Gear selection with downshifts and engine braking,
  gear ratio optimisation, the lap-time cost of shift time, and a tool that correlates
  the model against real F1 telemetry through FastF1.
- **Phase 4b:** elevation in the lap sim, and a lap of Mount Panorama, Bathurst.
- **Phase 5:** rear brake-by-wire that blends friction, engine braking and MGU-K regen
  under the 2014 and 2026 F1 energy rules.
- **Phase 6:** gearbox health monitoring with machine learning on synthetic test-bench data.
- **Phase 7:** the brake-by-wire controller in C, run in the loop over CAN with fault
  injection, static analysis and an ISO 26262 style safety concept.
- **Phase 8:** an interactive [dashboard](docs/dashboard/index.html), a gearbox layout
  designed from the ratios, and a [technical write-up](docs/writeup.md).

![Braking distance against brake balance](docs/figures/balance_sweep.png)

## Phase 1 results: ABS on a quarter car

![Stopping distance relative to the ideal](docs/figures/stopping_distance.png)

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

## Phase 2 results: two axles, aerodynamics and brake heat

Run with `brakelab balance` and `brakelab thermal`.

### Brake balance on an F1-style car

F1 cars have no ABS, so the driver modulates the pedal until the axle closest to
locking sits just below peak grip. Brake balance decides which axle that is. The sweep
above brakes an 800 kg car with 4 m² of downforce area from 300 to 80 km/h at every
front balance from 48% to 70%.

- **The best fixed balance is 58%, giving 95.8 m.** It matches the computed ideal of
  58.7% at 300 km/h. Peak deceleration is 5.4 g, in line with real F1 braking.
- **Getting it wrong costs distance quickly.** Each percentage point off costs about
  1.4 to 1.9 m. At 70% front the car needs 116 m, 20 m more than at the ideal.
- **Rearward of 58% the rear locks first** (shaded), which in a real car means a spin.
  That is why balances sit just forward of ideal.
- **Ideal migration gains almost nothing here: 95.7 m.** With a 42% front aero balance,
  the extra load transfer at high speed is cancelled by downforce sitting further back.
  So in this model the ideal balance stays between 58.7% and 59.1% from 60 to 330 km/h
  (right panel below). Speed-dependent migration matters once rear regeneration varies
  the rear brake torque, which is exactly what phase 5 adds.

![Axle loads and ideal balance](docs/figures/axle_loads.png)

The left panel shows why brakes must be so strong at high speed. At 300 km/h the tyres carry
about 3.2 times the car's weight. By 80 km/h most of it has gone.

### Carbon brakes need heat, road brakes fear it

![Race brake temperatures](docs/figures/race_brake_temps.png)

Three laps of seven braking zones, starting with carbon discs at 100 °C. Carbon only
reaches full friction between about 400 and 900 °C. The first braking zone (320 to
90 km/h) takes **109.8 m on cold brakes and 101.5 m once they are warm**. After that the
discs cycle between about 600 and 970 °C. Brake duct sizing (the cooling coefficient)
decides whether they stay in that window, a real trade-off against aero drag.

![Road brake fade](docs/figures/road_brake_fade.png)

A 1600 kg road car with cast-iron discs making hard ABS stops from 160 to 40 km/h every
15 s, as on a track day. The first six stops take 95.2 m. Once the front discs pass
about 550 °C the pads lose friction, the brakes can no longer reach the tyre's limit,
and **by stop 11 the same stop takes 120.4 m, 26% longer**.

## Phase 2b results: braking while turning

Run with `brakelab corner`.

### ABS is about steering, not only stopping

![Brake and swerve](docs/figures/swerve_paths.png)

A road car on a wet road brakes fully from 100 km/h, then the driver steers at 0.3 s
to avoid an obstacle.

| Brake system | Sideways at end (m) | Heading change (deg) | Peak body slip (deg) |
| --- | ---: | ---: | ---: |
| No ABS (wheels lock) | 0.0 | -4 | 3.9 |
| ABS, rear held at lower slip | 5.5 | 17 | 0.9 |
| ABS, same slip front and rear | 14.6 | 123 | 67.9 |

- **Locked wheels go straight on.** A sliding tyre spends all its grip on braking and has
  none left for turning, so the steering input does nothing.
- **ABS keeps the car steerable.** Holding slip near the peak leaves lateral grip, and the
  car moves 5.5 m sideways while staying stable.
- **The rear must be treated gently.** If the rear axle runs the same slip as the front,
  forward load transfer leaves it too little lateral grip and the car spins (brake
  oversteer). Production systems hold the rear at a lower slip, as electronic
  brake-force distribution does, and that is what keeps the green car stable.

### Trail braking: where an F1-style car spins

![Trail-braking stability map](docs/figures/trail_brake_map.png)

The race car settles into a 1.9 g corner at 200 km/h, then brakes with a fixed pedal
and balance and no driver correction, as with no ABS. Each cell is the largest body
slip angle reached. Above 15 degrees the car has spun.

- **Light braking (20% pedal) is safe at any balance.**
- **Rearward of 58% front, even 30% pedal spins the car.** The rear tyres are already
  busy cornering, and brake torque tips them over the edge.
- **Moving the balance forward buys stability.** At 70% front the car survives up to
  about 90% pedal, at the cost of understeer.

This is the trade-off a rear brake-by-wire system manages every corner. Phase 5 adds
regeneration through the rear axle, which makes it sharper.

### Tyre load sensitivity moves the ideal balance

![Ideal balance with load sensitivity](docs/figures/balance_migration.png)

Real tyres lose friction coefficient as load rises. With a modest load sensitivity
(10% less friction per 100% extra load), the race car's ideal balance is no longer flat:
it moves from **57.4% front at 60 km/h to 49.9% at 330 km/h**. Downforce loads the
front axle more than the rear in absolute terms, so the front loses more friction. This
is the effect phase 2 was missing, and why drivers adjust brake migration through a
braking zone.

## Phase 3 results: the drivetrain

Run with `brakelab drivetrain`.

### A full-throttle run

![Race car acceleration](docs/figures/race_acceleration.png)

The race car pairs a 1.6 V6 turbo (about 400 kW, 15,000 rpm limit) with a 350 kW
MGU-K, in the spirit of the 2026 F1 rules, through an 8-speed seamless gearbox. A
driver model eases the throttle when the rear tyres spin past 12% slip. Results from a
rolling start: **0-100 km/h in 2.21 s, 100-200 km/h in 1.98 s, 100-300 km/h in 5.49 s**,
close to real F1 figures. The shaft torque trace shows the first-gear wheelspin fight and
a small kick at every shift.

### When to change up

![Shift strategy](docs/figures/shift_strategy.png)

- **Best upshift point: 13,500 rpm, not the limiter.** Holding gears to 14,700 rpm costs
  0.08 s from 100 to 300 km/h. Combustion torque falls away at the top of the rev range
  while the MGU-K gives constant power, so changing up earlier keeps the engine nearer
  its peak.
- **Every millisecond of torque gap is expensive.** A 50 ms interruption per shift costs
  0.36 s from 100 to 300 km/h on the race car and 0.39 s from 0 to 200 km/h on the road
  car. That is the whole case for the seamless gearboxes F1 teams build.

### Shift shock

![Shift shock](docs/figures/shift_shock.png)

With a conventional 250 ms shift the road car's drive shafts unwind as the clutch opens,
swinging to about -500 N·m. When the clutch closes in the next gear they overshoot to
2,431 N·m and ring before settling. A seamless shift changes ratio under load, so shaft
torque only steps down to the new gear's level. The seamless road car also reaches
100 km/h in 5.57 s instead of 6.14 s.

### Differentials on a split-grip launch

![Split-grip launch](docs/figures/split_grip_launch.png)

The road car launches with its left rear wheel on ice and the right rear on dry asphalt.

| Differential | Time 3-60 km/h (s) | Mean yaw moment (kN·m) |
| --- | ---: | ---: |
| Open | 36.2 | 0.0 |
| Limited-slip (3:1 torque bias) | 11.3 | 1.06 |
| Locked | 5.7 | 2.59 |

An open diff sends equal torque to both wheels, so the ice wheel limits the total and the
car barely moves. A locked diff uses all of the dry wheel's grip, but the unequal forces
push the car sideways. The limited-slip diff trades between the two, which is why race
and performance cars tune its preload and ramps so carefully.

## Phase 4 results: lap time, gearing and downshifts

Run with `brakelab lap`. For real telemetry, `brakelab correlate` (see below).

### A lap of a generic circuit

![Lap overview](docs/figures/lap_overview.png)

A quasi-steady-state lap simulator, the standard motorsport lap-time tool, built on
the earlier phases. Corner speeds come from tyre grip with downforce and load
sensitivity. Acceleration comes from the phase 3 engine, MGU-K, gearbox and rear-tyre
traction, and braking from the tyres, all inside a friction ellipse. On a 4.1 km
generic circuit the race car laps in **60.52 s**. It tops out at 350 km/h, takes the
hairpin at 78 km/h, and peaks at 5.5 g braking and 3.7 g cornering. It makes 20
upshifts and 20 downshifts a lap.

### Downshifts and engine braking

![Braking zone](docs/figures/braking_zone.png)

Braking from 350 km/h into the hairpin, the car drops from 8th gear to 1st, each
downshift as soon as the lower gear will not over-rev the engine (12,500 rpm). Every
downshift adds engine braking at the rear axle. With a 58% front brake balance:

- **Engine braking supplies 14% of the rear axle's braking on average**, and up to 38%
  near the end of hard braking.
- **Later downshifts mean more engine braking.** Downshifting at 14,000 rpm raises the
  average to 15% and the peak to 46%.
- That torque arrives at the rear for free, so a **rear brake-by-wire system has to take
  exactly that much off the rear friction brakes** to keep the balance where the driver
  set it. Phase 5 adds MGU-K regeneration to the same axle.

| Downshift rpm | Mean engine share | Peak engine share |
| ---: | ---: | ---: |
| 11,000 | 12% | 32% |
| 12,500 | 14% | 38% |
| 14,000 | 15% | 46% |

### Gearing and shift time

![Gearing](docs/figures/gearing.png)

- **Gear the top end to the longest straight.** A gearbox that hits the limiter at
  320 km/h costs over 1 s a lap. Gearing top for about 380 km/h is best (60.35 s, 0.2 s
  quicker than the baseline). The car then tops out just short of the limiter, with the
  engine still near its power peak.
- **First-gear length and ratio spacing barely matter on this track:** under 0.1 s
  across the grid.
- **A torque gap of 50 ms per upshift costs 0.37 s a lap**, and the cost grows linearly
  (1.46 s at 200 ms). Over a 50-lap race that is more than 18 s, which is why F1 uses
  seamless shifts.

These numbers were updated in phase 4b, which fixed the lap simulator so the car drops
to the right gear when a corner slows it (before, the acceleration pass stayed in the
gear it had at the braking point, which hid most upshifts after slow corners).

### Correlating against real F1 telemetry

`brakelab correlate --year 2024 --event Monza --driver LEC` downloads a qualifying lap
with [FastF1](https://github.com/theOehrly/Fast-F1) and builds the track from the
car's measured X/Y positions. It then runs the lap simulation on that track and plots
simulated against measured speed, reporting speed RMSE and top-speed and corner-speed
errors. Install the extra first with `pip install -e ".[telemetry]"`; it needs internet
access to the F1 live-timing service.

Curvature is computed with a Savitzky-Golay filter (a local cubic fit), because a second
derivative of noisy positions is mostly noise. The offline tests simulate a lap, add
position noise, and check that correlation recovers the lap. They also show the main
trade-off: more smoothing removes noise but opens up tight corners. Fitting the car
parameters (grip, downforce, drag) to real data is the next step once real laps are
in hand.

## Phase 4b results: a lap of Mount Panorama, Bathurst

Run with `brakelab bathurst`.

![Bathurst](docs/figures/bathurst.png)

Mount Panorama is 6.2 km of public road that climbs 174 m up the Mountain Straight and
through The Cutting, runs across the top past McPhillamy Park and Skyline, then drops
through The Esses and down Conrod Straight. To simulate it, the lap simulator now
handles **elevation**:

- **Gradient** adds `-g sin(theta)` to the car's acceleration: uphill slows it, downhill
  helps, and an uphill braking zone needs less brake.
- **Vertical curvature** changes the tyre load by `m v^2 kappa_v`. A dip presses the car
  into the road and adds grip; a crest lightens it and takes grip away. Where a crest
  would lift a car without much downforce off the ground, its speed is capped.

The track is built from public facts: the 6.213 km length, the 174 m height difference,
the 1.1 km Mountain Straight, the 1.916 km Conrod Straight, the 1-in-6 steepest grade,
and the corner sequence and directions. Corner radii are estimates, so treat this as a
close sketch of the circuit rather than a survey.

| Car | Lap | Same layout, flat | Climb vs flat | Descent vs flat | Top speed |
|---|---|---|---|---|---|
| Race car (F1-style, 800 kg, downforce) | 1:41.5 | 1:41.3 | +0.53 s | -0.33 s | 350 km/h |
| Road car (1600 kg, 190 kW, road tyres) | 2:51.6 | 2:50.8 | +2.82 s | -2.07 s | 240 km/h |

For comparison: Jenson Button's 2011 demo lap in a McLaren MP4-23 F1 car was 1:48.9
(unofficial and not flat out), the official lap record is 1:59.3 (Audi R8 LMS GT3, 2018),
the Supercars record is 2:04.8, and the production car record is 2:14.2 (Porsche 911
GT2 RS, 515 kW).

- **The race car lands in the right class.** It is 7 s quicker than Button's demo lap,
  which is what you would expect from a modern car with full downforce on a flat-out
  lap. The road car is 37 s behind the 2:14 of a GT2 RS with nearly three times the power.
- **The mountain costs time on the way up and pays some back on the way down, but not
  all of it.** The road car loses 2.8 s climbing and gains 2.1 s descending. Power-limited
  cars feel the climb most; on the descent they are limited by grip and braking, so gravity
  can't give it all back.
- **The race car barely notices the hills (0.2 s net).** With more than twice its weight in
  downforce at speed, the slope is a small force next to its grip and power.

## Phase 5 results: brake-by-wire and energy recovery

Run with `brakelab bbw`.

On a hybrid race car three things slow the rear axle at once: the friction brake, engine
braking from the gear the car is in (phase 4), and regeneration by the MGU-K. The driver
only sets the pedal and a front/rear brake balance. If the rear friction brake ignored
the other two, the rear would get far more braking than the balance asks for. A
**rear brake-by-wire** (BBW) system takes engine braking and regen off the rear friction
brake so the balance the driver set never moves.

The regen limits come from the F1 power unit rules: a 120 kW MGU-K recovering up to 2 MJ
a lap (2014 to 2025), and a 350 kW MGU-K recovering up to 8.5 MJ a lap (2026). Regen is
also limited by the machine's torque through the gears.

### Who brakes the rear axle

![Brake-by-wire in the hairpin](docs/figures/bbw_zone.png)

Into the hairpin under the 2026 rules, regen and engine braking cover the rear at first
and the friction brake tops up. As the car slows, regen runs into its power limit less
and covers more of the rear target, until the friction brake does nothing at all.

With a conventional hydraulic rear brake, the same regen comes on top of the pedal. The
front share of braking falls from the 58% the driver set to 51% at the start of the
zone, and to nothing at the end.

| Track | Recovery | Brakes | Harvested | Regen share of rear | Max balance shift | Rear overload | Rear disc mean / max |
|---|---|---|---:|---:|---:|---:|---:|
| Generic circuit | none | conventional | 0 | 0% | 15 pp | +17% | 843 / 1091 °C |
| Generic circuit | none | brake-by-wire | 0 | 0% | 0 | -2% | 776 / 999 °C |
| Generic circuit | 2014-25 (120 kW, 2 MJ) | conventional | 0.91 MJ | 17% | 37 pp | +47% | 768 / 988 °C |
| Generic circuit | 2014-25 (120 kW, 2 MJ) | brake-by-wire | 0.84 MJ | 19% | 0 | -2% | 613 / 775 °C |
| Generic circuit | 2026 (350 kW, 8.5 MJ) | conventional | 2.53 MJ | 40% | 58 pp | +105% | 636 / 807 °C |
| Generic circuit | 2026 (350 kW, 8.5 MJ) | brake-by-wire | 2.10 MJ | 47% | 0 | -2% | 367 / 471 °C |
| Bathurst | 2026 (350 kW, 8.5 MJ) | conventional | 5.57 MJ | 45% | 58 pp | +112% | 729 / 888 °C |
| Bathurst | 2026 (350 kW, 8.5 MJ) | brake-by-wire | 4.23 MJ | 50% | 0 | +1% | 385 / 484 °C |

"Rear overload" is the peak rear braking force above what the rear tyres can grip.
Above zero the rear wheels lock. Run `brakelab bbw` for all twelve rows.

- **Without brake-by-wire, a 2026-spec car is undriveable on the brakes.** At peak, the
  rear axle gets twice what its tyres can grip. Even engine braking alone moves the
  balance 15 points rearwards, and that is why BBW arrived in F1 with the 2014 hybrids.
- **Brake-by-wire costs some harvest.** Keeping the rear at its share of braking caps
  regen at that share. It gives up 0.4 MJ a lap on the generic circuit and 1.3 MJ at
  Bathurst against an uncontrolled system that over-brakes the rear.
- **Rear-axle braking alone can't reach 8.5 MJ a lap.** Even Bathurst, with its long
  braking zones, gets 4.2 MJ. The rest has to come from harvesting on part throttle,
  which is one of the big strategy questions of the 2026 rules.
- **More regen means colder rear brakes.** Under the 2026 rules the rear carbon discs
  average 367 °C on the generic circuit and spend most of the lap below their 400 to
  900 °C working window. That changes how rear brake cooling and disc size are chosen.

![Rear disc temperature](docs/figures/rear_disc.png)

### Transients: a slow caliper and a fast motor

![Brake-by-wire transients](docs/figures/bbw_transient.png)

The quasi-static study assumes every actuator is instant. In the time domain, a rear
caliper takes tens of milliseconds to build pressure, the electric machine a few, and
engine braking jumps at every downshift. Two BBW controllers go through the hairpin zone:

- **Friction fills the gap:** regen does what it can of `target - engine`, and the
  caliper is asked for the rest. The caliper's lag leaves the rear over-braked as regen
  ramps up and at each downshift.
- **Regen trims the caliper:** the caliper gets the same command, but regen is asked for
  `target - engine - measured caliper force`. The fast machine fills whatever the slow
  caliper hasn't delivered yet.

| Caliper time constant | Friction fills the gap | Regen trims the caliper |
| ---: | ---: | ---: |
| 10 ms | 0.32 pp | 0.32 pp |
| 30 ms | 1.33 pp | 0.32 pp |
| 60 ms | 2.60 pp | 0.32 pp |

These are peak rearward balance errors under hard braking. With regen trimming, the
caliper's speed stops mattering. The 0.3 points left come from engine braking lagging
the gear change, which the controller estimates from gear and speed but can't measure.
The forward error at the very start of braking is the caliper building pressure, which
is the safe direction.

## Phase 6 results: gearbox health monitoring with machine learning

Run with `brakelab health`.

Transmission test benches log hours of vibration and oil temperature data. The job is to
spot damage early, before a gearbox fails on the bench or in a race. Phase 6 builds that
pipeline on synthetic data:

1. **A simulated test bench** (`bench.py`) replays the race car's lap from phase 4 (engine
   speed, gear and torque) and synthesises a casing accelerometer at 51.2 kHz plus the oil
   temperature, every 0.25 s. The gear-mesh tone of the engaged gear grows with torque,
   the oil follows a lumped thermal model, and background noise sits on top.
2. **Four faults** at any severity: a **cracked tooth** on the 4th-gear pinion (visible
   only in 4th gear), **tooth wear** on every gear, an **outer-race defect** on the input
   bearing, and a **partly blocked oil cooler**.
3. **Features** (`health.py`): the classic gear and bearing indicators. They are RMS,
   kurtosis, crest factor, mesh amplitude, mesh harmonics, sideband energy at
   mesh ± shaft speed, the envelope spectrum at the bearing's ball-pass frequency, the
   noise floor, and the oil temperature minus what a healthy thermal twin predicts.
4. **An anomaly detector trained on healthy data only.** Features swing much more with
   load and speed than with early damage, so a linear model of each feature against speed,
   torque and gear is fitted on healthy runs first. The detector then scores the residuals
   with a Mahalanobis distance. The alarm threshold is set for a 0.5% false-alarm rate on
   a separate healthy run, and a new healthy run gives 0.4%.
5. **A fault classifier** (random forest on the normalised residuals) to say *which*
   fault it is.

![Fault signatures](docs/figures/health_signatures.png)

The crack barely shows in the raw signal, but it puts sidebands around the mesh tone. The
bearing defect rings the 9 kHz casing resonance at the ball-pass frequency, which the
envelope spectrum picks out.

### Detection against severity

![Detection](docs/figures/health_detection.png)

| Fault | Severity 0.1 | 0.2 | 0.3 | 0.5 | 0.8 |
|---|---:|---:|---:|---:|---:|
| Cracked tooth | 0.52 / 0.69 | 0.66 / 0.77 | 0.88 / 0.87 | 0.98 / 0.96 | 1.00 / 0.99 |
| Wear | 0.94 / 0.76 | 0.98 / 0.83 | 1.00 / 0.90 | 1.00 / 0.96 | 1.00 / 0.99 |
| Bearing | 0.48 / 0.50 | 0.60 / 0.58 | 0.75 / 0.68 | 0.96 / 0.87 | 1.00 / 0.96 |
| Cooling | 0.93 / 0.74 | 0.98 / 0.75 | 0.99 / 0.76 | 0.98 / 0.76 | 0.99 / 0.77 |

The table gives ROC AUC for the load-normalised detector / an isolation forest on the
raw features.

- **Normalising for operating condition is what makes it work.** The normalised
  detector beats the raw isolation forest on wear, the bearing and above all the cooling
  fault. A hot gearbox looks normal to the raw model, because hot oil is normal at high
  load.
- **The one exception is an early crack,** where the isolation forest does better at
  severity 0.1 to 0.2. The crack only shows in about 6% of the snapshots (4th gear), and
  its spiky signature isn't Gaussian. Combining both detectors, or a per-gear model,
  is the obvious next step.

### Which fault is it?

![Classifier](docs/figures/health_classifier.png)

Trained at severities 0.4 and 0.8, and tested at 0.3 and 0.6 on new runs, the classifier
is **90% accurate**. It is weakest on the crack (63% recall, mostly confused with
healthy at low severity) and best on the cooling fault and wear (94% and 92%). The oil
temperature residual is its most useful feature, because it separates the faults that
add heat (wear, cooling) from those that don't.

### Run to failure

![Run to failure](docs/figures/health_run_to_failure.png)

Each fault grows from nothing to severity 1 over 30 bench laps, slowly at first and then
faster. The alarm fires when some gear has more than 15% of its snapshots over the
threshold on two laps running. Checking gear by gear matters, because a fault on one
gear pair is diluted in a lap-wide rate.

| Fault | Alarm on lap | Severity then | Gear named |
|---|---:|---:|---|
| Cracked tooth | 17 of 30 | 0.30 | 4 (correct) |
| Wear | 7 | 0.04 | all gears |
| Bearing | 19 | 0.39 | all gears |
| Cooling | 7 | 0.04 | all gears |

For the crack, the alarms concentrate in 4th gear, so the monitor says where to look
before the gearbox comes apart.

## Phase 7 results: the controller in C, in the loop over CAN

Run with `make -C firmware all` (unit tests, shared library, static analysis) and
`brakelab hil` (the simulation drives the compiled controller over a virtual CAN bus).

Phases 1 to 6 are Python models. A real brake-by-wire ECU runs C on a microcontroller,
talks CAN and has to fail safely. Phase 7 takes the phase 5 rear blending law and turns
it into embedded-style firmware:

1. **Firmware** (`firmware/`): C99, no heap, a fixed 1 ms task, all state in one struct.
   It splits the rear target between engine braking, MGU-K regen and the caliper, and
   lets the fast motor trim out the slow caliper's lag (as in phase 5).
2. **CAN protocol** (`firmware/include/bbw_can.h`): three 8-byte frames every 1 ms.
   Forces are 0.5 N per bit. Each frame has a 4-bit alive counter and a CRC-8 (SAE J1850,
   the polynomial AUTOSAR E2E profile 1 uses) over the payload and the CAN ID.
3. **Safety mechanisms**: reject bad CRCs and repeated counters, go DEGRADED when data is
   5 ms old and SAFE when it is 20 ms old, and compare the measured caliper force with a
   model of what the command should give. SAFE hands over to the hydraulic backup and is
   latched.
4. **Software in the loop** (`hil.py`): Python builds the C code into a shared library and
   calls it through ctypes, one frame at a time, with 1 ms bus latency each way. Fault
   injectors drop, corrupt or freeze frames, or make the caliper lose pressure.
5. **Checks**: 49 C unit test checks, gcc with `-Werror -Wconversion`, cppcheck with the
   MISRA C:2012 addon (no findings apart from one documented advisory deviation) and clang-tidy, all in CI.

The [functional safety concept](docs/safety_concept.md) does the ISO 26262 side: item
definition, hazard analysis (a rear over-brake that spins the car rates ASIL D), safety
goals with a 50 ms fault tolerant time, and a table mapping each requirement to the code,
the test and the measured detection time.

### Back-to-back against the reference model

![Back-to-back](docs/figures/hil_back_to_back.png)

The compiled controller, seen only through CAN frames, tracks the Python reference from
phase 5 within 478 N of regen and 218 N of caliper force, 3.3% of the 14.4 kN peak. The
difference comes from the 2 ms round trip on the bus and the 0.5 N resolution. The peak
rearward balance error is 0.48 pp against 0.32 pp for the reference.

### Fault injection

![Fault injection](docs/figures/hil_faults.png)

Each fault starts 0.3 s into the hardest braking zone of the lap, with the safety
mechanisms on and then off.

| Fault | DEGRADED after | SAFE after | Rearward peak, on / off | Forward peak, on / off |
|---|---:|---:|---:|---:|
| Lost demand frames | 7 ms | 22 ms | 0.0 / 110 pp | 7.4 / 0.1 pp |
| Corrupted demand frames (100 ms) | 7 ms | 22 ms | 0.0 / 0.5 pp | 7.4 / 14.3 pp |
| Frozen sender | 7 ms | 22 ms | 0.0 / 110 pp | 7.4 / 0.1 pp |
| Caliper loses pressure | - | 47 ms | 0.0 / 0.5 pp | 24.4 / 23.4 pp |

- **Stale data is the dangerous fault.** Without the timeouts, the controller keeps
  braking the rear with the demand from the moment the frames stopped, while the real
  demand falls as the car slows. The rear ends up with all the braking (110 pp too far
  rearwards), which is a spin.
- **The safe state is deliberately forward-biased.** The hydraulic backup gives 85% of the
  rear target and engine braking is wound out, so the balance moves about 7 pp forwards.
  The car understeers into the corner instead of spinning.
- **Without the CRC, a corrupted burst is not dangerous here, but only by luck.** The
  injector flips a bit worth 4 kN of rear target. A different bit would send it the
  other way.
- **The caliper fault is the hardest to see**, because the controller's own regen trimming
  covers part of the lost force. It is caught after 47 ms, inside the 50 ms budget but
  without much margin. A pressure sensor on the caliper would catch it sooner.

## Phase 8 results: dashboard, gearbox layout and write-up

Run with `brakelab gearbox` and `brakelab dashboard`.

### An interactive dashboard

[`docs/dashboard/index.html`](docs/dashboard/index.html) puts the project on one page:
a lap replay of Bathurst or the test circuit (track map coloured by speed, speed, gear,
the braking split between front friction, rear friction, engine braking and regen, and
elevation), the C controller under each CAN fault, the gearbox layout and the
run-to-failure health monitor. It is a static page that reads `data.json`, written by
`brakelab dashboard`, so it runs on GitHub Pages with no server.

To publish it: in the repository's **Settings, Pages**, deploy from the `main` branch and
the `/docs` folder. The dashboard is then at
`https://sandesh-saidapur.github.io/automotive/dashboard/`. To view it locally, run
`python -m http.server -d docs/dashboard` and open `http://localhost:8000`.

### From ratios to gears

![Gearbox layout](docs/figures/gearbox_layout.png)

A race gearbox has two shafts, and every gear pair sits between the same two, so every
pair shares one centre distance. With one module (tooth size), the tooth counts of each
pair must add up to nearly the same number. Profile shift takes up one tooth either way.
`gearbox_design.py` searches module and tooth sum, picks the tooth counts closest to each
ratio, and sizes every face width so that tooth root bending (Lewis) and surface contact
(Hertz, ISO 6336 style factors) stay under race gear steel limits. It then keeps the most
compact design.

The design load is 807 N·m into the gearbox (engine plus MGU-K peak):

| Gear | Teeth | Ratio (target) | Error | Face | Bending | Contact |
|---|---|---|---:|---:|---:|---:|
| 1 | 14:51 | 3.643 (3.64) | +0.08% | 20.9 mm | 1370 MPa | 2500 MPa |
| 2 | 16:49 | 3.062 (3.04) | +0.74% | 16.7 mm | 1400 MPa | 2493 MPa |
| 3 | 18:46 | 2.556 (2.54) | +0.61% | 14.2 mm | 1400 MPa | 2460 MPa |
| 4 | 20:43 | 2.150 (2.13) | +0.94% | 12.3 mm | 1400 MPa | 2444 MPa |
| 5 | 23:41 | 1.783 (1.78) | +0.15% | 10.3 mm | 1400 MPa | 2396 MPa |
| 6 | 26:39 | 1.500 (1.49) | +0.67% | 8.8 mm | 1400 MPa | 2370 MPa |
| 7 | 29:36 | 1.241 (1.24) | +0.11% | 7.7 mm | 1400 MPa | 2369 MPa |
| 8 | 31:32 | 1.032 (1.04) | -0.74% | 7.1 mm | 1400 MPa | 2413 MPa |
| drop | 20:28 | 1.400 (1.40) | +0.00% | 26.5 mm | 1252 MPa | 2500 MPa |

- **Module 4 mm and a 128 mm centre distance, with every ratio within 1%.** The cluster is
  182 mm long, including three gear selectors.
- **First gear sets the size.** Its 14-tooth pinion carries the full input torque on the
  smallest diameter, so it needs a 20.9 mm face. Eighth gear needs only 7.1 mm. A
  smaller centre distance would need wider gears than the 22 mm limit allows.
- **The final drive is a drop gear and a bevel.** The search picks both together: 20:28
  and 9:36 give exactly 5.6.
- **The gear profiles export to DXF** (`docs/figures/gearbox_profiles.dxf`, one layer per
  pair), so they open in any CAD package. The teeth are simplified, not true involutes.

### Write-up

[`docs/writeup.md`](docs/writeup.md) tells the story of the whole project in a few pages:
the question, what each phase found, and what comes next.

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

**Two-axle model (phase 2).** Each axle is a lumped pair of wheels with its own slip,
brake actuator and disc temperature. Normal loads come from static weight, quasi-static
load transfer and downforce:

```
Fz_front = m g b/L + m a h/L + aero_balance * 0.5 rho ClA v^2
Fz_rear  = m g a/L - m a h/L + (1 - aero_balance) * 0.5 rho ClA v^2
```

The ideal balance is the front share of normal load at the grip limit. The disc
temperature follows `m c dT/dt = q T_brake omega - (h0 + h1 v) A (T - T_ambient)`, and a
friction-against-temperature table scales the most torque each brake can make.

**Combined slip (phase 2b).** Braking and cornering share one friction budget, using
normalised slips:

```
sx = slip / slip_peak,  sy = tan(alpha) / tan(alpha_peak),  s = hypot(sx, sy)
F  = mu(s * slip_peak) * load_scale(Fz) * Fz,   Fb = F sx / s,   Fy = F sy / s
```

`load_scale = 1 - k (Fz / Fz_nominal - 1)` is the load sensitivity.

**Single-track model (phase 2b).** States are longitudinal and lateral speed, yaw rate,
both axle wheel speeds and the ground position and heading:

```
m (du/dt - v r) = -Fbf cos(delta) - Fyf sin(delta) - Fbr - drag
m (dv/dt + u r) = -Fbf sin(delta) + Fyf cos(delta) + Fyr
Iz dr/dt        =  a (-Fbf sin(delta) + Fyf cos(delta)) - b Fyr
```

Identical tyres front and rear make a single-track model exactly neutral-steer, so the
rear tyre's cornering stiffness is scaled up (wider rear tyres) to give realistic
understeer.

**Drivetrain (phase 3).** Engine and gearbox are locked together while the clutch is
closed. The drive shafts are a torsional spring and damper, and the diff splits torque
and moves some from the faster wheel to the slower one:

```
(J_g + J_e i^2) d(omega_g)/dt = eta i (T_engine + T_motor) - T_shaft
T_shaft = k twist + c (omega_g - omega_diff)
T_left, T_right = T_shaft / 2 -/+ clamp(k_lock (omega_l - omega_r), +-(preload + bias |T_shaft|))
J_w d(omega_wheel)/dt = T_wheel - Fx R
```

A conventional shift opens the clutch for the shift time, then re-synchronises the
engine to the new gear. A seamless shift switches ratio with no gap.

**Lap simulation (phase 4).** For each 2 m step: the corner speed limit
`v^2 |kappa| = ay_max(v)` with downforce, load sensitivity and the grip spent fighting
drag; a forward pass at full drive within the friction ellipse (with any shift gap);
a backward pass at full braking; the lower of the two is the speed trace. Gears follow
the upshift and downshift engine speeds along that trace.

**Checks** (in `tests/`): a locked wheel matches the sliding-friction formula within 3%,
no controller beats physics, ABS never locks on dry or wet, the PI controller holds
its target within 0.01 slip, results change by under 1% when the step size is quartered,
and the controller survives speed-sensor noise. Phase 2 adds checks that axle loads sum
to the weight plus downforce, downforce scales with speed squared, brake energy
matches the kinetic energy lost, the race car reaches 4.5 to 6.5 g, the balance sweep
finds the ideal and flags rear locking, and repeated stops heat up and fade. Phase 2b
adds checks that the combined tyre reduces to the pure curves, peaks at the right slip
angle, stays inside the friction circle and barely steers when locked; that straight
braking stays straight; that steady cornering satisfies a = u r and understeers; and
that the swerve and trail-braking results hold. Phase 3 adds checks on engine and
MGU-K power, gearing top speed, slip signs and diff locking torque, plausible road and
F1 acceleration, near-zero shaft torque while the clutch is open, the cost of slow shifts,
the best upshift point, and the split-grip ranking of the three diffs. Phase 4 adds
checks that the circuit closes, that a ring track runs exactly at the corner limit,
plausible lap figures, no over-revving on downshifts, linear shift-time cost, the
engine-braking split, the gearbox designer hitting its target speeds, a short top gear
being slower, curvature recovered from a circle, and a noisy round-trip correlation.
Phase 4b checks the Bathurst track against its published length, height and steepest
grade, that the loop closes, that flat tracks give the same result as before, that an
uphill straight is slower than a downhill one, that crests lower and dips raise the
corner limit, and that climbing costs time while descending gives some of it back.
Phase 5 checks that regen respects its torque and power limits, that every braking
sample adds up, that brake-by-wire holds the balance and keeps the rears within grip
while a conventional system gets worse with more regen, that the per-lap harvest limit
is enforced, that more regen means colder rear discs, and that regen trimming cancels
caliper lag. Phase 6 checks the bench data and oil temperatures, that a crack is only
labelled where it can be seen, that the sideband and envelope features respond to their
faults, the false-alarm rate, that detection improves with severity, that crack alarms
point to 4th gear, and that the classifier works on unseen severities. Phase 7 checks
that the Python and C CAN codecs are bit-exact, that the controller waits in INIT and then
follows its blending law, that it matches the Python reference within 5%, that every
communication fault reaches SAFE within 25 ms and the caliper fault within 60 ms, and
that without the safety mechanisms stale data over-brakes the rear. The C unit tests
(`make -C firmware test`) cover the CRC, scaling, counters, timeouts, latching and
plausibility check. Phase 8 checks the tooth-count picker, that face widths meet both
stress limits, that every pair shares one centre distance, that stronger steel gives a
smaller gearbox, the DXF export, and that the dashboard data has every field the page reads.

## Quick start

```bash
git clone https://github.com/sandesh-saidapur/automotive.git
cd automotive
pip install -e ".[dev]"

brakelab compare                         # road car, 100 km/h, writes docs/figures/
brakelab compare --car race --speed 300  # open-wheel race car corner
brakelab balance                         # phase 2: brake balance sweep
brakelab thermal                         # phase 2: race stint and road fade
brakelab corner                          # phase 2b: swerve and trail braking
brakelab drivetrain                      # phase 3: acceleration, shifts, diffs
brakelab lap                             # phase 4: lap time, gearing, engine braking
brakelab bathurst                        # phase 4b: Mount Panorama with elevation
brakelab bbw                             # phase 5: brake-by-wire and energy recovery
brakelab health                          # phase 6: gearbox health monitoring (ML)
make -C firmware all                     # phase 7: C unit tests, library, MISRA checks
brakelab hil                             # phase 7: C controller in the loop over CAN
brakelab gearbox                         # phase 8: gear tooth counts, sizing, layout, DXF
brakelab dashboard                       # phase 8: data for docs/dashboard/index.html
brakelab correlate --event Monza         # phase 4: against real telemetry (needs fastf1)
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
| 2 | Two-axle model, load transfer, downforce and drag, brake balance and migration, F1-style no-ABS driver, disc temperature with friction fade | Done |
| 2b | Combined-slip tyre with load sensitivity, single-track model, brake-and-swerve and trail-braking stability | Done |
| 3 | Drivetrain: engine and MGU-K torque maps, 8-speed gearbox, clutch, torsional drive shafts, open, limited-slip and locked differentials, upshift point and shift-time studies | Done |
| 4 | Lap-time simulator, downshifts and engine braking, gear ratio optimisation, shift-time cost per lap, FastF1 correlation tool | Done |
| 4b | Elevation in the lap sim (gradient, crests and dips), Mount Panorama, Bathurst | Done |
| 5 | Brake-by-wire and energy recovery: blend regeneration, friction and engine braking under power and energy limits while keeping brake balance stable; caliper and motor transients; rear disc temperature | Done |
| 6 | Gearbox health monitoring: synthetic test-bench data (vibration, oil temperature) with injected faults, load-normalised anomaly detector, fault classifier, run-to-failure | Done |
| 7 | Brake-by-wire controller in C, in the loop over CAN with E2E protection, timeouts and plausibility checks, fault injection, unit tests, MISRA checks, ISO 26262 safety concept | Done |
| 7b | The same firmware on a real microcontroller (for example an STM32 with CAN), talking to the simulation through a USB-CAN adapter | Optional |
| 8 | Interactive web dashboard, gearbox layout design (tooth counts, gear sizing, DXF), technical write-up | Done |

Side quest that fits any time now: **an online tyre friction estimator** (recursive least squares
or a small neural network on slip and deceleration signals) so the slip controller finds
the grip peak by itself on any surface.

## Project layout

```
src/brakelab/
  tyre.py         Pacejka Magic Formula, combined slip, surface presets
  vehicle.py      Quarter-car parameters (road car and race car)
  controllers.py  No ABS, rule-based ABS, PI slip controller
  simulation.py   Fixed-step simulation, metrics, ideal stopping distance
  scenarios.py    Controller x surface comparison and Markdown table
  two_axle.py     Two-axle car, brake systems, ideal balance, simulation (phase 2)
  thermal.py      Brake disc temperature and friction fade (phase 2)
  scenarios2.py   Balance sweep, race stint, repeated road stops (phase 2)
  planar.py       Single-track model: yaw, sideslip, path (phase 2b)
  scenarios3.py   Brake and swerve, trail-braking stability map (phase 2b)
  powertrain.py   Engine, motor, gearbox, drive shaft, differential (phase 3)
  drivetrain.py   Acceleration simulation with shifts and split grip (phase 3)
  scenarios_drivetrain.py  Acceleration, shift point, shift time, diffs (phase 3)
  laptime.py      Track model, lap simulator, gearbox designer (phase 4)
  telemetry.py    Curvature from X/Y, FastF1 loader, correlation (phase 4)
  scenarios_lap.py  Lap, engine braking split, shift cost, gearing (phase 4)
  tracks.py       Real circuits from public facts: Mount Panorama (phase 4b)
  scenarios_bathurst.py  Bathurst lap, climb and descent split (phase 4b)
  bbw.py          Rear brake-by-wire, regen limits, transients, disc heat (phase 5)
  scenarios_bbw.py  Recovery rules x brake systems, transient and disc studies (phase 5)
  bench.py        Synthetic gearbox test bench with injected faults (phase 6)
  health.py       Features, load-normalised anomaly detector, classifier (phase 6)
  scenarios_health.py  Severity sweep, classification, run to failure (phase 6)
  hil.py          CAN codec, ctypes wrapper, virtual bus, fault injectors, SIL loop (phase 7)
  scenarios_hil.py  Back-to-back and fault-injection studies (phase 7)
  gearbox_design.py  Tooth counts, gear sizing, layout search, DXF export (phase 8)
  dashboard.py    Data export for the web dashboard (phase 8)
  plotting.py     Figures
  cli.py          `brakelab compare | balance | thermal | corner | drivetrain | lap | bathurst | bbw | health | hil | gearbox | dashboard | correlate`
firmware/         C99 brake-by-wire controller, CAN codec, unit tests, Makefile (phase 7)
tests/            Physics and controller checks
docs/figures/     Generated plots
docs/safety_concept.md  ISO 26262 style functional safety concept (phase 7)
docs/dashboard/   Interactive dashboard (static page plus data.json) (phase 8)
docs/writeup.md   Technical write-up of the whole project (phase 8)
```

## Limitations (for now)

- One lumped tyre per axle: no lateral load transfer, roll or individual wheels yet
  (a 7-DOF model is the natural next step for the vehicle side).
- The straight-line models (phases 1 and 2) still use load-insensitive tyres.
- Load transfer is quasi-static, so suspension pitch dynamics are not modelled.
- Between braking zones the discs only cool. Acceleration and engine heat are not modelled.
- Vehicle speed is given to the controller rather than estimated from wheel speeds.
- The drivetrain runs in a straight line on its own model. Coupling it to the cornering
  model, and modelling the clutch slip and gear synchronisers in detail, come later.
- A seamless shift is idealised as an instant ratio change.
- The lap simulator is quasi-steady-state: no transient yaw or suspension dynamics, and
  a fixed racing line. Phase 5 blends braking on the lap's fixed speed trace; regen does
  not yet change the lap (no deployment, no state of charge, no part-throttle harvesting).
- Track camber and banking are not modelled yet, and Bathurst has plenty of both
  (The Dipper and Forrest's Elbow in particular). Real-track corner radii are estimates.
- The phase 6 bench data is synthetic: real gearboxes have more vibration sources,
  transfer paths and sensor quirks. The pipeline (features, normalisation, detector,
  classifier) is what carries over to real data.
- Phase 7 is software in the loop on a PC. The firmware has not run on a microcontroller
  yet, so interrupt timing and a real CAN controller are untested, and the actuators
  are first-order models.
- The gearbox design sizes gears for peak torque with short-life race limits and
  simplified tooth shapes. Shafts, bearings, the casing and fatigue over a duty cycle are
  not designed yet.
- Tyre, brake and car parameters are representative, not any manufacturer's data.

## License

MIT
