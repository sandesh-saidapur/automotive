# BrakeLab: what a race car's rear axle does in a braking zone

*A technical write-up of the BrakeLab project. The [README](../README.md) has every
result table and figure. This page tells the story and gives the main numbers.*

## The question

In every braking zone a hybrid race car slows its rear axle three ways at once: the
friction brake, engine braking through whatever gear it is in, and regeneration by the
electric motor (the MGU-K). At the same moment the gearbox is changing down, one gear
every few tenths of a second. The driver only controls the pedal and a front/rear brake
balance.

So the question BrakeLab builds towards is: **how do you recover the most energy and
change down fast, while keeping the car stable?** Answering it needs models of tyres,
brakes, the drivetrain and the lap, then a controller, then evidence that the controller
is safe. That is the order the project was built in, one phase at a time, with tests at
every step.

## 1. Tyres and ABS (phases 1 and 2b)

Everything starts at the contact patch. The Pacejka Magic Formula gives grip as a
function of wheel slip: it peaks at about 10% slip and falls off when the wheel locks.
A quarter-car emergency stop from 100 km/h compares three strategies:

- A PI slip controller stops within **3% of the physical limit** on dry and wet roads.
  A locked wheel is 10% worse on dry and 29% worse on wet.
- On snow and ice a fixed slip target falls apart, up to 30% off the limit. The right
  target depends on the surface, which points to an online friction estimator.

A combined-slip tyre (braking and cornering share one friction circle) and a
single-track car model then show why ABS matters for steering. With locked wheels the
car can't turn at all, and trail-braking an F1-style car too hard spins it.

## 2. Brake balance and brake heat (phase 2)

A two-axle model adds load transfer, downforce and drag. On an 800 kg car with
downforce braking from 300 km/h:

- The best fixed balance is **58% front**, giving 95.8 m and a **5.4 g** peak. Each
  point off costs 1.4 to 1.9 m, and rearward of 58% the rear locks first, which means a spin.
- Carbon brakes need heat. A cold first stop is 8 m longer. Road brakes fade the other
  way: repeated stops get 26% longer as the discs overheat.

## 3. The drivetrain (phase 3)

This is where the project meets transmission engineering. The model covers an engine
plus MGU-K torque map, an 8-speed gearbox, torsional drive shafts and three
differentials.

- The race car does 100 to 200 km/h in **1.98 s**. The fastest upshift point is
  **13,500 rpm**, not the 15,000 rpm limiter, because the next gear lands closer to peak power.
- A 50 ms torque gap per shift costs 0.36 s from 100 to 300 km/h. That is the case for a
  seamless (zero-shift) gearbox.
- Launching with one rear wheel on ice, an open differential takes 36 s to reach
  60 km/h. A limited-slip differential takes 11 s.

## 4. Lap time, gearing and Bathurst (phases 4 and 4b)

A quasi-steady-state lap simulator puts the pieces on a track. It handles gear choice,
downshifts with engine braking, a gear ratio optimiser and, later, elevation.

- On Mount Panorama (Bathurst) the race car laps in **1:41.5** and the road car in 2:51.6.
  The hill costs the road car 2.8 s on the climb and gives back only 2.1 s on the descent.
  The race car, with more than twice its weight in downforce, barely notices it.
- Every 50 ms of shift gap costs **0.37 s per lap**. Engine braking does up to 40% of the
  rear axle's braking at the start of a braking zone.
- A FastF1 correlation tool compares the model with real F1 telemetry. It runs offline
  in tests and on any machine that can reach the F1 timing servers.

## 5. Brake-by-wire and energy recovery (phase 5)

Now the main question. With the 2026 rules (350 kW, 8.5 MJ per lap):

- **Without brake-by-wire the car would spin.** A hydraulic rear brake adds its share on
  top of engine braking and regen, so the rear axle gets about twice the braking its tyres
  can hold. Brake-by-wire takes engine braking and regen off the friction brake, so the
  balance stays where the driver set it. It costs 0.4 to 1.3 MJ of recovered energy per lap.
- **Braking alone can't reach 8.5 MJ.** Bathurst gives 4.2 MJ per lap from braking, so the
  rest has to come from harvesting on part throttle.
- **The rear carbon brakes run too cold** (367 °C on average, below the 400 °C they want),
  because regen does half the work.
- **The caliper is slow (30 ms) and the motor is fast (4 ms).** Letting the motor trim the
  caliper's lag cuts the balance wobble at each downshift by 4 times.

## 6. Gearbox health monitoring (phase 6)

Transmission test benches log hours of vibration and oil temperature. A simulated bench
replays the lap and adds four faults: a cracked 4th-gear tooth, wear, a bearing defect
and a blocked oil cooler.

The main idea is **load normalisation**. Vibration features swing far more with speed and
torque than with early damage. So each feature is first predicted from the operating
point using healthy data, and only the residuals are scored. The anomaly detector
(Mahalanobis distance, 0.5% false-alarm rate) is trained on healthy data only.

- It catches a failing oil cooler that a standard isolation forest misses, because hot oil
  looks normal at high load unless you correct for load.
- A random-forest classifier names the fault correctly 90% of the time, at severities it
  never trained on.
- In a 30-lap run to failure the cracked tooth is flagged on **lap 17 at 30% damage**, and
  the alarms point to 4th gear.

## 7. The controller in C, tested over CAN (phase 7)

A real brake-by-wire ECU runs C on a microcontroller. The phase 5 logic became C99
firmware with no heap and a fixed 1 ms task. It talks over CAN with an alive counter
and CRC on every frame, and goes DEGRADED then SAFE when data stops, freezes, is
corrupted, or the caliper doesn't follow its command.

Python compiles the firmware into a library and drives it frame by frame over a
simulated bus with 1 ms latency.

- The C version matches the Python reference to within **3.3%** of peak rear force.
- Lost, corrupted or frozen messages reach the safe state in **22 ms**. A caliper that
  loses pressure is caught in **47 ms**. The fault tolerant time from the hazard analysis
  is 50 ms.
- Without those checks, stale data puts **110 percentage points** too much braking on the rear.
- 49 C unit test checks pass, and MISRA C static analysis and clang-tidy are clean. An
  [ISO 26262 style safety concept](safety_concept.md) maps each safety requirement to its
  code and test.

## 8. A gearbox you could draw (phase 8)

The last step turns the ratios into gears. In a two-shaft race gearbox every gear pair
shares one centre distance, so the tooth counts of every pair must add up to nearly the
same number. A small design search picks the module, the tooth counts and the face widths.
Lewis bending and Hertz contact stress stay under race gear steel limits at 807 N·m
(engine plus MGU-K), and the search keeps the most compact result.

- The result is **module 4 mm, 128 mm centre distance**, all 8 ratios within 1%, faces from
  20.9 mm (1st) down to 7.1 mm (8th), and a 182 mm long gear cluster.
- The final drive is split into a 20:28 drop gear and a 9:36 bevel, giving exactly 5.6.
- The gear profiles export to DXF, so they open in any CAD package for detailed design.

The [dashboard](dashboard/index.html) shows the lap, the braking split, the fault
injection, the gearbox and the health monitor on one interactive page.

## What I would do next

- **Run the firmware on a real microcontroller** (an STM32 with CAN) through a USB-CAN
  adapter, to test real timing.
- **An online friction estimator**, so the ABS and the brake balance find the grip peak by
  themselves. Phase 1 showed where that matters.
- **Fit the car model to real telemetry** with the phase 4 correlation tool.
- **Lap-coupled energy management.** Regen does not change the lap yet. Adding deployment
  and state of charge would turn this into a strategy tool.
- **Detailed gearbox design.** True involute profiles, shaft and bearing sizing, and a 3D
  model of the casing.

## How it is built

Python 3.11+, numpy, matplotlib and scikit-learn for the models, and C99 for the firmware.
There are over 100 tests and CI on every push: ruff, pytest on three Python versions, and
a firmware job with unit tests, cppcheck (MISRA addon) and clang-tidy. Every figure and
number in this write-up comes from a `brakelab` command in the repository. All parameters
are representative, not any manufacturer's data.
