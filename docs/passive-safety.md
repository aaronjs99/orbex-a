# Drifting without engines

What happens if all engines of the fleet stop, and nobody can steer any more? This guide
describes a proof that the spacecraft then stay clear of each other for whole orbits, a
search for a small last burn that makes it possible, and what both show for the recorded
missions. The code is `scripts/proofs/clearance.py` (`FleetCoastClearance`),
`scripts/proofs/turning_body.py` (`TurningBody`), `scripts/control/last_burn.py` (`LastBurn`)
and `scripts/studies/passive.py`. The command is `orbexa-passive-safety`.

A [stored fallback plan](fleet-fallback.md) needs thrust, fuel and a prediction of the
errors, and it ends after some minutes. A drift needs nothing, and it is the last resort
when no plan is left. The proof of a plan cannot be used for it: its sets grow with every
step and cover at most half an hour.

## Which distance is proved

The proof starts from the box that the navigation of the mission has proved for the moment
of the stop: the inertial state of the target, and the state of every chaser relative to it.
It holds for every state in this box, every drag parameter of the declared intervals, and
every further acceleration up to a declared bound (`1e-8 m/s^2` by default).

Two spacecraft are *clear* when one of two proofs shows it:

- **By spheres.** The distance between their centers of mass is larger than the sum of the
  radii of the spheres around them. They then cannot touch in any attitude, so the rotation of
  the target does not matter. With a chaser radius of 0.55 m this distance is 21.1 m for
  Envisat, 5.5 m for the small satellite and 1.1 m for two chasers.
- **Beside the target.** The sphere around the chaser misses the body of the target itself,
  which turns. The sphere around Envisat is almost empty, and the fleet works inside it. This
  proof needs the rotation of the target, so it covers only the first minutes after the stop.

The grippers of the chasers are stowed inside their spheres, as during the approach.

## The proof

**One orbit for the whole fleet.** A box is formed that contains the target and all chasers.
`CoastSensitivityProof` encloses every orbit that starts in it, together with the derivative
of the motion with respect to the start and the drag parameter
([method](drag-identifiability.md#the-motion-in-orbital-elements)). For two spacecraft of the
fleet the vector between them at an output time is

$$
r(t) = F(t)\,d + Q(t)\,\bigl(M d + e\bigr),
$$

where $d$ is the difference of their starts and of their drag parameters. $F$ and $Q$ are
known matrices, and $M$ and $e$ are bounded by the proof. The navigation knows $d$ to
centimeters, although it knows the orbit of the target only to meters. The error of the orbit
itself cancels.

The box is made 0.5 m and 5 cm/s wider than needed on each side. When the proof is repeated for
other small burns, the starts are usually still inside, and the enclosed orbits are used again.

**Between two output times** the vector stays close to its chord. It bows by at most
$h^2/8$ times its largest second derivative, with $h$ the length of the interval. This
derivative is bounded by the gravity gradient times the distance, the drag of both
spacecraft and twice the unmodelled acceleration. The intervals grow from 5 s to 60 s,
because the spacecraft pass each other closely only near the start.

**From sets to a distance.** All admitted chords of an interval form a convex set of
vectors. The proof chooses one direction and bounds how far every vector of the set reaches
along it. This is a valid bound on the distance for every direction. The best one points to
the element of the set that is nearest to zero, and the GJK algorithm finds it to 1 mm.

**The first five minutes** have a second bound. The path of the vector also stays close to
the straight line with its first velocity, and after the time $t$ it is at most $t^2/2$ times
the largest second derivative away from it. This derivative counts from the stop on, so it
belongs to the largest distance since then. The bound uses only the start box of the two
spacecraft and not the maps of the whole fleet, so it is the better one shortly after the
stop. Each interval takes the better of the two.

**Beside the target** the same straight line is compared with the body. The rotation of the
target is proved from the attitude and the spin that the navigation had bounded at the stop,
for up to five minutes. This time is cut into windows of 0.1 to 1 s. In each window every convex
part of the body lies in the hull of its corners, which are known up to a small turn. A direction
separates the part from the chaser if the whole line reaches farther along it than all corners,
by more than the radius of the chaser. The GJK algorithm finds this direction too. If the
rotation cannot be proved, only the spheres count.

**The result** is a lower bound on the distance of every pair for every interval, and the
time windows in which all pairs are clear. In each interval the better one of the two proofs
counts. If a step cannot be proved, the proof ends there and the record states until when it
holds.

## A small last burn

Along the orbit, a small velocity change moves a spacecraft a long way: 1 cm/s shifts it by
about 180 m in every orbit. If a drift is not clear, one short burn of each chaser at the
stop may be enough to make it clear. `LastBurn` looks for such burns and keeps them small.

Every pair that is apart at the stop must stay clear from then on. If the spheres of two
spacecraft touch and nothing shows that they are apart, the pair must stay clear from the first
time on at which it is proved clear without a burn.

The admitted distance vectors move almost linearly with the burns. For fixed directions of
the bounds, the needed distances are therefore linear constraints on the burns, and a linear
program finds the smallest burns that keep them. The directions are then chosen again, and
the program is repeated until the burns hardly change. In every interval the program uses the
one of the two proofs that has more room at the present burns.

*The way past the body.* Beside a large target the smallest change of a drift that hits it often
ends in front of the body, although there is a way around it. The search therefore has several
starts: no burn, a drift in the present order along the orbit, and 51 common pushes of the whole
fleet, away from the target and to its sides. From each start the first five minutes are solved
first, and then the whole drift. The first burns that satisfy the constraints of the whole drift
are used. Most starts lead to the same way past the body. For a new way, the search first puts the
fleet in order along the orbit and solves the whole drift from there. If that fails, or if the way
is known, it solves the whole drift from the start itself.

*The proof decides.* The programs use ordinary floating-point numbers and prove nothing. The burns
that they find go through the complete proof above. If it fails, the search goes on from its paths
with a larger reserve, for six proofs at most. What is recorded is always the last proof.

*What the proof assumes about a burn.* All chasers start their burns at the stop. The thrust is
constant, keeps its direction in inertial space and has the least strength that the thrusters
reach in every direction, 0.108 m/s² in the recorded missions. Each component is wrong by at most
0.5% of the length of the burn (`--burn-error`), or in a flight by the declared error of the
thrusters. A burn of 30 cm/s then lasts 2.8 s, and the chaser ends it 42 cm behind the place that
a sudden change of the velocity would give. The start boxes of the proof are widened by this
distance, by the turn of the reference frame during the burn and by the change of gravity along
it.

## Stopping the engines in time

A fleet that gets no measurements any more flies its stored plans. The errors grow, and at
some point no new plan and no rotation of the target can be proved. With the study option
`drift_end_orbits`, the fleet stops its engines before that if it finds a drift that is
proved clear (`DriftEnd`, `scripts/mission/drift_end.py`). The option needs
[plans made ahead](fleet-fallback.md#planning-ahead-of-the-motion).

**The search.** As soon as no chaser has had a measured position for one update, the mission looks
for a late update of the stored plan after which a drift stays clear for the declared number of
orbits. It looks only at the part of the plan that is [proved without
measurements](fleet-fallback.md#how-long-a-stored-plan-lasts-without-measurements) and in which
the rotation of the target is proved. It tries the last update of this part first, and then always
the middle of the longest time without a trial. Once a drift is proved, only later updates are
tried. One [rehearsal](fleet-fallback.md#new-plans-during-an-outage) of the plan gives the boxes
of the chasers at every update. Each trial predicts the target at its update and proves the drift
from the boxes there. The boxes of the chasers get 5% wider first, because the thruster errors of
the flight are not those of the rehearsal. If the drift is not clear, the trial also looks for a
[last burn](#a-small-last-burn) of each chaser.

**The search does not hold up the flight.** It has one process on the computer of every chaser,
next to those for the commands and for the plans. Each process tries one update at a time while
the fleet flies. A trial takes 5 s if no burn is needed, but some take 25 s, so it helps to try
several updates at once. Before the first trial every chaser rehearses its own part of the plan,
and all processes wait for the longest part. A result counts only from the update at which its
process has finished it, for the flight and for the choice of the next trial. When the fleet gets
a new plan, the running trials end, because they belong to the old one. The simulation does not
run such processes. It computes each trial at once while the simulated clock stands still,
measures its time, and lets the result wait for that long. In a flight the search would need a
further processor of this speed on each chaser. The exchange of the results is not simulated. A
proof that is ready only after its own stop is of no use and is dropped. An update that may come
too early, judged by the longest trial so far, is tried only if no later one is left.

**The stop.** The fleet flies on until the update that was found, because the sensors may
return. If no later one is known by then, the engines stop. The proof is valid only if its boxes
contain the navigation boxes of that moment, and this is checked. Otherwise the fleet flies on,
rehearses its plan again from the present boxes, and the search starts again.

**No new plan after that.** Once such an update is known, the fleet stays on its plan and drops
every plan that was [made ahead](fleet-fallback.md#planning-ahead-of-the-motion). A new plan
might end without a safe stop, and the time between the end of its computation and its start is
too short for a proof. This holds while no chaser is measured. If the flight leaves the
rehearsal, for example because a hold needed wider bounds, the search starts again and new plans
are allowed. So that such a plan is still in time, the search first leaves out the last n updates
of the present plan, where n is `planning_ahead_updates`. It tries them when it has found no
drift before them, but a stop there does not keep the fleet from a new plan. If a new plan begins
exactly at a proved stop, the engines stop there, because no stop of the new plan is known yet. If
the search never finds an update, the mission ends as without the option.

**The arrival clock runs on.** A blind fleet can stay within 2 cm of its docking points. Then
an arrival attempt begins although no plan can meet the arrival limits, and the last missed
deadline ends the mission before any stop. The case `no-return` therefore allows
[further attempts](arrival-policy.md#further-attempts).

The mission then ends with the event `ENGINES_STOPPED`. It holds the last burns, the proof of the
drift and the distances of a simulated drift (`scripts/mission/drift_flight.py`). This simulation
starts from the true states, makes the burns with the simulated thrusters and turns the simulated
target. `drift_trials` in the mission data lists every trial with its process, its start, its
computing time and the update at which its result was ready. This update is `null` for a trial that
was ended early or that takes longer than the rest of its plan. The engines do not start again,
even if the sensors return during the drift.

**A mission that did this.** The case `no-return` of `config/observer-outage-study.json`
loses all sensors 674 s after the release, 2.0 m from the center of the small satellite. The
fleet [stopped its engines after 801.0 s](claims.md#the-same-satellite-when-the-sensors-never-return),
6.9 m from the center, and drifted. The search had first proved a stop at 784 s, then three
later ones, all in time. One orbit was proved in the flight and 4.06 orbits afterwards from the
same state.

**The same with eight chasers.** The fleet of Envisat lost all sensors 970 s after the release, 3.9
to 6.5 m from the center of the target. It
[stopped its engines 14.7 s later](claims.md#envisat-when-the-sensors-never-return), beside the
turning body, and one chaser made a last burn of 0.05 cm/s. Three of the nine stops that the search
tried were proved in time. One orbit was proved in the flight and two orbits afterwards.

Three earlier missions of this case failed, because the search was too slow or proved nothing:

- In the first one the search did not know the body of the target yet and proved nothing.
- In the second one it proved three stops, and each proof was ready too late, once by 1.2 s. A
  trial took 18 to 52 s, and only one ran at a time. Proofs made afterwards show a safe stop at
  each of 13 moments between the failure and the end, with a last burn of at most 17 cm/s.
- The third one flew with faster proofs, which take 6 to 24 s of processor time for these 13
  moments instead of 8 to 116 s, and with a process on every chaser. It proved 30 stops, all too
  late. For the first 13 every process had waited 25.5 s for a rehearsal of the whole fleet. The
  other 17 belong to retreats that were proved for less than 10 s.

In the fourth mission each chaser rehearsed only its own part of the plan, once for all trials.
This took 1.3 s.

## Results from the recorded missions

All engines are taken to stop at the start of every 20th update, from the first to the
arrival, and one orbit of 101 minutes is proved. This is computed from the saved navigation
boxes of two missions that kept their engines on.

**[Envisat, central mission](claims.md#record-of-the-central-mission), eight chasers, 43
stops.**

| Stop, after the release | Time in which contact with the target is not excluded | Largest last burn that ends this |
|---|---|---|
| 19 to 96 s | none; the chasers stay at least 28 m from the center of the target | none needed |
| 115 to 481 s | 0.3 to 4 minutes, when the fleet passes the target; it begins 8 minutes after the first of these stops and 40 s after those at 423 to 461 s | 0.1 to 12 cm/s |
| 500 to 538 s | 15 to 27 minutes, while the fleet drifts slowly near the target | 4 to 16 cm/s |
| 558 to 827 s | 6 to 11 minutes; 20 minutes after the stop at 635 s | 5 to 20 cm/s; 30 cm/s for the stop at 692 s |

Two chasers are always proved clear of each other, with and without the burns.

**So after each of the 43 stops, one burn of at most 31 cm/s is enough:** from the stop on, no
two spacecraft can touch for the whole orbit. This holds also in the last minutes of the
approach, when the eight chasers fly beside the body of Envisat, deep inside the sphere around it.

**[Small satellite that lost all sensors near the
arrival](claims.md#the-same-loss-of-all-sensors-when-the-fleet-leaves-first), two chasers, 48
stops.** After 24 of the stops no burn is needed. After the others 7.7 cm/s are enough, and
without a burn the time in which contact is not excluded lasts at most 4 minutes.

All sensors are out from 674 to 760 s, and the fleet leaves the target on stored plans. For
stops in this time five orbits were proved, which are 8.4 hours.

| Stop | Without a burn | Burn for five clear orbits |
|---|---|---|
| 673 s | contact with the target is not excluded for one minute | 3.2 cm/s |
| 692, 712 and 731 s | proved clear | none needed |
| 750 and 760 s | proved clear of the target; the two chasers may meet after 3.7 hours and after 5.3 hours | 0.3 cm/s and 0.2 cm/s |

At each of these moments the fleet can therefore stop its engines. It then needs no further
plan, no fuel and no prediction of the target's rotation for many hours.

The approach itself is not safe without a burn. From 115 s on the fleet of Envisat flies toward
the target, so a drift passes it. Only a stored plan or a last burn keeps it safe.

```bash
orbexa-passive-safety data/nonlinear/central/adaptive-dynamic/<run id> --every 20 --orbits 1 --last-burn
```

The command writes `engines-off.json`, with the proved distances and windows of every pair,
and `engines_off.png`, which shows for each stop when contact is not excluded and the largest
burn. A time without a proof is gray. One proof of an orbit takes about 5 s, and a search for
burns about 10 s for two chasers and half a minute to a minute for eight.

## Limits

- *Not excluded* does not mean that a contact happens. The bounds are worst cases.
- The search finds small burns, but it does not prove that no smaller ones exist. Its result
  depends on the start that leads past the body first.
- The jets of a last burn beside the target may hit it. The force on the target and the heat are
  not modeled.
- The results of the two recorded missions above were computed after the flights. With
  `drift_end_orbits` a mission computes the proof while it flies. Whether a proof is ready in
  time then depends on the speed of the computer. One flight per version of the search does not
  show how often it is in time.
- Gravity, J2, the density formula and the drag intervals are the declared ones. The drag
  parameter of a spacecraft is constant during the drift. A leaking thruster is covered only
  up to the declared acceleration.
- The error of the start grows with time. The drift after the stop at 731 s is proved clear
  for 7.1 orbits, and after 8.9 orbits nothing is proved any more.
- One box at the start contains the states of the whole fleet. A larger burn makes it wider and
  the proof weaker, so over many orbits a larger burn is not always the better one.
- The first state of an approach cannot be used: the position of the target is known only to
  5 km before the first measurement.
