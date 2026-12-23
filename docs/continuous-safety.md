# Continuous held-input reachability

## Verdict

**Pass with stated conditions for the continuous affine model and a supplied
held candidate.** A hold is an interval in which the commanded acceleration stays
constant. `proofs/reachability.py` encloses the complete motion during one hold,
between the samples as well, and includes numerical rounding. A successful flow
certificate is independent of the executor's numerical plant integration. It proves
where the chaser can be, not that the hold is safe: separation from the target and from
the other chasers is proved by the [fleet fallback](fleet-fallback.md) layer. File
names in this guide are relative to `scripts/`, the folder of the `orbexa` package.

The nonlinear mission uses this flow enclosure for the nominal centers of its tubes,
through `proofs/orbital.py`. The chasers of that mission have a separate nonlinear
enclosure in `proofs/nonlinear.py`.

A flow certificate has the status `PROVEN`, `UNRESOLVED` or `UNAVAILABLE`. Only
`PROVEN` permits the checked hold. The Arb interval arithmetic
comes from the optional package `python-flint`, which the `certification` extra
installs. The code imports it only when a proof starts. (The bounded examples below
used version 0.8.0 on CPython 3.11, Windows x64.) A missing package gives
`UNAVAILABLE`; exhausted resources and unresolved domains give `UNRESOLVED`. Unexpected program exceptions propagate. No failure is converted to a
positive certificate.

## Conventions and assumptions

The frame is `physical-lvlh-v1`: the x axis is opposite transverse motion, y is
radially outward and z follows orbital angular momentum. The independent
variable is unwrapped true anomaly. State velocities are derivatives with
respect to anomaly, not seconds. Physical geometry uses metres.

The certificate is conditional on all of the following premises:

1. The actual free-flight state satisfies the maintained analytical affine
   orbital model throughout the declared hold. All omitted acceleration is
   contained in the supplied acceleration-disturbance box. This is a model
   premise; it does not validate an atmosphere, J2 model, contact law or hardware.
2. The initial state, actual held acceleration, start clock and actual hold
   duration belong to the explicitly supplied boxes. Nonconstant actuator error
   is also allowed if its acceleration remains within those input bounds.
3. The true eccentricity, both drag constants and phase lie in the complete
   parameter box. The semi-major axis and gravitational parameter have the
   declared fixed values. The retained orbital denominator is positive.
4. Arb, Python rational arithmetic and the execution platform behave according
   to their specifications. This is a numerical certificate with an explicit
   implementation trust boundary, not a machine-checked proof of that software.

For a trajectory spanning several holds, initialize each successor from its
predecessor's **certified endpoint box**, or intersect that box with a new
measurement box known to contain the true state. Resetting to a numerically
integrated point at every hold establishes isolated statements about different
initial states; it does not establish one continuous trajectory. A method that
narrows the parameter box with a discrete numerical map cannot establish the
continuous-model parameter premise without a separately valid model-mismatch bound.

## Symbol, shape, unit, and frame table

| Symbol | Meaning and role | Shape and units |
|---|---|---|
| q | Actual unwrapped anomaly clock | Scalar, rad |
| s | Elapsed anomaly since the hold starts | Scalar, rad |
| Q0 | Box for the actual start clock | Interval, rad |
| H | Box for actual nonnegative hold duration | Interval, rad |
| x, p, v | State, position, and anomaly derivative of position | 6, 3, 3; m and m/rad |
| X0 | Initial measurement or predecessor endpoint box | Box in state coordinates |
| u, eta | Held acceleration and additional bounded acceleration | 3; m/rad² |
| theta | Eccentricity, target drag, chaser drag and phase | Four parameters; phase in rad |
| a, mu, h | Semi-major axis, gravitational parameter, angular-momentum constant | m, m³/s², m²/s |
| T, Y, F | One clock interval, candidate swept state box, derivative enclosure | Interval, state box, state-derivative box |
| delta | Width of one integration substep | Scalar, rad |

## Line-by-line audit

| Location | Claimed step | Status | Issue or required condition | Correction |
|---|---|---|---|---|
| `_exact`, `_ArbArithmetic.scalar` in `common/intervals.py` | Interpret supplied floating values | Valid | Float means its exact binary rational value, not an intended decimal | Strings or `Fraction` express exact decimal/rational bounds |
| `_ArbArithmetic.interval` in `common/intervals.py` | Enclose all parameter/clock values | Valid under condition | Arb's ball operations obey containment semantics | Midpoint/radius rounding is included by Arb |
| `_orbital_coefficients`, called by `enclose_orbital` | Enclose every orbital coefficient | Valid under condition | Positive denominator and h² over the complete domain | Evaluate sin, cos, exp and nonlinear parameter products as balls |
| `_picard` | Prove continuous swept containment | Valid under condition | Strict componentwise self-inclusion | Check `contains_interior`, not agreement between sample values |
| `_integrate` | Compose continuous endpoint boxes | Valid under condition | Complete finite partition, no unproved gap | Exact rational durations and finite adaptive subdivision |
| Candidate/backup integration | Recursive feasibility | Not established by this guard alone | Need a backup at every certified successor | Supply an invariant admissible backup set or a valid terminal argument |

## First consequential error addressed

A sampled numerical trajectory, even one with small steps and safe endpoints, has an
unproved integration remainder and can miss a collision between two samples. Bounds
on its difference from another sampled trajectory do not repair that gap.
This module uses a continuous integral inclusion instead. It changes neither
the optimizer nor the executor's numerical integrator; their outputs may
propose a candidate, while this independent guard accepts only a proved hold.

## Corrected derivation

### Full-domain orbital coefficients

Let eccentricity be e, target drag be alpha, chaser drag be beta, and orbital
phase be q0. Let E be the exponential factor, D the orbital denominator, r_o
the orbital radius, k its logarithmic derivative, C its curvature coefficient,
gamma the drag difference and d the relative damping coefficient. Their
definitions, including the eccentricity dependence of h, are

```math
h^2=\mu a(1-e^2),\qquad
E=\exp(2\alpha q),\qquad D=E+e\cos(q-q_0),
```

```math
r_o=\frac{h^2(1+4\alpha^2)}{\mu D},\qquad
k=\frac{e\sin(q-q_0)-2\alpha E}{D},\qquad
C=\frac{(1+4\alpha^2)E}{D},\qquad
\gamma=\beta-\alpha,\qquad d=2k-\gamma.
```

The acceleration block is A_a and its affine forcing is f_a. Both are
evaluated over the full anomaly and parameter boxes, including every interior
parameter value:

```math
A_a=\begin{bmatrix}
1-C&-d&0&d&2&0\\
d&1+2C&0&-2&d&0\\
0&0&-C&0&0&d
\end{bmatrix},\qquad
f_a=\begin{bmatrix}\gamma r_o\\-\gamma r_o k\\0\end{bmatrix}+u+\eta.
```

The top block is p'=v. These are the coefficients of
`models/dynamics/orbital.py:OrbitalDragDynamics` with an authoritative semi-major axis.
No parameter-corner extremum assumption is used. Dependency overestimation
can widen the enclosure or prevent a proof; it cannot justify discarding an
interior parameter value.

### Continuous Picard enclosure

Within one proposed substep, T encloses every actual anomaly and X encloses
its initial state. Let A(T,Theta) and f(T,Theta) enclose the matrix and forcing.
For any state box Y, define F(Y) as the componentwise affine derivative
enclosure. Define P(Y) as the integral Picard box:

```math
F(Y)=A(T,\Theta)Y+f(T,\Theta),\qquad
P(Y)=X+[0,\delta]F(Y).
```

The implementation accepts a substep only when every component of P(Y) is
strictly inside the corresponding component of Y. Suppose a solution first
leaves Y at elapsed anomaly s. Before that exit its derivative belongs to the
convex box F(Y); integration gives its state in X+sF(Y), which lies in P(Y),
strictly inside Y. This contradicts the first exit. The affine coefficients
are bounded and locally Lipschitz in state on the positive-denominator domain,
so finite-time continuation is valid; bounded measurable additive forcing
gives the corresponding absolutely continuous solution. Thus the complete
substep stays in Y.

Let X_next denote the endpoint enclosure. Since the integral average of a
box-valued derivative remains in that convex box,

```math
x(s)\in Y\quad(0\le s\le\delta),\qquad
X_{next}=X+\delta F(Y).
```

This includes all local integration error without estimating an RK4 or Taylor
remainder. It is conservative first-order interval integration. If self-inclusion
fails, or if the orbital denominator is not proved positive, the code divides the
substep by two in exact arithmetic. After a successful step, the width may grow again,
up to `max_step`. The remaining exact duration is divided into equal parts. Otherwise
a last part shorter than `min_step` could remain. `min_step`, `max_substeps` and a
finite Picard iteration limit bound the work. Exhaustion returns no usable endpoint.
`ReachabilityConfig` holds these settings. By default, a substep lies between 1e-12 and
0.002 rad, a hold takes at most 4096 substeps, one attempt takes at most 16 Picard
iterations, and Arb computes with 128 bits. Strict padding and inflation only propose a
candidate Y; they are never substitutes for the inclusion predicate.

When the actual stop time is uncertain, the terminal box is the union of
validated partial-step integral boxes over all elapsed times in H. The swept
box covers the complete latest possible hold. A zero-duration hold returns
the supplied initial box.

Let nu denote the positive anomaly rate and v_t the LVLH coordinate derivative
with respect to seconds. The optional physical-velocity and elapsed-time
enclosures, `swept_physical_velocity` and `elapsed_seconds`, use

```math
\nu=\frac{h\exp(-\alpha q)}{r_o^2},\qquad
v_t=\nu v,\qquad dt/dq=1/\nu.
```

The reported physical velocity is a coordinate derivative in LVLH. It is not
an inertial relative velocity without the frame-rotation term. When `enclose_orbital`
reports `elapsed_seconds`, the lower end is always 0, so only the upper end bounds the
hold in seconds.

### Candidate and backup composition

An evaluated candidate can be certified as follows: enclose its complete hold,
check the geometry over the swept box, check all applicable state and actuator bounds, and
feed its certified endpoint into the successor certificate. A finite backup
sequence can be composed by the same endpoint-containment argument. This
establishes a finite safe sequence, conditional on its model and geometry
bounds.

Recursive feasibility additionally requires an admissible backup from every
possible successor state and clock, including the latest permitted execution
delay. For an infinite-horizon claim, a terminal set must itself be invariant
under an admissible backup policy, with all input, state and geometry bounds
proved. An optimizer returning a previous plan, zero command, sampled hover,
or a finite list of certified holds does not supply that invariant terminal
argument.

## Domain-specific checks

This free-flight certificate applies before contact. Contact, attachment,
detumbling and deorbit need their own mode dynamics and transition contracts.
Physical deployment correctness and allowable thrust cannot be inferred from
this affine flow computation.

## Sanity and numerical checks

The following bounded development probes were run outside the repository,
under the workspace `work/completion-2026-10-14/reachability` directory. They
are evidence about these examples, not an exhaustive proof of the software.

| Example | Observed result |
|---|---|
| Zero one-dimensional field with a non-dyadic initial interval | Exact initial interval retained; six validated substeps across a binary .01 hold |
| One-dimensional identity field | Endpoint contains independently evaluated Arb exp(.01) |
| No-drag circular six-state model, .00049 rad | Endpoint contains the analytic mapped HCW solution evaluated independently at 192 bits |
| Interior eccentricity/drag values | Three independent high-accuracy numerical trajectories stayed inside the full-box flow; those numerical comparisons alone are not proof |
| Domain failure and explicit budget exhaustion | Both return UNRESOLVED without a usable endpoint |

## Unresolved ambiguities

Bounds on omitted physical acceleration need an independent source. Parameter boxes fitted to numerical trajectories need a
continuous-model consistency argument before serving as physical guarantees.
The reachability proof cannot prove those input premises.

Arb's contract is documented in the primary
[FLINT real-ball reference](https://flintlib.org/doc/arb.html): operations enclose
all point choices, and strict containment is a set predicate. The
[python-flint real-number interface](https://python-flint.readthedocs.io/en/stable/arb.html)
documents directed endpoint extraction and exact mantissa/exponent export.
The implementation extracts those exact rational bounds; printed decimals are
for inspection. FLINT also documents the usual software-correctness limits in
its [technical conventions](https://flintlib.org/doc/issues.html).
