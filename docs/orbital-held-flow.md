# Analytical orbital holds and separate endpoint refinement

`orbexa.proofs.orbital` bounds where the six-state analytical orbital model can go during one hold. A hold is an anomaly interval in which the commanded input is constant. The module first builds a continuous Picard proof, an interval integration that encloses every state during the hold. It then computes a second box for the end state from the variation-of-constants (VoC) formula. It performs no mission execution, fleet admission, terminal handoff or fallback dispatch.

In the package, only `orbexa.mission.execution.nominal.NominalTubePropagator` uses this module. For each performance hold of the nonlinear mission it proves the end state of the nominal model, which is the point model that the controller plans with. The midpoint of the proved box becomes the next nominal centre. The box radius widens the tracking tube around that centre. If the proof is unresolved, the performance proposal is refused and the stored fallback feedback applies. This proof says nothing about the physical plant: physical admission uses separate nonlinear flow proofs.

Import the service directly. The proofs use Arb interval arithmetic from the optional `python-flint` package, which is imported only when a proof runs. If it is unavailable, the result is unproved with status `UNAVAILABLE`. A failed enclosure has status `UNRESOLVED`; it never grants admission.

## Explicit context and request

`OrbitalHoldContext` holds the assumptions that all holds share.

| Field | Meaning |
|---|---|
| `model` | `OrbitalModelBounds`, the prior: the ranges that the eccentricity, the two drag parameters and the phase can take, with one fixed semi-major axis and gravitational parameter |
| `anomaly_domain` | Exact first and last anomaly, rad |
| `input_limits` | Box of the physical input limits on three axes, m/rad² |
| `acceleration_disturbance` | Box of the process disturbance on three axes, m/rad² |
| `model_source_sha256` | SHA-256 hash of the declaration of the physical model |
| `reachability_config` | `ReachabilityConfig`, the settings of the interval proof, with at least 128 proof bits |

The service never replaces the prior with an estimated point or a narrower box. The caller must establish that the declaration contains the physical plant. The hash identifies the declaration. It is not evidence that the declaration is accurate.

`OrbitalHoldRequest` declares one hold.

| Field | Meaning |
|---|---|
| `initial_state` | Box of the complete six-component state at the start, m and m/rad |
| `constant_input` | Box of **constant** input vectors, m/rad² |
| `start_anomaly` | One exact start, rad |
| `hold_width` | One exact positive width, rad |
| `varying_actuator_error` | Box of the actuator error, which may vary during the hold, m/rad²; zero by default |

This method does not cover uncertain clocks, jitter, plants with nonlinear inertial or J2 dynamics, or coefficient functions supplied by the caller.

The constant input box must cover the binary number that is actually held as the command, and any constant variation of it that is permitted. The service checks that the constant input plus the varying actuator error fits the physical input limits. A box of the wrong dimension, a hold that leaves the anomaly domain and an input outside the limits raise a `ValueError`; they return no result. The service adds the varying error to the process box once in the Picard proof and once in the separate endpoint residual. The declared process box itself stays visible and unchanged. If that box already includes an actuator error, do not declare the same error a second time as an independent one.

This example proves one hold. Decimal strings keep the declared numbers exact.

```python
from orbexa.common.intervals import IntervalBox
from orbexa.common.serialization import fingerprint
from orbexa.proofs.orbital import (
    OrbitalHoldContext,
    OrbitalHoldProofService,
    OrbitalHoldRequest,
)
from orbexa.proofs.reachability import OrbitalModelBounds, ReachabilityConfig

retained_prior = OrbitalModelBounds(
    eccentricity=("0.01", "0.02"),
    alpha=(0, "1e-7"),
    beta=(0, "1e-7"),
    semi_major_axis=7178137,  # m
)
context = OrbitalHoldContext(
    model=retained_prior,
    anomaly_domain=(0, "0.01"),
    input_limits=IntervalBox((-100,) * 3, (100,) * 3),
    acceleration_disturbance=IntervalBox(("-0.01",) * 3, ("0.01",) * 3),
    model_source_sha256=fingerprint(retained_prior.as_dict()),
    reachability_config=ReachabilityConfig(precision_bits=192),
)
service = OrbitalHoldProofService(context)
request = OrbitalHoldRequest(
    initial_state=IntervalBox.from_center_radius(
        (2, 0, 0, 0, 0, 0), ("0.001",) * 3 + ("0.01",) * 3
    ),
    constant_input=IntervalBox.point((1, 0, 0)),
    start_anomaly=0,
    hold_width="0.001",
    varying_actuator_error=IntervalBox(("-1e-6",) * 3, ("1e-6",) * 3),
)
proof = service.prove(request)
if not proof.proven:
    raise ValueError(proof.as_dict()["reason"])

# Geometry uses the unchanged original continuous swept witness.
swept_states = proof.picard_flow.swept_state
# A successor uses this separate endpoint.
complete_successor = proof.endpoint
print(complete_successor.float_bounds())

# Stored evidence is proved again, not trusted by its saved status.
restored = service.rebuild(proof.as_dict())
```

The numbers above only illustrate the call. A mission must supply boxes, clocks and declarations that it can justify; sampled maxima do not qualify. This example selects no physical command and advances no state.

## Endpoint theorem

Let $q$ denote anomaly, $h>0$ the exact hold width, and $x$ the six-state position/anomaly-derivative vector. Let $\theta$ range over the original retained physical prior. Let $F(q,\theta)$ and $b(q,\theta)$ be the shared analytical orbital matrix and affine term, and let $B=[0;I]$ inject acceleration. Let $u_c$ be one unknown constant vector in the constant-input box $U_c$. Let $e_v(q)$ be varying actuator error in $E_v$. Let $w(q)$ be the six-state lift $[0;d(q)]$ of the original three-axis process acceleration, and let $W$ be its lifted box. The physical equation is

\[
x'=F(q,\theta)x+b(q,\theta)+Bu_c+Be_v(q)+w(q).
\]

The service builds the Picard certificate itself. The certificate supplies a box $Y$ that contains every state during the hold, called the swept box, and a Picard endpoint $P$. One private function evaluates the coefficients for both proofs. No input-dependent model or alternate nominal point is substituted.

Choose any exact constant matrix $F_0$ and exact vector $b_0$. The implementation uses exact rational midpoints of the start coefficient enclosures under the full prior. Let $r_{\max}$ bound the componentwise magnitude of

\[
r=(F-F_0)Y+(b-b_0)+BE_v+W
\]

over the complete hold and prior. Define $E=\exp(F_0h)$ and $G=\int_0^h\exp(F_0s)\,ds$. The top blocks of the exponential of $h\begin{bmatrix}F_0&I\\0&0\end{bmatrix}$ produce $E$ and $G$ without inverting $F_0$. Entrywise comparison gives $|\exp(F_0t)|\le\exp(|F_0|t)$, so a sufficient endpoint is

\[
V=EX_0+G(b_0+BU_c)
+[-h\exp(|F_0|h)r_{\max},\ h\exp(|F_0|h)r_{\max}].
\]

The returned endpoint is the exact intersection $V\cap P$. If the intersection is empty, the result is `UNRESOLVED`. The residual and the matrix exponentials use Arb arithmetic that rounds outward. A narrower endpoint box only means that the interval method overestimates less. It does not reduce the physical uncertainty, and it does not establish a small tracking error.

The coefficient enclosures, $F_0$, $b_0$ and the matrix exponentials depend on the start anomaly and the width, not on the chaser. The service keeps those of its latest hold, so the other chasers of the same hold reuse them. Saved service state leaves them out.

It matters that the input is constant. Take a planar rotation generator as $F_0$ and one full rotation as the hold. Then $G=0$, so every constant input leads from a zero initial state to a zero endpoint. A varying input that rotates opposite to the transition can still accumulate to a nonzero endpoint. The varying actuator error therefore cannot enter through $GU_c$ as if it were constant. It belongs in the residual.

## Proof identities and saved data

The endpoint step does not change the `FlowCertificate` of the Picard proof. The certificate keeps its segments, its swept box, its bounds on physical velocity and time, and its fingerprint. The endpoint has its own method name, `arb-voc-affine-orbital-endpoint-v1`, and its own schema, `orbexa.orbital_endpoint.v1`. A record with the schema `orbexa.orbital_hold.v1` joins the two. It contains both certificates and their fingerprints, the exact requests, the full context, the SHA-256 hashes of the three proof source files, and the precision and backend version.

`prove` runs the Picard proof itself. It accepts no flow certificate and no coefficient function from the caller. `rebuild` takes a saved record with status `PROVEN`. It checks the context, the source hashes and the method names. It then proves the original request again and requires the complete new record to equal the saved one. A result object, a `PROVEN` status, a fingerprint or a source hash alone proves nothing, because any caller can construct such an object. Rely only on a result that `prove` or `rebuild` has just returned.

The optional argument `swept_entry` of `prove` gives the Picard proof a larger initial box. The service requires this box to contain the initial box of the request. Everything else in the two proofs is equal: the model, the input box, the start, the width and the disturbance. The swept box of the larger proof therefore encloses every trajectory of the request. This follows from the inclusion of the two requests. Two interval boxes that are computed separately need not be nested.

The module records the SHA-256 hashes of its proof source files when it is loaded. A service refuses to prove when a file on disk differs from the loaded code, or when the service was saved under other hashes. `rebuild` refuses a record when its context, prior, domain, input or process declaration, precision, source files or backend version differ. Such a change needs a fresh proof. Every proof remains conditional on its declarations. The declared model must contain the real plant. The real state at the start must lie in the initial box, and the held command must lie in the constant-input box. The real actuator error and the real process disturbance must stay inside their declared boxes during the whole hold.

A proved endpoint alone admits no motion. A caller that wants to admit a fleet hold with it must also keep the swept witness of every chaser, prove the joint separation of every component and pair, keep an exact clock, check that each complete endpoint lies in the entry region of a successor, and admit that successor separately. This module establishes none of those larger outcomes.
