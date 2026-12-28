# ORBEX-A completion and release plan

> For agentic workers: execute with subagent-driven-development and review each
> workstream independently. Repository rules prohibit test and validation
> infrastructure. Run qualifications as real examples. Their inputs go in
> `./data/` and their evidence in `./results/`; both are gitignored.

## Decisions recorded (24 November 2026)

- **Timing hardware:** no fixed reference machine. Each run records its host
  fingerprint: CPU model, core count, OS, Python, IPOPT and GEKKO versions.
  L7 is measured and reported per host.
- **Paper:** the conference paper is already published: *Capturing Tumbling
  Objects in Orbit with Adaptive Tube Model Predictive Control*, IEEE Aerospace
  Conference 2025, doi:10.1109/AERO63441.2025.11068695, linked from
  aaronjs.me/research/orbex-a/. The completion results become a follow-up
  journal paper. W9 prepares them.
- **Data and results:** stored in the checkout under `./data/` and
  `./results/`, with one modular layout (`scripts/common/layout.py`).

**Goal:** Close every open claim in [mission readiness](../../mission-readiness.md).
Then publish the paper results package and a tagged final release.

**Done means:** Every item in the obligation ledger ends in one of two states.
**Demonstrated** means a source-bound closed record satisfies the gate.
**Bounded** means a rigorous negative or limit result exists: a proof, a
certified bound, or a measured characterization that the paper states as a
finding. "Under investigation", "remains unverified" and "still needs" may not
appear in the released docs.

**Architecture constraints (from `AGENTS.md`):** Keep the GEKKO/IPOPT nonlinear
path as the reference. Any added proposal backend must pass the same independent
admission. Keep the formulation and solver boundaries. Keep the `orbexa` → `scripts/`
mapping. Commit no generated evidence and no PDFs.

**Refusals in the code:** A refused input stays a `ValueError`, because callers refuse
on that type. A broad `except` stays only where a failure becomes a recorded result.
Each line that breaks a lint rule for one of these reasons names the rule and the
reason.

## Termination rule

This plan exists so the project actually ends. These four rules make that happen.

1. **Ledger freeze.** W0 records the complete obligation ledger. A new
   obligation found later is either fixed within the workstream that found it,
   or recorded there as a declared modeling assumption. The ledger does not grow.
2. **Attempt budget.** Each gate gets a fixed number of design iterations. When the
   budget is spent, the workstream writes up its strongest certified bound. The item
   closes as Bounded with the failure cause recorded.
3. **No retroactive upgrades.** Every result names its source hash. A change to
   the source means rerunning the affected cases.
4. **One release candidate.** Studies run once, on a frozen release-candidate
   source (W8). A defect found after the freeze reopens only the cases it
   affects.

## Obligation ledger

The ledger, with the status, gate and evidence of L1 to L12, is in
[mission readiness](../../mission-readiness.md). This plan holds the work that closes it.

## Dependency order

```
W0 ─► W1b ─► W1 ─► W2 ─► W3 ─► W4 ─┐
                   W5 ─────────────┤
                   W6 ─► W7 ───────┼─► W8 (frozen RC) ─► W9 paper ─► W10 release
                   WS standards ───┘
```

W0 is the ledger, W1 the environment and W1b the layout of data and results. W2 is the
approach, W3 the contact and lock, W4 the attached flight to entry, W5 the online
execution, W6 the sensor visibility and W7 the identification of drag. WS holds the
repository standards. These workstreams are closed. The
[ledger](../../mission-readiness.md#obligation-ledger) names the evidence of each
obligation, and [claims and records](../../claims.md) holds the missions. W8, W9 and W10
are left.

## W8 Release-candidate studies (L10–L12)

- [ ] Freeze the release-candidate source and tag `v3.0.0-rc1`.
- [ ] Run the full matched factorial: adaptive/frozen × dynamic/tuned-fixed, for the central
  case and each held-out case. Include every failure. Left: the central arms adaptive/fixed
  and frozen/dynamic, which are running.
- [ ] Run the robustness sweep: spin, drag truth, noise, dropout, visibility and actuator
  error. Left: the case `fast-spin` with the
  [longer lock](../../claims.md#the-fast-spin-that-was-refused-at-the-lock), which is running.
- [ ] Fly the missions that lose all sensors. Two of them are running:
  - the Envisat case `late-arrival` of `config/outage-study.json`, without any sensor from
    800 to 845 s. The fleet has arrived, and the later stages are left;
  - the small satellite in the case `release-outage` of `config/observer-outage-study.json`,
    without any sensor from 5 to 155 s. The fleet
    [leaves the target first](../../fleet-fallback.md#leaving-the-target).
- [ ] Audit: matching source and input hashes, the complete grid, and the archived journals.
  Left: the central arms and every other mission that the
  [audit of the records](../../claims.md#audit-of-the-records) does not cover yet.

## W9 Paper results package

- [ ] Generate every figure and table from saved evidence through `NonlinearMissionPlots` and
  `LifecycleRenderer`. Keep the scripts in the package. Keep the outputs out of the commit.

## W10 Release

- [ ] Bump the version to `3.0.0` together with the tag.
- [ ] Publish the final Studio recording of the closed mission and export the selected evidence
  from `./results/` as a release bundle (optionally deposit it on Zenodo).
- [ ] Tag `v3.0.0`. After that, the repository accepts maintenance fixes only.

## Open follow-up

This is not an item of the ledger.

- [ ] **Drifting with the engines off as the last resort.** Numerically, a small satellite
  fleet that leaves the target and stops its engines about 200 s later then stays at least
  20 m away during the first 0.6 orbits and at least 168 m away from 0.6 to 10 orbits. The
  present interval proof covers only half an hour, because its sets grow with every step. A
  proof over whole orbits needs another set description, for example orbital elements.

## Risks

- **L9 is non-identifiable** at approach scale if the thruster bias may drift. The low coasts
  after capture do give a certified contraction (`estimation/membership/coast.py`).
