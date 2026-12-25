# config/spacecraft

Target geometry, one file per mission design. A geometry file declares the occupied components, the attachment patches and the target's mass and inertia. It declares no chaser hardware: `SpacecraftMissionDesign` in `mission/lifecycle/configuration/design.py` holds the default chaser mass, fuel, thrust and specific impulse. A file with the schema `orbexa.spacecraft-mission.v1` wraps such a geometry and declares the chaser hardware too; see [mission configuration](../../docs/configuration.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `envisat.json` | Eleven occupied components, eight attachment patches, target mass and inertia for the default Envisat study. | `models/geometry/composite.py` parses it | `run.py`, `serve.py`, `mission/lifecycle/configuration/design.py` |
| `observer.json` | A synthetic 1,340 kg satellite with two attachment patches, wrapped with its chaser hardware and gains. | `models/geometry/composite.py` parses it | `run.py` with `--spacecraft` |
| `stage.json` | A synthetic 2,810 kg spent upper stage with three attachment patches in one row, 2.4 m apart, wrapped with its chaser hardware and gains. | `models/geometry/composite.py` parses it | `run.py` with `--spacecraft` |
