# Model identification and kinematics

How the motor model and the geometry used by every controller were obtained. Run these scripts
**from this folder**; the results are written by hand in `scripts/parameters.m`.
Back to the [scripts README](../README.md).

| step | script | result |
|---|---|---|
| 1. Motor model | `actuator_model.m` | $`G(s)=k/(s(\tau s+1))`$: the electrical pole is negligible |
| 2. Identification | `multisine_design.m` → `identification.m` | `k`, `tau` per motor (grey-box fit on a periodic multisine); the `*_load` ones (linkage attached) are used for control |
| 3. Kinematics | `kinematics.m` (writes `FK_classic.m`, `J_classic.m`) | closed-form forward kinematics and Jacobian of the five-bar linkage; inverse kinematics solved numerically |
| 4. Singularities | `singularities_check.m` | serial / parallel / degenerate singularities; safe square around home $`|q| \le 24.4°`$ (parallel singularity) |
| 5. Friction and delay | `fit_friction.m` | Coulomb friction and input delay of the **simulated plant** only (`*_plant`, `Td`, `Vc` in `parameters.m`, section 5) |

The simulated plant (`Model_*.slx`) adds that friction and delay to the identified model, so the
simulation behaves like the bench; the controllers are designed on the model without them.
