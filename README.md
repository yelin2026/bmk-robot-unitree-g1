# bmk-robot-unitree-g1

Robot plugin `unitree_g1` for **create_bmk** (generative BMK pipeline, `bmkgen`): the **Unitree G1** (29 DoF) with
**Dex1 two-finger grippers**, walking with GEAR-SONIC (`unitree_g1_loco`) or with the pelvis fixed at the stance.
create_bmk generates tasks, layouts and task USDs for it; the episodes run in plain Isaac Sim through the
evaluate_sim_bmk G1 runner (`tools/g1/run_episode.py`), with this repo's reference-solution server as the policy.

**End effector: Dex1 gripper only.** Dexterous hands (Dex3 ...) are not supported yet: `robot.hand` other than
`gripper` / `dex1` on the G1 is an error.

This repo holds code and small data (the kinematic URDF built from the USD joint frames, the Dex1 physics layer, the
arm joint frames). **The G1 robot USDs are not included**: download them (below).

```
bmk_robot_unitree_g1/          the plugin package
  plugin.py                    hooks: preset g1, s1b Dex1 rig, s3 card, s5 stance geometry + plan check, s6 build, export
  g1.py                        robot facts: joints, waist, tucked arms, Dex1 values, controller, s3 profile, s1b rig
  g1_reach.py                  arm IK of the runner (copy of evaluate_sim_bmk tools/g1/arm_ik.ArmKin): s5 + oracle
  g1_task.py                   s6: task USD per layout, manifest_g1.json, reference-solution plans, contract
  oracle_server.py             reference-solution policy server (protocol of tools/g1/run_episode.py)
  g1_export.py                 evaluation package of an accepted BMK (bmkgen-eval-g1/1)
  dex1_subtests.py             Dex1 rig sub-tests in Isaac (air close, clamp, hold)
  data/g1_dex1.urdf, g1_dex1_physics.usda, g1_arm_frames.json
tools/
  g1_accept.py                 acceptance (s7-s9 equivalent): reference solution + null policies on the sim hosts
  g1_episode.sh                one episode on a sim host (oracle server + evaluate_sim_bmk runner)
projects/                      project templates (our store sandbox BMKs: NAV, GRS, PLC, slot, cart; demo_g1_*)
docs/G1_PLAN.md                design notes (Chinese)
examples/site.example.yaml     EXAMPLE site config (hosts / paths are placeholders)
tests/                         plugin loads, presets, hand rejection, robot file resolution, reach (no Isaac)
```

## 1. Install into create_bmk

```bash
cd create_bmk
git submodule update --init robots/unitree_g1           # already listed in .gitmodules
# or a checkout elsewhere:  export BMKGEN_ROBOT_PLUGINS=/path/to/bmk-robot-unitree-g1
.venv/bin/python -m pytest -q robots/unitree_g1/tests
```

## 2. Robot assets

| file (under create_bmk's `paths.assets_root`) | what | source |
|---|---|---|
| `robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd` | walking G1 + Dex1 | Unitree G1 USD with Dex1 grippers (Unitree / the evaluate_sim_bmk G1 runner's robot files) |
| `robot/unitree_g1/g1-29dof-dex1-base-fix-usd/g1_29dof_with_dex1_base_fix1.usd` | `base: fixed` variant | same source |
| `unitree_g1_loco` (evaluate_sim_bmk submodule) | GEAR-SONIC locomotion policy | github `yelin2026/unitree_g1_loco` |

The kinematic URDF (`data/g1_dex1.urdf`) was built from the base-fix USD's PhysX joint frames; create_bmk cards store
it as `robots:bmk_robot_unitree_g1/data/g1_dex1.urdf` (`bmkgen.kin.resolve` finds it on any host the plugin is
shipped to; s5 / s1b remote runs ship `robots/`).

## 3. Use it in your BMK scene

```yaml
robot: {preset: g1}                  # walking; {preset: g1, base: fixed} for table-top tasks
tasks:
  templates: []
  capability:                        # templates the G1 reference solution runs: pick_place, place_on, place_slot,
    - {id: grs1, template: place_on, # shelf_to_cart, cart_to_surface, nav_point / nav_goto / nav_avoid
       src: <surface>, dst: <surface>, bind: {obj: apple}, en: ["Pick up the apple and put it on the counter."]}
```

```bash
.venv/bin/python -m bmkgen.cli run projects/my_g1.yaml --until s6_build          # task USDs, manifest_g1.json, plans
.venv/bin/python robots/unitree_g1/tools/g1_accept.py run projects/my_g1.yaml --slots simhost-a:0,1
.venv/bin/python -m bmkgen.cli export projects/my_g1.yaml                         # bmkgen-eval-g1/1 per task
```

evaluate_sim_bmk (main >= 8af29f9): `python3 tools/bmk_package.py check <package>` then `install`; a layout runs with
`tools/g1/run_episode.py --scene /geniesim_assets/<scene_usd> --base floating`, a batch with
`MANIFEST=... bash tools/g1/a2a/devbox_batch.sh`.

Episodes on your hosts (`tools/g1_accept.py`, `tools/g1_episode.sh`) read `SIM`, `MAP_FROM` / `MAP_TO`, `EVAL_CODE`,
`BMKGEN_CODE` (create_bmk copy on the hosts **with `robots/unitree_g1` inside**), `G1_CLI_HOST`.
