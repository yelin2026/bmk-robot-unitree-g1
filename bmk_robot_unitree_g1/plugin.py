"""create_bmk robot plugin `unitree_g1`: Unitree G1 29 DoF + Dex1 two-finger grippers, walking (GEAR-SONIC,
unitree_g1_loco) or with the pelvis fixed at the stance. The hooks are documented in create_bmk bmkgen/robot_api.py;
docs/G1_PLAN.md has the design notes.

    robot: {preset: g1}                  # walking (base floating)
    robot: {preset: g1, base: fixed}     # table-top only, pelvis fixed at the stance

End effector: the Dex1 gripper only. Dexterous hands (Dex3 ...) are not supported yet: a robot.hand other than
gripper / dex1 is an error.
"""
from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path
from typing import Optional

from bmkgen.robot_api import RobotPlugin

from . import g1 as G1

PRESET_G1 = {
    "id": "g1_dex1",
    "kind": "g1",
    "platform": "g1_dex1",
    "sim": "g1_isaac",
    "base": "floating",              # floating = walking (GEAR-SONIC) | fixed = pelvis fixed at the stance
    # robot files of the evaluate_sim_bmk G1 runner (tools/g1/run_episode.py defaults): same USDs, same container path
    "usd": "{assets_root}/robot/unitree_g1/g1-29dof_wholebody_dex1/g1_29dof_with_dex1_rev_1_0.usd",
    "usd_fixed": "{assets_root}/robot/unitree_g1/g1-29dof-dex1-base-fix-usd/g1_29dof_with_dex1_base_fix1.usd",
    "urdf": "",                      # this plugin's kinematic URDF (data/g1_dex1.urdf) when empty
    "loco": "{g1_loco}",             # unitree_g1_loco checkout (nested submodule of evaluate_sim_bmk by default)
    "interface": "{bmk_repo}/configs/g1_interface.yaml",
    "mobile": True,
}
HANDS_OK = ("gripper", "dex1")

# store samplers without an IRM (create_bmk bmkgen/robots/g1_layouts.py): its module constants are the G1 values
GEOM_G1 = {"ITEM_X": (0.33, 0.42), "EDGE_MIN_M": 0.27, "EDGE_MAX_M": None, "ITEM_Y": (-0.18, -0.06),
           "DROP_ABOVE_RIM_M": 0.20, "CART_ITEM_X": (0.33, 0.42), "CART_SIDE_GAP_M": 0.07, "CART_WALL_M": 0.012}


class UnitreeG1(RobotPlugin):
    name = "unitree_g1"
    presets = {"g1": PRESET_G1}
    kinds = ("g1",)
    # the evaluate_sim_bmk G1 runner (tools/g1/run_episode.py) runs the episodes; create_bmk builds s6 only,
    # tools/g1_accept.py is the s7-s9 equivalent
    sim_backends = {"g1_isaac": ("s6_build",)}
    stance_geom = {"g1": GEOM_G1}
    oracle_server = "bmk_robot_unitree_g1/oracle_server.py"
    episode_script = "tools/g1_episode.sh"

    # ------------------------------------------------------------------ project
    def expand_robot(self, robot: dict) -> dict:
        h = str(robot.get("hand") or "gripper").lower()
        if h not in HANDS_OK:
            raise ValueError(f"robot.hand {robot.get('hand')!r}: the Unitree G1 plugin supports the Dex1 two-finger "
                             f"gripper only (robot.hand: gripper | dex1); dexterous hands (Dex3 ...) are not supported yet")
        if robot.get("base") == "fixed" and robot.get("usd") == PRESET_G1["usd"]:
            robot["usd"] = robot["usd_fixed"]
        return robot

    def finalize_project(self, d: dict) -> dict:
        self.expand_robot(dict(d.get("robot") or {}))      # the hand check also for sections written without preset
        return d

    # ------------------------------------------------------------------ s1b
    def s1b_rig(self, ctx, card, cfg) -> Optional[dict]:
        """Dex1 rig of physics_tests (prismatic fingers, mimic, empty-close guard, finger speed limit)"""
        if card is None or not (card.control or {}).get("fingers"):
            return None
        arm = next((x for x in card.arms if x.name.startswith("r")), None) or (card.arms[0] if card.arms else None)
        if arm is None:
            return None
        grip = card.grippers.get(arm.name)
        usd = card.usd or ctx.p.robot.get("usd", "")
        return G1.rig(arm.name, ctx.ctr(usd), cfg.get("gripper_force", (grip.max_force_n if grip else None) or G1.DEX1["max_force_n"]))

    # ------------------------------------------------------------------ s3
    def s3_default_urdf(self, robot) -> str:
        return str(G1.URDF)

    def s3_urdf_ref(self, robot) -> str:
        return G1.URDF_REF                       # kin.resolve: robots:<package>/... on any host the plugin is shipped to

    def s3_profile(self, ctx, robot, urdf) -> Optional[dict]:
        return G1.profile(urdf)

    def s3_base(self, ctx, robot, card, src) -> None:
        floating = robot.get("base", "floating") != "fixed"
        card.mobile = bool(robot.get("mobile", True)) and floating
        card.base = "legged_policy" if floating else "fixed"
        card.base_height_m = float(robot.get("base_height_m", G1.PELVIS_Z))
        card.footprint_radius_m = float(robot.get("footprint_radius_m", G1.FOOTPRINT_RADIUS_M))
        src.update(mobile="code", base="code", base_height_m="code", footprint_radius_m="code")

    def s3_gripper(self, ctx, robot, side, g):
        """no finger meshes in the kinematic URDF: measured Dex1"""
        from bmkgen.schema import Gripper
        D = G1.DEX1
        gr = Gripper(kind=D["kind"], joints=g["joints"], max_width_m=D["max_width_m"], min_width_m=D["min_width_m"],
                     max_force_n=D["max_force_n"], finger_length_m=D["finger_length_m"],
                     source="measured (bmk_robot_unitree_g1/g1.py)")
        return gr, {"max_width_m": D["max_width_m"], "pads": [], "command": g.get("command"), "measure": {}}

    def s3_control(self, ctx, robot, prof, usd_z) -> Optional[dict]:
        return dict(G1.control(robot.get("base", "floating")), init_state=prof.get("init", {}),
                    platform=robot.get("platform"), gripper_command={s: G1.DEX1["command"] for s in prof["grippers"]})

    def s3_cameras(self, ctx, robot) -> list:
        """G1 cameras from the evaluate_sim_bmk interface file (configs/g1_interface.yaml)"""
        try:
            import yaml
            cams = yaml.safe_load(Path(ctx.local(robot.get("interface", ""))).read_text()).get("cameras", {})
        except Exception:  # noqa: BLE001
            return []
        out = []
        for name, c in cams.items():
            c = dict(cams[c["same_as"]], **{k: v for k, v in c.items() if k != "same_as"}) if "same_as" in c else c
            out.append({"name": name, "prim": c.get("prim", ""), "link": c.get("parent_link"),
                        "resolution": [c.get("width"), c.get("height")], "depth": bool(c.get("depth")),
                        "default_on": bool(c.get("default_on")), "source": "provided"})
        return out

    def s3_fk_note(self, robot) -> Optional[str]:
        return ("G1 URDF built from the USD PhysX joint frames (Agent2FootAct make_g1_urdf.py); not re-checked here "
                "(the same chain in kosmo/g1_kin.py is 2-10 mm from PhysX)")

    def s3_spec_sheet(self, ctx, robot, card) -> None:
        card.spec_sheet["footprint_m"] = list(G1.FOOTPRINT_M)        # measured stance footprint (nav.footprint_from_card)

    # ------------------------------------------------------------------ s5
    def s5_setup(self, w) -> None:
        """the G1 reference solution (oracle_server.py) grasps with the runner's arm IK: s5 checks every layout with that
        model (g1_reach.check); genie expand / collision scene / IRM are G2 planner parts"""
        w.plan_model = "g1"
        w._g1_kin = None
        w.cfg.update(verify_expand=False, irm=False, drive_clearance=False)
        w.ctx.log("[s5] plan check: G1 reference-solution reach model (unitree_g1 g1_reach.py)")

    def s5_plan_check(self, w, task, L) -> Optional[dict]:
        """the oracle's grasp / place reach at the s5 stances (g1_reach.check). detail.kind: grasp_reach, grasp_margin
        (fails when the stand is 4 cm off on 2+ sides), place_reach, no_grasp, unsupported (template the G1 reference
        solution does not run yet: kept unless reject_unsupported), crash"""
        from . import g1_reach, g1_task
        try:
            p = g1_task.plan(task, L, w.metas())
            if p.get("error"):
                unsupported = task.template not in g1_task.PLAN_TEMPLATES
                ok = unsupported and not w.cfg.get("reject_unsupported")
                return {"ok": bool(ok), "detail": {"model": "g1_oracle_ik", "plannable": False,
                                                   "kind": "unsupported" if unsupported else "no_grasp",
                                                   "unsupported": unsupported, "error": p["error"][:300]}}
            if p.get("kind") == "nav":           # walk + stand: s5's nav checks (route, goal pose) are the whole plan
                return {"ok": True, "detail": {"model": "g1_oracle_ik", "plannable": True, "kind": "nav",
                                               "unsupported": False, "error": ""}}
            pl = next(x for x in L.placements if x.prim == p["obj_prim"])
            To = g1_reach.planar_T(pl.xyz[0], pl.xyz[1], math.radians(pl.yaw_deg), pl.xyz[2])
            if getattr(w, "_g1_kin", None) is None:
                w._g1_kin = g1_reach.ArmKin.from_json()
            r = g1_reach.check(w._g1_kin, p, To, G1.PELVIS_Z, jitter_m=float(w.cfg.get("g1_jitter_m", 0.04)))
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "detail": {"model": "g1_oracle_ik", "plannable": False, "kind": "crash",
                                            "unsupported": False, "error": f"{type(e).__name__}: {e}"[:300]}}
        return {"ok": bool(r["ok"]), "detail": {**r, "plannable": bool(r["ok"]), "unsupported": False, "error": ""}}

    # ------------------------------------------------------------------ s6
    def s6_build(self, ctx, tasks, keep, scene, assets, card, errors) -> Optional[dict]:
        """one task USD per layout for evaluate_sim_bmk's G1 runner + manifest_g1.json (g1_task.py); the episodes
        (s7-s9 equivalent) run through tools/g1_accept.py on the sim hosts"""
        from . import g1_task
        man = g1_task.build_all(ctx, tasks, keep, scene, assets, card)
        subprocess.run(["chmod", "-R", "a+rwX", str(ctx.out)], check=False)
        for k, v in errors.items():
            ctx.review.add(f"s6.{k}", "s6_build", f"layout not built: {v}", source="code")
        bad = [m["task"] for m in man if json.loads(Path(m["plan"]).read_text()).get("error")]
        ctx.log(f"[s6] {len(man)} G1 task USDs for {sum(1 for t in tasks if keep[t.task_id])} specs; {len(errors)} "
                f"layouts failed; {len(bad)} without a reference-solution plan")
        return {"ok": bool(man), "g1_tasks": len(man), "failed": errors, "no_plan": bad, "tasks": [m["task"] for m in man]}

    # ------------------------------------------------------------------ export
    def export(self, project_path: str, task_id: str, **kw) -> dict:
        from . import g1_export
        return g1_export.build(project_path, task_id, **kw)


PLUGIN = UnitreeG1()
