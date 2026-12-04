import argparse
import json
from pathlib import Path
from unittest.mock import patch
import numpy as np
from terrain_nav.adapters.sim_mujoco.scenarios import SceneParams,compile_scene
from terrain_nav.core.pipeline import NavigationPipeline
from terrain_nav.core.mapping.traversability import Traversability
from terrain_nav.sim import run_sim
original_tick=NavigationPipeline.tick
original_support=NavigationPipeline._apply_support
original_trav=Traversability.compute
def audit(rise: float, steps: int, last_x: float) -> dict:
    current={}
    rows=[]
    def trav(self,elev,now_ns):
        result=original_trav(self,elev,now_ns)
        current["features"]=result
        return result
    def support(self,cost,lethal,blocked,pose):
        result=original_support(self,cost,lethal,blocked,pose)
        current.update(mask=result[1],blocked=blocked)
        return result
    def tick(self, now_ns, pose_xyyaw, *args, **kwargs):
        out=original_tick(self,now_ns,pose_xyyaw,*args,**kwargs)
        index=now_ns//20_000_000
        if index < 3:
            return out
        elev=self.elev
        xs=1.275 + 0.05 * np.arange(round((last_x - 1.275) / 0.05) + 1)
        pts=np.c_[xs,np.zeros_like(xs)]
        rc=tuple(elev.world_to_cell(pts).T)
        f=current["features"]
        known=elev.known_mask(now_ns)[rc]
        lateral_mask=current["mask"][rc]
        cmd=out.command
        def finite(values):
            return [float(v) if np.isfinite(v) else None for v in values]
        row=dict(tick=index,pose=np.asarray(pose_xyyaw).tolist(),state=out.state.value,
                 goal=None if out.plan is None else out.plan.waypoints[-1,:2].tolist(),
                 first_waypoints=None if out.plan is None else out.plan.waypoints[:4,:2].tolist(),
                 cmd=None if cmd is None else [cmd.vx,cmd.wz],
                 x=xs.tolist(),known=known.tolist(),free=lateral_mask.tolist(),
                 lethal=f.lethal[rc].tolist(),blocked=current["blocked"][rc].tolist(),
                 slope=finite(f.slope_deg[rc]),rise=finite(f.step_rise[rc]),drop=finite(f.step_drop[rc]),
                 height=finite(elev.h[rc]))
        rows.append(row)
        return out
    with patch.object(run_sim,"compile_scene",lambda scene:compile_scene(scene,SceneParams(stair_rise=rise))),patch.object(NavigationPipeline,"tick",tick),patch.object(NavigationPipeline,"_apply_support",support),patch.object(Traversability,"compute",trav):
        result=run_sim.run("stairs",steps,verbose=False)
    return {"rows": rows, "result": result}


def main():
    parser = argparse.ArgumentParser(description="Passive centerline audit for stairs navigation")
    parser.add_argument("--rise", nargs="+", type=float, default=[0.05, 0.15])
    parser.add_argument("--steps", type=int, default=130)
    parser.add_argument("--last-x", type=float, default=4.025)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() or args.steps < 4 or not 1.275 <= args.last_x <= 4.025:
        parser.error("use new output, at least four steps, and last-x in [1.275, 4.025]")
    results = {rise: audit(rise, args.steps, args.last_x) for rise in args.rise}
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(results, stream, allow_nan=False)


if __name__ == "__main__":
    main()

