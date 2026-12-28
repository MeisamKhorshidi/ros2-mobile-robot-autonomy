#!/usr/bin/env python3
"""Reproduce the figures and metrics from the archived simulation experiment logs."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.transforms import Affine2D
import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / "data" / "recorded_runs"
DERIVED = ROOT / "data" / "derived"
FIG = ROOT / "docs" / "figures"
MAP = ROOT / "src" / "mobile_autonomy" / "maps" / "house_map.yaml"
SQUARE = "benchmark_20261227_154929"
MISSION_COMMISSIONING = "mission_20261228_090547_590083"
RUNS = {
    "obstacle_20261228_093719_016176": ("Exterior", "Baseline"),
    "obstacle_20261228_094009_914297": ("Exterior", "Obstacle 1"),
    "obstacle_20261228_094307_057598": ("Exterior", "Obstacle 2"),
    "obstacle_20261228_095017_812413": ("Interior", "Preparation failed"),
    "obstacle_20261228_095901_922371": ("Interior", "Baseline"),
    "obstacle_20261228_100043_048173": ("Interior", "Obstacle 1"),
}
COLORS = {"open_loop": "#9A5C25", "feedback": "#006D8F"}
BLUE, ORANGE, GRAY, RED, INK = "#006D8F", "#C77B30", "#667585", "#C43D40", "#213547"


def read_json(path):
    return json.loads(path.read_text())


def rows(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def xy(data):
    return np.array([(float(r["x_m"]), float(r["y_m"])) for r in data], dtype=float).reshape(-1, 2)


def save_csv(path, records):
    if not records:
        return
    keys = list(dict.fromkeys(k for r in records for k in r))
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(records)


def paths(run):
    plans = {}
    for row in rows(run / "plans.csv"):
        i = int(row["plan_id"])
        plan = plans.setdefault(i, {"phase": row["phase"], "points": []})
        plan["points"].append((float(row["x_m"]), float(row["y_m"])))
    return plans


def clearance(points, center):
    """Nearest distance from a center to a polyline, not footprint clearance."""
    if not points:
        return None
    if len(points) == 1:
        return math.dist(points[0], center)
    d = []
    for a, b in zip(points, points[1:]):
        v = (b[0]-a[0], b[1]-a[1])
        dd = v[0]**2 + v[1]**2
        t = ((center[0]-a[0])*v[0] + (center[1]-a[1])*v[1])/dd if dd else 0
        t = min(1., max(0., t))
        d.append(math.dist(center, (a[0]+t*v[0], a[1]+t*v[1])))
    return min(d)


def select_detour(plans, center, threshold=0.32):
    """First post-spawn path starting >= 0.15 m upstream, avoiding the center."""
    if not plans or center is None:
        return None, None
    init = plans[min(plans)]["points"][0]
    v = (center[0]-init[0], center[1]-init[1])
    n = math.hypot(*v)
    if n < 1e-9:
        return None, None
    for i, p in sorted(plans.items()):
        a = p["points"][0]
        upstream = ((a[0]-center[0])*v[0]+(a[1]-center[1])*v[1])/n
        d = clearance(p["points"], center)
        if p["phase"] == "after_spawn" and upstream < -0.15 and d >= threshold:
            return i, d
    return None, None


def square_data():
    output = []
    for mode in COLORS:
        for d in sorted((RAW/SQUARE/mode).glob("trial_*")):
            f, = d.glob("*.json")
            s = read_json(f)
            output.append({"trial": d.name, **s, "source": str(f.relative_to(RAW))})
    return output


def mission_data():
    output, goals = [], []
    for d in sorted(RAW.glob("mission_*")):
        s = read_json(d/"summary.json")
        complete = s["mission_status"] == "COMPLETED"
        output.append({
            "run": d.name,
            "cohort": "commissioning" if d.name == MISSION_COMMISSIONING else "benchmark",
            "status": s["mission_status"],
            "attempted_goals_with_result": len(s["results"]),
            "successful_waypoints": s["successful_waypoints"],
            "total_waypoints": s["total_waypoints"],
            "sum_goal_duration_sim_s": sum(g["duration_sim_s"] for g in s["results"]) if complete else None,
            "sum_path_length_odom_m": sum(g["path_length_odom_m"] for g in s["results"]) if complete else None,
            "recoveries": sum(g["recoveries"] for g in s["results"]) if complete else None,
        })
        for g in s["results"]:
            goals.append({"run": d.name, "cohort": output[-1]["cohort"], **g})
    return output, goals


def obstacle_data():
    result = []
    for name, (route, label) in RUNS.items():
        d = RAW/name
        s = read_json(d/"summary.json")
        status = s["status"]
        if s.get("error") == "Experiment timed out":
            status = "TIMEOUT"
        elif s.get("error") == "Starting pose preparation failed":
            status = "PREPARATION_FAILED"
        plan_id, dmin = select_detour(paths(d), s.get("obstacle_map_m"))
        raw_od = xy(rows(d/"odometry.csv"))
        raw_fb = rows(d/"trajectory.csv")
        sampled_distance = float(np.linalg.norm(np.diff(raw_od, axis=0), axis=1).sum()) if len(raw_od)>1 else None
        result.append({
            "run": name, "route": route, "trial": label, "status": status,
            "raw_status": s["status"], "obstacle_spawned": s["obstacle_spawned"],
            "duration_sim_s": s.get("duration_sim_s"),
            "duration_wall_s": s.get("duration_wall_s"),
            "wall_timeout_limit_s": 120 if status=="TIMEOUT" else None,
            "path_length_odom_m": s.get("path_length_odom_m"),
            "recorded_odometry_length_m": sampled_distance,
            "estimated_goal_error_m": s.get("estimated_goal_error_m"),
            "recoveries": s.get("recoveries"),
            "max_feedback_recoveries": max((int(r["recoveries"]) for r in raw_fb), default=None),
            "plans_received": s["plans_received"],
            "plans_after_spawn": s["plans_after_spawn"],
            "min_robot_center_distance_m": s.get("min_robot_center_distance_m"),
            "initial_plan_obstacle_distance_m": s.get("initial_plan_obstacle_distance_m"),
            "selected_detour_plan_id": plan_id,
            "selected_detour_center_distance_m": dmin,
        })
    return result


def base_style():
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 10.5, "axes.titlesize": 12,
        "axes.labelsize": 10, "axes.titleweight": "bold", "axes.edgecolor": "#B5C0C9",
        "axes.labelcolor": INK, "text.color": INK, "xtick.color": INK, "ytick.color": INK,
        "figure.facecolor": "white", "axes.facecolor": "white",
        "grid.color": "#DCE3E9", "grid.linewidth": 0.65,
        "legend.frameon": False, "savefig.facecolor": "white",
    })


def save_fig(fig, name):
    fig.savefig(FIG/name, dpi=190, bbox_inches="tight", pad_inches=0.22)
    plt.close(fig)


def square_figure(data):
    fig, ax = plt.subplots(1, 3, figsize=(13.3, 4.3), gridspec_kw={"width_ratios":[1.25,1,1]})
    fig.subplots_adjust(top=.75, bottom=.19, wspace=.43)
    fig.suptitle("Feedback control closes the square trajectory", x=.07, y=.97, ha="left", fontsize=19, fontweight="bold")
    fig.text(.07,.86,"Five trials per controller · 0.50 m square · Gazebo odometry",fontsize=11,color=GRAY)
    a=ax[0]
    a.plot([0,.5,.5,0,0],[0,0,.5,.5,0],":",color=INK,lw=1.6,label="Reference")
    for mode,color in COLORS.items():
        subset=[r for r in data if r["mode"]==mode]
        for j,r in enumerate(subset):
            data_rows=rows((RAW/r["source"]).with_suffix(".csv"))
            p=xy(data_rows)
            yaw=float(data_rows[0]["yaw_rad"])
            t=p-p[0]
            c,s=math.cos(yaw),math.sin(yaw)
            p=t@np.array([[c,-s],[s,c]])
            a.plot(p[:,0],p[:,1],lw=1.15,color=color,alpha=.85 if j==0 else .45,
                   label=mode.replace("_"," ").capitalize() if j==0 else None)
        a.scatter(0,0,s=35,c=INK,zorder=5)
    a.set(title="Executed paths",xlabel="Local X (m)",ylabel="Local Y (m)",aspect="equal")
    a.grid(alpha=.55);a.legend(loc="center",fontsize=8.5)
    for j,(key,scale,units,title) in enumerate([
        ("closing_error_m",1000,"mm","Position closing error"),
        ("heading_error_deg",1,"°","Heading closing error"),
    ],1):
        a=ax[j]
        for i,(mode,color) in enumerate(COLORS.items()):
            vals=[r[key]*scale for r in data if r["mode"]==mode]
            a.scatter(np.linspace(i-.11,i+.11,len(vals)),vals,color=color,s=34,zorder=3)
            avg=statistics.mean(vals)
            a.hlines(avg,i-.24,i+.24,color=INK,lw=2.2,zorder=4)
            a.annotate(f"{avg:.2f}{'°' if units=='°' else ' mm'}",(i,max(vals)),xytext=(0,9),textcoords="offset points",ha="center",fontweight="bold",fontsize=10)
        a.set_xticks([0,1],["Open loop","Feedback"]);a.set_ylabel(units)
        a.set_title(title);a.set_xlim(-.48,1.48);a.set_ylim(0,a.get_ylim()[1]*1.27);a.grid(axis="y",alpha=.6)
    fig.text(.07,.035,"Mean duration: 32.80 s open loop vs. 42.12 s feedback. Each dot is one trial; bars show means.",fontsize=10,color=GRAY)
    save_fig(fig,"control_benchmark.png")


def map_background(ax):
    m=yaml.safe_load(MAP.read_text())
    img=np.asarray(Image.open(MAP.parent/m["image"]).convert("L"))
    h,w=img.shape
    res=m["resolution"];x,y,yaw=m["origin"]
    trans=Affine2D().rotate(yaw).translate(x,y)+ax.transData
    ax.imshow(img,cmap="gray",vmin=0,vmax=255,origin="upper",
              extent=(0,w*res,0,h*res),interpolation="nearest",transform=trans,alpha=.72)
    ax.set_xlim(x,x+w*res);ax.set_ylim(y,y+h*res);ax.set_aspect("equal")


def mission_figure(missions, goals):
    completed=[r for r in missions if r["cohort"]=="benchmark" and r["status"]=="COMPLETED"]
    fig, ax=plt.subplots(1,2,figsize=(12,6),gridspec_kw={"width_ratios":[1,1.17]})
    fig.subplots_adjust(top=.82,bottom=.20,wspace=.27)
    fig.suptitle("SLAM map and autonomous waypoint missions",x=.08,y=.97,ha="left",fontsize=19,fontweight="bold")
    fig.text(.08,.89,"2D LiDAR occupancy grid · 5 cm cells · AMCL + Nav2",color=GRAY,fontsize=11)
    wp=yaml.safe_load((MAP.parents[1]/"config"/"mission.yaml").read_text())["waypoints"]
    for a in ax:
        map_background(a)
        for j,r in enumerate(completed):
            data=rows(RAW/r["run"]/"trajectory.csv")
            p=xy([x for x in data if x["frame_id"]=="map"])
            a.plot(p[:,0],p[:,1],color=BLUE,alpha=.50,lw=1.4,label="Completed mission" if j==0 else None)
        for i,w in enumerate(wp):
            a.scatter(w["x"],w["y"],s=60,color=ORANGE,edgecolor="white",linewidth=.8,zorder=5)
            if a is ax[1]:
                a.annotate(w["name"],(w["x"],w["y"]),xytext=(7,8),textcoords="offset points",fontweight="bold",fontsize=10,color=INK)
        a.set_xlabel("Map X (m)");a.set_ylabel("Map Y (m)")
    ax[0].set_title("Saved occupancy grid")
    ax[1].set_title("Five completed repeat missions")
    ax[1].set_xlim(-.8,1.8);ax[1].set_ylim(-2.3,-.65)
    fig.text(.08,.045,"15/15 reached goals · 0 recorded recoveries · 5 completed missions / 6 attempts (1 clock startup failure)",
             fontsize=10,color=INK,ha="left")
    save_fig(fig,"mapping_missions.png")


def obstacle_figure(obs):
    fig, ax=plt.subplots(2,2,figsize=(12.2,9),gridspec_kw={"width_ratios":[1.05,1]})
    fig.subplots_adjust(top=.79,bottom=.13,wspace=.23,hspace=.36)
    fig.suptitle("Runtime obstacle insertion and route replanning",x=.08,y=.975,ha="left",fontsize=19,fontweight="bold")
    fig.text(.08,.923,"Original vs. revised global plan (map frame) and executed trajectories (odometry frame)",fontsize=11,color=GRAY)
    for i,route in enumerate(("Exterior","Interior")):
        success=next(r for r in obs if r["route"]==route and r["trial"]=="Obstacle 1")
        baseline=next(r for r in obs if r["route"]==route and r["trial"]=="Baseline")
        d=RAW/success["run"];s=read_json(d/"summary.json");p=paths(d);a=ax[i,0]
        map_background(a)
        init=np.array(p[min(p)]["points"])
        a.plot(*init.T,"--",color=GRAY,lw=2,label="Original plan")
        pid=success["selected_detour_plan_id"]
        plot_points=[init]
        if pid is not None:
            revised=np.array(p[pid]["points"]);plot_points.append(revised)
            a.plot(*revised.T,color=BLUE,lw=2.7,label=f"Revised plan #{pid}")
        c=s["obstacle_map_m"]
        a.add_patch(Circle(c,.10,color=RED,zorder=4,label="Obstacle (0.1 m radius)"))
        a.scatter(*init[0],marker="o",c=INK,s=38,zorder=5)
        a.scatter(*s["goal_m"],marker="*",c=ORANGE,s=120,zorder=5)
        all_p=np.concatenate(plot_points)
        a.set_xlim(all_p[:,0].min()-.56,all_p[:,0].max()+.56)
        a.set_ylim(all_p[:,1].min()-.56,all_p[:,1].max()+.56)
        a.set(title=f"{route} · global plans",xlabel="Map X (m)",ylabel="Map Y (m)")
        if i==0:
            handles, labels=a.get_legend_handles_labels()
            fig.legend(handles, ["Original plan", "Selected revised plan", "Obstacle (0.10 m radius)"],
                       loc="upper left",bbox_to_anchor=(.073,.893),fontsize=8.3,ncol=3)
        else:
            a.set_xlim(c[0]-1.25,c[0]+1.25)
        a=ax[i,1]
        for r,clr,label in [(baseline,GRAY,"Baseline"),(success,BLUE,"Obstacle · success")]:
            traj=xy(rows(RAW/r["run"]/"odometry.csv"))
            a.plot(*traj.T,color=clr,lw=2.0,label=label)
            a.scatter(*traj[0],s=25,c=clr,zorder=4)
            a.scatter(*traj[-1],marker="x",s=40,c=clr,zorder=4)
        a.add_patch(Circle(s["obstacle_world_m"],.10,color=RED,label="Obstacle",zorder=4))
        if route=="Exterior":
            fail=next(r for r in obs if r["status"]=="TIMEOUT")
            traj=xy(rows(RAW/fail["run"]/"odometry.csv"))
            a.plot(*traj.T,":",color=ORANGE,lw=1.9,label="Obstacle · timeout")
            f=read_json(RAW/fail["run"]/"summary.json")
            a.add_patch(Circle(f["obstacle_world_m"],.10,fill=False,edgecolor=ORANGE,lw=1.3,linestyle=":"))
            a.scatter(*traj[-1],marker="x",s=40,c=ORANGE,zorder=4)
        a.set(title=f"{route} · executed paths",xlabel="Odometry X (m)",ylabel="Odometry Y (m)",aspect="equal")
        a.autoscale();a.grid(alpha=.5)
        if i==0:
            handles,labels=a.get_legend_handles_labels()
            fig.legend(handles,labels,loc="upper left",bbox_to_anchor=(.52,.893),fontsize=8.3,ncol=2)
        else:
            cx=s["obstacle_world_m"][0]
            a.set_xlim(cx-1.0,cx+1.0)
            a.set_xticks(np.arange(-7.0,-5.0,.5))
    fig.text(.08,.055,"Success exterior: 115.3 s / 9 recoveries; interior: 45.1 s / 2 recoveries. Different routes, not a controlled algorithm comparison.",color=GRAY,fontsize=10)
    fig.text(.08,.03,"Selected detour = first upstream post-insertion plan with ≥0.32 m center-to-path distance. This is not a collision certificate.",color=GRAY,fontsize=9)
    save_fig(fig,"obstacle_replanning.png")


def main():
    DERIVED.mkdir(parents=True,exist_ok=True);FIG.mkdir(parents=True,exist_ok=True)
    sq=square_data(); missions,goals=mission_data();obs=obstacle_data()
    save_csv(DERIVED/"square_trials.csv",sq)
    save_csv(DERIVED/"mission_runs.csv",missions)
    save_csv(DERIVED/"mission_waypoints.csv",goals)
    save_csv(DERIVED/"obstacle_trials.csv",obs)
    control_stats={}
    for mode in COLORS:
        subset=[r for r in sq if r["mode"]==mode]
        control_stats[mode]={"trials":len(subset),"completed":sum(r["status"]=="completed" for r in subset)}
        for metric in ("closing_error_m","heading_error_deg","path_length_m","duration_s"):
            vals=[r[metric] for r in subset]
            control_stats[mode][metric]={"mean":statistics.mean(vals),"sample_sd":statistics.stdev(vals)}
    completed=[r for r in missions if r["cohort"]=="benchmark" and r["status"]=="COMPLETED"]
    goal_data=[g for g in goals if g["cohort"]=="benchmark" and g["status"]=="SUCCEEDED"]
    summary={
        "square_control":control_stats,
        "closing_error_reduction_percent":100*(1-control_stats["feedback"]["closing_error_m"]["mean"]/control_stats["open_loop"]["closing_error_m"]["mean"]),
        "mission_benchmark":{
            "attempts":sum(r["cohort"]=="benchmark" for r in missions),
            "completed":len(completed),
            "successful_waypoints":len(goal_data),
            "goals_with_result":sum(r["attempted_goals_with_result"] for r in missions if r["cohort"]=="benchmark"),
            "mean_sum_goal_duration_sim_s":statistics.mean(r["sum_goal_duration_sim_s"] for r in completed),
            "mean_sum_path_length_odom_m":statistics.mean(r["sum_path_length_odom_m"] for r in completed),
            "mean_estimated_goal_error_m":statistics.mean(g["estimated_position_error_m"] for g in goal_data),
            "max_estimated_goal_error_m":max(g["estimated_position_error_m"] for g in goal_data),
            "recoveries":sum(r["recoveries"] for r in completed)
        },
        "obstacle_trials":obs
    }
    (DERIVED/"metrics.json").write_text(json.dumps(summary,indent=2)+"\n")
    base_style()
    square_figure(sq);mission_figure(missions,goals);obstacle_figure(obs)
    print("Created three figures and five derived data files.")

if __name__=="__main__":
    main()
