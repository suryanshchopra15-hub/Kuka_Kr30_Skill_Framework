"""Validate the saved V3 cylinder experiment before dispatching motion."""
import hashlib
import json
import math
from pathlib import Path

NAMES = [f"joint_{i}" for i in range(1, 7)]
HOME = [0., -1.5708, 1.5708, 0., 0., 0.]
LOWER = tuple(map(math.radians, [-185,-175,-120,-180,-125,-350]))
UPPER = tuple(map(math.radians, [185,60,165,180,125,350]))
VELOCITY = tuple(map(math.radians, [180,165,180,250,250,360]))
LAYER_DURATION = 2*math.pi*.2/.02
ENVELOPE_ID = "v3_material_validation_envelope"


def near(a, b, tol=1e-7):
    return type(a) in (float, int) and math.isfinite(a) and abs(a-b) <= tol


def max_step(a, b):
    return max(abs(x-y) for x,y in zip(a,b))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def validate_q(q):
    require(isinstance(q, list) and len(q)==6 and all(
        type(v) in (int,float) and math.isfinite(v) and lo<=v<=hi
        for v,lo,hi in zip(q,LOWER,UPPER)), "Invalid joint positions.")


def validate_sequence(seq, limits, continuous=False, table=False):
    require(isinstance(seq, list) and len(seq)>=2, "Empty trajectory.")
    require(near(seq[0]["time"],0), "Trajectory must start at zero.")
    for p in seq:
        validate_q(p["robot"])
        t = p["time"]
        require(type(t) in (float,int) and math.isfinite(t) and t>=0,
                "Invalid time.")
        if table:
            v=p["table"]
            require(type(v) in (float,int) and math.isfinite(v)
                    and -6.283185<=v<=6.283185, "Invalid table angle.")
    for a,b in zip(seq,seq[1:]):
        dt=b["time"]-a["time"]
        require(dt>0, "Non-increasing time.")
        require(all(abs(x-y)/dt<=limit+1e-7 for x,y,limit in
                    zip(a["robot"],b["robot"],limits)), "Robot velocity limit.")
        if continuous:
            require(max_step(a["robot"],b["robot"])<=.35,
                    "Joint discontinuity.")
        if table:
            require(abs(b["table"]-a["table"])/dt<=1.+1e-7,
                    "Table velocity limit.")


def read_reference(folder, name, digest):
    require(isinstance(name,str) and Path(name).name==name,
            "Reference must be a sibling file.")
    path=folder/name
    require(path.resolve().parent==folder, "Reference outside plan folder.")
    raw=path.read_bytes()
    require(hashlib.sha256(raw).hexdigest()==digest, "Reference SHA256 mismatch.")
    return json.loads(raw)


def load_am_plan(path):
    path=Path(path).expanduser().resolve()
    data=json.loads(path.read_bytes())
    require(data["scope"]=="complete_am_geometric_plan", "Complete AM plan required.")
    require(data["joint_names"]==NAMES, "Joint order mismatch.")
    require(data["orientation_mode"]=="vertical_downward" and
            data["approach_planner"]=="ompl", "Incorrect planning mode.")
    for key,value in {
        "radius":.2, "first_height":1.025, "layer_height":.003,
        "table_motion_fraction":.75, "layer_count":10,
        "transition_count":9, "transition_duration_s":2.,
        "maximum_table_speed_rad_s":.075,
        "total_duration_s":10*LAYER_DURATION+18.,
        "retract_distance_m":.05, "retract_duration_s":5.,
    }.items():
        require(near(data[key],value), f"Invalid {key}.")
    require(data["material_validation_passed"] is True, "Material validation missing.")
    for key, limit in [("maximum_tcp_error_m",.002),
                       ("maximum_axis_error_deg",1.),
                       ("retract_maximum_tcp_error_m",.002),
                       ("retract_maximum_axis_error_deg",1.)]:
        v=data[key]
        require(type(v) in (float,int) and math.isfinite(v) and 0<=v<=limit,
                f"Invalid {key}.")
    report=read_reference(path.parent,data["material_validation_report"],
                          data["material_report_sha256"])
    require(report["validation_passed"] is True and
            report["envelope_type"]=="conservative_solid_cylinder" and
            near(report["outer_radius_m"],.205) and near(report["layer_height_m"],.003)
            and report["checked_configurations"]>=1845
            and set(report["layer_checks"])==set(map(str,range(1,11))),
            "Material report mismatch.")
    approach_source=read_reference(path.parent,report["source_plan"],
                                    report["source_plan_sha256"])
    require(approach_source["scope"]=="multilayer_with_approach_static_scene",
            "Incorrect approach source.")
    require(all(data.get(k)==v for k,v in approach_source.items() if k!="scope"),
            "Complete plan differs from validated approach source.")
    multi=read_reference(path.parent,data["source_plan"],data["source_plan_sha256"])
    require(multi["scope"]=="multilayer_no_approach_static_scene" and
            all(approach_source.get(k)==v for k,v in multi.items() if k!="scope"),
            "Approach source differs from validated multilayer plan.")
    points=data["points"]
    approach=data["approach_points"]
    retract=data["retract_points"]
    require(len(points)==370 and len(retract)==11, "Unexpected trajectory size.")
    validate_q(data["initial_robot"])
    require(max_step(data["initial_robot"],HOME)<=.003,"Initial pose must be home.")
    validate_sequence(approach,(.15,)*6)
    validate_sequence(points,VELOCITY,continuous=True,table=True)
    validate_sequence(retract,VELOCITY,continuous=True,table=True)
    for i,p in enumerate(points):
        layer,j=divmod(i,37)
        f=j/36
        progress=1-f if layer%2 else f
        require(p["layer"]==layer+1 and p["waypoint"]==j+1 and
                near(p["height"],1.025+.003*layer) and
                near(p["material_angle"],3*math.pi/4+2*math.pi*progress) and
                near(p["table"],-1.5*math.pi*progress) and
                near(p["time"],layer*(LAYER_DURATION+2)+LAYER_DURATION*f),
                f"Incorrect layer or table schedule at point {i+1}.")
    for i,p in enumerate(retract):
        require(near(p["time"],.5*i) and near(p["table"],0.),
                "Incorrect retract timing/table angle.")
    for a,b in [(approach[0]["robot"],data["initial_robot"]),
                (approach[-1]["robot"],points[0]["robot"]),
                (retract[0]["robot"],points[-1]["robot"])]:
        require(max_step(a,b)<=1e-7,"Trajectory endpoints do not connect.")
    require(near(data["approach_duration_s"],approach[-1]["time"]) and
            near(data["complete_motion_duration_s"],approach[-1]["time"]+
                 points[-1]["time"]+retract[-1]["time"]), "Duration mismatch.")
    return data


def phase_sequences(plan, layers=10):
    """Split the saved trajectory without altering its positions or relative times."""
    require(type(layers) is int and 1<=layers<=10,"layers must be an integer 1..10.")
    def phase(label, seq, envelope, weld):
        t0=seq[0]["time"]
        return (label,[dict(p,time=p["time"]-t0) for p in seq],envelope,weld)
    approach=[dict(p,table=0.) for p in plan["approach_points"]]
    result=[phase("approach",approach,0,False)]
    points=plan["points"]
    for i in range(layers):
        start=i*37
        if i:
            result.append(phase(f"transition_{i}_{i+1}",
                                points[start-1:start+1],i+1,False))
        result.append(phase(f"layer_{i+1}",points[start:start+37],i+1,True))
    if layers==10:
        result.append(phase("retract",plan["retract_points"],10,False))
    return result
