"""Schema/phase tests with synthetic joints; not a kinematic validation."""
import hashlib
import json
import math
import pytest

from robot_skill_manager.skills.validated_am_plan import (
    HOME, NAMES, LAYER_DURATION, load_am_plan, phase_sequences,
)


@pytest.fixture
def saved_plan(tmp_path):
    def save(name,data):
        path=tmp_path/name
        path.write_text(json.dumps(data))
        return hashlib.sha256(path.read_bytes()).hexdigest()

    points=[]
    for layer in range(10):
        for j in range(37):
            f=j/36
            progress=1-f if layer%2 else f
            points.append(dict(
                layer=layer+1,waypoint=j+1,robot=HOME.copy(),
                time=layer*(LAYER_DURATION+2)+LAYER_DURATION*f,
                table=-1.5*math.pi*progress,
                material_angle=3*math.pi/4+2*math.pi*progress,
                height=1.025+.003*layer))
    multi=dict(
        scope="multilayer_no_approach_static_scene",joint_names=NAMES,
        orientation_mode="vertical_downward",radius=.2,first_height=1.025,
        layer_height=.003,table_motion_fraction=.75,layer_count=10,
        transition_count=9,transition_duration_s=2.,
        maximum_table_speed_rad_s=.075,total_duration_s=points[-1]["time"],
        maximum_tcp_error_m=.00005,maximum_axis_error_deg=.001,
        points=points)
    multi_hash=save("multi.json",multi)
    approach=dict(multi,scope="multilayer_with_approach_static_scene",
        initial_robot=HOME.copy(),approach_planner="ompl",
        approach_points=[dict(time=t,robot=HOME.copy()) for t in (0.,1.)],
        approach_duration_s=1.,source_plan="multi.json",
        source_plan_sha256=multi_hash)
    approach_hash=save("approach.json",approach)
    report=dict(validation_passed=True,envelope_type="conservative_solid_cylinder",
        outer_radius_m=.205,layer_height_m=.003,checked_configurations=1845,
        layer_checks={str(i):180 if i==1 else 185 for i in range(1,11)},
        source_plan="approach.json",source_plan_sha256=approach_hash)
    report_hash=save("report.json",report)
    complete=dict(approach,scope="complete_am_geometric_plan",
        material_validation_passed=True,material_validation_report="report.json",
        material_report_sha256=report_hash,retract_distance_m=.05,
        retract_duration_s=5.,retract_maximum_tcp_error_m=.000004,
        retract_maximum_axis_error_deg=.001,
        retract_points=[dict(time=.5*i,robot=HOME.copy(),table=0.) for i in range(11)],
        complete_motion_duration_s=6.+points[-1]["time"])
    save("complete.json",complete)
    return tmp_path/"complete.json"


def test_full_phases(saved_plan):
    plan=load_am_plan(saved_plan)
    phases=phase_sequences(plan)
    assert len(phases)==21
    assert sum(weld for _,_,_,weld in phases)==10
    assert phases[0][0]=="approach"
    assert phases[-1][0]=="retract"
    assert sum(seq[-1]["time"] for _,seq,_,_ in phases)==pytest.approx(
        plan["complete_motion_duration_s"])
    for _,seq,_,_ in phases:
        assert seq[0]["time"]==0
    for (_,a,_,_),(_,b,_,_) in zip(phases,phases[1:]):
        assert a[-1]["robot"]==b[0]["robot"]
        assert a[-1]["table"]==b[0]["table"]


def test_two_layer_dry_run_phases(saved_plan):
    phases=phase_sequences(load_am_plan(saved_plan),2)
    assert [p[0] for p in phases]==[
        "approach","layer_1","transition_1_2","layer_2"]
    assert phases[-1][1][-1]["table"]==0
    assert phases[2][1][-1]["time"]==pytest.approx(2)


def test_reference_tampering(saved_plan):
    p=saved_plan.parent/"approach.json"
    p.write_text(p.read_text()+" ")
    with pytest.raises(ValueError,match="SHA256"):
        load_am_plan(saved_plan)


def test_changed_complete_points(saved_plan):
    plan=json.loads(saved_plan.read_text())
    plan["points"][4]["robot"][0]=.1
    saved_plan.write_text(json.dumps(plan))
    with pytest.raises(ValueError,match="differs"):
        load_am_plan(saved_plan)


def test_invalid_retract_discontinuity(saved_plan):
    plan=json.loads(saved_plan.read_text())
    plan["retract_points"][1]["robot"][0]=.5
    saved_plan.write_text(json.dumps(plan))
    with pytest.raises(ValueError,match="discontinuity"):
        load_am_plan(saved_plan)


def test_invalid_layer_count(saved_plan):
    plan=load_am_plan(saved_plan)
    for count in (0,11,True,2.5):
        with pytest.raises(ValueError):
            phase_sequences(plan,count)
