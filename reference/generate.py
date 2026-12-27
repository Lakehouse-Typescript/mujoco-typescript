"""Generate repeatable comparisons with Google DeepMind's MuJoCo."""
import json
from pathlib import Path

import mujoco as mj
import numpy as np

examples = Path(__file__).resolve().parents[1] / "examples"
cases = []


def record(name, xml, steps, *, key=None, **inputs):
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    if key is not None:
        mj.mj_resetDataKeyframe(model, data, model.key(key).id)
    for field, value in inputs.items():
        getattr(data, field).flat[:] = value
    case = dict(name=name, xml=xml, inputs=inputs, key=key, samples=[])
    if name in ("pendulum", "humanoid"):
        case["file"] = name + ".xml"
        del case["xml"]
    last = 0
    for step in [0, *steps]:
        if step > last:
            mj.mj_step(model, data, nstep=step - last)
        last = step
        mj.mj_forward(model, data)
        sample = {"step": step, "time": data.time, "ncon": data.ncon}
        for field in ("qpos", "qvel", "qacc", "qfrc_bias", "qfrc_passive",
                      "qfrc_actuator", "qfrc_constraint", "sensordata", "energy"):
            sample[field] = getattr(data, field).ravel().tolist()
        if step == 0:
            mat = np.empty((model.nv, model.nv))
            mj.mj_fullM(model, data, mat)
            sample["massMatrix"] = mat.ravel().tolist()
            for field in ("xpos", "xquat", "geom_xpos", "site_xpos", "subtree_com"):
                sample[field] = getattr(data, field).ravel().tolist()
        wrenches = np.zeros((data.ncon, 6))
        for i in range(data.ncon):
            mj.mj_contactForce(model, data, i, wrenches[i])
        sample["forces"] = wrenches.ravel().tolist()
        case["samples"].append(sample)
    cases.append(case)


record("pendulum", (examples / "pendulum.xml").read_text(), [1, 10, 150, 1000],
       key="release", ctrl=[0.3])
record("humanoid", (examples / "humanoid.xml").read_text(), [1, 20, 100])
record("two-link", """
<mujoco>
  <compiler angle="radian"/>
  <default><joint axis="0 1 0" damping=".09" armature=".03"/></default>
  <option timestep=".003"><flag energy="enable"/></option>
  <worldbody>
    <body name="base" pos="0 0 1" euler=".3 .1 .2">
      <joint name="a" pos=".02 .01 .01" ref=".1" stiffness=".7"/>
      <geom type="capsule" fromto="0 0 0 .1 0 -.35" size=".035" mass=".7"/>
      <body name="link" pos=".1 0 -.35" euler=".1 .2 .3">
        <joint name="b" axis=".5 1 0" damping=".05"/>
        <geom type="box" size=".03 .04 .15" pos="0 0 -.15" mass=".3"/>
        <site name="end" pos=".02 0 -.3" euler=".1 .5 .3"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="servo" kp="2" kv=".2" joint="a" gear="1.2" ctrlrange="-.5 .5"/>
    <velocity name="vel" kv=".1" joint="b" forcerange="-.4 .4"/>
  </actuator>
  <sensor>
    <framepos objtype="site" objname="end"/><framequat objtype="site" objname="end"/>
    <framelinvel objtype="site" objname="end"/><frameangvel objtype="site" objname="end"/>
    <framelinacc objtype="site" objname="end"/><frameangacc objtype="site" objname="end"/>
    <gyro site="end"/><accelerometer site="end"/><velocimeter site="end"/>
    <actuatorpos actuator="servo"/><actuatorvel actuator="servo"/><actuatorfrc actuator="servo"/>
    <jointactuatorfrc joint="b"/><clock/>
    <subtreecom body="base"/><subtreelinvel body="base"/><subtreeangmom body="base"/>
    <e_kinetic/><e_potential/>
  </sensor>
</mujoco>""", [1, 100, 700], qpos=[.5, -.2], qvel=[.4, -.6], ctrl=[1, -.7],
       qfrc_applied=[.12, .01], xfrc_applied=[0]*12+[.2, -.1, .3, .1, .05, -.02])
record("ball-rk4", """
<mujoco><option integrator="RK4" timestep=".005"/>
  <worldbody><body pos="0 0 .7" euler="10 20 30">
    <joint name="ball" type="ball" damping=".005" stiffness=".015" pos=".1 0 .02"/>
    <geom type="ellipsoid" size=".1 .15 .08" mass=".6" pos="0 0 -.17"/>
  </body></worldbody>
  <sensor><ballquat joint="ball"/><ballangvel joint="ball"/></sensor>
</mujoco>""", [1, 50, 400], qpos=[.8, 0, .6, 0], qvel=[1.5, -2, .5])
record("free-spin", """
<mujoco>
  <option integrator="RK4" timestep=".01"><flag energy="enable"/></option>
  <worldbody><body pos=".3 0 .6" axisangle="1 2 3 35"><freejoint/>
    <geom type="box" size=".06 .05 .11" mass=".65" pos=".02 .01 .03" euler="30 10 5"/>
  </body></worldbody>
</mujoco>""", [1, 25, 100], qvel=[1, 2, 3, 3, 4, 5])
record("sphere-drop", """
<mujoco><worldbody>
 <geom type="plane" size="0 0 .1"/>
 <body pos=".1 0 .5"><freejoint/><geom size=".1" mass="1"/></body>
</worldbody></mujoco>""", [100, 145, 180, 500], qvel=[.4, .1, 0, .1, .3, .2])
record("box-contact", """
<mujoco><worldbody>
 <geom type="plane" size="0 0 .1"/>
 <body pos="0 0 .09"><freejoint/><geom type="box" size=".14 .12 .1" mass="2"/></body>
</worldbody></mujoco>""", [1, 20, 200])
record("sphere-pair", """
<mujoco><worldbody>
 <body pos="-.099 0 0"><freejoint/><geom size=".1" condim="1" mass="1"/></body>
 <body pos=".099 0 0"><freejoint/><geom size=".1" condim="1" mass="2"/></body>
</worldbody></mujoco>""", [1, 10, 100], qvel=[1,0,0,0,0,0,-.4,0,0,0,0,0])
record("limits", """
<mujoco>
 <option timestep=".002" integrator="implicitfast"/>
 <worldbody><body><joint name="x" type="slide" axis="1 0 0" range="-.1 .1" damping="2"/>
 <geom size=".05" mass=".4"/></body></worldbody>
 <actuator><position kp="20" kv="1.3" joint="x" ctrlrange="-.3 .3" gear="1.5"/></actuator>
</mujoco>""", [1, 10, 100, 500], qpos=[.12], qvel=[.3], ctrl=[.6])
record("equality", """
<mujoco>
 <worldbody><body><joint name="x" type="slide" axis="1 0 0" frictionloss=".3"/>
 <joint name="y" type="slide" axis="0 1 0"/>
 <geom size=".05" mass="1"/></body></worldbody>
 <equality><joint joint1="y" joint2="x" polycoef=".01 -.5 .1 0 0"/></equality>
</mujoco>""", [1, 30, 300], qpos=[.04, .02], qvel=[-.2, .3], qfrc_applied=[.12, .07])
record("tendon", """
<mujoco>
 <worldbody><body><joint name="x" type="slide" axis="1 0 0"/>
 <joint name="y" type="slide" axis="0 1 0"/>
 <geom size=".05" mass=".4"/></body></worldbody>
 <tendon><fixed name="cable" stiffness="5" damping=".1" range="-.2 .2">
 <joint joint="x" coef="1"/><joint joint="y" coef="-.5"/></fixed></tendon>
 <actuator><motor tendon="cable" gear="2"/></actuator>
 <sensor><tendonpos tendon="cable"/><tendonvel tendon="cable"/></sensor>
</mujoco>""", [1, 20, 200], qpos=[.05, -.05], qvel=[.6, .1], ctrl=[.9])
record("stack", """
<mujoco><worldbody>
 <geom type="box" size=".2 .2 .1"/>
 <body pos="0 0 .19" euler="0 0 20"><freejoint/><geom type="box" size=".1 .1 .1" mass="1"/></body>
</worldbody></mujoco>""", [1, 10, 200])
record("capsule-box", """
<mujoco><worldbody>
 <geom type="box" size=".3 .3 .1"/>
 <body pos="0 0 .145"><freejoint/><geom type="capsule" size=".05 .12" euler="0 90 0" mass="1"/></body>
</worldbody></mujoco>""", [1, 50, 150])
record("cylinder-plane", """
<mujoco><worldbody>
 <geom type="plane" size="0 0 .1" condim="6"/>
 <body pos="0 0 .09"><freejoint/><geom type="cylinder" size=".13 .1" mass="1"/></body>
</worldbody></mujoco>""", [1, 50, 150], qvel=[.1,.2,0,0,0,1.5])
record("rotated-slide", """
<mujoco>
 <compiler angle="radian"/>
 <option timestep=".003"/>
 <worldbody><body pos=".2 .4 .6">
 <joint name="j1" axis="0 1 0" damping=".12"/>
 <joint name="j2" type="slide" axis="1 0 0" ref=".03" stiffness="1"/>
 <inertial pos=".08 -.03 .04" mass=".9" fullinertia=".07 .1 .06 -.01 .02 -.015"/>
 <body pos=".1 .02 -.1"><joint type="ball" damping=".001"/>
 <geom size=".04" mass=".3" pos="0 .1 -.2"/></body>
 </body></worldbody>
</mujoco>""", [1, 20, 200], qpos=[.4, .12, .8, .6, 0, 0], qvel=[.1, .2, .5, -.7, .8])
for base, integrator in [("free-spin", "implicitfast"), ("two-link", "implicit")]:
    case = next(row for row in cases if row["name"] == base)
    xml = case["xml"].replace(' integrator="RK4"', '')
    xml = xml.replace('<option ', f'<option integrator="{integrator}" ')
    record(base + "-" + integrator, xml, [1, 40, 300], **case["inputs"])
record("relative-frames", """
<mujoco>
 <default><default class="tip"><geom size=".03" mass=".25"/></default></default>
 <worldbody>
  <frame pos=".2 .1 .8" euler="10 0 20">
   <body name="base" pos=".05 0 .1">
    <frame pos=".01 0 .05" euler="30 0 20">
     <joint name="shoulder" axis="1 0 0" damping=".02"/>
     <geom type="capsule" fromto="0 0 0 0 0 -.3" size=".03" mass=".8"/>
     <site name="sensor" pos=".1 0 .02" euler="0 30 0"/>
     <frame pos="0 0 -.3" childclass="tip" euler="0 20 5">
      <body name="link" euler="0 0 -5">
       <joint name="elbow" axis="0 1 0"/>
       <geom name="ball" pos="0 .04 -.12"/>
       <site name="tip" pos="0 .06 -.12" euler="15 20 30"/>
      </body>
     </frame>
    </frame>
   </body>
  </frame>
 </worldbody>
 <sensor>
  <framepos objtype="site" objname="tip" reftype="site" refname="sensor"/>
  <framequat objtype="site" objname="tip" reftype="xbody" refname="base"/>
  <framexaxis objtype="geom" objname="ball" reftype="site" refname="sensor"/>
  <frameyaxis objtype="site" objname="tip" reftype="geom" refname="ball"/>
  <framelinvel objtype="body" objname="link" reftype="site" refname="sensor"/>
  <frameangvel objtype="xbody" objname="link" reftype="site" refname="sensor"/>
 </sensor>
</mujoco>""", [1, 10, 150], qpos=[.25, -.4], qvel=[1.25, -.6])
record("surface-materials", """
<mujoco><option solmix="series" fricmix="geometric"/>
<worldbody>
 <geom type="plane" size="0 0 .1" solref=".02 .8" solimp=".7 .9 .01" friction=".25 .001 .001"/>
 <body pos="0 0 .099"><freejoint/><geom size=".1" mass=".8" solref="-1000 -45"
  solimp=".85 .95 .005" friction=".81 .01 .01"/></body>
</worldbody></mujoco>""", [1, 5, 20], qvel=[.2, 0, -.04, 0, 0, .05])
print(json.dumps({"version": mj.mj_versionString(), "cases": cases}, allow_nan=False, indent=1))
