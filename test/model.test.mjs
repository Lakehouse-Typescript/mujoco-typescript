import test from "node:test";
import assert from "node:assert/strict";
import {
  MjModel,
  MjData,
  Simulation,
  mjtObj,
  mj_name2id,
  mj_id2name,
  mj_getTotalmass,
  loadXML,
  ModelError,
} from "mujoco-typescript";

test("MJCF declarations, defaults, entities, implicit inertia and named lookup", () => {
  const m = MjModel.from_xml_string(`<?xml version="1.0"?>
 <mujoco model="Cart &amp; arm">
 <default><joint damping=".25"/><default class="arm"><geom type="box" size=".1 .2 .3" mass="2"/></default></default>
 <worldbody>
 <body childclass="arm" name="link"><joint name="pivot" ref="90" range="-90 180"/>
 <!-- a fixed child shares the same tree -->
 <geom name="body"/><site name="tip&#x21;" xyaxes="0 1 0 -1 0 0"/>
 <body name="fixed"><geom mass="1" pos="0 0 .3"/></body></body>
 </worldbody></mujoco>`);
  assert.equal(m.name, "Cart & arm");
  assert.equal(m.nbody, 3);
  assert.equal(m.joint("pivot").damping, 0.25);
  assert.deepEqual(m.jnt(0).range, [-Math.PI / 2, Math.PI]);
  assert.equal(m.qpos0[0], Math.PI / 2);
  assert.equal(m.geom("body").type, "box");
  assert.equal(m.site("tip!").id, 0);
  assert.equal(mj_name2id(m, mjtObj.mjOBJ_BODY, "fixed"), 2);
  assert.equal(mj_name2id(m, "site", "unknown"), -1);
  assert.equal(mj_id2name(m, "body", 0), "world");
  assert.equal(mj_id2name(m, "geom", 1), null);
  assert.equal(mj_id2name(m, 999, 99), null);
  assert.throws(() => m.joint(-1), /Unknown joint/);
  assert.equal(mj_getTotalmass(m), 3);
  assert.deepEqual([...m.body_mass], [0, 2, 1]);
  assert.ok(Math.abs(m.body_inertia[3] - (2 * (0.04 + 0.09)) / 3) < 1e-12);
  assert.deepEqual([...m.geom_bodyid], [1, 2]);
  assert.deepEqual([...m.body_parentid], [0, 0, 1]);
  assert.ok(Math.abs(new Simulation(m).data.site("tip!").xmat[1] + 1) < 1e-14);
});
test("mixed position and velocity addresses and named mutable views", () => {
  const m = loadXML(`<mujoco><worldbody>
 <body name="root" pos="1 2 3"><freejoint name="base"/><geom size=".1"/>
 <body pos="0 0 .2"><joint name="ball" type="ball"/><geom size=".03"/>
 <body><joint name="bend"/><geom size=".01" contype="0" conaffinity="0"/></body>
 </body></body></worldbody></mujoco>`);
  assert.equal(m.nq, 12);
  assert.equal(m.nv, 10);
  assert.deepEqual([...m.jnt_qposadr], [0, 7, 11]);
  assert.deepEqual([...m.jnt_dofadr], [0, 6, 9]);
  const d = new MjData(m);
  d.jnt("ball").qvel.set([1, 2, 3]);
  assert.equal(d.qvel[8], 3);
  assert.equal(d.joint("bend").qpos.length, 1);
  assert.equal(d.joint("base").qvel.length, 6);
});
test("empty world supports stepping and multiple data objects", () => {
  const sim = new Simulation("<mujoco/>");
  const other = sim.fork();
  assert.equal(sim.step(2).data.time, 0.004);
  assert.equal(other.data.time, 0);
  assert.equal(other.model, sim.model);
});
for (const [source, pattern] of [
  ["", /root/],
  ["<mujoco>", /Unclosed/],
  ["<mujoco></other>", /closing/],
  ["<mujoco/><mujoco/>", /Multiple/],
  ["<mujoco model='a' model='b'/>", /Duplicate/],
  ["<mujoco model='&wrong;'/>", /entity/],
  ["<!DOCTYPE mujoco><mujoco/>", /name/],
  ["<mujoco><option timestep='NaN'/></mujoco>", /finite/],
  ["<mujoco><option timestep='0'/></mujoco>", /positive/],
  ["<mujoco><option gravity='1 2'/></mujoco>", /3 values/],
  ["<mujoco><option integrator='Bogus'/></mujoco>", /Euler/],
  ["<mujoco>\n<unknown/></mujoco>", /Line 2/],
  ["<mujoco><worldbody><body><joint/></body></worldbody></mujoco>", /mass/],
  ["<mujoco><worldbody><geom size='-1'/></worldbody></mujoco>", /positive/],
  [
    "<mujoco><worldbody><geom size='1' class='missing'/></worldbody></mujoco>",
    /class/,
  ],
  [
    "<mujoco><worldbody><body name='x'/><body name='x'/></worldbody></mujoco>",
    /Duplicate body/,
  ],
  [
    "<mujoco><worldbody><body><body><freejoint/><geom size='1'/></body></body></worldbody></mujoco>",
    /top-level/,
  ],
  [
    "<mujoco><worldbody><body><joint range='1 -1'/><geom size='.1'/></body></worldbody></mujoco>",
    /bound/,
  ],
  [
    "<mujoco><actuator><motor joint='missing'/></actuator></mujoco>",
    /Unknown joint/,
  ],
  ["<mujoco><sensor><unknown/></sensor></mujoco>", /Unsupported sensor/],
]) {
  test("rejects " + source.slice(0, 55), () =>
    assert.throws(
      () => loadXML(source),
      (e) => e instanceof ModelError && pattern.test(e.message),
    ),
  );
}

test("XML assets expand in place with nested relative names and one use per file", () => {
  const source =
    '<mujoco><worldbody><include file="parts/body.xml"/></worldbody></mujoco>';
  const assets = {
    "parts/body.xml":
      '<root><body name="part"><freejoint/><include file="shape.xml"/></body></root>',
    "parts/shape.xml": new TextEncoder().encode(
      '<fragment><geom size=".1"/></fragment>',
    ),
  };
  const s = new Simulation(source, { assets });
  assert.equal(s.model.body("part").id, 1);
  assert.equal(s.model.nq, 7);
  assert.throws(() => loadXML(source), /Missing include/);
  const recursive = {
    "parts/body.xml": '<root><include file="./body.xml"/></root>',
  };
  assert.throws(
    () => loadXML(source, { assets: recursive }),
    /Already included/,
  );
  assert.throws(
    () => loadXML(source, { assets: { "parts/body.xml": "<root/>" } }),
    /Empty include/,
  );
});

test("model flags can disable springs, damping, friction loss and equality", () => {
  const s =
    new Simulation(`<mujoco><option><flag spring="disable" damper="disable" frictionloss="disable" equality="disable"/></option>
 <worldbody><body><joint name="j" type="slide" axis="1 0 0" stiffness="3" damping="5" frictionloss="2"/>
 <geom size=".1"/></body></worldbody>
 <equality><joint joint1="j"/></equality></mujoco>`);
  s.data.qpos[0] = 1;
  s.data.qvel[0] = 1;
  s.step(100);
  assert.ok(Math.abs(s.data.qpos[0] - 1.2) < 1e-12);
  assert.equal(s.data.qvel[0], 1);
});

test("nested frames transform inertia and support default classes", () => {
  const m =
    loadXML(`<mujoco><default><default class="probe"><site pos=".1 0 0"/></default></default>
 <worldbody><body name="arm"><joint/>
 <frame pos="1 0 0" euler="0 0 90" childclass="probe">
 <inertial pos="1 0 0" mass="2" diaginertia="1 2 2"/>
 <frame pos="0 1 0"><site name="tip"/></frame></frame></body></worldbody></mujoco>`);
  assert.equal(m.nbody, 2);
  assert.ok(Math.abs(m.body("arm").ipos[1] - 1) < 1e-12);
  assert.ok(Math.abs(m.site("tip").pos[0]) < 1e-12);
  assert.ok(Math.abs(m.site("tip").pos[1] - 0.1) < 1e-12);
  const invalid = [
    '<worldbody><frame name="x"/><frame name="x"/></worldbody>',
    '<sensor><framepos objname="world" objtype="body" refname="world"/></sensor>',
  ];
  for (const x of invalid)
    assert.throws(() => loadXML("<mujoco>" + x + "</mujoco>"), ModelError);
});
