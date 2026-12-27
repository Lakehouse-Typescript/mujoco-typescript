import { readFileSync } from "node:fs";
import { Simulation } from "mujoco-typescript";

export const reference = JSON.parse(
  readFileSync(new URL("cases.json", import.meta.url), "utf8"),
);
export function compare(fixture, create = (xml) => new Simulation(xml)) {
  const xml =
    fixture.xml ??
    readFileSync(
      new URL("../examples/" + fixture.file, import.meta.url),
      "utf8",
    );
  const sim = create(xml);
  const errors = {};
  let last = 0,
    total = 0;
  if (fixture.key !== null) sim.reset(fixture.key);
  for (const [key, value] of Object.entries(fixture.inputs))
    sim.data[key].set(value);
  for (const { step, ...sample } of fixture.samples) {
    sim.step(step - last).forward();
    last = step;
    for (const [key, expected] of Object.entries(sample)) {
      const actual =
        key === "forces"
          ? sim.contacts().flatMap((c) => [...c.force])
          : key === "massMatrix"
            ? sim.massMatrix()
            : sim.data[key];
      const a = typeof actual === "number" ? [actual] : actual,
        b = typeof expected === "number" ? [expected] : expected;
      if (a.length !== b.length)
        throw new Error(
          `${fixture.name} step ${step} ${key} length ${a.length}, expected ${b.length}`,
        );
      for (let i = 0; i < a.length; i++) {
        const abs = Math.abs(a[i] - b[i]);
        if (!Number.isFinite(abs))
          throw new Error(
            `${fixture.name} step ${step} ${key}[${i}] invalid value`,
          );
        const scaled = abs / (1 + Math.abs(b[i]));
        if (scaled > (errors[key]?.scaled ?? 0))
          errors[key] = { step, i, abs, scaled, actual: a[i], expected: b[i] };
        total++;
      }
    }
  }
  return { total, errors };
}
