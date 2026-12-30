import {
  attributes,
  bool,
  ModelError,
  values,
  type Attrs,
  type Element,
} from "./xml.js";

export const orient = "quat axisangle euler xyaxes zaxis";
const common = "name class group user";
export const poseKeys = "pos " + orient;
export const solver = (a: Attrs, suffix = "") => ({
  solref: values(a["solref" + suffix], [0.02, 1]),
  solimp: values(a["solimp" + suffix], [0.9, 0.95, 0.001, 0.5, 2], true),
});
export function range(a: Attrs, prefix: string, auto: boolean, factor = 1) {
  const r = a[prefix + "range"],
    limited = a[prefix + "limited"];
  if (r !== undefined && !auto && (limited === undefined || limited === "auto"))
    throw new ModelError("Specify limited when autolimits is disabled");
  if (!bool(limited, r !== undefined && auto)) return null;
  const v = values(r, [0, 0]).map((x) => x * factor);
  if (v[0] >= v[1])
    throw new ModelError("Limited range needs a lower and an upper bound");
  return v;
}
export function defaults(root: Element) {
  type Class = Map<string, Attrs>;
  const classes = new Map<string, Class>([["main", new Map()]]);
  function visit(node: Element, parent: Class, top: boolean) {
    const name = node.attrs.class ?? (top ? "main" : "");
    if (!name || (!top && classes.has(name)))
      throw new ModelError("Expected a unique default class", node);
    const set = new Map(parent);
    for (const e of node.children)
      if (e.tag !== "default")
        set.set(e.tag, { ...set.get(e.tag), ...e.attrs });
    classes.set(name, set);
    for (const e of node.children)
      if (e.tag === "default") visit(e, set, false);
  }
  for (const e of root.children)
    if (e.tag === "default") visit(e, classes.get("main")!, true);
  return (node: Element, inherited: string, keys: string) => {
    const name = node.attrs.class ?? inherited,
      def = classes.get(name);
    if (!def) throw new ModelError(`Unknown default class '${name}'`, node);
    const inheritedAttrs = { ...def.get(node.tag) };
    if (orient.split(" ").some((k) => k in node.attrs))
      for (const key of orient.split(" ")) delete inheritedAttrs[key];
    const attrs = { ...inheritedAttrs, ...node.attrs };
    attributes({ ...node, attrs }, common + " " + keys);
    return attrs;
  };
}
