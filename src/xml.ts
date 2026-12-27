/** MJCF uses element and attribute content only. Keep locations for model diagnostics. */
export type Attrs = Record<string, string>;
export interface Element {
  tag: string;
  attrs: Attrs;
  children: Element[];
  line: number;
}
export class ModelError extends Error {
  override name = "ModelError";
  constructor(message: string, element?: Element) {
    super(
      element ? `Line ${element.line} <${element.tag}>: ${message}` : message,
    );
  }
}

function documentRoot(xml: string): Element {
  let i = 0,
    line = 1,
    root: Element | undefined;
  const stack: Element[] = [];
  function fail(message: string): never {
    throw new ModelError(`Line ${line}: ${message}`);
  }
  function take(n: number) {
    const s = xml.slice(i, i + n);
    i += n;
    line += s.split("\n").length - 1;
    return s;
  }
  function through(end: string) {
    const j = xml.indexOf(end, i);
    if (j < 0) fail("Unclosed XML construct");
    return take(j - i + end.length);
  }
  function read(re: RegExp) {
    re.lastIndex = i;
    const m = re.exec(xml);
    return m ? take(m[0].length) : "";
  }
  const space = () => read(/\s+/y),
    name = () => read(/[A-Za-z_][\w.:-]*/y) || fail("Expected a name");
  const entities = new Map([
    ["lt", "<"],
    ["gt", ">"],
    ["amp", "&"],
    ["quot", '"'],
    ["apos", "'"],
  ]);
  function decode(text: string) {
    return text.replace(/&(?:([^&;\s]+);)?/g, (_, key: string) => {
      const s = entities.get(key);
      if (s) return s;
      if (/^#(?:\d+|x[\da-fA-F]+)$/.test(key)) {
        const n =
          key[1] === "x" ? parseInt(key.slice(2), 16) : Number(key.slice(1));
        if (n > 0 && n <= 0x10ffff && !(n >= 0xd800 && n <= 0xdfff))
          return String.fromCodePoint(n);
      }
      return fail("Invalid XML entity");
    });
  }
  while (i < xml.length) {
    space();
    if (i === xml.length) break;
    if (xml.startsWith("<!--", i)) {
      through("-->");
      continue;
    }
    if (xml.startsWith("<?", i)) {
      through("?>");
      continue;
    }
    if (take(1) !== "<") fail("Expected an XML element");
    if (xml[i] === "/") {
      take(1);
      const tag = name();
      space();
      if (take(1) !== ">" || stack.pop()?.tag !== tag)
        fail(`Unexpected closing tag </${tag}>`);
      continue;
    }
    const node: Element = {
      tag: name(),
      line,
      attrs: Object.create(null),
      children: [],
    };
    if (stack.length) stack[stack.length - 1].children.push(node);
    else if (root) fail("Multiple XML roots");
    else root = node;
    while (true) {
      const gap = space();
      if (xml.startsWith("/>", i)) {
        take(2);
        break;
      }
      if (xml[i] === ">") {
        take(1);
        stack.push(node);
        break;
      }
      if (!gap) fail("Expected whitespace or end of tag");
      const key = name();
      if (key in node.attrs) fail(`Duplicate attribute '${key}'`);
      space();
      if (take(1) !== "=") fail("Expected '='");
      space();
      const quote = take(1);
      if (quote !== '"' && quote !== "'") fail("Expected a quoted value");
      const value = through(quote).slice(0, -1);
      if (value.includes("<")) fail("Invalid attribute");
      node.attrs[key] = decode(value);
    }
  }
  if (stack.length) fail(`Unclosed <${stack[stack.length - 1].tag}>`);
  if (!root) fail("Expected an XML root");
  return root;
}

export type Assets = Readonly<Record<string, string | Uint8Array>>;
export interface ModelOptions {
  assets?: Assets;
}

function pathKey(path: string) {
  const parts: string[] = [];
  for (const part of path.replaceAll("\\", "/").split("/")) {
    if (part === "." || !part) continue;
    if (part === ".." && parts.length && parts.at(-1) !== "..") parts.pop();
    else parts.push(part);
  }
  return parts.join("/");
}

export function parseXML(xml: string, assets: Assets = {}): Element {
  const root = documentRoot(xml);
  if (root.tag !== "mujoco")
    throw new ModelError("Expected a <mujoco> root", root);
  const files = new Map(
    Object.entries(assets).map(([name, data]) => [pathKey(name), data]),
  );
  const included = new Set<string>();
  function expand(node: Element, dir: string) {
    node.children = node.children.flatMap((child) => {
      if (child.tag !== "include") {
        expand(child, dir);
        return [child];
      }
      attributes(child, "file");
      children(child, "");
      const file = child.attrs.file;
      if (!file) throw new ModelError("Expected an include file name", child);
      // MuJoCo searches the model directory before the containing file's directory.
      const key = files.has(pathKey(file))
        ? pathKey(file)
        : pathKey(dir + file);
      if (included.has(key))
        throw new ModelError(`Already included '${key}'`, child);
      const data = files.get(key);
      if (data === undefined)
        throw new ModelError(`Missing include '${key}'`, child);
      included.add(key);
      const fragment = documentRoot(
        typeof data === "string" ? data : new TextDecoder().decode(data),
      );
      if (!fragment.children.length)
        throw new ModelError(`Empty include '${key}'`, child);
      expand(fragment, key.slice(0, key.lastIndexOf("/") + 1));
      return fragment.children;
    });
  }
  expand(root, "");
  return root;
}

export function attributes(node: Element, keys: string) {
  const allowed = new Set(keys.split(" "));
  for (const k of Object.keys(node.attrs))
    if (!allowed.has(k))
      throw new ModelError(`Unsupported attribute '${k}'`, node);
}
export function children(node: Element, tags: string) {
  const allowed = new Set(tags.split(" "));
  for (const e of node.children)
    if (!allowed.has(e.tag))
      throw new ModelError(`Unsupported element in <${node.tag}>`, e);
}
export function choice<T extends string>(s: string, options: readonly T[]): T {
  if (!(options as readonly string[]).includes(s))
    throw new ModelError(`Expected ${options.join(" or ")}, got '${s}'`);
  return s as T;
}
export function bool(s: string | undefined, def = false) {
  return s == null || s === "auto"
    ? def
    : choice(s, ["true", "false"]) === "true";
}
export function values(
  s: string | undefined,
  defaults: number[],
  partial = false,
): number[] {
  if (s === undefined) return [...defaults];
  const a = s.trim().split(/\s+/);
  if (
    !s.trim() ||
    a.length > defaults.length ||
    (!partial && a.length !== defaults.length)
  )
    throw new ModelError(
      `Expected ${partial ? "up to " : ""}${defaults.length} values, got '${s}'`,
    );
  const out = defaults.slice();
  a.forEach((token, i) => {
    if (
      !/^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/.test(token) ||
      !Number.isFinite(+token)
    )
      throw new ModelError(`Expected a finite number, got '${token}'`);
    out[i] = +token;
  });
  return out;
}
export const num = (s: string | undefined, def = 0) => values(s, [def])[0];
export function positive(n: number, label: string, allowZero = false) {
  if (n < 0 || (!allowZero && !n))
    throw new ModelError(
      `${label} must be ${allowZero ? "nonnegative" : "positive"}`,
    );
  return n;
}
export function integer(s: string | undefined, def = 0) {
  const n = num(s, def);
  if (!Number.isSafeInteger(n))
    throw new ModelError(`Expected an integer, got '${s}'`);
  return n;
}
