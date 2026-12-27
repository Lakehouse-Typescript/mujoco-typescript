import { execFileSync } from "node:child_process";
import { access, copyFile, mkdir, writeFile } from "node:fs/promises";
import { resolve, join } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

// Build locally, keeping the upstream checkout and the regular npm package separate.
const root = fileURLToPath(new URL("../", import.meta.url));
const source = process.argv[2] && resolve(process.argv[2]);
if (!source) throw new Error("Pass the path to a MuJoCo 4.2.0 checkout");
await access(join(source, "wasm", "codegen", "generated", "bindings.cc"));
const build = join(root, "build", "wasm");
const output = join(root, "build", "plugins");
const order = (process.env.MUJOCO_PLUGIN_ORDER ?? "sdf,actuator,sensor").split(
  ",",
);
if ([...order].sort().join(",") !== "actuator,sdf,sensor")
  throw new Error(
    "MUJOCO_PLUGIN_ORDER expects sdf, actuator and sensor in the desired order, separated by commas",
  );
const run = (file, args) => execFileSync(file, args, { stdio: "inherit" });
run("emcmake", [
  "cmake",
  "-G",
  "Ninja",
  "-S",
  source,
  "-B",
  build,
  "-DCMAKE_PROJECT_mujoco_INCLUDE=" + join(root, "scripts", "plugins.cmake"),
  "-DCMAKE_BUILD_TYPE=Release",
  "-DMUJOCO_PLUGIN_ORDER=" + order.join(";"),
  "-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF",
  "-DMUJOCO_WASM_THREADS=OFF",
  "-DMUJOCO_BUILD_TESTS_WASM=OFF",
  ...process.argv.slice(3),
]);
run("cmake", [
  "--build",
  build,
  "--target",
  "mujoco_wasm",
  "--parallel",
  process.env.CMAKE_BUILD_PARALLEL_LEVEL ?? "6",
]);
await mkdir(output, { recursive: true });
for (const file of ["mujoco.js", "mujoco.wasm"])
  await copyFile(join(build, "plugins", file), join(output, file));
await copyFile(join(source, "LICENSE"), join(output, "LICENSE"));
const licenses = join(output, "licenses");
await mkdir(licenses, { recursive: true });
const inputs = {
  libccd: "ccd-src/BSD-LICENSE",
  lodepng: "lodepng-src/LICENSE",
  miniz: "miniz-src/LICENSE",
  qhull: "qhull-src/COPYING.txt",
  tinyobjloader: "tinyobjloader-src/LICENSE",
  mapbox: "tinyobjloader-src/mapbox/LICENSE",
  tinyxml2: "tinyxml2-src/LICENSE.txt",
  MarchingCubeCpp: "marchingcubecpp-src/README.md",
};
for (const [name, file] of Object.entries(inputs))
  await copyFile(join(build, "_deps", file), join(licenses, name + ".txt"));
if (process.env.EMSDK) {
  const sdk = join(process.env.EMSDK, "upstream", "emscripten");
  for (const [name, file] of Object.entries({
    Emscripten: "LICENSE",
    musl: "system/lib/libc/musl/COPYRIGHT",
    libcxx: "system/lib/libcxx/LICENSE.TXT",
    libcxxabi: "system/lib/libcxxabi/LICENSE.TXT",
    "compiler-rt": "system/lib/compiler-rt/LICENSE.TXT",
  }))
    await copyFile(join(sdk, file), join(licenses, name + ".txt"));
}
const factory = (await import(pathToFileURL(join(output, "mujoco.js")).href))
  .default;
const version = (await factory()).mj_versionString();
await writeFile(
  join(output, "NOTICE"),
  `MuJoCo ${version} by Google DeepMind, built with PID, SDF and touch grid plugins.\nPlugin order ${order.join(", ")}.\nhttps://github.com/google-deepmind/mujoco/tree/${version}\nSee LICENSE and licenses/ for attribution.\n`,
);
await writeFile(
  join(output, "package.json"),
  JSON.stringify(
    {
      name: "mujoco-typescript-plugins",
      version,
      private: true,
      description:
        "Local WebAssembly build of MuJoCo with PID, signed distance field and touch grid plugins.",
      license: "Apache-2.0",
      type: "module",
      main: "./mujoco.js",
      types: "./mujoco.d.ts",
      exports: {
        ".": { types: "./mujoco.d.ts", default: "./mujoco.js" },
        "./mujoco.wasm": "./mujoco.wasm",
      },
      files: [
        "mujoco.js",
        "mujoco.wasm",
        "mujoco.d.ts",
        "LICENSE",
        "NOTICE",
        "licenses",
      ],
      peerDependencies: { "@mujoco/mujoco": ">=4.2" },
      peerDependenciesMeta: { "@mujoco/mujoco": { optional: true } },
    },
    null,
    2,
  ) + "\n",
);
await writeFile(
  join(output, "mujoco.d.ts"),
  'export {default} from "@mujoco/mujoco";\ndeclare global { interface Arguments extends IArguments {} }\n',
);
console.log("Built the plugin-enabled module in " + output);
