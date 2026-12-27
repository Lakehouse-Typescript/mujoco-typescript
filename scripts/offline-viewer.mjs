import { mkdir, readFile, writeFile } from "node:fs/promises";
import { build } from "esbuild";

const read = (path) => readFile(path, "utf8");
const [html, pendulum, humanoid, license, notice] = await Promise.all(
  [
    "examples/viewer.html",
    "examples/pendulum.xml",
    "examples/humanoid.xml",
    "LICENSE",
    "NOTICE",
  ].map(read),
);
const { outputFiles } = await build({
  entryPoints: ["examples/viewer.mjs"],
  bundle: true,
  format: "esm",
  minify: true,
  target: "es2022",
  write: false,
});
const sources = JSON.stringify({ pendulum, humanoid }).replaceAll(
  "<",
  "\\u003c",
);
const marker = '<script type="module" src="./viewer.mjs"></script>';
if (!html.includes(marker)) throw new Error("Expected the viewer entry point");
const inline = `<script type="application/json" id="model-sources">${sources}</script>
<script type="module">${outputFiles[0].text}</script>
<script type="text/plain" id="license">${notice}\n${license}</script>`;
await mkdir("build", { recursive: true });
await writeFile(
  "build/viewer.html",
  html.replace(marker, () => inline),
);
console.log("Open build/viewer.html in a browser");
