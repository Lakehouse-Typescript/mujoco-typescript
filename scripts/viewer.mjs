import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { extname } from "node:path";

const types = {
  ".html": "text/html",
  ".js": "text/javascript",
  ".mjs": "text/javascript",
  ".xml": "application/xml",
};
const server = createServer(async (req, res) => {
  const path = req.url.split("?")[0];
  if (path === "/") {
    res.writeHead(302, { Location: "/examples/viewer.html" }).end();
    return;
  }
  try {
    if (!/^\/(dist|examples)\/[\w-]+\.(html|js|mjs|xml)$/.test(path))
      throw new Error();
    const body = await readFile(new URL(".." + path, import.meta.url));
    res
      .writeHead(200, {
        "Content-Type": types[extname(path)] + "; charset=utf-8",
      })
      .end(body);
  } catch {
    res.writeHead(404).end("File not found");
  }
});
server.listen(Number(process.argv[2] ?? 4173), "127.0.0.1", () =>
  console.log("Viewer running at http://127.0.0.1:" + server.address().port),
);
