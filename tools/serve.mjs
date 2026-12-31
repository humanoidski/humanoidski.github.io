// Serve only the browser bundle, with range requests for seeking through the film.
import { createServer } from "node:http";
import { readFileSync, readdirSync } from "node:fs";
import { extname } from "node:path";
import { gzipSync } from "node:zlib";

const [host = "127.0.0.1", port = "8230"] = process.argv.slice(2);
const types = {
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".svg": "image/svg+xml",
  ".mp4": "video/mp4",
  ".woff2": "font/woff2",
  ".wasm": "application/wasm",
  ".webp": "image/webp",
  ".gif": "image/gif",
  ".json": "application/json",
  ".mesh": "application/octet-stream",
  ".bin": "application/octet-stream",
  ".LICENSE": "text/plain; charset=utf-8",
  ".NOTICE": "text/plain; charset=utf-8",
};
const root = new URL("../", import.meta.url);
const paths = ["index.html", "style.css", "mark.svg"];
for (const dir of ["assets", "lib", "src"]) {
  for (const item of readdirSync(new URL(dir + "/", root), { withFileTypes: true })) {
    if (item.isFile() && Object.hasOwn(types, extname(item.name)))
      paths.push(dir + "/" + item.name);
  }
}
const files = new Map();
for (const path of paths) {
  const content = readFileSync(new URL(path, root));
  const type = types[extname(path)];
  const gzip = /\.(html|js|css|wasm|json)$/.test(path) ? gzipSync(content) : null;
  files.set("/" + path, { content, type, gzip });
}
files.set("/", files.get("/index.html"));
createServer((req, res) => {
  const path = req.url.split("?", 1)[0];
  const file = files.get(path);
  const headers = {
    "X-Content-Type-Options": "nosniff",
    "Referrer-Policy": "no-referrer",
    "Cache-Control": "no-cache",
    "Cross-Origin-Resource-Policy": "same-origin",
    "Content-Security-Policy":
      "default-src 'self'; script-src 'self' 'wasm-unsafe-eval'; style-src 'self' 'unsafe-inline'; worker-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'",
  };
  // Emscripten generates typed MuJoCo bindings only inside the dedicated worker.
  if (path === "/src/worker.js")
    headers["Content-Security-Policy"] =
      "default-src 'self'; script-src 'self' 'unsafe-eval'; object-src 'none'";
  if (!["GET", "HEAD"].includes(req.method) || !file) {
    res.writeHead(file ? 405 : 404, headers).end();
    return;
  }
  let body = file.content,
    status = 200;
  headers["Content-Type"] = file.type;
  if (file.type === "video/mp4") {
    headers["Accept-Ranges"] = "bytes";
    if (req.headers.range) {
      const range = /^bytes=(\d+)-(\d*)$/.exec(req.headers.range);
      const start = range ? Number(range[1]) : body.length;
      const end = range?.[2] ? Math.min(Number(range[2]), body.length - 1) : body.length - 1;
      if (start > end) {
        res.writeHead(416, { ...headers, "Content-Range": "bytes */" + body.length }).end();
        return;
      }
      headers["Content-Range"] = "bytes " + start + "-" + end + "/" + body.length;
      status = 206;
      body = body.subarray(start, end + 1);
    }
  } else if (file.gzip) {
    headers.Vary = "Accept-Encoding";
    if (/\bgzip\b/.test(req.headers["accept-encoding"] || "")) {
      headers["Content-Encoding"] = "gzip";
      body = file.gzip;
    }
  }
  headers["Content-Length"] = body.length;
  res.writeHead(status, headers).end(req.method === "HEAD" ? undefined : body);
}).listen(Number(port), host, () =>
  console.log("Ski demo listening at http://" + host + ":" + port + "/"),
);
