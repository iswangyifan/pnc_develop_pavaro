import { createReadStream, readdirSync, statSync } from "node:fs";
import { relative, resolve } from "node:path";
import type { NextHandleFunction } from "connect";
import react from "@vitejs/plugin-react";
import { defineConfig, type Plugin } from "vite";

const logDir = resolve(
  __dirname,
  "../../../../../output/acu-linux-x86_64/debug/pnc/log",
);

const serveLogFile: NextHandleFunction = (request, response, next) => {
  const pathname = decodeURIComponent((request.url ?? "").split("?", 1)[0]);
  if (pathname === "/log" || pathname === "/log/") {
    try {
      const files = readdirSync(logDir).filter((name) =>
        name.endsWith(".jsonl") || name.endsWith(".log"),
      );
      response.statusCode = 200;
      response.setHeader("Content-Type", "application/json; charset=utf-8");
      response.setHeader("Cache-Control", "no-store");
      response.end(JSON.stringify({ directory: logDir, files }));
    } catch {
      response.statusCode = 404;
      response.end();
    }
    return;
  }
  if (!pathname.startsWith("/log/")) {
    next();
    return;
  }

  const filePath = resolve(logDir, pathname.slice("/log/".length));
  const fileRelativePath = relative(logDir, filePath);
  if (fileRelativePath.startsWith("..") || fileRelativePath === "") {
    response.statusCode = 403;
    response.end();
    return;
  }

  try {
    const stats = statSync(filePath);
    if (!stats.isFile()) {
      response.statusCode = 404;
      response.end();
      return;
    }
    response.statusCode = 200;
    response.setHeader("Content-Type", "application/x-ndjson; charset=utf-8");
    response.setHeader("Cache-Control", "no-store");
    response.setHeader("Last-Modified", stats.mtime.toUTCString());
    response.setHeader("X-File-Created-At", stats.birthtime.toISOString());
    createReadStream(filePath).pipe(response);
  } catch {
    response.statusCode = 404;
    response.end();
  }
};

const logFilePlugin: Plugin = {
  name: "safety-guardian-log-files",
  configureServer(server) {
    server.middlewares.use(serveLogFile);
  },
  configurePreviewServer(server) {
    server.middlewares.use(serveLogFile);
  },
};

export default defineConfig({
  plugins: [react(), logFilePlugin],
  server: {
    host: "127.0.0.1",
    port: 5173,
  },
  preview: {
    host: "127.0.0.1",
  },
});
