import { createReadStream, readdirSync, readFileSync, statSync, writeFileSync } from "node:fs";
import { relative, resolve } from "node:path";
import type { NextHandleFunction } from "connect";
import react from "@vitejs/plugin-react";
import { defineConfig, type Plugin } from "vite";

const logDir = resolve(
  __dirname,
  "../../../../../output/acu-linux-x86_64/debug/pnc/log",
);

const virtualSceneLibraryPath = resolve(
  __dirname,
  "../../../../configs/safety_guardian/virtual_scene_library.pb.txt",
);

function writeVirtualSceneLibrary(
  request: Parameters<NextHandleFunction>[0],
  response: Parameters<NextHandleFunction>[1],
): void {
  const chunks: Buffer[] = [];
  request.on("data", (chunk) => {
    chunks.push(Buffer.isBuffer(chunk) ? chunk : Buffer.from(chunk));
  });
  request.on("end", () => {
    try {
      writeFileSync(virtualSceneLibraryPath, Buffer.concat(chunks), "utf8");
      response.statusCode = 204;
      response.setHeader("X-SG-Library-Path", virtualSceneLibraryPath);
      response.setHeader("Access-Control-Expose-Headers", "X-SG-Library-Path");
      response.end();
    } catch {
      response.statusCode = 500;
      response.end();
    }
  });
  request.on("error", () => {
    response.statusCode = 500;
    response.end();
  });
}

const serveDevFiles: NextHandleFunction = (request, response, next) => {
  const pathname = decodeURIComponent((request.url ?? "").split("?", 1)[0]);
  if (pathname === "/virtual-scene-library-path") {
    response.statusCode = 200;
    response.setHeader("Content-Type", "text/plain; charset=utf-8");
    response.setHeader("Cache-Control", "no-store");
    response.setHeader("X-SG-Library-Path", virtualSceneLibraryPath);
    response.setHeader("Access-Control-Expose-Headers", "X-SG-Library-Path");
    if (request.method === "HEAD") {
      response.end();
      return;
    }
    if (request.method === "GET") {
      response.end(virtualSceneLibraryPath);
      return;
    }
    response.statusCode = 405;
    response.end();
    return;
  }
  if (pathname === "/virtual-scene-library") {
    response.setHeader("X-SG-Library-Path", virtualSceneLibraryPath);
    response.setHeader("Access-Control-Expose-Headers", "X-SG-Library-Path");
    if (request.method === "HEAD") {
      response.statusCode = 200;
      response.setHeader("Cache-Control", "no-store");
      response.end();
      return;
    }
    if (request.method === "GET") {
      try {
        const text = readFileSync(virtualSceneLibraryPath, "utf8");
        response.statusCode = 200;
        response.setHeader("Content-Type", "text/plain; charset=utf-8");
        response.setHeader("Cache-Control", "no-store");
        response.end(text);
      } catch {
        response.statusCode = 404;
        response.end();
      }
      return;
    }
    if (request.method === "PUT") {
      writeVirtualSceneLibrary(request, response);
      return;
    }
    response.statusCode = 405;
    response.end();
    return;
  }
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
    server.middlewares.use(serveDevFiles);
  },
  configurePreviewServer(server) {
    server.middlewares.use(serveDevFiles);
  },
};

export default defineConfig(({ mode }) => ({
  build: mode === "standalone" ? {
    outDir: "dist-standalone",
    cssCodeSplit: false,
    modulePreload: false,
    assetsInlineLimit: 100000000,
    rollupOptions: { output: { inlineDynamicImports: true } },
  } : undefined,
  define: {
    __SG_VIRTUAL_SCENE_LIBRARY_PATH__: JSON.stringify(virtualSceneLibraryPath),
  },
  plugins: [react(), logFilePlugin],
  server: {
    host: "127.0.0.1",
    port: 5173,
  },
  preview: {
    host: "127.0.0.1",
  },
}));
