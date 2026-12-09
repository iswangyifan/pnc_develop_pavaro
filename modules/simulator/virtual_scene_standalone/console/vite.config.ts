import { readFileSync, writeFileSync, existsSync } from "node:fs";
import { resolve } from "node:path";
import { defineConfig, type Plugin } from "vite";

// 控制台读写的场景库文件：默认 = 独立组件的源 conf（vs.sh 用同一文件，保存后重启组件即生效）
const LIBRARY_PATH =
  process.env.VS_CONSOLE_LIBRARY ??
  resolve(__dirname, "../conf/virtual_scene_library.pb.txt");

function libraryPlugin(): Plugin {
  return {
    name: "virtual-scene-library",
    configureServer(server) {
      server.middlewares.use("/api/library", (req, res) => {
        res.setHeader("Content-Type", "application/json; charset=utf-8");
        if (req.method === "GET") {
          const text = existsSync(LIBRARY_PATH) ? readFileSync(LIBRARY_PATH, "utf8") : "";
          res.end(JSON.stringify({ path: LIBRARY_PATH, text }));
          return;
        }
        if (req.method === "POST") {
          const chunks: Buffer[] = [];
          req.on("data", (c) => chunks.push(c));
          req.on("end", () => {
            try {
              const body = JSON.parse(Buffer.concat(chunks).toString("utf8"));
              writeFileSync(LIBRARY_PATH, body.text ?? "", "utf8");
              res.end(JSON.stringify({ ok: true, path: LIBRARY_PATH }));
            } catch (e) {
              res.statusCode = 400;
              res.end(JSON.stringify({ ok: false, error: String(e) }));
            }
          });
          return;
        }
        res.statusCode = 405;
        res.end(JSON.stringify({ ok: false, error: "method not allowed" }));
      });
    },
  };
}

export default defineConfig({
  plugins: [libraryPlugin()],
  server: { host: "127.0.0.1", port: 5180 },
});
