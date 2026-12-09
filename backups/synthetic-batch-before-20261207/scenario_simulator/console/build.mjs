import { spawnSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
const cli = fileURLToPath(new URL('../../../safety_guardian/tools/visualizer/web/node_modules/vite/bin/vite.js', import.meta.url));
const config = fileURLToPath(new URL('./vite.config.mjs', import.meta.url));
const result = spawnSync(process.execPath, [cli, 'build', '--config', config], { stdio: 'inherit' });
process.exit(result.status ?? 1);
