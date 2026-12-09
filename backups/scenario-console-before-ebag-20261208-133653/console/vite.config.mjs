import { fileURLToPath } from 'node:url';
import { resolve } from 'node:path';
const root = fileURLToPath(new URL('.', import.meta.url));
const sg = resolve(root, '../../../safety_guardian/tools/visualizer/web');
export default {
  root,
  base: './',
  resolve: { alias: {
    react: resolve(sg, 'node_modules/react'),
    'react-dom': resolve(sg, 'node_modules/react-dom'),
  } },
  esbuild: { jsx: 'automatic' },
  define: { __SG_VIRTUAL_SCENE_LIBRARY_PATH__: JSON.stringify(''), __BUILD_STAMP__: JSON.stringify(new Date().toISOString().slice(0,16).replace('T',' ') + 'Z') },
  build: { outDir: '../web/editor', emptyOutDir: true, cssCodeSplit: false },
};
