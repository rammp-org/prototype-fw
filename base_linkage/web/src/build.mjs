// Bundle the console into ONE self-contained page, ../base_console.html (no CDN, works
// from file:// and offline): three.js + this app + the CAD meshes / geometry.
//   npm install && npm run build
import {build} from 'esbuild';
import {readFileSync, writeFileSync} from 'node:fs';

const here = (p) => new URL(p, import.meta.url);
const app = await build({entryPoints: [here('app.js').pathname], bundle: true, format: 'esm', minify: true, write: false, target: 'es2022'});
const js = app.outputFiles[0].text.replace(/<\/script/gi, '<\\/script');
const fill = {
  __SCENE__: readFileSync(here('assets/scene.json'), 'utf8').trim(),
  __MESH__: readFileSync(here('assets/mesh.b64'), 'utf8').trim(),
  __APP__: js,
};
let html = readFileSync(here('shell.html'), 'utf8');
for (const [k, v] of Object.entries(fill)) html = html.replace(k, () => v); // function: no $-patterns
writeFileSync(here('../base_console.html'), html);
console.log(`base_console.html: ${(html.length / 1e6).toFixed(2)} MB`);
