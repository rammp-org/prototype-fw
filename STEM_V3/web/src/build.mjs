// Bundle the console into ONE self-contained page, ../stem_console.html (no CDN,
// works from file:// and offline): the console (shell.html, its own inline
// script), the 3D view (app3d.js + three.js) and the CAD meshes / scene.
//   npm install && npm run build
// Same layout as base_linkage/web/src, so the two consoles can merge later.
import {build} from 'esbuild';
import {readFileSync, writeFileSync} from 'node:fs';

const here = (p) => new URL(p, import.meta.url);
const app = await build({entryPoints: [here('app3d.js').pathname], bundle: true, format: 'esm', minify: true, write: false, target: 'es2022'});
const js = app.outputFiles[0].text.replace(/<\/script/gi, '<\\/script');
const fill = {
  __SCENE__: readFileSync(here('assets/scene.json'), 'utf8').trim(),
  __MESH__: readFileSync(here('assets/mesh.gz.b64'), 'utf8').trim(),
  __APP__: js,
};
let html = readFileSync(here('shell.html'), 'utf8');
for (const [k, v] of Object.entries(fill)) {
  if (!html.includes(k)) throw new Error(`shell.html has no ${k} placeholder`);
  html = html.replace(k, () => v); // function: no $-patterns
}
writeFileSync(here('../stem_console.html'), html);
console.log(`stem_console.html: ${(html.length / 1e6).toFixed(2)} MB`);
