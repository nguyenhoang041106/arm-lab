// Packs the app into one HTML file that opens without a server: npm run build
import { build } from 'esbuild';
import { mkdir, readFile, writeFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';

const root = (path) => fileURLToPath(new URL(`../${path}`, import.meta.url));

const { outputFiles } = await build({
  entryPoints: [root('src/ui/app.js')],
  bundle: true,
  format: 'esm',
  minify: true,
  write: false,
  alias: { three: root('vendor/three/three.module.min.js') },
  legalComments: 'inline',
});
const script = outputFiles[0].text.replace(/<\/script/gi, '<\\/script');
const css = await readFile(root('src/ui/style.css'), 'utf8');
const licence = await readFile(root('vendor/three/LICENSE'), 'utf8');
let html = await readFile(root('index.html'), 'utf8');

const swap = (pattern, text) => {
  if (!pattern.test(html)) throw new Error(`index.html no longer matches ${pattern}`);
  html = html.replace(pattern, () => text); // a function, so `$` in the code stays literal
};
swap(/ *<link rel="stylesheet"[^>]*>\n/, `<style>\n${css}</style>\n`);
swap(/ *<script type="importmap">.*<\/script>\n/, '');
swap(/ *<script type="module" src="src\/ui\/app.js"><\/script>\n/,
  `<!-- Includes Three.js.\n${licence}-->\n<script type="module">\n${script}</script>\n`);

await mkdir(root('dist'), { recursive: true });
await writeFile(root('dist/arm-lab.html'), html);
console.log(`dist/arm-lab.html, ${(html.length / 1024).toFixed(0)} KB`);
