// The robots of the library on the homepage, at one scale, as a 3D scene to look around in.
// The scenes are the ones the builder shows (builder/data), laid out as in its Lineup view. They are fetched when
// the reader comes near the section; until then, and without WebGL, the picture of the same scene stays.
import { Viewer } from './builder/viewer.js';

const figure = document.getElementById('lineup'), frame = document.getElementById('lineup-scene');
const zh = document.documentElement.lang.startsWith('zh');

async function start() {
  const at = new URL(figure.dataset.src, location.href);
  const get = async (file) => { const r = await fetch(new URL(file, at)); if (!r.ok) throw new Error(`${r.status} for ${file}`); return r.json(); };
  const { robots } = await get('robots.json');
  const scenes = await Promise.all(robots.filter((r) => r.kind !== 'demo' && r.lineup !== false).map((r) => get(`scene_${r.name}.json`)));

  const viewer = new Viewer(frame);
  viewer.controls.enableZoom = false;       // the wheel scrolls the page
  viewer.controls.enablePan = false;
  viewer.renderer.domElement.style.touchAction = 'pan-y';
  // a name is a link to that robot in the builder
  const esc = (text) => text.replace(/[&<>"]/g, (c) => `&#${c.charCodeAt(0)};`);
  viewer.lineup(scenes, (sc) => `<a href="${esc(figure.dataset.open)}#${esc(sc.name)}">${esc((zh && sc.zh?.label) || sc.label)}</a>`);
  // From high enough for the names of the back row to lie between the rows. A narrow frame is square: the view is
  // from higher still, and leaves room for the ruler at the side.
  const narrow = frame.clientWidth < 520;
  viewer.fit({ dir: [1, -0.2, narrow ? 1.2 : 0.85], immediate: true, pad: narrow ? 1.1 : 1.0, lift: 0.04 });
  figure.classList.add('live');
}

new IntersectionObserver((entries, seen) => {
  if (!entries.some((e) => e.isIntersecting)) return;
  seen.disconnect();
  start().catch((e) => console.error('The scene of the robots did not start:', e));
}, { rootMargin: '500px' }).observe(figure);
