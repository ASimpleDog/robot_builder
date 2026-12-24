// Take the pictures of the homepage from the built site: the poster of the small builder, the row of robots, and the
// card that link previews show (og:image).
//
//   uv run python tools/build_site.py --skip-docs
//   python3 -m http.server 8000 -d site/build
//   node tools/site_pictures.cjs http://127.0.0.1:8000 site/img
//
// A third argument takes only some of them: hero, lineup, og, or several with commas between.
// The script needs Node.js with the "playwright" package and its Chromium. Build the site again afterwards, so that
// site/build has the new pictures.
const { chromium } = require('playwright');
const fs = require('fs');
const path = require('path');

(async () => {
  const [base = 'http://127.0.0.1:8000', out = 'site/img', only = 'hero,lineup,og'] = process.argv.slice(2);
  const wanted = only.split(',');
  // software rendering draws the same picture on a machine without a GPU
  const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });

  // the poster: the stage of the homepage at the first design, without the title block over it
  let page;
  if (wanted.includes('hero')) {
    page = await browser.newPage({ viewport: { width: 1600, height: 1056 }, reducedMotion: 'reduce' });
    await page.goto(`${base}/index.html`);
    await page.waitForSelector('#hero.live');
    await page.addStyleTag({ content: '.sheet, .caption, .drive { visibility: hidden; }' });
    await page.waitForTimeout(1500);
    await page.locator('#stage').screenshot({ path: path.join(out, 'hero.jpg'), type: 'jpeg', quality: 88 });
    await page.close();
  }

  // the row of robots in both languages: the scene of the homepage itself, which this picture stands in for until
  // the scene has loaded
  for (const lang of wanted.includes('lineup') ? ['en', 'zh'] : []) {
    page = await browser.newPage({ viewport: { width: 1440, height: 1000 }, deviceScaleFactor: 2, locale: lang === 'en' ? 'en-US' : 'zh-CN' });
    await page.goto(`${base}/${lang === 'en' ? '' : 'zh/'}index.html`);
    await page.locator('#lineup').scrollIntoViewIfNeeded();
    await page.waitForSelector('#lineup.live');
    await page.waitForTimeout(4000);
    const box = await page.locator('#lineup-scene').boundingBox();
    const clip = { x: box.x + 1, y: box.y + 1, width: box.width - 2, height: box.height - 2 };   // without the frame's border
    await page.screenshot({ path: path.join(out, `lineup-${lang}.jpg`), type: 'jpeg', quality: 86, clip });
    await page.close();
  }

  // the card for link previews, 1200 x 630, in both languages: site/og.html with the texts of site/home.json,
  // opened under the address of the built site so that it can load the viewer, the style and the robot from there
  const site = path.join(__dirname, '..', 'site');
  const texts = JSON.parse(fs.readFileSync(path.join(site, 'home.json'), 'utf8')).texts;
  const card = fs.readFileSync(path.join(site, 'og.html'), 'utf8');
  const escape = (text) => text.replace(/[&<>"]/g, (c) => `&#${c.charCodeAt(0)};`);
  for (const lang of wanted.includes('og') ? ['en', 'zh'] : []) {
    page = await browser.newPage({ viewport: { width: 1200, height: 630 }, locale: lang === 'en' ? 'en-US' : 'zh-CN' });
    const body = card.replace(/\{\{(\w+)\}\}/g, (_, key) => (key === 'lang' ? (lang === 'en' ? 'en' : 'zh-CN') : escape(texts[key][lang])));
    await page.route('**/og-card.html', (route) => route.fulfill({ contentType: 'text/html; charset=utf-8', body }));
    await page.goto(`${base}/og-card.html`);
    await page.waitForSelector('html.ready');
    await page.waitForTimeout(1500);
    await page.screenshot({ path: path.join(out, `og-${lang}.jpg`), type: 'jpeg', quality: 90 });
    await page.close();
  }
  await browser.close();
})();
