// Take the pictures of the homepage from the built site: the poster of the small builder and the row of robots.
//
//   uv run python tools/build_site.py --skip-docs
//   python3 -m http.server 8000 -d site/build
//   node tools/site_pictures.cjs http://127.0.0.1:8000 site/img
//
// The script needs Node.js with the "playwright" package and its Chromium. Build the site again afterwards, so that
// site/build has the new pictures.
const { chromium } = require('playwright');
const path = require('path');

(async () => {
  const [base = 'http://127.0.0.1:8000', out = 'site/img'] = process.argv.slice(2);
  // software rendering draws the same picture on a machine without a GPU
  const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });

  // the poster: the stage of the homepage at the first design, without the title block over it
  let page = await browser.newPage({ viewport: { width: 1600, height: 1056 }, reducedMotion: 'reduce' });
  await page.goto(`${base}/index.html`);
  await page.waitForSelector('#hero.live');
  await page.addStyleTag({ content: '.sheet, .caption { visibility: hidden; }' });
  await page.waitForTimeout(1500);
  await page.locator('#stage').screenshot({ path: path.join(out, 'hero.jpg'), type: 'jpeg', quality: 88 });
  await page.close();

  // the row of robots, from the Lineup view of the builder, in both languages
  for (const lang of ['en', 'zh']) {
    page = await browser.newPage({ viewport: { width: 1600 + 78 + 35, height: 900 + 48 }, locale: lang === 'en' ? 'en-US' : 'zh-CN' });
    await page.goto(`${base}/builder/index.html?lang=${lang}#lineup`);
    await page.waitForSelector('.tag');
    // the first slider of the Lineup panel goes from the parametric shapes (0) to the vendor skins (1)
    await page.locator('#panel input[type="range"]').first().evaluate((el) => { el.value = 0; el.dispatchEvent(new Event('input', { bubbles: true })); });
    await page.click('#panel-fold');
    // look from higher up, so that the name under a robot of the back row is clear of the front row
    const box = await page.locator('#view canvas').first().boundingBox();
    await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2);
    await page.mouse.down();
    await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2 + 36, { steps: 6 });
    await page.mouse.up();
    await page.addStyleTag({ content: '.titleblock, .legend, .simbtn, .pip, .banner, .tourbar, .toast { display: none !important; }' });
    await page.waitForTimeout(4000);
    await page.locator('#view').screenshot({ path: path.join(out, `lineup-${lang}.jpg`), type: 'jpeg', quality: 88 });
    await page.close();
  }
  await browser.close();
})();
