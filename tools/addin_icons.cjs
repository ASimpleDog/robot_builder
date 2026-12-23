// Draws the PNG icons of the Fusion add-in from the icon.svg next to them.
//   node tools/addin_icons.cjs
// Fusion takes 16, 32 and 64 pixel icons, and the first two also at twice the size for dense screens.
const fs = require("fs");
const path = require("path");
const { chromium } = require("playwright");

const ROOT = path.join(__dirname, "..", "src", "robot_bones", "fusion", "templates", "addin_icons");
const SIZES = { "16x16.png": 16, "16x16@2x.png": 32, "32x32.png": 32, "32x32@2x.png": 64, "64x64.png": 64 };

(async () => {
  const browser = await chromium.launch();
  for (const name of fs.readdirSync(ROOT)) {
    const svg = path.join(ROOT, name, "icon.svg");
    if (!fs.existsSync(svg)) continue;
    for (const [file, size] of Object.entries(SIZES)) {
      const page = await browser.newPage({ viewport: { width: size, height: size } });
      const data = fs.readFileSync(svg, "utf8").replace("<svg ", `<svg width="${size}" height="${size}" `);
      await page.setContent(`<body style="margin:0;background:transparent">${data}</body>`);
      await page.screenshot({ path: path.join(ROOT, name, file), omitBackground: true });
      await page.close();
    }
    console.log(name);
  }
  await browser.close();
})();
