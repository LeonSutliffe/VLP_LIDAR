// PNG exports of vlp_logo.svg and vlp_icon.svg, rendered in Chromium.
//   npm i playwright && npx playwright install chromium   (once)
//   node make_png.js && python make_ico.py
const { chromium } = require('playwright');
const fs = require('fs'), path = require('path');
const here = __dirname, out = path.join(here, 'export');
fs.mkdirSync(out, { recursive: true });
(async () => {
  const b = await chromium.launch();
  const p = await b.newPage();
  const shoot = async (svgFile, w, h, file) => {
    const svg = fs.readFileSync(path.join(here, svgFile), 'utf8')
      .replace('<svg ', `<svg width="${w}" height="${h}" `);
    await p.setViewportSize({ width: w, height: h });
    await p.setContent(`<html><body style="margin:0;background:transparent">${svg}</body></html>`);
    await p.locator('svg').screenshot({ path: path.join(out, file), omitBackground: true });
  };
  const [, , lw, lh] = fs.readFileSync(path.join(here, 'vlp_logo.svg'), 'utf8').match(/viewBox="([^"]+)"/)[1].split(' ').map(Number);
  for (const w of [512, 1000, 2000]) await shoot('vlp_logo.svg', w, Math.round(w * lh / lw), `vlp_logo_${w}.png`);
  for (const s of [16, 24, 32, 48, 64, 128, 256, 512]) await shoot('vlp_icon.svg', s, s, `vlp_icon_${s}.png`);
  await b.close();
})();
