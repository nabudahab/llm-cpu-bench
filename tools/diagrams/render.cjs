// Render diagrams to PNG to look at them: node render.cjs OUTPUT_FOLDER FILE.svg...
// Needs playwright-core and Google Chrome; PLAYWRIGHT names the module's folder if Node does not find it.
const { chromium } = require(process.env.PLAYWRIGHT || 'playwright-core')
const path = require('path')

;(async () => {
  const [folder, ...files] = process.argv.slice(2)
  const browser = await chromium.launch({ executablePath: process.env.CHROME || '/usr/bin/google-chrome' })
  for (const file of files) {
    const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
    await page.goto('file://' + path.resolve(file))
    const height = await page.evaluate(() => document.documentElement.viewBox.baseVal.height)
    await page.setViewportSize({ width: 1600, height })
    await page.screenshot({ path: path.join(folder, path.basename(file, '.svg') + '.png') })
    await page.close()
  }
  await browser.close()
})()
