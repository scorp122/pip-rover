// End-to-end test of the phone web app in a real browser engine, without
// installing anything: starts the Edge that ships with Windows in headless
// mode (throw-away profile inside this folder, never the user's profile),
// drives the page through the DevTools protocol and checks what the page
// asked the (mock) robot to do.
//
//   python tools/webmock/mock_robot.py 8765      (in another terminal)
//   node tools/webmock/cdp_test.mjs [screenshot-dir]
import { spawn } from 'node:child_process'
import { mkdirSync, rmSync, writeFileSync, existsSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'

const here = dirname(fileURLToPath(import.meta.url))
const shots = process.argv[2] || here
const BASE = 'http://localhost:8765'
const PORT = 9333
const profile = join(here, '.edge-test-profile')
const candidates = [
  'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe',
  'C:\\Program Files\\Microsoft\\Edge\\Application\\msedge.exe',
]
const exe = candidates.find(existsSync)
if (!exe) { console.log(JSON.stringify({ error: 'Edge not found' })); process.exit(2) }

rmSync(profile, { recursive: true, force: true })
mkdirSync(profile, { recursive: true })
const edge = spawn(exe, ['--headless=new', `--remote-debugging-port=${PORT}`, `--user-data-dir=${profile}`,
  '--no-first-run', '--no-default-browser-check', '--disable-extensions', '--disable-sync',
  '--window-size=390,844', 'about:blank'], { stdio: 'ignore' })

const sleep = ms => new Promise(r => setTimeout(r, ms))
const steps = []
const ok = (name, pass, detail = '') => steps.push({ name, pass: !!pass, detail: String(detail).slice(0, 200) })
let ws, id = 0
const pending = new Map()
const cdp = (method, params = {}) => new Promise((res, rej) => {
  const i = ++id
  pending.set(i, { res, rej })
  ws.send(JSON.stringify({ id: i, method, params }))
})
const js = async expr => {
  const r = await cdp('Runtime.evaluate', { expression: expr, returnByValue: true, awaitPromise: true })
  if (r.exceptionDetails) throw new Error(r.exceptionDetails.text + ' in ' + expr)
  return r.result.value
}
const waitFor = async (expr, ms = 5000) => {
  const t0 = Date.now()
  while (Date.now() - t0 < ms) { if (await js(expr)) return true; await sleep(100) }
  return false
}
const click = sel => js(`document.querySelector(${JSON.stringify(sel)}).click()`)
const api = async p => (await fetch(BASE + p)).json()
const shot = async name => {
  const r = await cdp('Page.captureScreenshot', { format: 'png', captureBeyondViewport: true })
  writeFileSync(join(shots, name), Buffer.from(r.data, 'base64'))
}

async function main() {
  let target
  for (let i = 0; i < 50 && !target; i++) {
    try { target = (await (await fetch(`http://127.0.0.1:${PORT}/json`)).json()).find(t => t.type === 'page') } catch { await sleep(200) }
  }
  if (!target) throw new Error('browser did not start')
  ws = new WebSocket(target.webSocketDebuggerUrl)
  const errors = []
  await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej })
  ws.onmessage = ev => {
    const m = JSON.parse(ev.data)
    if (m.id && pending.has(m.id)) { const p = pending.get(m.id); pending.delete(m.id); m.error ? p.rej(new Error(m.error.message)) : p.res(m.result) }
    else if (m.method === 'Runtime.exceptionThrown') errors.push(m.params.exceptionDetails.text + ' ' + (m.params.exceptionDetails.exception?.description || ''))
    else if (m.method === 'Runtime.consoleAPICalled' && m.params.type === 'error') errors.push(m.params.args.map(a => a.value).join(' '))
  }
  await cdp('Runtime.enable')
  await cdp('Page.enable')
  await cdp('Emulation.setDeviceMetricsOverride', { width: 390, height: 844, deviceScaleFactor: 2, mobile: true })
  await cdp('Emulation.setTouchEmulationEnabled', { enabled: true })
  await cdp('Page.navigate', { url: BASE + '/' })

  ok('telemetry renders', await waitFor(`document.querySelectorAll('#tel div').length >= 8`, 8000), await js(`document.getElementById('tel').innerText.replace(/\\n/g,' | ')`))
  ok('starts resting', (await js(`document.getElementById('act').textContent`)).includes('resting'), await js(`document.getElementById('act').textContent`))
  ok('link indicator on', await js(`document.getElementById('link').className`) === 'dot on')

  await click('#arm')
  ok('arm button', await waitFor(`document.getElementById('arm').textContent === 'Motors ON'`), await js(`document.getElementById('arm').textContent`))
  await click('#modes button[data-m="1"]')
  ok('drive mode selected', await waitFor(`document.querySelector('#modes button[data-m="1"]').className === 'sel'`), await js(`document.getElementById('act').textContent`))

  // joystick with real touch events: press the middle, push up and left, hold, let go
  const b = await js(`(function(){var r=document.getElementById('joy').getBoundingClientRect();return {x:r.left+r.width/2,y:r.top+r.height/2}})()`)
  const touch = (type, x, y) => cdp('Input.dispatchTouchEvent', { type, touchPoints: type === 'touchEnd' ? [] : [{ x, y, id: 1 }] })
  await touch('touchStart', b.x, b.y)
  for (let k = 1; k <= 5; k++) await touch('touchMove', b.x - 4 * k, b.y - 11 * k)
  await sleep(800)
  const during = await api('/api/log')
  const s1 = await api('/api/state')
  await shot('webapp_driving.png')
  await touch('touchEnd')
  await sleep(350)
  const after = await api('/api/log')
  const drives = during.filter(p => p.startsWith('/api/drive'))
  const m = (drives[drives.length - 1] || '').match(/v=(-?[\d.]+)&w=(-?[\d.]+)/)
  ok('joystick sends forward + left', m && +m[1] > 0.5 && +m[2] > 0.1 && drives.length >= 4, `${drives.length} drive calls, last ${drives[drives.length - 1]}`)
  ok('robot moves', s1.mps > 0.02, `mps=${s1.mps}`)
  ok('release sends stop', after[after.length - 1] === '/api/drive?v=0&w=0', after[after.length - 1])

  await click('#modes button[data-m="3"]')
  ok('follow: context buttons', await waitFor(`document.querySelectorAll('#ctx button').length === 2`), await js(`document.getElementById('ctx').innerText`))
  await click('#ctx button')
  await sleep(500)
  ok('follow: learn target', (await api('/api/state')).vis.tset === 1)

  await click('#modes button[data-m="4"]')
  ok('places: context buttons', await waitFor(`document.querySelector('#ctx button') && document.querySelector('#ctx button').textContent.includes('Remember')`))
  await click('#ctx button')
  await sleep(500)
  ok('places: mark', (await api('/api/state')).wp.n === 1)

  await js(`(function(){var e=document.getElementById('speed');e.value=35;e.dispatchEvent(new Event('input'));e.dispatchEvent(new Event('change'));
            var a=document.getElementById('assist');a.checked=false;a.dispatchEvent(new Event('change'))})()`)
  await sleep(500)
  const s2 = await api('/api/state')
  ok('settings sent', Math.abs(s2.scale - 0.35) < 0.01 && s2.assist === 0, `scale=${s2.scale} assist=${s2.assist}`)

  await click('#modes button[data-m="2"]')
  await sleep(900)
  await shot('webapp_exploring.png')

  await click('#stop')
  await sleep(700)
  const s3 = await api('/api/state')
  ok('STOP', s3.armed === 0 && s3.mode === 0, `armed=${s3.armed} mode=${s3.mode} say="${await js(`document.getElementById('saytxt').textContent`)}"`)
  ok('no horizontal overflow', (await js(`document.documentElement.scrollWidth - window.innerWidth`)) <= 0)
  ok('no script errors', errors.length === 0, errors.join(' ; '))
  await shot('webapp_stopped.png')
}

let code = 0
try { await main() } catch (e) { ok('test run', false, e.message); code = 1 }
try { ws && ws.close() } catch {}
edge.kill()
await sleep(600)
rmSync(profile, { recursive: true, force: true })
const fail = steps.filter(s => !s.pass).length
console.log(JSON.stringify({ pass: steps.length - fail, fail, steps }, null, 1))
process.exit(fail ? 1 : code)
