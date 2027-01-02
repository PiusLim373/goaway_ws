import express from 'express'
import cors from 'cors'
import path from 'path'
import fs from 'fs'
import os from 'os'
import https from 'https'
import archiver from 'archiver'
import crypto from 'crypto'
import multer from 'multer'
import { fileURLToPath } from 'url'
import { assistantRouter } from './server/assistant.js'

const PORT = process.env.PORT || 3001
const isProd = process.env.NODE_ENV === 'production'
// Optional: serve https (browsers block ws:// from an https page, see services/rosbridge.js)
const TLS_CERT = process.env.GOAWAY_TLS_CERT
const TLS_KEY = process.env.GOAWAY_TLS_KEY

const __dirname = path.dirname(fileURLToPath(import.meta.url))

const app = express()

// Vite's dev server proxies /api to this process from a different origin,
// so CORS is only needed in dev. In prod this same process serves the UI
// too, making everything same-origin.
if (!isProd) {
  app.use(cors({ origin: 'http://localhost:5173' }))
}

// The camera node (goaway_ws), loopback only
const CAMERA_URL = process.env.GOAWAY_CAMERA_URL || 'http://127.0.0.1:8091'

// The chat. Before express.json(): a conversation with pictures is over its size limit.
app.use('/api/assistant', assistantRouter({
  dir: process.env.GOAWAY_LLM_DIR || path.join(__dirname, '..', 'goaway_llm'),
  profile: process.env.GOAWAY_SKILLS || 'robot',
  cameraUrl: CAMERA_URL,
  timeZone: process.env.GOAWAY_TZ || undefined,
  warm: true,
  llm: {
    url: process.env.GOAWAY_LLM_URL || 'http://127.0.0.1:11434',
    model: process.env.GOAWAY_LLM_MODEL || 'qwen3.8:27b',
    think: process.env.GOAWAY_LLM_THINK || 'low',
    context: Number(process.env.GOAWAY_LLM_CONTEXT || 32768),
  },
}))

app.use(express.json())

// The header's api ping (hooks/usePing.js)
app.get('/api/health', (_req, res) => {
  res.json({ status: 'ok', timestamp: Date.now() })
})

// System reboot: thin proxy to reboot_manager.py on the host (app/goaway_ws), which can run
// supervisorctl and docker; this container can't. The manager binds loopback only, reachable
// here through host networking, so the sudo path stays off the network.
const REBOOT_MANAGER_URL = process.env.GOAWAY_REBOOT_URL || 'http://127.0.0.1:5055'
const REBOOT_TARGETS = new Set(['rosbridge', 'fastlio', 'goaway_ws'])

// Upstream status codes pass straight through: 409 (a reboot is already running) reads
// differently from a failure.
async function proxyToRebootManager(res, urlPath, init) {
  try {
    const upstream = await fetch(`${REBOOT_MANAGER_URL}${urlPath}`, init)
    res.status(upstream.status).json(await upstream.json())
  } catch (err) {
    // The manager is its own supervisor program and may be stopped or not deployed yet.
    console.error(`[ui_backend] reboot manager ${urlPath} failed:`, err.message)
    res.status(503).json({ error: 'reboot manager unreachable' })
  }
}

app.get('/api/system/status', (_req, res) =>
  proxyToRebootManager(res, '/status'))

app.post('/api/system/reboot/:target', (req, res) => {
  // Allowlisted here too, so an unknown target never reaches the host service.
  const { target } = req.params
  if (!REBOOT_TARGETS.has(target)) {
    return res.status(400).json({ error: `unknown reboot target: ${target}` })
  }
  proxyToRebootManager(res, `/reboot/${target}`, { method: 'POST' })
})

// Live camera pictures for the C2: from the camera node, which binds loopback only and works only
// while someone asks. The first picture can take over 2 s.
app.get('/camera/:file', async (req, res) => {
  const { file } = req.params
  if (!/^[A-Za-z0-9_]{1,64}\.jpg$/.test(file)) return res.status(404).json({ error: 'no such camera' })
  try {
    const upstream = await fetch(`${CAMERA_URL}/${file}`, { signal: AbortSignal.timeout(3000) })
    const body = Buffer.from(await upstream.arrayBuffer())
    res.status(upstream.status)
      .set({ 'Content-Type': upstream.headers.get('content-type'), 'Cache-Control': 'no-store' })
      .send(body)
  } catch {
    // Not logged: the C2 asks again every second
    res.status(503).json({ error: 'the camera node is not running' })
  }
})

// ---------------------------------------------------------------------------
// 2D maps, /api/maps2d (the C2 reads the same routes and store). Keyed by map_id (a uuid);
// the display name lives in the yaml, and names may repeat. Same layout as
// map_manager/map_store.py:
//
//   <MAPS_DIR>/png/<map_id>.png + .yaml   local maps: map_server / AMCL / C2; the editor writes here
//   <MAPS_DIR>/slam/<map_id>.*            mapping_manager's untouched copy + slam_toolbox pose graph
//   <MAPS_DIR>/c2/<map_id>.png + .yaml    maps synced from the C2: read-only here

const MAPS_DIR = process.env.GOAWAY_MAPS_DIR || path.join(os.homedir(), '.htxgrrt', 'maps')
const PNG_DIR = path.join(MAPS_DIR, 'png')
const SLAM_DIR = path.join(MAPS_DIR, 'slam')
const C2_DIR = path.join(MAPS_DIR, 'c2')
// Not created here: an unmounted store (goaway_ui compose) must not look like an empty one.
console.log(`[ui_backend] map store ${MAPS_DIR}`
  + (fs.existsSync(MAPS_DIR) ? '' : ' NOT FOUND: mount it (goaway_ui-compose.yaml)'))

// A map_id is the only thing ever used as a file name: this regex is the path-traversal defence.
const MAP_ID_RE = /^[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}$/
// Display names (same rule as mapping_manager)
const MAP_NAME_RE = /^[A-Za-z0-9_]+$/
const SLAM_EXTS = ['png', 'yaml', 'posegraph', 'data']

// map_server: occ = (255 - pixel) / 255, so 0 -> occupied, 205 -> unknown, 255 -> free.
// free_thresh 0.15 rather than 0.196 so 205 is not a float-rounding call.
const MAP_FREE_THRESH = 0.15
const MAP_OCCUPIED_THRESH = 0.65

const mapsUpload = multer({
  storage: multer.memoryStorage(),
  limits: { fileSize: 256 * 1024 * 1024 },
})

const nowIso = () => new Date().toISOString().replace(/\.\d{3}Z$/, 'Z')

// Flat `key: value` + `origin: [x, y, yaw]` + # comments: all a map yaml holds.
function parseMapYaml(text) {
  const out = {}
  for (const rawLine of text.split('\n')) {
    const line = rawLine.replace(/\s+#.*$/, '').trim()
    if (!line || line.startsWith('#') || line.startsWith('-')) continue
    const sep = line.indexOf(':')
    if (sep < 0) continue
    const key = line.slice(0, sep).trim()
    let value = line.slice(sep + 1).trim()
    if (!key) continue
    if (value.startsWith('[') && value.endsWith(']')) {
      out[key] = value.slice(1, -1).split(',').map((v) => Number(v.trim()))
      continue
    }
    if ((value.startsWith('"') && value.endsWith('"')) ||
        (value.startsWith("'") && value.endsWith("'"))) {
      out[key] = value.slice(1, -1)
      continue
    }
    out[key] = value !== '' && !Number.isNaN(Number(value)) ? Number(value) : value
  }
  return out
}

// Same text as map_store.map_yaml_text: `image` always names <map_id>.png; name quoted.
function writeMapYaml({ mapId, name, createdAt, resolution, origin }) {
  const [ox, oy, oyaw] = origin
  return [
    `image: ${mapId}.png`,
    'mode: trinary',
    `resolution: ${resolution}`,
    `origin: [${ox}, ${oy}, ${oyaw}]`,
    'negate: 0',
    `occupied_thresh: ${MAP_OCCUPIED_THRESH}`,
    `free_thresh: ${MAP_FREE_THRESH}`,
    `map_id: ${mapId}`,
    `name: '${name}'`,
    `created_at: '${createdAt}'`,
  ].join('\n') + '\n'
}

// tmp + rename, so map_server never reads half a file.
function writeAtomic(file, data) {
  fs.writeFileSync(`${file}.tmp`, data)
  fs.renameSync(`${file}.tmp`, file)
}

// Width / height from the PNG's IHDR (big-endian at 16 / 20), without decoding it.
function readPngSize(filePath) {
  let fd
  try {
    fd = fs.openSync(filePath, 'r')
    const header = Buffer.alloc(24)
    if (fs.readSync(fd, header, 0, 24, 0) < 24) return null
    if (header.toString('ascii', 1, 4) !== 'PNG') return null
    return { width: header.readUInt32BE(16), height: header.readUInt32BE(20) }
  } catch {
    return null
  } finally {
    if (fd !== undefined) fs.closeSync(fd)
  }
}

// { dir, source } holding the map, or null. c2/ first: its ids come from the C2.
function locateMap(mapId) {
  if (!MAP_ID_RE.test(mapId)) return null
  for (const [dir, source] of [[C2_DIR, 'c2'], [PNG_DIR, 'local']]) {
    if (fs.existsSync(path.join(dir, `${mapId}.png`)) && fs.existsSync(path.join(dir, `${mapId}.yaml`))) {
      return { dir, source }
    }
  }
  return null
}

const localPng = (mapId) => path.join(PNG_DIR, `${mapId}.png`)
const localYaml = (mapId) => path.join(PNG_DIR, `${mapId}.yaml`)

// A map is the pair: half of one is not listed (map_server can't load it).
function readMap2d(mapId) {
  const loc = locateMap(mapId)
  if (!loc) return null
  const pngPath = path.join(loc.dir, `${mapId}.png`)
  let meta
  try {
    meta = parseMapYaml(fs.readFileSync(path.join(loc.dir, `${mapId}.yaml`), 'utf-8'))
  } catch {
    return null
  }
  const size = readPngSize(pngPath)
  const stat = fs.statSync(pngPath)
  return {
    map_id: mapId,
    name: typeof meta.name === 'string' || typeof meta.name === 'number' ? String(meta.name) : '',
    source: loc.source,
    created_at: typeof meta.created_at === 'string' ? meta.created_at : null,
    pngBytes: stat.size,
    mtime: stat.mtime.toISOString(),
    width: size?.width ?? null,
    height: size?.height ?? null,
    resolution: typeof meta.resolution === 'number' ? meta.resolution : null,
    origin: Array.isArray(meta.origin) ? meta.origin : null,
    // slam_toolbox's pose graph is there (mapped on this robot, not uploaded / Save As)
    slam: loc.source === 'local' && fs.existsSync(path.join(SLAM_DIR, `${mapId}.posegraph`)),
  }
}

function listIds(dir) {
  if (!fs.existsSync(dir)) return []
  return fs.readdirSync(dir)
    .filter((f) => f.endsWith('.png'))
    .map((f) => f.replace(/\.png$/, ''))
    .filter((id) => MAP_ID_RE.test(id))
}

function checkMeta(meta) {
  return typeof meta?.resolution === 'number' && Array.isArray(meta.origin) && meta.origin.length >= 2
}

function writeLocalMap(mapId, name, createdAt, pngBuffer, meta) {
  fs.mkdirSync(PNG_DIR, { recursive: true })
  writeAtomic(localPng(mapId), pngBuffer)
  writeAtomic(localYaml(mapId), writeMapYaml({
    mapId, name, createdAt,
    resolution: meta.resolution,
    origin: [meta.origin[0], meta.origin[1], meta.origin[2] ?? 0],
  }))
}

app.use('/api/maps2d', cors({
  exposedHeaders: ['Content-Range', 'Content-Length', 'Accept-Ranges'],
}))

app.use('/api/maps2d', (_req, res, next) => {
  if (fs.existsSync(MAPS_DIR)) return next()
  res.status(503).json({ error: `map store ${MAPS_DIR} not found (not mounted?)` })
})

// Every map: c2/ then local, each newest first (name, then created_at).
app.get('/api/maps2d', (_req, res) => {
  const seen = new Set()
  const out = []
  for (const dir of [C2_DIR, PNG_DIR]) {
    const entries = listIds(dir).filter((id) => !seen.has(id)).map(readMap2d).filter(Boolean)
    entries.forEach((e) => seen.add(e.map_id))
    entries.sort((a, b) => b.name.localeCompare(a.name) || (b.created_at ?? '').localeCompare(a.created_at ?? ''))
    out.push(...entries)
  }
  res.json(out)
})

app.get('/api/maps2d/:id/image', (req, res) => {
  const { id } = req.params
  if (!MAP_ID_RE.test(id)) return res.status(400).end()
  const loc = locateMap(id)
  if (!loc) return res.status(404).json({ error: 'map not found', map_id: id })
  // Inline (no Content-Disposition): the editor loads it into an <img>. Never cached: it is
  // rewritten in place by the editor.
  res.set('Cache-Control', 'no-store')
  res.sendFile(`${id}.png`, { root: loc.dir })
})

app.get('/api/maps2d/:id/meta', (req, res) => {
  const { id } = req.params
  if (!MAP_ID_RE.test(id)) return res.status(400).end()
  const entry = readMap2d(id)
  if (!entry) return res.status(404).json({ error: 'map not found', map_id: id })
  res.json(entry)
})

// Zipped pair, files named by map_id (the identity travels with it).
app.get('/api/maps2d/:id/download', (req, res) => {
  const { id } = req.params
  if (!MAP_ID_RE.test(id)) return res.status(400).end()
  const entry = readMap2d(id)
  if (!entry) return res.status(404).json({ error: 'map not found', map_id: id })
  const loc = locateMap(id)

  res.set('Content-Disposition', `attachment; filename="${entry.name || 'map'}_${id.slice(0, 8)}.zip"`)
  res.set('Content-Type', 'application/zip')
  const archive = archiver('zip')
  archive.on('warning', (err) => console.warn('[ui_backend] archiver warning:', err))
  archive.on('error', (err) => {
    console.error('[ui_backend] map2d zip failed:', err.message)
    res.end()
  })
  archive.pipe(res)
  archive.file(path.join(loc.dir, `${id}.png`), { name: `${id}.png` })
  archive.file(path.join(loc.dir, `${id}.yaml`), { name: `${id}.yaml` })
  archive.finalize()
})

// Upload a png + yaml pair (same base name) into png/. Keeps the yaml's map_id when it has a
// valid one (same id = same map, so it replaces it); a new one otherwise. The name comes from
// the yaml, else the file name. The yaml is rewritten in our format.
app.post('/api/maps2d', mapsUpload.fields([{ name: 'png', maxCount: 1 }, { name: 'yaml', maxCount: 1 }]),
  (req, res) => {
    const png = req.files?.png?.[0]
    const yaml = req.files?.yaml?.[0]
    if (!png || !yaml) {
      return res.status(400).json({ error: 'both a .png and a .yaml file are required' })
    }
    const pngBase = png.originalname.replace(/\.png$/i, '')
    const yamlBase = yaml.originalname.replace(/\.ya?ml$/i, '')
    if (pngBase !== yamlBase) {
      return res.status(400).json({
        error: `filenames must match: got ${png.originalname} and ${yaml.originalname}`,
      })
    }
    if (png.buffer.toString('ascii', 1, 4) !== 'PNG') {
      return res.status(400).json({ error: `${png.originalname} is not a PNG` })
    }
    // Checked before writing: without these the map loads at the wrong scale / place.
    const meta = parseMapYaml(yaml.buffer.toString('utf-8'))
    if (!checkMeta(meta)) {
      return res.status(400).json({ error: 'yaml must contain a numeric resolution and an origin [x, y, yaw]' })
    }
    const yamlName = meta.name !== undefined ? String(meta.name) : ''
    const name = MAP_NAME_RE.test(yamlName) ? yamlName : pngBase
    if (!MAP_NAME_RE.test(name)) {
      return res.status(400).json({ error: 'map name must match [A-Za-z0-9_]+ (rename the files or set name: in the yaml)' })
    }
    const yamlId = typeof meta.map_id === 'string' ? meta.map_id : ''
    if (yamlId && locateMap(yamlId)?.source === 'c2') {
      return res.status(409).json({ error: `map ${yamlId} is a C2 map (read-only)` })
    }
    const mapId = MAP_ID_RE.test(yamlId) ? yamlId : crypto.randomUUID()
    const overwritten = fs.existsSync(localPng(mapId))
    const createdAt = typeof meta.created_at === 'string' ? meta.created_at : nowIso()
    writeLocalMap(mapId, name, createdAt, png.buffer, meta)
    res.json({ map_id: mapId, name, overwritten })
  })

// Save from the editor: the PNG blob + meta { resolution, origin }. Same map_id (a local map).
app.post('/api/maps2d/:id', mapsUpload.single('png'), (req, res) => {
  const { id } = req.params
  if (!MAP_ID_RE.test(id)) return res.status(400).json({ error: 'not a map_id' })
  if (!req.file) return res.status(400).json({ error: 'no png uploaded' })
  const entry = readMap2d(id)
  if (!entry) return res.status(404).json({ error: 'map not found', map_id: id })
  if (entry.source !== 'local') {
    return res.status(403).json({ error: 'C2 maps are read-only: use Save as' })
  }
  let meta
  try {
    meta = JSON.parse(req.body?.meta ?? '')
  } catch {
    return res.status(400).json({ error: 'meta must be a JSON object' })
  }
  if (!checkMeta(meta)) {
    return res.status(400).json({ error: 'meta needs a numeric resolution and an origin array' })
  }
  writeLocalMap(id, entry.name, entry.created_at ?? nowIso(), req.file.buffer, meta)
  res.json({ map_id: id, name: entry.name, overwritten: true })
})

// Save as from the editor: a new map_id under body.name (names may repeat).
app.post('/api/maps2d/:id/save_as', mapsUpload.single('png'), (req, res) => {
  const name = String(req.body?.name ?? '')
  if (!MAP_NAME_RE.test(name)) {
    return res.status(400).json({ error: 'map name must match [A-Za-z0-9_]+' })
  }
  if (!req.file) return res.status(400).json({ error: 'no png uploaded' })
  let meta
  try {
    meta = JSON.parse(req.body?.meta ?? '')
  } catch {
    return res.status(400).json({ error: 'meta must be a JSON object' })
  }
  if (!checkMeta(meta)) {
    return res.status(400).json({ error: 'meta needs a numeric resolution and an origin array' })
  }
  const mapId = crypto.randomUUID()
  writeLocalMap(mapId, name, nowIso(), req.file.buffer, meta)
  res.json({ map_id: mapId, name, overwritten: false })
})

// Local maps only. Also removes slam/<map_id>.* (the pose graph has nothing to come back to).
app.delete('/api/maps2d/:id', (req, res) => {
  const { id } = req.params
  if (!MAP_ID_RE.test(id)) return res.status(400).end()
  if (locateMap(id)?.source === 'c2' && !fs.existsSync(localYaml(id))) {
    return res.status(403).json({ error: 'C2 maps are read-only' })
  }
  if (!fs.existsSync(localPng(id)) && !fs.existsSync(localYaml(id))) {
    return res.status(404).json({ error: 'map not found', map_id: id })
  }
  // force: a half pair (not listed) can still be cleaned up
  fs.rmSync(localPng(id), { force: true })
  fs.rmSync(localYaml(id), { force: true })
  for (const ext of SLAM_EXTS) fs.rmSync(path.join(SLAM_DIR, `${id}.${ext}`), { force: true })
  res.json({ map_id: id, deleted: true })
})

if (isProd) {
  // extensions: /navplan_tester serves navplan_tester.html (the second Vite entry)
  app.use(express.static(path.join(__dirname, 'dist'), { extensions: ['html'] }))
}

if (TLS_CERT && TLS_KEY) {
  https.createServer({
    cert: fs.readFileSync(TLS_CERT),
    key: fs.readFileSync(TLS_KEY),
  }, app).listen(PORT, () => {
    console.log(`[ui_backend] https listening on ${PORT}`)
  })
} else {
  app.listen(PORT, () => {
    console.log(`[ui_backend] listening on http://localhost:${PORT}`)
  })
}
