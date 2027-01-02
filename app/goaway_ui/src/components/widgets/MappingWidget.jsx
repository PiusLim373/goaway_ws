import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import { useTopicActivity } from '../../hooks/useTopicActivity'
import { startMapping, stopMapping } from '../../services/rosbridge'
import { imageToCells, loadMapImage } from '../../lib/gridCodec'
import { todayPrefix } from '../../lib/dates'
import { DotIcon, DownloadIcon, PencilIcon, PlusIcon, RefreshIcon, TrashIcon, UploadIcon, WarnIcon, XIcon } from '../ui/Icons'
import { MapEditorModal } from '../ui/MapEditorModal'
import { Toast } from '../ui/Toast'
import { WarningModal } from '../ui/WarningModal'

// mapping_manager's state (JSON, latched, 1 Hz): state idle | starting | mapping | saving,
// map_name, map_id, started_at, scans_paused, map_size [w, h] m, last_saved (map_id),
// last_saved_name, message.
const STATUS_TOPIC = '/mapping_manager/status'
// Same rule as mapping_manager: letters, digits, _. Names may repeat: map_id is the key.
const NAME_RE = /^[A-Za-z0-9_]+$/
const MAPS_DIR = '~/.htxgrrt/maps/'
const DUP_NOTE = 'map_id is the unique key, the name is only a label'

const mono = { fontFamily: 'var(--font-mono)' }
const labelStyle = { ...mono, fontSize: 10, color: 'var(--text-dim)', letterSpacing: '0.06em' }
const ellipsis = { whiteSpace: 'nowrap', overflow: 'hidden', textOverflow: 'ellipsis', minWidth: 0 }
const bigBtn = { padding: '6px 14px', fontSize: 12 }

function clock(since) {
  const s = Math.max(0, Math.floor(Date.now() / 1000 - since))
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`
}

function formatBytes(bytes) {
  if (bytes < 1024 * 1024) return `${Math.max(1, Math.round(bytes / 1024))} kB`
  return `${(bytes / (1024 * 1024)).toFixed(1)} MB`
}

// fetch -> JSON, or throw the backend's { error } (e.g. the map store isn't mounted).
async function api(url, init) {
  const r = await fetch(url, init)
  if (r.ok) return r.json()
  const body = await r.json().catch(() => ({}))
  throw new Error(body.error || `HTTP ${r.status}`)
}

const id8 = (mapId) => (mapId ? mapId.slice(0, 8) : '')

// The map_id as small info: first 8 chars, the full id on hover, click to copy.
function MapIdTag({ mapId, onCopied }) {
  if (!mapId) return null
  return (
    <span
      title={`map_id ${mapId} (click to copy)`}
      onClick={(e) => {
        e.stopPropagation()
        navigator.clipboard?.writeText(mapId).then(() => onCopied?.(mapId)).catch(() => {})
      }}
      style={{ ...mono, fontSize: 10, color: 'var(--text-dim)', cursor: 'copy', marginLeft: 6 }}
    >
      {id8(mapId)}
    </span>
  )
}

// The session on top (NEW MAP -> name + START -> mapping +
// EDIT & SAVE), the maps in the system below it, always shown (edit, download, delete,
// upload). blocked: navigation owns the robot (unpaused); mapping_manager refuses then.
export function MappingWidget({ blocked }) {
  const { active, lastMsg } = useTopicActivity(STATUS_TOPIC, 'std_msgs/String', 3000)
  const st = useMemo(() => {
    try { return JSON.parse(lastMsg?.data) } catch { return null }
  }, [lastMsg])
  const [creating, setCreating] = useState(false)  // the name row is open
  const [name, setName] = useState(todayPrefix)
  const [busy, setBusy] = useState(false)
  const [result, setResult] = useState(null)   // { ok, text } of the last start / stop

  const [maps2d, setMaps2d] = useState([])
  const [storeError, setStoreError] = useState(null)
  const [editor, setEditor] = useState(null)   // null | { source }
  const [opening, setOpening] = useState(null) // map_id whose editor is loading
  const [uploadError, setUploadError] = useState(null)
  const [warning, setWarning] = useState(null) // null | { title, body, onConfirm }
  const [toast, setToast] = useState(null)     // null | { message, tone }
  const toastTimerRef = useRef(null)
  const uploadRef = useRef(null)

  const state = active ? st?.state : undefined
  const mapping = state === 'mapping'
  const inSession = mapping || state === 'saving'

  // Ticks the elapsed time while mapping.
  const [, setTick] = useState(0)
  useEffect(() => {
    if (!mapping) return
    const id = setInterval(() => setTick((t) => t + 1), 1000)
    return () => clearInterval(id)
  }, [mapping])

  const showToast = useCallback((message, tone = 'ok') => {
    setToast({ message, tone })
    clearTimeout(toastTimerRef.current)
    toastTimerRef.current = setTimeout(() => setToast(null), 4000)
  }, [])
  useEffect(() => () => clearTimeout(toastTimerRef.current), [])

  const fetchMaps2d = useCallback(() => {
    api('/api/maps2d')
      .then((list) => { setMaps2d(list); setStoreError(null) })
      .catch((err) => setStoreError(err.message))
  }, [])
  useEffect(() => { fetchMaps2d() }, [fetchMaps2d])

  // -- session --------------------------------------------------------------

  const validName = NAME_RE.test(name)
  const nameTaken = maps2d.some((m) => m.name === name)   // allowed, with a warning
  const canStart = active && state === 'idle' && validName && !busy && !blocked
  const localMaps = maps2d.filter((m) => m.source !== 'c2')
  const c2Maps = maps2d.filter((m) => m.source === 'c2')
  const canStop = mapping && !busy

  const openNew = () => {
    setName(todayPrefix())
    setResult(null)
    setCreating(true)
  }

  const start = () => {
    if (!canStart) return
    setBusy(true)
    setResult(null)
    startMapping(name,
      (res) => {
        setBusy(false)
        setResult({ ok: res.success, text: res.message })
        if (res.success) setCreating(false)
      },
      (err) => { setBusy(false); setResult({ ok: false, text: `Error: ${err}` }) })
  }

  // Save first, then edit: the map is on disk before the editor opens, so closing the
  // editor (or the page) keeps the unedited map.
  const stop = () => {
    if (!canStop) return
    const session = st.map_id
    setBusy(true)
    setResult(null)
    stopMapping(
      (res) => {
        setBusy(false)
        setResult({ ok: res.success, text: res.message })
        fetchMaps2d()
        if (session && res.message?.startsWith('saved ')) openEditor(session)
      },
      (err) => { setBusy(false); setResult({ ok: false, text: `Error: ${err}` }) })
  }

  // -- maps -----------------------------------------------------------------

  async function openEditor(mapId) {
    setOpening(mapId)
    try {
      const entry = await api(`/api/maps2d/${mapId}/meta`)
      const img = await loadMapImage(mapId)
      const { cells, width, height } = imageToCells(img)
      setEditor({
        source: {
          cells, width, height,
          resolution: entry.resolution ?? 0.05,
          origin: entry.origin ?? [0, 0, 0],
          mapId,
          name: entry.name || null,
          readOnly: entry.source === 'c2',
        },
      })
    } catch (err) {
      showToast(`Could not open ${id8(mapId)}: ${err.message}`, 'warn')
    } finally {
      setOpening(null)
    }
  }

  // dest.mapId null = Save as (the backend makes a new map_id). Returns { map_id, name }.
  async function saveFromEditor(dest, blob, meta) {
    const form = new FormData()
    form.append('png', blob, 'map.png')
    form.append('meta', JSON.stringify(meta))
    let saved
    if (dest.mapId) {
      saved = await api(`/api/maps2d/${dest.mapId}`, { method: 'POST', body: form })
    } else {
      form.append('name', dest.name)
      const from = editor?.source?.mapId ?? 'new'
      saved = await api(`/api/maps2d/${from}/save_as`, { method: 'POST', body: form })
    }
    fetchMaps2d()
    showToast(`Saved ${saved.name} (${id8(saved.map_id)})`)
    return saved
  }

  function upload(e) {
    const files = Array.from(e.target.files || [])
    e.target.value = ''
    if (files.length === 0) return
    const png = files.find((f) => /\.png$/i.test(f.name))
    const yaml = files.find((f) => /\.ya?ml$/i.test(f.name))
    if (files.length !== 2 || !png || !yaml) {
      setUploadError('Select two files: the .png and its .yaml')
      return
    }
    setUploadError(null)

    const doIt = () => {
      setBusy(true)
      const form = new FormData()
      form.append('png', png)
      form.append('yaml', yaml)
      api('/api/maps2d', { method: 'POST', body: form })
        .then(({ name: saved, map_id: mapId, overwritten }) => {
          showToast(`${overwritten ? 'Replaced' : 'Uploaded'} ${saved} (${id8(mapId)})`)
          fetchMaps2d()
        })
        .catch((err) => setUploadError(`Upload failed: ${err.message}`))
        .finally(() => setBusy(false))
    }

    // Same map_id as a local map = the same map: it is replaced. Same name only: a new map.
    yaml.text().then((text) => {
      const yamlId = text.match(/^map_id:\s*['"]?([0-9a-f-]{36})/m)?.[1]
      const yamlName = text.match(/^name:\s*['"]?([A-Za-z0-9_]+)/m)?.[1]
      const name = yamlName ?? png.name.replace(/\.png$/i, '')
      const same = yamlId && localMaps.find((m) => m.map_id === yamlId)
      if (same) {
        setWarning({
          title: `"${same.name}" (${id8(yamlId)}) will be replaced`,
          body: 'The upload has the same map_id: it overwrites that map\'s .png and .yaml. This cannot be undone.',
          onConfirm: () => { setWarning(null); doIt() },
        })
      } else if (maps2d.some((m) => m.name === name)) {
        setWarning({
          title: `"${name}" is already used by another map`,
          body: `The upload is added as a separate map: ${DUP_NOTE}.`,
          onConfirm: () => { setWarning(null); doIt() },
        })
      } else {
        doIt()
      }
    })
  }

  function remove(entry) {
    setWarning({
      title: `"${entry.name}" (${id8(entry.map_id)}) will be deleted`,
      body: `This permanently removes png/${entry.map_id}.png and .yaml`
        + (entry.slam ? ', and its slam_toolbox pose graph in slam/' : '')
        + '. This cannot be undone.',
      onConfirm: () => {
        setWarning(null)
        setBusy(true)
        api(`/api/maps2d/${entry.map_id}`, { method: 'DELETE' })
          .then(() => { showToast(`Deleted ${entry.name}`); fetchMaps2d() })
          .catch((err) => showToast(`Delete failed: ${err.message}`, 'warn'))
          .finally(() => setBusy(false))
      },
    })
  }

  // -- render ---------------------------------------------------------------

  let line, LineIcon = null, color = 'var(--text-dim)'
  if (!active) {
    line = 'mapping_manager not running'
    LineIcon = WarnIcon
    color = '#EF4444'
  } else if (state === 'starting') {
    line = 'Starting slam_toolbox…'
    LineIcon = RefreshIcon
    color = 'var(--accent-blue)'
  } else if (mapping) {
    line = st.map_size ? `map ${st.map_size[0]} × ${st.map_size[1]} m · ` : ''
    line += "walk slowly, don't spin on the spot"
  } else if (state === 'saving') {
    line = 'Saving the map…'
    LineIcon = RefreshIcon
    color = 'var(--accent-blue)'
  } else if (opening) {
    LineIcon = RefreshIcon
    line = `Opening ${id8(opening)} in the editor…`
    color = 'var(--accent-blue)'
  } else {
    line = st?.last_saved ? `Last saved: ${st.last_saved_name || '?'} (${id8(st.last_saved)})` : 'Ready'
  }

  const nameHint = !creating || state !== 'idle' ? null
    : name && !validName ? 'Letters, digits and _ only'
    : blocked ? 'Navigation owns the robot: pause it to start mapping'
    : nameTaken ? `"${name}" is already used: ${DUP_NOTE}`
    : null
  const side = nameHint ?? result?.text ?? (state === 'idle' && st?.message?.startsWith('map NOT') ? st.message : null)

  return (
    <div className="panel flex flex-col" style={{ flex: '1 1 auto', minHeight: 0, overflow: 'hidden' }}>
      <div className="panel-header" style={{ gap: 10 }}>
        <span>MAPPING</span>
        {/* textTransform none: the header is uppercase, map names are case-sensitive */}
        <div style={{ minWidth: 0, textTransform: 'none' }}>
          {toast && <Toast visible message={toast.message} tone={toast.tone} />}
        </div>
      </div>

      {/* Session */}
      <div className="flex flex-col gap-2 p-3" style={{ flexShrink: 0, borderBottom: '1px solid var(--border)' }}>
        <div className="flex items-center gap-2" style={{ minHeight: 30 }}>
          {inSession ? (
            <>
              <span style={{ ...mono, ...ellipsis, flex: 1, fontSize: 12, color: mapping ? '#22C55E' : 'var(--accent-blue)' }}>
                <DotIcon size={10} style={{ display: 'inline', verticalAlign: '-1px', marginRight: 5 }} />MAPPING {st.map_name}
                <span style={{ color: 'var(--text-dim)', fontSize: 10 }}> {id8(st.map_id)}</span>
                {mapping ? ` — ${clock(st.started_at)}` : ''}
                {mapping && st.scans_paused && (
                  <span style={{ color: '#F59E0B' }}> — scans paused (skill / upright walk)</span>
                )}
              </span>
              <button
                onClick={stop}
                data-guide="map.save"
                disabled={!canStop}
                className="btn-icon"
                title={canStop ? 'Stop, save to png/<map_id>.png, then open the map editor' : undefined}
                style={{ ...bigBtn, opacity: canStop ? 1 : 0.4, borderColor: canStop ? '#EF4444' : undefined }}
              >
                <PencilIcon size={13} style={{ marginRight: 5 }} />EDIT &amp; SAVE
              </button>
            </>
          ) : creating || state === 'starting' ? (
            <>
              <span style={labelStyle}>MAP NAME</span>
              <input
                data-guide="map.name"
                value={name}
                autoFocus
                onChange={(e) => setName(e.target.value.trim())}
                // Caret after the date seed while it is untouched
                onFocus={(e) => {
                  if (e.target.value === todayPrefix()) {
                    const end = e.target.value.length
                    e.target.setSelectionRange(end, end)
                  }
                }}
                onKeyDown={(e) => {
                  if (e.key === 'Enter') start()
                  if (e.key === 'Escape') setCreating(false)
                }}
                disabled={!active || state !== 'idle' || busy}
                placeholder={`${todayPrefix()}lab_level2`}
                spellCheck={false}
                style={{
                  ...mono,
                  flex: 1,
                  minWidth: 0,
                  fontSize: 12,
                  padding: '6px 8px',
                  borderRadius: 4,
                  border: `1px solid ${name && !validName ? '#EF4444' : nameTaken ? '#F59E0B' : 'var(--border)'}`,
                  background: 'var(--bg)',
                  color: 'var(--text-h)',
                }}
              />
              <button
                onClick={start}
                data-guide="map.start"
                disabled={!canStart}
                className="btn-icon"
                title={canStart ? 'Start a mapping session' : undefined}
                style={{ ...bigBtn, opacity: canStart ? 1 : 0.4, borderColor: canStart ? 'var(--accent-bright)' : undefined }}
              >
                <DotIcon size={12} style={{ marginRight: 5 }} />START
              </button>
              <button
                onClick={() => setCreating(false)}
                disabled={busy || state === 'starting'}
                className="btn-icon"
                title="Cancel (Esc)"
                aria-label="Cancel"
                style={{ ...bigBtn, padding: '6px 10px' }}
              >
                <XIcon size={13} />
              </button>
            </>
          ) : (
            <button
              onClick={openNew}
              data-guide="map.new"
              disabled={!active || state !== 'idle'}
              className="btn-icon"
              title="Name a new map, then start mapping"
              style={{ ...bigBtn, borderColor: active && state === 'idle' ? 'var(--accent-bright)' : undefined }}
            >
              <PlusIcon size={13} style={{ marginRight: 5 }} />NEW MAP
            </button>
          )}
        </div>

        {/* State on the left, the last result / name hint on the right: one line */}
        <div className="flex items-center justify-between gap-3" style={{ minHeight: 16, minWidth: 0 }}>
          <span style={{ ...mono, ...ellipsis, fontSize: 11, color }}>{LineIcon && <LineIcon size={12} style={{ display: 'inline', verticalAlign: '-2px', marginRight: 5 }} />}{line}</span>
          {side && (
            <span
              title={side}
              style={{
                ...mono, ...ellipsis, fontSize: 10,
                color: nameHint && nameTaken && !blocked ? '#F59E0B'
                  : nameHint || (result && !result.ok) || !result ? '#F87171' : 'var(--text-dim)',
              }}
            >
              {side}
            </span>
          )}
        </div>
      </div>

      {/* Maps in the system: local (editable) and C2 (synced, read-only) */}
      <div style={{ flex: 1, minHeight: 0, overflowY: 'auto', padding: '8px 10px', display: 'flex', flexDirection: 'column', gap: 6 }}>
        <div className="flex items-center gap-2">
          <span style={labelStyle}>MAPS{localMaps.length > 0 ? ` (${localMaps.length})` : ''}</span>
          <span style={{ ...mono, ...ellipsis, flex: 1, fontSize: 10, color: 'var(--text-dim)' }}>{MAPS_DIR}png/</span>
          <button
            className="btn-icon"
            style={{ fontSize: 11, padding: '4px 10px', flexShrink: 0 }}
            onClick={() => uploadRef.current?.click()}
            disabled={busy || storeError != null}
            title="Add a map: pick its .png and .yaml together"
          >
            <UploadIcon size={12} style={{ marginRight: 5 }} />Upload .png + .yaml
          </button>
          <input
            ref={uploadRef} type="file" accept=".png,.yaml,.yml" multiple
            style={{ display: 'none' }} onChange={upload}
          />
        </div>
        {uploadError && <div style={{ ...mono, fontSize: 10, color: '#EF4444' }}>{uploadError}</div>}

        {storeError ? (
          <div style={{ ...mono, fontSize: 11, color: '#EF4444' }}>Maps unavailable: {storeError}</div>
        ) : localMaps.length === 0 ? (
          <div style={{ fontSize: 12, color: 'var(--text-dim)' }}>No maps yet: click NEW MAP, or upload one.</div>
        ) : localMaps.map((entry) => (
          <MapRow
            key={entry.map_id} entry={entry} busy={busy} opening={opening}
            onOpen={openEditor} onRemove={remove} onCopied={() => showToast('map_id copied')}
          />
        ))}

        {!storeError && c2Maps.length > 0 && (
          <>
            <div className="flex items-center gap-2" style={{ marginTop: 8 }}>
              <span style={labelStyle}>C2 MAPS ({c2Maps.length})</span>
              <span style={{ ...mono, ...ellipsis, flex: 1, fontSize: 10, color: 'var(--text-dim)' }}>
                {MAPS_DIR}c2/ · synced from the C2, read-only
              </span>
            </div>
            {c2Maps.map((entry) => (
              <MapRow
                key={entry.map_id} entry={entry} busy={busy} opening={opening}
                onOpen={openEditor} onCopied={() => showToast('map_id copied')}
              />
            ))}
          </>
        )}
      </div>

      <WarningModal
        open={warning != null}
        heading="MAP FILES"
        title={warning?.title}
        body={warning?.body}
        onConfirm={warning?.onConfirm}
        onCancel={() => setWarning(null)}
      />

      <MapEditorModal
        open={editor != null}
        source={editor?.source}
        existingNames={maps2d.map((m) => m.name)}
        onSave={saveFromEditor}
        onClose={() => { setEditor(null); fetchMaps2d() }}
      />
    </div>
  )
}

// One map: name (main label) + map_id tag, size, actions. onRemove absent = read-only (C2).
function MapRow({ entry, busy, opening, onOpen, onRemove, onCopied }) {
  const readOnly = !onRemove
  return (
    <div
      className="flex items-center justify-between"
      style={{ gap: 8, padding: '5px 8px', border: '1px solid var(--border)', borderRadius: 4, flexShrink: 0 }}
    >
      <div style={{ minWidth: 0 }}>
        <div style={{ ...mono, ...ellipsis, fontSize: 12, color: 'var(--text-h)' }} title={entry.name}>
          {entry.name || '(no name)'}
          <MapIdTag mapId={entry.map_id} onCopied={onCopied} />
        </div>
        <div style={{ ...mono, ...ellipsis, fontSize: 10, color: 'var(--text-dim)' }}>
          {entry.width && entry.height ? `${entry.width}×${entry.height} px` : '? px'}
          {entry.resolution ? ` · ${entry.resolution} m/px` : ''}
          {entry.width && entry.resolution
            ? ` · ${(entry.width * entry.resolution).toFixed(1)}×${(entry.height * entry.resolution).toFixed(1)} m` : ''}
          {' · '}{formatBytes(entry.pngBytes)}
        </div>
      </div>
      <div className="flex" style={{ gap: 6, flexShrink: 0 }}>
        <button
          className="btn-icon" style={{ fontSize: 11, padding: '4px 8px' }}
          onClick={() => onOpen(entry.map_id)} disabled={busy || opening != null}
          title={readOnly ? 'Open in the map editor (read-only: Save as only)' : 'Open in the map editor (Save / Save as)'}
        >
          <PencilIcon size={12} style={{ marginRight: 5 }} />{opening === entry.map_id ? 'Opening…' : readOnly ? 'Open' : 'Edit'}
        </button>
        <a
          className="btn-icon"
          style={{ fontSize: 11, padding: '4px 8px', textDecoration: 'none' }}
          href={`/api/maps2d/${entry.map_id}/download`}
          download={`${entry.name || 'map'}_${id8(entry.map_id)}.zip`}
          title="Zip of the .png + .yaml (named by map_id)"
        >
          <DownloadIcon size={12} style={{ marginRight: 5 }} />Download
        </a>
        {!readOnly && (
          <button
            className="btn-icon"
            style={{ fontSize: 11, padding: '4px 8px', borderColor: '#DC2626', color: '#DC2626' }}
            onClick={() => onRemove(entry)} disabled={busy}
          >
            <TrashIcon size={12} style={{ marginRight: 5 }} />Delete
          </button>
        )}
      </div>
    </div>
  )
}
