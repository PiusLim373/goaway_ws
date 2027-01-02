import { useEffect, useRef, useState } from 'react'
import { createPortal } from 'react-dom'
import { FOOTER_H } from '../../lib/layout'
import { XIcon } from '../ui/Icons'

const src = (data) => `data:image/jpeg;base64,${data}`
const Caption = ({ photo: p }) => <span className="as-cap"><b>{p.title}</b>{p.sub}</span>

// One picture large over the page, down to the footer
function Large({ photo: p, image, onClose }) {
  const box = useRef(null)
  useEffect(() => { box.current?.focus() }, [])
  const onKeyDown = (e) => {
    e.stopPropagation()   // the arrow keys drive the robot
    if (e.key === 'Escape') onClose()
  }
  return createPortal(
    <div ref={box} className="as-large" role="dialog" aria-label={p.title} tabIndex={-1} style={{ '--footer-h': `${FOOTER_H}px` }} onKeyDown={onKeyDown} onMouseDown={(e) => { if (e.target === e.currentTarget) onClose() }}>
      <div className="panel">
        <div className="as-large-head">
          <Caption photo={p} />
          <button className="as-plain" aria-label="Close" title="Close" onClick={onClose}><XIcon size={15} /></button>
        </div>
        <img src={src(image)} alt={`${p.title}, ${p.sub}`} />
      </div>
    </div>, document.body)
}

// The pictures of a tool's answer. photos: [{ title, sub }], images: base64, same order.
export function Photos({ photos, images, onClosed }) {
  const [large, setLarge] = useState(null)
  return (
    <div className="as-photos">
      <div className="as-shots as-one">
        {photos.map((p, i) => (
          <button key={i} className="as-shot" title="Click to enlarge" aria-label={`Enlarge ${p.title}, ${p.sub}`} onClick={() => setLarge(i)}>
            <img src={src(images[i])} alt="" />
            <Caption photo={p} />
          </button>
        ))}
      </div>
      {large !== null && <Large photo={photos[large]} image={images[large]} onClose={() => { setLarge(null); onClosed() }} />}
    </div>
  )
}
