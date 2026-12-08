import { useEffect, useRef } from 'react'
import { GEOMETRY as G } from '../robot'
import { peek, robotPose, useVersion } from '../ros/bridge'

/**
 * 2D map. Drag to pan, wheel/pinch to zoom. When `tool` is set, press on the map
 * and drag to give a heading; onPick receives {x, y, yaw} in the map frame.
 */
export default function MapView({ tool, onPick, marker, waypoints = [], showPlan }) {
  const canvas = useRef(null)
  const view = useRef({ scale: 60, cx: 0, cy: 0, fitted: false })
  const grid = useRef({ t: 0, image: null })
  const pointers = useRef(new Map())
  const aim = useRef(null)
  const drawRef = useRef(null)
  const version = useVersion()

  const toScreen = (x, y) => {
    const c = canvas.current, v = view.current
    return [c.clientWidth / 2 + (x - v.cx) * v.scale, c.clientHeight / 2 - (y - v.cy) * v.scale]
  }
  const toWorld = (px, py) => {
    const c = canvas.current, v = view.current
    return [v.cx + (px - c.clientWidth / 2) / v.scale, v.cy - (py - c.clientHeight / 2) / v.scale]
  }

  const draw = () => {
    const c = canvas.current
    if (!c || !c.clientWidth) return
    const ratio = window.devicePixelRatio || 1
    if (c.width !== Math.round(c.clientWidth * ratio) || c.height !== Math.round(c.clientHeight * ratio)) {
      c.width = Math.round(c.clientWidth * ratio)
      c.height = Math.round(c.clientHeight * ratio)
    }
    const ctx = c.getContext('2d')
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
    ctx.clearRect(0, 0, c.clientWidth, c.clientHeight)
    const v = view.current

    const map = peek('map')
    if (map) {
      const { width, height, resolution, origin } = map.msg.info
      if (grid.current.t !== map.t) {
        const image = document.createElement('canvas')
        image.width = width
        image.height = height
        const ictx = image.getContext('2d')
        const pixels = ictx.createImageData(width, height)
        map.msg.data.forEach((value, i) => {
          const o = ((height - 1 - Math.floor(i / width)) * width + (i % width)) * 4
          pixels.data.set(value < 0 ? [27, 37, 70, 255] : value > 50 ? [255, 72, 92, 255] : [213, 221, 240, 255], o)
        })
        ictx.putImageData(pixels, 0, 0)
        grid.current = { t: map.t, image }
      }
      if (!v.fitted) {
        v.cx = origin.position.x + (width * resolution) / 2
        v.cy = origin.position.y + (height * resolution) / 2
        v.scale = 0.9 * Math.min(c.clientWidth / (width * resolution), c.clientHeight / (height * resolution))
        v.fitted = true
      }
      const [x, y] = toScreen(origin.position.x, origin.position.y + height * resolution)
      ctx.imageSmoothingEnabled = false
      ctx.drawImage(grid.current.image, x, y, width * resolution * v.scale, height * resolution * v.scale)
    }

    const arrow = (x, y, yaw, color, label) => {
      const [px, py] = toScreen(x, y)
      ctx.save()
      ctx.translate(px, py)
      ctx.rotate(-yaw)
      ctx.fillStyle = color
      ctx.strokeStyle = '#0a1128'
      ctx.beginPath()
      ctx.moveTo(14, 0); ctx.lineTo(-8, 8); ctx.lineTo(-4, 0); ctx.lineTo(-8, -8); ctx.closePath()
      ctx.fill(); ctx.stroke()
      ctx.restore()
      if (label) {
        ctx.font = '600 11px system-ui'
        ctx.fillStyle = '#0a1128'
        ctx.fillRect(px + 8, py - 18, ctx.measureText(label).width + 8, 15)
        ctx.fillStyle = '#fff'
        ctx.fillText(label, px + 12, py - 7)
      }
    }

    const plan = peek('plan')
    const nav = peek('navStatus')?.msg.status
    if (showPlan && plan && (nav === 'NAVIGATING' || nav === 'PLANNING')) {
      ctx.strokeStyle = '#1f4fd1'
      ctx.lineWidth = 3
      ctx.beginPath()
      plan.msg.poses.forEach((p, i) => ctx[i ? 'lineTo' : 'moveTo'](...toScreen(p.pose.position.x, p.pose.position.y)))
      ctx.stroke()
      ctx.lineWidth = 1
    }

    // Draw the robot on the map only when its pose is in the map frame, or
    // while there is no map at all (odometry only).
    const raw = robotPose()
    const pose = raw && (raw.frame === 'map' || !map) ? raw : null
    const scan = peek('scan')
    if (pose && scan && Date.now() - scan.t < 2000) {
      const { ranges, angle_min: a0, angle_increment: da, range_max: far } = scan.msg
      const lx = pose.x + G.lidarX * Math.cos(pose.yaw), ly = pose.y + G.lidarX * Math.sin(pose.yaw)
      ctx.fillStyle = '#00b4e6'
      ranges.forEach((r, i) => {
        if (r === null || !(r > 0.05) || r > far) return
        const a = pose.yaw + a0 + i * da
        const [px, py] = toScreen(lx + r * Math.cos(a), ly + r * Math.sin(a))
        ctx.fillRect(px - 1.5, py - 1.5, 3, 3)
      })
    }

    for (const w of waypoints) arrow(w.x, w.y, w.yaw, '#ffc20e', w.name)

    if (pose) {
      ctx.save()
      ctx.translate(...toScreen(pose.x, pose.y))
      ctx.rotate(-pose.yaw)
      ctx.fillStyle = 'rgba(31,79,209,.85)'
      ctx.strokeStyle = '#fff'
      const l = Math.max(G.length * v.scale, 14), w = Math.max(G.width * v.scale, 10)
      ctx.fillRect(-l / 2, -w / 2, l, w)
      ctx.strokeRect(-l / 2, -w / 2, l, w)
      ctx.fillStyle = '#d7192d'
      ctx.fillRect(l / 2 - l * 0.22, -w / 2, l * 0.22, w)
      ctx.restore()
    }

    const mark = aim.current || marker
    if (mark) arrow(mark.x, mark.y, mark.yaw, '#d7192d')
  }
  drawRef.current = draw

  const zoom = (factor, px, py) => {
    const v = view.current
    const [wx, wy] = toWorld(px, py)
    v.scale = Math.min(600, Math.max(5, v.scale * factor))
    const [nx, ny] = toWorld(px, py)
    v.cx += wx - nx
    v.cy += wy - ny
    drawRef.current()
  }

  useEffect(() => { drawRef.current() })
  useEffect(() => {
    const c = canvas.current
    const observer = new ResizeObserver(() => drawRef.current())
    observer.observe(c)
    const onWheel = (e) => { e.preventDefault(); zoom(e.deltaY < 0 ? 1.15 : 1 / 1.15, e.offsetX, e.offsetY) }
    c.addEventListener('wheel', onWheel, { passive: false })
    return () => { observer.disconnect(); c.removeEventListener('wheel', onWheel) }
  }, [])

  const local = (e) => {
    const r = canvas.current.getBoundingClientRect()
    return [e.clientX - r.left, e.clientY - r.top]
  }
  const down = (e) => {
    canvas.current.setPointerCapture(e.pointerId)
    pointers.current.set(e.pointerId, local(e))
    if (tool && pointers.current.size === 1) {
      const [x, y] = toWorld(...local(e))
      aim.current = { x, y, yaw: 0 }
    } else aim.current = null
    draw()
  }
  const move = (e) => {
    const previous = pointers.current.get(e.pointerId)
    if (!previous) return
    const now = local(e)
    if (pointers.current.size === 2) {
      const other = [...pointers.current].find(([id]) => id !== e.pointerId)[1]
      const before = Math.hypot(previous[0] - other[0], previous[1] - other[1])
      const after = Math.hypot(now[0] - other[0], now[1] - other[1])
      if (before > 10) zoom(after / before, (now[0] + other[0]) / 2, (now[1] + other[1]) / 2)
    } else if (aim.current) {
      const [x, y] = toWorld(...now)
      if (Math.hypot(x - aim.current.x, y - aim.current.y) * view.current.scale > 8) {
        aim.current.yaw = Math.atan2(y - aim.current.y, x - aim.current.x)
      }
    } else {
      view.current.cx -= (now[0] - previous[0]) / view.current.scale
      view.current.cy += (now[1] - previous[1]) / view.current.scale
    }
    pointers.current.set(e.pointerId, now)
    draw()
  }
  const up = (e) => {
    pointers.current.delete(e.pointerId)
    if (aim.current && e.type === 'pointerup') onPick?.(aim.current)
    aim.current = null
    draw()
  }

  return (
    <div className="map">
      <canvas ref={canvas} data-version={version} onPointerDown={down} onPointerMove={move} onPointerUp={up} onPointerCancel={up}
        style={{ cursor: tool ? 'crosshair' : 'grab' }} />
      {!peek('map') && <p className="empty">No map yet. Start mapping, or start localization with a saved map.</p>}
      <div className="zoom">
        <button onClick={() => zoom(1.3, canvas.current.clientWidth / 2, canvas.current.clientHeight / 2)} aria-label="Zoom in">+</button>
        <button onClick={() => zoom(1 / 1.3, canvas.current.clientWidth / 2, canvas.current.clientHeight / 2)} aria-label="Zoom out">−</button>
        <button onClick={() => { view.current.fitted = false; draw() }} aria-label="Fit map">⤢</button>
      </div>
    </div>
  )
}
