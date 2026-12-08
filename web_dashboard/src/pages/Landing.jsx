import { useState } from 'react'
import RobotScene from '../components/RobotScene'
import { PARTS } from '../robot'

export default function Landing({ onStart, startLabel }) {
  const [explode, setExplode] = useState(false)
  const [part, setPart] = useState(null)
  const info = PARTS.find((p) => p.id === part)

  return (
    <div className="hero">
      <div className="intro">
        <h1>Optimus</h1>
        <p>Autonomous mobile robot for warehouse transport, running ROS 2 Jazzy on a Raspberry Pi 5.</p>
        <div className="row">
          <button className="primary" onClick={onStart}>{startLabel}</button>
          <button onClick={() => setExplode(!explode)}>{explode ? 'Assemble' : 'Look inside'}</button>
        </div>
        <dl>
          <div><dt>Body</dt><dd>600 × 400 × 300 mm</dd></div>
          <div><dt>Top speed</dt><dd>0.5 m/s</dd></div>
          <div><dt>Battery</dt><dd>25.6 V · 15 Ah</dd></div>
          <div><dt>Sensors</dt><dd>LiDAR, IMU, encoders</dd></div>
        </dl>
      </div>
      <div className="stage">
        <RobotScene mode="showcase" explode={explode} selected={part} onSelect={setPart} />
        <p className="callout">{info ? <><b>{info.name}.</b> {info.detail}</> : 'Drag to rotate. Tap a part for details.'}</p>
      </div>
    </div>
  )
}
