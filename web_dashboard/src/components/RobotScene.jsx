import { useEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import { GEOMETRY as G } from '../robot'
import { peek, robotPose } from '../ros/bridge'

const RED = 0xd7192d, BLUE = 0x1f4fd1, GLOW = 0x4fd8ff
const LIDAR_HEIGHT = 0.442 // scan plane of the model above the floor

// Blender model (tools/blender/make_robot.py) in ROS axes: x forward, y left, z up.
// The returned lists fill up once the file has loaded.
function loadRobot(onError) {
  const robot = new THREE.Group()
  const rig = { robot, parts: [], wheels: [], head: null, cancelled: false }
  new GLTFLoader().load('/models/robot.glb', (gltf) => {
    if (rig.cancelled) return
    gltf.scene.traverse((o) => {
      if (!o.isMesh) return
      o.material = o.material.clone() // each part is highlighted on its own
      const window = o.name.startsWith('lidar_window')
      if (window) o.material.emissive.setHex(GLOW)
      o.userData.home = o.position.clone()
      o.userData.offset = new THREE.Vector3(...(o.userData.explode || [0, 0, 0]))
      o.userData.glow = window ? GLOW : 0
      rig.parts.push(o)
    })
    rig.wheels = ['wheel_left', 'wheel_right'].map((n) => gltf.scene.getObjectByName(n))
    rig.head = gltf.scene.getObjectByName('lidar_head')
    robot.add(gltf.scene)
  }, undefined, onError)
  return rig
}

function mapTexture(map) {
  const { width, height } = map.info
  const canvas = document.createElement('canvas')
  canvas.width = width
  canvas.height = height
  const ctx = canvas.getContext('2d')
  const image = ctx.createImageData(width, height)
  map.data.forEach((v, i) => {
    const o = ((height - 1 - Math.floor(i / width)) * width + (i % width)) * 4
    const c = v < 0 ? [24, 33, 62] : v > 50 ? [255, 70, 90] : [150, 166, 205]
    image.data.set([...c, 255], o)
  })
  ctx.putImageData(image, 0, 0)
  const texture = new THREE.CanvasTexture(canvas)
  texture.magFilter = THREE.NearestFilter
  texture.colorSpace = THREE.SRGBColorSpace
  return texture
}

/**
 * mode: 'showcase' (rotating model), 'twin' (live wheels and scan),
 *       'world' (live map with the robot at its map pose)
 */
export default function RobotScene({ mode = 'showcase', explode = false, selected = null, onSelect }) {
  const mount = useRef(null)
  const props = useRef({})
  props.current = { explode, selected, onSelect }
  const [failed, setFailed] = useState(false)

  useEffect(() => {
    const el = mount.current
    THREE.Object3D.DEFAULT_UP.set(0, 0, 1)
    let renderer
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true })
    } catch {
      setFailed(true)
      return
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    el.appendChild(renderer.domElement)
    const scene = new THREE.Scene()
    const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 200)
    camera.position.set(...(mode === 'world' ? [-2.5, -2.5, 3.5] : [1.05, -1.0, 0.75]))
    const controls = new OrbitControls(camera, renderer.domElement)
    controls.target.set(0, 0, mode === 'world' ? 0 : 0.22)
    controls.enableDamping = true
    controls.enablePan = mode === 'world'
    controls.enableZoom = mode !== 'showcase' // let the page scroll over the hero
    controls.autoRotate = mode === 'showcase' && !window.matchMedia('(prefers-reduced-motion: reduce)').matches
    controls.autoRotateSpeed = 1.2
    controls.minDistance = 0.7
    controls.maxDistance = mode === 'world' ? 40 : 3

    scene.add(new THREE.HemisphereLight(0xffffff, 0x223060, 1.6))
    const sun = new THREE.DirectionalLight(0xffffff, 2.2)
    sun.position.set(2, -1, 3)
    scene.add(sun)
    const rim = new THREE.PointLight(RED, 2.5, 5)
    rim.position.set(-1, 1, 0.5)
    scene.add(rim)

    const grid = new THREE.GridHelper(mode === 'world' ? 40 : 4, mode === 'world' ? 40 : 20, BLUE, 0x1b2750)
    grid.rotation.x = Math.PI / 2
    grid.position.z = -0.004
    scene.add(grid)

    const rig = loadRobot(() => setFailed(true))
    const { robot } = rig
    scene.add(robot)

    const ring = new THREE.Mesh(new THREE.RingGeometry(0.5, 0.512, 64), new THREE.MeshBasicMaterial({ color: GLOW, transparent: true, opacity: 0.5, side: THREE.DoubleSide }))
    robot.add(ring)

    const MAX = 2000
    const points = new THREE.BufferGeometry()
    points.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX * 3), 3))
    points.setDrawRange(0, 0)
    const cloud = new THREE.Points(points, new THREE.PointsMaterial({ color: GLOW, size: mode === 'world' ? 0.06 : 0.025 }))
    cloud.frustumCulled = false
    robot.add(cloud)

    let floor = null, mapStamp = 0, scanStamp = 0, spread = 0, zoom = 1, frame = 0
    const clock = new THREE.Clock()

    const resize = () => {
      const { clientWidth: w, clientHeight: h } = el
      if (!w || !h) return
      renderer.setSize(w, h)
      camera.aspect = w / h
      // keep the whole robot in view on narrow screens
      camera.fov = w < h ? 55 : 40
      camera.updateProjectionMatrix()
    }
    const observer = new ResizeObserver(resize)
    observer.observe(el)
    resize()

    const raycaster = new THREE.Raycaster()
    let down = null
    const onDown = (e) => { down = [e.clientX, e.clientY]; controls.autoRotate = false }
    const onUp = (e) => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 6 || !props.current.onSelect) return
      const rect = renderer.domElement.getBoundingClientRect()
      raycaster.setFromCamera(new THREE.Vector2(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1), camera)
      const hit = raycaster.intersectObjects(rig.parts)[0]
      props.current.onSelect(hit ? hit.object.userData.part : null)
    }
    renderer.domElement.addEventListener('pointerdown', onDown)
    renderer.domElement.addEventListener('pointerup', onUp)

    const animate = () => {
      frame = requestAnimationFrame(animate)
      const dt = Math.min(clock.getDelta(), 0.1)
      const { explode: ex, selected: sel } = props.current

      spread += ((ex ? 1 : 0) - spread) * Math.min(1, dt * 6)
      const { parts, wheels, head } = rig
      if (mode !== 'world') {
        // step back and look higher while the robot is taken apart
        const next = 1 + spread * 0.3
        camera.position.sub(controls.target).multiplyScalar(next / zoom).add(controls.target)
        const lift = 0.22 + spread * 0.18 - controls.target.z
        controls.target.z += lift
        camera.position.z += lift
        zoom = next
      }
      for (const mesh of parts) {
        mesh.position.copy(mesh.userData.home).addScaledVector(mesh.userData.offset, spread)
        mesh.material.emissive.setHex(sel === mesh.userData.part ? 0x2a7f99 : mesh.userData.glow)
      }

      if (mode === 'showcase') {
        if (head) head.rotation.z += dt * 9
        ring.scale.setScalar(1 + Math.sin(clock.elapsedTime * 2) * 0.04)
      } else {
        const joints = peek('joints')
        if (joints && Date.now() - joints.t < 1000) {
          const names = joints.msg.name
          ;['left_joint', 'right_joint'].forEach((n, i) => {
            const v = joints.msg.velocity?.[names.indexOf(n)]
            if (v && wheels[i]) wheels[i].rotation.y += v * dt
          })
        }
        const scan = peek('scan')
        if (scan && Date.now() - scan.t < 2000) {
          if (head) head.rotation.z += dt * 9
          if (scan.t !== scanStamp) {
            scanStamp = scan.t
            const { ranges, angle_min: a0, angle_increment: da, range_max: far } = scan.msg
            const pos = points.attributes.position.array
            let n = 0
            ranges.forEach((range, i) => {
              if (range === null || !(range > 0.05) || range > far || n >= MAX) return
              pos.set([G.lidarX + range * Math.cos(a0 + i * da), range * Math.sin(a0 + i * da), LIDAR_HEIGHT], n * 3)
              n++
            })
            points.setDrawRange(0, n)
            points.attributes.position.needsUpdate = true
          }
        } else points.setDrawRange(0, 0)
      }

      if (mode === 'world') {
        const map = peek('map')
        if (map && map.t !== mapStamp) {
          mapStamp = map.t
          const { width, height, resolution, origin } = map.msg.info
          if (floor) { scene.remove(floor); floor.geometry.dispose(); floor.material.map.dispose(); floor.material.dispose() }
          floor = new THREE.Mesh(new THREE.PlaneGeometry(width * resolution, height * resolution), new THREE.MeshBasicMaterial({ map: mapTexture(map.msg) }))
          floor.position.set(origin.position.x + (width * resolution) / 2, origin.position.y + (height * resolution) / 2, -0.002)
          scene.add(floor)
          grid.visible = false
        }
        const pose = robotPose()
        if (pose) {
          const dx = pose.x - robot.position.x, dy = pose.y - robot.position.y
          robot.position.set(pose.x, pose.y, 0)
          robot.rotation.z = pose.yaw
          camera.position.x += dx
          camera.position.y += dy
          controls.target.x += dx
          controls.target.y += dy
        }
      }
      controls.update()
      renderer.render(scene, camera)
    }
    animate()

    return () => {
      rig.cancelled = true
      cancelAnimationFrame(frame)
      observer.disconnect()
      controls.dispose()
      scene.traverse((o) => { o.geometry?.dispose(); o.material?.map?.dispose(); o.material?.dispose() })
      renderer.dispose()
      renderer.forceContextLoss()
      renderer.domElement.remove()
    }
  }, [mode])

  return <div className="scene" ref={mount}>{failed && <p className="empty">3D view needs WebGL, which this device has turned off.</p>}</div>
}
