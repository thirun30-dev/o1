import React, { useEffect, useMemo, useRef, useState } from 'react';
import { Compass, RotateCcw, Hand } from 'lucide-react';
import { ROBOT_SPEC, wheelRpm } from '../config/robotSpec';
import { analyzeScan, bearingLabel } from '../utils/scanAnalysis';
import { batteryView } from '../utils/battery';

/*
 * Interactive CSS-3D model of the Optimus AMR, built from ROBOT_SPEC.
 * Model frame is ROS REP-103 (x forward, y left, z up) mapped to CSS as
 * translate3d(x, -y, z) inside a stage tilted back with rotateX.
 *
 * Live inputs: wheel RPM (encoders, else odometry), heading (robot pose),
 * /scan points on the floor, system state on the beacon. Per-frame motion is
 * written straight to element styles from one requestAnimationFrame loop,
 * so the model animates without re-rendering React.
 */

const SPEC = ROBOT_SPEC;
const S = 270; // px per metre
const px = (m) => m * S;

const BODY = { l: SPEC.body.lengthM, w: SPEC.body.widthM, h: SPEC.body.heightM, z0: 0.08 };
const DECK_Z = BODY.z0 + BODY.h;
const WHEEL_R = SPEC.drivetrain.wheelRadiusM;
// Stylised: wheels drawn in side wells so they can be seen spinning.
const WHEEL_Y = BODY.w / 2 + 0.012;
const FLOOR_R = 2.0; // metres of scan shown around the robot
const LIDAR_X = SPEC.lidar.mountForwardM;

const C = {
  red: '#d81f30',
  redDark: '#9c101f',
  blue: '#2457e6',
  blueDark: '#163a9e',
  silver: '#c0c9d6',
  silverDark: '#8692a6',
  gun: '#1b2438',
  gunDark: '#0e1526',
  yellow: '#ffd23f',
  white: '#ffffff',
};

/** Axis-aligned box. x/y are the centre (m, ROS frame), z0 the bottom. */
function Box({ x = 0, y = 0, z0 = 0, l, w, h, top, bottom, front, back, left, right, children }) {
  const cx = px(x);
  const cy = px(-y);
  const L = px(l);
  const W = px(w);
  const H = px(h);
  const Z = px(z0);
  const face = (width, height, transform, background) => (
    <div
      className="r3d-face"
      style={{ width, height, left: -width / 2, top: -height / 2, transform, background }}
    />
  );
  return (
    <>
      {face(L, W, `translate3d(${cx}px, ${cy}px, ${Z + H}px)`, top)}
      {face(L, W, `translate3d(${cx}px, ${cy}px, ${Z}px)`, bottom || C.gunDark)}
      {face(H, W, `translate3d(${cx + L / 2}px, ${cy}px, ${Z + H / 2}px) rotateY(90deg)`, front)}
      {face(H, W, `translate3d(${cx - L / 2}px, ${cy}px, ${Z + H / 2}px) rotateY(90deg)`, back || front)}
      {/* CSS +y is ROS right */}
      {face(L, H, `translate3d(${cx}px, ${cy + W / 2}px, ${Z + H / 2}px) rotateX(90deg)`, right)}
      {face(L, H, `translate3d(${cx}px, ${cy - W / 2}px, ${Z + H / 2}px) rotateX(90deg)`, left || right)}
      {children}
    </>
  );
}

/** Flat decal on the front (+x) face: centre y, z in metres. */
function FrontDecal({ x, y, z, w, h, className = '', style }) {
  const W = px(h); // rotateY(90) turns element width into height
  const H = px(w);
  return (
    <div
      className={`r3d-face ${className}`}
      style={{
        width: W,
        height: H,
        left: -W / 2,
        top: -H / 2,
        transform: `translate3d(${px(x) + 0.6}px, ${px(-y)}px, ${px(z)}px) rotateY(90deg)`,
        ...style,
      }}
    />
  );
}

/** Wheel: stacked discs facing ±y; the outer disc carries the spokes. */
function Wheel({ side, spinRef }) {
  const sign = side === 'left' ? 1 : -1;
  const D = px(WHEEL_R * 2);
  const discs = [-0.018, -0.009, 0, 0.009, 0.018];
  return (
    <>
      {discs.map((dy, i) => {
        const outer = i === (sign > 0 ? 0 : discs.length - 1);
        const y = sign * WHEEL_Y + dy * -1;
        return (
          <div
            key={dy}
            ref={outer ? spinRef : undefined}
            className="r3d-face"
            style={{
              width: D,
              height: D,
              left: -D / 2,
              top: -D / 2,
              borderRadius: '50%',
              transform: `translate3d(0px, ${px(-y)}px, ${px(WHEEL_R)}px) rotateX(90deg) rotateZ(var(--spin, 0deg))`,
              background: outer
                ? `radial-gradient(circle, ${C.silver} 0 16%, ${C.gun} 17% 20%, transparent 21%),
                   repeating-conic-gradient(${C.red} 0 14deg, ${C.gunDark} 14deg 45deg),
                   ${C.gunDark}`
                : C.gunDark,
              border: `3px solid ${outer ? '#05080f' : '#0a0f1b'}`,
              boxSizing: 'border-box',
            }}
          />
        );
      })}
    </>
  );
}

function Disc({ x, y = 0, z, r, background, className = '', innerRef, style, children }) {
  const D = px(r * 2);
  return (
    <div
      ref={innerRef}
      className={`r3d-face ${className}`}
      style={{
        width: D,
        height: D,
        left: -D / 2,
        top: -D / 2,
        borderRadius: '50%',
        transform: `translate3d(${px(x)}px, ${px(-y)}px, ${px(z)}px)`,
        background,
        ...style,
      }}
    >
      {children}
    </div>
  );
}

const PARTS = {
  lidar: 'LiDAR',
  tof: 'ToF ring',
  imu: 'IMU',
  wheels: 'Hub motors',
  camera: 'Camera',
  body: 'Chassis & power',
};

// ToF sensors on the body edges (sensor_hub.xacro placeholders), beam height
// above the floor = axle height + tof_z.
const TOF_Z = WHEEL_R + 0.21;
const TOF_MOUNTS = {
  front: { x: BODY.l / 2, y: 0, yaw: 0 },
  rear: { x: -BODY.l / 2, y: 0, yaw: 180 },
  left: { x: 0, y: BODY.w / 2, yaw: 90 },
  right: { x: 0, y: -BODY.w / 2, yaw: -90 },
};
const TOF_HALF_FOV = (SPEC.tof.fovDeg / 2) * (Math.PI / 180);

/** Horizontal 25 deg light cone from a ToF sensor, length = measured range. */
function TofBeam({ dir, reading }) {
  const m = TOF_MOUNTS[dir];
  const range = reading ? (reading.clear ? reading.max : reading.range) : 0;
  if (!reading || range <= 0) return null;
  const len = px(range);
  const h = Math.max(2, 2 * len * Math.tan(TOF_HALF_FOV));
  const color = reading.clear ? '34,197,94' : range < 0.15 ? '255,59,59' : range < 0.4 ? '245,158,11' : '91,140,255';
  return (
    <div
      className="r3d-face"
      style={{
        width: len,
        height: h,
        left: 0,
        top: -h / 2,
        transformOrigin: '0 50%',
        transform: `translate3d(${px(m.x)}px, ${px(-m.y)}px, ${px(TOF_Z)}px) rotateZ(${-m.yaw}deg)`,
        clipPath: 'polygon(0 50%, 100% 0, 100% 100%)',
        background: `linear-gradient(90deg, rgba(${color},0.75), rgba(${color},${reading.clear ? 0.05 : 0.35}))`,
      }}
    />
  );
}

const reduceMotion = () =>
  typeof window !== 'undefined' && window.matchMedia?.('(prefers-reduced-motion: reduce)').matches;

export default function Robot3D({
  connected,
  systemState,
  robotPose,
  velocity,
  laserScan,
  telemetry,
  battery,
  className = '',
}) {
  const stageRef = useRef(null);
  const modelRef = useRef(null);
  const leftWheelRef = useRef(null);
  const rightWheelRef = useRef(null);
  const lidarHeadRef = useRef(null);

  const [follow, setFollow] = useState(false);
  const [selected, setSelected] = useState(null);

  // Live values read by the animation loop.
  const live = useRef({ rpmL: 0, rpmR: 0, yaw: 0, follow: false });
  const view = useRef({ yaw: -32, pitch: 64, dragging: false, moved: 0, lastX: 0, lastY: 0, idleAt: 0 });

  const measured = telemetry?.wheels;
  const est = wheelRpm(velocity?.linear, velocity?.angular);
  const rpmL = measured?.leftRpm ?? est.left;
  const rpmR = measured?.rightRpm ?? est.right;
  live.current.rpmL = Number(rpmL) || 0;
  live.current.rpmR = Number(rpmR) || 0;
  live.current.yaw = Number(robotPose?.yaw) || 0;
  live.current.follow = follow;

  // Animation loop: orbit, idle auto-rotate, wheel spin, LiDAR spin.
  useEffect(() => {
    let raf = 0;
    let last = performance.now();
    const ang = { l: 0, r: 0, lidar: 0 };
    const still = reduceMotion();
    const tick = (now) => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      const v = view.current;
      const L = live.current;
      if (!still && !v.dragging && !L.follow && now - v.idleAt > 3500) v.yaw += dt * 6;

      const modelYaw = L.follow ? -(L.yaw * 180) / Math.PI : 0;
      if (stageRef.current) {
        stageRef.current.style.transform = `rotateX(${v.pitch}deg) rotateZ(${v.yaw}deg)`;
      }
      if (modelRef.current) {
        modelRef.current.style.transform = `rotateZ(${modelYaw}deg)`;
      }
      if (!still) {
        // Positive RPM rolls forward; seen from outside, the left wheel turns
        // the opposite way on screen to the right one.
        ang.l = (ang.l + (L.rpmL / 60) * 360 * dt) % 360;
        ang.r = (ang.r - (L.rpmR / 60) * 360 * dt) % 360;
        ang.lidar = (ang.lidar + 220 * dt) % 360;
      }
      leftWheelRef.current?.style.setProperty('--spin', `${ang.l}deg`);
      rightWheelRef.current?.style.setProperty('--spin', `${ang.r}deg`);
      if (lidarHeadRef.current) {
        lidarHeadRef.current.style.transform =
          `translate3d(${px(LIDAR_X)}px, 0px, ${px(DECK_Z + 0.075)}px) rotateZ(${ang.lidar}deg)`;
      }
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, []);

  // Orbit with mouse / touch / pen.
  const onPointerDown = (e) => {
    const v = view.current;
    v.dragging = true;
    v.moved = 0;
    v.lastX = e.clientX;
    v.lastY = e.clientY;
    e.currentTarget.setPointerCapture?.(e.pointerId);
  };
  const onPointerMove = (e) => {
    const v = view.current;
    if (!v.dragging) return;
    const dx = e.clientX - v.lastX;
    const dy = e.clientY - v.lastY;
    v.lastX = e.clientX;
    v.lastY = e.clientY;
    v.moved += Math.abs(dx) + Math.abs(dy);
    v.yaw += dx * 0.45;
    v.pitch = Math.max(35, Math.min(82, v.pitch - dy * 0.3));
  };
  const endDrag = (e) => {
    const v = view.current;
    v.dragging = false;
    v.idleAt = performance.now();
    e.currentTarget.releasePointerCapture?.(e.pointerId);
  };
  const pick = (part) => (e) => {
    e.stopPropagation();
    if (view.current.moved > 5) return; // that was a drag, not a click
    setSelected((s) => (s === part ? null : part));
  };
  const resetView = () => {
    Object.assign(view.current, { yaw: -32, pitch: 64, idleAt: performance.now() });
  };
  const onKeyDown = (e) => {
    const v = view.current;
    const step = { ArrowLeft: [-10, 0], ArrowRight: [10, 0], ArrowUp: [0, -4], ArrowDown: [0, 4] }[e.key];
    if (!step) return;
    e.preventDefault();
    v.yaw += step[0];
    v.pitch = Math.max(35, Math.min(82, v.pitch + step[1]));
    v.idleAt = performance.now();
  };

  // Scan points in the robot frame (LiDAR is mountForwardM ahead of base_link).
  const scanPoints = useMemo(() => {
    if (!connected || !laserScan?.ranges?.length) return [];
    const { ranges } = laserScan;
    const a0 = laserScan.angle_min ?? -Math.PI;
    const inc = laserScan.angle_increment ?? Math.PI / 180;
    const rMin = laserScan.range_min || 0.15;
    const stride = Math.max(1, Math.floor(ranges.length / 360));
    const pts = [];
    for (let i = 0; i < ranges.length; i += stride) {
      const r = ranges[i];
      if (!(r >= rMin && r <= FLOOR_R + LIDAR_X)) continue;
      const a = a0 + i * inc;
      const x = LIDAR_X + r * Math.cos(a);
      const y = r * Math.sin(a);
      if (Math.hypot(x, y) > FLOOR_R) continue;
      pts.push([px(x), px(-y), r]);
    }
    return pts;
  }, [laserScan, connected]);

  const scan = useMemo(() => analyzeScan(connected ? laserScan : null), [laserScan, connected]);
  const bat = batteryView(battery);
  const tofLive = connected && !!telemetry?.tof;
  const imu = connected ? telemetry?.imu : null;
  const hub = connected ? telemetry?.hub : null;
  const tofText = (d) => {
    const t = tofLive ? telemetry.tof[d] : null;
    if (!t) return '--';
    return t.clear ? `clear >${t.max.toFixed(1)} m` : `${t.range.toFixed(2)} m`;
  };
  const state = systemState?.state || 'READY';
  const estop = systemState?.is_emergency_stop || state === 'EMERGENCY_STOP';
  const beacon = !connected ? C.silverDark
    : estop ? '#ff3b3b'
    : state === 'NAVIGATION' ? '#5b8cff'
    : state === 'MAPPING' || state === 'LOCALIZATION' ? C.yellow
    : '#22c55e';
  const moving = Math.abs(Number(velocity?.linear) || 0) > 0.01 || Math.abs(Number(velocity?.angular) || 0) > 0.02;

  const FR = px(FLOOR_R);
  const sideBg = `linear-gradient(to bottom, ${C.gun} 0 20%, ${C.red} 20% 66%, ${C.white} 66% 69%, ${C.red} 69% 100%)`;
  const frontBg = `linear-gradient(to right, ${C.redDark} 0 31%, ${C.white} 31% 34%, ${C.redDark} 34% 80%, ${C.gun} 80%)`;
  const deckBg = `linear-gradient(135deg, ${C.blue} 0%, ${C.blueDark} 100%)`;

  const info = {
    lidar: [
      ['Model', SPEC.lidar.model],
      ['Nearest', scan.hasScan ? `${scan.closest.dist.toFixed(2)} m ${bearingLabel(scan.closest.angleDeg).toLowerCase()}` : 'no scan'],
      ['Valid rays', scan.hasScan ? `${scan.activeRays} / ${scan.totalRays}` : '--'],
      ['Rate', telemetry?.streams?.scan?.live ? `${telemetry.streams.scan.hz.toFixed(1)} Hz rx` : `~${SPEC.lidar.nominalRateHz} Hz nominal`],
    ],
    wheels: [
      ['Motors', '2 × ZLLG50ASM200'],
      ['Left / right', `${Math.round(rpmL)} / ${Math.round(rpmR)} RPM`],
      ['Source', measured ? 'encoders (/joint_states)' : connected ? 'odometry' : 'offline'],
      ['Travel', `${(telemetry?.travelM ?? 0).toFixed(1)} m this session`],
    ],
    tof: [
      ['Sensors', `${SPEC.tof.count} × ${SPEC.tof.model} • ${SPEC.tof.fovDeg}°`],
      ['Front / rear', `${tofText('front')} / ${tofText('rear')}`],
      ['Left / right', `${tofText('left')} / ${tofText('right')}`],
      ['Costmap', 'Nav2 tof_layer (RangeSensorLayer)'],
    ],
    imu: [
      ['Model', hub?.imu?.model || SPEC.imu.model],
      ['Roll / pitch', imu ? `${imu.roll.toFixed(1)}° / ${imu.pitch.toFixed(1)}°` : '--'],
      ['Yaw rate', imu ? `${imu.yawRateDps.toFixed(1)} °/s` : '--'],
      ['Hub', hub ? (hub.connected ? `Nano fw ${hub.firmware}` : 'disconnected') : 'not enabled'],
    ],
    camera: [
      ['Role', 'low obstacles under scan plane'],
      ['Feeds', 'front • obstacles • depth'],
      ['Open', 'Map & Nav → CAMERA tab, or Cameras page'],
    ],
    body: [
      ['Body', `${SPEC.body.lengthM * 1000} × ${SPEC.body.widthM * 1000} × ${SPEC.body.heightM * 1000} mm`],
      ['Driver', `${SPEC.driver.model} • ${SPEC.driver.bus}`],
      ['Battery', `${bat.voltText} V • ${bat.pctText}% (${bat.sourceText})`],
      ['Limits', `${SPEC.drivetrain.maxLinearMps} m/s • ${SPEC.drivetrain.maxAngularRadps} rad/s`],
    ],
  };

  return (
    <div className={`relative ${className}`}>
      <div
        className="r3d-viewport absolute inset-0 rounded-xl focus-visible:outline-2"
        onPointerDown={onPointerDown}
        onPointerMove={onPointerMove}
        onPointerUp={endDrag}
        onPointerCancel={endDrag}
        onKeyDown={onKeyDown}
        tabIndex={0}
        role="img"
        aria-label="3D model of the Optimus AMR. Drag or use arrow keys to orbit."
      >
        <div ref={stageRef} className="r3d-stage">
          <div ref={modelRef} style={{ position: 'absolute' }}>
            {/* Floor: range rings every 0.5 m, LiDAR sweep, live scan points */}
            <div
              className="r3d-floor"
              style={{
                width: FR * 2, height: FR * 2, left: -FR, top: -FR,
                background: `radial-gradient(circle, rgba(47,107,255,0.20) 0%, rgba(47,107,255,0.05) 45%, transparent 70%),
                  repeating-radial-gradient(circle, transparent 0 ${px(0.5) - 1}px, rgba(154,166,185,0.16) ${px(0.5) - 1}px ${px(0.5)}px)`,
              }}
            />
            <div style={{ position: 'absolute', transform: `translate3d(${px(LIDAR_X)}px, 0px, 1px)` }}>
              <div className="r3d-sweep" style={{ width: FR * 1.2, height: FR * 1.2, left: -FR * 0.6, top: -FR * 0.6 }} />
            </div>
            <svg
              className="r3d-face"
              width={FR * 2}
              height={FR * 2}
              viewBox={`${-FR} ${-FR} ${FR * 2} ${FR * 2}`}
              style={{ left: -FR, top: -FR, transform: 'translateZ(2px)', overflow: 'visible' }}
            >
              {scanPoints.map(([x, y, r], i) => (
                <circle key={i} cx={x} cy={y} r={3.2} fill={r < 0.55 ? '#ff3b3b' : r < 1.2 ? C.yellow : '#ff5c69'} opacity={0.9} />
              ))}
            </svg>
            {/* Footprint shadow */}
            <div
              className="r3d-face"
              style={{
                width: px(BODY.l + 0.12), height: px(BODY.w + 0.12),
                left: -px(BODY.l + 0.12) / 2, top: -px(BODY.w + 0.12) / 2,
                transform: 'translateZ(3px)', borderRadius: 18,
                background: 'radial-gradient(closest-side, rgba(0,0,0,0.65), transparent)',
              }}
            />

            {/* Casters */}
            {[[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([sx, sy]) => (
              <Box
                key={`${sx}${sy}`}
                x={sx * (BODY.l / 2 - 0.06)} y={sy * (BODY.w / 2 - 0.06)} z0={0}
                l={0.05} w={0.03} h={BODY.z0}
                top={C.gun} front={C.gunDark} right={'#121a2c'}
              />
            ))}

            {/* Hub motors */}
            <div className={`r3d-part ${selected === 'wheels' ? 'is-selected' : ''}`} onClick={pick('wheels')}>
              <Wheel side="left" spinRef={leftWheelRef} />
              <Wheel side="right" spinRef={rightWheelRef} />
            </div>

            {/* Chassis */}
            <div className={`r3d-part ${selected === 'body' ? 'is-selected' : ''}`} onClick={pick('body')}>
              <Box
                x={0} y={0} z0={BODY.z0} l={BODY.l} w={BODY.w} h={BODY.h}
                top={deckBg} front={frontBg} back={frontBg} right={sideBg}
              />
              {/* Headlights (white) and corner markers (yellow) */}
              {[0.13, -0.13].map((y) => (
                <FrontDecal
                  key={y} x={BODY.l / 2} y={y} z={BODY.z0 + 0.07} w={0.07} h={0.022}
                  className="r3d-headlight"
                  style={{ opacity: moving ? 1 : 0.75 }}
                />
              ))}
              {[[1, 1], [1, -1], [-1, 1], [-1, -1]].map(([sx, sy]) => (
                <Box
                  key={`y${sx}${sy}`}
                  x={sx * (BODY.l / 2 - 0.018)} y={sy * (BODY.w / 2 - 0.018)} z0={DECK_Z}
                  l={0.036} w={0.036} h={0.012}
                  top={C.yellow} front="#d9a800" right="#e6b800"
                />
              ))}
            </div>

            {/* Storage container (silver) with status beacon */}
            <div className={`r3d-part ${selected === 'body' ? 'is-selected' : ''}`} onClick={pick('body')}>
              <Box
                x={-0.08} y={0} z0={DECK_Z} l={0.36} w={0.32} h={0.11}
                top={`linear-gradient(135deg, ${C.white} 0%, ${C.silver} 35%, ${C.silverDark} 100%)`}
                front={C.silverDark} right={`linear-gradient(to bottom, ${C.silverDark}, ${C.silver})`}
              />
              <Disc
                x={-0.2} z={DECK_Z + 0.111} r={0.022}
                className="r3d-beacon"
                background={beacon}
                style={{ '--beacon': beacon }}
              />
            </div>

            {/* LiDAR: base + spinning head */}
            <div className={`r3d-part ${selected === 'lidar' ? 'is-selected' : ''}`} onClick={pick('lidar')}>
              <Box
                x={LIDAR_X} y={0} z0={DECK_Z} l={0.08} w={0.07} h={0.045}
                top={C.gun} front={C.gunDark} right={'#141c2e'}
              />
              <Disc
                x={LIDAR_X} z={DECK_Z + 0.046} r={0.036}
                background={`radial-gradient(circle, ${C.gun} 0 55%, ${C.gunDark} 56%)`}
              />
              <div
                ref={lidarHeadRef}
                className="r3d-face"
                style={{
                  width: px(0.07), height: px(0.07), left: -px(0.035), top: -px(0.035), borderRadius: '50%',
                  background: `conic-gradient(${C.red} 0 30deg, #111827 30deg 360deg)`,
                  boxShadow: '0 0 8px rgba(225,29,46,0.6)',
                }}
              />
            </div>

            {/* ToF ring: sensors on the body edges and their beams */}
            <div className={`r3d-part ${selected === 'tof' ? 'is-selected' : ''}`} onClick={pick('tof')}>
              {Object.entries(TOF_MOUNTS).map(([dir, m]) => {
                const along = dir === 'front' || dir === 'rear';
                return (
                  <Box
                    key={dir}
                    x={m.x + (dir === 'front' ? 0.006 : dir === 'rear' ? -0.006 : 0)}
                    y={m.y + (dir === 'left' ? 0.006 : dir === 'right' ? -0.006 : 0)}
                    z0={TOF_Z - 0.012}
                    l={along ? 0.012 : 0.04}
                    w={along ? 0.04 : 0.012}
                    h={0.024}
                    top={C.gun}
                    front={dir === 'front' || dir === 'rear' ? C.yellow : C.gunDark}
                    right={dir === 'left' || dir === 'right' ? C.yellow : C.gunDark}
                  />
                );
              })}
              {Object.keys(TOF_MOUNTS).map((dir) => (
                <TofBeam key={dir} dir={dir} reading={tofLive ? telemetry.tof[dir] : null} />
              ))}
            </div>

            {/* IMU board on the deck */}
            <div className={`r3d-part ${selected === 'imu' ? 'is-selected' : ''}`} onClick={pick('imu')}>
              <Box
                x={0.16} y={0.12} z0={DECK_Z} l={0.05} w={0.035} h={0.008}
                top={`radial-gradient(circle at 30% 40%, ${C.yellow} 0 12%, ${C.blueDark} 14%)`}
                front={C.blueDark} right={C.blueDark}
              />
            </div>

            {/* Front camera */}
            <div className={`r3d-part ${selected === 'camera' ? 'is-selected' : ''}`} onClick={pick('camera')}>
              <Box
                x={BODY.l / 2 + 0.015} y={0} z0={BODY.z0 + 0.19} l={0.03} w={0.08} h={0.045}
                top={C.gun} front={C.gunDark} right={C.gun}
              />
              <FrontDecal
                x={BODY.l / 2 + 0.031} y={0} z={BODY.z0 + 0.2125} w={0.026} h={0.026}
                style={{ borderRadius: '50%', background: `radial-gradient(circle, ${C.white} 0 18%, ${C.blue} 22% 60%, #050a18 64%)` }}
              />
            </div>
          </div>
        </div>
      </div>

      {/* Controls */}
      <div className="absolute top-2 right-2 flex items-center gap-1.5 z-10">
        <button
          onClick={() => setFollow((f) => !f)}
          aria-pressed={follow}
          className={`flex items-center gap-1 px-2 py-1 rounded-lg text-[10px] font-mono font-bold border cursor-pointer transition-all ${
            follow ? 'bg-sky-500/20 border-sky-400/60 text-sky-200' : 'bg-slate-900/80 border-slate-700 text-slate-300 hover:text-white'
          }`}
          title="Turn the model with the robot's live heading"
        >
          <Compass className="w-3 h-3" /> {follow ? 'HEADING' : 'FREE'}
        </button>
        <button
          onClick={resetView}
          className="flex items-center gap-1 px-2 py-1 rounded-lg text-[10px] font-mono font-bold border bg-slate-900/80 border-slate-700 text-slate-300 hover:text-white cursor-pointer"
          title="Reset view"
        >
          <RotateCcw className="w-3 h-3" />
        </button>
      </div>

      {/* Part picker (also keyboard-accessible) */}
      <div className="absolute bottom-2 left-2 right-2 flex flex-wrap items-end justify-between gap-2 z-10 pointer-events-none">
        <div className="pointer-events-auto min-w-0">
          {selected ? (
            <div className="glass-panel-dark px-3 py-2 font-mono max-w-[260px] oc-rise">
              <div className="text-[10px] font-black text-yellow-300 uppercase tracking-wider mb-1">{PARTS[selected]}</div>
              {info[selected].map(([k, v]) => (
                <div key={k} className="flex justify-between gap-3 text-[10px] leading-relaxed">
                  <span className="text-slate-400">{k}</span>
                  <span className="text-slate-50 font-bold text-right">{v}</span>
                </div>
              ))}
            </div>
          ) : (
            <div className="flex items-center gap-1.5 text-[10px] font-mono text-slate-400">
              <Hand className="w-3 h-3" /> Drag to orbit • tap a part
            </div>
          )}
        </div>
        <div className="pointer-events-auto flex flex-wrap gap-1 justify-end">
          {Object.entries(PARTS).map(([id, label]) => (
            <button
              key={id}
              onClick={() => setSelected((s) => (s === id ? null : id))}
              aria-pressed={selected === id}
              className={`px-2 py-0.5 rounded-md text-[9px] font-mono font-bold border cursor-pointer transition-all ${
                selected === id
                  ? 'bg-yellow-300 text-slate-950 border-yellow-200'
                  : 'bg-slate-900/80 border-slate-700 text-slate-300 hover:text-white hover:border-slate-500'
              }`}
            >
              {label}
            </button>
          ))}
        </div>
      </div>
    </div>
  );
}
