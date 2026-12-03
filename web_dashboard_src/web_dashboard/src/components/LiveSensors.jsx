import React, { useMemo } from 'react';
import { Radar, Disc3, Route, Signal, Camera, BatteryWarning, BatteryFull, Scan, Move3d, OctagonX, Cpu } from 'lucide-react';
import { ROBOT_SPEC } from '../config/robotSpec';
import { analyzeScan, bearingLabel, clearanceStatus } from '../utils/scanAnalysis';
import { useCameraFeeds } from '../hooks/useCameraStream';
import { batteryView } from '../utils/battery';
import { useTilt } from '../hooks/useTilt';

const SPEC = ROBOT_SPEC;
const fmt = (v, d = 2) => (v == null || !Number.isFinite(v) ? '--' : v.toFixed(d));

function Tile({ icon: Icon, title, source, children }) {
  const tilt = useTilt(4);
  return (
    <div {...tilt} className="tilt-3d clay-inset p-3 flex flex-col gap-2 min-w-0">
      <div className="flex items-center justify-between gap-2">
        <span className="flex items-center gap-1.5 text-[10px] font-mono font-bold uppercase tracking-wider text-slate-300">
          <Icon className="w-3.5 h-3.5 text-orange-400 shrink-0" />
          {title}
        </span>
        <span className="text-[9px] font-mono text-slate-500 truncate">{source}</span>
      </div>
      {children}
    </div>
  );
}

/** Top-down robot with the four LiDAR sectors coloured by clearance. */
function ClearanceRing({ scan }) {
  // Sector arcs: SVG angle 0 = up (robot front); ROS +deg = left (counter-clockwise).
  const arc = (centerDeg, r) => {
    const toXY = (deg) => {
      const a = ((-deg - 90) * Math.PI) / 180; // screen coords, front up
      return [50 + r * Math.cos(a), 50 + r * Math.sin(a)];
    };
    const [x1, y1] = toXY(centerDeg + 28);
    const [x2, y2] = toXY(centerDeg - 28);
    return `M ${x1} ${y1} A ${r} ${r} 0 0 1 ${x2} ${y2}`;
  };
  const sectors = [
    { key: 'front', deg: 0 },
    { key: 'left', deg: 90 },
    { key: 'rear', deg: 180 },
    { key: 'right', deg: -90 },
  ];
  const c = scan.closest;
  const dot = (() => {
    if (!scan.hasScan || c.dist == null) return null;
    const rr = 20 + Math.min(c.dist / 4, 1) * 24; // 0..4 m -> ring radius
    const a = ((-c.angleDeg - 90) * Math.PI) / 180;
    return [50 + rr * Math.cos(a), 50 + rr * Math.sin(a)];
  })();

  return (
    <svg viewBox="0 0 100 100" className="w-24 h-24 shrink-0" role="img" aria-label="LiDAR clearance around the robot">
      <circle cx="50" cy="50" r="44" fill="none" stroke="#1e293b" strokeWidth="1" />
      <circle cx="50" cy="50" r="32" fill="none" stroke="#1e293b" strokeWidth="1" strokeDasharray="2 3" />
      {sectors.map((s) => (
        <path
          key={s.key}
          d={arc(s.deg, 40)}
          fill="none"
          stroke={scan[s.key].status.stroke}
          strokeWidth="6"
          strokeLinecap="round"
        />
      ))}
      {/* Robot body 0.60 x 0.40 m, front up */}
      <rect x="42" y="38" width="16" height="24" rx="3" fill="#2457e6" stroke="#e11d2e" strokeWidth="1.5" />
      <path d="M 50 33 L 46 38 L 54 38 Z" fill="#e11d2e" />
      {dot && <circle cx={dot[0]} cy={dot[1]} r="3" fill="#ef4444" stroke="#fff" strokeWidth="0.8" />}
    </svg>
  );
}

/** Signed wheel speed bar, centre = 0, ends = peak RPM. */
function RpmBar({ label, rpm }) {
  const peak = SPEC.motor.peakRpm;
  const known = rpm != null && Number.isFinite(rpm);
  const frac = known ? Math.max(-1, Math.min(1, rpm / peak)) : 0;
  const ratedFrac = SPEC.motor.ratedRpm / peak;
  const over = known && Math.abs(rpm) > SPEC.motor.ratedRpm;
  return (
    <div className="flex flex-col gap-1">
      <div className="flex items-baseline justify-between font-mono">
        <span className="text-[10px] text-slate-400 font-bold">{label}</span>
        <span className={`text-sm font-black ${over ? 'text-amber-400' : 'text-slate-50'}`}>
          {known ? Math.round(rpm) : '--'} <span className="text-[10px] font-medium text-slate-400">RPM</span>
        </span>
      </div>
      <div className="relative h-2 rounded-full bg-slate-800 overflow-hidden">
        <div className="absolute inset-y-0 left-1/2 w-px bg-slate-600" />
        {/* rated RPM marks */}
        <div className="absolute inset-y-0 w-px bg-slate-500/70" style={{ left: `${50 + ratedFrac * 50}%` }} />
        <div className="absolute inset-y-0 w-px bg-slate-500/70" style={{ left: `${50 - ratedFrac * 50}%` }} />
        {known && (
          <div
            className={`absolute inset-y-0 rounded-full transition-all duration-200 ${frac >= 0 ? 'bg-emerald-500' : 'bg-sky-500'}`}
            style={frac >= 0
              ? { left: '50%', width: `${frac * 50}%` }
              : { right: '50%', width: `${-frac * 50}%` }}
          />
        )}
      </div>
    </div>
  );
}

function StreamRow({ topic, stream, note }) {
  const live = stream?.live;
  return (
    <div className="flex items-center justify-between gap-2 text-[10px] font-mono">
      <span className="flex items-center gap-1.5 min-w-0">
        <span className={`h-1.5 w-1.5 rounded-full shrink-0 ${live ? 'bg-emerald-500' : 'bg-slate-500'}`} />
        <span className="text-slate-200 truncate">{topic}</span>
      </span>
      <span className={`shrink-0 ${live ? 'text-slate-300' : 'text-slate-500'}`}>
        {note ?? (live ? `${stream.hz.toFixed(1)} Hz` : stream?.ageMs != null ? `stale ${(stream.ageMs / 1000).toFixed(0)} s` : 'no data')}
      </span>
    </div>
  );
}

/** ToF distance colour: measured from the body edge where the sensor sits. */
const tofTone = (t) => {
  if (!t) return { text: 'text-slate-500', fill: '#48556d', label: 'NO DATA' };
  if (t.clear) return { text: 'text-emerald-400', fill: '#22c55e', label: 'CLEAR' };
  if (t.range < 0.15) return { text: 'text-red-400', fill: '#ff3b3b', label: 'CONTACT' };
  if (t.range < 0.4) return { text: 'text-amber-400', fill: '#f59e0b', label: 'CLOSE' };
  return { text: 'text-sky-300', fill: '#5b8cff', label: 'TARGET' };
};

/** Top view: body with four ToF beams scaled to range. */
function TofRose({ tof }) {
  const maxR = SPEC.tof.maxRangeM;
  const L = 34; // px at max range
  const beam = (dir) => {
    const t = tof?.[dir];
    const len = t ? (t.clear ? L : Math.max(3, (t.range / maxR) * L)) : 0;
    const tone = tofTone(t);
    const geo = {
      front: { x: 50 - 3, y: 32 - len, w: 6, h: len },
      rear: { x: 50 - 3, y: 68, w: 6, h: len },
      left: { x: 36 - len, y: 50 - 3, w: len, h: 6 },
      right: { x: 64, y: 50 - 3, w: len, h: 6 },
    }[dir];
    return <rect key={dir} {...{ x: geo.x, y: geo.y, width: geo.w, height: geo.h }} rx="2" fill={tone.fill} opacity={t?.clear ? 0.35 : 0.9} />;
  };
  return (
    <svg viewBox="0 0 100 100" className="w-24 h-24 shrink-0" role="img" aria-label="ToF distances around the robot">
      <circle cx="50" cy="50" r="46" fill="none" stroke="#1a2640" strokeDasharray="2 3" />
      {['front', 'rear', 'left', 'right'].map(beam)}
      {/* left in ROS is screen-left with the front up */}
      <rect x="36" y="32" width="28" height="36" rx="4" fill="#2457e6" stroke="#e11d2e" strokeWidth="1.5" />
      <path d="M 50 27 L 46 32 L 54 32 Z" fill="#e11d2e" />
    </svg>
  );
}

/** Artificial horizon from roll / pitch. */
function Horizon({ roll = 0, pitch = 0, live }) {
  const shift = Math.max(-30, Math.min(30, pitch * 1.5));
  return (
    <svg viewBox="0 0 100 100" className="w-24 h-24 shrink-0" role="img" aria-label={`Roll ${roll.toFixed(1)} degrees, pitch ${pitch.toFixed(1)} degrees`}>
      <defs>
        <clipPath id="hz-clip"><circle cx="50" cy="50" r="44" /></clipPath>
      </defs>
      <g clipPath="url(#hz-clip)">
        <g transform={`rotate(${-roll} 50 50) translate(0 ${shift})`}>
          <rect x="-50" y="-50" width="200" height="100" fill={live ? '#1f52e0' : '#19243b'} />
          <rect x="-50" y="50" width="200" height="100" fill={live ? '#7e111d' : '#0e162a'} />
          <line x1="-50" y1="50" x2="150" y2="50" stroke="#fff" strokeWidth="1.2" />
          {[-20, -10, 10, 20].map((d) => (
            <line key={d} x1="42" x2="58" y1={50 - d * 1.5} y2={50 - d * 1.5} stroke="#fff" strokeOpacity="0.5" strokeWidth="0.8" />
          ))}
        </g>
      </g>
      <circle cx="50" cy="50" r="44" fill="none" stroke="#33425f" strokeWidth="2" />
      <path d="M 28 50 L 44 50 L 50 56 L 56 50 L 72 50" fill="none" stroke="#ffd23f" strokeWidth="2.2" strokeLinejoin="round" />
    </svg>
  );
}

export default function LiveSensors({ connected, laserScan, velocity, battery, telemetry }) {
  const scan = useMemo(() => analyzeScan(connected ? laserScan : null), [laserScan, connected]);
  const feeds = useCameraFeeds();
  const { wheels, travelM, streams, imu, tof, hub, estopButton } = telemetry;
  const hubLive = connected && hub?.connected;
  const bat = batteryView(battery);
  const closestStatus = clearanceStatus(scan.closest.dist, scan.hasScan);
  const liveFeeds = connected ? feeds.filter((f) => f.live === true).length : 0;

  return (
    <div className="clay-card overflow-hidden">
      <div className="panel-header py-2.5 px-4 bg-slate-950 border-b border-slate-800 text-white">
        <span className="flex items-center gap-2 font-bold text-white text-xs">
          <Signal className="w-4 h-4 text-orange-500" />
          LIVE SENSOR READINGS
        </span>
        <span className={`text-[10px] font-mono px-2 py-0.5 rounded-full border font-bold ${
          connected ? 'bg-emerald-500/10 border-emerald-500/40 text-emerald-300' : 'bg-slate-800 border-slate-700 text-slate-400'
        }`}>
          {connected ? 'MEASURED ON ROBOT' : 'OFFLINE • NO SENSOR DATA'}
        </span>
      </div>

      <div className="p-3.5 grid grid-cols-1 sm:grid-cols-2 xl:grid-cols-3 gap-2.5">
        {/* 1. LiDAR proximity */}
        <Tile icon={Radar} title="LiDAR proximity" source="/scan">
          <div className="flex items-center gap-3">
            <ClearanceRing scan={scan} />
            <div className="min-w-0 font-mono">
              <div className="text-[9px] text-slate-400 font-bold">NEAREST RETURN</div>
              <div className={`text-2xl font-black ${closestStatus.color}`}>
                {fmt(scan.closest.dist)} <span className="text-[11px] font-medium text-slate-400">m</span>
              </div>
              <div className="text-[10px] text-slate-300 truncate">
                {scan.hasScan ? `${bearingLabel(scan.closest.angleDeg)} • ${scan.closest.angleDeg}°` : 'waiting for /scan'}
              </div>
              <div className={`text-[9px] font-bold mt-0.5 ${closestStatus.color}`}>{closestStatus.label}</div>
            </div>
          </div>
          <div className="grid grid-cols-4 gap-1 text-center font-mono">
            {['front', 'left', 'right', 'rear'].map((k) => (
              <div key={k} className={`rounded-lg border px-1 py-1 ${scan[k].status.bg}`}>
                <div className="text-[8px] text-slate-400 font-bold uppercase">{k}</div>
                <div className={`text-[11px] font-black ${scan[k].status.color}`}>{fmt(scan[k].dist, 1)}</div>
              </div>
            ))}
          </div>
          <div className="text-[9px] font-mono text-slate-500">
            {scan.hasScan ? `${scan.activeRays} / ${scan.totalRays} rays valid` : `${SPEC.lidar.model} • ${SPEC.lidar.fovDeg}°`}
            {' • '}from LiDAR centre
          </div>
        </Tile>

        {/* 2. Wheel encoders */}
        <Tile icon={Disc3} title="Wheel encoders" source="/joint_states">
          <RpmBar label="LEFT" rpm={wheels?.leftRpm} />
          <RpmBar label="RIGHT" rpm={wheels?.rightRpm} />
          <div className="grid grid-cols-2 gap-1.5 font-mono text-[10px] pt-0.5">
            <div className="bg-slate-900 border border-slate-800 rounded-lg p-1.5">
              <span className="text-slate-400 block text-[9px]">L GROUND</span>
              <span className="text-slate-100 font-bold">{fmt(wheels?.leftMps)} m/s</span>
            </div>
            <div className="bg-slate-900 border border-slate-800 rounded-lg p-1.5">
              <span className="text-slate-400 block text-[9px]">R GROUND</span>
              <span className="text-slate-100 font-bold">{fmt(wheels?.rightMps)} m/s</span>
            </div>
          </div>
          <div className="text-[9px] font-mono text-slate-500">
            {wheels ? `${SPEC.driver.model} feedback` : 'waiting for /joint_states'} • rated {SPEC.motor.ratedRpm} / peak {SPEC.motor.peakRpm} RPM
          </div>
        </Tile>

        {/* 3. Odometry */}
        <Tile icon={Route} title="Odometry" source="/odom">
          <div className="grid grid-cols-2 gap-1.5 font-mono">
            <div>
              <div className="text-[9px] text-slate-400 font-bold">LINEAR</div>
              <div className="text-xl font-black text-emerald-400">
                {connected && streams.odom.live ? fmt(Number(velocity?.linear)) : '--'} <span className="text-[10px] font-medium text-slate-400">m/s</span>
              </div>
            </div>
            <div>
              <div className="text-[9px] text-slate-400 font-bold">ANGULAR</div>
              <div className="text-xl font-black text-sky-400">
                {connected && streams.odom.live ? fmt(Number(velocity?.angular)) : '--'} <span className="text-[10px] font-medium text-slate-400">rad/s</span>
              </div>
            </div>
          </div>
          <div className="bg-slate-900 border border-slate-800 rounded-lg p-2 font-mono">
            <div className="text-[9px] text-slate-400 font-bold">WHEEL TRAVEL THIS SESSION</div>
            <div className="text-lg font-black text-slate-50">
              {connected ? fmt(travelM) : '--'} <span className="text-[10px] font-medium text-slate-400">m</span>
            </div>
          </div>
          <div className="text-[9px] font-mono text-slate-500">
            Limits {SPEC.drivetrain.maxLinearMps} m/s • {SPEC.drivetrain.maxAngularRadps} rad/s
          </div>
        </Tile>

        {/* 4. ToF ring (sensor hub) */}
        <Tile icon={Scan} title="ToF ring" source="/tof/*">
          <div className="flex items-center gap-3">
            <TofRose tof={tof} />
            <div className="grid grid-cols-2 gap-1 flex-1 min-w-0 font-mono">
              {['front', 'rear', 'left', 'right'].map((d) => {
                const t = tof?.[d];
                const tone = tofTone(t);
                return (
                  <div key={d} className="bg-slate-900 border border-slate-800 rounded-lg px-1.5 py-1">
                    <div className="text-[8px] text-slate-400 font-bold uppercase">{d}</div>
                    <div className={`text-[12px] font-black ${tone.text}`}>
                      {t ? (t.clear ? `>${t.max.toFixed(1)}` : t.range.toFixed(2)) : '--'}
                      <span className="text-[9px] font-medium text-slate-400"> m</span>
                    </div>
                  </div>
                );
              })}
            </div>
          </div>
          <div className="text-[9px] font-mono text-slate-500">
            {tof ? `${SPEC.tof.count} × ${SPEC.tof.model} • ${SPEC.tof.fovDeg}° cone • from body edge`
              : hubLive ? 'sensor hub up • no ToF data' : 'waiting for sensor hub'}
          </div>
        </Tile>

        {/* 5. IMU (sensor hub) */}
        <Tile icon={Move3d} title="IMU" source="/imu/data_raw">
          <div className="flex items-center gap-3">
            <Horizon roll={imu?.roll ?? 0} pitch={imu?.pitch ?? 0} live={!!imu} />
            <div className="grid grid-cols-2 gap-x-3 gap-y-1 font-mono flex-1 min-w-0">
              {[
                ['ROLL', imu ? `${imu.roll.toFixed(1)}°` : '--'],
                ['PITCH', imu ? `${imu.pitch.toFixed(1)}°` : '--'],
                ['YAW RATE', imu ? `${imu.yawRateDps.toFixed(1)}°/s` : '--'],
                ['ACCEL', imu ? `${imu.accelG.toFixed(2)} g` : '--'],
              ].map(([k, v]) => (
                <div key={k}>
                  <div className="text-[8px] text-slate-400 font-bold">{k}</div>
                  <div className="text-[13px] font-black text-slate-50">{v}</div>
                </div>
              ))}
            </div>
          </div>
          <div className="text-[9px] font-mono text-slate-500 truncate">
            {imu
              ? `${hub?.imu?.model || SPEC.imu.model} • ${hub?.imu?.temperature_c ?? '--'} °C${hub?.imu?.gyro_bias_ready === false ? ' • calibrating gyro, keep still' : ''}`
              : hubLive ? `IMU ${hub?.imu?.model || 'not detected'}` : 'waiting for sensor hub'}
          </div>
        </Tile>

        {/* 6. Data streams */}
        <Tile icon={Signal} title="Data streams" source="received here">
          <div className="flex flex-col gap-1.5">
            <StreamRow topic="/scan" stream={streams.scan} />
            <StreamRow topic="/odom" stream={streams.odom} />
            <StreamRow topic="/joint_states" stream={streams.jointStates} />
            <StreamRow topic="/imu/data_raw" stream={streams.imu} />
            <StreamRow
              topic="/tof/* (×4)"
              stream={streams.tof}
              note={streams.tof?.live ? `${(streams.tof.hz / 4).toFixed(1)} Hz each` : undefined}
            />
            <div className="flex items-center justify-between gap-2 text-[10px] font-mono">
              <span className="flex items-center gap-1.5">
                <Cpu className="w-3 h-3 text-slate-400" />
                <span className="text-slate-200">sensor hub</span>
              </span>
              <span className={hubLive ? 'text-emerald-400' : 'text-slate-500'}>
                {!connected ? 'no data' : hubLive ? `fw ${hub.firmware} • ${hub.rx_errors} bad` : hub ? 'disconnected' : 'not enabled'}
              </span>
            </div>
            <div className="flex items-center justify-between gap-2 text-[10px] font-mono">
              <span className="flex items-center gap-1.5">
                <OctagonX className={`w-3 h-3 ${estopButton ? 'text-red-400' : 'text-slate-400'}`} />
                <span className="text-slate-200">E-stop button</span>
              </span>
              <span className={estopButton ? 'text-red-400 font-black animate-pulse' : estopButton === false ? 'text-emerald-400' : 'text-slate-500'}>
                {estopButton == null || !connected ? 'no data' : estopButton ? 'PRESSED' : 'released'}
              </span>
            </div>
            <div className="flex items-center justify-between gap-2 text-[10px] font-mono">
              <span className="flex items-center gap-1.5">
                <Camera className="w-3 h-3 text-slate-400" />
                <span className="text-slate-200">cameras</span>
              </span>
              <span className={liveFeeds ? 'text-slate-300' : 'text-slate-500'}>
                {connected ? `${liveFeeds} / ${feeds.length} live` : 'no data'}
              </span>
            </div>
            <div
              className="flex items-center justify-between gap-2 text-[10px] font-mono"
              title={bat.measured ? 'Pack voltage measured by the sensor hub' : 'Sensor hub not connected; amr_system_manager publishes a simulated value'}
            >
              <span className="flex items-center gap-1.5">
                {bat.measured
                  ? <BatteryFull className="w-3 h-3 text-emerald-400" />
                  : <BatteryWarning className="w-3 h-3 text-amber-400" />}
                <span className="text-slate-200">battery</span>
              </span>
              <span className={bat.measured ? 'text-emerald-400' : 'text-amber-400'}>{bat.voltText} V • {bat.sourceText}</span>
            </div>
          </div>
          <div className="text-[9px] font-mono text-slate-500 mt-auto">
            Rates as received through rosbridge (throttled to 10–20 Hz)
          </div>
        </Tile>
      </div>
    </div>
  );
}
