import React, { useMemo } from 'react';
import { Cpu, Gauge, Radar, Disc3 } from 'lucide-react';
import Robot3D from './Robot3D';
import { ROBOT_SPEC } from '../config/robotSpec';
import { analyzeScan, clearanceStatus, bearingLabel } from '../utils/scanAnalysis';
import { useTilt } from '../hooks/useTilt';

const SPEC = ROBOT_SPEC;

function StatChip({ icon: Icon, label, value, unit, sub, tone = 'text-slate-50', accent }) {
  const tilt = useTilt(8);
  return (
    <div {...tilt} className="tilt-3d clay-inset p-2.5 min-w-0">
      <div className="flex items-center gap-1.5 text-[9px] font-mono font-bold uppercase tracking-wider text-slate-400">
        <Icon className={`w-3 h-3 ${accent}`} />
        {label}
      </div>
      <div className={`text-lg font-black font-mono leading-tight ${tone}`} style={{ transform: 'translateZ(18px)' }}>
        {value} {unit && <span className="text-[10px] font-medium text-slate-400">{unit}</span>}
      </div>
      <div className="text-[9px] font-mono text-slate-400 truncate">{sub}</div>
    </div>
  );
}

export default function OptimusHero({
  connected, systemState, robotPose, velocity, laserScan, telemetry, battery,
}) {
  const scan = useMemo(() => analyzeScan(connected ? laserScan : null), [laserScan, connected]);
  const near = clearanceStatus(scan.closest.dist, scan.hasScan);
  const state = systemState?.state || 'READY';
  const estop = systemState?.is_emergency_stop || state === 'EMERGENCY_STOP';
  const wheels = telemetry?.wheels;
  const lin = Number(velocity?.linear) || 0;

  return (
    <section className="clay-card relative overflow-hidden oc-rise" aria-label="Optimus overview">
      {/* Corner accents: red top-left, blue bottom-right, yellow tick */}
      <div className="absolute -top-24 -left-24 w-72 h-72 rounded-full bg-orange-500/20 blur-3xl pointer-events-none" />
      <div className="absolute -bottom-28 -right-20 w-80 h-80 rounded-full bg-sky-500/20 blur-3xl pointer-events-none" />

      <div className="relative grid grid-cols-1 lg:grid-cols-12 gap-3 p-4 sm:p-5">
        {/* Wordmark + live stats */}
        <div className="lg:col-span-5 flex flex-col justify-between gap-4 min-w-0">
          <div>
            <div className="flex items-center gap-2 text-[10px] font-mono font-black uppercase tracking-[0.2em]">
              <span className="h-1.5 w-4 bg-yellow-300 rounded-sm" />
              <span className="text-yellow-300">Autonomous Mobile Robot</span>
            </div>
            <h2 className="oc-wordmark font-black tracking-[0.08em] leading-none mt-2 text-5xl sm:text-6xl xl:text-7xl select-none">
              OPTIMUS
            </h2>
            <div className="flex items-center gap-1 mt-3" aria-hidden="true">
              <span className="h-1 w-16 rounded-full bg-orange-500" />
              <span className="h-1 w-6 rounded-full bg-slate-300" />
              <span className="h-1 w-16 rounded-full bg-sky-500" />
              <span className="h-1 w-1.5 rounded-full bg-white" />
            </div>
            <p className="text-[11px] font-mono text-slate-300 mt-3 leading-relaxed">
              {SPEC.body.lengthM * 1000} × {SPEC.body.widthM * 1000} × {SPEC.body.heightM * 1000} mm • differential drive •{' '}
              {SPEC.lidar.model} • {SPEC.driver.model}
            </p>
          </div>

          <div className="grid grid-cols-2 gap-2">
            <StatChip
              icon={Cpu} label="Mode" accent="text-orange-400"
              value={estop ? 'E-STOP' : state}
              tone={estop ? 'text-red-400' : 'text-slate-50'}
              sub={connected ? `map ${systemState?.active_map || '—'}` : 'robot offline'}
            />
            <StatChip
              icon={Gauge} label="Speed" accent="text-sky-400"
              value={lin.toFixed(2)} unit="m/s"
              tone="text-sky-300"
              sub={`ω ${(Number(velocity?.angular) || 0).toFixed(2)} rad/s • max ${SPEC.drivetrain.maxLinearMps}`}
            />
            <StatChip
              icon={Radar} label="Nearest" accent="text-orange-400"
              value={scan.hasScan ? scan.closest.dist.toFixed(2) : '--'} unit="m"
              tone={near.color}
              sub={scan.hasScan ? `${bearingLabel(scan.closest.angleDeg).toLowerCase()} • ${near.label.toLowerCase()}` : 'waiting for /scan'}
            />
            <StatChip
              icon={Disc3} label="Wheels" accent="text-sky-400"
              value={wheels ? `${Math.round(wheels.leftRpm ?? 0)}/${Math.round(wheels.rightRpm ?? 0)}` : '--'} unit="RPM"
              sub={wheels ? `${telemetry.travelM.toFixed(1)} m travelled` : 'waiting for encoders'}
            />
          </div>
        </div>

        {/* 3D robot */}
        <Robot3D
          className="lg:col-span-7 h-[280px] sm:h-[320px] lg:h-auto lg:min-h-[340px] rounded-xl border border-slate-800/80 bg-slate-950/40"
          connected={connected}
          systemState={systemState}
          robotPose={robotPose}
          velocity={velocity}
          laserScan={laserScan}
          telemetry={telemetry}
          battery={battery}
        />
      </div>
    </section>
  );
}
