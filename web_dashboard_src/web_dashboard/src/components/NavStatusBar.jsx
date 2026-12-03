import React from 'react';
import {
  Cpu, Navigation, Crosshair, Gauge, BatteryFull, BatteryWarning, OctagonX, Scan, XCircle,
} from 'lucide-react';
import { batteryView } from '../utils/battery';

const MODE_TONE = {
  READY: 'text-emerald-300 border-emerald-500/40 bg-emerald-500/10',
  MAPPING: 'text-yellow-200 border-yellow-400/40 bg-yellow-400/10',
  LOCALIZATION: 'text-sky-200 border-sky-400/40 bg-sky-500/10',
  NAVIGATION: 'text-sky-200 border-sky-400/50 bg-sky-500/15',
  EMERGENCY_STOP: 'text-red-200 border-red-500/60 bg-red-500/20 animate-pulse',
};

function Cell({ icon: Icon, label, children, tone = 'text-orange-400' }) {
  return (
    <div className="flex items-center gap-2 min-w-0 px-3 py-2">
      <Icon className={`w-4 h-4 shrink-0 ${tone}`} />
      <div className="min-w-0">
        <div className="text-[9px] font-mono font-bold uppercase tracking-wider text-slate-400">{label}</div>
        <div className="text-xs font-mono font-black text-slate-50 truncate">{children}</div>
      </div>
    </div>
  );
}

/** One-line operating picture for the map screen. */
export default function NavStatusBar({
  connected, systemState, navStatus, robotPose, velocity, battery, telemetry, onCancelNavigation,
}) {
  const state = systemState?.state || 'READY';
  const estop = systemState?.is_emergency_stop || state === 'EMERGENCY_STOP';
  const mode = estop ? 'EMERGENCY_STOP' : state;
  const nav = navStatus?.status || 'IDLE';
  const navigating = nav === 'NAVIGATING';
  const bat = batteryView(battery);
  const hub = connected ? telemetry?.hub : null;
  const tof = connected ? telemetry?.tof : null;
  const nearestTof = tof
    ? Object.entries(tof).filter(([, t]) => t && !t.clear && t.range != null)
      .sort((a, b) => a[1].range - b[1].range)[0]
    : null;
  const estopButton = connected ? telemetry?.estopButton : null;

  return (
    <div className="clay-card overflow-hidden oc-rise">
      <div className="grid grid-cols-2 sm:grid-cols-3 lg:grid-cols-6 divide-x divide-y lg:divide-y-0 divide-slate-800/80">
        <div className="flex items-center gap-2 px-3 py-2 min-w-0">
          <Cpu className="w-4 h-4 shrink-0 text-orange-400" />
          <div className="min-w-0">
            <div className="text-[9px] font-mono font-bold uppercase tracking-wider text-slate-400">Mode</div>
            <span className={`inline-block text-[11px] font-mono font-black px-2 py-0.5 rounded-md border ${MODE_TONE[mode] || MODE_TONE.READY}`}>
              {mode.replace('_', ' ')}
            </span>
          </div>
        </div>

        <div className="flex items-center justify-between gap-2 px-3 py-2 min-w-0 sm:col-span-2 lg:col-span-1">
          <div className="flex items-center gap-2 min-w-0">
            <Navigation className={`w-4 h-4 shrink-0 ${navigating ? 'text-sky-400 animate-pulse' : 'text-sky-400'}`} />
            <div className="min-w-0">
              <div className="text-[9px] font-mono font-bold uppercase tracking-wider text-slate-400">Nav2</div>
              <div className="text-xs font-mono font-black text-slate-50 truncate">
                {nav}
                {navigating && navStatus?.distance_remaining != null && (
                  <span className="text-sky-300"> • {Number(navStatus.distance_remaining).toFixed(2)} m</span>
                )}
              </div>
              {navStatus?.target && <div className="text-[9px] font-mono text-slate-400 truncate">→ {navStatus.target}</div>}
            </div>
          </div>
          {navigating && (
            <button
              onClick={onCancelNavigation}
              className="shrink-0 flex items-center gap-1 px-2 py-1 rounded-lg text-[10px] font-mono font-black bg-red-600 hover:bg-red-500 text-white cursor-pointer"
              title="Cancel the current Nav2 goal"
            >
              <XCircle className="w-3 h-3" /> CANCEL
            </button>
          )}
        </div>

        <Cell icon={Crosshair} label={`Pose • ${robotPose?.frame_id || 'map'}`} tone="text-sky-400">
          {Number(robotPose?.x || 0).toFixed(2)}, {Number(robotPose?.y || 0).toFixed(2)} m •{' '}
          {Number(robotPose?.yaw_deg ?? ((robotPose?.yaw || 0) * 180) / Math.PI).toFixed(0)}°
        </Cell>

        <Cell icon={Gauge} label="Speed" tone="text-emerald-400">
          {Number(velocity?.linear || 0).toFixed(2)} m/s • {Number(velocity?.angular || 0).toFixed(2)} rad/s
        </Cell>

        <Cell icon={Scan} label="Closest ToF" tone="text-yellow-300">
          {!tof
            ? <span className="text-slate-500">{hub?.connected ? 'no data' : 'hub offline'}</span>
            : nearestTof
              ? <span className={nearestTof[1].range < 0.15 ? 'text-red-400' : nearestTof[1].range < 0.4 ? 'text-amber-400' : ''}>
                {nearestTof[0]} {nearestTof[1].range.toFixed(2)} m
              </span>
              : <span className="text-emerald-400">all clear</span>}
        </Cell>

        <div className="flex items-center gap-3 px-3 py-2 min-w-0">
          <div className="flex items-center gap-2 min-w-0">
            {bat.measured
              ? <BatteryFull className="w-4 h-4 shrink-0 text-emerald-400" />
              : <BatteryWarning className="w-4 h-4 shrink-0 text-amber-400" />}
            <div className="min-w-0">
              <div className="text-[9px] font-mono font-bold uppercase tracking-wider text-slate-400">Battery</div>
              <div className="text-xs font-mono font-black text-slate-50 truncate">
                {bat.voltText} V <span className={bat.measured ? 'text-slate-400' : 'text-amber-400'}>{bat.sourceText === 'measured' ? '' : '(sim)'}</span>
              </div>
            </div>
          </div>
          <div
            className={`ml-auto flex items-center gap-1 text-[9px] font-mono font-black px-1.5 py-0.5 rounded-md border ${
              estopButton ? 'bg-red-600 border-red-400 text-white animate-pulse'
                : estopButton === false ? 'border-slate-700 text-slate-400' : 'border-slate-800 text-slate-600'
            }`}
            title="Hardware E-stop button (read by the sensor hub)"
          >
            <OctagonX className="w-3 h-3" /> {estopButton ? 'HW STOP' : estopButton === false ? 'HW OK' : 'HW --'}
          </div>
        </div>
      </div>
    </div>
  );
}
