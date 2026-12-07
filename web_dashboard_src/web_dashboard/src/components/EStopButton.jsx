import React from 'react';
import { AlertOctagon, ShieldAlert } from 'lucide-react';

/**
 * E-STOP drawn on top of a camera image, so it stays reachable in fullscreen
 * (which hides the header). Same software stop as the header button.
 */
export default function EStopButton({ connected, systemState, onStop, onReset, className = '' }) {
  const stopped = systemState?.is_emergency_stop || systemState?.state === 'EMERGENCY_STOP';
  const Icon = stopped ? ShieldAlert : AlertOctagon;

  return (
    <button
      onClick={(e) => {
        e.stopPropagation();
        (stopped ? onReset : onStop)();
      }}
      disabled={!connected}
      className={`absolute right-2 z-10 items-center gap-1.5 px-4 py-2 rounded-xl font-mono font-extrabold text-xs text-white border shadow-md cursor-pointer active:scale-95 disabled:opacity-40 disabled:cursor-not-allowed ${
        stopped ? 'bg-emerald-700 border-emerald-500/60' : 'bg-red-600 hover:bg-red-500 border-red-400/60'
      } ${className}`}
    >
      <Icon className="w-4 h-4 shrink-0" />
      {stopped ? 'RESET E-STOP' : 'E-STOP'}
    </button>
  );
}
