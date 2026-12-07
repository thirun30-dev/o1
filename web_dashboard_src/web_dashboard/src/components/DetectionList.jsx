import React from 'react';
import { useDetections } from '../hooks/useCameraStream';

/** Hospital equipment currently in view, with a count per class. */
export default function DetectionList({ connected }) {
  const counts = useDetections(connected);
  const entries = Object.entries(counts || {});

  return (
    <div className="flex flex-wrap items-center gap-1.5 font-mono text-[10px] font-bold" aria-live="polite">
      <span className="text-slate-400">DETECTED:</span>
      {entries.map(([label, n]) => (
        <span key={label} className="px-2 py-0.5 rounded-full border bg-emerald-500/15 text-emerald-300 border-emerald-500/40">
          {label.replace(/_/g, ' ')} × {n}
        </span>
      ))}
      {!entries.length && (
        <span className="text-slate-500">{counts ? 'nothing in view' : 'no detector data'}</span>
      )}
    </div>
  );
}
