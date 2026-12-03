import React, { useCallback } from 'react';
import badge from '../assets/optimus-badge.png';

/*
 * The Optimus badge as a small CSS-3D object: the cut-out image is stacked
 * into a thick "enamelled metal" piece (red-tinted edge layers behind a
 * silver face with a moving shine), floats, sways and tilts toward the
 * pointer. `state` drives the motion and glow:
 *   idle      slow sway, silver/blue glow
 *   listening red pulsing glow, quicker sway
 *   working   full spins (robot executing a command)
 *   speaking  blue glow pulse (reply being spoken)
 *   offline   still, dimmed
 */

const LAYERS = 14;

const GLOW = {
  idle: 'rgba(91, 140, 255, 0.55)',
  listening: 'rgba(255, 59, 59, 0.85)',
  working: 'rgba(255, 210, 63, 0.8)',
  speaking: 'rgba(47, 107, 255, 0.9)',
  offline: 'rgba(154, 166, 185, 0.25)',
};

export default function OptimusBadge3D({ size = 56, state = 'idle', interactive = true, className = '' }) {
  const depth = Math.max(4, size * 0.13); // px of "metal" thickness

  const onMove = useCallback((e) => {
    if (!interactive || e.pointerType !== 'mouse') return;
    const el = e.currentTarget;
    const r = el.getBoundingClientRect();
    el.style.setProperty('--bx', `${(((e.clientY - r.top) / r.height) - 0.5) * -40}deg`);
    el.style.setProperty('--by', `${(((e.clientX - r.left) / r.width) - 0.5) * 50}deg`);
  }, [interactive]);
  const onLeave = useCallback((e) => {
    e.currentTarget.style.setProperty('--bx', '0deg');
    e.currentTarget.style.setProperty('--by', '0deg');
  }, []);

  return (
    <div
      className={`oc-badge oc-badge--${state} ${className}`}
      style={{ width: size, height: size, '--glow': GLOW[state] || GLOW.idle }}
      onPointerMove={onMove}
      onPointerLeave={onLeave}
      aria-hidden="true"
    >
      <div className="oc-badge__pedestal" />
      <div className="oc-badge__float">
        <div className="oc-badge__tilt">
          <div className="oc-badge__spin">
            {Array.from({ length: LAYERS }, (_, i) => {
              const z = -depth + (i / (LAYERS - 1)) * depth;
              const isFace = i === LAYERS - 1;
              return (
                <img
                  key={i}
                  src={badge}
                  alt=""
                  draggable="false"
                  className={`oc-badge__layer ${isFace ? 'oc-badge__face' : i === 0 ? 'oc-badge__back' : 'oc-badge__edge'}`}
                  style={{ transform: `translateZ(${z.toFixed(2)}px)` }}
                />
              );
            })}
            {/* Light sweep across the silver face, masked to the badge shape */}
            <div
              className="oc-badge__shine"
              style={{
                transform: `translateZ(${(0.3).toFixed(2)}px)`,
                WebkitMaskImage: `url(${badge})`,
                maskImage: `url(${badge})`,
              }}
            />
          </div>
        </div>
      </div>
    </div>
  );
}
