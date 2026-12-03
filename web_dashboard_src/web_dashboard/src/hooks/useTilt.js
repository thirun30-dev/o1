import { useCallback } from 'react';

const reduceMotion = () =>
  typeof window !== 'undefined' &&
  window.matchMedia?.('(prefers-reduced-motion: reduce)').matches;

/**
 * Pointer-tracked 3D tilt. Spread the returned handlers on an element that
 * has the `tilt-3d` class; the element's CSS variables do the rest, so no
 * React re-render happens while the pointer moves.
 */
export function useTilt(maxDeg = 6) {
  const onPointerMove = useCallback((e) => {
    if (e.pointerType !== 'mouse' || reduceMotion()) return;
    const el = e.currentTarget;
    const r = el.getBoundingClientRect();
    const px = (e.clientX - r.left) / r.width;
    const py = (e.clientY - r.top) / r.height;
    el.style.setProperty('--ry', `${((px - 0.5) * 2 * maxDeg).toFixed(2)}deg`);
    el.style.setProperty('--rx', `${((0.5 - py) * 2 * maxDeg).toFixed(2)}deg`);
    el.style.setProperty('--mx', `${(px * 100).toFixed(1)}%`);
    el.style.setProperty('--my', `${(py * 100).toFixed(1)}%`);
  }, [maxDeg]);

  const onPointerLeave = useCallback((e) => {
    const el = e.currentTarget;
    el.style.setProperty('--rx', '0deg');
    el.style.setProperty('--ry', '0deg');
  }, []);

  return { onPointerMove, onPointerLeave };
}
