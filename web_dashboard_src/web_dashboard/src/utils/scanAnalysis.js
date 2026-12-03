import { ROBOT_SPEC } from '../config/robotSpec';

// Distances are measured from the LiDAR. The thresholds are the robot's real
// geometry, not stop/slow zones (the robot has no distance-based stop).
export const BODY_RING_M = Number(ROBOT_SPEC.body.footprintCornerM.toFixed(2));
export const INFLATION_M = ROBOT_SPEC.navigation.inflationRadiusM;

const STATUS = {
  NONE: { key: 'NONE', label: 'NO SCAN', color: 'text-slate-400', bg: 'bg-slate-800/40 border-slate-700', dot: 'bg-slate-400', stroke: '#64748b' },
  BODY: { key: 'BODY', label: 'AT BODY EDGE', color: 'text-red-400', bg: 'bg-red-500/10 border-red-500/40', dot: 'bg-red-500', stroke: '#ef4444' },
  INFLATION: { key: 'INFLATION', label: 'IN NAV2 INFLATION', color: 'text-amber-400', bg: 'bg-amber-500/10 border-amber-500/40', dot: 'bg-amber-500', stroke: '#f59e0b' },
  CLEAR: { key: 'CLEAR', label: 'CLEAR', color: 'text-emerald-400', bg: 'bg-emerald-500/10 border-emerald-500/40', dot: 'bg-emerald-500', stroke: '#22c55e' },
};

export function clearanceStatus(dist, hasScan = true) {
  if (!hasScan || dist == null) return STATUS.NONE;
  if (dist < BODY_RING_M) return STATUS.BODY;
  if (dist < INFLATION_M) return STATUS.INFLATION;
  return STATUS.CLEAR;
}

/**
 * Summarise a sensor_msgs/LaserScan: valid returns, the closest return and
 * the closest return in four 60° sectors around the robot heading
 * (front 0°, left +90°, rear 180°, right -90°; REP-103 counter-clockwise).
 * /scan is already rotated by front_scan_filter so 0° is the robot's front.
 */
export function analyzeScan(laserScan) {
  let front = Infinity;
  let right = Infinity;
  let rear = Infinity;
  let left = Infinity;
  let closest = { dist: Infinity, angleDeg: 0 };
  let totalRays = 0;
  let activeRays = 0;

  // CBOR delivers ranges as a Float32Array, not an Array.
  if (laserScan?.ranges?.length > 0) {
    const ranges = laserScan.ranges;
    totalRays = ranges.length;
    const minAngle = laserScan.angle_min != null ? laserScan.angle_min : -Math.PI;
    const inc = laserScan.angle_increment != null ? laserScan.angle_increment : (Math.PI / 180);
    const minRange = laserScan.range_min || 0.15;
    const maxRange = laserScan.range_max || ROBOT_SPEC.lidar.rangeM;

    for (let i = 0; i < ranges.length; i++) {
      const r = ranges[i];
      if (!(r >= minRange && r <= maxRange)) continue;
      activeRays++;
      const ang = Math.atan2(Math.sin(minAngle + i * inc), Math.cos(minAngle + i * inc));
      const deg = ang * (180 / Math.PI);

      if (r < closest.dist) closest = { dist: r, angleDeg: Math.round(deg) };

      if (deg >= -30 && deg <= 30) front = Math.min(front, r);
      else if (deg >= 60 && deg <= 120) left = Math.min(left, r);
      else if (deg >= 150 || deg <= -150) rear = Math.min(rear, r);
      else if (deg >= -120 && deg <= -60) right = Math.min(right, r);
    }
  }

  const hasScan = totalRays > 0;
  const maxRange = ROBOT_SPEC.lidar.rangeM;
  // No return in a sector means nothing within range: report the max range.
  const sector = (d) => {
    const dist = !hasScan ? null : Number.isFinite(d) ? d : maxRange;
    return { dist, status: clearanceStatus(dist, hasScan) };
  };

  return {
    hasScan,
    front: sector(front),
    right: sector(right),
    rear: sector(rear),
    left: sector(left),
    closest: !hasScan
      ? { dist: null, angleDeg: 0 }
      : Number.isFinite(closest.dist) ? closest : { dist: maxRange, angleDeg: 0 },
    totalRays,
    activeRays,
  };
}

/** Human bearing for a scan angle in degrees (0 = ahead, + = left). */
export function bearingLabel(deg) {
  const a = Math.abs(deg);
  if (a <= 22) return 'AHEAD';
  if (a >= 158) return 'BEHIND';
  const side = deg > 0 ? 'LEFT' : 'RIGHT';
  if (a < 68) return `FRONT-${side}`;
  if (a <= 112) return side;
  return `REAR-${side}`;
}
