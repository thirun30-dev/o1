import { useEffect, useRef, useState } from 'react';
import rosConnection from '../ros/rosConnection';
import { ROBOT_SPEC } from '../config/robotSpec';

/**
 * Measured sensor telemetry derived from the robot's own streams:
 *   /joint_states  ZLAC8015D encoder feedback -> measured wheel RPM, wheel travel
 *   /scan, /odom   receive rate and age of the last message
 *   /imu/data_raw  MPU9250 (sensor hub) -> roll/pitch from gravity, yaw rate
 *   /tof/*         4 x VL53L0X (sensor hub) ranges
 *   /amr/sensor_hub/status, /amr/estop_button  hub health and E-stop button
 *
 * Rates are what the dashboard receives. rosbridge throttles each stream
 * (scan/joint_states 100 ms, odom 50 ms), so they are capped at 10 / 20 Hz.
 *
 * Values are kept in refs and published as one snapshot every 250 ms so a
 * fast stream does not re-render the page on every message.
 */

const STREAMS = ['jointStates', 'scan', 'odom', 'imu', 'tof'];
const TOF_DIRS = ['front', 'rear', 'left', 'right'];
const RATE_WINDOW_MS = 3000;
const STALE_MS = 1500;
const PUBLISH_MS = 250;
// Ignore encoder jumps (driver restart / counter reset) bigger than this.
const MAX_STEP_M = 1.0;

const RAD_S_TO_RPM = 60 / (2 * Math.PI);

function findJoint(names, side) {
  if (!names) return -1;
  const exact = names.indexOf(`${side}_joint`);
  if (exact >= 0) return exact;
  return names.findIndex((n) => typeof n === 'string' && n.toLowerCase().includes(side));
}

const emptyStream = () => ({ hz: 0, ageMs: null, live: false });

function emptySnapshot() {
  return {
    wheels: null,
    travelM: 0,
    imu: null,
    tof: null,
    hub: null,
    estopButton: null,
    streams: Object.fromEntries(STREAMS.map((s) => [s, emptyStream()])),
  };
}

/** Roll / pitch (deg) from the gravity vector; valid while not accelerating hard. */
function attitudeFromAccel(ax, ay, az) {
  const roll = Math.atan2(ay, az) * (180 / Math.PI);
  const pitch = Math.atan2(-ax, Math.hypot(ay, az)) * (180 / Math.PI);
  return { roll, pitch };
}

export function useSensorTelemetry(connected) {
  const [snapshot, setSnapshot] = useState(emptySnapshot);

  const arrivalsRef = useRef(Object.fromEntries(STREAMS.map((s) => [s, []])));
  const wheelsRef = useRef(null);
  const lastPosRef = useRef(null);
  const travelRef = useRef(0);
  const imuRef = useRef(null);
  const tofRef = useRef({});
  const hubRef = useRef(null);
  const estopRef = useRef(null);

  useEffect(() => {
    const mark = (stream) => {
      const list = arrivalsRef.current[stream];
      const now = performance.now();
      list.push(now);
      while (list.length && now - list[0] > RATE_WINDOW_MS) list.shift();
    };

    const onJointStates = (msg) => {
      mark('jointStates');
      const li = findJoint(msg?.name, 'left');
      const ri = findJoint(msg?.name, 'right');
      if (li < 0 || ri < 0) return;
      const vel = msg.velocity || [];
      const pos = msg.position || [];
      const lv = Number(vel[li]);
      const rv = Number(vel[ri]);
      const r = ROBOT_SPEC.drivetrain.wheelRadiusM;

      wheelsRef.current = {
        leftRadps: Number.isFinite(lv) ? lv : null,
        rightRadps: Number.isFinite(rv) ? rv : null,
        leftRpm: Number.isFinite(lv) ? lv * RAD_S_TO_RPM : null,
        rightRpm: Number.isFinite(rv) ? rv * RAD_S_TO_RPM : null,
        // Ground speed of each wheel (m/s), signed: + forward.
        leftMps: Number.isFinite(lv) ? lv * r : null,
        rightMps: Number.isFinite(rv) ? rv * r : null,
      };

      const lp = Number(pos[li]);
      const rp = Number(pos[ri]);
      if (Number.isFinite(lp) && Number.isFinite(rp)) {
        const prev = lastPosRef.current;
        if (prev) {
          const step = ((Math.abs(lp - prev.l) + Math.abs(rp - prev.r)) / 2) * r;
          if (step < MAX_STEP_M) travelRef.current += step;
        }
        lastPosRef.current = { l: lp, r: rp };
      }
    };
    const onScan = () => mark('scan');
    const onOdom = () => mark('odom');
    const onImu = (msg) => {
      mark('imu');
      const a = msg?.linear_acceleration || {};
      const g = msg?.angular_velocity || {};
      const ax = Number(a.x) || 0;
      const ay = Number(a.y) || 0;
      const az = Number(a.z) || 0;
      imuRef.current = {
        ...attitudeFromAccel(ax, ay, az),
        accelG: Math.hypot(ax, ay, az) / 9.80665,
        yawRateDps: (Number(g.z) || 0) * (180 / Math.PI),
        gyroDps: [g.x, g.y, g.z].map((v) => (Number(v) || 0) * (180 / Math.PI)),
        at: performance.now(),
      };
    };
    const onTof = ({ dir, msg }) => {
      mark('tof');
      const max = Number(msg?.max_range) || ROBOT_SPEC.tof.maxRangeM;
      const r = Number(msg?.range);
      tofRef.current[dir] = {
        range: Number.isFinite(r) ? r : null,
        max,
        clear: !Number.isFinite(r) || r >= max - 1e-3,
        at: performance.now(),
      };
    };
    const onHub = (status) => { hubRef.current = status; };
    const onEstopButton = (pressed) => { estopRef.current = pressed; };
    const onClose = () => {
      wheelsRef.current = null;
      lastPosRef.current = null;
      imuRef.current = null;
      tofRef.current = {};
      hubRef.current = null;
      estopRef.current = null;
    };

    rosConnection.on('jointStates', onJointStates);
    rosConnection.on('scan', onScan);
    rosConnection.on('odom', onOdom);
    rosConnection.on('imu', onImu);
    rosConnection.on('tof', onTof);
    rosConnection.on('hubStatus', onHub);
    rosConnection.on('estopButton', onEstopButton);
    rosConnection.on('close', onClose);

    const timer = setInterval(() => {
      const now = performance.now();
      const streams = {};
      for (const s of STREAMS) {
        const list = arrivalsRef.current[s];
        while (list.length && now - list[0] > RATE_WINDOW_MS) list.shift();
        const last = list.length ? list[list.length - 1] : null;
        const ageMs = last == null ? null : now - last;
        // Rate over the span actually covered, so a stream that just started
        // is not under-reported.
        const span = list.length > 1 ? (last - list[0]) / 1000 : 0;
        streams[s] = {
          hz: span > 0 ? (list.length - 1) / span : 0,
          ageMs,
          live: ageMs != null && ageMs < STALE_MS,
        };
      }
      const wheelsLive = streams.jointStates.live;
      const tof = {};
      for (const d of TOF_DIRS) {
        const t = tofRef.current[d];
        tof[d] = t && now - t.at < STALE_MS ? t : null;
      }
      setSnapshot({
        wheels: wheelsLive ? wheelsRef.current : null,
        travelM: travelRef.current,
        imu: streams.imu.live ? imuRef.current : null,
        tof: streams.tof.live ? tof : null,
        hub: hubRef.current,
        estopButton: estopRef.current,
        streams,
      });
    }, PUBLISH_MS);

    return () => {
      clearInterval(timer);
      rosConnection.off('jointStates', onJointStates);
      rosConnection.off('scan', onScan);
      rosConnection.off('odom', onOdom);
      rosConnection.off('imu', onImu);
      rosConnection.off('tof', onTof);
      rosConnection.off('hubStatus', onHub);
      rosConnection.off('estopButton', onEstopButton);
      rosConnection.off('close', onClose);
    };
  }, []);

  // Offline: nothing is measured.
  return connected ? snapshot : emptySnapshot();
}
