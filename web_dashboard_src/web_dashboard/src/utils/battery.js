// Battery helpers for /amr/battery_state. Missing values (null/NaN) are
// shown as "--". The system manager forwards the real pack voltage from the
// Arduino sensor hub (location 'sensor_hub') and falls back to a simulated
// battery (location 'simulated') when the hub is not connected.

const isNum = (v) => typeof v === 'number' && Number.isFinite(v);

export function batteryView(battery) {
  const pctKnown = isNum(battery?.percentage);
  const voltKnown = isNum(battery?.voltage) && battery.voltage > 1;
  const currKnown = isNum(battery?.current);
  const pct = pctKnown ? Math.round(battery.percentage * 100) : null;
  return {
    known: pctKnown || voltKnown,
    pct,
    pctText: pct === null ? '--' : `${pct}`,
    volt: voltKnown ? battery.voltage : null,
    voltText: voltKnown ? battery.voltage.toFixed(1) : '--',
    current: currKnown ? battery.current : null,
    currentText: currKnown ? battery.current.toFixed(1) : '--',
    level: pct === null ? 'UNKNOWN' : pct <= 10 ? 'CRITICAL' : pct <= 25 ? 'LOW' : 'NOMINAL',
    // Measured only when the sensor hub supplies it; anything else is simulated.
    measured: battery?.location === 'sensor_hub',
    sourceText: battery?.location === 'sensor_hub' ? 'measured' : 'simulated',
  };
}
