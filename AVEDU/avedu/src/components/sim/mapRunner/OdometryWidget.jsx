// OdometryWidget — choose what the stack follows (/odom = the sim car, or the
// QCar Odometry block's estimate), see the drift between the two live, realign
// the estimate, and (simulator only) set the simulated sensors' errors.
//
// Simulator:     sim car = ground truth, estimate = dead reckoning on noisy sensors.
// QCar twin:     sim car = where the motor commands alone would take the car,
//                estimate = the real car's own odometry.
// Drawing + drift numbers: ../OdomEstimate.jsx. Sensor model: hooks/useQCarSensorSim.js.

import React, { useEffect, useState } from 'react';
import ROSLIB from 'roslib';
import { useRos } from '../../../hooks/useRosBridge';
import { DEFAULT_SENSOR_ERRORS } from '../../../hooks/useQCarSensorSim';

const S = {
  root:  { padding: 10, fontSize: 12, color: 'var(--text-primary, #e5e7eb)', overflow: 'auto', height: '100%', boxSizing: 'border-box' },
  row:   { display: 'flex', alignItems: 'center', gap: 6, margin: '4px 0' },
  dim:   { opacity: 0.65, fontSize: 11 },
  num:   { fontFamily: 'monospace', fontSize: 13 },
  grid:  { display: 'grid', gridTemplateColumns: 'auto 1fr', gap: '3px 10px', margin: '8px 0' },
  input: { width: 70, fontFamily: 'monospace', fontSize: 11 },
  btn:   { fontSize: 11, padding: '3px 8px', cursor: 'pointer' },
  sw:    (c) => ({ display: 'inline-block', width: 10, height: 10, borderRadius: 2, background: c, marginRight: 4 }),
};

const ERROR_FIELDS = [
  { key: 'gyroBias',     label: 'Gyro bias (rad/s)',          step: 0.001 },
  { key: 'gyroNoise',    label: 'Gyro noise (rad/s)',         step: 0.005 },
  { key: 'encoderScale', label: 'Encoder scale (meas/true)',  step: 0.01 },
  { key: 'encoderNoise', label: 'Encoder noise (relative)',   step: 0.01 },
];

export default function OdometryWidget({ twin, namespace, carRef, followEstimate, onFollowEstimate, driftRef, errorsRef }) {
  const { ros, connected } = useRos();
  const [d, setD] = useState({});
  const [errors, setErrors] = useState(() => ({ ...DEFAULT_SENSOR_ERRORS, ...(errorsRef.current || {}) }));

  useEffect(() => {
    const id = setInterval(() => setD({ ...driftRef.current }), 250);
    return () => clearInterval(id);
  }, [driftRef]);

  const label = twin
    ? { car: 'Twin (motor commands only)', est: 'Real QCar odometry' }
    : { car: 'True car (simulator)', est: 'Odometry estimate' };

  const clearTrails = () => {
    driftRef.current.clearTrails = (driftRef.current.clearTrails || 0) + 1;
  };

  // Reset the estimate to where the sim car is (QCar Odometry listens on /initialpose).
  const align = () => {
    if (!connected || !ros.current || !carRef.current) return;
    const tr = carRef.current.translation();
    const r = carRef.current.rotation();
    const yaw = 2 * Math.atan2(r.y, r.w);
    const t = new ROSLIB.Topic({ ros: ros.current, name: `${namespace}/initialpose`, messageType: 'geometry_msgs/PoseWithCovarianceStamped' });
    t.publish(new ROSLIB.Message({
      header: { frame_id: 'map' },
      pose: {
        pose: { position: { x: tr.x, y: -tr.z, z: 0 }, orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) } },
        covariance: new Array(36).fill(0),
      },
    }));
    clearTrails();
  };

  const setError = (key, value) => {
    const v = parseFloat(value);
    const next = { ...errors, [key]: Number.isFinite(v) ? v : DEFAULT_SENSOR_ERRORS[key] };
    setErrors(next);
    errorsRef.current = next;
  };

  const drift = d.hasEstimate && d.travelled > 0.05 ? (100 * d.dist) / d.travelled : null;

  return (
    <div style={S.root}>
      <div style={{ fontWeight: 600, marginBottom: 4 }}>Stack follows <code>{namespace || ''}/odom</code> from</div>
      <label style={S.row}>
        <input type="radio" checked={!followEstimate} onChange={() => onFollowEstimate(false)} />
        <span style={S.sw('#22d3ee')} />{label.car}
      </label>
      <label style={S.row}>
        <input type="radio" checked={followEstimate} onChange={() => onFollowEstimate(true)} />
        <span style={S.sw('#f97316')} />{label.est} <code style={S.dim}>/odom_est</code>
      </label>

      {!d.hasEstimate ? (
        <div style={{ ...S.dim, margin: '8px 0' }}>
          No <code>/odom_est</code> yet — add a <b>QCar Odometry</b> block (Driving) and launch it
          {twin ? ' in the QCar terminal.' : '.'}
          {followEstimate && <div style={{ color: '#f87171', marginTop: 4 }}>The stack gets no /odom until it runs.</div>}
        </div>
      ) : (
        <div style={S.grid}>
          <span>Gap between them</span><span style={S.num}>{(d.dist * 100).toFixed(1)} cm</span>
          <span>Heading gap</span><span style={S.num}>{d.dyawDeg.toFixed(1)}°</span>
          <span>Travelled</span><span style={S.num}>{d.travelled.toFixed(2)} m</span>
          <span>Drift</span><span style={S.num}>{drift == null ? '—' : `${drift.toFixed(1)} % of distance`}</span>
          {d.ageS > 1 && <><span style={{ color: '#f87171' }}>Estimate stale</span><span style={S.num}>{d.ageS.toFixed(1)} s old</span></>}
        </div>
      )}

      <div style={S.row}>
        <button style={S.btn} onClick={align} title="Publish the sim car's pose on /initialpose and clear the trails">
          Align estimate to sim car
        </button>
        <button style={S.btn} onClick={clearTrails}>Clear trails</button>
      </div>

      {!twin && (
        <>
          <div style={{ fontWeight: 600, margin: '10px 0 2px' }}>Simulated sensor errors</div>
          <div style={S.dim}>The sim car publishes /qcar2_joint and /qcar2_imu with these errors. QCar Odometry removes a 0.011 rad/s gyro bias by default.</div>
          <div style={S.grid}>
            {ERROR_FIELDS.map((f) => (
              <React.Fragment key={f.key}>
                <span>{f.label}</span>
                <input type="number" step={f.step} value={errors[f.key]} style={S.input}
                  onChange={(e) => setError(f.key, e.target.value)} />
              </React.Fragment>
            ))}
          </div>
        </>
      )}
    </div>
  );
}
