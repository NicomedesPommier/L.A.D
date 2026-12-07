/**
 * useQCarSensorSim.js
 *
 * The simulated QCar publishes the same raw sensors as the real car's hardware
 * node, so the QCar Odometry block runs unchanged in the simulator and on the car:
 *   <ns>/qcar2_joint  sensor_msgs/JointState  velocity[0] = motor encoder counts/s
 *   <ns>/qcar2_imu    sensor_msgs/Imu         angular_velocity.z = yaw rate (rad/s)
 *
 * Real sensors aren't perfect, and neither are these (errorsRef, editable in the
 * Map Runner's Odometry widget): a gyro bias the odometry may not remove exactly,
 * gyro noise, an encoder scale error (wheel diameter, tyre wear) and encoder
 * noise. Dead reckoning then drifts like it does on the car.
 *
 * Must live inside <Canvas> (useFrame) and under <RosBridgeProvider>. Off in the
 * QCar digital twin: the real car owns /qcar2_joint and /qcar2_imu there.
 */

import { useEffect, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import ROSLIB from 'roslib';
import { useRos } from './useRosBridge';
import { QCAR2_CPS_TO_MPS } from '../components/blocks/ros2-helpers/qcar_odometry';

// The QCar Odometry block subtracts a 0.011 rad/s gyro bias by default (Quanser's
// value); a different true bias leaves a residual turn rate, i.e. heading drift.
export const DEFAULT_SENSOR_ERRORS = {
  gyroBias: 0.02,       // rad/s
  gyroNoise: 0.01,      // rad/s, std dev per sample
  encoderScale: 1.02,   // measured / true speed
  encoderNoise: 0.02,   // relative std dev per sample
};

const ZERO9 = Object.freeze(new Array(9).fill(0));

function gauss() {
  let u = 0;
  let v = 0;
  while (!u) u = Math.random();
  while (!v) v = Math.random();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

export function useQCarSensorSim(carRef, namespace = '', enabled = true, errorsRef = null, hz = 50) {
  const { ros, connected } = useRos();
  const pubs = useRef(null);
  const acc = useRef(0);
  const counts = useRef(0);
  const prev = useRef(null);   // last sampled pose { x, z, yaw }

  useEffect(() => {
    if (!enabled || !connected || !ros.current) return undefined;
    const topic = (name, messageType) => {
      const t = new ROSLIB.Topic({ ros: ros.current, name: `${namespace}/${name}`, messageType, queue_size: 1 });
      t.advertise();
      return t;
    };
    const joint = topic('qcar2_joint', 'sensor_msgs/JointState');
    const imu = topic('qcar2_imu', 'sensor_msgs/Imu');
    pubs.current = { joint, imu };
    return () => {
      try { joint.unadvertise(); } catch {}
      try { imu.unadvertise(); } catch {}
      pubs.current = null;
    };
  }, [enabled, connected, ros, namespace]);

  useFrame((_, delta) => {
    if (!pubs.current || !carRef?.current) return;
    acc.current += delta;
    if (acc.current < 1 / hz) return;
    const dt = acc.current;
    acc.current = 0;

    let p, q;
    try {
      p = carRef.current.translation();
      q = carRef.current.rotation();
    } catch { return; }

    // QCarBody is a kinematic body moved by pose each frame, so its velocities
    // aren't reliable: differentiate the pose. yaw about +Y, forward =
    // (cos yaw, 0, −sin yaw); +ω = turning left.
    const yaw = 2 * Math.atan2(q.y, q.w);
    const last = prev.current;
    prev.current = { x: p.x, z: p.z, yaw };
    if (!last || dt > 0.5) return;                  // first sample, or the tab was hidden
    const dx = p.x - last.x;
    const dz = p.z - last.z;
    const dyaw = Math.atan2(Math.sin(yaw - last.yaw), Math.cos(yaw - last.yaw));
    const mid = last.yaw + dyaw / 2;              // heading halfway through the step
    const v = (dx * Math.cos(mid) - dz * Math.sin(mid)) / dt;
    const wTrue = dyaw / dt;
    const e = { ...DEFAULT_SENSOR_ERRORS, ...(errorsRef?.current || {}) };
    const cps = (v * e.encoderScale * (1 + e.encoderNoise * gauss())) / QCAR2_CPS_TO_MPS;
    counts.current += cps * dt;
    const w = wTrue + e.gyroBias + e.gyroNoise * gauss();

    const now = performance.now();
    const stamp = { sec: Math.floor(now / 1000), nanosec: Math.round((now % 1000) * 1e6) };
    pubs.current.joint.publish(new ROSLIB.Message({
      header: { stamp, frame_id: 'base_link' },
      name: ['motor_encoder'], position: [counts.current], velocity: [cps], effort: [],
    }));
    pubs.current.imu.publish(new ROSLIB.Message({
      header: { stamp, frame_id: 'imu' },
      orientation: { x: 0, y: 0, z: 0, w: 1 }, orientation_covariance: [-1, 0, 0, 0, 0, 0, 0, 0, 0],
      angular_velocity: { x: 0, y: 0, z: w }, angular_velocity_covariance: ZERO9,
      linear_acceleration: { x: 0, y: 0, z: 9.81 }, linear_acceleration_covariance: ZERO9,
    }));
  });
}
