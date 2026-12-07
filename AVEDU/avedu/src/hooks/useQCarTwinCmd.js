/**
 * useQCarTwinCmd.js
 *
 * Digital twin input: connects to the PHYSICAL QCar's rosbridge and subscribes
 * to the same topic the car's hardware node listens to,
 * /qcar2_motor_speed_cmd (qcar2_interfaces/MotorCommands). Whatever drives the
 * real car (teleop, a student's node, Nav2's converter) also drives the sim car.
 *
 * Exposes the same { linX, angY } ref as useCmdVelSubscriber so QCarBody can
 * use it unchanged:
 *   motor_throttle (m/s)  → linX
 *   steering_angle (rad)  → angY = v · tan(δ) / L   (bicycle model)
 *
 * Like the hardware node, the last command is held until a new one arrives; the
 * ref is zeroed only when the QCar connection drops.
 *
 * Steering trim: the Vehicle Interface (and the Steering Calibration block) add
 * the real car's steering offset to every command and publish it on
 * /qcar2_steer_offset. The twin has no crooked steering, so it subtracts it
 * again and follows the intended steering angle.
 */

import { useEffect, useRef, useState } from 'react';
import ROSLIB from 'roslib';

export const QCAR_MOTOR_TOPIC = '/qcar2_motor_speed_cmd';
const TYPE      = 'qcar2_interfaces/MotorCommands';
const OFFSET_TOPIC = '/qcar2_steer_offset';
const WHEELBASE = 0.265;   // m — same as QCarBody

/**
 * @param {string|null} url  ws:// URL of the QCar's rosbridge (null = disabled)
 * @returns {{ cmdRef: React.MutableRefObject<{linX:number, angY:number}>, connected: boolean }}
 */
export function useQCarTwinCmd(url) {
  const cmdRef = useRef({ linX: 0, angY: 0 });
  const [connected, setConnected] = useState(false);

  useEffect(() => {
    if (!url) return undefined;
    let alive = true;
    let ros = null;
    let topic = null;
    let offsetTopic = null;
    let retry = null;
    let steerOffset = 0;     // rad, the real car's steering trim (subtracted)

    const zero = () => { cmdRef.current.linX = 0; cmdRef.current.angY = 0; };

    const handler = (msg) => {
      const names  = msg.motor_names || [];
      const values = msg.values || [];
      const get = (name) => {
        const i = names.indexOf(name);
        return i >= 0 ? Number(values[i]) || 0 : 0;
      };
      const v     = get('motor_throttle');
      const delta = get('steering_angle') - steerOffset;
      cmdRef.current.linX = v;
      cmdRef.current.angY = (v * Math.tan(delta)) / WHEELBASE;
    };

    const connect = () => {
      if (!alive) return;
      ros = new ROSLIB.Ros();
      ros.on('connection', () => {
        if (!alive) return;
        setConnected(true);
        topic = new ROSLIB.Topic({
          ros, name: QCAR_MOTOR_TOPIC, messageType: TYPE, throttle_rate: 0, queue_size: 1,
        });
        topic.subscribe(handler);
        offsetTopic = new ROSLIB.Topic({ ros, name: OFFSET_TOPIC, messageType: 'std_msgs/Float32', queue_size: 1 });
        offsetTopic.subscribe((m) => { steerOffset = Number(m.data) || 0; });
      });
      ros.on('close', () => {
        if (!alive) return;
        setConnected(false);
        zero();
        retry = setTimeout(connect, 3000);
      });
      ros.on('error', () => {});   // 'close' follows and schedules the retry
      try { ros.connect(url); } catch { retry = setTimeout(connect, 3000); }
    };

    connect();
    return () => {
      alive = false;
      clearTimeout(retry);
      try { topic?.unsubscribe(); } catch {}
      try { offsetTopic?.unsubscribe(); } catch {}
      try { ros?.close(); } catch {}
      zero();
      setConnected(false);
    };
  }, [url]);

  return { cmdRef, connected };
}
