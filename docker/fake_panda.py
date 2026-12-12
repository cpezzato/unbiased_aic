#!/usr/bin/env python3
"""Minimal 7-DOF stand-in for a gravity-compensated Franka Panda under a
joint-torque interface (no Franka hardware / franka_ros available).

- Publishes sensor_msgs/JointState on /franka_state_controller/joint_states at 1 kHz.
- Subscribes /panda_joint_effort_controller/command (Float64MultiArray, 7 torques).
- Dynamics per joint: I*qdd = tau_cmd + tau_ext - b*qd  (decoupled, gravity already
  compensated, as on the real Panda where franka_ros adds gravity compensation).
- At t_load an unmodelled constant external torque tau_ext is applied (a payload /
  contact); the controller has to hold the pose it locked at start-up. The load is
  kept below the u-AIC integral saturation (k_i*max_i = 0.01*200 = 2 Nm in the upstream
  configs), otherwise a residual error (load-2)/k_p remains by design.
- At the end it prints the holding error and exits (required node -> roslaunch ends).
"""
import math
import os
import tempfile
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

Q0 = [0.0, -0.4, 0.0, -2.0, 0.0, 1.5, 0.0]
INERTIA = [0.6, 0.6, 0.4, 0.3, 0.1, 0.1, 0.05]
DAMPING = [0.5] * 7


def main():
    rospy.init_node('fake_panda')
    label = rospy.get_param('~label', 'controller')
    duration = rospy.get_param('~duration', 30.0)
    t_load = rospy.get_param('~t_load', 4.0)
    tau_ext = rospy.get_param('~tau_ext', [1.0, -1.5, 0.8, 1.0, 0.3, 0.3, 0.1])
    tol = rospy.get_param('~tol', 0.005)
    q = list(Q0)
    qd = [0.0] * 7
    tau = [0.0] * 7
    ncmd = [0]

    def cb(msg):
        if len(msg.data) == 7 and all(math.isfinite(x) for x in msg.data):
            tau[:] = list(msg.data)
            ncmd[0] += 1

    pub = rospy.Publisher('/franka_state_controller/joint_states', JointState, queue_size=1)
    rospy.Subscriber('/panda_joint_effort_controller/command', Float64MultiArray, cb, queue_size=1)
    js = JointState(name=['panda_joint%d' % (i + 1) for i in range(7)])
    h = 0.001
    rate = rospy.Rate(1000)
    steps = int(duration / h)
    max_dev_load = 0.0
    tail = []
    # wait (publishing the static pose) until the controller sends torques, so that
    # the experiment clock starts when the controller is active
    k_wait = 0
    while ncmd[0] == 0 and not rospy.is_shutdown() and k_wait < 30000:
        js.header.stamp = rospy.Time.now()
        js.position = q
        js.velocity = qd
        pub.publish(js)
        k_wait += 1
        rate.sleep()
    rospy.loginfo('[%s] controller active after %.2f s', label, k_wait * h)
    for k in range(steps):
        if rospy.is_shutdown():
            break
        t = k * h
        ext = tau_ext if t >= t_load else [0.0] * 7
        for i in range(7):
            qdd = (tau[i] + ext[i] - DAMPING[i] * qd[i]) / INERTIA[i]
            qd[i] += h * qdd
            q[i] += h * qd[i]
        if not all(math.isfinite(x) for x in q) or max(abs(x) for x in q) > 50:
            rospy.logerr('[%s] state diverged at t=%.3f', label, t)
            break
        js.header.stamp = rospy.Time.now()
        js.position = q
        js.velocity = qd
        pub.publish(js)
        dev = max(abs(q[i] - Q0[i]) for i in range(7))
        if t >= t_load:
            max_dev_load = max(max_dev_load, dev)
        if t >= duration - 1.0:
            tail.append(dev)
        if k % 5000 == 0:
            rospy.loginfo('[%s] t=%5.2f s  max|q-q0|=%.4f rad  tau=%s', label, t, dev,
                          ' '.join('%.2f' % x for x in tau))
        rate.sleep()
    final_err = max(tail) if tail else float('nan')
    ok = ncmd[0] > 100 and math.isfinite(final_err) and final_err < tol
    print('[demo] ROS %s: torque msgs=%d, peak deviation after load=%.4f rad, '
          'holding error in last 1 s=%.5f rad (tol %.3f) -> %s'
          % (label, ncmd[0], max_dev_load, final_err, tol, 'OK' if ok else 'BIASED/FAILED'),
          flush=True)
    out_dir = os.environ.get('OUT_DIR') or os.path.join(tempfile.gettempdir(), 'out')
    with open(os.path.join(out_dir, 'ros_%s.txt' % label), 'w') as f:
        f.write('%d %.6f %.6f\n' % (ok, final_err, max_dev_load))


if __name__ == '__main__':
    main()
