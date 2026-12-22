#!/usr/bin/python3
# -*- coding: utf-8 -*-
'''Task 4: localisation with an Extended Kalman Filter (EKF) that fuses odometry and a (virtual) GPS.

State      x = [x, y, phi]   pose of the middle of the rear axle in the world frame (same point as
                             the odometry of agv.py)
Input      u = [dd, gamma]   dd = travelled distance of the front cart in one step (odom twist.linear.x),
                             gamma = front-cart angle w.r.t. the body (odom pose.position.z)
Odometry   x(k) = x(k-1) + dd*cos(gamma)*cos(phi)
           y(k) = y(k-1) + dd*cos(gamma)*sin(phi)
           phi(k) = phi(k-1) + dd*sin(gamma)/D
GPS        z = [x + M*cos(phi), y + M*sin(phi)] + v   (sensor in the middle of the ArUco marker,
                                                     M in front of the rear axle)
Prediction (every odometry message, 50 Hz) and correction (every GPS message, ~2 Hz):
           x = f(x, u)                P = A P A^T + F Q F^T
           K = P C^T (C P C^T + R)^-1  x = x + K (z - h(x))   P = P - K C P
Start: the heading in the world frame is not known. Either give it (`phi_init`, deg), or the node
waits until the robot has driven `init_dist` and fits the odometry path onto the GPS points
(rotation + translation, least squares) to get the start pose.
'''
from math import *
import rclpy
from rclpy.executors import ExternalShutdownException
from amsagv.ams import Node, qos_sensor
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time
from geometry_msgs.msg import PointStamped
import numpy as np
from amsagv.ams import wrap_to_pi, get_frame_prefix, multiply_quaternion, conjugate_quaternion, quaternion_to_rotation_matrix, quaternion_msg_to_phi



class Ekf(object):
    '''Extended Kalman Filter for the AGV pose (x, y, phi). No ROS code, so it can be tested alone.'''

    def __init__(self, D, M, sigma_dd, sigma_gamma, sigma_gps):
        self.D = D                      # Rear axle -> cart joint distance [m]
        self.M = M                      # Rear axle -> GPS sensor (ArUco marker) distance [m]
        self.sigma_dd = sigma_dd        # Odometry distance noise, relative (0.02 = 2 % of dd)
        self.sigma_gamma = sigma_gamma  # Cart-angle noise [rad]
        self.R = np.diag([sigma_gps**2, sigma_gps**2]) # GPS noise covariance [m^2]
        self.x = np.zeros(3)            # Estimate [x, y, phi]
        self.P = np.eye(3)              # Estimate covariance
        self.n_rejected_in_row = 0      # GPS points rejected one after another (outlier test)

    def predict(self, dd, gamma):
        '''Prediction step with the odometry input u = [dd, gamma].'''
        x, y, phi = self.x
        cg, sg = cos(gamma), sin(gamma)
        cp, sp = cos(phi), sin(phi)

        # A = df/dx and F = df/dw, evaluated at the previous estimate (before it is changed)
        A = np.array([[1.0, 0.0, -dd*cg*sp],
                      [0.0, 1.0,  dd*cg*cp],
                      [0.0, 0.0,  1.0]])
        F = np.array([[cg*cp,       -dd*sg*cp],
                      [cg*sp,       -dd*sg*sp],
                      [sg/self.D,    dd*cg/self.D]])
        # Distance noise grows with the travelled distance (no growth when standing still);
        # the cart-angle noise only acts through dd (see F), so it does not grow at standstill either
        Q = np.diag([(self.sigma_dd*abs(dd))**2, self.sigma_gamma**2])

        # State prediction with the odometry model
        self.x = np.array([x + dd*cg*cp,
                           y + dd*cg*sp,
                           wrap_to_pi(phi + dd*sg/self.D)])
        self.P = A @ self.P @ A.T + F @ Q @ F.T

    def correct(self, zx, zy, gate=0.0):
        '''Correction step with the GPS measurement z = [zx, zy]. Returns False if rejected.'''
        x, y, phi = self.x
        h = np.array([x + self.M*cos(phi), y + self.M*sin(phi)]) # Predicted measurement
        C = np.array([[1.0, 0.0, -self.M*sin(phi)],               # C = dh/dx
                      [0.0, 1.0,  self.M*cos(phi)]])
        innovation = np.array([zx, zy]) - h
        S = C @ self.P @ C.T + self.R                              # Innovation covariance

        # Outlier test: Mahalanobis distance of the innovation (chi-square, 2 DOF). If several GPS
        # points in a row fail it, the estimate itself has drifted away (it is too sure of itself):
        # then accept the point and make the estimate less certain, so that the GPS can pull it back.
        if gate > 0.0 and innovation @ np.linalg.solve(S, innovation) > gate:
            self.n_rejected_in_row += 1
            if self.n_rejected_in_row < 3:
                return False
            self.P = self.P + np.diag([self.R[0,0], self.R[1,1], radians(20.0)**2])
            S = C @ self.P @ C.T + self.R
        self.n_rejected_in_row = 0

        K = self.P @ C.T @ np.linalg.inv(S)                         # Kalman gain
        self.x = self.x + K @ innovation
        self.x[2] = wrap_to_pi(self.x[2])
        self.P = self.P - K @ C @ self.P
        self.P = (self.P + self.P.T)/2.0                           # keep it symmetric (rounding)
        return True



def fit_start_pose(odom_poses, gps_points, M):
    '''Start pose from the first part of the drive: find the rotation theta and translation t that
    move the odometry path of the marker onto the GPS points (2D least squares). Returns
    (theta, t), so that world = R(theta)*odom + t.'''
    m = np.array([[x + M*cos(phi), y + M*sin(phi)] for x, y, phi in odom_poses]) # marker in odom frame
    z = np.array(gps_points)
    mc, zc = m - m.mean(axis=0), z - z.mean(axis=0)
    # Optimal rotation: angle between the two centred point sets
    theta = atan2(np.sum(mc[:,0]*zc[:,1] - mc[:,1]*zc[:,0]), np.sum(mc[:,0]*zc[:,0] + mc[:,1]*zc[:,1]))
    R = np.array([[cos(theta), -sin(theta)], [sin(theta), cos(theta)]])
    t = z.mean(axis=0) - R @ m.mean(axis=0)
    return theta, t



def main():
    ekf = None
    initialised = False
    odom_pose = None     # Latest odometry pose (x, y, phi) in the odom frame
    odom_dist = 0.0      # Driven distance since the node was started (for the start-pose fit)
    init_odom = []       # Odometry poses at the GPS measurements (until initialised)
    init_gps = []        # GPS measurements (until initialised)
    n_rejected = 0
    gps_stale = False    # The camera lost the marker: the GPS repeats an old position (see handle_gps)

    def initialise(x, y, phi, cov_xy, cov_phi):
        nonlocal initialised
        ekf.x = np.array([x, y, wrap_to_pi(phi)])
        ekf.P = np.diag([cov_xy, cov_xy, cov_phi])
        initialised = True
        print(f'>>> EKF initialised: x = {x:.3f} m, y = {y:.3f} m, phi = {degrees(ekf.x[2]):.1f}°')



    def handle_gps(msg_gps):
        nonlocal n_rejected, gps_stale
        zx, zy = msg_gps.point.x, msg_gps.point.y

        # When the camera does not see the marker (covered, or at the edge of the image), the lab's
        # virtual GPS keeps publishing the LAST seen position (+ noise) at 2 Hz. Its time stamp is the
        # time of that camera image, so it gets older and older (measured 2026-12-15: 37.8 s covered
        # -> stamps up to 37.8 s old; normally ~0.06 s). Such a point is not a measurement of where
        # the robot is now -> ignore it; the EKF then runs on the prediction (odometry) only.
        age = (node.get_clock().now() - Time.from_msg(msg_gps.header.stamp)).nanoseconds * 1e-9
        if age > param_gps_max_age:
            if not gps_stale:
                print(f'GPS is old ({age:.1f} s): camera lost the marker -> odometry only')
            gps_stale = True
            return
        if gps_stale:
            print('GPS is current again -> corrections on')
            gps_stale = False

        if not initialised:
            if odom_pose is None:
                return
            if param_phi_init is not None:
                # Heading given: position from the first GPS point (marker -> rear axle)
                phi = param_phi_init
                initialise(zx - param_M*cos(phi), zy - param_M*sin(phi), phi, param_sigma_gps**2, radians(10.0)**2)
                return
            # Heading unknown: collect GPS points with the odometry pose at the same time
            init_odom.append(odom_pose)
            init_gps.append((zx, zy))
            if odom_dist >= param_init_dist and len(init_gps) >= 5:
                theta, t = fit_start_pose(init_odom, init_gps, param_M)
                xo, yo, phio = odom_pose
                x, y = np.array([[cos(theta), -sin(theta)], [sin(theta), cos(theta)]]) @ [xo, yo] + t
                # Uncertainty of the fit: GPS noise averaged over the points, heading ~ noise / path length
                n = len(init_gps)
                initialise(x, y, phio + theta, 2.0*param_sigma_gps**2/n,
                           (2.0*param_sigma_gps/(param_init_dist*sqrt(n)))**2)
            else:
                print(f'Waiting for the start pose: {odom_dist:.2f}/{param_init_dist:.2f} m driven, '
                      f'{len(init_gps)} GPS points')
            return

        if not param_use_gps:
            return
        if not ekf.correct(zx, zy, param_gate):
            n_rejected += 1
            print(f'GPS point ({zx:.3f}, {zy:.3f}) rejected as an outlier ({n_rejected} so far)')



    def handle_odometry(msg_odom):
        nonlocal odom_pose, odom_dist
        dd = msg_odom.twist.twist.linear.x      # Travelled distance of the front cart in this step
        gamma = msg_odom.pose.pose.position.z   # Front-cart angle
        new_pose = (msg_odom.pose.pose.position.x, msg_odom.pose.pose.position.y,
                    quaternion_msg_to_phi(msg_odom.pose.pose.orientation))
        # agv restarted while waiting for the start pose: its odometry starts again at 0, so the
        # odometry poses collected so far no longer belong to the same frame -> collect again.
        # (After initialisation the EKF only uses dd and gamma, so a restart does no harm then.)
        if not initialised and odom_pose is not None and \
                hypot(new_pose[0] - odom_pose[0], new_pose[1] - odom_pose[1]) > 0.2:
            print('Odometry jumped (agv restarted?): start-pose points cleared, collecting again')
            init_odom.clear()
            init_gps.clear()
            odom_dist = 0.0
        odom_pose = new_pose
        odom_dist += abs(dd)

        if not initialised:
            return

        ekf.predict(dd, gamma)
        estimate, estimate_cov = ekf.x, ekf.P

        # Publish estimate
        msg_estimate = Odometry()
        msg_estimate.header.stamp = msg_odom.header.stamp
        msg_estimate.header.frame_id = 'world'
        msg_estimate.child_frame_id = param_estimate_frame_id
        msg_estimate.pose.pose.position.x = float(estimate[0])
        msg_estimate.pose.pose.position.y = float(estimate[1])
        msg_estimate.pose.pose.orientation.z = sin(estimate[2]/2.0)
        msg_estimate.pose.pose.orientation.w = cos(estimate[2]/2.0)
        msg_estimate.pose.covariance[0:2] = estimate_cov[0,0:2]
        msg_estimate.pose.covariance[5] = estimate_cov[0,2]
        msg_estimate.pose.covariance[6:8] = estimate_cov[1,0:2]
        msg_estimate.pose.covariance[11] = estimate_cov[1,2]
        msg_estimate.pose.covariance[30:32] = estimate_cov[2,0:2]
        msg_estimate.pose.covariance[35] = estimate_cov[2,2]
        pub_estimate.publish(msg_estimate)

        # Transform world -> odom, so that the odometry frame is shown at the estimated place in Rviz
        vec_t_odom_to_agv = np.array([msg_odom.pose.pose.position.x, msg_odom.pose.pose.position.y, 0.0], dtype=float)
        vec_q_odom_to_agv = np.array([msg_odom.pose.pose.orientation.x, msg_odom.pose.pose.orientation.y, msg_odom.pose.pose.orientation.z, msg_odom.pose.pose.orientation.w], dtype=float)
        vec_t_world_to_agv = np.array([msg_estimate.pose.pose.position.x, msg_estimate.pose.pose.position.y, msg_estimate.pose.pose.position.z], dtype=float)
        vec_q_world_to_agv = np.array([msg_estimate.pose.pose.orientation.x, msg_estimate.pose.pose.orientation.y, msg_estimate.pose.pose.orientation.z, msg_estimate.pose.pose.orientation.w], dtype=float)
        vec_q_world_to_odom = multiply_quaternion(vec_q_world_to_agv, conjugate_quaternion(vec_q_odom_to_agv))
        mat_r_world_to_odom = quaternion_to_rotation_matrix(vec_q_world_to_odom)
        vec_t_world_to_odom = vec_t_world_to_agv - mat_r_world_to_odom.dot(vec_t_odom_to_agv)

        msg_tf_world_to_odom = TransformStamped()
        msg_tf_world_to_odom.header.stamp = msg_odom.header.stamp
        msg_tf_world_to_odom.header.frame_id = 'world'
        msg_tf_world_to_odom.child_frame_id = msg_odom.header.frame_id
        msg_tf_world_to_odom.transform.translation.x, msg_tf_world_to_odom.transform.translation.y, msg_tf_world_to_odom.transform.translation.z = (float(v) for v in vec_t_world_to_odom)
        msg_tf_world_to_odom.transform.rotation.x, msg_tf_world_to_odom.transform.rotation.y, msg_tf_world_to_odom.transform.rotation.z, msg_tf_world_to_odom.transform.rotation.w = (float(v) for v in vec_q_world_to_odom)

        tf_broadcaster.sendTransform(msg_tf_world_to_odom)



    rclpy.init()
    node = Node('localisation')

    try:
        # Name of the estimate frame
        param_estimate_frame_id = node.declare_parameter('estimate_frame_id', f'{get_frame_prefix(node)}estimate').value
        # Geometry: rear axle -> cart joint (D, same as agv.py) and rear axle -> GPS sensor (M; static
        # transform klemen/base -> klemen/marker of the lab = 0.030 m)
        param_D = node.declare_parameter('joint_dist', 0.1207).value
        param_M = node.declare_parameter('marker_dist', 0.030).value
        # Noise: odometry distance (relative), cart angle (deg), GPS (m; measured 2026-12-08 with the
        # robot standing still: std 0.106 m / 0.092 m, 2 Hz).
        # sigma_gamma is NOT the accuracy of the cart-angle sensor (~1 deg): it is the per-step noise
        # that lets the heading uncertainty grow as fast as real heading errors do (cart-angle zero,
        # slip, D). With D = 0.12 m, 1 deg cart-angle error = 8.5 deg heading error per metre. Tuned in
        # tools/ekf_offline_test.py: 2 deg -> the filter trusts odometry too much and diverges,
        # 15 deg -> 0.04-0.07 m RMS with 0.5-2 deg cart-angle bias.
        param_sigma_dd = node.declare_parameter('sigma_dd', 0.02).value
        param_sigma_gamma = radians(node.declare_parameter('sigma_gamma', 15.0).value)
        param_sigma_gps = node.declare_parameter('sigma_gps', 0.10).value
        # GPS outlier gate (chi-square, 2 DOF; 13.8 = 0.1 % false rejections; 0 = off)
        param_gate = node.declare_parameter('gate', 13.8).value
        # Start: heading in the world frame in deg (NaN = unknown, fit it after init_dist m)
        param_phi_init = node.declare_parameter('phi_init', float('nan')).value
        param_phi_init = None if isnan(param_phi_init) else radians(param_phi_init)
        param_init_dist = node.declare_parameter('init_dist', 0.5).value
        # false = odometry only (prediction only, no GPS corrections), to compare with the full EKF
        param_use_gps = node.declare_parameter('use_gps', True).value
        # GPS points older than this (camera image time) are ignored (marker not visible), s
        param_gps_max_age = node.declare_parameter('gps_max_age', 0.5).value

        ekf = Ekf(param_D, param_M, param_sigma_dd, param_sigma_gamma, param_sigma_gps)
        if param_phi_init is None:
            print(f'Start heading unknown: drive at least {param_init_dist} m (fit of odometry to GPS)')

        tf_broadcaster = tf2_ros.TransformBroadcaster(node)

        # Estimate publisher
        pub_estimate = node.create_publisher(Odometry, 'estimate', qos_sensor)
        # Odometry subscriber
        sub_odom = node.create_subscription(Odometry, 'odom', handle_odometry, qos_sensor)
        # GPS subscriber
        sub_gps = node.create_subscription(PointStamped, 'gps', handle_gps, qos_sensor)

        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()



if __name__ == '__main__':
    main()
