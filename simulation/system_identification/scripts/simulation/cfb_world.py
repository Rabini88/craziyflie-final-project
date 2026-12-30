"""PyBullet worlds for the experiments.

PyBullet does the rigid-body motion, the contacts and the reading of the scale.
It knows nothing about rotors, so this file adds the model of section 2.3 of the
protocol: motor lag, thrust, yaw torque and air drag.

Worlds:
    FlightWorld     E6, E7, E8   free flight with a simple controller
    RigWorld        E4, E5       drone upside down on a post, on a scale
    PendulumWorld   E3           drone (or rod) on two threads
    TableWorld      E9           drone at rest
    weigh_on_feet() E1           two feet on a scale, two on a block
    replay()        E8 analysis  rigid body driven by measured rotor speeds

Frames: world z up, body x forward, y left, z up. SI units, quaternions (x, y, z, w).
The PyBullet body frame is at the CENTER OF MASS, so every lever arm is measured from it.

Left out: ground effect, blowing of one rotor on another, products of inertia,
gyroscopic torque of the rotors, blade flapping.
"""
import heapq
import itertools
import math
import time

import numpy as np
import pybullet as p

from cfb_params import G, RAD_S_PER_RPM

SPIN = np.array([-1.0, 1.0, -1.0, 1.0])                  # s in section 2.3
SIGN_X = np.array([1.0, -1.0, -1.0, 1.0])                # M1 front right, M2 rear right,
SIGN_Y = np.array([-1.0, -1.0, 1.0, 1.0])                # M3 rear left, M4 front left
PWM_MAX = 65535


def rotation(quat):
    """Rotation matrix body -> world."""
    return np.array(p.getMatrixFromQuaternion(quat)).reshape(3, 3)


class Rotors:
    """Four motors with propellers: PWM and battery voltage in, speeds and forces out."""

    def __init__(self, params):
        self.par = params
        self.speed = np.zeros(4)            # rad/s
        self.acc = np.zeros(4)              # rad/s^2
        self.x = SIGN_X * params.ell - params.x_CoG
        self.y = SIGN_Y * params.ell - params.y_CoG

    def step(self, pwm, vbat, dt):
        """First-order lag, solved exactly over dt."""
        target = self.par.c_0 + self.par.c_1 * pwm / PWM_MAX * vbat
        target = np.where(pwm > 0, target, 0.0)
        new = target + (self.speed - target) * math.exp(-dt / self.par.tau_m)
        self.acc = (new - self.speed) / dt
        self.speed = new

    def wrench(self):
        """Total thrust [N] and torque about the center of mass [N m], in the body frame."""
        f = self.par.k_F * self.speed**2
        yaw = np.dot(SPIN, self.par.k_M * self.speed**2 + self.par.J_m * self.acc)
        return f.sum(), np.array([np.dot(self.y, f), -np.dot(self.x, f), yaw])


class Battery:
    """350 mAh LiPo: the voltage falls with charge and with current (rough guess)."""

    def __init__(self, full=4.15):
        self.charge, self.open_voltage, self.resistance = 1.0, full, 0.03

    def step(self, thrust, dt):
        current = 4.0 * (thrust / 0.4) ** 1.5       # about 4 A in hover
        self.charge -= current * dt / (0.35 * 3600)
        return self.open_voltage - 0.6 * (1 - self.charge) - self.resistance * current


def connect(gui=False, dt=0.001):
    cid = p.connect(p.GUI if gui else p.DIRECT)
    p.resetSimulation(physicsClientId=cid)
    p.setGravity(0, 0, -G, physicsClientId=cid)
    p.setTimeStep(dt, physicsClientId=cid)
    p.setPhysicsEngineParameter(numSolverIterations=100, physicsClientId=cid)
    if gui:
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=cid)
        p.resetDebugVisualizerCamera(0.6, 40, -25, [0, 0, 0.4], physicsClientId=cid)
    return cid


def drone_visual(cid, params):
    """A simple drawing of the drone: body, four rotors, red front ones."""
    e, c = params.ell, params.cog
    shapes = [p.GEOM_BOX] + [p.GEOM_CYLINDER] * 4
    positions = [[-c[0], -c[1], -c[2]]] + [
        [SIGN_X[i] * e - c[0], SIGN_Y[i] * e - c[1], 0.012 - c[2]] for i in range(4)]
    colors = [[0.15, 0.15, 0.2, 1]] + [
        [0.9, 0.2, 0.2, 0.7] if SIGN_X[i] > 0 else [0.3, 0.4, 0.9, 0.7] for i in range(4)]
    return p.createVisualShapeArray(
        shapes, halfExtents=[[0.03, 0.012, 0.008]] + [[0, 0, 0]] * 4,
        radii=[0.01] + [params.R_p] * 4, lengths=[0.01] + [0.002] * 4,
        visualFramePositions=positions, rgbaColors=colors, physicsClientId=cid)


def drone_body(cid, params, position, quat=(0, 0, 0, 1), visual=True):
    """Create the drone. `position` is the center of mass."""
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.045, 0.045, 0.015], physicsClientId=cid)
    look = drone_visual(cid, params) if visual else -1
    body = p.createMultiBody(params.m, shape, look, position, quat, physicsClientId=cid)
    set_rigid(cid, body, params.inertia)
    return body


def set_rigid(cid, body, inertia):
    """Exact inertia, and none of PyBullet's artificial damping."""
    p.changeDynamics(body, -1, localInertiaDiagonal=list(inertia), linearDamping=0,
                     angularDamping=0, maxJointVelocity=1000, physicsClientId=cid)


def body_state(cid, body):
    """Position, velocity (world), rotation matrix, angular velocity (body frame)."""
    pos, quat = p.getBasePositionAndOrientation(body, physicsClientId=cid)
    vel, omega = p.getBaseVelocity(body, physicsClientId=cid)
    R = rotation(quat)
    return np.array(pos), np.array(vel), R, R.T @ np.array(omega), quat


def push(cid, body, force_body, torque_body):
    """Apply a force at the center of mass and a torque, both in the body frame."""
    p.applyExternalForce(body, -1, force_body.tolist(), [0, 0, 0], p.LINK_FRAME, physicsClientId=cid)
    p.applyExternalTorque(body, -1, torque_body.tolist(), p.LINK_FRAME, physicsClientId=cid)


def rotor_and_air_forces(params, rotors, R, v):
    """Force and torque on the flying drone, in the body frame (section 2.3)."""
    thrust, torque = rotors.wrench()
    drag = np.array([params.K_D_perp, params.K_D_perp, params.K_D_par]) * rotors.speed.sum() * (R.T @ v)
    return drag + np.array([0, 0, thrust]), torque


# --------------------------------------------------------------------------
class World:
    """Clock, events, log topics. The children add physics in physics()."""
    dt = 0.001

    def __init__(self, params, seed=0, gui=False):
        self.par, self.gui = params, gui
        self.rng = np.random.default_rng(seed)
        self.cid = connect(gui, self.dt)
        self.t, self.steps = 0.0, 0
        self.rotors, self.battery = Rotors(params), Battery()
        self.vbat = self.battery.open_voltage
        self.pwm = np.zeros(4)
        self.heartbeat, self._guard = 0, None       # automatic stop, see guard()
        self.override, self.override_pwm = 0, 0     # motorPowerSet.enable and .m1
        self.armed = False
        self.gyro = np.zeros(3)                     # true body rates, rad/s
        self.acc = np.array([0, 0, 1.0])            # true specific force, g
        self.gyro_bias = np.radians(self.rng.normal(0, 0.05, 3))
        self.acc_bias = self.rng.normal(0, 0.01, 3)
        self.events, self._order = [], itertools.count()
        self.subscribers = {}                       # topic -> [callback(t_ms, values)]
        self._phase = {"motors": 0, "imu": 3, "att": 5, "posvel": 7}    # ms, as on a real drone
        self.label_start, self.windows = (None, 0.0), {}

    # time ------------------------------------------------------------------
    def schedule(self, delay, action):
        heapq.heappush(self.events, (self.t + delay, next(self._order), action))

    def advance(self, seconds):
        """Run the world for this time."""
        target = self.steps + max(1, round(seconds / self.dt))
        started, sim_started = time.time(), self.t
        while self.steps < target:
            while self.events and self.events[0][0] <= self.t:
                heapq.heappop(self.events)[2]()
            self.guard()
            if self.override:
                self.pwm = np.full(4, float(self.override_pwm))
            elif not self.armed:
                self.pwm = np.zeros(4)
            self.physics()
            self.steps += 1
            self.t = self.steps * self.dt
            self.publish()
        if self.gui:
            time.sleep(max(0.0, self.t - sim_started - (time.time() - started)))

    def guard(self):
        """The automatic stop of our firmware (motor_guard.h)."""
        if not self.override:
            self._guard = None
            return
        if self._guard is None:
            self._guard = {"start": self.t, "beat": self.heartbeat, "beat_t": self.t, "high": 0.0}
        g = self._guard
        if self.heartbeat != g["beat"]:
            g["beat"], g["beat_t"] = self.heartbeat, self.t
        g["high"] += self.dt * (self.override_pwm > 56000)
        if self.t - g["beat_t"] > 0.5 or self.t - g["start"] > 30 or g["high"] > 4:
            self.override = 0

    def spin_rotors(self):
        self.rotors.step(self.pwm, self.vbat, self.dt)
        self.vbat = self.battery.step(self.par.k_F * float(self.rotors.speed @ self.rotors.speed), self.dt)

    def physics(self):
        raise NotImplementedError

    # what the script labels, for the readings of the scale ---------------------
    def on_label(self, label):
        old, start = self.label_start
        self.windows[old] = (start, self.t)
        self.label_start = (label, self.t)

    # log topics --------------------------------------------------------------
    def publish(self):
        per = round(0.010 / self.dt)
        for topic, callbacks in self.subscribers.items():
            if topic not in self._phase:            # flow, locpos, locquat: not simulated
                continue
            if self.steps % per != round(self._phase[topic] * 1e-3 / self.dt) % per:
                continue
            if self.rng.random() < 0.003:           # lost on the radio
                continue
            values = [float(v) for v in getattr(self, "log_" + topic)()]
            for callback in callbacks:
                callback(round(self.t * 1000), values)

    def log_motors(self):
        rpm = self.rotors.speed / RAD_S_PER_RPM
        rpm = np.where(rpm > 100, np.round(rpm + self.rng.normal(0, 20, 4)), 0)
        return [*np.round(self.pwm), *rpm, round(self.vbat * 1000 + self.rng.normal(0, 3))]

    def flow_values(self, v_body, height, omega=(0.0, 0.0)):
        """Flow deck (added for estimation): deltaX, deltaY [pixels per 10 ms], squal,
        outlierCount, zrange [mm]. Rough firmware camera model (mm_flow.c), 2 px noise."""
        k = 0.010 * 35 / 0.71674                        # dt * Npix / thetapix
        z = max(height, 0.05)
        dx = k * (v_body[0] / z - omega[1]) + self.rng.normal(0, 2.0)
        dy = k * (v_body[1] / z + omega[0]) + self.rng.normal(0, 2.0)
        zr = z * 1000 + self.rng.normal(0, 2.0 + 0.002 * z * 1000)
        return [round(dx), round(dy), 120, 0, round(zr)]

    def log_imu(self):
        gyro = np.degrees(self.gyro + self.gyro_bias + self.rng.normal(0, 0.002, 3))
        return [*gyro, *(self.acc + self.acc_bias + self.rng.normal(0, 0.004, 3))]

    def close(self):
        p.disconnect(self.cid)


class TableWorld(World):
    """E9: at rest, motors off. Nothing moves, so only the sensors are simulated."""
    dt = 0.001

    def physics(self):
        pass


class FlowHeldWorld(TableWorld):
    """E10 (added for estimation): the drone is held by hand over the floor, motors off.
    The label sets what the hand does: "h0.30" = still at 0.30 m, "x0.50_..." or
    "y0.50_..." = moved slowly along x or y at 0.50 m, "plain..." = over a plain floor."""
    SPEED = 0.3                                     # m/s, hand speed in the passes

    def __init__(self, params, **kw):
        super().__init__(params, **kw)
        self._phase["flow"] = 9
        self.height, self.v, self.plain = 0.3, np.zeros(3), False

    def on_label(self, label):
        super().on_label(label)
        self.v, self.plain = np.zeros(3), label.startswith("plain")
        if self.plain:
            self.height, self.v[0] = 0.5, self.SPEED
        elif label == "descent":
            self.height = 0.15
        if label[:1] in "hxy" and label[1:5].replace(".", "").isdigit():
            self.height = float(label[1:5])
            if label[0] in "xy":
                self.v["xy".index(label[0])] = self.SPEED

    def log_flow(self):
        values = self.flow_values(self.v, self.height)
        if self.plain:                              # little texture: low squal, rejected flow
            values[0], values[1], values[2], values[3] = 0, 0, 15, 1
        return values


# --------------------------------------------------------------------------
class RigWorld(World):
    """E4, E5: base + post + drone upside down, standing on the scale."""
    BASE_KG, POST_M = 0.200, 0.25

    def __init__(self, params, **kw):
        super().__init__(params, **kw)
        c = self.cid
        plate = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.08, 0.08, 0.01], physicsClientId=c)
        look = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.08, 0.08, 0.01],
                                   rgbaColor=[0.7, 0.7, 0.75, 1], physicsClientId=c)
        self.scale = p.createMultiBody(0, plate, look, [0, 0, -0.01], physicsClientId=c)
        base = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.05, 0.05, 0.01], physicsClientId=c)
        post = p.createVisualShape(p.GEOM_CYLINDER, radius=0.004, length=self.POST_M,
                                   visualFramePosition=[0, 0, self.POST_M / 2],
                                   rgbaColor=[0.4, 0.3, 0.2, 1], physicsClientId=c)
        self.rig = p.createMultiBody(
            self.BASE_KG, base, post, [0, 0, 0.01], linkMasses=[params.m],
            linkCollisionShapeIndices=[-1], linkVisualShapeIndices=[drone_visual(c, params)],
            linkPositions=[[0, 0, self.POST_M]], linkOrientations=[[1, 0, 0, 0]],   # upside down
            linkInertialFramePositions=[[0, 0, 0]], linkInertialFrameOrientations=[[0, 0, 0, 1]],
            linkParentIndices=[0], linkJointTypes=[p.JOINT_FIXED], linkJointAxis=[[0, 0, 1]],
            physicsClientId=c)
        for link in (-1, 0):
            p.changeDynamics(self.rig, link, linearDamping=0, angularDamping=0, physicsClientId=c)
        self.acc = np.array([0, 0, -1.0])
        self.readings = []                          # (t, grams)
        for _ in range(500):
            p.stepSimulation(physicsClientId=c)

    def physics(self):
        self.spin_rotors()
        if not self.pwm.any() and self.rotors.speed.max() < 1 and self.steps % 20:
            return                                  # resting: nothing to compute
        thrust, torque = self.rotors.wrench()
        p.applyExternalForce(self.rig, 0, [0, 0, thrust], [0, 0, 0], p.LINK_FRAME, physicsClientId=self.cid)
        p.applyExternalTorque(self.rig, 0, torque.tolist(), p.LINK_FRAME, physicsClientId=self.cid)
        p.stepSimulation(physicsClientId=self.cid)
        contacts = p.getContactPoints(self.rig, self.scale, physicsClientId=self.cid)
        self.readings.append((self.t, sum(k[9] for k in contacts) / G * 1000))

    def scale_mean(self, label=None):
        """Mean scale reading [g], rounded to 0.01 g: in a labelled window, or now."""
        start, end = self.windows[label] if label else (self.t - 0.2, self.t)
        values = [g for t, g in self.readings if start <= t <= end]
        return round(float(np.mean(values)) + self.rng.normal(0, 0.01), 2)


# --------------------------------------------------------------------------
class PendulumWorld(World):
    """E3: a body hanging on two threads. The threads are stiff springs that only pull."""
    dt = 0.0005
    BAR_Z, STIFFNESS, THREAD_DAMPING, AIR_DECAY = 1.0, 3000.0, 1.5, 0.02
    # position -> (body axis that points up, body axis that points along the bar)
    AXES = {"A": ((1, 0, 0), (0, 1, 0)), "B": ((0, 1, 0), (1, 0, 0)), "C": ((0, 0, -1), (1, 0, 0)),
            "rod": ((0, 0, 1), (1, 0, 0))}
    ROD = {"mass": 0.0266, "length": 0.120, "radius": 0.003}

    def __init__(self, params, position, **kw):
        super().__init__(params, **kw)
        self.position = position
        up, along = (np.array(a, float) for a in self.AXES[position])
        if position == "rod":
            r = self.ROD
            self.mass = r["mass"]
            side = self.mass * (r["length"] ** 2 / 12 + r["radius"] ** 2 / 4)
            self.inertia = (self.mass * r["radius"] ** 2 / 2, side, side)
            look = p.createVisualShape(p.GEOM_CYLINDER, radius=r["radius"], length=r["length"],
                                       visualFrameOrientation=p.getQuaternionFromEuler([0, math.pi / 2, 0]),
                                       physicsClientId=self.cid)
            centre = np.zeros(3)
        else:
            self.mass, self.inertia = params.m, params.inertia
            look = drone_visual(self.cid, params)
            centre = -np.array(params.cog)          # geometric center, seen from the CoG
        self.body = p.createMultiBody(self.mass, -1, look, [0, 0, 0.5], physicsClientId=self.cid)
        set_rigid(self.cid, self.body, self.inertia)
        self.up, self.along, self.centre = up, along, centre
        self.damping = 0.0
        self.hang()

    def hang(self):
        """New hanging: small differences in d and L, as in the lab."""
        self.d = 2 * self.par.ell + self.rng.normal(0, 0.0002)
        self.L = 0.500 + self.rng.normal(0, 0.002)
        # A and B hang from two motor mounts, C from two knots 30 mm above the mount plane
        height = {"A": self.par.ell, "B": self.par.ell, "C": 0.030, "rod": 0.0}[self.position]
        self.hooks = np.array([self.centre + height * self.up + s * self.d / 2 * self.along
                               for s in (+1, -1)])
        self.anchors = np.array([[s * self.d / 2, 0, self.BAR_Z] for s in (+1, -1)])
        self.rest_length = self.L - self.mass * G / 2 / self.STIFFNESS
        third = np.cross(self.up, self.along)
        R = np.array([self.along, third, self.up])      # rows: world x, y, z in the body frame
        self.set_pose(np.array([0, 0, self.BAR_Z - self.L]) - R @ (self.hooks.mean(axis=0)), R)
        self.damping = 8.0                              # settle quickly to the hanging angle
        self.advance(4.0)
        self.damping = 0.0

    def set_pose(self, position, R):
        w = math.sqrt(max(0.0, 1 + np.trace(R))) / 2
        if w > 1e-3:
            q = [(R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w]
        else:                                           # half turn: take it from the diagonal
            k = int(np.argmax(np.diag(R)))
            axis = (R[:, k] + np.eye(3)[k]) / math.sqrt(2 * (1 + R[k, k]))
            q = [*axis, 0.0]
        p.resetBasePositionAndOrientation(self.body, list(position), q, physicsClientId=self.cid)
        p.resetBaseVelocity(self.body, [0, 0, 0], [0, 0, 0], physicsClientId=self.cid)

    def release(self):
        """Twist by 5 to 6.5 deg about the vertical, let go, and wait 5 s."""
        self.damping = 8.0
        self.advance(3.0)
        self.damping = 0.0
        pos, _, R, _, _ = body_state(self.cid, self.body)
        a = math.radians(self.rng.uniform(5.0, 6.5)) * self.rng.choice([-1, 1])
        Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        self.set_pose(pos, Rz @ R)
        p.resetBaseVelocity(self.body, [*self.rng.normal(0, 0.002, 2), 0], [0, 0, 0],
                            physicsClientId=self.cid)   # nobody releases perfectly
        self.advance(5.0)

    def physics(self):
        pos, vel, R, w_body, _ = body_state(self.cid, self.body)
        w = R @ w_body
        force, torque = np.zeros(3), np.zeros(3)
        for hook, anchor in zip(self.hooks, self.anchors):
            arm = R @ hook
            line = anchor - (pos + arm)
            length = math.sqrt(line @ line)
            line = line / length
            speed = -float(line @ (vel + np.cross(w, arm)))
            pull = self.STIFFNESS * (length - self.rest_length) + self.THREAD_DAMPING * speed
            if pull > 0:                                # a thread cannot push
                force += pull * line
                torque += np.cross(arm, pull * line)
        rate = 2 * self.AIR_DECAY + self.damping
        force -= self.damping * self.mass * vel
        torque -= rate * (R @ (np.array(self.inertia) * w_body))
        push(self.cid, self.body, R.T @ force, R.T @ torque)
        p.stepSimulation(physicsClientId=self.cid)
        self.gyro = w_body
        self.acc = R.T @ force / (self.mass * G)
        if self.gui and self.steps % 40 == 0:
            for i, (hook, anchor) in enumerate(zip(self.hooks, self.anchors)):
                p.addUserDebugLine(list(anchor), list(pos + R @ hook), [0, 0, 0], 1, 0.05,
                                   physicsClientId=self.cid)

    def photo_angle(self):
        """Position A: angle between the mount plane and the vertical [deg], + on the z side."""
        R = body_state(self.cid, self.body)[2]
        return -math.degrees(math.asin(R[2, 2]))


# --------------------------------------------------------------------------
class Commander:
    """Copy of the firmware's high-level commander: smooth paths of degree 7."""

    def __init__(self):
        self.pos, self.yaw = np.zeros(3), 0.0
        self.path, self.start = None, 0.0
        self.stored = {}

    def move(self, t, goal, yaw, duration, relative):
        p0, y0 = self.reference(t)[0], self.reference(t)[3]
        goal = np.array(goal, float) + (p0 if relative else 0)
        yaw = yaw + (y0 if relative else 0)

        def path(time_in):
            s = min(max(time_in / duration, 0.0), 1.0)
            q = 35 * s**4 - 84 * s**5 + 70 * s**6 - 20 * s**7
            dq = (140 * s**3 - 420 * s**4 + 420 * s**5 - 140 * s**6) / duration
            ddq = (420 * s**2 - 1680 * s**3 + 2100 * s**4 - 840 * s**5) / duration**2
            step, turn = goal - p0, yaw - y0
            return p0 + q * step, dq * step, ddq * step, y0 + q * turn, dq * turn, ddq * turn
        self.path, self.start = path, t

    def play(self, t, number, reverse):
        """Start an uploaded trajectory, moved so that it begins at the current point."""
        pieces = self.stored[number]
        total = sum(piece.duration for piece in pieces)
        p0, y0 = self.reference(t)[0], self.reference(t)[3]

        def raw(time_in):
            time_in = min(max(time_in, 0.0), total)
            for piece in pieces:
                if time_in <= piece.duration or piece is pieces[-1]:
                    break
                time_in -= piece.duration
            polys = [np.polynomial.Polynomial(getattr(piece, "p" + a).p) for a in "xyz"]
            return [np.array([poly.deriv(k)(time_in) if k else poly(time_in) for poly in polys])
                    for k in range(3)]
        shift = p0 - raw(total if reverse else 0.0)[0]

        def path(time_in):
            if time_in >= total:
                time_in = total
            pos, vel, acc = raw(total - time_in if reverse else time_in)
            return pos + shift, (-vel if reverse else vel), acc, y0, 0.0, 0.0
        self.path, self.start = path, t

    def reference(self, t):
        """Wanted position, velocity, acceleration, yaw, yaw rate, yaw acceleration."""
        if self.path is None:
            return self.pos, np.zeros(3), np.zeros(3), self.yaw, 0.0, 0.0
        return self.path(t - self.start)


class FlightWorld(World):
    """E6, E7, E8: free flight. The controller is a simple cascaded one that follows
    the commander. It is NOT a copy of the firmware's PID controller."""
    GROUND_Z = 0.015

    def __init__(self, params, **kw):
        super().__init__(params, **kw)
        floor = p.createCollisionShape(p.GEOM_PLANE, physicsClientId=self.cid)
        look = p.createVisualShape(p.GEOM_BOX, halfExtents=[3, 3, 0.001],
                                   rgbaColor=[0.85, 0.88, 0.85, 1], physicsClientId=self.cid)
        p.createMultiBody(0, floor, look, [0, 0, 0], physicsClientId=self.cid)
        self.body = drone_body(self.cid, params, [0, 0, self.GROUND_Z])
        self.commander, self.flying = Commander(), False
        self.e_int, self.r_int = np.zeros(3), np.zeros(3)
        self.pos, self.vel, self.R, self.gyro, self.quat = body_state(self.cid, self.body)
        self.J = np.array(params.inertia)
        self._phase["flow"] = 9                     # the Flow deck is on in every flight

    def start_flight(self, height, duration):
        if not self.armed:
            return
        self.commander.pos = np.array([self.pos[0], self.pos[1], 0.0])
        self.commander.path = None
        self.e_int[:], self.r_int[:] = 0, 0
        self.commander.move(self.t, [self.pos[0], self.pos[1], height], 0.0, duration, relative=False)
        self.flying = True

    def control(self):
        """State -> four PWM commands (500 Hz)."""
        dt = 2 * self.dt
        x_ref, v_ref, a_ref, yaw, yaw_rate, yaw_acc = self.commander.reference(self.t)
        x = self.pos - [0, 0, self.GROUND_Z] + self.rng.normal(0, 0.0005, 3)
        e_x, e_v = x_ref - x, v_ref - self.vel
        self.e_int = np.clip(self.e_int + e_x * dt, -0.5, 0.5)
        acc = (a_ref + np.array([10, 10, 25]) * e_x + np.array([5.5, 5.5, 9]) * e_v
               + np.array([4, 4, 10]) * self.e_int)
        acc[:2] = np.clip(acc[:2], -5, 5)
        force = self.par.m * (acc + [0, 0, G])
        thrust = max(0.0, float(force @ self.R[:, 2]))

        z_ref = force / np.linalg.norm(force)
        y_ref = np.cross(z_ref, [math.cos(yaw), math.sin(yaw), 0])
        y_ref /= np.linalg.norm(y_ref)
        R_ref = np.column_stack((np.cross(y_ref, z_ref), y_ref, z_ref))
        S = 0.5 * (R_ref.T @ self.R - self.R.T @ R_ref)
        e_r = np.array([S[2, 1], S[0, 2], S[1, 0]])
        e_w = self.gyro - np.array([0, 0, yaw_rate])
        self.r_int = np.clip(self.r_int + e_r * dt, -0.2, 0.2)
        torque = self.J * (np.array([0, 0, yaw_acc]) - np.array([320, 320, 100]) * e_r
                           - np.array([32, 32, 18]) * e_w - np.array([600, 600, 100]) * self.r_int)

        # torque and thrust -> four thrusts -> speeds -> PWM (with battery compensation)
        ell, ratio = self.par.ell, self.par.k_M / self.par.k_F
        f = (thrust + SIGN_Y * torque[0] / ell - SIGN_X * torque[1] / ell + SPIN * torque[2] / ratio) / 4
        speed = np.sqrt(np.clip(f, 0.005, None) / self.par.k_F)
        volts = (speed - self.par.c_0) / self.par.c_1
        return np.round(np.clip(volts / self.vbat, 0.02, 1) * PWM_MAX)

    def physics(self):
        if self.armed and self.flying:
            if self.steps % 2 == 0:
                self.pwm = self.control()
        else:
            self.pwm = np.zeros(4)
        self.spin_rotors()
        force, torque = rotor_and_air_forces(self.par, self.rotors, self.R, self.vel)
        push(self.cid, self.body, force, torque)
        p.stepSimulation(physicsClientId=self.cid)
        old = self.vel
        self.pos, self.vel, self.R, self.gyro, self.quat = body_state(self.cid, self.body)
        self.acc = self.R.T @ ((self.vel - old) / self.dt + [0, 0, G]) / G

    def log_att(self):
        q = np.array(self.quat) + self.rng.normal(0, 0.001, 4)
        return q / np.linalg.norm(q)

    def log_flow(self):
        height = max(self.pos[2] - self.GROUND_Z, 0.0) / max(self.R[2, 2], 0.5)
        return self.flow_values(self.R.T @ self.vel, height, self.gyro[:2])

    def log_posvel(self):
        return [*(self.pos - [0, 0, self.GROUND_Z] + self.rng.normal(0, 0.001, 3)),
                *(self.vel + self.rng.normal(0, 0.005, 3))]


# --------------------------------------------------------------------------
def weigh_on_feet(params, side, rng):
    """E1: two feet on the scale, two on the block, or all four on the scale.

    Input: side "all", "front" or "left". Output: scale reading [g], 0.01 g steps.
    """
    cid = connect()
    foot, depth = 0.002, 0.020
    plates = {}
    for name, sign in (("scale", 1), ("block", -1)):
        half = [0.02, 0.1, 0.01] if side != "left" else [0.1, 0.02, 0.01]
        centre = [sign * params.ell, 0, -0.01] if side != "left" else [0, sign * params.ell, -0.01]
        shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=half, physicsClientId=cid)
        plates[name] = p.createMultiBody(0, shape, -1, centre, physicsClientId=cid)
    feet = p.createCollisionShapeArray(
        [p.GEOM_SPHERE] * 4, radii=[foot] * 4,
        collisionFramePositions=[[SIGN_X[i] * params.ell - params.x_CoG, SIGN_Y[i] * params.ell - params.y_CoG,
                                  -depth - params.z_CoG] for i in range(4)], physicsClientId=cid)
    drone = p.createMultiBody(params.m, feet, -1, [params.x_CoG, params.y_CoG, depth + params.z_CoG + foot],
                              physicsClientId=cid)
    set_rigid(cid, drone, params.inertia)
    total = []
    for step in range(3000):
        p.stepSimulation(physicsClientId=cid)
        if step >= 2000:
            on = [plates["scale"]] if side != "all" else list(plates.values())
            total.append(sum(k[9] for b in on for k in p.getContactPoints(drone, b, physicsClientId=cid)))
    p.disconnect(cid)
    return round(float(np.mean(total)) / G * 1000 + rng.normal(0, 0.01), 2)


def replay(params, pos, vel, quat, omega_body, speeds, accelerations, dt):
    """Fly the rigid body with GIVEN rotor speeds, without any controller.

    Input: start state, speeds and accelerations of the rotors (N x 4), time step.
    Output: positions, velocities, quaternions and body rates after every step.
    """
    cid = connect(dt=dt)
    body = drone_body(cid, params, list(pos), list(quat), visual=False)
    p.resetBaseVelocity(body, list(vel), list(rotation(quat) @ omega_body), physicsClientId=cid)
    rotors, out = Rotors(params), []
    for speed, acc in zip(speeds, accelerations):
        rotors.speed, rotors.acc = speed, acc
        _, v, R, _, _ = body_state(cid, body)
        push(cid, body, *rotor_and_air_forces(params, rotors, R, v))
        p.stepSimulation(physicsClientId=cid)
        x, v, _, w, q = body_state(cid, body)
        out.append((x, v, np.array(q), w))
    p.disconnect(cid)
    return [np.array(column) for column in zip(*out)]
