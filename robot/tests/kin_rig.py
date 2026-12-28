"""KinRig: the fake robot with an arm that HAS joints: the UR3e's nominal forward and inverse kinematics (robot/tools/ur3e_ik.py), a movej that is
linear in the joints, a movel that is straight and followed by the joints. `harsh`: the IK names wrist 3 a whole turn off, as a controller may."""
import math
import threading
import time

import numpy as np

from robot.tcp_offset import flange_pose, matrix_to_rotvec, pose_to_matrix
from robot.tests.test_motion_v9 import CAP_Q, Rig
from robot.tests.urscript_fake import P, interpolate_pose
from robot.tools import ur3e_ik as K

VIEW_Q3 = [-0.519585, -1.467996, 0.523599, -0.65223, -1.526814, 4.1757]
TCP_ERR = (0.0009, -0.025)


def shipped(file, text):
    """The script as it is on the robot: turning on, the TCP error in (the plain fake switches both off)."""
    if file == "setup":
        for old, new in (("global ROTATE_OK = False", "global ROTATE_OK = True"), ("global TCP_ERR_X = 0.0 ", "global TCP_ERR_X = %s " % TCP_ERR[0]),
                         ("global TCP_ERR_Y = 0.0 ", "global TCP_ERR_Y = %s " % TCP_ERR[1])):
            assert old in text, old
            text = text.replace(old, new)
    return text


class KinRig(Rig):
    def __init__(self, commands, q=VIEW_Q3, version="v12", at=200, harsh=True, edit=None, back=False, **kw):
        """back: W3_BACK is switched on, and the arm stands one wrist turn less at the start too."""
        def change(file, text):
            text = shipped(file, text)
            if back and file == "setup":
                assert "global W3_BACK    = False" in text
                text = text.replace("global W3_BACK    = False", "global W3_BACK    = True")
            return edit(file, text) if edit else text
        super().__init__(list(commands), version=version, edit=change, **kw)
        q = list(q[:5]) + [q[5] - 2 * math.pi] if back else q
        self.harsh, self.trace, self.jv = harsh, [], []
        self.gripper.object_at = at
        self.stand(q)
        self.ik_fn = self._near
        self.ik_ok = lambda pose, tol=None: bool(K.closed_form(self._flange(pose)))

    def stand(self, q):
        """The arm stands at these joints."""
        self.q = [float(v) for v in q]
        self.tcp = self.get_forward_kin(self.q)

    def _flange(self, pose):
        return pose_to_matrix(list(pose)) @ np.linalg.inv(pose_to_matrix(list(self.offset) + [0.0, 0.0, 0.0]))

    def _near(self, pose, qnear, harsh=None):
        q = K.nearest(list(pose), np.array(qnear, float), list(self.offset) + [0.0, 0.0, 0.0])
        if q is None:
            raise AssertionError("get_inverse_kin without a solution: the robot program stops here")
        q[5] += 2 * math.pi * round((qnear[5] - q[5]) / (2 * math.pi))
        if self.harsh if harsh is None else harsh:
            q[5] += -2 * math.pi if q[5] > 0 else 2 * math.pi
        return [float(v) for v in q]

    def get_forward_kin(self, q, tcp=None):
        T = flange_pose(np.array(q, float)) @ pose_to_matrix(list(self.offset if tcp is None else tcp)[:3] + [0.0, 0.0, 0.0])
        return P([float(v) for v in T[:3, 3]] + [float(v) for v in matrix_to_rotvec(T[:3, :3])])

    def joints(self):
        return list(self.q)

    def _steps(self, kind, at):
        """at(k) -> (tcp, joints) for k = 0.1 .. 1, stoppable like the plain fake's travel."""
        me = threading.get_ident()
        self._stopped.discard(me)
        self._movers.add(me)
        try:
            for i in range(1, 11):
                self._check_killed()
                if me in self._stopped:
                    return
                if self.step_s > 0:
                    time.sleep(self.step_s)
                    self._check_killed()
                    if me in self._stopped:
                        return
                self.tcp, self.q = at(i / 10.0)
                self.trace.append((kind, P(self.tcp), list(self.q)))
        finally:
            self._movers.discard(me)

    def _travel(self, to):
        a = P(self.tcp)

        def at(k):
            pose = interpolate_pose(a, P(to), k)
            return P(pose), self._near(pose, self.q, harsh=False)
        self._steps("movel", at)

    def movej(self, q, a, v):
        qa, qb = list(self.q), [float(x) for x in q]
        self.jv.append((a, v))
        with self.controlling():
            self.moves.append(("movej", P(self.tcp), self.get_forward_kin(qb), a, v))
            self.joint_moves = getattr(self, "joint_moves", []) + [qb]

            def at(k):
                qk = [x + (y - x) * k for x, y in zip(qa, qb)]
                return self.get_forward_kin(qk), qk
            self._steps("movej", at)
