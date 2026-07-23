import time

import numpy as np
from pmr_elirobots_sdk import EC
from roboticstoolbox import DHRobot, RevoluteDH
from scipy.spatial.transform import Rotation as R
from spatialmath.pose3d import SE3


def degrees_to_rad(deg: float):
    return deg * np.pi / 180


def rad_to_degree(rad: float):
    return rad * 180 / np.pi


def create_ec63_robot()->DHRobot:
    full_spin = degrees_to_rad(360) * np.array([-1, 1])
    partial_spin = degrees_to_rad(158) * np.array([-1, 1])
    links = [
        RevoluteDH(d=0.1400, a=0.000, alpha=-np.pi / 2, qlim=full_spin),
        RevoluteDH(d=0.0000, a=0.270, alpha=0.0, qlim=full_spin),
        RevoluteDH(d=0.0000, a=0.256, alpha=0.0, qlim=partial_spin),
        RevoluteDH(d=0.1035, a=0.000, alpha=-np.pi / 2, qlim=full_spin),
        RevoluteDH(d=0.0980, a=0.000, alpha=-np.pi / 2, qlim=full_spin),
        RevoluteDH(d=0.0890, a=0.000, alpha=0.0, qlim=full_spin),
    ]

    return DHRobot(links)


if __name__ == "__main__":
    ec63_robot = create_ec63_robot()

    T = ec63_robot.fkine(np.zeros((6,)))

    sol = ec63_robot.ikine_LM(T)

    q_hat = sol.q.tolist()

    print(q_hat)

    T_hat = ec63_robot.fkine(q_hat)

    print(T)

    # print()

    # print(T_hat)

    phy_robot = EC("192.168.1.201", auto_connect=True)
    phy_robot.robot_servo_on()

    def move_joints_rad(q):
        return phy_robot.move_joint([deg * 180 / np.pi for deg in q], speed=30)

    # print(phy_robot.get_joint())

    orientacao_inicial = R.from_euler("xyz", [np.pi, 0, 0])

    q0 = np.array(
        [
            degrees_to_rad(90),
            degrees_to_rad(-155),
            degrees_to_rad(100),
            degrees_to_rad(-35),
            degrees_to_rad(90),
            0.0,
        ]
    )

    home_pos = np.array([-103.723, 100.0, 375.859]) * 1e-3

    pose = np.empty((4, 4))

    pose[:3, :3] = orientacao_inicial.as_matrix()
    pose[:3, 3] = home_pos.transpose()
    pose[3, :] = np.array([0, 0, 0, 1])

    print(SE3(pose))

    np.set_printoptions(precision=3, suppress=True)
    print(pose)

    sol = ec63_robot.ikine_LM(pose)

    print(sol)

    q_rad = [rad_to_degree(ang) for ang in sol.q]

    def move_to_base(point: np.ndarray):
        orientacao_inicial = R.from_euler("xyz", [np.pi, 0, 0])

        pose = np.empty((4, 4))

        pose[:3, :3] = orientacao_inicial.as_matrix()
        pose[:3, 3] = point.transpose()
        pose[3, :] = np.array([0, 0, 0, 1])

        sol = ec63_robot.ikine_LM(pose, q0=q0)

        if not sol.success:
            print("PANIC!")
            return

        q_rad = [rad_to_degree(ang) for ang in sol.q]

        phy_robot.move_joint(q_rad, speed=30)

    home_pos = np.array([-103.723, 30.0, 375.859]) * 1e-3

    move_to_base(home_pos)

    # origin = home_pos + np.array([0.0, 200.0, -100.0]) * 1e-3
    origin = np.array([-177.5, 213.2, 200.0]) * 1e-3

    square_side = 350.0
    p1 = origin + np.array([0, 0, 0]) * 1e-3
    p2 = origin + np.array([square_side, 0, 0]) * 1e-3
    p3 = origin + np.array([square_side, square_side, 0]) * 1e-3
    p4 = origin + np.array([0, square_side, 0]) * 1e-3

    sleep_time = 1
    while True:
        print(f"Move to p1 {p1 * 1e3}")
        move_to_base(p1)
        time.sleep(sleep_time)

        print(f"Move to p2 {p2 * 1e3}")
        move_to_base(p2)
        time.sleep(sleep_time)

        print(f"Move to p3 {p3 * 1e3}")
        move_to_base(p3)
        time.sleep(sleep_time)

        print(f"Move to p4 {p4 * 1e3}")
        move_to_base(p4)
        time.sleep(sleep_time)
