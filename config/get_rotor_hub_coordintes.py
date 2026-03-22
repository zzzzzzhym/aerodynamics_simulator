import numpy as np
from scipy.spatial.transform import Rotation as R

MM_TO_M = 1e-3
class HexRotorGeometry:
    is_ccw_twist = [False, True, False, True, False, True]  # all 6 rotors
    propeller_orientation = np.deg2rad(np.array([30, 90, 150, 210, 270, 330]))
    l_motor_shaft = 64.55*0.001
    twist_angle = np.deg2rad(30)
    def __init__(self):
        # pipe tip coordinate
        y_sym_axis = 483.1678*0.001
        x_sym_axis = 0.0

        theta_head = np.deg2rad(52.6174)
        l_center_to_pipe_head = 32.8959*0.001
        x_pipe_head = l_center_to_pipe_head*np.sin(theta_head)
        y_pipe_head = l_center_to_pipe_head*np.cos(theta_head)

        theta_pipe = np.deg2rad(60)
        l_pipe = (402 + 38 + 31.0751)*0.001

        x_pipe_tip = l_pipe*np.sin(theta_pipe)
        y_pipe_tip = l_pipe*np.cos(theta_pipe)

        x_side = x_pipe_head + x_pipe_tip
        y_side = y_pipe_head + y_pipe_tip

        self.pipe_tip_position = [
            np.array([x_side, y_side,  0]),
            np.array([x_sym_axis, y_sym_axis, 0]),
            np.array([-x_side, y_side,  0]),
            np.array([-x_side, -y_side,  0]),
            np.array([x_sym_axis, -y_sym_axis, 0]),
            np.array([x_side, -y_side,  0]),
        ]

        self.disk_hub_position = []
        for i, p in enumerate(self.pipe_tip_position):
            self.disk_hub_position.append(HexRotorGeometry.get_disk_hub_coordintate(p, i))

        self.disk_hub_rotation = []
        for i, _ in enumerate(self.pipe_tip_position):
            self.disk_hub_rotation.append(HexRotorGeometry.get_hub_coordinate_rotation(i))

    @staticmethod
    def get_disk_hub_coordintate(pipe_tip_coordinate, rotor_id):
        """
        is_twisted_ccw: looking from outside into the vehicle center horizontally, is the propeller twisted in ccw direction
        """
        

        dz = HexRotorGeometry.l_motor_shaft*np.cos(HexRotorGeometry.twist_angle)
        dxy = HexRotorGeometry.l_motor_shaft*np.sin(HexRotorGeometry.twist_angle)
        if HexRotorGeometry.is_ccw_twist[rotor_id]:
            theta = HexRotorGeometry.propeller_orientation[rotor_id] - np.deg2rad(90)
        else:
            theta = HexRotorGeometry.propeller_orientation[rotor_id] + np.deg2rad(90)

        dx = dxy*np.cos(theta)
        dy = dxy*np.sin(theta)

        return (pipe_tip_coordinate + np.array([dx, dy, dz]))
    
    @staticmethod
    def get_hub_coordinate_rotation(rotor_id):
        sign = 1
        if HexRotorGeometry.is_ccw_twist[rotor_id] == False:
            sign = -sign
        # original rotation: intrinsic z then x 
        r = R.from_euler('ZX', [HexRotorGeometry.propeller_orientation[rotor_id], sign*np.deg2rad(30)])
        # convert to intrinsic xyz 
        angles_xyz = r.as_euler('XYZ')
        return angles_xyz




def main():
    geom = HexRotorGeometry()

    print("Pipe tip positions:")
    for i, pos in enumerate(geom.pipe_tip_position):
        print(f"  rotor {i}: {pos}")

    print("\nDisk hub positions:")
    for i, pos in enumerate(geom.disk_hub_position):
        print(f"  rotor {i}: {pos}")

    print("\nDisk hub rotation:")
    for i, r in enumerate(geom.disk_hub_rotation):
        print(f"  rotor {i}: {r}")


if __name__ == "__main__":
    main()


