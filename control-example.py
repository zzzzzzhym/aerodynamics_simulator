import arcpy as ar
import numpy as np

def print_matrix(R, precision=6):
    for row in R:
        print(" ".join(f"{val: .{precision}f}" for val in row))


def quat_to_rotmat_fast(q, normalize=True):
    q = np.asarray(q, dtype=np.float64)

    if normalize:
        q = q / np.linalg.norm(q)

    w, x, y, z = q

    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    R = np.array([
        [1 - 2*(yy + zz), 2*(xy - wz),     2*(xz + wy)],
        [2*(xy + wz),     1 - 2*(xx + zz), 2*(yz - wx)],
        [2*(xz - wy),     2*(yz + wx),     1 - 2*(xx + yy)]
    ])

    return R

def get_pitch_from_rotmat_stable(R):
    return np.arctan2(
        -R[2, 0],
        np.sqrt(R[0, 0]**2 + R[1, 0]**2)
    )


c = ar.Controller()
px4 = c.get_object('tarot960/core/px4')
sensor = c.get_object('tarot960/core/info')

flow = c.get_object('tarot960/hub0/flow_sensor')

motor_speed_setter_hub0_cw = c.get_object('tarot960/hub0/motor_speed_control')
motor_speed_setter_hub1_ccw = c.get_object('tarot960/hub1/motor_speed_control')
motor_speed_setter_hub2_cw = c.get_object('tarot960/hub2/motor_speed_control')
motor_speed_setter_hub3_ccw = c.get_object('tarot960/hub3/motor_speed_control')
motor_speed_setter_hub4_cw = c.get_object('tarot960/hub4/motor_speed_control')
motor_speed_setter_hub5_ccw = c.get_object('tarot960/hub5/motor_speed_control')



# set property example (set before start)
c.set_object_property_float(px4, 'rate_controller.k_gain.roll', 0.0)

block_fluid = c.get_system_by_name('Blocks Fluid')
c.set_object_property_uint(block_fluid, 'blocks.max_block_count', 1024)


control_frequency = 50.0
duration = 10.0

c.start()
t = 0.0
i = 0
while (t < duration):
    # Set control input (e.g. run a controller)
    px4_input = [0.0, 0.5, 0.0, 1.0, np.nan, np.nan, np.nan, np.nan, np.nan, np.nan, np.sin(t), np.nan] # This is the input vector
    px4_input[10] = 0.0
    t += 1.0 / control_frequency

    world_intput = {px4: px4_input, 
                    motor_speed_setter_hub0_cw: (-400),
                    motor_speed_setter_hub1_ccw: (400),
                    motor_speed_setter_hub2_cw: (-400),
                    motor_speed_setter_hub3_ccw: (400),
                    motor_speed_setter_hub4_cw: (-400),
                    motor_speed_setter_hub5_ccw: (400),
              }

    reply = c.simulate_until(t,  world_intput, [sensor, flow])
    
    i += 1

    mmm = c.export(i)
    # vtk for paraview will be saved in the same path to art file


    if reply.is_failed():
        print('Simulation failed!')
        break
    else:
        body_state = reply.get_output_of(sensor)
        flow_state = reply.get_output_of(flow)

        # Run controller, log or record...
        p_x = body_state[0]
        p_y = body_state[1]
        p_z = body_state[2]
        q = body_state[3:7]
        r = quat_to_rotmat_fast(q)
        print("---------------------------")
        print_matrix(r)
        print(f'pitch: {np.degrees(get_pitch_from_rotmat_stable(r))}')
        print(f'x: {p_x:.2f}, y: {p_y:.2f}, z: {p_z:.2f}')
        # print(f'flow_state: {flow_state[0]:.2f}, {flow_state[1]:.2f}, {flow_state[2]:.2f}')

c.clear()
c.close()
print("Done.")
