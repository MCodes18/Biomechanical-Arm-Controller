import mujoco
import mujoco.viewer
import numpy as np
import time
import matplotlib.pyplot as plt

model = mujoco.MjModel.from_xml_path("muscle_arm.xml")
data = mujoco.MjData(model)

fingertip_id = model.site('fingertip').id
target_id = model.body('target').id

print("\nBiomechanical Arm Reaching Simulation")

#Control Parameters
Kp = 1.0  #Proportional Gain
Kd = 2.5  #Derivative Gain
lambda_damping = 0.08

#Muscles have some tension -> co-contraction
baseline_move = 0.25
baseline_hold = 0.20

MAX_CART_VEL = 0.25
MAX_QDOT = 0.5
MIN_REACH_TIME = 0.4  #time after which the hold initiates after the fingertip reaches within the radius to dampen

CAPTURE_RADIUS = 0.045
captured = False   #key to determine whether the fingertip has reached target (boolean)

# Reset
mujoco.mj_resetData(model, data)
mujoco.mj_forward(model, data)

start_pos = data.site_xpos[fingertip_id].copy()
target_pos = data.xpos[target_id].copy()

print(f"Start:  ({start_pos[0]:.3f}, {start_pos[2]:.3f})")
print(f"Target: ({target_pos[0]:.3f}, {target_pos[2]:.3f})")
print(f"Initial distance: {np.linalg.norm(target_pos-start_pos):.3f} m\n")

distances = []
#For plot
times=[]
traj_x=[]
traj_z=[]

with mujoco.viewer.launch_passive(model, data) as viewer:
    start_time = time.time()
    last_print = 0.0

    while viewer.is_running() and time.time() - start_time < 20:
        step_start = time.time()

        fp = data.site_xpos[fingertip_id].copy()
        error = target_pos - fp
        dist = np.linalg.norm(error)
        distances.append(dist)

        #For plot
        times.append(time.time()-start_time)
        traj_x.append(fp[0])
        traj_z.append(fp[2])

        #Capture and Hold Logic
        t = time.time() - start_time
        if dist < CAPTURE_RADIUS and t > MIN_REACH_TIME:
            captured = True

        if captured:
            #Co-contraction hold
            data.ctrl[:] = baseline_hold
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(0.01)
            continue

        #Jacobian Control (for moving)
        jacp = np.zeros((3, model.nv))  #position
        jacr = np.zeros((3, model.nv))  #rotation
        mujoco.mj_jacSite(model, data, jacp, jacr, fingertip_id)

        J = jacp[:, :2]  #mapping of joint velocities to fingertip velocities 

        v_des = Kp * error  #desired velocity
        v_norm = np.linalg.norm(v_des)  #to continously check if the desired velocity is maintained and based on it move or damp it
        if v_norm > MAX_CART_VEL:
            v_des *= MAX_CART_VEL / v_norm

        qvel = data.qvel[:2] #To damp   qvel-> current joint speed
        v_curr = J @ qvel  #current fingertip speed
        v_des -= Kd * v_curr

        #damped least-squares inverse Jacobian-> based on joint speed produce desired fingertip motion 
        JtJ = J.T @ J
        qdot = np.linalg.solve(
            JtJ + lambda_damping * np.eye(2),
            J.T @ v_des
        )

        qdot = np.clip(qdot, -MAX_QDOT, MAX_QDOT) #clamp joint speeds

        tau_shoulder, tau_elbow = qdot  #Control effort to decide how much each joint need to move

        #Activation of muscles based on joint intent
        gain = 0.4
        sh_flex = baseline_move
        sh_ext  = baseline_move
        el_flex = baseline_move
        el_ext  = baseline_move

        if tau_shoulder > 0: #if forward
            sh_flex += gain * tau_shoulder
            sh_ext  -= gain * tau_shoulder
        else:
            sh_ext  += -gain * tau_shoulder
            sh_flex -= -gain * tau_shoulder

        if tau_elbow > 0: #if forward
            el_ext  += gain * tau_elbow
            el_flex -= gain * tau_elbow
        else:
            el_flex += -gain * tau_elbow
            el_ext  -= -gain * tau_elbow

        #Application of muscle controls-> overall avoids complete relaxation and over-contraction
        data.ctrl[0] = np.clip(sh_flex, 0.05, 0.9)
        data.ctrl[1] = np.clip(sh_ext,  0.05, 0.9)
        data.ctrl[2] = np.clip(el_flex, 0.05, 0.9)
        data.ctrl[3] = np.clip(el_ext,  0.05, 0.9)

        #Stepping the simulation (updating)
        mujoco.mj_step(model, data)
        viewer.sync()

        t = time.time() - start_time
        if t - last_print >= 1.0:
            print(
                f"t={t:4.1f}s | D={dist:.4f} | "
                f"Pos=({fp[0]:+.3f},{fp[2]:+.3f}) | "
                f"CAPTURED={captured}"
            )
            last_print = t

        elapsed = time.time() - step_start
        if elapsed < 0.033:  #fixed timestep to avoid CPU overrun and have a stable simulation
            time.sleep(0.033 - elapsed)

#Results
if distances:
    print("\nResults:")
    print(f"Initial distance: {distances[0]:.4f} m")
    print(f"Final distance:   {distances[-1]:.4f} m")

    if captured:
        print("SUCCESS — Reach achieved and stably held.")

#Visualisations

# Distance to target vs time
plt.figure()
plt.plot(times, distances)
plt.axhline(CAPTURE_RADIUS, linestyle='--')
plt.xlabel("Time (s)")
plt.ylabel("Distance to Target (m)")
plt.title("Distance to Target vs Time")
plt.grid(True)
plt.show()

# Fingertip trajectory (X–Z plane)
# plt.figure()
# plt.plot(traj_x, traj_z, label="Fingertip Path")
# plt.scatter(
#     target_pos[0], target_pos[2],
#     marker='o', label="Target"
# )
# plt.xlabel("X position (m)")
# plt.ylabel("Z position (m)")
# plt.title("Fingertip Trajectory")
# plt.legend()
# plt.axis("equal")
# plt.grid(True)
# plt.show()

# Convert to arrays
xs = np.array(traj_x)
zs = np.array(traj_z)

tx = target_pos[0]
tz = target_pos[2]

plt.figure(figsize=(6, 6))

# Fingertip trajectory
plt.plot(xs, zs, '-b', linewidth=2, label='Fingertip trajectory')

# Start & end
plt.scatter(xs[0], zs[0], c='green', s=80, label='Start')
plt.scatter(xs[-1], zs[-1], c='purple', s=80, label='End')

# Target
plt.scatter(tx, tz, c='red', s=120, marker='*', label='Target')

# Capture radius
theta = np.linspace(0, 2*np.pi, 200)
plt.plot(
    tx + CAPTURE_RADIUS * np.cos(theta),
    tz + CAPTURE_RADIUS * np.sin(theta),
    'r--',
    alpha=0.6,
    label='Capture radius'
)

plt.xlabel('X position (m)')
plt.ylabel('Z position (m)')
plt.title('Fingertip Trajectory in Task Space')
plt.axis('equal')
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()