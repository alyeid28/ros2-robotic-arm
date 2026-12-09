import math
import numpy as np


def calculate_jacobian(q1, q2, q3, q4):

    L2 = 0.15
    L3 = 0.09
    L4 = 0.06

    q23 = q2 + q3
    q234 = q23 + q4

    c1 = math.cos(q1)
    s1 = math.sin(q1)

    c2 = math.cos(q2)
    c23 = math.cos(q23)
    c234 = math.cos(q234)

    s2 = math.sin(q2)
    s23 = math.sin(q23)
    s234 = math.sin(q234)

    rho = (
        L2 * c2
        + L3 * c23
        + L4 * c234
    )

    A = (
        L2 * s2
        + L3 * s23
        + L4 * s234
    )

    J = np.array([
        [
            -s1 * rho,
            -c1 * A,
            -c1 * (L3 * s23 + L4 * s234),
            -c1 * L4 * s234
        ],
        [
            c1 * rho,
            -s1 * A,
            -s1 * (L3 * s23 + L4 * s234),
            -s1 * L4 * s234
        ],
        [
            0.0,
            -rho,
            -(L3 * c23 + L4 * c234),
            -L4 * c234
        ]
    ])

    return J


print("\n===== INVERSE DIFFERENTIAL KINEMATICS =====")

print("\nEnter current joint angles (degrees):")

q1 = math.radians(float(input("Joint 1: ")))
q2 = math.radians(float(input("Joint 2: ")))
q3 = math.radians(float(input("Joint 3: ")))
q4 = math.radians(float(input("Joint 4: ")))

print("\nEnter desired physical tip velocity (m/s):")

vx = float(input("X velocity: "))
vy = float(input("Y velocity: "))
vz = float(input("Z velocity: "))

J = calculate_jacobian(q1, q2, q3, q4)

V = np.array([vx, vy, vz])

# Calculate pseudoinverse
J_pinv = np.linalg.pinv(J)

# Calculate required joint velocities
q_dot = J_pinv @ V

print("\n===== JACOBIAN =====")
print(J)

print("\n===== PSEUDOINVERSE =====")
print(J_pinv)

print("\n===== REQUIRED JOINT VELOCITIES =====")

for i, velocity in enumerate(q_dot, 1):
    print(f"Joint {i}: {velocity:.5f} rad/s")

# Verify achieved Cartesian velocity
achieved_velocity = J @ q_dot

print("\n===== VERIFIED PHYSICAL TIP VELOCITY =====")

print(f"X: {achieved_velocity[0]:.5f} m/s")
print(f"Y: {achieved_velocity[1]:.5f} m/s")
print(f"Z: {achieved_velocity[2]:.5f} m/s")

print("\n========================================")
