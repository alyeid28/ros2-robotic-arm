import math


def calculate_jacobian(q1_deg, q2_deg, q3_deg, q4_deg):

    q1 = math.radians(q1_deg)
    q2 = math.radians(q2_deg)
    q3 = math.radians(q3_deg)
    q4 = math.radians(q4_deg)

    L2 = 0.15
    L3 = 0.09
    L4 = 0.06

    q23 = q2 + q3
    q234 = q23 + q4

    c1 = math.cos(q1)
    s1 = math.sin(q1)

    c2 = math.cos(q2)
    s2 = math.sin(q2)

    c23 = math.cos(q23)
    s23 = math.sin(q23)

    c234 = math.cos(q234)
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

    J = [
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
    ]

    return J


def calculate_velocity(J, joint_velocities):

    return [
        sum(
            J[row][col] * joint_velocities[col]
            for col in range(4)
        )
        for row in range(3)
    ]


print("\n===== 4-DOF ROBOT JACOBIAN =====")

q1 = float(input("Joint 1 angle (degrees): "))
q2 = float(input("Joint 2 angle (degrees): "))
q3 = float(input("Joint 3 angle (degrees): "))
q4 = float(input("Joint 4 angle (degrees): "))

J = calculate_jacobian(q1, q2, q3, q4)

print("\n===== POSITION JACOBIAN (3x4) =====")

for row in J:
    print("  ".join(f"{value: .5f}" for value in row))

print("\n===== JOINT VELOCITIES =====")

joint_velocities = [
    float(input(f"Joint {i} velocity (rad/s): "))
    for i in range(1, 5)
]

velocity = calculate_velocity(J, joint_velocities)

print("\n===== PHYSICAL TIP LINEAR VELOCITY =====")
print(f"X velocity: {velocity[0]:.5f} m/s")
print(f"Y velocity: {velocity[1]:.5f} m/s")
print(f"Z velocity: {velocity[2]:.5f} m/s")

print("\n========================================")
