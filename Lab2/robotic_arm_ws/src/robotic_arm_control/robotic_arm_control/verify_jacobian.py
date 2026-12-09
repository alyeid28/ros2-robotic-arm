import math


def forward_kinematics(q):

    q1, q2, q3, q4 = q

    L2 = 0.15
    L3 = 0.09
    L4 = 0.06

    q23 = q2 + q3
    q234 = q23 + q4

    rho = (
        L2 * math.cos(q2)
        + L3 * math.cos(q23)
        + L4 * math.cos(q234)
    )

    x = math.cos(q1) * rho
    y = math.sin(q1) * rho

    z = (
        0.20
        - L2 * math.sin(q2)
        - L3 * math.sin(q23)
        - L4 * math.sin(q234)
    )

    return [x, y, z]


def analytical_jacobian(q):

    q1, q2, q3, q4 = q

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

    return [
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


def numerical_jacobian(q):

    epsilon = 1e-6

    J = [[0.0 for _ in range(4)] for _ in range(3)]

    for i in range(4):

        q_modified = q.copy()
        q_modified[i] += epsilon

        original = forward_kinematics(q)
        modified = forward_kinematics(q_modified)

        for j in range(3):

            J[j][i] = (
                modified[j] - original[j]
            ) / epsilon

    return J


print("\n===== PHYSICAL TIP JACOBIAN VERIFICATION =====")

q_deg = [
    float(input("Joint 1 angle (degrees): ")),
    float(input("Joint 2 angle (degrees): ")),
    float(input("Joint 3 angle (degrees): ")),
    float(input("Joint 4 angle (degrees): "))
]

q = [math.radians(angle) for angle in q_deg]

J_analytical = analytical_jacobian(q)
J_numerical = numerical_jacobian(q)

print("\nANALYTICAL JACOBIAN:")

for row in J_analytical:
    print("  ".join(f"{v: .7f}" for v in row))

print("\nNUMERICAL JACOBIAN:")

for row in J_numerical:
    print("  ".join(f"{v: .7f}" for v in row))

print("\nABSOLUTE ERRORS:")

max_error = 0.0

for i in range(3):

    errors = []

    for j in range(4):

        error = abs(
            J_analytical[i][j] - J_numerical[i][j]
        )

        errors.append(error)
        max_error = max(max_error, error)

    print("  ".join(f"{v:.10f}" for v in errors))

print(f"\nMaximum error: {max_error:.10f}")

if max_error < 1e-5:
    print("\nRESULT: JACOBIAN VERIFIED SUCCESSFULLY!")
else:
    print("\nRESULT: CHECK THE JACOBIAN EQUATIONS!")

print("\n==============================================")
