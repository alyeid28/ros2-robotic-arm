import math


JOINT_LIMITS = [
    (-3.14, 3.14),
    (-1.57, 1.57),
    (-2.20, 2.20),
    (-2.00, 2.00)
]


def inverse_kinematics(x, y, z):

    # Robot dimensions (meters)
    L2 = 0.15
    L3 = 0.09
    L4 = 0.06

    shoulder_height = 0.20

    # Keep wrist angle at zero
    q4 = 0.0

    # Combined distal length
    L_distal = L3 + L4

    # Joint 1
    q1 = math.atan2(y, x)

    # Planar coordinates
    r = math.sqrt(x**2 + y**2)
    h = shoulder_height - z

    # Calculate cos(q3)
    D = (
        r**2 + h**2 - L2**2 - L_distal**2
    ) / (2 * L2 * L_distal)

    # Allow small floating-point errors
    tolerance = 1e-9

    if D < -1.0 - tolerance or D > 1.0 + tolerance:
        return []

    # Clamp numerical rounding errors
    D = max(-1.0, min(1.0, D))

    solutions = []

    # Both elbow configurations
    for q3 in [math.acos(D), -math.acos(D)]:

        q2 = (
            math.atan2(h, r)
            - math.atan2(
                L_distal * math.sin(q3),
                L2 + L_distal * math.cos(q3)
            )
        )

        solutions.append({
            "q1": q1,
            "q2": q2,
            "q3": q3,
            "q4": q4
        })

    return solutions


def check_joint_limits(solution):

    angles = [
        solution["q1"],
        solution["q2"],
        solution["q3"],
        solution["q4"]
    ]

    return all(
        lower <= angle <= upper
        for angle, (lower, upper)
        in zip(angles, JOINT_LIMITS)
    )


def main():

    print("\n===== ROBOT INVERSE KINEMATICS =====")
    print("Physical end-effector tip position")
    print("Joint 4 fixed at 0 degrees.")

    x = float(input("\nDesired X (meters): "))
    y = float(input("Desired Y (meters): "))
    z = float(input("Desired Z (meters): "))

    solutions = inverse_kinematics(x, y, z)

    if not solutions:
        print("\nTarget position is unreachable!")
        return

    for index, solution in enumerate(solutions, 1):

        angles = [
            solution["q1"],
            solution["q2"],
            solution["q3"],
            solution["q4"]
        ]

        print(f"\n===== SOLUTION {index} =====")

        for i, angle in enumerate(angles):
            print(
                f"Joint {i + 1}: "
                f"{math.degrees(angle):.2f} degrees"
            )

        valid = check_joint_limits(solution)

        print("Joint limits:", "VALID" if valid else "OUTSIDE LIMITS")

    print("\n========================================")


if __name__ == "__main__":
    main()
