import math


def forward_kinematics(q1_deg, q2_deg, q3_deg, q4_deg):

    # Convert degrees to radians
    q1 = math.radians(q1_deg)
    q2 = math.radians(q2_deg)
    q3 = math.radians(q3_deg)
    q4 = math.radians(q4_deg)

    # Robot dimensions (meters)
    base_height = 0.08
    link1_height = 0.12
    L2 = 0.15
    L3 = 0.09
    L4 = 0.06

    # Combined joint angles
    q23 = q2 + q3
    q234 = q2 + q3 + q4

    # Radial distance to the physical end-effector tip
    radial_distance = (
        L2 * math.cos(q2)
        + L3 * math.cos(q23)
        + L4 * math.cos(q234)
    )

    # Physical end-effector tip position
    x = math.cos(q1) * radial_distance
    y = math.sin(q1) * radial_distance

    z = (
        base_height
        + link1_height
        - L2 * math.sin(q2)
        - L3 * math.sin(q23)
        - L4 * math.sin(q234)
    )

    # End-effector orientation
    yaw = q1
    pitch = q234

    return x, y, z, yaw, pitch


def main():

    print("\n===== 4-DOF ROBOT FORWARD KINEMATICS =====")

    q1 = float(input("Enter Joint 1 angle (degrees): "))
    q2 = float(input("Enter Joint 2 angle (degrees): "))
    q3 = float(input("Enter Joint 3 angle (degrees): "))
    q4 = float(input("Enter Joint 4 angle (degrees): "))

    x, y, z, yaw, pitch = forward_kinematics(q1, q2, q3, q4)

    print("\n===== PHYSICAL END-EFFECTOR TIP =====")

    print(f"X: {x:.4f} m")
    print(f"Y: {y:.4f} m")
    print(f"Z: {z:.4f} m")

    print(f"\nYaw:   {math.degrees(yaw):.2f} degrees")
    print(f"Pitch: {math.degrees(pitch):.2f} degrees")

    print("\n==========================================")


if __name__ == "__main__":
    main()
