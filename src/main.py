## Main.py

"""Read a forward goal distance and start TurtleBot navigation."""

import math

from robot_controller import RobotController


def ask_for_goal_distance() -> float:
    """Prompt until the user enters a finite, non-negative distance."""
    while True:
        try:
            goal_distance = float(input("Goal distance in meters: "))
        except ValueError:
            print("Enter one valid number.")
            continue

        if math.isfinite(goal_distance) and goal_distance >= 0.0:
            return goal_distance
        print("Distance must be finite and non-negative.")


def ask_for_victory_melody() -> str:
    """Prompt for the victory melody choice."""
    while True:
        melody = input("Victory melody (ff for Final Fantasy, or custom): ").strip().lower()
        if melody in ("ff", "custom"):
            return melody
        print("Enter 'ff' for Final Fantasy or 'custom' for the custom melody.")


def main(args=None) -> None:
    goal_distance = ask_for_goal_distance()
    victory_melody = ask_for_victory_melody()
    RobotController.run(goal_distance, victory_melody=victory_melody, args=args)


if __name__ == '__main__':
    main()