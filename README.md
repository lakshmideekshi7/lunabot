# Lunabot – Updated Simulation

## Run
1. Install Python 3.10+.
2. Install Pygame: `python -m pip install pygame`
3. Run: `python main.py`

Tkinter is used for the Save As report dialog and is included with most standard Python installations.

## Controls
- **T** – Enter a target using grid coordinates in `x,y` format (example: `18,7`).
- **Enter** – Confirm the coordinates.
- **Esc** – Cancel coordinate entry.
- **Space** – Start moving toward the current target; while moving, Space pauses the robot.
- **E** – Export the simulation report as a CSV file.
- **R** – Reset the simulation.
- **Close window** – If targets have been entered, the report Save As dialog opens before exiting.

Coordinates are zero-based: x ranges from 0 to 24 (columns), and y ranges from 0 to 11 (rows). Targets can be in cells that are still unknown on the robot's occupancy map, provided the underlying simulated cell is traversable. The robot plans through unknown cells, scans while moving, and stops at the target. It remains stopped until another target is entered.

The CSV report contains mission status, robot positions, distance, elapsed time, map coverage, observed soil distribution, detected terrain features, and the target history.
