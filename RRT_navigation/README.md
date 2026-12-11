# Swiss Dwellings RRT Quadrotor Navigation Simulation

Autonomous navigation simulation for a **Crazyflie 2.1** quadrotor inside residential floor plans from the **Swiss Dwellings** dataset (Zenodo `7788422`), combining door-guided **RRT** path planning with geometric tracking control on $SE(3)$.

## Key Features
* **Dynamic Swiss Dwellings Parsing:** Reads `POLYGON` geometries from CSV files and classifies entities by `entity_type` and `entity_subtype`:
  * **Areas & Rooms (`area` / rooms):** Interior habitable spaces of the apartment.
  * **Separators & Obstacles (`separator` / windows / structural elements):** Blocked regions avoided during planning and flight.
  * **Doors & Open Passages (`door` / `opening`):** Treated as open pass-through spaces (`Doors (Open Passages)`), with guided sampling toward door centroids to facilitate inter-room traversal.
* **RRT Path Planning & Start/Goal Sampling:** Samples collision-free `Start` and `Goal` positions inside interior apartment polygons and builds a collision-free path through open passages.
* **Quadrotor Dynamics & Geometric Control on $SE(3)$:** Simulates Crazyflie 2.1 rigid-body dynamics (`m = 0.027 kg`) tracked by a nonlinear geometric controller with smooth quintic polynomial trajectory segments.
* **Automated Plots & Reporting:** Generates a 4-panel summary plot (`<apartment_id>_result.png`) for each apartment containing:
  1. Floor plan layout, `RRT Path`, `Actual Trajectory`, `RRT Tree`, `Start`, and `Goal`.
  2. Position tracking over time (`Position Tracking Over Time`).
  3. Position tracking error (`Position Tracking Error`).
  4. Total control thrust over time (`Control Thrust Over Time`) compared against hover thrust ($mg$).
  * Outputs a text summary report (`simulation_report.txt`) and automatically clears the output directory before each run.

## Requirements
* Python 3.8+
* `numpy`
* `matplotlib`

## Usage
Example command to run the simulation on a dataset CSV file (e.g., `sample_5.csv`):

```bash
/home/ruti/crazyflie_ws/venv/bin/python /home/ruti/crazyflie_ws/RRT_navigation_ruti/RRT_navigation \
  --dataset /home/ruti/crazyflie_ws/sample_5.csv \
  --max-apartments 5 \
  --out-dir /home/ruti/crazyflie_ws/results_5_apts
