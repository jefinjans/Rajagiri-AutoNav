# Rajagiri-AutoNav

Rajagiri-AutoNav is a CARLA driving simulator for a recreation of the Rajagiri School of Engineering & Technology campus. It builds the road network from an OpenDRIVE map and adds campus buildings, landscaping, road markings, and a bus bay.

Start at the main gate and explore with keyboard controls, or switch to the scripted autonomous mission. The mission drives to the bus bay, stops there, and returns to the main gate via the Auditorium loop. It can yield to simulated road users at crossings.

## Run on Windows

1. Install 64-bit Python 3.12 with the Python launcher (`py.exe`).
2. Extract the Windows build of CARLA 0.9.16 so that `CarlaUE4.exe` is at `C:\AVT\CarlaUE4.exe`. The launcher also expects the bundled Python 3.12 wheel in `PythonAPI\carla\dist` and `manual_control.py` in `PythonAPI\examples`. If you install CARLA elsewhere, change `$carlaRoot` in `Launch-Rajagiri.ps1` to match. [CARLA 0.9.16 downloads](https://github.com/carla-simulator/carla/releases/tag/0.9.16)
3. Clone the repository and open it in PowerShell.

   ```powershell
   git clone https://github.com/jefinjans/Rajagiri-AutoNav.git
   cd Rajagiri-AutoNav
   ```

4. Generate the custom scenery once per CARLA installation, using the loose stock asset files under `CarlaUE4\Content\Carla\Static\Building`. If you changed the CARLA installation path, use the same path here. Run this step before starting CARLA.

   ```powershell
   $carlaRoot = 'C:\AVT'
   $content = Join-Path $carlaRoot 'CarlaUE4\Content'
   py -3.12 -m venv .venv
   .\.venv\Scripts\python.exe -m pip install 'numpy<2'
   .\.venv\Scripts\python.exe .\prepare_tile_material.py $content
   .\.venv\Scripts\python.exe .\prepare_campus_surfaces.py $content
   ```

5. Start the simulator from the repository root.

   ```powershell
   .\Launch-Rajagiri.ps1
   ```

   The launcher installs the remaining Python dependencies, starts or reuses CARLA on port `2000`, and opens the driving window using `rajagiri_campus_wide.xodr`.

### Controls

| Key | Action |
| --- | --- |
| `W` / `↑`, `S` / `↓` | Accelerate and brake |
| `A` / `←`, `D` / `→` | Steer |
| `Q`, `Space` | Toggle reverse and apply the handbrake |
| `Tab` | Change camera position |
| `F6` or the mode button | Switch between manual driving and the autonomous mission |
| `Esc` | Exit the driving window |

If the HUD asks you to align with the mission route, steer back onto the road in the direction of travel and press `F6` again.

## Screenshots

### Campus overview

![Overhead view of the simulated campus roads and buildings](rajagiri_updated_overhead.png)

### Main gate

![Approach to the Rajagiri campus entrance gate](rajagiri_main_gate.png)

### Bus bay

![Three parked buses at the landscaped campus bus bay](rajagiri_finished_bus_bay.png)
