# Behaviour state machine

The behaviour state machine is modelled in Stateflow
(`maneuver_planner_sm.slx`, chart `Behaviour States`) and turned into C++
with [StateSmith](https://github.com/StateSmith/StateSmith). Simulink Coder is
no longer used.

Files in this folder are generated; do not edit them by hand:

| File | Content |
|---|---|
| `maneuver_planner_sm.puml` | the chart as PlantUML (input for StateSmith) |
| `maneuver_planner_sm.cpp` / `.hpp` | generated C++ class `maneuver_planner_sm` |
| `maneuver_planner_sm.sim.html` | StateSmith simulator, open in a browser |

## Regenerate after changing the model

`generate_statesmith.m` (in the package folder) does both steps: it runs
`sf2puml.m` (Stateflow → PlantUML) and then StateSmith (PlantUML → C++), and
writes the files above into this folder.

### Requirements

- MATLAB with Stateflow, R2025b or newer (the model is saved with R2025b).
- `ss.cli` (StateSmith), either on the `PATH` or at `/usr/local/bin/ss.cli`.
  Installation: <https://github.com/StateSmith/StateSmith/wiki/ss.cli>

### From a terminal

Change into the package folder (the one containing `generate_statesmith.m`)
and start MATLAB without its user interface:

```bash
cd <colcon_ws>/src/maneuver_planner
matlab -batch generate_statesmith
```

This takes about a minute and ends with:

```
Fertig. Erzeugt in .../statesmith:
  maneuver_planner_sm.puml
  maneuver_planner_sm.cpp
  maneuver_planner_sm.hpp
  maneuver_planner_sm.sim.html
```

### From the MATLAB user interface

Make the package folder the current folder, then run the script in the
Command Window:

```matlab
cd <colcon_ws>/src/maneuver_planner
generate_statesmith
```

`generate_statesmith.m` and `sf2puml.m` must be in the current folder (or on
the MATLAB path), otherwise MATLAB does not find them.

### Other model, chart or output name

Without arguments the script uses `maneuver_planner_sm.slx` and the chart
`Behaviour States`. Optional arguments:

```matlab
generate_statesmith('model.slx', 'Chart name')              % other model/chart
generate_statesmith('model.slx', 'Chart name', 'name')      % -> name.puml/.cpp/.hpp
generate_statesmith('model.slx', 'Chart name', '', 'folder') % other output folder
```

The output name is also the name of the generated C++ class. If it changes,
update `CMakeLists.txt` and `include/maneuver_planner/maneuver_logic.hpp`.

### Afterwards

1. Rebuild the package:

   ```bash
   cd <colcon_ws>
   colcon build --packages-select maneuver_planner
   ```

2. Check the behaviour, e.g. by opening `maneuver_planner_sm.sim.html` in a
   browser and clicking through the state machine.
3. Commit the model together with all generated files.

### Notes

- Large diffs with only renamed junctions (e.g. `J271` → `J1894`) come from
  running the script in a MATLAB session in which other models were loaded
  before. This changes names only, not behaviour. `matlab -batch` always starts
  a fresh session and gives stable names.
- Stateflow state actions without a keyword (`en:`, `du:`) run on entry *and*
  in every cycle. `sf2puml.m` therefore writes them as both `enter /` and
  `do /` in the `.puml`; do not remove the `do /` part.

## How the nodes use it

The nodes do not use the generated class directly but
`include/maneuver_planner/maneuver_logic.hpp`, which

- calls `start()` on the first cycle and `dispatchEvent(EventId::DO)` afterwards,
- sets `in_time_s` from the cycle count (default 0.1 s per cycle, used for the
  10 s driver alert),
- limits `out_max_speed` to the travel speed (in Simulink this was the
  "Check Max Speed" block outside the chart).

If chart inputs or outputs are added or renamed, update the mapping in
`maneuver_logic.hpp`.
