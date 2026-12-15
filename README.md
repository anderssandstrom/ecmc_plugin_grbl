# ecmc_plugin_grbl

Experimental CNC G-code plugin for [ECMC](https://github.com/anderssandstrom/ecmc), based on Grbl 1.1h. It generates external trajectory setpoints for up to three axes (X/Y/Z) and optionally controls a spindle. Intended primarily for development and regression testing, not production CNC control.

## Features and limitations

- Historically tested: G0/G1 linear moves, G2/G3 arcs, G4 dwell, M3/M4/M5 and spindle speed (S).
- ECMC owns axis enabling, homing, limits and interlocks. GRBL homing, soft limits, probing and coolant control are not supported by this integration.
- Other upstream Grbl commands are not necessarily supported or validated. See [upstream documentation](README_grbl.md).
- Use isolated simulated axes for new tests. Do not change programs while execution is active. Restart the IOC after a fatal plugin fault; runtime unloading is not validated.

## Configuration

Build against the same ECMC version used by the IOC. The optional plugin build in [ecmc_podman](https://github.com/anderssandstrom/ecmc_podman/tree/feature/plugin-integration-tests) supports this plugin with `BUILD_ECMC_PLUGINS=1`.

Configure axes and their external trajectory synchronization before loading the plugin. Example (adjust the module version, library location and axis IDs for your installation):

```iocsh
require ecmc_plugin_grbl 0.0.0_test
epicsEnvSet("GRBL_CONFIG","DBG_PRINT=0;X_AXIS=1;Y_AXIS=2;AUTO_ENABLE=0;AUTO_START=0;")
${SCRIPTEXEC} ${ecmc_plugin_grbl_DIR}startup.cmd "PLUGIN_ID=0"
```

The plugin startup script loads the library and native enable database. Do not load the database a second time.

| Option | Default | Description |
|---|---:|---|
| X_AXIS, Y_AXIS, Z_AXIS | -1 | ECMC axis ID; -1 disables the mapping |
| SPINDLE_AXIS | -1 | Optional spindle axis ID |
| DBG_PRINT | 0 | Debug output |
| ENABLE | 1 | Runtime plugin processing enable |
| AUTO_ENABLE | 0 | Enable mapped axes before execution |
| AUTO_START | 0 | Execute automatically at startup |

At least one axis mapping is required. Enable and reference the axes before commanding motion; use appropriate ECMC limits and GRBL settings.

### GRBL settings

Apply before `iocInit()`:

```iocsh
ecmcGrblLoadConfigFile("./cfg/grbl.cfg",0)
ecmcGrblAddConfig("$100=1000")
```

Supported settings include $11 junction deviation (mm), $12 arc tolerance (mm), $30/$31 spindle speed limits (RPM), $100–$102 resolution (steps/mm), $110–$112 maximum rate (mm/min), and $120–$122 acceleration (mm/s²). See [settings reference](doc/markdown/settings.md).

### G-code

```iocsh
ecmcGrblLoadGCodeFile("./plc/gcode.nc",0)
ecmcGrblAddCommand("G1X20Y20F360")
```

The second file-loading argument is 0 to replace the buffer, 1 to append. Keep individual commands within the serial buffer capacity.

## PLC interface

| Function | Description |
|---|---|
| grbl_set_execute(exe) | Start execution on rising edge |
| grbl_mc_halt(halt) | Feed hold on rising edge |
| grbl_mc_resume(resume) | Resume on rising edge |
| grbl_get_busy() | Overall motion/parser busy |
| grbl_get_parser_busy() | Parser busy |
| grbl_get_code_row_num() | Current command buffer index |
| grbl_get_error() | Plugin error code |
| grbl_reset_error() | Clear ordinary plugin error |
| grbl_get_all_enabled() | All mapped axes enabled |
| grbl_set_all_enable(enable) | Request enable/disable of mapped axes |

## Real-time execution

Parsing and command streaming use worker threads. The ECMC RT callback advances the GRBL step simulation and publishes axis setpoints. Fractional ECMC periods are preserved. The RT step loop has a ceiling of 1024 iterations per cycle; invalid timing or exceeding the ceiling latches a fatal error, requests motion stop and requires an IOC restart. This is a work-count bound, not a measured execution-time guarantee. Shared GRBL state and worker shutdown still have limitations.

## Tests and examples

Standalone regression tests require only a C++17 compiler:

```sh
g++ -std=c++17 -O2 -Wall -Wextra -Werror tests/rt_budget.cpp -o /tmp/grbl-rt-budget
/tmp/grbl-rt-budget
```

[GitHub Actions](https://github.com/anderssandstrom/ecmc_plugin_grbl/actions) runs these tests. They cover fractional periods, idle behavior, timing accumulation, invalid step intervals and the iteration ceiling; they do not validate full IOC motion or RT latency.

Historical hardware examples (older ECMC configuration syntax; adapt before use): [XY](iocsh/test_xy.script), [XY/spindle](iocsh/test_xyspindle.script), [PLC](iocsh/plc/grbl.plc), [G-code](iocsh/plc/gcode.nc), [settings](iocsh/cfg/grbl.cfg).

Historical motion plots: [overview](doc/ecmc/example.png), [detail 1](doc/ecmc/example_zoom_1.png), [detail 2](doc/ecmc/example_zoom_2.png).

### Runtime processing enable
`ENABLE=0` starts GRBL inactive (default `1`). `grbl_set_enable(1)` activates processing; `grbl_set_enable(0)` requires an idle program and all mapped axes disabled, otherwise returns the busy warning. `grbl_get_enable()` returns the actual state. The native PVs are `${ECMC_PREFIX}Plugin-GRBL0-Enable` and `${ECMC_PREFIX}Plugin-GRBL0-Enable-RB`. This is separate from axis enable. Inactive RT callbacks return immediately; startup configuration still runs.
