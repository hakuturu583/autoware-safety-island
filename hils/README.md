# The Safety Island in hilspy

The real `controller_node.cpp`, MPC, PID, `Node` and `Timer` run as an ECU of
[hilspy](https://github.com/autowarefoundation/hilspy) (software in the loop).
Only the DDS entities (`shadow/common/dds/dds.hpp`) and the clocks are replaced.
Beside it runs a state chart, built into an FMU, as the reference; hilspy's
fuzzer looks for inputs with which the two differ.

| System | Configuration | Reference |
|---|---|---|
| `vp.json` | `VP_CONTROL` | `vp.chart.json`: the supervisor as `vp_si_control_contract.rst` and `topics.rst` describe it |
| `trajectory.json` | `SI_CONTROL` + Autoware | `trajectory.chart.json`: what must never be seen (`Never`), not what the MPC computes |
| `reference.json` | `SI_CONTROL` + VisionPilot | `reference.chart.json`: the same |

`*-san.json` run the build with AddressSanitizer and UndefinedBehaviorSanitizer.
`generate.py` writes the charts, systems and `safety_island.dbc`: edit it, not them.

```sh
# needs Eigen3, CycloneDDS (the cyclonedds submodule, installed to $CDDS) and hilspy
export PATH=$CDDS/bin:$PATH LD_LIBRARY_PATH=$CDDS/lib
H=$(python -c "import hilspy, pathlib; print(pathlib.Path(hilspy.__file__).parent / 'include')")
cmake -S . -B build     -DHILSPY_INCLUDE=$H -DCMAKE_PREFIX_PATH=$CDDS && cmake --build build -j
cmake -S . -B build-san -DHILSPY_INCLUDE=$H -DCMAKE_PREFIX_PATH=$CDDS -DSANITIZE=ON && cmake --build build-san -j
python -m hilspy.fuzz vp-san.json --seconds 60 --length 15 --thorough
```

## Findings

These are fixed on this branch. The tests in `actuation_module/test/controller`
fail without the fixes. `findings/N_*.SYSTEM.json` has the inputs; run with
`python -m hilspy.fuzz SYSTEM.json --replay FILE`, it fails where the finding is
there. The reference chart describes the controller with the fixes.

1. Two consecutive trajectory points at the same place end the process: the
   spline of `resampleMPCTrajectoryByDistance` calls `std::exit(1)`. No
   `SI_STOP` is published.
2. `SI_CONTROL`: while the steering report is NaN the MPC fails in every cycle,
   and the SI goes on publishing `NORMAL` with the last steering. No fault.
3. One NaN acceleration or odometry sample stays in the PID's filters: each
   later re-enable latches again although all inputs are right. By hand
   (no chart for it; `SI_SIL_LOG=log` has each output):
   `python replay.py trajectory.json build 0:Odometry.Speed=5 1:Acceleration.Bad=1 1.05:Acceleration.Bad=0 4:Odometry.Speed=0 10:Reenable.Press=1 10.1:Reenable.Press=0 12`
4. A NaN steering report before the first approved command goes into the
   payload of `HOLD` and `SI_STOP`.
5. A re-enable request survives a later fault with the same reason as the
   latched one, so the SI gives `NORMAL` while the source is still at fault.
6. With two stale sources, the request is dropped when the first one recovers,
   although all are fresh within `reenable_window_s`.
