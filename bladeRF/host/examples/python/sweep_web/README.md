# sweep_web — real-time spectrum sweep viewer

A minimal example of the libbladeRF sweep API (`bladerf_sweep_plan()` /
`bladerf_sweep_run()`) driven from Python through the cffi bindings in
`host/libraries/libbladeRF_bindings/python`, with a browser front end
(plain HTML + canvas, no JavaScript dependencies).

Requirements: bladeRF 2.0 micro with the `sweep` FPGA revision loaded,
libbladeRF from this tree, Python 3 with `cffi` and `numpy`.

```
cd host/libraries/libbladeRF_bindings/python     # or install the package
PYTHONPATH=. python3 ../../../examples/python/sweep_web/sweep_web.py \
    --serial d8a5 --gain 50 --port 8080
```

Open `http://localhost:8080/`. The right-hand panel changes the sweep range,
per-step usable bandwidth, dwell, settle time, RX gain, channel (RX1, RX2,
or both) and the LO-bin handling; "套用" re-plans the sweep. Display options
select AVG / MAX / max-hold traces and the vertical scale. Entering the
measured full-scale input level P_fs(gain) in the "dBm 位移" field converts
the dBFS/bin axis to dBm/bin (see the sweep API guide for the calibration).

Inside the project Docker container the port must be published:

```
RUN_PORTS=8080:8080 ./run.sh "cd /workspace/bladeRF/host/libraries/libbladeRF_bindings/python && \
    PYTHONPATH=. python3 ../../../examples/python/sweep_web/sweep_web.py --gain 50"
```

HTTP API (JSON): `GET /api/status`, `GET /api/spectrum?points=N`
(max-hold decimated to N points per trace), `POST /api/config`,
`POST /api/pause`, `POST /api/reset_hold`.
