"""The UNICORN car (real car SRX_R_1) for Isaac Lab 3.0.

- :mod:`UNICORN_5`: SRC_dw double-wishbone chassis with the sensor visuals (Mid-360, camera, NUC), the default car.
- :mod:`UNICORN_light`: SRC_simple slider chassis (11 bodies), same sensor mounts, for throughput.

The USDs are in the asset archive (``<assets>/car/``, ``racing-sim fetch-assets``); these modules hold the geometry
constants, sensor mounts, actuator settings and the sensor factories. Import a module only after Kit has started if you
call its ``make_*`` functions (they import Isaac Lab lazily).
"""
