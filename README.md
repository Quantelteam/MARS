# Rover simulator

Browser simulator of a six-wheeled rocker-bogie rover (Rapier physics + Three.js).
School research project, section "Astronomy".

- Planets: Earth, Mars, Moon (gravity, sky, dust)
- Soils: tile, carpet, grass, sand, Martian regolith, "Troy" trap, lunar regolith, etc.
- Visible wheel slip, sinkage, ruts, per-wheel load panel, auto-series lab (max slope angle)

Open `rover_simulator.html` in a browser (needs internet for CDN scripts).
Sources: `core.js` (physics), `page.html` (UI template), `build.py` (assembles the page).

This is a model, not an experiment. Soil parameters are approximations from published
MER / Viking / lunar data and must not be presented as measurements.
