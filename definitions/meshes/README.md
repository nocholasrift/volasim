# Meshes

`propeller_cw.obj` and `propeller_ccw.obj` come from
[rotors_simulator](https://github.com/ethz-asl/rotors_simulator)
(`rotors_description/meshes/propeller_cw.dae` and `propeller_ccw.dae`), by the
Autonomous Systems Lab, ETH Zurich, under the Apache License 2.0
([`LICENSE-rotors_simulator.txt`](LICENSE-rotors_simulator.txt)). They were
converted from COLLADA to OBJ with the geometry unchanged: unit radius, spin
axis +z. A vehicle scales them to its rotor radius in its `<propellers>` block.
