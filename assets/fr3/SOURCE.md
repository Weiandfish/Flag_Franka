# FR3 visual model

Copyright 2023 Franka Robotics GmbH. See the accompanying original LICENSE and NOTICE.

The eight indexed binary PLY files were converted from the upstream FR3 visual COLLADA meshes. The conversion bakes per-piece node transforms into link-local vertices, preserves normals, and converts diffuse material colors to vertex colors. The kinematic origins in the viewer follow the same revision. The model depicts the bare FR3 arm; an installed tool can have a different shape.

[Original source at revision 7aeeddc](https://github.com/frankarobotics/franka_description/tree/7aeeddc449edf8d62b594f9e36a81da53e7796f9/meshes/robots/fr3/visual) · [Kinematic parameters](https://github.com/frankarobotics/franka_description/blob/7aeeddc449edf8d62b594f9e36a81da53e7796f9/robots/fr3/kinematics.yaml)

To reproduce, run `python3 tools/convert_fr3.py /path/to/franka_description/meshes/robots/fr3/visual assets/fr3` from this repository.
