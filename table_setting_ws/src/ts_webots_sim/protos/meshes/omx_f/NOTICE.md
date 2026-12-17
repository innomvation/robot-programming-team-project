These STL meshes are copied unchanged from ROBOTIS `open_manipulator`
(`open_manipulator_description/meshes/omx_f/`, branch `jazzy`),
licensed under the Apache License 2.0: https://github.com/ROBOTIS-GIT/open_manipulator/blob/main/LICENSE

`follower_06_pan_base.stl` and `follower_06_pan_camera_head.stl` are derived from `follower_06_pan_Revised.stl`
(split at z = 19 mm by `scripts/split_wrist_bracket_mesh.py`, triangles unchanged) so that the wrist camera bracket
can be lengthened in `protos/OmxFArm.proto` (field `cameraBracketExtension`).
