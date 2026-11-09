# Project development rules

Read README.md and docs/STATUS.md before changing simulation behaviour.
Keep one class per header/source pair and physics independent of Blender/Polyscope.
Scenes are authored in C++ (`fft_app`); Blender is only the (RTX) renderer.
Scene/animation JSON and the C API are shared contracts; document changes in
docs/INTERFACES.md.
Never silently substitute fake fluid/deformable behaviour for an unimplemented solver.
Run `bash scripts/build.sh` (build + CTest); for animation format changes also check
`scripts/blender_import.py` in Blender.
Keep it simple: no extra layers or dependencies unless the feature needs them.
