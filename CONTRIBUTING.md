# Project development rules

Read README.md and docs/STATUS.md before changing simulation behaviour.
Keep one class per header/source pair and physics independent of Blender/Polyscope.
Scene/cache v1 and the C ABI are shared contracts; document compatible changes.
Never silently substitute fake fluid/deformable behaviour for an unimplemented solver.
Run the affected CTest modules; for integration changes also run scripts/smoke_c_api.py
and the Blender round-trip check. Preserve user-authored scenes and animation channels.
Avoid adding assets or heavyweight dependencies unless the feature needs them.
