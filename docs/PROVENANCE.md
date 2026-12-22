# PBS26 provenance and dependencies

The project follows PBS26 at commit
`7695a0f7958f6ea11277c319ef7fc65b80a1df30`.
Polyscope source snapshot: course submodule commit
`0c3dd68b9851417e6b2b976d347adc3250026122` (v2.6.1), including its vendored dependencies.
The repository includes the snapshot as source with its upstream licence files. Existing course files are not
modified by this project. The `fft_app` editor follows PBS26's Eigen + Polyscope + ImGui
approach. The simulation, editor and Blender import script are separate project code.

See [Setup](SETUP.md) for Ubuntu packages, GLFW and CUDA. Blender 5.2.3 LTS is pinned with a
SHA-256 checksum. Review licenses under `third_party/polyscope/` when redistributing.
The four-rivers renderer fetches materials, models and an HDRI from BlenderKit.
[The asset list](../scripts/lake_blenderkit.py) identifies them by role and BlenderKit ID.
The [film credits](../README.md#the-submitted-film) cover the separately submitted audio.
