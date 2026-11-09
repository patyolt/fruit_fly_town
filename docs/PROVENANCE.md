# PBS26 provenance and dependencies

Source course repository: `C:/eth/pbs/pbs26`, commit
`7695a0f7958f6ea11277c319ef7fc65b80a1df30`.
Polyscope source snapshot: course submodule commit
`0c3dd68b9851417e6b2b976d347adc3250026122` (v2.6.1), including its vendored dependencies.
The snapshot is checked in as source, with upstream license files retained, rather
than depending on machine-specific submodule pointers. Existing course files are not
modified by this project. The `fft_app` editor follows PBS26's Eigen + Polyscope + ImGui
approach. The simulation, editor and Blender import script are separate project code.

Build dependencies come from Ubuntu 26.04 packages. Blender 5.2.3 LTS is pinned with a
SHA-256 checksum. Review licenses under `third_party/polyscope/` when redistributing.
Course material and project presentation are planning inputs, not bundled public assets.
