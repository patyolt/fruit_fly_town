// Replay of a run in the editor (fruit_fly_town.cpp): no simulation, the saved poses are shown,
// with the cameras and video recording of camera_video.hpp. Only drawing, no physics.
// See README.md, "Replay, cameras and videos".
#pragma once
#include "camera_video.hpp"
#include "fft/io/SceneIO.hpp"
#include "scene_view.hpp"
#include "world_view.hpp"
#include <memory>
#include <map>

namespace fft_view {

// ---------------------------------------------------------------- the replayed run
struct Replay {
  bool active = false;
  fs::path dir;          // run folder; empty: the editor's current run (in memory, not saved yet)
  std::string label;
  fft::Scene scene;      // the run's start state; poses are overwritten from the frames
  json frames = json::array();
  std::map<std::string, int> index;  // body id -> index in scene.bodies
  int frame = 0;
  double clock = 0;      // fractional frames carried over between drawn frames
  bool playing = false, loop = false;
  float speed = 1;
  // Water (water.bin of the run, read frame by frame) and the soft fruits' surface triangles
  // (their tet meshes follow from radius and the scene's mesh settings; the frames hold the
  // vertex positions).
  std::unique_ptr<fft::WaterFrameReader> water;
  std::map<std::string, std::vector<Eigen::Vector3i>> softSurface;
  WorldView world;

  // waterFile: the run's water.bin ("" or missing: no water).
  void open(const fft::Scene& s, json f, fs::path d, std::string l, const fs::path& waterFile = {}) {
    scene = s, frames = std::move(f), dir = std::move(d), label = std::move(l);
    index.clear();
    for (int i = 0; i < int(scene.bodies.size()); ++i) index[scene.bodies[i].id] = i;
    active = true, playing = false, clock = 0;
    water.reset();
    if (scene.water && !waterFile.empty() && fs::exists(waterFile)) water = std::make_unique<fft::WaterFrameReader>(waterFile.string());
    if (scene.water) world.spacing = scene.water->material.smoothing_radius / 2;
    softSurface.clear();
    for (auto& b : scene.bodies)
      if (b.kind == "fruit" && !b.material.empty() && std::holds_alternative<fft::DeformableMaterial>(scene.materials.at(b.material))) {
        softSurface[b.id] = fft::TetMesh::sphere(b.radius, scene.fruit_mesh_refinement, scene.fruit_mesh_layers).surface;
        b.soft = true;  // drawn by its mesh
      }
    world.lastWater = {};
    rebuild(scene);
    show(0);
  }
  int last() const { return int(frames.size()) - 1; }
  double time(int k) const { return frames[std::clamp(k, 0, last())]["time"].get<double>(); }
  double fps() const { return frames.size() > 1 ? 1 / std::max(1e-6, time(1) - time(0)) : 30; }

  // Show frame k: the saved poses, no physics. Eaten fruit has radius 0 and is hidden.
  void show(int k) {
    frame = std::clamp(k, 0, last());
    for (const auto& b : frames[frame]["bodies"]) {
      auto it = index.find(b["id"].get<std::string>());
      if (it == index.end()) continue;
      fft::Body& body = scene.bodies[it->second];
      const auto &p = b["position"], &q = b["rotation"];
      body.position = vec3(p);
      body.rotation = Eigen::Quaterniond(q[0].get<double>(), q[1].get<double>(), q[2].get<double>(), q[3].get<double>());
      body.radius = b.value("radius", body.radius);
      body.removed = body.shape == "sphere" && body.radius <= 0;
    }
    for (const auto& entry : softSurface)  // hidden unless this frame has the mesh (eaten: not)
      if (polyscope::hasSurfaceMesh(entry.first + " (soft)")) polyscope::getSurfaceMesh(entry.first + " (soft)")->setEnabled(false);
    for (const auto& f : frames[frame].value("soft", json::array())) {
      auto it = softSurface.find(f["id"].get<std::string>());
      if (it == softSurface.end()) continue;
      std::vector<float> v = f["vertices"].get<std::vector<float>>();
      world.drawSoft(it->first, it->second, WorldView::matrix(v), true);
    }
    update(scene);
    if (water && size_t(frame) < water->frames()) world.drawWater(water->read(size_t(frame)));
  }
  // A body's velocity at the shown frame (difference to the previous frame).
  Vec3 velocity(const std::string& id) const {
    if (frame == 0) return Vec3::Zero();
    auto at = [&](int k) -> Vec3 {
      for (const auto& b : frames[k]["bodies"])
        if (b["id"] == id) return vec3(b["position"]);
      return Vec3::Zero();
    };
    return (at(frame) - at(frame - 1)) / std::max(1e-6, time(frame) - time(frame - 1));
  }
  const fft::Body* body(const std::string& id) const {
    auto it = index.find(id);
    return it == index.end() ? nullptr : &scene.bodies[it->second];
  }
};

// ---------------------------------------------------------------- panel and per-frame update
struct ReplayView : VideoSource {
  Replay replay;
  CameraVideo video;
  int first = 0, last = -1;  // frame range to record (last < 0: to the end)

  // VideoSource: what the camera and the recorder see.
  double time() const override { return replay.time(replay.frame); }
  double fps() const override { return replay.fps(); }
  bool next() override {
    int end = last < 0 ? replay.last() : std::min(last, replay.last());
    if (replay.frame >= end) return false;
    replay.show(replay.frame + 1);
    return true;
  }
  std::vector<const fft::Body*> bodies() const override {
    std::vector<const fft::Body*> all;
    for (const auto& b : replay.scene.bodies) all.push_back(&b);
    return all;
  }
  bool canSeek() const override { return true; }
  void seek(double t) override {
    int k = 0;
    while (k < replay.last() && replay.time(k) < t - 1e-9) ++k;
    replay.show(k);
  }
  Vec3 velocity(const fft::Body& b) const override { return replay.velocity(b.id); }

  // Leaving the replay: Polyscope's own ground and clip plane again.
  void close() {
    video.release();
    replay.active = false;
  }
  void loadCamera() {
    video.cameraFile = replay.dir.empty() ? fs::path() : replay.dir / "cameras.json";
    video.loadCamera();
  }

  // Every drawn frame. Recording: see CameraVideo::tick. Otherwise play in real time (times
  // `speed`) and place the camera.
  void tick(double wallDt) {
    if (!replay.active) return;
    if (video.recorder.active) {
      video.tick(*this);
      return;
    }
    if (replay.playing) {
      replay.clock += wallDt * replay.speed * replay.fps();
      int steps = int(replay.clock);
      replay.clock -= steps;
      int next = replay.frame + steps;
      if (next > replay.last()) next = replay.loop ? next % (replay.last() + 1) : replay.last(), replay.playing = replay.loop;
      if (next != replay.frame) replay.show(next);
    }
    video.tick(*this);
  }

  // The panel. saveRun: saves the editor's current run and returns its folder (for videos and
  // camera files of a run that is not saved yet).
  template <class SaveRun>
  void panel(SaveRun saveRun) {
    Replay& r = replay;
    Recorder& recorder = video.recorder;
    ImGui::Text("Replaying %s: frame %d / %d, %.2f s", r.label.c_str(), r.frame + 1, r.last() + 1, r.time(r.frame));
    ImGui::BeginDisabled(recorder.active);
    if (ImGui::Button(r.playing ? "Pause##replay" : "Play##replay")) {
      if (!r.playing && r.frame >= r.last()) r.show(0);
      r.playing = !r.playing;
    }
    ImGui::SameLine();
    if (ImGui::Button("|<")) r.show(0);
    ImGui::SameLine();
    if (ImGui::Button("<")) r.show(r.frame - 1);
    ImGui::SameLine();
    if (ImGui::Button(">")) r.show(r.frame + 1);
    ImGui::SameLine();
    ImGui::Checkbox("Loop", &r.loop);
    int shown = r.frame + 1;
    if (ImGui::SliderInt("Frame", &shown, 1, r.last() + 1)) r.show(shown - 1);
    ImGui::SliderFloat("Speed", &r.speed, .1f, 4, "%.2fx");
    ImGui::EndDisabled();

    ImGui::SeparatorText("Camera");
    if (r.dir.empty()) ImGui::TextDisabled("Camera settings are saved with the run (Save run first).");
    video.cameraPanel(*this);

    ImGui::SeparatorText("Video");
    ImGui::InputText("Name", recorder.name, sizeof recorder.name);
    int range[2] = {first + 1, last < 0 ? r.last() + 1 : last + 1};
    if (ImGui::DragInt2("Frames from / to", range, .2f, 1, r.last() + 1)) {
      first = std::clamp(range[0], 1, r.last() + 1) - 1;
      last = std::clamp(range[1], first + 1, r.last() + 1) - 1;
    }
    ImGui::TextDisabled("Records what the camera shows (Free: move it with the mouse while recording),");
    ImGui::TextDisabled("every frame at %.0f fps, window size, no panels, straight into an MP4 (ffmpeg).", r.fps());
    if (!recorder.active && ImGui::Button("Record video")) {
      if (r.dir.empty()) {  // the current run: save it first, so the video sits next to it
        r.dir = saveRun();
        r.label = r.dir.filename().string();
        video.cameraFile = r.dir / "cameras.json";
      }
      r.playing = false;
      r.show(first);
      int end = last < 0 ? r.last() : std::min(last, r.last());
      video.startRecording(*this, r.dir, end - first + 1);
    }
    video.recordingStatus();
  }
};
}  // namespace fft_view
