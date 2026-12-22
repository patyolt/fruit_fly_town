// Replay of a run in the editor (fruit_fly_town.cpp): no simulation, the saved poses are shown,
// with the cameras and video recording of camera_video.hpp. Only drawing, no physics.
// See docs/USER_GUIDE.md, "Replay, cameras and videos".
#pragma once
#include "camera_video.hpp"
#include "fft/io/SceneIO.hpp"
#include "scene_view.hpp"
#include "water_replay.hpp"
#include "world_view.hpp"
#include <chrono>
#include <cstdio>
#include <fstream>
#include <unordered_map>

namespace fft_view {

// ---------------------------------------------------------------- the replayed run
struct Replay {
  // A body as listed in a frame. Sparse animations (docs/INTERFACES.md) list only the bodies that
  // changed since they were last listed, so a frame is shown by applying the frames before it.
  struct Pose {
    int body;  // index in scene.bodies
    Vec3 position;
    Eigen::Quaterniond rotation;
    double radius;
  };
  struct Frame {
    double time = 0;
    std::vector<Pose> bodies;
    std::vector<std::pair<std::string, std::vector<float>>> soft;  // soft fruit id, vertex positions
  };
  // Milliseconds of the last shown frame: poses applied, box meshes updated, water read and
  // handed to Polyscope.
  struct Timing {
    double bodies = 0, meshes = 0, waterRead = 0, waterDraw = 0;
  };

  bool active = false;
  fs::path dir;          // run folder; empty: the editor's current run (in memory, not saved yet)
  std::string label;
  fft::Scene scene;      // the run's start state; poses are overwritten from the frames
  std::vector<Frame> frames;
  std::unordered_map<std::string, int> index;  // body id -> index in scene.bodies
  int frame = -1;        // shown frame (-1: none yet)
  double clock = 0;      // fractional frames carried over between drawn frames
  bool playing = false, loop = false;
  float speed = 1;
  Timing timing;
  // Water (water.bin of the run) and the soft fruits' surface triangles (their tet meshes follow
  // from radius and the scene's mesh settings; the frames hold the vertex positions).
  WaterReplay water;
  std::map<std::string, std::vector<Eigen::Vector3i>> softSurface;
  WorldView world;

  // The current run (in memory). waterFile: its water.bin ("" or missing: no water).
  void open(const fft::Scene& s, const json& f, fs::path d, std::string l, const fs::path& waterFile = {}) {
    begin(s, std::move(d), std::move(l));
    for (const auto& j : f) frames.push_back(toFrame(j));
    finish(waterFile);
  }
  // A saved run: its animation.json is converted frame by frame while it is parsed (the JSON of
  // the showcase's frames would take several GB), water.bin is read as it is shown.
  void open(const fft::Scene& s, const fs::path& d) {
    begin(s, d, d.filename().string());
    std::ifstream in(d / "animation.json");
    if (!in) throw std::runtime_error("Cannot read " + (d / "animation.json").string());
    json::parser_callback_t convert = [&](int depth, json::parse_event_t event, json& parsed) {
      if (depth != 2 || event != json::parse_event_t::object_end || !parsed.contains("bodies")) return true;
      frames.push_back(toFrame(parsed));
      return false;  // not kept in the JSON
    };
    json rest = json::parse(in, convert);  // everything but the frames (fps, module, ...)
    if (frames.empty() || !rest.is_object()) throw std::runtime_error("No frames in " + (d / "animation.json").string());
    finish(d / "water.bin");
  }
  int last() const { return int(frames.size()) - 1; }
  double time(int k) const { return frames[std::clamp(k, 0, last())].time; }
  double fps() const { return frames.size() > 1 ? 1 / std::max(1e-6, time(1) - time(0)) : 30; }

  // Show frame k: the saved poses, no physics. Eaten fruit and bodies not spawned yet have
  // radius 0 and are hidden.
  // interactive (playing): a water frame that is not in memory yet is skipped (the last water
  // stays) instead of read from disk, so the camera stays smooth while the water loads.
  void show(int k, bool interactive = false) {
    using Clock = std::chrono::steady_clock;
    auto ms = [](Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
    auto t0 = Clock::now();
    k = std::clamp(k, 0, last());
    std::fill(moved.begin(), moved.end(), 0);
    for (int j = k > frame ? frame + 1 : 0; j <= k; ++j) apply(frames[j]);  // sparse: the frames in between
    frame = k;
    for (const auto& entry : softSurface)  // hidden unless this frame has the mesh (eaten: not)
      if (polyscope::hasSurfaceMesh(entry.first + " (soft)")) polyscope::getSurfaceMesh(entry.first + " (soft)")->setEnabled(false);
    for (const auto& [id, vertices] : frames[frame].soft) {
      auto it = softSurface.find(id);
      if (it == softSurface.end()) continue;
      world.drawSoft(it->first, it->second, WorldView::matrix(vertices), true);
      moved[size_t(index.at(id))] = 1;  // its sphere is hidden now
    }
    auto t1 = Clock::now();
    update(scene, &moved);
    auto t2 = Clock::now(), t3 = t2;
    if (water.has() && size_t(frame) < water.frames() && (!interactive || size_t(frame) < water.preloaded() || water.stride() == 1)) {
      fft::WaterFrame f = water.frame(size_t(frame));
      t3 = Clock::now();
      world.drawWater(std::move(f));
    }
    auto t4 = Clock::now();
    timing = {ms(t0, t1), ms(t1, t2), ms(t2, t3), ms(t3, t4)};
  }
  // A body's velocity at the shown frame (difference to the previous frame).
  Vec3 velocity(const std::string& id) const {
    auto it = index.find(id);
    if (frame <= 0 || it == index.end()) return Vec3::Zero();
    return (positionAt(it->second, frame) - positionAt(it->second, frame - 1)) / std::max(1e-6, time(frame) - time(frame - 1));
  }
  const fft::Body* body(const std::string& id) const {
    auto it = index.find(id);
    return it == index.end() ? nullptr : &scene.bodies[it->second];
  }

 private:
  std::vector<char> moved;  // per body: changed by the frames applied in show()

  void begin(const fft::Scene& s, fs::path d, std::string l) {
    scene = s, dir = std::move(d), label = std::move(l);
    frames.clear();
    index.clear();
    for (int i = 0; i < int(scene.bodies.size()); ++i) index[scene.bodies[i].id] = i;
  }
  void finish(const fs::path& waterFile) {
    active = true, playing = false, clock = 0, frame = -1;
    moved.assign(scene.bodies.size(), 1);
    water.open(scene.water ? waterFile : fs::path());
    if (scene.water) world.spacing = scene.water->material.smoothing_radius / 2;
    world.pointScale = std::cbrt(double(water.stride()));
    world.waterPoints = world.sprayPoints = 0;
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
  Frame toFrame(const json& j) const {
    Frame f;
    f.time = j["time"].get<double>();
    for (const auto& b : j["bodies"]) {
      auto it = index.find(b["id"].get<std::string>());
      if (it == index.end()) continue;
      const auto &p = b["position"], &q = b["rotation"];
      f.bodies.push_back({it->second, vec3(p), Eigen::Quaterniond(q[0].get<double>(), q[1].get<double>(), q[2].get<double>(), q[3].get<double>()),
                          b.value("radius", scene.bodies[size_t(it->second)].radius)});
    }
    for (const auto& s : j.value("soft", json::array())) f.soft.emplace_back(s["id"].get<std::string>(), s["vertices"].get<std::vector<float>>());
    return f;
  }
  void apply(const Frame& f) {
    for (const Pose& p : f.bodies) {
      fft::Body& body = scene.bodies[size_t(p.body)];
      if (body.position == p.position && body.rotation.coeffs() == p.rotation.coeffs() && body.radius == p.radius) continue;
      body.position = p.position, body.rotation = p.rotation, body.radius = p.radius;
      body.removed = body.radius <= 0;  // eaten or not spawned yet (a box too)
      moved[size_t(p.body)] = 1;
    }
  }
  Vec3 positionAt(int body, int k) const {
    for (; k >= 0; --k)
      for (const Pose& p : frames[size_t(k)].bodies)
        if (p.body == body) return p.position;
    return scene.bodies[size_t(body)].position;
  }
};

// ---------------------------------------------------------------- panel and per-frame update
struct ReplayView : VideoSource {
  Replay replay;
  CameraVideo video;
  int first = 0, last = -1;  // frame range to record (last < 0: to the end)
  std::string blenderView;   // the last "Print this view for Blender"

  // What playing achieves, averaged over about a second: drawn frames per second, run frames
  // shown per second, and the parts of Replay::show.
  struct Speed {
    double drawn = 0, shown = 0;
    Replay::Timing parts;
    double seconds = 0;
    int drawnCount = 0, shownCount = 0;
    Replay::Timing sum;
  } speed;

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
    replay.water.close();
  }
  void loadCamera() {
    video.cameraFile = replay.dir.empty() ? fs::path() : replay.dir / "cameras.json";
    video.loadCamera();
  }

  // Every drawn frame. Recording: see CameraVideo::tick. Otherwise play in real time (times
  // `speed`): the shown frame follows the wall clock, frames are skipped when drawing is slower.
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
      if (next != replay.frame) {
        replay.show(next, true);
        measure();
      }
    }
    speed.drawnCount += 1;
    speed.seconds += wallDt;
    if (speed.seconds >= 1) {
      speed.drawn = speed.drawnCount / speed.seconds, speed.shown = speed.shownCount / speed.seconds;
      int n = std::max(1, speed.shownCount);
      speed.parts = {speed.sum.bodies / n, speed.sum.meshes / n, speed.sum.waterRead / n, speed.sum.waterDraw / n};
      speed.seconds = 0, speed.drawnCount = speed.shownCount = 0, speed.sum = {};
    }
    video.tick(*this);
  }
  void measure() {
    const Replay::Timing& t = replay.timing;
    speed.shownCount += 1;
    speed.sum.bodies += t.bodies, speed.sum.meshes += t.meshes, speed.sum.waterRead += t.waterRead, speed.sum.waterDraw += t.waterDraw;
  }

  // The current view as Blender arguments (scripts/blender_import.py --camera X Y Z TX TY TZ
  // --lens MM, sensor 36 mm wide): the eye, the point where the view meets z = 0 (or 30 m ahead
  // when it looks above the horizon), and the focal length that gives Blender the same
  // horizontal field of view as the window (Polyscope's field of view is the vertical one).
  static std::string blenderCamera() {
    glm::vec3 eye = polyscope::view::getCameraWorldPosition(), look = polyscope::view::getLookVec();
    float ahead = look.z < -.05f ? std::min(-eye.z / look.z, 1000.f) : 30.f;
    if (!(ahead > 0)) ahead = 30;
    glm::vec3 target = eye + look * ahead;
    double aspect = double(polyscope::view::windowWidth) / std::max(1, polyscope::view::windowHeight);
    double halfV = polyscope::view::getVerticalFieldOfViewDegrees() * M_PI / 360;
    double lens = 18 / (std::tan(halfV) * aspect);
    char text[200];
    std::snprintf(text, sizeof text, "--camera %.2f %.2f %.2f %.2f %.2f %.2f --lens %.1f", eye.x, eye.y, eye.z, target.x,
                  target.y, target.z, lens);
    return text;
  }
  // Prints the view (frame, time, arguments) and appends it to <run>/blender_cameras.txt.
  void printBlenderView() {
    char line[300];
    std::snprintf(line, sizeof line, "frame %d  t %.3f s  %s", replay.frame + 1, replay.time(replay.frame), blenderCamera().c_str());
    blenderView = line;
    std::printf("%s\n", line);
    std::fflush(stdout);
    if (!replay.dir.empty()) std::ofstream(replay.dir / "blender_cameras.txt", std::ios::app) << line << '\n';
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
    const Replay::Timing& p = speed.parts;
    ImGui::Text("%.0f fps drawn, %.0f of %.0f run frames/s shown", speed.drawn, speed.shown, r.playing ? r.fps() * r.speed : 0.);
    ImGui::TextDisabled("per shown frame: bodies %.1f ms, meshes %.1f ms, water read %.1f ms, water draw %.1f ms", p.bodies, p.meshes,
                        p.waterRead, p.waterDraw);
    if (r.water.has()) {
      const char* details[] = {"full (every particle)", "1/2", "1/4", "1/8", "1/16"};
      int level = 0;
      while ((1 << level) < r.water.stride() && level < 4) ++level;
      if (ImGui::Combo("Water detail", &level, details, 5)) {
        r.water.setStride(1 << level);
        r.world.pointScale = std::cbrt(double(r.water.stride()));
        r.show(r.frame);
      }
      if (r.water.stride() > 1 && r.water.preloaded() < r.water.frames())
        ImGui::TextDisabled("Loading the water into memory: %zu / %zu frames (playing skips the rest meanwhile)", r.water.preloaded(), r.water.frames());
      else if (r.water.stride() == 1)
        ImGui::TextDisabled("Full detail is read from disk for every shown frame (slow; for stills).");
    }

    ImGui::SeparatorText("Camera");
    if (r.dir.empty()) ImGui::TextDisabled("Camera settings are saved with the run (Save run first).");
    video.cameraPanel(*this);
    if (ImGui::Button("Print this view for Blender")) printBlenderView();
    if (!blenderView.empty()) {
      ImGui::InputText("##blender view", blenderView.data(), blenderView.size() + 1, ImGuiInputTextFlags_ReadOnly);
      ImGui::TextDisabled("Select and copy (Ctrl+C); also printed and appended to the run's blender_cameras.txt.");
    }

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
