// The water of a replayed run (replay_view.hpp): the frames of the run's water.bin at the chosen
// detail. Below full detail (every k-th liquid particle; spray parcels all) a background thread
// decodes the whole run into memory once, so playing only hands the points to Polyscope; full
// detail (about 27 MB per frame for the showcase lake) is read from disk when shown. Only drawing.
#pragma once
#include "fft/io/WaterFrames.hpp"
#include <algorithm>
#include <atomic>
#include <filesystem>
#include <memory>
#include <thread>
#include <vector>

namespace fft_view {
class WaterReplay {
 public:
  ~WaterReplay() { stop(); }

  // file: the run's water.bin ("" or missing: no water).
  void open(const std::filesystem::path& file) {
    stop();
    reader.reset();
    path = file;
    if (!file.empty() && std::filesystem::exists(file)) reader = std::make_unique<fft::WaterFrameReader>(file.string());
    start();
  }
  void close() { open({}); }
  bool has() const { return reader != nullptr; }
  size_t frames() const { return reader ? reader->frames() : 0; }
  int stride() const { return detail; }
  // Every k-th liquid particle (1 = all). Restarts the preloading.
  void setStride(int k) {
    stop();
    detail = std::max(1, k);
    start();
  }
  // Frames decoded into memory so far (0 at full detail: read when shown).
  size_t preloaded() const { return detail > 1 ? ready.load(std::memory_order_acquire) : 0; }

  // The water of frame k at the chosen detail: from memory when preloaded, else read now.
  fft::WaterFrame frame(size_t k) { return k < preloaded() ? cache[k] : thin(reader->read(k), detail); }

  // Every k-th liquid particle of f; all spray parcels.
  static fft::WaterFrame thin(fft::WaterFrame f, int k) {
    if (k <= 1) return f;
    size_t n = (f.size() + size_t(k) - 1) / size_t(k);
    for (size_t i = 0; i < n; ++i) {
      size_t from = i * size_t(k);
      std::copy_n(&f.xyz[3 * from], 3, &f.xyz[3 * i]);
      f.speed[i] = f.speed[from], f.densityError[i] = f.densityError[from];
    }
    f.xyz.resize(3 * n), f.speed.resize(n), f.densityError.resize(n);
    f.xyz.shrink_to_fit(), f.speed.shrink_to_fit(), f.densityError.shrink_to_fit();
    return f;
  }

 private:
  void start() {
    ready = 0, cancel = false;
    cache.clear();
    if (!reader || detail <= 1) return;
    cache.resize(reader->frames());
    loader = std::thread([this, k = detail] {
      fft::WaterFrameReader own(path.string());  // its own file handle
      for (size_t i = 0; i < cache.size() && !cancel; ++i) {
        cache[i] = thin(own.read(i), k);
        ready.store(i + 1, std::memory_order_release);
      }
    });
  }
  void stop() {
    cancel = true;
    if (loader.joinable()) loader.join();
  }

  std::filesystem::path path;
  std::unique_ptr<fft::WaterFrameReader> reader;  // the UI thread's (full detail, frames not loaded yet)
  int detail = 8;
  std::vector<fft::WaterFrame> cache;  // written by the loader; cache[i] is done once ready > i
  std::atomic<size_t> ready{0};
  std::atomic<bool> cancel{false};
  std::thread loader;
};
}  // namespace fft_view
