#pragma once
#include <atomic>
#include <mujoco/mujoco.h>
#include <mutex>
#include <vector>
struct Viewer {
  std::atomic<bool> running{true};
  std::mutex lock;
  std::vector<double> positions;
  void draw(const mjModel *, int);
  void snapshot(const mjModel *m, const mjData *d) {
    std::lock_guard<std::mutex> guard(lock);
    positions.assign(d->qpos, d->qpos + m->nq);
  }
};
