#include "motion_planner/plan.hpp"
#include <memory>
#include <stdexcept>
#include <zip.h>
using Bytes = std::vector<unsigned char>;
struct Archive {
  zip_t *z;
  std::string prefix;
  explicit Archive(zip_t *file) : z(file) {
    if (!z)
      throw std::runtime_error("invalid trajectory archive");
  }
  ~Archive() { zip_discard(z); }
  Bytes read(std::string name) {
    zip_stat_t stat;
    if (zip_stat(z, name.c_str(), 0, &stat))
      throw std::runtime_error(name);
    Bytes bytes(stat.size);
    std::unique_ptr<zip_file_t, decltype(&zip_fclose)> f(
        zip_fopen(z, name.c_str(), 0), zip_fclose);
    if (!f ||
        zip_fread(f.get(), bytes.data(), bytes.size()) != long(bytes.size()))
      throw std::runtime_error(name);
    return bytes;
  }
};
struct Npz {
  Bytes bytes;
  Archive archive;
  Npz(Archive &z, std::string name)
      : bytes(z.read(z.prefix + name + ".npz")),
        archive(zip_open_from_source(
            zip_source_buffer_create(bytes.data(), bytes.size(), 0, nullptr),
            ZIP_RDONLY, nullptr)) {}
  template <typename T = double> std::vector<T> get(std::string key) {
    auto b = archive.read(key + ".npy");
    size_t pos = 10 + b.at(8) + 256 * b.at(9);
    if (pos > b.size() || b.at(6) != 1 || (b.size() - pos) % sizeof(T))
      throw std::runtime_error(key);
    std::string header(b.begin(), b.begin() + pos);
    if (header.find("False") == std::string::npos ||
        header.find(std::is_same_v<T, double>    ? "<f8"
                    : std::is_same_v<T, int64_t> ? "<i8"
                                                 : "|b1") == std::string::npos)
      throw std::runtime_error(key + " dtype/order");
    std::vector<T> a((b.size() - pos) / sizeof(T));
    memcpy(a.data(), b.data() + pos, b.size() - pos);
    return a;
  }
};
Reference::Reference(std::string path) {
  Archive zip(zip_open(path.c_str(), ZIP_RDONLY, nullptr));
  const std::string marker = "startup/common.npz";
  int matches = 0;
  for (zip_int64_t i = 0; i < zip_get_num_entries(zip.z, 0); ++i) {
    const char *entry = zip_get_name(zip.z, i, 0);
    if (!entry) throw std::runtime_error("invalid ZIP entry");
    std::string name(entry);
    auto pos = name.rfind(marker);
    if (pos != std::string::npos && pos + marker.size() == name.size() &&
        (pos == 0 || name[pos - 1] == '/')) {
      zip.prefix = name.substr(0, pos);
      ++matches;
    }
  }
  if (matches != 1)
    throw std::runtime_error("expected one startup/common.npz in " + path);
  for (std::string segment : {"startup/", "steady/"}) {
    Npz common(zip, segment + "common");
    auto times = common.get("Timing/time");
    auto contacts = common.get<unsigned char>("Timing/contact_schedule");
    auto &rows = segment == "startup/" ? start : steady;
    rows.resize(times.size());
    if (rows.empty())
      throw std::runtime_error("empty reference");
    stride = common.get("Metadata/stride_length").at(0);
    auto load = [&](std::string key, V Sample::*field) {
      auto a = common.get(key);
      for (size_t j = 0; j < rows.size(); j++) {
        if (std::abs(times[j] - dt * j) > 1e-8)
          throw std::runtime_error("reference period");
        rows[j].*field = V(a.at(2 * j), a.at(2 * j + 1));
      }
    };
    load("CoM/position", &Sample::com);
    load("CoM/velocity", &Sample::v);
    load("Body/position", &Sample::body);
    load("Body/velocity", &Sample::bodyVelocity);
    for (int i = 0; i < 2; i++) {
      std::vector<bool> seen(rows.size());
      for (bool stance : {false, true}) {
        Npz file(zip, segment + (i ? "right_" : "left_") +
                          (stance ? "stance" : "swing"));
        auto ix = file.get<int64_t>("Timing/sample_index");
        auto field = [&](std::string key) {
          return file.get((i ? "RightLeg/" : "LeftLeg/") + key);
        };
        auto tau = field("Motor/torque"), q = field("Joint/position"),
             v = field("Joint/velocity"), p = field("Foot/position"),
             vel = field("Foot/velocity"), acc = field("Foot/acceleration"),
             fx = field("GroundReactionForce/Fx"),
             fz = field("GroundReactionForce/Fz"),
             ds = field("Spring/displacement");
        for (size_t j = 0; j < ix.size(); j++) {
          auto k = ix[j];
          if (seen.at(k) || contacts.at(2 * k + i) != stance)
            throw std::runtime_error("phase mismatch");
          seen[k] = true;
          auto pair = [&](auto &a, int n = 2) {
            return V(a.at(n * j), a.at(n * j + 1));
          };
          rows[k].leg[i] = {Eigen::Matrix<double, 5, 5>::Zero(),
                            pair(tau),
                            pair(q, 3),
                            pair(v, 3),
                            pair(p),
                            pair(vel),
                            pair(acc),
                            V(fx.at(j), fz.at(j)),
                            q.at(3 * j + 2),
                            ds.at(j),
                            stance};
        }
      }
      if (std::find(seen.begin(), seen.end(), false) != seen.end())
        throw std::runtime_error("missing phase");
    }
  }
}
Sample Reference::at(int t) const {
  if (t < int(start.size()))
    return start.at(t);
  t -= start.size();
  Sample s = steady[t % steady.size()];
  double offset = (t / steady.size()) * stride;
  s.body.x() += offset;
  s.com.x() += offset;
  for (auto &l : s.leg)
    l.foot.x() += offset;
  return s;
}
int Reference::transition(int t, int i, bool contact) const {
  for (int k = t; k <= t + int(start.size() + steady.size()); k++)
    if (at(k).leg[i].contact == contact)
      return k;
  throw std::runtime_error("missing transition");
}
