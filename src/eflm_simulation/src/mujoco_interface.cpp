#include "eflm_simulation/mujoco_interface.hpp"
#include "eflm_simulation/cpg.hpp"
#include "eflm_simulation/motor_model.hpp"
#include <GL/freeglut.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <thread>
using namespace std::chrono;
using Joint = sensor_msgs::msg::JointState;
using Command = std_msgs::msg::Float64MultiArray;
using Imu = sensor_msgs::msg::Imu;
using Odom = nav_msgs::msg::Odometry;
using Clock = rosgraph_msgs::msg::Clock;
using Names = std::vector<std::string>;
using Values = std::vector<double>;

namespace {
struct CameraInput {
  const mjModel *model;
  mjvCamera *camera;
  mjvScene *scene;
  int button = -1, x = 0, y = 0;
};
thread_local CameraInput *cameraInput = nullptr;
void cameraButton(int button, int state, int x, int y) {
  auto &input = *cameraInput;
  input.button = state == GLUT_DOWN ? button : -1;
  input.x = x;
  input.y = y;
}
void cameraMotion(int x, int y) {
  auto &input = *cameraInput;
  if (input.button < 0) return;
  int height = std::max(1, glutGet(GLUT_WINDOW_HEIGHT));
  bool shift = glutGetModifiers() & GLUT_ACTIVE_SHIFT;
  int action = input.button == GLUT_LEFT_BUTTON
      ? (shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V)
      : mjMOUSE_ZOOM;
  mjv_moveCamera(input.model, action, double(x-input.x)/height,
                 double(y-input.y)/height, input.camera);
  input.x = x;
  input.y = y;
}
void cameraWheel(int, int direction, int, int) {
  auto &input = *cameraInput;
  mjv_moveCamera(input.model, mjMOUSE_ZOOM, 0, -.08*direction,
                 input.camera);
}
} // namespace

void Viewer::draw(const mjModel *m, int hz) {
  int argc = 1;
  char name[] = "EFLM";
  char *argv[] = {name, nullptr};
  glutInit(&argc, argv);
  glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
  glutInitWindowSize(960, 720);
  glutCreateWindow(name);
  glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION);
  glutDisplayFunc([]() {});
  auto d = mj_makeData(m);
  mjvCamera cam;
  mjv_defaultCamera(&cam);
  cam.distance = 1.2;
  cam.azimuth = 90;
  cam.elevation = -10;
  mjvOption opt;
  mjv_defaultOption(&opt);
  mjvScene sc;
  mjv_defaultScene(&sc);
  mjv_makeScene(m, &sc, 2000);
  mjrContext ctx;
  mjr_defaultContext(&ctx);
  mjr_makeContext(m, &ctx, mjFONTSCALE_100);
  CameraInput input{m, &cam, &sc};
  cameraInput = &input;
  glutMouseFunc(cameraButton);
  glutMotionFunc(cameraMotion);
  glutMouseWheelFunc(cameraWheel);
  while (running) {
    auto start = steady_clock::now();
    glutMainLoopEvent();
    if (!glutGetWindow())
      break;
    {
      std::lock_guard<std::mutex> guard(lock);
      std::copy(positions.begin(), positions.end(), d->qpos);
    }
    mj_forward(m, d);
    mju_copy3(cam.lookat, d->xpos + 3 * mj_name2id(m, mjOBJ_BODY, "body"));
    mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &sc);
    mjr_render({0, 0, glutGet(GLUT_WINDOW_WIDTH), glutGet(GLUT_WINDOW_HEIGHT)},
               &sc, &ctx);
    glutSwapBuffers();
    std::this_thread::sleep_until(start + nanoseconds(1000000000 / hz));
  }
  if (glutGetWindow())
    mjr_freeContext(&ctx);
  glutExit();
  cameraInput = nullptr;
  mjv_freeScene(&sc);
  mj_deleteData(d);
}
template <class T> void xyz(T &v, const double *x) {
  v.x = x[0];
  v.y = x[1];
  v.z = x[2];
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto n = std::make_shared<rclcpp::Node>("mujoco_interface");
  auto param = [&](auto key, auto value) {
    return n->declare_parameter(key, value);
  };
  auto config = [&](const char *key) { return param(key, Values{}); };
  auto path =
      std::filesystem::path(
          ament_index_cpp::get_package_share_directory("eflm_description")) /
      param("mjcf", std::string("mjcf/scene.xml"));
  char error[2048] = {};
  auto m = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
  if (!m)
    throw std::runtime_error(error);
  auto id = [&](mjtObj type, const std::string &name) {
    int i = mj_name2id(m, type, name.c_str());
    if (i < 0)
      throw std::runtime_error(name);
    return i;
  };
  int hz = param("physics_frequency", 2000);
  auto rate = [&](std::string key) {
    int f = param(key + "_frequency", 100);
    if (f < 1 || f > hz)
      throw std::invalid_argument(key);
    return f;
  };
  int cmd = rate("motor_command"), motor = rate("motor_state"),
      imu = rate("imu"), joint = rate("joint_state"), odom = rate("odometry"),
      tf = rate("tf"), fps = rate("viewer");
  double factor = param("realtime_factor", 1.), timeout = param("timeout", .05);
  if (!(factor > 0 && timeout > 0))
    throw std::invalid_argument("timing");
  m->opt.timestep = 1. / hz;
  m->opt.gravity[2] = param("gravity_z", -9.81);
  MotorModel model{config("rpm"), config("torque_nm"), param("peak_nm", 9.)};
  model.validate();
  bool speed = param("speed_limit", true), sense = param("enable_imu", true);
  double inertia = param("rotor_kg_m2", 0.) * std::pow(param("ratio", 6.), 2);
  double friction = param("friction_nm", 0.), damping = param("damping", .03);
  auto caps = config("limits_nm");
  Joint motors, all;
  motors.name = param("motor_names", Names{});
  auto acts = param("actuators", Names{}), names = param("joints", Names{});
  std::array<int, 4> a, j;
  if (motors.name.size() != 4 || acts.size() != 4 || names.size() != 4 ||
      caps.size() != 4)
    throw std::invalid_argument("four motors required");
  for (int i = 0; i < 4; i++) {
    a[i] = id(mjOBJ_ACTUATOR, acts[i]);
    j[i] = id(mjOBJ_JOINT, names[i]);
    if (m->actuator_trnid[2 * a[i]] != j[i] ||
        m->actuator_gear[6 * a[i]] != 1 || !(caps[i] >= 0))
      throw std::invalid_argument(names[i]);
    int k = m->jnt_dofadr[j[i]];
    m->dof_armature[k] = inertia;
    m->dof_frictionloss[k] = friction;
    m->dof_damping[k] = damping;
  }
  std::vector<int> links, springs;
  for (int i = 0; i < m->njnt; i++)
    if (m->jnt_bodyid[i] != id(mjOBJ_BODY, "body")) {
      links.push_back(i);
      all.name.emplace_back(mj_id2name(m, mjOBJ_JOINT, i));
    }
  for (auto side : {"left", "right"})
    springs.push_back(id(mjOBJ_JOINT, std::string(side) + "_spring_extension"));
  auto d = mj_makeData(m);
  mj_setConst(m, d);
  mj_resetDataKeyframe(
      m, d, id(mjOBJ_KEY, param("keyframe", std::string("initial"))));
  auto offset = config("base_offset");
  int idx = 0;
  for (auto key : {"forward", "vertical", "pitch"})
    d->qpos[m->jnt_qposadr[id(mjOBJ_JOINT, key)]] += offset.at(idx++);
  const int pitch = id(mjOBJ_JOINT, "pitch");
  const int pitch_q = m->jnt_qposadr[pitch];
  const int pitch_v = m->jnt_dofadr[pitch];
  const double kp = param("pitch_kp", 1500.0);
  const double ki = param("pitch_ki", 3000.0);
  const double kd = param("pitch_kd", 6.0);
  const bool replay = param("reference_sync", false);
  // Optional 20 ms force pulse for repeatable recovery tests.
  const double pulse_x = param("test_force_x", 0.0);
  const int forward_v = m->jnt_dofadr[id(mjOBJ_JOINT, "forward")];
  const double pulse = param("test_force_z", 0.0);
  const int64_t pulse_start = std::llround(param("test_force_time", 6.89) * hz);
  const int vertical_v = m->jnt_dofadr[id(mjOBJ_JOINT, "vertical")];
  const int samples = param("reference_samples", 0);
  if (replay) {
    auto q = config("reference_q"), v = config("reference_v");
    if (q.size() != m->nq || v.size() != m->nv || hz != 2000 || cmd != 500 ||
        motor != 500)
      throw std::invalid_argument("reference model or rate mismatch");
    std::copy(q.begin(), q.end(), d->qpos);
    std::copy(v.begin(), v.end(), d->qvel);
  }
  auto sensors = n->create_publisher<Command>("estimator/sensors", 1);
  double sums[6]{};
  auto truth =
      replay ? n->create_publisher<Command>("ground_truth/control_state", 1)
             : nullptr;
  unsigned sequence = 0;
  bool received = false;
  double pitch_integral = 0.0;
  mj_forward(m, d);
  auto mp = n->create_publisher<Joint>("motor_states", 10),
       jp = n->create_publisher<Joint>("joint_states", 10);
  auto ip = n->create_publisher<Imu>("imu/data", 10);
  auto op = n->create_publisher<Odom>("ground_truth/odom", 10);
  auto cp = n->create_publisher<Clock>("clock", 10);
  tf2_ros::TransformBroadcaster broadcaster(n);
  Values held(4);
  double last = -INFINITY;
  using Contact = std_msgs::msg::UInt8MultiArray;
  auto contacts = n->create_publisher<Contact>("contact_states", 10);
  int floor_id = id(mjOBJ_GEOM, "floor");
  int toes[] = {id(mjOBJ_GEOM, "hit_left_Y"), id(mjOBJ_GEOM, "hit_right_Y")};
  std::unique_ptr<Cpg> cpg;
  if (param("enable_rl", false)) {
    if (cmd != 500 || motor != 500 || hz % 500 || !sense ||
        names != Names{"left_hip", "left_knee", "right_hip", "right_knee"})
      throw std::invalid_argument(
          "CPG requires 500 Hz motors, standard order and IMU");
    cpg = std::make_unique<Cpg>(*n);
  }
  rclcpp::Subscription<Command>::SharedPtr sub;
  if (!cpg)
    sub = n->create_subscription<Command>(
        "motor_commands", 1, [&](Command::ConstSharedPtr msg) {
          if (replay && (msg->layout.dim.empty() ||
                         msg->layout.dim[0].label != std::to_string(sequence)))
            return;
          if (msg->data.size() == 4 &&
              std::all_of(msg->data.begin(), msg->data.end(),
                          [](double x) { return std::isfinite(x); })) {
            received = true;
            held = msg->data;
            last = d->time;
          } else
            last = -INFINITY;
        });
  auto sensor = [&](auto name) {
    return d->sensordata + m->sensor_adr[id(mjOBJ_SENSOR, name)];
  };
  auto gyro = sensor("gyro"), acc = sensor("accelerometer"),
       vel = sensor("velocimeter");
  int site = id(mjOBJ_SITE, "base_origin");
  Viewer viewer;
  std::thread render;
  if (param("enable_viewer", false)) {
    viewer.snapshot(m, d);
    render = std::thread(&Viewer::draw, &viewer, m, fps);
  }
  auto start = steady_clock::now();
  for (int64_t step = 0; rclcpp::ok(); ++step) {
    auto due = [&](int f) { return (step * f) % hz < f; };
    if (due(cmd))
      rclcpp::spin_some(n);
    for (int i = 0; i < 4; i++)
      d->ctrl[a[i]] = model.limit(d->time - last < timeout ? held[i] : 0,
                                  d->qvel[m->jnt_dofadr[j[i]]], caps[i], speed);
    for (int i : springs) {
      int q = m->jnt_qposadr[i];
      double ds = d->qpos[q] - m->qpos_spring[q],
             u = std::clamp(ds / .00005, 0., 1.);
      d->qfrc_applied[m->jnt_dofadr[i]] =
          -5e4 * (pow(std::max(ds - .012, 0.), 1.2) -
                  pow(std::max(-ds, 0.), 1.2)) -
          3.4 * u * u * (3 - 2 * u);
    }
    // External support moment about world Y. Zero pitch aligns the IMU with
    // world.
    const double pitch_error = -d->qpos[pitch_q];
    pitch_integral += pitch_error * m->opt.timestep;
    d->qfrc_applied[pitch_v] =
        kp * pitch_error + ki * pitch_integral - kd * d->qvel[pitch_v];
    // Sample before integration so derived quantities and qpos share one
    // timestamp.
    if (due(motor) || due(joint) || due(imu) || due(odom) || due(tf)) {
      mj_forward(m, d);
      Clock c;
      c.clock = rclcpp::Time((int64_t)llround(d->time * 1e9));
      cp->publish(c);
      auto publish = [&](Joint &out, const auto &ids, auto pub, bool driven) {
        out.header.stamp = c.clock;
        out.position.clear();
        out.velocity.clear();
        out.effort.clear();
        for (int i : ids) {
          int k = m->jnt_dofadr[i];
          out.position.push_back(d->qpos[m->jnt_qposadr[i]]);
          out.velocity.push_back(d->qvel[k]);
          out.effort.push_back(
              driven ? d->actuator_force[a[out.effort.size()]]
                     : d->qfrc_actuator[k] + d->qfrc_passive[k] +
                           d->qfrc_applied[k] + d->qfrc_constraint[k]);
        }
        pub->publish(out);
      };
      if (due(motor)) {
        Contact touch;
        touch.data = {0, 0};
        for (int k = 0; k < d->ncon; k++) {
          const auto &c = d->contact[k];
          if (c.dist > 0)
            continue;
          for (int i = 0; i < 2; i++)
            if ((c.geom[0] == floor_id && c.geom[1] == toes[i]) ||
                (c.geom[1] == floor_id && c.geom[0] == toes[i]))
              touch.data[i] = 1;
        }
        contacts->publish(touch);
        publish(motors, j, mp, true);
        if (replay) {
          sequence = step / 4 + 1;
          if (samples > 0 && sequence > samples)
            break;
          Command state;
          state.layout.dim.resize(1);
          state.layout.dim[0].label = std::to_string(sequence);
          state.layout.dim[0].size = state.layout.dim[0].stride = 34;
          auto &x = state.data;
          x.push_back(d->time);
          x.insert(x.end(), d->qpos, d->qpos + m->nq);
          x.insert(x.end(), d->qvel, d->qvel + m->nv);
          for (int i = 0; i < 2; i++) {
            x.push_back(touch.data[i]);
            double fx = 0, fz = 0;
            for (int k = 0; k < d->ncon; k++) {
              auto &c = d->contact[k];
              if (c.geom[0] != floor_id || c.geom[1] != toes[i])
                continue;
              double w[6], f[3];
              mj_contactForce(m, d, k, w);
              mju_mulMatTVec3(f, c.frame, w);
              fx += f[0];
              fz += f[2];
            }
            x.push_back(fx);
            x.push_back(fz);
          }
          x.push_back(d->qfrc_applied[pitch_v]);
          Command frame;
          frame.layout = state.layout;
          auto R = d->site_xmat + 9*site;
          frame.data = {d->time, atan2(R[2],R[0]), gyro[1], sums[0], sums[1]};
          for(int leg=0;leg<2;leg++){
            int k=3+5*leg;
            for(int l=0;l<3;l++) frame.data.push_back(d->qpos[k+l]);
            for(int l=0;l<3;l++) frame.data.push_back(d->qvel[k+l]);
            for(int l=0;l<2;l++) frame.data.push_back(sums[2+2*leg+l]);
          }
          frame.layout.dim[0].size=frame.layout.dim[0].stride=frame.data.size();
          std::fill_n(sums,6,0.);
          received = false;
          auto retry = steady_clock::now();
          while (rclcpp::ok() && !received) {
            if (steady_clock::now() >= retry) {
              truth->publish(state);
              sensors->publish(frame);
              retry = steady_clock::now() + milliseconds(100);
            }
            rclcpp::spin_some(n);
            std::this_thread::sleep_for(microseconds(50));
          }
          if (!rclcpp::ok())
            break;
          for (int i = 0; i < 4; i++)
            d->ctrl[a[i]] =
                model.limit(held[i], motors.velocity[i], caps[i], speed);
        }
        if (cpg) {
          const auto R = d->site_xmat + 9 * site;
          held = cpg->update(motors, d->site_xpos[3 * site + 2],
                             atan2(R[2], R[0]), gyro[1], touch.data);
          last = d->time;
          for (int i = 0; i < 4; i++)
            d->ctrl[a[i]] =
                model.limit(held[i], motors.velocity[i], caps[i], speed);
        }
      }
      if (due(joint))
        publish(all, links, jp, false);
      Odom o;
      o.header.stamp = c.clock;
      o.header.frame_id = "world";
      o.child_frame_id = "base_link";
      auto &p = o.pose.pose;
      xyz(p.position, d->site_xpos + 3 * site);
      double q[4];
      mju_mat2Quat(q, d->site_xmat + 9 * site);
      p.orientation.w = q[0];
      xyz(p.orientation, q + 1);
      xyz(o.twist.twist.linear, vel);
      xyz(o.twist.twist.angular, gyro);
      if (due(odom))
        op->publish(o);
      if (due(tf)) {
        geometry_msgs::msg::TransformStamped t;
        t.header = o.header;
        t.child_frame_id = o.child_frame_id;
        t.transform.rotation = p.orientation;
        xyz(t.transform.translation, d->site_xpos + 3 * site);
        broadcaster.sendTransform(t);
      }
      if (sense && due(imu)) {
        Imu x;
        x.header.stamp = c.clock;
        x.header.frame_id = "imu_link";
        x.orientation = p.orientation;
        xyz(x.angular_velocity, gyro);
        xyz(x.linear_acceleration, acc);
        ip->publish(x);
      }
    }
    if (render.joinable() && due(fps))
      viewer.snapshot(m, d);
    if (replay && pulse_x != 0.)
      d->qfrc_applied[forward_v] =
          step >= pulse_start && step < pulse_start + hz / 50 ? pulse_x : 0.;
    if (replay && pulse != 0.)
      d->qfrc_applied[vertical_v] =
          step >= pulse_start && step < pulse_start + hz / 50 ? pulse : 0.;
    mj_step(m, d);
    if(replay){
      const auto R=d->site_xmat+9*site;
      sums[0]+=.25*(R[0]*acc[0]+R[2]*acc[2]);
      sums[1]+=.25*(R[6]*acc[0]+R[8]*acc[2]);
      for(int l=0;l<4;l++) sums[l+2]+=.25*d->actuator_force[a[l]];
    }
    std::this_thread::sleep_until(
        start + nanoseconds((int64_t)((step + 1) * 1e9 / hz / factor)));
  }
  viewer.running = false;
  if (render.joinable())
    render.join();
  mj_deleteData(d);
  mj_deleteModel(m);
}
