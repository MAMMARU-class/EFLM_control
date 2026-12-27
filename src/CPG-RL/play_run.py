"""Loop the latest saved CPG running policy in MuJoCo."""
import argparse
import csv
from collections import deque
from pathlib import Path
import time

import mujoco
import numpy as np
import torch
from stable_baselines3 import PPO

from run_env import MAX_OMEGA, RunEnv

ROOT = Path(__file__).resolve().parent


class PlaybackDashboard:
    """Opaque figures occupy the column beside the square robot view."""

    def __init__(self, env):
        self.env = env
        self.step_count = 0
        self.times = deque(maxlen=500)
        self.series = [[deque(maxlen=500) for _ in labels] for _, labels in self.specs()]
        self.figures = []
        colors = ((.85, .20, .18), (.12, .38, .82))
        for title, labels in self.specs():
            figure = mujoco.MjvFigure()
            mujoco.mjv_defaultFigure(figure)
            figure.title = title
            figure.xlabel = 'time (s)'
            figure.flg_legend = 1
            figure.flg_extend = 0
            figure.figurergba[:] = (.96, .96, .96, 1.)
            figure.panergba[:] = (.91, .92, .94, 1.)
            figure.textrgb[:] = (.08, .08, .10)
            figure.gridrgb[:] = (.55, .55, .58)
            for index, label in enumerate(labels):
                figure.linename[index] = label
                figure.linergb[index] = colors[index]
            self.figures.append(figure)
        self.joints = [[env.model.joint(f'{side}_{joint}') for joint in ('hip','knee')]
                       for side in ('left','right')]

    @staticmethod
    def specs():
        return (
            ('CPG omega (rad/s)', ('Left leg','Right leg')),
            ('CPG amplitude r', ('Left leg','Right leg')),
            ('Left joint angle (deg)', ('Left hip','Left knee')),
            ('Right joint angle (deg)', ('Right hip','Right knee')),
            ('Left joint torque (Nm)', ('Left hip','Left knee')),
            ('Right joint torque (Nm)', ('Right hip','Right knee')),
        )

    def reset(self):
        self.step_count = 0
        self.times.clear()
        for group in self.series:
            for line in group:
                line.clear()

    def update(self, viewer):
        env, data = self.env, self.env.data
        self.times.append(float(data.time))
        values = [
            tuple(2*np.pi*env.freq),
            tuple(env.r),
        ]
        for joints in self.joints:
            values.append(tuple(np.degrees(data.qpos[j.qposadr[0]]
                                           +(env.offset[index] if index < 2 else 0.))
                                for index, j in enumerate(joints)))
        for joints in self.joints:
            values.append(tuple(data.qfrc_actuator[j.dofadr[0]] for j in joints))
        for group, current in zip(self.series, values):
            for line, value in zip(group, current):
                line.append(float(value))
        self.step_count += 1
        if self.step_count % 5:
            return
        times = np.asarray(self.times)
        for figure, group in zip(self.figures, self.series):
            for index, line in enumerate(group):
                figure.linepnt[index] = len(times)
                figure.linedata[index, :2*len(times)] = np.column_stack((times, line)).ravel()
            figure.range[0, :] = (times[0], max(times[-1], times[0]+.01))
        self.figures[0].range[1, :] = (0., MAX_OMEGA)
        self.figures[1].range[1, :] = (0., 2.2)
        for first, second in ((2, 3), (4, 5)):
            samples = np.concatenate([np.asarray(line) for group in self.series[first:second+1]
                                      for line in group])
            low, high = float(np.min(samples)), float(np.max(samples))
            margin = max(1., .08*(high-low))
            limits = (low-margin, high+margin)
            for figure in self.figures[first:second+1]:
                figure.range[1, :] = limits
        viewport = viewer.viewport
        robot_width = min(viewport.height, max(1, viewport.width-360))
        width = viewport.width-robot_width
        left = viewport.left+robot_width
        count = len(self.figures)
        panels = []
        for index, figure in enumerate(reversed(self.figures)):
            bottom = viewport.bottom+round(index*viewport.height/count)
            top = viewport.bottom+round((index+1)*viewport.height/count)
            panels.append((mujoco.MjrRect(left, bottom, width, top-bottom), figure))
        viewer.set_figures(panels)


def latest_checkpoint():
    local = ROOT / "checkpoint"
    checkpoints = [path for path in local.glob("ppo_*.zip")
                   if path.stem[4:].isdigit()]
    if checkpoints:
        return max(checkpoints, key=lambda path: int(path.stem[4:]))
    runs = ROOT / "runs_cpg"
    if not runs.exists():
        raise FileNotFoundError(f"No training folder found: {runs}")
    # Timestamp-named runs sort by training start time.
    for run in sorted((p for p in runs.iterdir() if p.is_dir()), reverse=True):
        checkpoints = [
            p for p in run.glob("ppo_*.zip")
            if p.stem.removeprefix("ppo_").isdigit()
        ]
        final = run / "final.zip"
        candidates = checkpoints + ([final] if final.is_file() else [])
        if candidates:
            return max(candidates, key=lambda p: p.stat().st_mtime_ns)
    raise FileNotFoundError(f"No saved PPO checkpoint found under {runs}")


def recorded_target(checkpoint):
    monitor = checkpoint.parent / "monitor.csv"
    target = 0.5
    if monitor.exists():
        with monitor.open(encoding="utf-8") as stream:
            rows = csv.DictReader(line for line in stream if not line.startswith("#"))
            for row in rows:
                try:
                    target = max(0.5, float(row["target"]))
                except (KeyError, TypeError, ValueError):
                    continue
    return target


def replay(env, agent, target, episodes=None, viewer=None, dashboard=None):
    episode = 0
    while episodes is None or episode < episodes:
        observation, _ = env.reset(seed=42, options={"target": target})
        env.cap = target
        episode += 1
        observation = policy_observation(agent, observation)
        total_reward = 0.0
        if viewer is not None:
            dashboard.reset()
            viewer.sync()
        while viewer is None or viewer.is_running():
            started = time.perf_counter()
            previous_time = env.data.time
            action, _ = agent.predict(observation, deterministic=True)
            action = np.pad(action, (0, env.action_space.shape[0] - len(action)))
            observation, reward, terminated, truncated, info = env.step(action)
            observation = policy_observation(agent, observation)
            total_reward += reward
            if viewer is not None:
                viewport = viewer.viewport
                robot_width = min(viewport.height, max(1, viewport.width-360))
                graph_width = viewport.width-robot_width
                fovy = np.deg2rad(env.model.vis.global_.fovy)
                camera_offset = (graph_width/viewport.height * viewer.cam.distance
                                 * np.tan(fovy/2))
                viewer.cam.lookat[:] = (env.data.body("body").xpos
                                        + np.array([camera_offset, 0., 0.]))
                dashboard.update(viewer)
                viewer.sync()
                delay = env.data.time - previous_time - (time.perf_counter() - started)
                time.sleep(max(0.0, delay))
            if terminated or truncated:
                print(f"episode={episode} time={env.data.time:.2f}s "
                      f"target={target:.2f} speed={info['speed']:.2f}m/s "
                      f"end={info['reason'] or 'timeout'} reward={total_reward:.2f}",
                      flush=True)
                break
        if viewer is not None and not viewer.is_running():
            return


def policy_observation(agent, observation):
    if hasattr(agent.observation_space, "spaces"):
        actor_size = agent.observation_space.spaces["actor"].shape[0]
        return {"actor": observation["actor"][:actor_size],
                "critic_extra": observation["critic_extra"]}
    actor = observation["actor"][:24]
    return np.r_[actor[0], observation["critic_extra"], actor[1:]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", type=float, help="Target speed in m/s.")
    parser.add_argument("--episodes", type=int, help="Default: replay indefinitely.")
    parser.add_argument("--headless", action="store_true", help="Replay without a window.")
    args = parser.parse_args()
    if args.episodes is not None and args.episodes < 1:
        parser.error("--episodes must be positive")
    if args.target is not None and (not .5 <= args.target < float("inf")):
        parser.error("--target must be finite and at least 0.5 m/s")
    try:
        checkpoint = latest_checkpoint()
    except FileNotFoundError as error:
        parser.error(str(error))
    torch.set_num_threads(1)
    agent = PPO.load(checkpoint, device="cpu")
    target = args.target if args.target is not None else recorded_target(checkpoint)
    print(f"Checkpoint: {checkpoint}\nTarget: {target:.2f} m/s", flush=True)
    env = RunEnv()
    try:
        if args.headless:
            replay(env, agent, target, args.episodes)
        else:
            import mujoco.viewer
            env.reset(options={"target": target})
            with mujoco.viewer.launch_passive(env.model, env.data,
                                              show_left_ui=False,
                                              show_right_ui=False) as viewer:
                viewer.cam.distance = 1.15
                viewer.cam.azimuth = 90
                viewer.cam.elevation = -10
                replay(env, agent, target, args.episodes, viewer,
                       PlaybackDashboard(env))
    except KeyboardInterrupt:
        pass
    finally:
        env.close()


if __name__ == "__main__":
    main()
