"""Run with /usr/bin/python3 SLIP_test/main.py. Space pauses, R restarts."""
import argparse
from pathlib import Path
import json
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from model_reference import reference
from slip import Config, plan

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=8.)
    parser.add_argument("--speed", type=float, default=1.)
    parser.add_argument("--stiffness", type=float, default=6000.)
    parser.add_argument("--export", action="store_true", help="Save GIF, PNG, JSON and NPZ, then exit.")
    parser.add_argument("--replay", action="store_true", help="Replay the exported trajectory without replanning.")
    args = parser.parse_args()
    if not (np.isfinite([args.seconds,args.speed,args.stiffness]).all()
            and args.seconds > 0 and args.speed > 0 and args.stiffness > 0):
        parser.error("Parameters must be finite and positive")
    ref = reference()
    c = Config(ref["mass"], duration=args.seconds, speed=args.speed, stiffness=args.stiffness,
               max_hip_length=ref["max_hip_to_foot_m"],
               com_offset_x=ref["com_from_hip_m"][0],
               com_offset_z=ref["com_from_hip_m"][2])
    if args.replay:
        with np.load(ROOT/"output/trajectory.npz") as archive:
            data = dict(archive)
    else:
        data = plan(c)
    # Both feet contact at the initial instant, then the left leg starts its swing.
    data["contact"][0] = True
    t, state = data["time"], data["state"]
    print(json.dumps(ref, indent=2))
    com_leg_lengths = np.linalg.norm(state[:,:2][:,None,:]-data["feet"],axis=2)
    stance_lengths = com_leg_lengths[data["contact"]]
    touchdown_indices = np.flatnonzero(
        np.diff(data["contact"].astype(int),axis=0).max(axis=1)>0)+1
    steady_touchdowns = t[touchdown_indices]
    steady_touchdowns = steady_touchdowns[steady_touchdowns>t[-1]/2]
    step_interval = float(np.diff(steady_touchdowns).mean())
    report = dict(mean_step_interval_s=step_interval,
                  same_leg_cycle_s=2*step_interval,
                  min_stance_length_m=float(stance_lengths.min()),
                  max_compression_m=float(c.length-stance_lengths.min()),
                  flights=len(data["flights"]), distance_m=float(state[-1,0]),
                  min_com_height_m=float(state[:,1].min()),
                  energy_change_range_J=float(np.ptp(data["energy"])),
                  initial_vx=0., initial_vz=c.initial_vz,
                  max_hip_length_m=float(data["hip_lengths"].max()),
                  max_com_height_m=float(state[:,1].max()),
                  initial_tilt_rad=c.initial_tilt,
                  nominal_leg_length_m=c.length, stiffness_N_m=c.stiffness)
    print(json.dumps(report, indent=2))
    fig = plt.figure(figsize=(11,7))
    grid = fig.add_gridspec(3, 2, height_ratios=[3,1,1])
    view = fig.add_subplot(grid[0,:])
    height = fig.add_subplot(grid[1,0])
    speed = fig.add_subplot(grid[1,1])
    phase = fig.add_subplot(grid[2,0])
    energy = fig.add_subplot(grid[2,1])
    view.set_aspect("equal")
    view.set_ylim(-.03,.62)
    view.set_xlabel("Forward position [m]")
    view.set_ylabel("Height [m]")
    view.axhline(0,color="black")
    mass, = view.plot([],[],"ko",ms=13,label="Point mass")
    hip, = view.plot([],[],"kx",ms=8,label="Hip reference")
    trail, = view.plot([],[],color=".6",lw=1)
    legs = [view.plot([],[],color=color,lw=2.5,label=label)[0]
            for color,label in [("tab:blue","Left"),("tab:orange","Right")]]
    feet = [view.plot([],[],"o",color=color,ms=6)[0] for color in ["tab:blue","tab:orange"]]
    text = view.text(.02,.94,"",transform=view.transAxes)
    view.legend(loc="upper right",ncol=2,fontsize=8)
    height.plot(t,state[:,1]);height.set_ylabel("COM z [m]")
    speed.plot(t,state[:,2]);speed.axhline(c.speed,color=".6",ls="--")
    speed.set_ylabel("vx [m/s]")
    phase.step(t,data["contact"][:,0].astype(int),where="post",label="Left")
    phase.step(t,data["contact"][:,1].astype(int)+1.3,where="post",label="Right")
    phase.set_yticks([0,1,1.3,2.3],["L swing","L stance","R swing","R stance"])
    for a,b in data["flights"]:
        phase.axvspan(a,b,color="green",alpha=.16)
    energy.plot(t,data["energy"]-data["energy"][0])
    energy.set_ylabel("Energy change [J]")
    cursors=[]
    for ax in [height,speed,phase,energy]:
        ax.set_xlabel("Time [s]")
        ax.grid(alpha=.2)
        cursors.append(ax.axvline(0,color="red",lw=.8))
    stride=max(1,round(1/30/c.sample_dt))
    indices=np.arange(0,len(t),stride)
    def draw(frame):
        i=int(indices[frame])
        com=state[i,:2]
        mass.set_data([com[0]],[com[1]])
        offset=np.asarray(ref["com_from_hip_m"])[[0,2]]
        hip.set_data([com[0]-offset[0]],[com[1]-offset[1]])
        for leg in range(2):
            foot=data["feet"][i,leg]
            legs[leg].set_data([com[0],foot[0]],[com[1],foot[1]])
            legs[leg].set_linestyle("-" if data["contact"][i,leg] else "--")
            feet[leg].set_data([foot[0]],[foot[1]])
        trail.set_data(state[max(0,i-400):i+1,0],state[max(0,i-400):i+1,1])
        view.set_xlim(com[0]-.5,com[0]+.65)
        mode="FLIGHT" if not data["contact"][i].any() else "STANCE"
        text.set_text(f"t = {t[i]:.2f} s    {mode}")
        for cursor in cursors:cursor.set_xdata([t[i],t[i]])
    animation=FuncAnimation(fig,draw,frames=len(indices),interval=1000/30,repeat=False)
    def key(event):
        if event.key==" ": 
            if getattr(animation,"paused",False):animation.resume();animation.paused=False
            else:animation.pause();animation.paused=True
        if event.key=="r":
            animation.frame_seq=animation.new_frame_seq()
    fig.canvas.mpl_connect("key_press_event",key)
    fig.tight_layout()
    if args.export:
        output=ROOT/"output"
        output.mkdir(exist_ok=True)
        animation.save(output/"slip.gif",writer=PillowWriter(fps=30))
        draw(min(40,len(indices)-1))
        fig.savefig(output/"overview.png",dpi=150)
        np.savez(output/"trajectory.npz",**{k:v for k,v in data.items() if k!="contacts"})
        (output/"report.json").write_text(json.dumps(dict(reference=ref,simulation=report),indent=2))
        plt.close(fig)
    else:
        plt.show()


if __name__=="__main__":
    main()
