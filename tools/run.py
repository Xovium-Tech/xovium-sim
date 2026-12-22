#!/usr/bin/env python3
"""Run the RC Cessna with a local controller or an isolated PX4 SITL instance."""
import argparse
import os
import math
from pathlib import Path
import signal
import subprocess as sp
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
PREFIX = ROOT.parent / "xovium"
PX4 = Path(os.getenv("PX4_BUILD", PREFIX / "px4/source/build/px4_sitl_default")).resolve()
UE = Path(os.getenv("UE_ROOT", PREFIX / "simulation/unreal-engine/engine")).resolve()
PROJECT = ROOT / "viewer/XoviumView.uproject"
DEFAULT_TERRAIN = PREFIX / "shared/worlds/dynamic_terrain/terrain.json"
if not DEFAULT_TERRAIN.is_file():
    DEFAULT_TERRAIN = ROOT.parent / "dynamic-terrain-headless/examples/terrain.json"


def cli():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="internal takeoff and orbit controller (default)")
    mode.add_argument("--px4", action="store_true", help="launch PX4 SITL")
    p.add_argument("--takeoff", action="store_true", help="request automatic takeoff on the local SITL instance")
    p.add_argument("--qgc", action="store_true", help="enable PX4 telemetry to local QGC")
    p.add_argument("--instance", type=int, default=42)
    p.add_argument("--seconds", type=float, default=0, help="simulation duration (0 = continuous)")
    p.add_argument("--speed", type=float, default=1, help="wall speed factor (0 = unpaced)")
    p.add_argument("--hz", type=int, choices=[250, 500, 1000], default=500)
    p.add_argument("--wind", nargs=3, type=float, default=(0, 0, 0), metavar=("N", "E", "D"))
    p.add_argument("--csv", type=Path, help="write the 250 Hz state history")
    p.add_argument("--terrain", type=Path, nargs="?", const=DEFAULT_TERRAIN,
                   metavar="FILE", help="stream missing tiles from the sources in terrain.json")
    p.add_argument("--terrain-cache", type=Path, metavar="DIR", help="private tile cache (default .cache/terrain)")
    p.add_argument("--terrain-offline", action="store_true", help="use only cached tiles, disable all tile downloads")
    view = p.add_mutually_exclusive_group()
    view.add_argument("--headless", action="store_true", help="no engine process (default)")
    view.add_argument("--unreal", action="store_true", help="start Unreal in a window")
    view.add_argument("--nullrhi", action="store_true", help="run Unreal without a GPU for integration tests")
    view.add_argument("--offscreen", action="store_true", help="run Unreal with Vulkan offscreen")
    p.add_argument("--fps", type=int, default=60, help="Unreal frame cap (1..240)")
    p.add_argument("--screenshot", type=Path, help="save a PNG from Unreal")
    p.add_argument("--shot-at", type=float, help="simulation time of screenshot, default 5 s or 23 s with --takeoff")
    args = p.parse_args()
    if not args.terrain and (args.terrain_cache or args.terrain_offline):
        p.error("--terrain-cache and --terrain-offline require --terrain")
    if not 1 <= args.fps <= 240:
        p.error("--fps must be 1..240")
    if not (0 <= args.seconds <= 86400 and (args.speed == 0 or .01 <= args.speed <= 1000)):
        p.error("duration or speed out of range")
    if not all(map(math.isfinite, args.wind)):
        p.error("wind must be finite")
    if args.shot_at is not None and (not args.screenshot or not 0 <= args.shot_at < (args.seconds or math.inf)):
        p.error("--shot-at requires --screenshot and a time inside the simulation")
    if args.shot_at is None:
        args.shot_at = 23 if args.takeoff else 5
    if args.screenshot and args.seconds and args.shot_at >= args.seconds:
        p.error("use --shot-at inside the simulation time")
    if args.screenshot and not (args.unreal or args.offscreen):
        p.error("--screenshot requires --unreal or --offscreen")
    if not args.px4 and (args.takeoff or args.qgc):
        p.error("--takeoff and --qgc require --px4")
    if args.takeoff and args.seconds and args.seconds < 40:
        p.error("allow at least 40 seconds for SITL startup and takeoff")
    if not 0 <= args.instance <= 254:
        p.error("instance must be 0..254")
    return args


def px4_startup(run, args):
    source = PX4 / "etc/init.d-posix"
    if not (source / "airframes/1030_gazebo-classic_plane").is_file():
        raise RuntimeError(f"PX4 v1.16 SITL build needed at {PX4} (set PX4_BUILD)")
    lines = (source / "rcS").read_text().splitlines()
    airframe = (ROOT / 'px4/airframe.sh').read_text()
    if args.takeoff:
        airframe += "\nparam set COM_RC_IN_MODE 4\nparam set NAV_DLL_ACT 0\n"
    edits = {
        '\t. "$autostart_file"': '\t. "$autostart_file"\n' + airframe,
        'uxrce_dds_client start -t udp -h 127.0.0.1 -p $uxrce_dds_port $uxrce_dds_ns': '# no DDS',
        '. px4-rc.mavlink': ('mavlink start -x -u $((18570+px4_instance)) -o 14550 -t 127.0.0.1 -r 4000000'
                             if args.qgc else '# no UDP telemetry'),
    }
    for old, new in edits.items():
        if lines.count(old) != 1:
            raise RuntimeError(f"unsupported PX4 rcS layout at {old!r}, expected v1.16")
        lines[lines.index(old)] = new
    startup = run / 'rcS-xovium'
    startup.write_text('\n'.join(lines) + '\n')
    env = {k: v for k, v in os.environ.items() if not k.startswith('PX4_')}
    # Some SITL binaries link libgz-msgs even in MAVLink-only mode. Prevent
    # auto-discovery of incompatible descriptor versions in /usr/share/gz.
    (run / 'share/gz/protos').mkdir(parents=True)
    env['GZ_MSGS_INSTALL_PREFIX'] = str(run)
    env.update(PX4_SIM_MODEL="xovium_cessna", PX4_SIMULATOR="xovium",
               PX4_SYS_AUTOSTART="1030", PX4_SIM_HOST_ADDR="127.0.0.1",
               PX4_SIM_SPEED_FACTOR=f"{args.speed or 1:f}")
    command = [PX4 / 'bin/px4', PX4 / 'etc', '-i', str(args.instance), '-w', run, '-s', startup, '-d']
    return command, env


def wait_ready(child, path, token, timeout):
    deadline = time.monotonic() + timeout
    with path.open(errors="replace") as log:
        while time.monotonic() < deadline:
            for line in log:
                if token in line:
                    return
            if child.poll() is not None:
                break
            time.sleep(.05)
    detail = ""
    if path.name == "sim.log":
        detail = " ".join(path.read_text(errors="replace").splitlines()[-1:])
    raise RuntimeError(f"{detail} did not receive {token}, see {path}".strip())


def stop_child(child, timeout=6):
    if child.poll() is not None:
        return
    try:
        os.killpg(child.pid, signal.SIGTERM)
        child.wait(timeout=timeout)
    except sp.TimeoutExpired:
        os.killpg(child.pid, signal.SIGKILL)
        child.wait()
    except ProcessLookupError:
        child.wait()


def launch(args, run, children):
    def spawn(name, command, env=None):
        with (run / (name + ".log")).open('a') as log:
            child = sp.Popen(command, cwd=run, stdout=log, stderr=sp.STDOUT, env=env, start_new_session=True)
        children[name] = child
        if name == 'px4':
            print(f"PX4 SITL pid={child.pid}", flush=True)
        return child

    px4 = px4_startup(run, args) if args.px4 else None
    sim = [ROOT / "build/xovium-sim", "--px4" if args.px4 else "--demo",
           "--instance", str(args.instance), "--seconds", str(args.seconds),
           "--speed", str(args.speed), "--hz", str(args.hz), "--wind", *map(str, args.wind)]
    if args.terrain:
        if not args.terrain.is_file():
            raise RuntimeError(f"missing terrain config: {args.terrain}")
        sim.extend(["--terrain", args.terrain.resolve()])
        sim.extend(["--terrain-cache", (args.terrain_cache or ROOT / ".cache/terrain").resolve()])
        if args.terrain_offline:
            sim.append("--terrain-offline")
    if args.csv:
        if args.csv.exists() or args.csv.is_symlink():
            raise RuntimeError(f"CSV file already exists: {args.csv}")
        sim.extend(["--csv", args.csv.resolve()])
    if args.unreal or args.nullrhi or args.offscreen:
        mode = ["-nullrhi"] if args.nullrhi else [
            "-vulkan", "-RenderOffscreen" if args.offscreen else "-windowed", "-ResX=1440", "-ResY=810"
        ]
        mode.append(f"-XoviumFPS={args.fps}")
        if args.screenshot:
            path = args.screenshot.resolve()
            if path.exists() or path.suffix.lower() != '.png':
                raise RuntimeError("supply a new .png screenshot path")
            mode.extend([f"-XoviumShot={path}", f"-XoviumShotAt={args.shot_at}"])
        view = run / 'pose.shm'
        sim.extend(["--view-file", view])
        if args.terrain:
            mode.append(f"-XoviumTerrain={view}.terrain")
        ue = spawn("view", [UE / "Engine/Binaries/Linux/UnrealEditor", PROJECT, "/Engine/Maps/Entry",
                            "-game", "-unattended", "-nosound", "-nosplash", "-stdout", "-FullStdOutLogOutput",
                            f"-XoviumPose={view}", *mode])
        wait_ready(ue, run / "view.log", "XOVIUM_VIEW_READY", 300)

    core = spawn("sim", sim)
    if px4:
        wait_ready(core, run / "sim.log", "LISTENING ", 120 if args.terrain else 10)
        spawn('px4', *px4)

    takeoff_at = None
    position_at = None
    next_probe = 10
    confirmed = False
    restart_at = None
    retry_delay = .5
    boot_time = 0.
    takeoff_interrupted = False

    def restart_px4():
        nonlocal restart_at, retry_delay, position_at, takeoff_interrupted
        if restart_at is not None:
            return
        # PX4 v1.16 may still be polling its closed socket. Only replace our own child.
        stop_child(children['px4'], timeout=2)
        position_at = None
        if takeoff_at is not None and not confirmed:
            takeoff_interrupted = True
            print("PX4 takeoff interrupted. No automatic re-arm or repeat command.", flush=True)
        restart_at = time.monotonic() + retry_delay
        print(f"PX4 restarting in {retry_delay:g} s. Physics paused.", flush=True)
        retry_delay = min(5., 2 * retry_delay)

    def px4_command(module, *values):
        if children['px4'].poll() is not None:
            return None
        with (run / 'commands.log').open('a') as errors:
            try:
                result = sp.run([PX4 / ('bin/px4-' + module), '--instance', str(args.instance), *values],
                                timeout=10, cwd=run, env=px4[1], text=True, stdout=sp.PIPE, stderr=errors)
            except sp.TimeoutExpired:
                restart_px4()
                return None
            errors.write(result.stdout)
            if children['px4'].poll() is not None:
                return None
            return result

    with (run / "sim.log").open() as log:
        while True:
            finished = core.poll() is not None
            for line in log:
                print(line.rstrip(), flush=True)
                if px4 and line.startswith('PX4 DISCONNECTED '):
                    boot_time = int(line.split('time_us=')[1].split()[0]) / 1e6
                    next_probe = boot_time + 10
                    if not finished:
                        restart_px4()
                if line.startswith('PX4 LOCKSTEP'):
                    retry_delay = .5
                if args.takeoff and not confirmed and line.startswith('SIM t='):
                    seconds = float(line.split()[1][2:])
                    last_height = float(line.split()[2].split('=')[1])
                    if takeoff_interrupted:
                        # Observe a manually resumed climb, never reissue the command.
                        confirmed = seconds - takeoff_at >= 15 and last_height >= 10 and 'armed=1' in line
                        continue
                    if takeoff_at is None and seconds >= next_probe:
                        if position_at is None:
                            data = px4_command('listener', 'vehicle_global_position', '-n', '1')
                            if data is None:
                                continue
                            fields = {line.strip() for line in data.stdout.splitlines()}
                            if data.returncode == 0 and {'alt_valid: True', 'lat_lon_valid: True'} <= fields:
                                position_at = seconds
                            next_probe = seconds + 2
                        elif seconds >= position_at + 2:
                            takeoff_at = seconds
                            command = px4_command('commander', 'takeoff')
                            if command is not None:
                                command.check_returncode()
                        if seconds - boot_time > 50 and takeoff_at is None:
                            raise RuntimeError("PX4 failed to establish a global origin")
                    elif takeoff_at and seconds - takeoff_at >= 15:
                        if last_height < 10 or "armed=1" not in line:
                            raise RuntimeError("PX4 did not sustain the climb, inspect the session logs")
                        confirmed = True
            if finished:
                if core.returncode:
                    raise RuntimeError(f"simulation failed, see {run}/sim.log")
                if args.takeoff and not confirmed:
                    raise RuntimeError("takeoff not confirmed")
                if 'view' in children:
                    wait_ready(children['view'], run / 'view.log', 'XOVIUM_POSE time_us=', 5)
                    if args.terrain:
                        wait_ready(children['view'], run / 'view.log', 'XOVIUM_TERRAIN_READY', 15)
                if args.screenshot:
                    deadline = time.monotonic() + 5
                    while not args.screenshot.is_file():
                        if time.monotonic() > deadline:
                            raise RuntimeError("Unreal did not capture the requested screenshot")
                        time.sleep(.05)
                break
            if 'view' in children and children['view'].poll() is not None:
                raise RuntimeError(f"view exited, see {run}/view.log")
            if px4 and children['px4'].poll() is not None:
                if restart_at is None:
                    restart_px4()
                elif time.monotonic() >= restart_at and core.poll() is None:
                    work = Path(tempfile.mkdtemp(prefix="px4-restart-", dir=run))
                    px4 = px4_startup(work, args)
                    spawn('px4', *px4)
                    restart_at = None
            time.sleep(.02)


def main():
    args = cli()
    (ROOT / 'runs').mkdir(exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix='cessna-', dir=ROOT / 'runs'))
    print(f"Session {run}", flush=True)
    children = {}
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        launch(args, run, children)
    finally:
        for child in reversed(list(children.values())):
            stop_child(child)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError, sp.SubprocessError) as error:
        sys.exit(f"xovium: {error}")
