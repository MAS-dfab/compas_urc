"""Force feedback: read the force at the TCP, press down with force mode, and probe a surface.

1. Watch: prints the force at the TCP for a few seconds. Push the tool by hand
   (carefully) to see the numbers change.
2. Press (time based): the robot pushes down along base z until it presses with
   FORCE N on what is under the tool, keeps pressing for PRESS_TIME s, then goes
   back up. In sand the tool keeps sinking while it presses: the lowest height
   is the surface plus how far it sank (compaction).
3. Probe (force based, "move until FORCE N"): the same force mode, but the PC
   watches the force and ends it as soon as the tool touches, then goes back up.
   The height where it stopped is where the surface is. It probes PROBE_OFFSET mm
   next to the start, so it does not land in the spot pressed in step 2.

Before running:
- jog the tool about 10-20 mm above a surface it may press on (e.g. sand),
- the tool must touch nothing when the sensor is zeroed at the start,
- if there is nothing under the tool it moves down at most
  SPEED_LIMIT * PRESS_TIME = 30 mm (step 2) or SPEED_LIMIT * MAX_PROBE_TIME = 30 mm (step 3),
  then stops and goes back up.
e-Series only (built-in force/torque sensor).
"""
import time

from compas.geometry import Frame

import compas_urc as urc

IP_ADDRESS = "192.168.10.10"  # or "127.0.0.1"

WATCH_TIME = 5.0     # s, step 1
FORCE = 10.0         # N, how hard to press down
SPEED_LIMIT = 10.0   # mm/s, how fast it may move down to reach the force
PRESS_TIME = 3.0     # s, how long force mode stays on
SPEED = 50.0         # mm/s, for the move back up
ACCEL = 100.0        # mm/s2

PROBE_OFFSET = 30.0     # mm along base x from the start, step 3 probes there
PROBE_THRESHOLD = 0.8   # stop when Fz reaches this share of FORCE (force mode slows down close to FORCE)
MAX_PROBE_TIME = 3.0    # s, stop probing after this time even without contact


def force_line(force, frame):
    fx, fy, fz = force[:3]
    return "z {:7.1f} mm   Fz {:6.1f} N   |F| {:5.1f} N".format(frame.point.z, fz, (fx * fx + fy * fy + fz * fz) ** 0.5)


if __name__ == "__main__":
    ur = urc.URClient(IP_ADDRESS)
    ur.connect()
    print("Connected to controller {}.{}".format(*ur.controller_version[:2]))

    try:
        start = ur.send_and_wait(urc.GetFrame())
        print("Start TCP at", start.point)

        # zero the sensor while the tool touches nothing, so the tool weight is not counted
        ur.send_and_wait(urc.ZeroForceSensor())

        # 1. watch: read the live force (immediate = from the robot state, no waiting in the queue)
        print("\n1. Watching the force for {:.0f} s".format(WATCH_TIME))
        end = time.time() + WATCH_TIME
        while time.time() < end:
            force = ur.send(urc.GetForce(immediate=True)).result()
            frame = ur.send(urc.GetFrame(immediate=True)).result()
            print(force_line(force, frame))
            time.sleep(0.2)

        # 2. press: compliant along base z, pressing down (-z) with FORCE N
        print("\n2. Pressing down with {:.0f} N for {:.0f} s".format(FORCE, PRESS_TIME))
        task_frame = Frame(start.point, [1, 0, 0], [0, 1, 0])  # base orientation at the start point
        ur.send(urc.ForceMode(task_frame, "z", -FORCE, SPEED_LIMIT))
        ur.send(urc.WaitTime(PRESS_TIME))   # force mode pushes while the program waits
        done = ur.send(urc.EndForceMode())
        ur.send(urc.MoveToFrame(start, SPEED, ACCEL))  # back up to the start

        log = []  # (time, z, Fz) while pressing
        t0 = time.time()
        while not done.done:
            force = ur.send(urc.GetForce(immediate=True)).result()
            frame = ur.send(urc.GetFrame(immediate=True)).result()
            log.append((time.time() - t0, frame.point.z, force[2]))
            print(force_line(force, frame))
            time.sleep(0.1)
        ur.wait_all()

        if log:
            lowest = min(log, key=lambda row: row[1])
            print("\nLowest TCP height {:.1f} mm, Fz there {:.1f} N".format(lowest[1], lowest[2]))
            print("Went down {:.1f} mm from the start".format(start.point.z - lowest[1]))

        # 3. probe: force mode until the tool touches. The robot waits at WaitForResume
        # with force mode on; the PC calls resume() as soon as Fz is high enough (or too much time passed)
        print("\n3. Probing {:.0f} mm next to the start, until Fz reaches {:.0f} N".format(PROBE_OFFSET, PROBE_THRESHOLD * FORCE))
        probe_start = start.translated([PROBE_OFFSET, 0, 0])
        ur.send(urc.MoveToFrame(probe_start, SPEED, ACCEL))
        ur.send(urc.ForceMode(Frame(probe_start.point, [1, 0, 0], [0, 1, 0]), "z", -FORCE, SPEED_LIMIT))
        ur.send(urc.WaitForResume())        # the robot keeps going down until the PC says go on
        ur.send(urc.EndForceMode())
        ur.send(urc.MoveToFrame(probe_start, SPEED, ACCEL))  # back up
        ur.send(urc.MoveToFrame(start, SPEED, ACCEL))

        while not ur.waiting:               # wait until force mode is on and the robot waits at WaitForResume
            time.sleep(0.01)
        t0 = time.time()
        touched = False
        while time.time() - t0 < MAX_PROBE_TIME:
            force = ur.send(urc.GetForce(immediate=True)).result()
            if force[2] >= PROBE_THRESHOLD * FORCE:   # the surface pushes back up: +Fz
                touched = True
                break
            time.sleep(0.01)
        elapsed = time.time() - t0
        contact = ur.send(urc.GetFrame(immediate=True)).result()
        ur.resume()                         # end force mode, go back up
        ur.wait_all()

        if touched:
            print("Touched after {:.2f} s at height {:.1f} mm ({:.1f} mm below the probe start), Fz {:.1f} N".format(
                elapsed, contact.point.z, probe_start.point.z - contact.point.z, force[2]))
        else:
            print("Nothing touched within {:.0f} s (went down to {:.1f} mm)".format(MAX_PROBE_TIME, contact.point.z))
        ur.close()
        print("done")

    except KeyboardInterrupt:
        ur.abort()
        print("aborted")
