#!/usr/bin/env python3
"""Export the mission executed in a recorded dive.

Reads the COLA2 captain mission (/sparus2/captain/mission, XML) and the NED
origin of the navigation from the main bag of a mission folder and writes
the mission to an XML file that IQUAview and the COLA2 captain can load
(both use the same <mission><version>2.0</version> format).

Optionally writes a ROS parameter file that aligns the COLA2 simulator with
the recorded dive: same NED origin, vehicle starting at the surface close to
the first waypoint, and a flat simulated seafloor at the mean depth measured
during the dive.

Usage:
  export_mission.py MISSION_DIR OUT.xml [--max-legs N] [--max-park S]
                    [--keep-actions] [--sim-params OUT.yaml]
"""

import argparse
import math
import sys
import xml.etree.ElementTree as ET

import numpy as np

from maris_dataviz.common import geodetic_to_ned, main_bag, read_first_messages, seafloor_samples

MISSION_TOPIC = '/sparus2/captain/mission'
NAV_TOPIC = '/sparus2/navigator/navigation'


def fnum(node, tag, default=None):
    text = node.findtext(tag)
    return float(text) if text not in (None, '') else default


def trim(root, max_legs, max_park, keep_actions):
    """Keep the steps up to the max_legs-th section, cap park times and
    drop the per-step actions (services of payload drivers that do not
    exist in simulation; each missing service stalls the captain ~5 s)."""
    steps = root.findall('mission_step')
    sections = 0
    for step in steps:
        if max_legs is not None and sections >= max_legs:
            root.remove(step)
            continue
        man = step.find('maneuver')
        if man.get('type') == 'section':
            sections += 1
        if max_park is not None and man.get('type') == 'park':
            t = man.find('time')
            if t is not None and float(t.text) > max_park:
                t.text = '%.1f' % max_park
        if not keep_actions:
            for actions in step.findall('actions_list'):
                step.remove(actions)


def waypoints(root, lat0, lon0):
    """[(type, north, east, maneuver)] of the final point of every step."""
    out = []
    for step in root.findall('mission_step'):
        man = step.find('maneuver')
        lat, lon = fnum(man, 'final_latitude'), fnum(man, 'final_longitude')
        if lat is None or lon is None:
            continue
        n, e, _ = geodetic_to_ned(lat, lon, lat0, lon0)
        out.append((man.get('type'), n, e, man))
    return out


def estimate_duration(wps, start_ne):
    """Seconds: horizontal travel at the surge velocity plus park times."""
    total, prev = 0.0, start_ne
    for _, n, e, man in wps:
        speed = fnum(man, 'surge_velocity', 0.5) or 0.5
        total += math.hypot(n - prev[0], e - prev[1]) / speed
        total += fnum(man, 'time', 0.0) if man.get('type') == 'park' else 0.0
        prev = (n, e)
    return total


def start_pose(wps, offset):
    """Surface start `offset` metres before the first waypoint, on the line
    from the second waypoint through the first, heading to the first."""
    n0, e0 = wps[0][1], wps[0][2]
    d = None
    for _, n, e, _ in wps[1:]:
        if math.hypot(n - n0, e - e0) > 1.0:
            d = np.array([n0 - n, e0 - e])
            break
    d = d / np.linalg.norm(d) if d is not None else np.array([-1.0, 0.0])
    sn, se = n0 + offset * d[0], e0 + offset * d[1]
    return sn, se, math.atan2(e0 - se, n0 - sn)


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('mission_dir')
    p.add_argument('out')
    p.add_argument('--max-legs', type=int, default=None, help='keep only the first N section legs')
    p.add_argument('--max-park', type=float, default=None, help='cap park (wait) times to S seconds')
    p.add_argument('--keep-actions', action='store_true', help='keep the payload actions of every step')
    p.add_argument('--sim-params', default=None, help='write COLA2 simulator parameters (YAML) to this file')
    p.add_argument('--start-offset', type=float, default=15.0,
                   help='distance (m) from the simulated start to the first waypoint')
    a = p.parse_args()

    bag = main_bag(a.mission_dir)
    msgs = read_first_messages(bag, [MISSION_TOPIC, NAV_TOPIC])
    if MISSION_TOPIC not in msgs:
        sys.exit('export_mission: no %s in %s' % (MISSION_TOPIC, bag))
    if NAV_TOPIC not in msgs:
        sys.exit('export_mission: no %s in %s' % (NAV_TOPIC, bag))
    nav = msgs[NAV_TOPIC]
    lat0, lon0 = nav.origin.latitude, nav.origin.longitude

    root = ET.fromstring(msgs[MISSION_TOPIC].data)
    trim(root, a.max_legs, a.max_park, a.keep_actions)
    wps = waypoints(root, lat0, lon0)
    if not wps:
        sys.exit('export_mission: the mission has no waypoints')
    ET.ElementTree(root).write(a.out, encoding='utf-8', xml_declaration=False)

    floor = seafloor_samples(bag, NAV_TOPIC)
    depth = float(np.mean(floor[:, 2])) if floor is not None and len(floor) else None
    sn, se, yaw = start_pose(wps, a.start_offset)
    legs = sum(1 for w in wps if w[0] == 'section')
    first = wps[0][3]

    print('Mission       : %s (%d steps, %d section legs)' % (a.out, len(wps), legs))
    print('NED origin    : %.7f, %.7f' % (lat0, lon0))
    print('First point   : %.7f, %.7f (N %.1f m, E %.1f m)' % (
        fnum(first, 'final_latitude'), fnum(first, 'final_longitude'), wps[0][1], wps[0][2]))
    print('Est. duration : %.1f min' % (estimate_duration(wps, (sn, se)) / 60.0))
    print('Mean seafloor : %s' % ('%.1f m' % depth if depth is not None else 'unknown (no altitude data)'))

    if a.sim_params:
        with open(a.sim_params, 'w') as f:
            f.write('# COLA2 simulator parameters aligned with %s\n' % bag)
            f.write('navigator:\n  ned_latitude: %.8f\n  ned_longitude: %.8f\n' % (lat0, lon0))
            f.write('dynamics:\n  initial_pose: [%.2f, %.2f, 0.0, 0.0, 0.0, %.4f]\n' % (sn, se, yaw))
            if depth is not None:
                f.write('sim_auv_nav_sensors:\n  sea_bottom_depth: %.2f\n' % depth)
        print('Sim params    : %s (start N %.1f m, E %.1f m, at the surface)' % (a.sim_params, sn, se))


if __name__ == '__main__':
    main()
