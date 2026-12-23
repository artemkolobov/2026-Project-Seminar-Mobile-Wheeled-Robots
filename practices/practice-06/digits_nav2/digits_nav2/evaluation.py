import csv
import json
import math
import os

import yaml

COLLISION_EVENT_GAP = 0.5
PACKAGE = 'digits_nav2'


def share_dir():
    from ament_index_python.packages import get_package_share_directory
    return get_package_share_directory(PACKAGE)


def default_results_dir():
    try:
        package_xml = os.path.realpath(
            os.path.join(share_dir(), 'package.xml'))
        source = os.path.dirname(package_xml)
        if os.path.basename(os.path.dirname(source)) != 'share':
            return os.path.join(os.path.dirname(source), 'results')
    except Exception:
        pass
    candidate = os.path.expanduser('~/practices_ws/src/practice-06')
    if os.path.isdir(candidate):
        return os.path.join(candidate, 'results')
    return os.path.abspath('results')


def default_route_file():
    return os.path.join(share_dir(), 'config', 'route.yaml')


def default_map_file():
    return os.path.join(share_dir(), 'maps', 'digits_06.yaml')


def load_route(path):
    with open(path) as f:
        route = yaml.safe_load(f)
    route.setdefault('frame_id', 'map')
    route['reach_radius'] = float(route.get('reach_radius', 0.3))
    route['task_time_limit'] = float(route.get('task_time_limit', 180.0))
    route['waypoints'] = [
        {'x': float(p['x']), 'y': float(p['y']),
         'yaw': float(p.get('yaw', 0.0))}
        for p in route['waypoints']]
    start = route.get('start', {})
    route['start'] = {'x': float(start.get('x', 0.0)),
                      'y': float(start.get('y', 0.0)),
                      'yaw': float(start.get('yaw', 0.0))}
    return route


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline='') as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None:
            return []
        rows = []
        for row in reader:
            values = []
            for value in row:
                try:
                    values.append(float(value))
                except ValueError:
                    values.append(value)
            rows.append(values)
        return rows


def load_run(run_dir):
    with open(os.path.join(run_dir, 'run.json')) as f:
        meta = json.load(f)
    return {
        'meta': meta,
        'gt': read_csv(os.path.join(run_dir, 'gt.csv')),
        'amcl': read_csv(os.path.join(run_dir, 'amcl.csv')),
        'collisions': read_csv(os.path.join(run_dir, 'collisions.csv')),
        'cmd_vel': read_csv(os.path.join(run_dir, 'cmd_vel.csv')),
        'feedback': read_csv(os.path.join(run_dir, 'feedback.csv')),
    }


def collision_events(times):
    events = []
    for t in sorted(times):
        if events and t - events[-1][1] <= COLLISION_EVENT_GAP:
            events[-1][1] = t
        else:
            events.append([t, t])
    return events


def evaluate(meta, gt, collisions):
    waypoints = meta['waypoints']
    radius = float(meta['reach_radius'])
    limit = float(meta['task_time_limit'])
    t_send = meta.get('t_send')
    t_result = meta.get('t_result')
    status = meta.get('result_status')
    reach_times = [None] * len(waypoints)
    result = {
        'reach_times': reach_times,
        'reached_count': 0,
        'reached_all': False,
        'nav_succeeded': status == 'SUCCEEDED',
        'nav_time': None,
        'time_ok': False,
        'final_distance': None,
        'final_in_radius': False,
        'collision_samples': 0,
        'collision_events': 0,
        'collision_samples_total': len(collisions),
        'path_length': 0.0,
        'success': False,
    }
    if t_send is None:
        return result
    end = t_result if t_result is not None else (
        gt[-1][0] if gt else t_send)
    index = 0
    last = None
    length = 0.0
    final_pose = None
    for row in gt:
        t, x, y = row[0], row[1], row[2]
        if t < t_send:
            continue
        if t > end + 1e-6:
            break
        if last is not None:
            length += math.hypot(x - last[0], y - last[1])
        last = (x, y)
        final_pose = (x, y)
        if index < len(waypoints):
            wp = waypoints[index]
            if math.hypot(x - wp['x'], y - wp['y']) <= radius:
                reach_times[index] = t - t_send
                index += 1
    result['reached_count'] = index
    result['reached_all'] = index == len(waypoints)
    result['path_length'] = length
    if t_result is not None:
        result['nav_time'] = t_result - t_send
        result['time_ok'] = result['nav_time'] <= limit
        if final_pose is not None:
            wp = waypoints[-1]
            distance = math.hypot(final_pose[0] - wp['x'],
                                  final_pose[1] - wp['y'])
            result['final_distance'] = distance
            result['final_in_radius'] = distance <= radius
    during = [row[0] for row in collisions if t_send <= row[0] <= end]
    result['collision_samples'] = len(during)
    result['collision_events'] = len(collision_events(during))
    result['success'] = bool(
        result['reached_all'] and result['nav_succeeded']
        and result['final_in_radius'] and result['collision_samples'] == 0
        and result['time_ok'])
    return result
