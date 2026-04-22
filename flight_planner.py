import math
from typing import List, Tuple, Optional

EARTH_RADIUS = 6371000

def calculate_distance(p1: Tuple[float, float], p2: Tuple[float, float]) -> float:
    lat1 = math.radians(p1[1])
    lat2 = math.radians(p2[1])
    dlat = math.radians(p2[1] - p1[1])
    dlon = math.radians(p2[0] - p1[0])
    a = math.sin(dlat/2)**2 + math.cos(lat1)*math.cos(lat2)*math.sin(dlon/2)**2
    return EARTH_RADIUS * 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))

def calculate_bounding_box(polygon: List[Tuple[float, float]]) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    xs = [p[0] for p in polygon]
    ys = [p[1] for p in polygon]
    return (min(xs), min(ys)), (max(xs), max(ys))

def find_intersection(line1_start, line1_end, line2_start, line2_end):
    x1, y1 = line1_start
    x2, y2 = line1_end
    x3, y3 = line2_start
    x4, y4 = line2_end
    denom = (x1 - x2)*(y3 - y4) - (y1 - y2)*(x3 - x4)
    if denom == 0:
        return None
    t = ((x1 - x3)*(y3 - y4) - (y1 - y3)*(x3 - x4)) / denom
    u = -((x1 - x2)*(y1 - y3) - (y1 - y2)*(x1 - x3)) / denom
    if 0 <= t <= 1 and 0 <= u <= 1:
        return (x1 + t*(x2 - x1), y1 + t*(y2 - y1))
    return None

def find_intersections(line, polygon):
    inters = []
    for i in range(len(polygon)):
        p1 = polygon[i]
        p2 = polygon[(i+1) % len(polygon)]
        inter = find_intersection(line[0], line[1], p1, p2)
        if inter:
            inters.append(inter)
    return inters

def generate_scan_lines(polygon: List[Tuple[float, float]], spacing: float, direction: str) -> List[dict]:
    (min_lng, min_lat), (max_lng, max_lat) = calculate_bounding_box(polygon)
    spacing_deg = spacing / 111000
    lines = []
    if direction == 'horizontal':
        lat = min_lat
        while lat <= max_lat:
            line = [(min_lng - 0.01, lat), (max_lng + 0.01, lat)]
            inters = find_intersections(line, polygon)
            if len(inters) >= 2:
                inters.sort(key=lambda p: p[0])
                lines.append({'points': (inters[0], inters[1]), 'coord': lat})
            lat += spacing_deg
    else:  # vertical
        lng = min_lng
        while lng <= max_lng:
            line = [(lng, min_lat - 0.01), (lng, max_lat + 0.01)]
            inters = find_intersections(line, polygon)
            if len(inters) >= 2:
                inters.sort(key=lambda p: p[1])
                lines.append({'points': (inters[0], inters[1]), 'coord': lng})
            lng += spacing_deg
    return lines

def greedy_path(lines: List[dict], start: Tuple[float, float], end: Optional[Tuple[float, float]] = None) -> dict:
    if not lines:
        return {'path': [start], 'waypoints': [], 'total_length': 0}
    n = len(lines)
    visited = [False] * n
    path = [start]
    waypoints = []
    cur = start
    for _ in range(n):
        best_dist = float('inf')
        best_idx = -1
        best_entry = best_exit = None
        for i in range(n):
            if visited[i]:
                continue
            A, B = lines[i]['points']
            dA = calculate_distance(cur, A)
            dB = calculate_distance(cur, B)
            if dA < best_dist:
                best_dist = dA
                best_idx = i
                best_entry, best_exit = A, B
            if dB < best_dist:
                best_dist = dB
                best_idx = i
                best_entry, best_exit = B, A
        visited[best_idx] = True
        path.append(best_entry)
        path.append(best_exit)
        waypoints.extend([best_entry, best_exit])
        cur = best_exit
    if end and calculate_distance(cur, end) > 1e-6:
        path.append(end)
    # 去重
    unique = []
    for i, p in enumerate(path):
        if i == 0 or calculate_distance(p, path[i-1]) > 0.1:
            unique.append(p)
    total = sum(calculate_distance(unique[i], unique[i+1]) for i in range(len(unique)-1))
    return {'path': unique, 'waypoints': waypoints, 'total_length': total}

def generate_flight_path(polygon: List[Tuple[float, float]], spacing: float,
                         start_point: Tuple[float, float],
                         direction: Optional[str] = None,
                         end_point: Optional[Tuple[float, float]] = None) -> dict:
    if direction in ('horizontal', 'vertical'):
        lines = generate_scan_lines(polygon, spacing, direction)
        return greedy_path(lines, start_point, end_point)
    else:
        hor_lines = generate_scan_lines(polygon, spacing, 'horizontal')
        ver_lines = generate_scan_lines(polygon, spacing, 'vertical')
        hor_res = greedy_path(hor_lines, start_point, end_point)
        ver_res = greedy_path(ver_lines, start_point, end_point)
        return hor_res if hor_res['total_length'] <= ver_res['total_length'] else ver_res