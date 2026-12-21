from html import escape
from pathlib import Path


def color_hex(color):
    return '#' + ''.join(f'{round(255 * item):02x}' for item in color[:3])


def render_arena_svg(scene, task=None):
    width, height = scene.size
    scale = min(1000 / width, 680 / height)
    padding = 85
    canvas_w = round(width * scale + padding * 2)
    canvas_h = round(height * scale + padding * 2)

    def pos(x, y):
        return round(padding + (x + width / 2) * scale, 2), round(padding + (height / 2 - y) * scale, 2)

    data = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{canvas_w}" height="{canvas_h}" viewBox="0 0 {canvas_w} {canvas_h}">',
            '<rect width="100%" height="100%" fill="#e9edef"/>',
            f'<rect x="{padding}" y="{padding}" width="{width*scale}" height="{height*scale}" fill="{color_hex(scene.floor_color)}" stroke="#34444b" stroke-width="5"/>']
    increment = 0.5
    index = 0
    while index <= width / increment:
        x = -width / 2 + index * increment
        start, finish = pos(x, height / 2), pos(x, -height / 2)
        data.append(f'<line x1="{start[0]}" y1="{start[1]}" x2="{finish[0]}" y2="{finish[1]}" stroke="#a9b2ba" opacity=".22"/>')
        index += 1
    index = 0
    while index <= height / increment:
        y = -height / 2 + index * increment
        start, finish = pos(-width / 2, y), pos(width / 2, y)
        data.append(f'<line x1="{start[0]}" y1="{start[1]}" x2="{finish[0]}" y2="{finish[1]}" stroke="#a9b2ba" opacity=".22"/>')
        index += 1
    for zone in scene.zones.values():
        sx, sy = zone['size_m']
        cx, cy = pos(*zone['center_m'])
        alpha = zone['color'][3]
        data.append(f'<rect x="{cx-sx*scale/2:.2f}" y="{cy-sy*scale/2:.2f}" width="{sx*scale:.2f}" height="{sy*scale:.2f}" fill="{color_hex(zone["color"])}" fill-opacity="{alpha}" stroke="{color_hex(zone["color"])}" stroke-opacity="0.8" stroke-width="2"/>')
        zone_name = zone.get("label", {"start_yellow": "СТАРТ", "start_blue": "СТАРТ", "finish_red": "ФИНИШ"}.get(zone["id"], zone["id"].replace("_", " ")))
        font_size = 16 if zone['id'].startswith('cell_') else 14
        if zone_name:
            data.append(f'<text x="{cx}" y="{cy-sy*scale/2-5:.1f}" fill="#15212d" text-anchor="middle" font-size="{font_size}" font-weight="bold">{escape(zone_name)}</text>')
    for line in scene.lines.values():
        points = line.get('points_m', [line.get('start_m'), line.get('end_m')])
        coords = [pos(*point) for point in points]
        path_data = ' '.join(f'{"M" if index == 0 else "L"}{x},{y}' for index, (x, y) in enumerate(coords))
        data.append(f'<path d="{path_data}" fill="none" stroke="{color_hex(line["color"])}" stroke-width="{max(3,line["width_m"]*scale):.1f}" stroke-linejoin="round" stroke-linecap="round"/>')
        if line.get("label") and not scene.manifest.get("hide_line_names", False):
            ax, ay = coords[0]; bx, by = coords[-1]
            data.append(f'<text x="{(ax+bx)/2+18:.2f}" y="{min(ay,by)-13:.2f}" font-size="24" font-weight="bold" fill="#202b36">{escape(line["label"])}</text>')
    for obstacle in scene.obstacles.values():
        sx,sy,_=obstacle['size_m'];cx,cy=pos(*obstacle['center_m'])
        data.append(f'<rect x="{cx-sx*scale/2}" y="{cy-sy*scale/2}" width="{sx*scale}" height="{sy*scale}" fill="{color_hex(obstacle["color"])}" stroke="#27313b" stroke-width="2"/>')
    if task is not None and task.get('runner') == 'warehouse_v1':
        from robo_sim.platform.warehouse import initial_layout
        for index, count in initial_layout(task, task['objects'].get('seed', 42)).items():
            if count:
                cell = scene.zones[f'cell_{index}']
                cx, cy = pos(*cell['center_m'])
                size = .04 * scale
                data.append(f'<rect x="{cx-size/2}" y="{cy-size/2}" width="{size}" height="{size}" fill="#636a73" stroke="#242c34" stroke-width="2"/>')
                if count > 1:
                    data.append(f'<text x="{cx+size/2+3:.1f}" y="{cy+4:.1f}" font-size="18" font-weight="bold">×{count}</text>')
    if task is not None:
        for item in task.get("cargo", []):
            x, y = pos(*item["center_m"][:2])
            side = item["size_m"] * scale
            color = {"blue": "#3066d6", "green": "#2ead4f", "cube": "#f28529"}.get(item["kind"], "#898990")
            data.append(f'<rect x="{x-side/2}" y="{y-side/2}" width="{side}" height="{side}" fill="{color}" stroke="#42382c"/>')
        start=task['start']
        x,y=pos(start['x'],start['y'])
        data.extend([f'<circle cx="{x}" cy="{y}" r="14" fill="#146a74" stroke="white" stroke-width="3"/>',
                     f'<text x="{x}" y="{y+35}" text-anchor="middle" font-size="17" fill="#17434e" font-weight="bold">РОБОТ</text>'])
    data.append(f'<text x="{padding}" y="38" font-size="27" font-family="Arial,sans-serif" font-weight="bold" fill="#253b43">{escape(scene.manifest.get("name",scene.id))}</text>')
    data.append(f'<text x="{canvas_w-padding}" y="{canvas_h-26}" text-anchor="end" font-family="Arial,sans-serif" font-size="16" fill="#43535d">{width:g} × {height:g} m</text>')
    data.append('</svg>')
    return '\n'.join(data)+'\n'


def save_arena_preview(scene, path, task=None):
    path=Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(render_arena_svg(scene, task),encoding='utf-8')
    return path
