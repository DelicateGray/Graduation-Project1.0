"""Build native PreScan 2206 PEX scenes from the scenario manifest."""

import argparse
import copy
import json
import math
import re
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET


XSI = "http://www.w3.org/2001/XMLSchema-instance"
XSD = "http://www.w3.org/2001/XMLSchema"
ACTOR_IDS = ("Audi_A8_Sedan_1", "Lexus_LS_600h_F_Sport_1", "Volvo_XC60_1")
ET.register_namespace("xsi", XSI)


def number(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"Non-finite scene value: {value}")
    return format(value, ".15g")


def node(parent, selector):
    result = parent.find(selector)
    if result is None:
        raise ValueError(f"{parent.tag} is missing {selector}")
    return result


def set_xy(element, xy):
    element.set("X", number(xy[0]))
    element.set("Y", number(xy[1]))


def angle(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 360


def distance(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def relative_angle(previous, current):
    return (current - previous + 180) % 360 - 180


def sample_xy(actor):
    points = []
    for x, y in actor["xy"]:
        point = float(x), float(y)
        number(point[0])
        number(point[1])
        if not points or distance(points[-1], point) > 1e-8:
            points.append(point)
    if not points:
        raise ValueError("Each actor needs at least one XY point")
    return points


def straight_spline(start, end, height):
    first_control = tuple((2 * a + b) / 3 for a, b in zip(start, end))
    last_control = tuple((a + 2 * b) / 3 for a, b in zip(start, end))
    spline = ET.Element("Spline")
    for label, xy in (
        ("StartPoint", start),
        ("StartControlPoint", first_control),
        ("EndControlPoint", last_control),
        ("EndPoint", end),
    ):
        spline.attrib.update({label + "X": number(xy[0]), label + "Y": number(xy[1]), label + "Z": height})
    return spline


def append_children(parent, children):
    """Replace a list's content while retaining the template's indent."""
    indent = parent.text or "\n        "
    for child in list(parent):
        parent.remove(child)
    parent.text = indent
    for child in children:
        child.tail = indent
        parent.append(child)
    if len(parent):
        parent[-1].tail = parent.tail or "\n      "


def update_path(path, points, heading):
    location = node(path, "Location")
    height = location.get("Z", "0")
    set_xy(location, points[0])
    path.set("StartHeading", number(heading))
    node(path, "Orientation").set("Heading", number(heading))
    segments = node(path, "Segments")
    shapes = node(path, "PathShapes")
    orientations = node(path, "PathOrientations")
    sample_segment = copy.deepcopy(node(segments, "Segment"))
    sample_orientation = copy.deepcopy(node(orientations, "Spline"))
    segment_id = sample_segment.get("ID", "Link0")
    generated_segments, generated_shapes, generated_orientations = [], [], []
    headings = [angle(a, b) for a, b in zip(points, points[1:])]

    for index, (start, end) in enumerate(zip(points, points[1:])):
        segment = copy.deepcopy(sample_segment)
        segment.set("ID", f"{segment_id}_{index}")
        relative_end = node(segment, "RelativeEndPoint")
        turn = 0 if index == 0 else relative_angle(headings[index - 1], headings[index])
        relative_end.attrib.update(
            {"Length": number(distance(start, end)), "Height": "0",
             "AngleDeg": number(turn), "CurvatureDeg": number(turn)}
        )
        generated_segments.append(segment)
        generated_shapes.append(straight_spline(start, end, height))
        generated_orientations.append(copy.deepcopy(sample_orientation))

    append_children(segments, generated_segments)
    append_children(shapes, generated_shapes)
    append_children(orientations, generated_orientations)


def set_state(element, length, speed, time):
    element.attrib.update(
        {"Distance": number(length), "Speed": number(speed), "Time": number(time)}
    )


def update_speed(profile, segment_count, arclength, speed, duration):
    slots = node(profile, "Slots")
    slot = copy.deepcopy(node(slots, "Slot"))
    if speed == 0:
        slot.attrib.update({"CalculationType2": "Time", "CalculationValue2": number(duration)})
        travel = 0
    else:
        slot.attrib.update({"CalculationType2": "EndOfSegmentID", "CalculationValue2": str(segment_count)})
        travel = arclength
    slot.set("CalculationValue1", number(speed))
    set_state(node(slot, "StartState"), 0, speed, 0)
    set_state(node(slot, "EndState"), travel, speed, duration)
    set_state(node(profile, "StartState"), 0, speed, 0)
    append_children(slots, [slot])


def verify_path(path, profile, points, speed, duration):
    segments = node(path, "Segments").findall("Segment")
    shapes = node(path, "PathShapes").findall("Spline")
    orientations = node(path, "PathOrientations").findall("Spline")
    if not len(segments) == len(shapes) == len(orientations) == len(points) - 1:
        raise ValueError(f"{path.get('id')}: inconsistent path segment count")
    heading = float(path.get("StartHeading"))
    location = node(path, "Location")
    cursor = float(location.get("X")), float(location.get("Y"))
    arclength = 0

    for index, (segment, spline) in enumerate(zip(segments, shapes)):
        endpoint = node(segment, "RelativeEndPoint")
        heading += float(endpoint.get("AngleDeg"))
        length = float(endpoint.get("Length"))
        arclength += length
        spline_start = float(spline.get("StartPointX")), float(spline.get("StartPointY"))
        spline_end = float(spline.get("EndPointX")), float(spline.get("EndPointY"))
        if distance(cursor, spline_start) > 1e-6:
            raise ValueError(f"{path.get('id')}: disjoint spline at segment {index + 1}")
        radians = math.radians(heading)
        cursor = cursor[0] + length * math.cos(radians), cursor[1] + length * math.sin(radians)
        if max(distance(cursor, spline_end), distance(cursor, points[index + 1])) > 1e-6:
            raise ValueError(f"{path.get('id')}: invalid reconstruction at segment {index + 1}")

    end_state = node(profile, "Slots/Slot/EndState")
    time = float(end_state.get("Time"))
    travel = float(end_state.get("Distance"))
    if abs(time - duration) > 1e-7 or abs(travel - time * speed) > 1e-6:
        raise ValueError(f"{profile.get('id')}: speed, time and travel are inconsistent")
    if speed > 0 and abs(travel - arclength) > 1e-6:
        raise ValueError(f"{profile.get('id')}: travel does not cover the path")


def update_actor(root, actor_id, spec, stop_time):
    actor = node(root, f"./Actors/Actor[@id='{actor_id}']")
    trajectory = node(actor, "./Trajectories/TrajectoryBase[@IsActive='true']")
    path_id = trajectory.get("ReferencePathName")
    profile_id = trajectory.get("SpeedProfileName")
    path = node(root, f"./Paths/Path[@id='{path_id}']")
    profile = node(root, f"./SpeedProfiles/SpeedProfileBase[@id='{profile_id}']")
    points = sample_xy(spec)
    speed = float(spec["speed_mps"])
    if speed < 0 or not math.isfinite(speed):
        raise ValueError(f"{actor_id}: invalid speed {speed}")
    if len(points) == 1 and speed == 0:
        points.append((points[0][0] + 1, points[0][1]))
    if len(points) < 2:
        raise ValueError(f"{actor_id}: a moving actor needs two distinct points")
    if not spec["active"]:
        actor.set("ParticipateInCollisionDetection", "false")

    heading = angle(points[0], points[1])
    for parent, location_name, orientation_name in (
        (actor, "Location", "Orientation"),
        (trajectory, "StartLocation", "StartOrientation"),
    ):
        set_xy(node(parent, location_name), points[0])
        node(parent, orientation_name).set("Heading", number(heading))

    update_path(path, points, heading)
    arclength = math.fsum(distance(a, b) for a, b in zip(points, points[1:]))
    duration = arclength / speed if speed else stop_time + 4
    if duration + 1e-7 < stop_time:
        raise ValueError(f"{actor_id}: {duration:g}s path does not cover the {stop_time:g}s run")
    update_speed(profile, len(points) - 1, arclength, speed, duration)
    verify_path(path, profile, points, speed, duration)


def scene_bytes(template, scene):
    if scene["is_demo"]:
        return template
    root = ET.fromstring(template)
    if root.tag != "Experiment" or root.get("id") != "automatic_driving":
        raise ValueError("Expected the automatic_driving PreScan template")
    stop_time = float(scene["stop_time_s"])
    if not math.isfinite(stop_time) or stop_time <= 0:
        raise ValueError(f"Invalid stop time for {scene['key']}")
    if len(scene["actors"]) != len(ACTOR_IDS):
        raise ValueError(f"{scene['key']} must provide the three template actors")
    root.attrib.update(
        {"Built": "false", "Parsed": "false", "SimulationGenerationHash": "",
         "TotalSimulationTime": number(stop_time), "xmlns:xsd": XSD}
    )
    for actor_id, spec in zip(ACTOR_IDS, scene["actors"]):
        update_actor(root, actor_id, spec, stop_time)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n"


def generate(template_path, manifest_path, output_root, force):
    template = template_path.read_bytes()
    scenes = json.loads(manifest_path.read_text(encoding="utf-8-sig"))["scenes"]
    used_keys = set()
    writes = []
    for scene in scenes:
        key = scene["key"]
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", key) or key.casefold() in used_keys:
            raise ValueError(f"Unsafe or repeated scene key: {key}")
        used_keys.add(key.casefold())
        output = output_root / key / "automatic_driving.pex"
        content = scene_bytes(template, scene)
        if output.exists():
            if output.read_bytes() == content:
                continue
            if not force:
                raise FileExistsError(f"{output} differs; use --force to replace it")
        writes.append((output, content))

    for destination, content in writes:
        destination.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=destination.parent, delete=False) as temporary:
            temporary.write(content)
            staging = Path(temporary.name)
        try:
            staging.replace(destination)
        finally:
            if staging.exists():
                staging.unlink()
    print(f"Verified {len(scenes)} native PEX scenes; wrote {len(writes)} to {output_root}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("template", type=Path, help="Original automatic_driving.pex")
    parser.add_argument("manifest", type=Path, help="Generated scene manifest JSON")
    parser.add_argument("output", type=Path, help="Directory receiving a folder per scene")
    parser.add_argument("--force", action="store_true", help="Replace differing PEX files")
    args = parser.parse_args()
    generate(args.template, args.manifest, args.output, args.force)


if __name__ == "__main__":
    main()
