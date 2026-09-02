#!/usr/bin/env python3

import json
import math
import re
import shlex
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


AUTOWARE_VALIDATOR_EXECUTABLE = Path(
    "/home/omer/autoware/install/autoware_lanelet2_map_validator/lib/"
    "autoware_lanelet2_map_validator/autoware_lanelet2_map_validator"
)
AUTOWARE_VALIDATOR_SETUP = Path("/home/omer/autoware/install/setup.bash")
AUTOWARE_REQUIREMENTS_FILE = Path(
    "/home/omer/autoware/install/autoware_lanelet2_map_validator/share/"
    "autoware_lanelet2_map_validator/map_requirements/autoware_requirement_set.json"
)


def get_tag_map(element):
    return {
        tag.attrib.get("k", ""): tag.attrib.get("v", "")
        for tag in element.findall("tag")
        if "k" in tag.attrib and "v" in tag.attrib
    }


def get_tag_value(element, key, default=None):
    return get_tag_map(element).get(key, default)


def set_tag_value(element, key, value):
    for tag in element.findall("tag"):
        if tag.attrib.get("k") == key:
            tag.set("v", str(value))
            return

    tag = ET.SubElement(element, "tag")
    tag.set("k", key)
    tag.set("v", str(value))


def parse_speed_to_kmh(speed_text):
    if not speed_text:
        return None

    match = re.search(r"[-+]?\d+(?:\.\d+)?", speed_text)
    if not match:
        return None

    value = float(match.group(0))
    normalized = speed_text.strip().lower()

    if "mph" in normalized:
        return value * 1.609344

    return value


def polyline_length(points):
    if len(points) < 2:
        return 0.0

    total = 0.0
    for index in range(1, len(points)):
        x0, y0, z0 = points[index - 1]
        x1, y1, z1 = points[index]
        total += math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2 + (z1 - z0) ** 2)
    return total


def relation_members(relation):
    members = []
    for member in relation.findall("member"):
        members.append(
            {
                "type": member.attrib.get("type", ""),
                "ref": member.attrib.get("ref", ""),
                "role": member.attrib.get("role", ""),
            }
        )
    return members


def node_to_coordinates(node):
    tags = get_tag_map(node)

    if "local_x" in tags and "local_y" in tags:
        x = float(tags["local_x"])
        y = float(tags["local_y"])
        source = "local_xy"
    elif "lon" in node.attrib and "lat" in node.attrib:
        x = float(node.attrib["lon"])
        y = float(node.attrib["lat"])
        source = "lon_lat"
    else:
        raise ValueError(f"Node {node.attrib.get('id')} has no usable coordinates.")

    z = float(tags.get("ele", 0.0))
    return x, y, z, source


def summarize_regulatory_element(relation):
    tags = get_tag_map(relation)
    subtype = tags.get("subtype", "regulatory_element")
    sign_type = tags.get("sign_type")
    label = f"{subtype} ({relation.attrib.get('id', 'unknown')})"
    if sign_type:
        label = f"{label} - {sign_type}"

    return {
        "id": relation.attrib.get("id", ""),
        "label": label,
        "subtype": subtype,
        "tags": tags,
        "members": relation_members(relation),
    }


def estimate_lanelet_length(relations, ways_by_id):
    total_length = 0.0

    for relation in relations:
        tags = get_tag_map(relation)
        if tags.get("type") != "lanelet":
            continue

        member_map = {member["role"]: member["ref"] for member in relation_members(relation)}
        centerline_length = None
        left_length = None
        right_length = None

        if member_map.get("centerline") in ways_by_id:
            centerline_length = ways_by_id[member_map["centerline"]]["length_m"]
        if member_map.get("left") in ways_by_id:
            left_length = ways_by_id[member_map["left"]]["length_m"]
        if member_map.get("right") in ways_by_id:
            right_length = ways_by_id[member_map["right"]]["length_m"]

        if centerline_length is not None:
            total_length += centerline_length
        elif left_length is not None and right_length is not None:
            total_length += (left_length + right_length) / 2.0
        elif left_length is not None:
            total_length += left_length
        elif right_length is not None:
            total_length += right_length

    return total_length


def analyze_osm(osm_path):
    osm_path = Path(osm_path)
    if not osm_path.is_file():
        raise FileNotFoundError(f"OSM file not found: {osm_path}")

    tree = ET.parse(osm_path)
    root = tree.getroot()

    nodes = {}
    node_source_counts = {"local_xy": 0, "lon_lat": 0}
    coordinate_errors = []

    for node in root.findall("node"):
        node_id = node.attrib.get("id", "")
        try:
            x, y, z, source = node_to_coordinates(node)
            nodes[node_id] = {"coords": (x, y, z), "tags": get_tag_map(node)}
            node_source_counts[source] += 1
        except Exception as error:
            coordinate_errors.append(str(error))

    ways = []
    ways_by_id = {}
    way_length_sum = 0.0
    way_reference_errors = []
    max_speed_kmh = None

    for way in root.findall("way"):
        nd_refs = [nd.attrib.get("ref", "") for nd in way.findall("nd")]
        points = []
        missing_refs = []
        for ref in nd_refs:
            if ref in nodes:
                points.append(nodes[ref]["coords"])
            else:
                missing_refs.append(ref)

        tags = get_tag_map(way)
        speed_kmh = parse_speed_to_kmh(tags.get("maxspeed", ""))
        if speed_kmh is not None:
            max_speed_kmh = speed_kmh if max_speed_kmh is None else max(max_speed_kmh, speed_kmh)

        way_info = {
            "id": way.attrib.get("id", ""),
            "tags": tags,
            "node_refs": nd_refs,
            "points": points,
            "missing_refs": missing_refs,
            "length_m": polyline_length(points),
        }
        way_length_sum += way_info["length_m"]
        ways.append(way_info)
        ways_by_id[way_info["id"]] = way_info

        if missing_refs:
            way_reference_errors.append(
                f"Way {way_info['id']} references missing nodes: {', '.join(missing_refs[:10])}"
            )

    relations = root.findall("relation")
    regulatory_elements = []
    regulatory_counts = {}

    for relation in relations:
        tags = get_tag_map(relation)
        if tags.get("type") == "regulatory_element":
            info = summarize_regulatory_element(relation)
            regulatory_elements.append(info)
            subtype = info["subtype"]
            regulatory_counts[subtype] = regulatory_counts.get(subtype, 0) + 1

            speed_kmh = parse_speed_to_kmh(tags.get("maxspeed", ""))
            if speed_kmh is not None:
                max_speed_kmh = speed_kmh if max_speed_kmh is None else max(max_speed_kmh, speed_kmh)

    bbox = None
    elevation_range = None
    if nodes:
        coords = [entry["coords"] for entry in nodes.values()]
        xs = [point[0] for point in coords]
        ys = [point[1] for point in coords]
        zs = [point[2] for point in coords]
        bbox = {
            "min_x": min(xs),
            "max_x": max(xs),
            "min_y": min(ys),
            "max_y": max(ys),
        }
        elevation_range = {"min_z": min(zs), "max_z": max(zs)}

    lanelet_length = estimate_lanelet_length(relations, ways_by_id)
    max_speed_mph = None if max_speed_kmh is None else max_speed_kmh / 1.609344

    summary = {
        "osm_path": str(osm_path),
        "node_count": len(root.findall("node")),
        "way_count": len(root.findall("way")),
        "relation_count": len(relations),
        "lanelet_relation_count": sum(
            1 for relation in relations if get_tag_map(relation).get("type") == "lanelet"
        ),
        "regulatory_element_count": len(regulatory_elements),
        "node_coordinate_sources": node_source_counts,
        "coordinate_error_count": len(coordinate_errors),
        "way_reference_error_count": len(way_reference_errors),
        "total_way_length_m": way_length_sum,
        "estimated_route_length_m": lanelet_length,
        "max_speed_kmh": max_speed_kmh,
        "max_speed_mph": max_speed_mph,
        "bbox": bbox,
        "elevation_range": elevation_range,
        "regulatory_counts": dict(sorted(regulatory_counts.items())),
    }

    return {
        "summary": summary,
        "regulatory_elements": regulatory_elements,
        "visualization": {"polylines": [way["points"] for way in ways if len(way["points"]) >= 2]},
        "feature_notes": {
            "coordinate_errors": coordinate_errors,
            "way_reference_errors": way_reference_errors,
        },
    }


def collect_validator_issues(validators, requirement_id, issues):
    for validator in validators:
        validator_name = validator.get("name", "")
        for issue in validator.get("issues", []):
            issues.append(
                {
                    "requirement_id": requirement_id,
                    "validator_name": validator_name,
                    "severity": issue.get("severity", "Unknown"),
                    "primitive": issue.get("primitive", ""),
                    "primitive_id": issue.get("id", ""),
                    "issue_code": issue.get("issue_code", ""),
                    "message": issue.get("message", ""),
                }
            )

        prerequisites = validator.get("prerequisites", [])
        if prerequisites:
            collect_validator_issues(prerequisites, requirement_id, issues)


def run_autoware_map_validator(osm_path):
    osm_path = Path(osm_path)

    if not AUTOWARE_VALIDATOR_EXECUTABLE.is_file():
        return {
            "available": False,
            "issues": [],
            "stdout": "",
            "stderr": "autoware_lanelet2_map_validator executable was not found.",
            "requirement_summary": {"passed": 0, "failed": 0},
        }

    if not AUTOWARE_REQUIREMENTS_FILE.is_file():
        return {
            "available": False,
            "issues": [],
            "stdout": "",
            "stderr": "Autoware requirement set JSON was not found.",
            "requirement_summary": {"passed": 0, "failed": 0},
        }

    with tempfile.TemporaryDirectory(dir="/tmp", prefix="ros2_osm_tools_validator_") as temp_dir:
        temp_dir_path = Path(temp_dir)
        map_copy = temp_dir_path / "validation_input.osm"
        output_dir = temp_dir_path / "results"
        output_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(osm_path, map_copy)

        command = [
            str(AUTOWARE_VALIDATOR_EXECUTABLE),
            "-p",
            "mgrs",
            "-m",
            str(map_copy),
            "-i",
            str(AUTOWARE_REQUIREMENTS_FILE),
            "-o",
            str(output_dir),
        ]

        shell_command = (
            f"source {shlex.quote(str(AUTOWARE_VALIDATOR_SETUP))} && "
            + " ".join(shlex.quote(part) for part in command)
        )

        completed = subprocess.run(
            ["bash", "-lc", shell_command],
            capture_output=True,
            text=True,
            timeout=180,
            check=False,
        )

        results_file = output_dir / "lanelet2_validation_results.json"
        parsed_results = None
        issues = []
        passed = 0
        failed = 0

        if results_file.is_file():
            with results_file.open("r", encoding="utf-8") as file:
                parsed_results = json.load(file)

            for requirement in parsed_results.get("requirements", []):
                if requirement.get("passed"):
                    passed += 1
                else:
                    failed += 1
                collect_validator_issues(
                    requirement.get("validators", []),
                    requirement.get("id", ""),
                    issues,
                )

        return {
            "available": True,
            "returncode": completed.returncode,
            "stdout": completed.stdout,
            "stderr": completed.stderr,
            "issues": issues,
            "requirement_summary": {"passed": passed, "failed": failed},
            "raw_results": parsed_results,
            "command": " ".join(shlex.quote(part) for part in command),
        }


def inspect_osm(osm_path):
    analysis = analyze_osm(osm_path)
    autoware_validation = run_autoware_map_validator(osm_path)
    regulatory_id_edit_model = build_regulatory_id_edit_model(osm_path)

    return {
        "analysis": analysis,
        "autoware_validation": autoware_validation,
        "regulatory_id_edit_model": regulatory_id_edit_model,
    }


def get_elements_by_type(root):
    return {
        "node": {
            element.attrib["id"]: element
            for element in root.findall("node")
            if "id" in element.attrib
        },
        "way": {
            element.attrib["id"]: element
            for element in root.findall("way")
            if "id" in element.attrib
        },
        "relation": {
            element.attrib["id"]: element
            for element in root.findall("relation")
            if "id" in element.attrib
        },
    }


def build_regulatory_id_edit_model(osm_path):
    osm_path = Path(osm_path)
    if not osm_path.is_file():
        raise FileNotFoundError(f"OSM file not found: {osm_path}")

    root = ET.parse(osm_path).getroot()
    elements_by_type = get_elements_by_type(root)
    regulatory_entries = []

    for relation in root.findall("relation"):
        relation_tags = get_tag_map(relation)
        if relation_tags.get("type") != "regulatory_element":
            continue

        subtype = relation_tags.get("subtype", "regulatory_element")
        members = []
        for member in relation.findall("member"):
            member_type = member.attrib.get("type", "")
            member_ref = member.attrib.get("ref", "")
            target = elements_by_type.get(member_type, {}).get(member_ref)
            target_tags = get_tag_map(target) if target is not None else {}
            editable_tags = []
            for key, value in sorted(target_tags.items()):
                if key.endswith("_id"):
                    editable_tags.append({"key": key, "value": value})

            members.append(
                {
                    "member_type": member_type,
                    "member_role": member.attrib.get("role", ""),
                    "original_ref": member_ref,
                    "current_ref": member_ref,
                    "target_exists": target is not None,
                    "target_tag_summary": dict(sorted(target_tags.items())),
                    "editable_tags": editable_tags,
                }
            )

        regulatory_entries.append(
            {
                "label": f"{subtype} ({relation.attrib.get('id', 'unknown')})",
                "subtype": subtype,
                "original_relation_id": relation.attrib.get("id", ""),
                "current_relation_id": relation.attrib.get("id", ""),
                "relation_tags": dict(sorted(relation_tags.items())),
                "members": members,
            }
        )

    regulatory_entries.sort(
        key=lambda entry: (entry["subtype"], int(entry["original_relation_id"]))
    )

    return {
        "osm_path": str(osm_path),
        "regulatory_entries": regulatory_entries,
    }


def _collect_id_change_maps(regulatory_entries):
    id_changes = {"node": {}, "way": {}, "relation": {}}
    seen_targets = {"node": {}, "way": {}, "relation": {}}

    for entry in regulatory_entries:
        original_relation_id = entry["original_relation_id"]
        current_relation_id = entry["current_relation_id"]
        if current_relation_id != original_relation_id:
            if current_relation_id in seen_targets["relation"]:
                raise ValueError(
                    "Duplicate target relation ID requested: "
                    f"{current_relation_id} for both "
                    f"{seen_targets['relation'][current_relation_id]} and "
                    f"{original_relation_id}"
                )
            seen_targets["relation"][current_relation_id] = original_relation_id
            id_changes["relation"][original_relation_id] = current_relation_id

        for member in entry["members"]:
            member_type = member["member_type"]
            if member_type not in id_changes:
                continue
            original_ref = member["original_ref"]
            current_ref = member["current_ref"]
            if current_ref != original_ref:
                if current_ref in seen_targets[member_type]:
                    raise ValueError(
                        f"Duplicate target {member_type} ID requested: {current_ref}"
                    )
                seen_targets[member_type][current_ref] = original_ref
                id_changes[member_type][original_ref] = current_ref

    return id_changes


def _validate_requested_ids_exist(elements_by_type, id_changes):
    for element_type, mapping in id_changes.items():
        for original_id in mapping:
            if original_id not in elements_by_type[element_type]:
                raise ValueError(
                    f"Cannot edit missing {element_type} ID {original_id}."
                )


def _validate_no_collisions(elements_by_type, id_changes):
    for element_type, mapping in id_changes.items():
        existing_ids = set(elements_by_type[element_type].keys())
        source_ids = set(mapping.keys())
        target_ids = set(mapping.values())
        collisions = sorted((target_ids & existing_ids) - source_ids, key=int)
        if collisions:
            raise ValueError(
                f"Target {element_type} IDs already exist and would collide: "
                f"{', '.join(collisions[:10])}"
            )


def _apply_element_id_changes(root, id_changes):
    for element in root:
        if element.tag in id_changes and "id" in element.attrib:
            original_id = element.attrib["id"]
            if original_id in id_changes[element.tag]:
                element.attrib["id"] = id_changes[element.tag][original_id]

    for way in root.findall("way"):
        for nd in way.findall("nd"):
            original_ref = nd.attrib.get("ref", "")
            if original_ref in id_changes["node"]:
                nd.attrib["ref"] = id_changes["node"][original_ref]

    for relation in root.findall("relation"):
        for member in relation.findall("member"):
            member_type = member.attrib.get("type", "")
            original_ref = member.attrib.get("ref", "")
            if member_type in id_changes and original_ref in id_changes[member_type]:
                member.attrib["ref"] = id_changes[member_type][original_ref]


def _apply_tag_updates(root, regulatory_entries, id_changes):
    resolved_elements = get_elements_by_type(root)
    for entry in regulatory_entries:
        for member in entry["members"]:
            member_type = member["member_type"]
            original_ref = member["original_ref"]
            current_ref = id_changes.get(member_type, {}).get(original_ref, original_ref)
            target = resolved_elements.get(member_type, {}).get(current_ref)
            if target is None:
                continue

            for editable_tag in member["editable_tags"]:
                set_tag_value(target, editable_tag["key"], editable_tag["value"])


def export_osm_with_regulatory_id_changes(input_osm, output_osm, regulatory_entries):
    input_osm = Path(input_osm)
    output_osm = Path(output_osm)

    if not input_osm.is_file():
        raise FileNotFoundError(f"Input OSM file not found: {input_osm}")

    tree = ET.parse(input_osm)
    root = tree.getroot()
    elements_by_type = get_elements_by_type(root)
    id_changes = _collect_id_change_maps(regulatory_entries)

    _validate_requested_ids_exist(elements_by_type, id_changes)
    _validate_no_collisions(elements_by_type, id_changes)
    _apply_element_id_changes(root, id_changes)
    _apply_tag_updates(root, regulatory_entries, id_changes)

    try:
        ET.indent(tree, space="  ", level=0)
    except AttributeError:
        pass

    output_osm.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_osm, encoding="UTF-8", xml_declaration=True)

    changed_counts = {
        element_type: len(mapping)
        for element_type, mapping in id_changes.items()
    }

    return {
        "input_osm": str(input_osm),
        "output_osm": str(output_osm),
        "changed_counts": changed_counts,
    }
