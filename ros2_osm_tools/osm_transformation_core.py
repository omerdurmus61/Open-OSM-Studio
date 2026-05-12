#!/usr/bin/env python3

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from pyproj import CRS, Transformer


DEFAULT_TRANSFORMATION_MATRIX = [
    [0.407528907061, -0.912375211716, 0.038622945547, -807.186279296875],
    [0.909987628460, 0.409275591373, 0.066453099251, 289.596130371094],
    [-0.076437585056, 0.008064846508, 0.997041821480, -12.739235877991],
    [0.0, 0.0, 0.0, 1.0],
]


def read_projector_info(yaml_path):
    yaml_path = Path(yaml_path)
    with yaml_path.open("r", encoding="utf-8") as file:
        data = yaml.safe_load(file) or {}

    origin = data.get("map_origin")
    if not isinstance(origin, dict):
        raise ValueError("map_projector_info.yaml is missing 'map_origin'.")

    lat0 = float(origin["latitude"])
    lon0 = float(origin["longitude"])
    alt0 = float(origin.get("altitude", 0.0))
    scale_factor = float(data.get("scale_factor", 1.0))

    return {
        "latitude": lat0,
        "longitude": lon0,
        "altitude": alt0,
        "scale_factor": scale_factor,
    }


def create_tm_to_geo_transformer(latitude, longitude, scale_factor):
    crs_geographic = CRS.from_epsg(4326)
    crs_tm = CRS.from_proj4(
        f"+proj=tmerc "
        f"+lat_0={latitude} "
        f"+lon_0={longitude} "
        f"+k={scale_factor} "
        f"+x_0=0 "
        f"+y_0=0 "
        f"+ellps=WGS84 "
        f"+units=m "
        f"+no_defs"
    )

    return Transformer.from_crs(crs_tm, crs_geographic, always_xy=True)


def get_tag_value(node, key):
    for tag in node.findall("tag"):
        if tag.attrib.get("k") == key:
            return tag.attrib.get("v")
    return None


def set_tag_value(node, key, value):
    for tag in node.findall("tag"):
        if tag.attrib.get("k") == key:
            tag.set("v", str(value))
            return

    tag = ET.SubElement(node, "tag")
    tag.set("k", key)
    tag.set("v", str(value))


def apply_matrix(x, y, z, matrix):
    return (
        matrix[0][0] * x + matrix[0][1] * y + matrix[0][2] * z + matrix[0][3],
        matrix[1][0] * x + matrix[1][1] * y + matrix[1][2] * z + matrix[1][3],
        matrix[2][0] * x + matrix[2][1] * y + matrix[2][2] * z + matrix[2][3],
    )


def validate_matrix(matrix):
    if len(matrix) != 4:
        raise ValueError("Transformation matrix must have 4 rows.")

    normalized = []
    for row_index, row in enumerate(matrix):
        if len(row) != 4:
            raise ValueError(
                f"Transformation matrix row {row_index + 1} must have 4 values."
            )
        normalized.append([float(value) for value in row])

    return normalized


def transform_osm(input_osm, output_osm, projector_yaml, matrix):
    input_osm = Path(input_osm)
    output_osm = Path(output_osm)
    projector_yaml = Path(projector_yaml)

    if not input_osm.is_file():
        raise FileNotFoundError(f"Input OSM file not found: {input_osm}")
    if not projector_yaml.is_file():
        raise FileNotFoundError(f"Projector YAML file not found: {projector_yaml}")

    matrix = validate_matrix(matrix)
    projector_info = read_projector_info(projector_yaml)
    tm_to_geo = create_tm_to_geo_transformer(
        latitude=projector_info["latitude"],
        longitude=projector_info["longitude"],
        scale_factor=projector_info["scale_factor"],
    )

    tree = ET.parse(input_osm)
    root = tree.getroot()

    updated_nodes = 0
    skipped_nodes = 0

    for node in root.findall("node"):
        local_x = get_tag_value(node, "local_x")
        local_y = get_tag_value(node, "local_y")

        if local_x is None or local_y is None:
            skipped_nodes += 1
            continue

        x = float(local_x)
        y = float(local_y)
        ele_value = get_tag_value(node, "ele")
        z = float(ele_value) if ele_value is not None else 0.0

        x_new, y_new, z_new = apply_matrix(x, y, z, matrix)
        lon_new, lat_new = tm_to_geo.transform(x_new, y_new)

        node.set("lat", f"{lat_new:.12f}")
        node.set("lon", f"{lon_new:.12f}")
        set_tag_value(node, "local_x", f"{x_new:.12f}")
        set_tag_value(node, "local_y", f"{y_new:.12f}")
        set_tag_value(node, "ele", f"{z_new:.12f}")

        updated_nodes += 1

    try:
        ET.indent(tree, space="  ", level=0)
    except AttributeError:
        pass

    output_osm.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_osm, encoding="UTF-8", xml_declaration=True)

    return {
        "input_osm": str(input_osm),
        "output_osm": str(output_osm),
        "projector_yaml": str(projector_yaml),
        "updated_nodes": updated_nodes,
        "skipped_nodes": skipped_nodes,
    }
