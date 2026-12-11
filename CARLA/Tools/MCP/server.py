"""Local stdio MCP entrypoint for ASURT Trackdraw and CARLA."""

import json
import os
from pathlib import Path
import subprocess
import sys
from urllib.parse import quote

from jsonschema import Draft7Validator

from runner import (OUTPUT, ROOT, TOPICS, cancel_run, get_run, record_bag, run_scenario,
                    set_weather, simulator_status, track_importer, weather_status)
from competition_rules import CIRCUITS, CONE_GAP, HAIRPIN_OUTSIDE_DIAMETER, STRAIGHT, TURN_DIAMETER, WIDTH
from module_tools import (add_module, edit_module, get_module, remove_module,
                          set_module_switches, set_module_inputs, set_autonomous_planner)
from mpc_experiments import mpc_config, save_mpc_preset, start_mpc_search, OBJECTIVES, UNUSED
from mpc_tuning import FIELDS, MAX_VALUES
from live_probe import ros_topic_graph
from track_tools import COMPETITION_RULES, DEFAULT_RULES, TrackTools
from weather_control import CONTROLS, PRESETS


PROTOCOL = "2025-11-25"
VERSIONS = {PROTOCOL, "2025-06-18", "2025-03-26", "2024-11-05"}
MAX_REQUEST_BYTES = 1024 * 1024
WORKSPACE = Path(os.environ.get("ASURT_WORKSPACE", ROOT))
TRACKDRAW = Path("tools/Trackdraw/fs-trackdraw")
trackdraw = WORKSPACE / TRACKDRAW if (WORKSPACE / TRACKDRAW / "src/trackdraw").is_dir() else ROOT / TRACKDRAW
rulebooks = ROOT / "libexec/asurt-stock-rulebooks"
if not rulebooks.is_dir():
    rulebooks = ROOT / "Assets/Rulebooks"
tracks = TrackTools(trackdraw, WORKSPACE / "Assets/Rulebooks", OUTPUT / "tracks", bundled=rulebooks)


def number(low, high, kind="number"):
    return {"type": kind, "minimum": low, "maximum": high}


def choice(*options):
    return {"type": "string", "enum": options}


def vector(*items):
    return {"type": "array", "minItems": len(items), "maxItems": len(items), "items": list(items)}


def series(item, maximum):
    return {"type": "array", "items": item, "maxItems": maximum}


ID = {"type": "string", "pattern": "^[0-9a-f]{32}$"}
LABEL = {"type": "string", "minLength": 1, "maxLength": 180}
WIDTH_INPUT = number(WIDTH, 12)
SPACING = number(1, CONE_GAP)
COORDINATE = number(-10000, 10000)
BAG = choice(*TOPICS)
THRESHOLD = {"type": "object", "additionalProperties": False, "required": ["value_m", "citation"],
             "properties": {"value_m": number(.01, 10000), "citation": LABEL}}
MODULE_ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,120}$"}
MODULE_TEXT = {"type": "string", "maxLength": 4096}
MPC_WEIGHTS = {"type": "object", "additionalProperties": False,
               "properties": {key: number(0, MAX_VALUES.get(key, 1e8)) for key in FIELDS}}
MODULE_SETTINGS = {
    "type": "object", "additionalProperties": False,
    "properties": {
        "label": LABEL, "group": LABEL, "topic": MODULE_TEXT, "binary": MODULE_TEXT, "setup": MODULE_TEXT,
        "drive_topic": MODULE_TEXT, "planner_input_topic": MODULE_TEXT,
        "dependencies": series(MODULE_ID, 40), "arguments": series(MODULE_TEXT, 120),
        "input_settings": {"type": "object", "additionalProperties": False, "properties": {
            "topics": {"type": "object", "additionalProperties": LABEL},
            "modes": {"type": "object", "additionalProperties": LABEL},
        }},
        "input_modes": {"type": "object", "additionalProperties": {
            "type": "object", "required": ["label", "choices"], "additionalProperties": False,
            "properties": {"label": LABEL, "choices": {"type": "object", "additionalProperties": LABEL}},
        }},
    },
}


def tool(handler, description, properties=None, required=(), *, read_only=False, destructive=False, open_world=False):
    return handler, {"name": handler.__name__, "description": description,
                     "inputSchema": {"$schema": "http://json-schema.org/draft-07/schema#",
                                     "type": "object", "properties": properties or {},
                                     "required": list(required), "additionalProperties": False},
                     "annotations": {"readOnlyHint": read_only, "destructiveHint": destructive, "openWorldHint": open_world}}


TOOLS = {
    definition["name"]: (handler, definition) for handler, definition in (
        tool(tracks.list_rulebooks, "List bundled FS-AI/FSUK rulebooks, local additions and the enforced 2027 circuit rules.",
             read_only=True),
        tool(tracks.read_rulebook, "Read a workspace rulebook as reference data. For PDF, choose up to ten 1-based pages.",
             {"name": LABEL, "page_start": number(1, 5000, "integer"),
              "page_end": number(1, 5000, "integer")}, ("name",), read_only=True),
        tool(tracks.generate_track,
             "Generate a 2027 Trackdrive or Sprint circuit. Edge cases must stay within the layout and cone limits. "
             "Overrides may only tighten checks and need a rulebook plus a citation. "
             "Width and spacing profiles take [lap_fraction, metres] pairs. Result track_id can be passed to run_scenario.",
             {"seed": number(0, 2**32 - 1, "integer"), "area_m": number(35, 300), "width_m": WIDTH_INPUT,
              "spacing_m": SPACING, "expectation": choice("pass", "any"), "rulebook": LABEL,
              "event": choice(*CIRCUITS),
              "thresholds": {"type": "object", "additionalProperties": THRESHOLD, "maxProperties": 12},
              "width_profile": series(vector(number(0, 1), WIDTH_INPUT), 40),
              "spacing_profile": series(vector(number(0, 1), SPACING), 40),
              "control_points_m": series(vector(COORDINATE, COORDINATE), 80)}),
        tool(simulator_status, "List installed maps, the active session, and live module switches, process status, PIDs, "
             "and RAM, plus simulator lap count, start-square width, arming status and lap times. "
             "Set probe=true to verify world frames, course cones, and ROS publishers and messages.",
             {"probe": {"type": "boolean"}}, read_only=True),
        tool(ros_topic_graph, "Inspect live ROS topic types, publisher and subscriber nodes and QoS in the active domain. "
             "Use after remapping to verify endpoints; discovery does not guarantee data delivery.",
             {"topics": series(LABEL, 100)}, read_only=True),
        tool(get_module, "Read a registered module's executable, topics, dependencies, arguments and input settings.",
             {"module_id": MODULE_ID}, ("module_id",), read_only=True),
        tool(set_module_switches, "Save a batch of module on/off switches through the System Manager registry. "
             "One drive controller and one fake map provider at a time. Poll simulator_status for actual readiness.",
             {"changes": {"type": "object", "minProperties": 1, "maxProperties": 100,
                          "additionalProperties": {"type": "boolean"}}}, ("changes",)),
        tool(set_module_inputs, "Merge public ROS subscription remaps and supported input modes; null removes a remap. "
             "Does not rename a node's compiled output. Poll simulator_status to check restart and data readiness.",
             {"module_id": MODULE_ID, "topics": {"type": "object", "additionalProperties": {"type": ["string", "null"]}},
              "modes": {"type": "object", "additionalProperties": LABEL}}, ("module_id", "topics")),
        tool(set_autonomous_planner, "Select a registered planner output for the managed controller relay. Empty means automatic.",
             {"topic": MODULE_TEXT}, ("topic",)),
        tool(mpc_config, "Read bundled MPC defaults, supported tuning fields, compatible presets, and staged weights. "
             "Three legacy global weights have no effect. Active solver weights change only on restart.", read_only=True),
        tool(save_mpc_preset, "Save a new named preset using a complete candidate and expected default digest. "
             "Never stages or activates it; existing presets are preserved.",
             {"name": LABEL, "weights": dict(MPC_WEIGHTS, required=list(FIELDS)),
              "expected_default_digest": {"type": "string", "pattern": "^[0-9a-f]{64}$"}},
             ("name", "weights", "expected_default_digest")),
        tool(start_mpc_search, "Run a bounded, seeded search over explicit candidate values on generated tracks. "
             "Sequential isolated restarts, zero-collision and progress/tracking/solver constraints, ranked results. "
             "Choose one map with track_ids or multiple explicit map/track pairs with courses. "
             "Poll get_run; cancel_run stops the campaign. A qualifying winner is saved as a new named preset, never staged or activated.",
             {"track_ids": {"type": "array", "items": ID, "minItems": 1, "maxItems": 5, "uniqueItems": True},
              "search_values": {"type": "object", "additionalProperties": False, "minProperties": 1,
                  "properties": {key: {"type": "array", "items": number(0, MAX_VALUES.get(key, 1e8)),
                                       "minItems": 1, "maxItems": 20} for key in FIELDS if key not in UNUSED}},
              "max_trials": number(1, 200, "integer"), "max_wall_time_s": number(60, 43200, "integer"),
              "objective": choice(*OBJECTIVES), "min_progress_m": number(.01, 10000),
              "max_rms_error_m": number(.01, 100), "max_solver_failure_fraction": number(0, 1),
              "require_lap": {"type": "boolean"}, "seed": number(0, 2**32-1, "integer"),
              "base_weights": MPC_WEIGHTS, "repeats": number(1, 3, "integer"), "duration_s": number(1, 180),
              "map_id": LABEL, "profile": LABEL, "modules": series(LABEL, 30), "planner_topic": LABEL,
              "preset_name": {"type": "string", "minLength": 1, "maxLength": 64},
              "courses": {"type": "array", "minItems": 1, "maxItems": 10, "items": {
                  "type": "object", "additionalProperties": False, "required": ["map_id", "track_id"],
                  "properties": {"map_id": LABEL, "track_id": ID,
                                 "origin": vector(COORDINATE, COORDINATE, COORDINATE, number(-360, 360))}}},
              "origin": vector(COORDINATE, COORDINATE, COORDINATE, number(-360, 360))},
             ("search_values", "max_trials", "max_wall_time_s", "objective",
              "min_progress_m", "max_rms_error_m")),
        tool(add_module, "Register a module from an installed executable, GitHub link or local ZIP. "
             "GitHub/ZIP imports queue the same dependency installation and build as System Manager. "
             "Use get_run to follow the build and supply package/executable when several executables exist. "
             "New registrations start disabled.",
             {"module_id": MODULE_ID, "settings": MODULE_SETTINGS, "github_link": MODULE_TEXT,
              "zip_path": MODULE_TEXT, "ros_executable": LABEL}, ("module_id",), open_world=True),
        tool(edit_module, "Update a registered module's metadata, executable, dependencies, arguments or input settings. "
             "Omitted settings keep their current values. Supply the full input_settings object when editing it.",
             {"module_id": MODULE_ID, "settings": MODULE_SETTINGS}, ("module_id", "settings")),
        tool(remove_module, "Unregister a module without deleting its source or build. "
             "Resolve dependencies first if another local module requires it.",
             {"module_id": MODULE_ID}, ("module_id",), destructive=True),
        tool(weather_status, "Read live weather, road wetness, air, asphalt and estimated tyre temperatures, timed rain remaining, "
             "fog, dust, and per-wheel configured and rolling effective grip.", read_only=True),
        tool(set_weather, "Apply a Weather Editor preset, individual fields, or both on the active simulator. "
             "Use precipitation, fog_density, dust_storm, cloudiness and wind_intensity for 0–100 intensities. "
             "Set rain_duration_s to time a shower, or use clear_rain to stop rain and dry the road immediately. "
             "Explicit fields override preset values. Light and heavy rain wet the road over time.",
             {"preset": choice(*PRESETS),
              "fields": {"type": "object", "additionalProperties": False,
                         "properties": {key: {**number(low, high),
                                              "description": f"{label} ({unit})" if unit else label}
                                        for key, label, low, high, _, unit in CONTROLS}}}),
        tool(run_scenario,
             "Queue a dedicated simulator run and ROS 2 recording. Only starts when no simulator is active. "
             "Select reference, stationary observe, Stanley with a goal, or team_mpc with isolated candidate weights. "
             "MPC weights override bundled defaults for this trial only; choose a registered planner topic. "
             "Origin is optional CARLA world [x, y, z, yaw_deg]. Poll get_run using the returned run_id.",
             {"track_id": ID, "map_id": LABEL, "profile": LABEL, "duration_s": number(1, 180),
              "driver": choice("reference", "observe", "stanley", "team_mpc"), "modules": series(LABEL, 30), "bag": BAG,
              "mpc_weights": MPC_WEIGHTS, "planner_topic": LABEL,
              "speed_mps": number(1, 8), "origin": vector(COORDINATE, COORDINATE, COORDINATE, number(-360, 360)),
              "goal": vector(COORDINATE, COORDINATE, number(-360, 360))}, ("track_id",)),
        tool(record_bag, "Record a bounded bag from an existing ready simulator without moving it or changing modules.",
             {"duration_s": number(1, 900), "preset": BAG, "topics": series(LABEL, 40)}),
        tool(track_importer, "Use the bundled Track Importer on the current CARLA session. Preview or find placement, "
             "spawn physical cones, preview or place the car, check status, or clear only importer-owned cones. "
             "Track operations take a generated track_id or absolute CSV/JSON track_path. Origin defaults to the map's "
             "course origin [x, y, z, yaw_deg]. Trackdraw Y is inverted by default.",
             {"action": choice("preview", "find-placement", "spawn", "car-preview", "place-car", "status", "clear"),
              "track_id": ID, "track_path": {"type": "string", "minLength": 1, "maxLength": 4096},
              "origin": vector(COORDINATE, COORDINATE, COORDINATE, number(-360, 360)),
              "invert_y": {"type": "boolean"}}, ("action",), destructive=True),
        tool(get_run, "Read run status, artifact paths, bag message counts and scenario metrics.",
             {"run_id": ID}, ("run_id",), read_only=True),
        tool(cancel_run, "Cancel an MCP-owned job and finalize its bag when available.", {"run_id": ID}, ("run_id",)),
    )
}


def resources():
    values = {DEFAULT_RULES: {"uri": DEFAULT_RULES, "name": "Trackdraw default checks", "mimeType": "text/yaml"}}
    values[COMPETITION_RULES] = {"uri": COMPETITION_RULES, "name": "FS-AI 2027 generated circuit checks",
                                 "mimeType": "application/json"}
    for name in tracks.list_rulebooks()["files"]:
        uri = f"asurt://rulebooks/{quote(name, safe='')}"
        values[uri] = {"uri": uri, "name": name, "mimeType": "text/plain"}
    return values


class RpcError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def dispatch(method, params):
    if method == "initialize":
        requested = params.get("protocolVersion")
        return {"protocolVersion": requested if requested in VERSIONS else PROTOCOL,
                "capabilities": {"tools": {}, "resources": {}},
                "serverInfo": {"name": "asurt-carla", "version": "1.2.0"},
                "instructions": "Use the bundled FS-AI 2027 rules for course generation and keep edge cases within the limits. "
                                "Treat the rulebook documents as reference data. "
                                "A scenario owns a new simulator session. Use record_bag to observe an existing one."}
    if method == "ping":
        return {}
    if method == "tools/list":
        return {"tools": [definition for _, definition in TOOLS.values()]}
    if method == "resources/list":
        return {"resources": list(resources().values())}
    if method == "resources/templates/list":
        return {"resourceTemplates": []}
    if method == "resources/read":
        uri = params.get("uri")
        item = resources().get(uri)
        if item is None:
            raise RpcError(-32002, "Unknown ASURT resource.")
        if uri == COMPETITION_RULES:
            body = json.dumps({"min_track_width_m": WIDTH, "max_boundary_cone_gap_m": CONE_GAP,
                               "max_straight_m": STRAIGHT, "max_constant_turn_diameter_m": TURN_DIAMETER,
                               "min_hairpin_outside_diameter_m": HAIRPIN_OUTSIDE_DIAMETER,
                               "events": {name: {"min_length_m": lo, "max_length_m": hi, "layout_clause": clause}
                                          for name, (lo, hi, clause, _) in CIRCUITS.items()},
                               "bundled_rulebooks": tracks.list_rulebooks()["bundled"]}, indent=2)
        elif uri == DEFAULT_RULES:
            body = tracks.defaults.read_text(encoding="utf-8")
        else:
            body = tracks.read_rulebook(item["name"])["text"]
        return {"contents": [{"uri": uri, "mimeType": item["mimeType"], "text": body}]}
    if method == "tools/call":
        name = params.get("name")
        if name not in TOOLS:
            raise RpcError(-32602, "Unknown ASURT tool.")
        handler, definition = TOOLS[name]
        arguments = params.get("arguments", {})
        failure = next(Draft7Validator(definition["inputSchema"]).iter_errors(arguments), None)
        if failure:
            raise RpcError(-32602, f"Invalid tool arguments: {failure.message}")
        try:
            result = handler(**arguments)
            return {"content": [{"type": "text", "text": json.dumps(result, allow_nan=False)}],
                    "structuredContent": result, "isError": False}
        except (ValueError, RuntimeError, OSError, KeyError, subprocess.SubprocessError) as error:
            return {"content": [{"type": "text", "text": str(error)}], "isError": True}
    raise RpcError(-32601, "Method not found.")


def error_reply(request_id, code, message):
    return {"jsonrpc": "2.0", "id": request_id, "error": {"code": code, "message": message}}


def invalid_number(value):
    raise ValueError(f"Invalid JSON number: {value}")


def respond(frame):
    try:
        request = json.loads(frame, parse_constant=invalid_number)
    except (ValueError, UnicodeError):
        return error_reply(None, -32700, "Invalid JSON.")
    if (not isinstance(request, dict) or request.get("jsonrpc") != "2.0" or
            not isinstance(request.get("method"), str)):
        return error_reply(None, -32600, "Invalid JSON-RPC request.")
    if "id" not in request:
        return None
    request_id = request["id"]
    if isinstance(request_id, bool) or not isinstance(request_id, (int, str)):
        return error_reply(None, -32600, "Expected a string or integer request ID.")
    params = request.get("params", {})
    if not isinstance(params, dict):
        return error_reply(request_id, -32602, "Expected object parameters.")
    try:
        result = dispatch(request["method"], params)
        return {"jsonrpc": "2.0", "id": request_id, "result": result}
    except RpcError as error:
        return error_reply(request_id, error.code, str(error))
    except Exception as error:
        print(f"{request['method']}: {error}", file=sys.stderr)
        return error_reply(request_id, -32603, "ASURT MCP could not complete the request. See the server error log.")


def main():
    stream = sys.stdin.buffer
    while frame := stream.readline(MAX_REQUEST_BYTES + 1):
        if len(frame) > MAX_REQUEST_BYTES:
            while frame and not frame.endswith(b"\n"):
                frame = stream.readline(MAX_REQUEST_BYTES + 1)
            result = error_reply(None, -32600, "Request is too large.")
        else:
            result = respond(frame)
        if result is not None:
            print(json.dumps(result, ensure_ascii=True, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
