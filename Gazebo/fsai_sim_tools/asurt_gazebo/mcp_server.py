"""MCP stdio endpoint for the Gazebo System Manager's local session."""
import argparse
from concurrent.futures import Future
import json
import os
from pathlib import Path
from queue import Empty, Full, Queue
from select import select
import socket
from socketserver import StreamRequestHandler, ThreadingUnixStreamServer
import sys
from threading import Thread

from .installation import UpdateClient

MAX_REQUEST = 128 * 1024
VERSIONS = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")


def arg(kind, **details):
    return {"type": kind, **details}


def tool(description, fields=None, required=()):
    return {"description": description, "inputSchema": {"type": "object", "properties": fields or {},
                                                        "required": list(required), "additionalProperties": False}}


WORLD = arg("string", enum=["empty", "acceleration", "skidpad"])
TEXT, FLAG, NUMBER = arg("string"), arg("boolean"), arg("number")
TOOLS = {
    "simulator_status": tool("Read the Gazebo world, brake, planner, controller and run state."),
    "list_maps": tool("List the stock Gazebo worlds."),
    "start_simulator": tool("Start or switch the manager's Gazebo world.", {"world": WORLD, "headless": FLAG}),
    "stop_simulator": tool("Stop the manager's Gazebo session and its owned tools."),
    "list_modules": tool("List Gazebo modules, enabled switches, topics and process RAM."),
    "set_module_enabled": tool("Set a module's enabled switch.", {"id": TEXT, "enabled": FLAG}, ("id", "enabled")),
    "select_planner": tool("Select an enabled planner. An empty ID enables automatic single-planner selection.",
                           {"id": TEXT}, ("id",)),
    "get_sim_settings": tool("Read cone faults, spawn variations and planner selection."),
    "set_sim_settings": tool("Apply map faults and spawn variations.", {"values": arg("object")}, ("values",)),
    "set_brake": tool("Latch the brake or explicitly request ROS authority with the normal readiness checks.",
                      {"engaged": FLAG}, ("engaged",)),
    "import_cone_track": tool("Spawn a local CSV or JSON track on Empty Asphalt.",
                              {"path": TEXT, "x": NUMBER, "y": NUMBER, "yaw": NUMBER, "mirror_y": FLAG,
                               "scale": NUMBER}, ("path",)),
    "clear_imported_track": tool("Remove the current imported cone track."),
    "place_car_at_start": tool("Place the car at the active course start and hold the brake.", {"offset": NUMBER}),
    "weather_status": tool("Read weather, standing water, temperatures and applied road grip."),
    "set_weather_preset": tool("Apply a Gazebo weather preset.",
                               {"preset": arg("string", enum=["Clear", "Overcast", "Light rain", "Heavy rain", "Fog", "Dust", "Wet road", "Night"])},
                               ("preset",)),
    "set_weather": tool("Apply writable fields such as wetness_pct, standing_water_pct, dust and fog_visibility.",
                        {"changes": arg("object")}, ("changes",)),
    "list_ros_topics": tool("List discovered ROS topics and types in the Gazebo domain."),
    "open_rviz": tool("Open a Gazebo RViz preset.",
                      {"preset": arg("string", enum=["Perception", "Mapping", "Planning", "Control"])}, ("preset",)),
    "open_ros_bags": tool("Open the installed ASURT recorder and isolated bag playback."),
}


def socket_path(state, domain):
    return Path(state) / f"gazebo-{domain}.sock"


def validate(name, arguments):
    if name not in TOOLS:
        raise ValueError(f"Unknown Gazebo tool {name!r}.")
    schema = TOOLS[name]["inputSchema"]
    fields = schema["properties"]
    if not isinstance(arguments, dict) or set(arguments) - fields.keys() or set(schema["required"]) - arguments.keys():
        raise ValueError(f"Invalid arguments for {name}.")
    kinds = {"string": str, "boolean": bool, "number": (int, float), "object": dict}
    for key, value in arguments.items():
        spec = fields[key]
        if not isinstance(value, kinds[spec["type"]]) or (spec["type"] == "number" and isinstance(value, bool)):
            raise ValueError(f"Invalid type for {key}.")
        if "enum" in spec and value not in spec["enum"]:
            raise ValueError(f"Invalid value for {key}.")


class Handler(StreamRequestHandler):
    def handle(self):
        self.request.settimeout(125)
        reply = Future()
        try:
            raw = self.rfile.readline(MAX_REQUEST + 1)
            if len(raw) > MAX_REQUEST:
                raise ValueError("Gazebo MCP request is too large.")
            if not raw:
                return
            request = json.loads(raw)
            name, arguments = request["name"], request.get("arguments", {})
            validate(name, arguments)
            self.server.requests.put_nowait((name, arguments, reply))
            result = {"result": reply.result(timeout=120)}
        except Full:
            result = {"error": "The Gazebo manager request queue is full."}
        except Exception as exc:
            reply.cancel()
            result = {"error": str(exc) or "The Gazebo manager did not complete the request."}
        try:
            self.wfile.write(json.dumps(result).encode() + b"\n")
        except OSError:
            pass


class ManagerEndpoint:
    def __init__(self, state, domain):
        self.requests = Queue(maxsize=16)
        self.path = socket_path(state, domain)
        if self.path.is_socket():
            self.path.unlink()
        self.server = ThreadingUnixStreamServer(str(self.path), Handler)
        self.server.daemon_threads = True
        self.server.requests = self.requests
        self.path.chmod(0o600)
        Thread(target=self.server.serve_forever, kwargs={"poll_interval": .1},
               name="gazebo-mcp-endpoint", daemon=True).start()

    def take(self):
        try:
            return self.requests.get_nowait()
        except Empty:
            return None

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.path.unlink(missing_ok=True)


def call(path, name, arguments):
    validate(name, arguments)
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(125)
        try:
            connection.connect(str(path))
        except (FileNotFoundError, ConnectionRefusedError):
            raise RuntimeError(f"Open the Gazebo System Manager for this domain. Endpoint: {path}") from None
        connection.sendall(json.dumps({"name": name, "arguments": arguments}).encode() + b"\n")
        with connection.makefile("rb") as stream:
            result = json.loads(stream.readline())
    if "error" in result:
        raise RuntimeError(result["error"])
    return result["result"]


def response(path, request):
    method = request["method"]
    params = request.get("params", {})
    if method == "initialize":
        version = params.get("protocolVersion")
        return {"protocolVersion": version if version in VERSIONS else VERSIONS[0],
                "capabilities": {"tools": {}}, "serverInfo": {"name": "asurt-gazebo", "version": "0.1.0"}}
    if method == "tools/list":
        return {"tools": [{"name": name, **schema} for name, schema in TOOLS.items()]}
    if method == "tools/call":
        try:
            result = call(path, params["name"], params.get("arguments", {}))
            return {"content": [{"type": "text", "text": json.dumps(result, ensure_ascii=False)}]}
        except (ValueError, RuntimeError, OSError, KeyError) as exc:
            return {"isError": True, "content": [{"type": "text", "text": str(exc)}]}
    if method == "ping":
        return {}
    raise KeyError(method)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, default=87)
    parser.add_argument("--state", type=Path, default=Path(os.environ.get(
        "ASURT_GAZEBO_STATE", Path.home() / ".local/state/asurt-gazebo")))
    args = parser.parse_args()
    path = socket_path(args.state, args.domain)
    with UpdateClient() as client:
        serve(path, client)


def input_lines(client):
    fd = sys.stdin.fileno()
    pending = b""
    while not client.requested():
        if not select([fd], [], [], .2)[0]:
            continue
        chunk = os.read(fd, 65536)
        if not chunk:
            if pending:
                yield pending
            return
        pending += chunk
        while b"\n" in pending:
            line, _, pending = pending.partition(b"\n")
            yield line


def serve(path, client):
    for line in input_lines(client):
        try:
            request = json.loads(line)
            if not isinstance(request, dict):
                raise ValueError("Expected a JSON-RPC object.")
        except ValueError:
            print(json.dumps({"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Invalid request"}}),
                  flush=True)
            continue
        if "id" not in request:
            continue
        reply = {"jsonrpc": "2.0", "id": request["id"]}
        try:
            reply["result"] = response(path, request)
        except (KeyError, TypeError) as exc:
            reply["error"] = {"code": -32601, "message": str(exc)}
        print(json.dumps(reply), flush=True)


if __name__ == "__main__":
    main()
