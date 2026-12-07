# Using the Prime Lite MCP Server (Hackathon Edition)

Version 1.0 · November 2026 · Lite Division

This document is for participants of our hackathon. It explains how to use the MCP service on Prime Lite. No ROS background and no reading of our source code are required; Python, or a client such as Claude Desktop or Cline, is enough to get started.

The document has three parts. Section 0 covers the concepts behind MCP and agents. Sections 1 to 3 describe the robot's structure and its tools. Section 4 onwards contains examples you can copy directly. If time is short, read "Setup", Section 2 and Section 4, and consult [`mcp_usage.md`](mcp_usage.md) for detailed parameters of any tool.

---

## Setup

### What is provided, and what you configure

The robots are assembled on site. Each team gets at least one Lite (two arms, three cameras). The MCP server runs on a personal PC, which serves as the robot-side host computer in our design; you will have administrator access to that machine.

The following three items are configured by each team. The organisers do not provide them:

| Item | Owner | Notes |
|---|---|---|
| Network | Each team | The organisers do not build the network. Make sure the PC running the MCP service and your development machine can reach each other; `ping` is enough to check |
| PC IP address | Each team (admin access) | Static or DHCP both work. Record the address on your team's whiteboard so you can find the machine later |
| Access token | Each team | Choose a string and pass it via the `mcp_auth_tokens` parameter or the `MCP_AUTH_TOKEN` environment variable. Tokens are not distributed centrally |

Bringing the service up on that PC the first time takes roughly the following steps (see the repository README for exact dependencies):

```bash
# 0) Repository address as provided by the organisers (private repository)
git clone <repository> && cd lite_mcp_server

# 1) Dependencies. If the system Python is protected by PEP 668 (Ubuntu 23.04+, Debian 12+),
#    use --user --break-system-packages or a virtual environment.
pip install --user --break-system-packages numpy PyYAML "mcp>=1.8" uvicorn "pillow>=10"

# 2) Build this package
colcon build --packages-select lite_mcp_server && source install/setup.bash

# 3) Set a token and listen on all interfaces (the default is localhost only)
export MCP_AUTH_TOKEN='<your token>'
ros2 launch lite_mcp_server motion_server.launch.py mcp_host:=0.0.0.0 mcp_port:=8765
```

Once running, the MCP endpoint is `http://<PC IP>:8765/mcp`.

Note that if `mcp_host` is anything other than `127.0.0.1`, the server requires a token and refuses to start without one. This is intentional: it prevents an unauthenticated service from running on a shared network.

### Read-only self-check

Before commanding any motion, confirm that the service is reachable. The repository includes a read-only probe that sends no motion commands:

```bash
pip install "mcp>=1.8"
python examples/hackathon_probe.py --url http://<PC IP>:8765/mcp --token '<your token>'
```

It prints the supported interfaces, joint angles and end-effector position, and saves one head-camera frame as `head.jpg`. If this succeeds, network, token and client configuration are all correct; most remaining problems will be elsewhere. If it fails, see Section 6.

### Three ground rules

**1. Nothing moves until you arm.** Motion commands are accepted only after `arm(confirm=true)`. The `confirm` parameter exists to force a human check: the workspace, the speed, and the area around the robot.

**2. Only one target at a time.** A new target cancels the previous one, including a target that is still being planned. The robot should have exactly one source of commands; this is by design.

**3. `stop()` does not stop everything.** It halts streaming, cancels the running plan and disarms. Downstream still applies its own timeout behaviour, holding the last target or entering DWELL.

One more fact needs to be stated plainly: **Lite currently has no emergency stop.** It is a 3D-printed prototype; there is no physical E-stop button, and the software E-stop is not implemented. The only way to stop it immediately is to cut power. Therefore: start with `speed_scale` between 0.1 and 0.2; keep people outside the workspace; keep the power switch within reach.

---

## 0. How MCP Relates to Agents

This chapter does not touch the robot; it only establishes the concepts. It comes first because you will keep running into the same three questions: why a tool rejected a command, whether a successful return means the motion finished, and why the model picked the wrong tool. All three are answered here.

The chapter follows Chapter 10, "Model Context Protocol (MCP)", of the open book *Agentic Design Patterns* (<https://github.com/evoiz/Agentic-Design-Patterns>), trimmed for a two-day event.

### 0.1 The limits of a model

A large model predicts the next piece of text. Asked to plan "put the block in the box", it will produce a sensible sequence: open the gripper, move above the block, descend, close, lift.

That is where it stops. It has no live data, so it does not know where the block is right now. It has no actuators, so it cannot close the gripper. It has no feedback, so it does not know whether the previous step succeeded.

The difference between an agent and a chat model is not intelligence; it is whether those three gaps have been filled. The fix is straightforward: provide a set of callable tools and put the model inside a loop.

```
1. Observe: place the current state and the previous result into the context
2. Decide: the model chooses whether to call a tool, which one, and with what arguments
3. Act: an external program performs the work (query a database, send a request, drive the robot)
4. Feed back: the result (success, failure or data) becomes new context and the loop restarts
```

Once the loop exists, the model can affect the outside world. MCP addresses how steps 2 to 4 are standardised.

### 0.2 What MCP provides: a common interface

Before MCP, every tool had to be adapted to every model: three models times ten tools means thirty pieces of glue code, all of which change when a model changes.

MCP (Model Context Protocol) turns this into N plus M: the tool provider exposes the capability once, and any MCP-capable agent can use it. The usual analogy is USB-C: the port does not provide devices, but anything built to the specification plugs in.

In short, MCP specifies how capabilities are discovered, how they are invoked, and how results are returned.

### 0.3 MCP versus tool calling

The two are often treated as synonyms, but they sit at different layers.

| Aspect | Tool calling (function calling) | MCP |
|---|---|---|
| Who defines the format | Each model vendor, incompatible across vendors | An open standard, vendor-neutral |
| Scope | One invocation of a function that already exists | A framework for discovery, invocation and return |
| Architecture | One-to-one: model and tool code inside the application | Client and server: one client can connect to many servers |
| Tool source | Written into the context when the application starts | Discovered at runtime by the client (`tools/list`) |
| Reuse | Tied to that application and that model | Servers are standalone and any client can connect |

The distinction in two sentences:

* Tool calling answers "how does the model express that it wants a particular function";
* MCP answers "how does the model learn which capabilities exist, how does it connect, and how do results come back".

They do not conflict. Inside an MCP client, the model's tool-calling ability still decides which tool to use; MCP handles the outer discovery and connection layer.

### 0.4 Roles involved in one call

Besides the model and the tool, two more layers sit in between. Understanding them tells you where to look when something fails.

```
   Model (decides what to do next, whether to call a tool)
        ^ context
   Host application (runs the model, owns the session) + Client (handshake, list tools, invoke, receive)
        ^ JSON-RPC (stdio or Streamable HTTP)
   MCP server (exposes real capabilities as tools / resources / prompts; authenticates, validates, executes)
        ^ read / write
   The real world (databases, file systems, the robot itself)
```

| Role | Responsibility |
|---|---|
| Model | Decide what this step should be and whether to call a tool |
| Host application (Claude Desktop, your script) | Run the model, manage the session, decide whether a call is allowed |
| Client | The connection to one server: handshake, tool listing, invocation, result handling |
| Server | Expose real capabilities as interfaces; authenticate and execute |
| Backend service | The system that actually does the work (database, API, robot controller) |

A call has five steps. When something breaks, identify which step failed:

1. Discovery: the client asks the server what it can do; the server returns a list;
2. Formation: the model selects a tool from the list and fills in arguments;
3. Transmission: the client sends the call in the protocol format;
4. Execution: the server authenticates, validates and acts. Failure here is common;
5. Feed-back: the result or error returns to the client, enters the context, and the next round begins.

The corresponding sequence (GitHub renders this; if you cannot see the diagram, read the five steps above):

```mermaid
sequenceDiagram
  participant U as User
  participant H as Host application (with client)
  participant M as Model
  participant S as MCP server
  U->>H: Raise the left hand 5 cm
  H->>S: initialize (handshake: protocol version and capabilities)
  H->>S: tools/list
  S-->>H: [arm, get_ee_state, get_camera_image, ...]
  H->>M: context plus the tool list
  M-->>H: call get_ee_state(arm="left")
  H->>S: tools/call {"name":"get_ee_state","arguments":{"arm":"left"}}
  S-->>H: {"ok":true,"arms":{"left":{...}}}
  H->>M: feed the result back
  M-->>H: call move_pose_linear(...)
  H->>S: tools/call {...}
  S-->>H: {"ok":true,...}
  H-->>U: raised 5 cm
```

Step 2 hides a detail that is easy to miss: the model chooses from the list it was given. Whether tool names, descriptions and parameter docs are clear decides whether it picks correctly. A tool's description is written for the model, not for humans; it is the basis of the model's judgement, a point that recurs throughout Section 3.

### 0.5 The three primitives a server can expose

| Primitive | Who decides to use it | Meaning | Example |
|---|---|---|---|
| tools | The model | Callable functions: read live data, or change external state | `send_email`, `move_pose_linear` |
| resources | The application (host) | Read-only data that can be attached to the context | A log file, a table |
| prompts | The user | Preset instruction templates, usually slash commands | `/summarise this report` |

A one-line mnemonic: tools act, resources are read, prompts shape how you ask.

Two advanced primitives (sampling and elicitation) let a server request the model or the user; they are not used here.

### 0.6 Message format and transports

MCP uses JSON-RPC 2.0. The messages are ordinary JSON:

```jsonc
// Client: which tools exist?
{"jsonrpc": "2.0", "id": 2, "method": "tools/list", "params": {}}

// Server: the tool list (what the model sees is name / description / inputSchema)
{"jsonrpc": "2.0", "id": 2, "result": {"tools": [
  {"name": "read_temperature",
   "description": "Return the current temperature for a city, in Celsius",
   "inputSchema": {"type": "object",
                   "properties": {"city": {"type": "string"}},
                   "required": ["city"]}}
]}}

// Client: invoke
{"jsonrpc": "2.0", "id": 3, "method": "tools/call",
 "params": {"name": "read_temperature", "arguments": {"city": "beijing"}}}
```

Two transports carry these messages. Business messages begin only after the `initialize` handshake:

| Transport | How it runs | Suitable for |
|---|---|---|
| stdio | The client starts the server as a child process and exchanges JSON over standard input/output | Local, single user, simplest to configure; most clients support only this |
| Streamable HTTP | The server is a long-running service; clients reach a URL over HTTP POST (optionally with an SSE stream) | Cross-machine use, multiple clients, authentication. Prime Lite uses this |

### 0.7 Six common problems when designing tool interfaces

This section explains why our 20 tools look the way they do. You are a user today, but you will hit these the moment you wrap a server yourselves.

**1. Wrapping an existing API as-is is rarely enough.** Agent behaviour is non-deterministic; if the underlying interface lacks filtering, pagination or sorting, it becomes slow and error-prone at scale. Our interfaces take a target and let you poll progress rather than returning an entire trajectory.

**2. Data the model cannot read is as good as missing.** A document service that only returns PDFs is nearly useless to a model. That is why the camera tool passes the native 720p frame through (no downscale), re-encodes it, and returns one image instead of a raw stream.

**3. Security has to be designed in.** If it can connect, it can act; you need authentication, least privilege and auditability. Ours uses a bearer token plus a whitelist: `launch_policy` can only start models from the registry, and cannot run arbitrary commands.

**4. Error messages must be readable by the model.** A stack trace only produces an apology; a stated cause and next step may produce a corrected attempt. So every tool returns `{"ok": false, "reason": "..."}` instead of raising.

**5. More tools is not better.** Every description consumes context; past a couple of dozen, models start choosing wrongly. Our 20 tools are grouped, each with a clear scope (see Section 3).

**6. Local and remote are different deployments.** Local stdio is fast and isolated; remote HTTP is shareable and scalable but needs network and auth. We chose remote because one robot serves many clients.

### 0.8 Summary

```
The real world (databases, file systems, the robot)
      ^ read / write
MCP server: exposes capabilities as tools / resources / prompts; authenticates, validates, executes
      ^ JSON-RPC (stdio or Streamable HTTP)
Host application and client: discover tools, invoke them, return results to the context
      ^ context
Model: decides whether to call a tool, change arguments, or finish
```

Three conclusions:

1. An agent is a model plus an observe-decide-act-feed-back loop;
2. MCP standardises the act step: discoverable capabilities, a defined call format, agreed result semantics;
3. Tool descriptions are documentation for the model, and their quality directly affects tool selection.

### 0.9 Applying this to Prime Lite

The above is general background. On Prime Lite things are simpler.

The server code is written (it is this repository), but you must deploy it on that PC; it is not running out of the box. Once started, it is a node called `motion_server` that exposes state queries, images, motion targets and policy switching as 20 tools. You do not implement a server; you act as the host application and client.

That leaves two tasks:

1. Connect to it (Section 2);
2. Implement your task logic with these 20 tools inside the loop from Section 0.1 (Section 4 has copy-ready examples).

The next two chapters describe the system structure and the connection.

---

## 1. System Structure

### 1.1 Overview

A mobile manipulator with two arms and three cameras. The lower layer is our own motion control (MIT and CSP controller families, 100 Hz interpolation upsampling). The upper layer can host several kinds of policy models, such as OpenPI, Diffusion Policy (DP), ACT, GR00T and PhysBrain VLA, and can record data in LeRobot format. LeRobot is an open-source toolchain and data-format standard; it is not itself a policy model.

The MCP server sits between "instructions from a person or an agent" and "the robot's 30 Hz command stream".

In the terms of Section 0.4: the agent in layer 2 is the host application and client, `motion_server` in layer 3 is the server, and that connection is the robot's only external entry point.

### 1.2 Layered structure

```
+---------------------------------------------------------------------+
| 1. Interaction layer     front end built by each team                |
|                          (task description, status, controls)        |
+---------------------------------------------------------------------+
| 2. Orchestration layer   data/compute orchestration                  |
|                          (checkpoint management, online data)        |
|                          behaviour orchestration                     |
|                          (state machines / Agent)                    |
|                                              |                       |
|                                    +---------v---------+             |
|                                    |    MCP tools      |  <- you     |
|                                    +---------+---------+             |
+----------------------------------------------|-----------------------+
| 3. Policy layer   training and data tooling:                         |
|                   OpenPI / LeRobot / GR00T / PhysBrain VLA           |
|                   arbiter (who produces the command)                 |
|                   teleoperation: ArucoUMI / VR / isomorphic          |
|                   MCP interpolator (0.01 Hz -> 30 Hz) <- this repo    |
|                   data recording: RoboDriver                         |
+----------------------------------------------|-----------------------+
| 4. Motion control layer   joint passthrough / compliance (impedance) |
|                           + IK (MoveIt -> Pinocchio)                 |
|                           base control / 100 Hz upsampling           |
+----------------------------------------------|-----------------------+
| 5. Hardware abstraction layer                                        |
|                           MIT: zero_torque / hold / tracking         |
|                           CSP: monitor / hold / tracking             |
|                           three cameras (head, left wrist, right)    |
|                           simulation: RoboTwin2.0, SAPIEN            |
+---------------------------------------------------------------------+
```

In the figure, LeRobot in layer 3 belongs to the training and data toolchain: data format, collection and training
workflow. It is not a policy model. OpenPI, GR00T and PhysBrain VLA are models or model frameworks;
Diffusion Policy and ACT are small policy models that can be trained within that ecosystem.

Mermaid version (rendered by GitHub):

```mermaid
flowchart TB
  A["1. Interaction layer<br/>front end per team"] --> B["2. Orchestration layer<br/>data/compute orchestration · behaviour orchestration (Agent)"]
  B -->|"MCP tools (20)"| C["3. Policy layer<br/>training and data tooling · arbiter · teleoperation · MCP interpolator"]
  C --> D["4. Motion control layer<br/>joint passthrough · compliance+IK · base · 100 Hz upsampling"]
  D --> E["5. Hardware abstraction<br/>MIT/CSP controllers · three cameras · simulation"]
```

### 1.3 Responsibilities and where you take part

| Layer | Responsibility | Do you work on it |
|---|---|---|
| 1. Interaction | Front end for humans: task description, status display, controls | Yes. Build it on top of MCP (web, voice or CLI). We provide no reference implementation |
| 2. Orchestration | The agent or a state machine breaks the task into steps and calls tools over MCP (this is the host application and client from Section 0.4) | Yes, this is the main work |
| 3. Policy | Train and load models; arbitrate who produces commands; interpolate low-rate commands to 30 Hz (the server lives here) | Only indirectly, through tools such as `launch_policy` |
| 4. Motion control | Convert targets into motor commands: rate limits, IK, compliance, 100 Hz upsampling | No, but its limits constrain you |
| 5. Hardware abstraction | Motor controllers, camera drivers, simulation backends | No |

In short, two things matter: what layer 2 sends, and which constraints in layers 1 to 5 will reject it.

### 1.4 Why a separate service process is necessary

The rates do not match.

Agent behaviour is event-driven: one tool call may be followed by hundreds of milliseconds or seconds, roughly 0.01 to 1 Hz. Motion control expects a target every 33 ms (30 Hz), and if no new frame arrives within 60 ms it treats the stream as timed out and holds position (DWELL).

If the agent produced that 30 Hz stream itself, network jitter and call latency would show up immediately as stuttering: the log looks like the robot is jerking, but the real cause is that nobody delivered a target on time.

So a long-running process sits in between:

```
Agent --MCP--> motion_server (long-running node)
                 - interpolates one target into a 30 Hz sequence of small steps
                 - does only non-blocking work per tick (network and planning happen elsewhere; results queue up)
                 - validates targets first (out of range or too far is rejected immediately, with a reason)
                 - decides whether this tick's command comes from the agent or from a learned policy
```

That last point is the arbiter in the architecture figure: exactly one source issues commands at any moment. You do not need to worry about your commands fighting another policy; the server handles it.

Back to the loop in Section 0.1: a tool call returns as soon as the target is accepted, not when the motion finishes. The 30 Hz stream continues inside the server. Sending a target and confirming arrival are two separate things: the first is a tool call, the second is polling `get_status` (Section 3.2).

### 1.5 Glossary

| Term | Meaning |
|---|---|
| MCP | A standard protocol for models to call tools. We use it to expose the robot as 20 functions |
| Tool | A callable function with a name, arguments, a return value and a description written for the model |
| End effector | The hand: wrist flange plus gripper tips. A pose is a position (x, y, z) plus an orientation (quaternion) |
| Joint space, Cartesian space | The former gives seven joint angles; the latter gives hand position and orientation |
| IK | Inverse kinematics: from a hand pose back to joint angles. The motion-control layer does this |
| Policy, VLA | A model trained on data that maps images and instructions to actions. VLA stands for Vision-Language-Action |
| Teleoperation | A human drives the robot through VR, a leader arm or markers, mainly to collect data |
| rad, quaternion | Angle unit; 1 rad is about 57 degrees. `qx, qy, qz, qw` encodes orientation and must have unit length |

---

## 2. Connection and Configuration

This section configures the two things from Section 0.4: your client (host application plus connection) and the transport. The server runs on that PC and uses Streamable HTTP; the address and token are the ones you set.

### 2.1 Network

The PC's address is set by your team, and your development machine has its own address; the two must reach each other. The simplest check is `ping <PC IP>`. Continue only when that works; if it does not, fix this layer first rather than debugging code.

### 2.2 Using an existing client

Clients such as Claude Desktop, Cline and Continue mostly support only stdio, while this service is HTTP, so a bridge is needed. A common one is `mcp-remote`:

```json
{
  "mcpServers": {
    "prime-lite": {
      "command": "npx",
      "args": [
        "-y", "mcp-remote",
        "http://<PC IP>:8765/mcp",
        "--header", "Authorization: Bearer <your token>"
      ]
    }
  }
}
```

* For Claude Desktop, edit `claude_desktop_config.json`; for Cline or Continue, use their `mcpServers` section;
* Some newer clients accept a remote URL directly, in which case no bridge is needed: enter the URL and the header;
* Restart the client and confirm it can list tools. Seeing `capabilities`, `get_camera_image` and the rest means the connection works.

Once connected, call `capabilities()` first; it confirms both the connection and the currently available interfaces.

### 2.3 Using a Python client

Use this path if you are writing an agent. Install with `pip install "mcp>=1.8"`:

```python
import asyncio, json
import httpx2                                    # HTTP dependency of mcp 2.x
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

URL, TOKEN = "http://<PC IP>:8765/mcp", "<your token>"

async def main():
    headers = {"Authorization": f"Bearer {TOKEN}"}
    async with httpx2.AsyncClient(headers=headers, timeout=15.0) as http:
        async with streamable_http_client(URL, http_client=http) as streams:
            async with ClientSession(streams[0], streams[1]) as s:
                await s.initialize()
                print([t.name for t in (await s.list_tools()).tools])

                # every tool returns JSON text; json.loads turns it into data
                caps = json.loads((await s.call_tool("capabilities", {})).content[0].text)
                print("modes:", caps["available_modes"], "frame:", caps["pose_frame"])

                await s.call_tool("arm", {"confirm": True})     # start accepting motion commands
                await s.call_tool("move_joints_linear",
                                  {"named": {"left_elbow_pitch": 0.3}, "speed_scale": 0.2})

asyncio.run(main())
```

On mcp 1.x the factory is `streamablehttp_client(url, headers={...})` and returns one extra element; the rest is the same. Alternatively use [`examples/hackathon_probe.py`](../examples/hackathon_probe.py), which supports both versions and is read-only.

### 2.4 Checking the connection with curl

For connection problems, curl is the most direct tool:

```bash
curl -sS -X POST http://<PC IP>:8765/mcp \
  -H 'Content-Type: application/json' \
  -H 'Accept: application/json, text/event-stream' \
  -H 'Authorization: Bearer <token>' \
  -d '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}' -D -
```

Reading the result:

* 200 with `Mcp-Session-Id` in the response headers means the connection works;
* 401 or 403 means the token is wrong; this is a protocol-level check;
* Connection refused or timeout points to address, port or subnet.

If it still fails, check the three items in order: address and port, token, subnet.

---

## 3. Tool Reference

Following Section 0.5, all 20 of these are tools; resources and prompts are not exposed. So "read the state" and "move the robot" are the same thing at the protocol level: one tool call.

Read the "Limitations" part of each tool. Following step 2 of Section 0.4, that is what the model uses to judge whether a tool applies, and it is often the reason a command is rejected.

### 3.1 Overview

| Group | Tool | Purpose | Notes |
|---|---|---|---|
| Session | `capabilities` | Interfaces, dimensions, frame, rate limits | Call this first |
| Session | `arm` | Start accepting motion commands | Requires `confirm=true` |
| Session | `disarm` | Stop accepting new commands, keep the session | Does not stop motion |
| Session | `stop` | Stop streaming, cancel the plan, disarm | Re-arm afterwards |
| Session | `hold` | Freeze the current output, stay armed | You can send new targets afterwards |
| State | `get_joint_state` | Joint positions, velocities, efforts, plus `age_s` | Units: rad and m |
| State | `get_ee_state` | End-effector pose and estimated velocities | Derived from TF |
| State | `get_gripper_state` | Gripper opening | Use after a grasp |
| State | `get_status` | Arming, trajectory progress, planning, downstream | The most used one |
| Vision | `get_camera_image` | Latest frame from head, left or right wrist | See 3.2 |
| Depth | `get_depth_image` | One head RealSense depth frame in metres + intrinsics; optional voxel downsampling and an inline preview. Returns an actionable error when the head camera is a plain usb_cam | See 3.3 |
| Depth | `get_point_at_pixel` | Given an RGB pixel, returns the 3D point in the camera frame (depth back-projection) | Cheaper than a full point cloud when you need a single point |
| Motion | `move_joints_linear` | Linear interpolation in joint space | Most predictable; start here |
| Motion | `move_pose_linear` | Straight-line position and slerp orientation | Small moves only |
| Motion | `move_pose_global` | MoveIt planning, then re-timing | Asynchronous; large moves |
| Gripper | `set_gripper` | Set gripper opening in metres | Used for opening and closing |
| Policy | `list_policies` | Whitelist, process state, current prompt | See 3.4 |
| Policy | `policy_health` | Probe whether the inference server is alive | Poll after launching |
| Policy | `launch_policy` | Start a registered policy server | Requires `confirm=true` |
| Policy | `stop_policy` | Stop that server | Returns control first |
| Policy | `set_active_policy` | Hand over or take back the joint channel | Requires `confirm=true` |
| Policy | `set_policy_prompt` | Send a subtask description | Applies to the next chunk |

Results come in two shapes: `{"ok": true, ...}` on success and `{"ok": false, "reason": "..."}` on rejection. `reason` is an English sentence stating the cause and the suggested next step. Tools never raise exceptions.

### 3.2 State and images

**`capabilities()`: confirm what it can do.** The result contains `rate_hz`, `available_modes` (`pose` or `joints`), `pose_frame`, `interfaces` (which motion interfaces this node has enabled), `limits`, `armed` and `cameras` (state of the three cameras).

To know whether large moves are possible, check whether `interfaces` contains `pose_global`. If it does not, the planner is not running and `move_pose_global` will be rejected.

**`get_status()`: confirm what is executing.** Commonly used fields:

```jsonc
{"ok": true, "status": {
  "armed": true, "stopped": false, "mode": "joints",
  "plan":      {"progress": 0.42, "remaining_s": 1.8},   // current trajectory
  "planning":  {"arm": "left", "elapsed_s": 2.1},        // non-empty while planning
  "last_plan_error": null,                                // why the last plan failed
  "downstream": {"available": true, "state": "TRACKING"} // controller state
}}
```

Polling this is more reliable than guessing: `plan.progress` reaching 1.0 means the motion arrived.

**`get_joint_state()` and `get_ee_state()`: two views of the same state.** The former returns joint quantities (rad and m); the latter returns the end-effector pose in `world_root` plus a differenced velocity estimate. Note the word estimate: it comes from subtracting consecutive TF samples, is noisy, and should not be treated as calibrated sensor data.

**`get_camera_image()`: get an image.**

```jsonc
{"camera": "head",          // or all / left / right / wrist_left / wrist_right
 "max_width": 1280,        // native 720p passes through; 640 saves context; 0 keeps it
 "quality": 75,             // 30 to 95
 "wait_s": null,            // default: camera_wait_s (2.0 s); a timeout fails, never an old frame
 "rotate_deg": 0,           // wrist cameras are side-mounted; use 90 to level them
 "save_path": ""}           // optional: also write to disk
```

The result is text plus one image. The text carries `age_s` (how old the frame is), the original and returned sizes; the image goes straight to the model.

* If `age_s` is above 0.5, be careful: the scene may have changed;
* `camera="all"` returns three images (head, left wrist, right wrist). They are not captured at the same instant; a few frames of difference is normal;
* If a camera has no data, it appears under `errors` rather than as a black image.

**`get_gripper_state()`: confirm the grasp.**

```jsonc
{"ok": true,
 "travel_m": 0.047,
 "grippers": {"left": {"opening_m": 0.0123, "opening_fraction": 0.26}}}
```

`opening_m` is per-finger displacement in metres. A practical way to tell whether something was grasped is to read again after closing: an empty jaw ends near 0, a grasped object stops around half its width. This is a position, not a force; contact force is capped by `gripper_torque_limit` in the motion-control layer and is not visible here.

A version with a rate-limited ramp and stop-on-contact is under review. Once merged, `capabilities().tools` will also contain `open_gripper` and `close_gripper`, and grasping should prefer `close_gripper`. Treat `capabilities()` as the source of truth: documentation can lag the code.

### 3.3 Motion and the gripper

Shared rules: only one target at a time; speed can only go down (`speed_scale` from 0.05 to 1.0); a single trajectory is at most 30 seconds; `expires_s` freezes the target and increments a counter when reached. After arrival the last target is still resent at 30 Hz, otherwise downstream times out after 60 ms.

**`move_joints_linear()`: the most predictable path.**

```jsonc
{"named": {"left_shoulder_pitch": -0.3, "left_elbow_pitch": 0.6},  // preferred: by name
 // alternatively "positions": [16 numbers] (wrong order can collide, see 3.5)
 "speed_scale": 0.3,     // 0.05 to 1.0, slower only
 "duration_s": null,     // optional minimum duration
 "expires_s": null}      // optional: freeze if not finished by then
```

It returns `{"ok": true, "status": {...}}` without waiting for the motion; check progress with `get_status`.

**`move_pose_linear()`: small adjustments.** Straight-line position, slerp orientation; the controller performs IK.

```jsonc
{"arm": "left", "x": 0.32, "y": 0.02, "z": 0.19,
 "qx": 0, "qy": 0, "qz": 0, "qw": 1,   // unit quaternion
 "speed_scale": 0.2}
```

There is a hard limit: a target more than 0.15 m away or 0.60 rad (about 34 degrees) from the current end effector is rejected. The reason is that this path is a straight Cartesian line with no planning; a large jump may collide or be unreachable. Use `move_pose_global` for anything further.

**`move_pose_global()`: large moves, asynchronous.**

```jsonc
{"arm": "right", "x": 0.55, "y": -0.20, "z": 0.30, "qx": 0, "qy": 0, "qz": 0, "qw": 1,
 "speed_scale": 0.5}
```

The call returns immediately with `{"ok": true, "status": {"planning": {...}}}`; the work continues in the background:

```
Planning (the previous trajectory is frozen; the robot holds still)
   - success: streaming starts at the rate limit, plan.progress goes from 0 to 1
   - failure or timeout (10 s): written to get_status().last_plan_error; the robot does not move
   - a new target arrives: the old request is dropped by request_id
```

Do not send the next target immediately; poll `get_status` first. This interface supports single arms only.

**Gripper: one entry point.**

```jsonc
{"arm": "left", "opening_m": 0.045}   // metres, per finger; 0 closed, 0.047 fully open
```

`set_gripper` only writes the target; it takes effect on the next tick (in pose mode it rides along with the next pose target). There is no smoothing and no contact detection, which leads to two notes:

* Do not close in one step. Writing `0.0` directly drives the jaw at the fastest speed the controller allows. A safer pattern is two steps: go to `0.02`, read `get_gripper_state`, then go to `0.005` or `0.0`. For thin objects, stopping near half the object width is enough.
* Grip force is not in this layer. It is capped by `gripper_torque_limit` (default 0.25 N m) in the motion-control layer; there is no force parameter here.

A common misunderstanding: a smaller `opening_m` does not mean a tighter grasp; it only sets a target position.

### 3.4 Policy handover (advanced)

Set expectations first: training a VLA from scratch in two days is not realistic. Models at that scale need tens to hundreds of hours of demonstrations covering multiple viewpoints and objects, and training typically queues for hours on several data-centre GPUs. Extra hours at night do not close that gap.

What is realistic in two days is a smaller imitation-learning model, such as Diffusion Policy (DP) or ACT: a few dozen demonstrations, a single consumer GPU, a few hours of training, plus a hybrid approach where the model does coarse positioning and hand-written code handles the final 2 cm. This is a common pattern in this kind of event.

Before committing to a policy, assess three dimensions. If any one is clearly insufficient, do not bet the two days on it.

| Dimension | Question to answer | Sign of trouble |
|---|---|---|
| Compute | Which GPUs, for how long exclusively, how long is the queue | One GPU shared with other training jobs |
| Data | How many demonstrations, how consistent, are the camera views adequate | A dozen or so, with different placements each time |
| Validation time | How much time is left for on-robot tuning after training | Going straight from training to the demo, with no tuning or fallback plan |

If you already have a usable checkpoint, or just want to attach an existing service, the tools work as follows:

* `list_policies()`: registered checkpoints with their state (`stopped`, `running`, `external`) and current prompt;
* `launch_policy(name, confirm=true)`: start the inference process without waiting for readiness;
* `policy_health(name)`: poll until `ok: true` before treating it as up;
* `set_policy_prompt("pick up the red block")`: send a subtask description; it applies to the next chunk;
* `set_active_policy(name, confirm=true)`: hand the joint channel to the model; `set_active_policy("")` takes it back.

While a policy is active, the four motion tools (the three motion interfaces and `set_gripper`) are rejected, and the response tells you to call `set_active_policy('')` first. This is by design: a channel has exactly one writer. `stop`, `hold` and `disarm` remain available.

### 3.5 Units, ordering and frames

| Item | Correct practice |
|---|---|
| Joint ordering | The 16 dimensions are left arm 7, right arm 7, left gripper, right gripper (Appendix A). Use `named` when unsure |
| Units | Joints in rad, gripper and displacement in m. The gripper is in metres, not a 0 to 1 normalised value (0 closed, 0.047 fully open) |
| Frames | Poses are expressed in `world_root`; `qx, qy, qz, qw` is a unit quaternion and must be normalised |

Default rate limits on this machine: 0.05 m/s linear, 0.5 rad/s angular, 0.5 rad/s joint. `speed_scale` can only reduce these.

---

## 4. Worked Examples

Each example is one expansion of the loop from Section 0.1: observe, decide, act, observe again. Replace the `call(...)` decisions with a model and you have an agent.

The examples assume `arm(confirm=True)` has been called and that `capabilities()` reports the required interface.

### Example 1: read-only self-check

```python
caps   = call("capabilities")
status = call("get_status")
joints = call("get_joint_state")
ee     = call("get_ee_state")
img    = call("get_camera_image", camera="head", max_width=480)
```

Criteria: `age_s` values are small (under 0.2 s); the head camera reports `available`; `interfaces` contains what you plan to use.

### Example 2: joint pre-positioning

```python
call("arm", confirm=True)
call("move_joints_linear",
     named={"left_shoulder_pitch": -0.2, "left_elbow_pitch": 0.5,
            "right_shoulder_pitch": -0.2, "right_elbow_pitch": 0.5},
     speed_scale=0.2)
wait_until_done()          # poll get_status until status.plan.progress is 1.0
```

### Example 3: small adjustment

```python
ee = call("get_ee_state", arm="left")["arms"]["left"]
x, y, z = ee["position"]
call("move_pose_linear", arm="left", x=x, y=y, z=z - 0.03,        # 3 cm down
     qx=ee["orientation"][0], qy=ee["orientation"][1],
     qz=ee["orientation"][2], qw=ee["orientation"][3],
     speed_scale=0.15)
```

The point is to start from the current pose plus a small offset, never from invented absolute coordinates.

### Example 4: large move

```python
call("move_pose_global", arm="right", x=0.55, y=-0.2, z=0.3,
     qx=0, qy=0, qz=0, qw=1, speed_scale=0.5)
while True:
    st = call("get_status")["status"]
    if st["planning"]:          time.sleep(0.2); continue
    if st["last_plan_error"]:   raise RuntimeError(st["last_plan_error"])
    if (st["plan"] or {}).get("progress", 0) >= 1.0: break
    time.sleep(0.2)
```

### Example 5: one grasp

```python
call("set_gripper", arm="left", opening_m=0.045)   # open
call("move_pose_linear", arm="left", ...)          # above the object
call("move_pose_linear", arm="left", ...)          # descend 2 to 3 cm
call("set_gripper", arm="left", opening_m=0.020)   # close in two steps
time.sleep(0.5)
call("set_gripper", arm="left", opening_m=0.005)   # approach, do not slam shut
time.sleep(0.5)
g = call("get_gripper_state")["grippers"]["left"]
print("opening:", g["opening_m"])                   # near half the object width means grasped
call("move_pose_linear", arm="left", ...)          # lift
```

Why two steps: this version of `set_gripper` has no contact detection and the closing speed is fixed by the controller. Two steps reduce the distance first, then cover the last segment, which limits the impact.

### Example 6: attaching a learned policy

```python
call("launch_policy", name="pi05_lite", confirm=True)
while not call("policy_health", name="pi05_lite")["ok"]:
    time.sleep(2)
call("set_policy_prompt", "pick up the red block")          # subtask description
call("set_active_policy", name="pi05_lite", confirm=True)   # hand over the joint channel
...                                                         # watch it work
call("set_active_policy", "")                               # take control back
call("stop_policy", name="pi05_lite")                       # free the GPU memory
```

---

## 5. Safety and Multi-Robot Isolation

### 5.1 Safety boundaries

1. Nothing moves without arming. `arm(confirm=true)` is a server-side switch that records a human decision; it does not make the motion safe.
2. The server smooths, it does not backstop. Rate limits and joint limits live in the motion-control layer; MCP only interpolates, limits speed and freezes on timeout. Do not treat it as a safety device.
3. Rejections are protective. Out-of-range targets, missing feedback and mismatched modes are refused immediately with an explanation, never executed "approximately".
4. There is no emergency stop. Lite is a 3D-printed prototype with neither a physical E-stop button nor an implemented software E-stop. Cutting power is the way to stop it immediately. Start slow, keep people outside the workspace, keep the power switch within reach.
5. `stop()` does not stop everything. It halts streaming, cancels the plan and disarms; downstream applies its own timeout behaviour and either holds or enters DWELL.

### 5.2 ROS_DOMAIN_ID and multi-robot isolation

Each team has at least one Lite; robots are not shared. But all teams' robots, PCs, development machines and access points sit on the same local network, and ROS 2 discovers nodes by DDS multicast by default: every node on the same subnet and the same domain sees every other node.

The consequence is crosstalk. `ros2 node list` shows other teams' nodes; `ros2 topic list` shows other robots' topics. At best this clutters logs and makes you debug the wrong object. At worst, when two teams use the same topic names (`/lite_move_controller/joint_target`, `/lite_move_controller/enable`, `/lite_mcp/stop`), a command can reach another team's robot, or your `stop` can abort a motion someone else is running. That is a safety issue, not an inconvenience.

So the first step, before writing code, is to assign each team a unique `ROS_DOMAIN_ID`:

```bash
# every terminal and every process needs this, including the one launching the MCP server
export ROS_DOMAIN_ID=27          # 1 to 101, one per team, recorded on the team whiteboard
```

A few practical notes:

* Put it in `~/.bashrc`; otherwise new terminals miss it and you get "sometimes it connects, sometimes not";
* All machines on a team use the same value (the PC and your development machine); different teams must differ;
* After changing it, restart every ROS process, including the MCP server, motion control and cameras. Changing it midway leaves half the nodes on the old domain;
* Self-check: `ros2 node list` should show only your team's nodes. An unfamiliar name usually means a domain collision;
* `ROS_LOCALHOST_ONLY=1` confines discovery to one machine, but then your development machine cannot reach the PC unless everything runs on the PC.

### 5.3 Common rejection reasons

When `reason` contains the following, the cause is usually as described:

| Text in `reason` | Meaning | What to do |
|---|---|---|
| `requires confirm=true` | Explicit confirmation missing | Add `confirm: true` |
| `no ... channel wired` | This interface is not enabled on the node | Check `capabilities().available_modes` |
| `farther than 0.15 m` or `0.6 rad` | Hit the small-move limit of pose passthrough | Use `move_pose_global`, or split the move |
| `policy '...' drives the joint channel` | A policy holds the channel | Call `set_active_policy("")` first |
| `not answering` or `is not running` | The inference server is not up | `launch_policy`, then poll `policy_health` |
| `no frame` or `reach the node first` | The camera has no data | Check `capabilities().cameras` |
| `no state provider` | No state source is configured | Contact an engineer; not your code |

---

## 6. Troubleshooting

When something goes wrong, do three things first:

1. Read `reason`. A rejection states the cause and the suggested next step; it is not an exception, it is information returned for the model;
2. Call `get_status()` to see what is executing, where it is stuck, and what `last_plan_error` says;
3. Fetch an image. `get_camera_image` is usually more direct than any inference.

If those three are not enough, use standard ROS 2 tooling: `ros2 node list`, `ros2 topic list`, `ros2 topic echo`, `ros2 topic hz`, and node logs. If the problem persists, contact the maintainers with the results of those three steps; that is far more useful than "it does not move".

---

## 7. Project Ideas

Start from the loop in Section 0.1 rather than from a topic: decide how you observe (state or images), who decides (a model or rules), and how you finish and fail (timeouts, rejections).

Feasible directions:

1. Natural-language task orchestration: decompose "put the block in the box" into pre-position, align, grasp, lift, place, with state and image feedback throughout;
2. Image-based decisions: use `get_camera_image` to decide which side the object is on or whether it is occluded, then pick the arm;
3. Grasp strategy comparison: compare one-step closing against two-step approach on the same object, recording the final opening each time;
4. Safety supervisor: watch `get_status` and the images, and call `hold()` or `stop()` on anomalies. This is the guardrail or supervisor pattern: decision and execution are separated, and risky actions go through the supervisor;
5. Voice or text driven skill library: wrap common motions into validated skill functions (pre-position, grasp, place, hand over) and call them from language;
6. Policy plus scripted handling: the model does coarse positioning, hand-written code handles the final 2 cm.

Directions to avoid:

* Changing motion-control parameters or limits, or bypassing `arm`;
* Asking for more than 5 cm/s, or moves beyond the allowed span;
* Leaving a model running unattended for long periods;
* Chasing millimetre open-loop accuracy; close the loop first.

---

## 8. Further Reading

| Topic | Reference |
|---|---|
| Full parameters, returns, limitations and intended use of the 20 tools | [`mcp_usage.md`](mcp_usage.md) |
| Design rationale (arbitration, asynchronous planning, failure semantics) | [`DESIGN.md`](DESIGN.md) |
| Relationship with other packages (motion control, MoveIt, policies, vision) | repository root [`README.md`](../README.md) |
| Policy-layer abstraction for attaching other models | `dcpolicy` (`lite_abstract_policy_source`) |
| MCP specification | <https://modelcontextprotocol.io> |
| Agent design patterns (source of Section 0) | *Agentic Design Patterns*, Chapter 10, <https://github.com/evoiz/Agentic-Design-Patterns> |

---

## Appendix A: The 16 joint dimensions

| Index | Name | Unit | Notes |
|---|---|---|---|
| 1 | `left_shoulder_pitch` | rad | Left shoulder pitch |
| 2 | `left_shoulder_roll` | rad | Left shoulder roll |
| 3 | `left_shoulder_yaw` | rad | Left shoulder yaw |
| 4 | `left_elbow_pitch` | rad | Left elbow |
| 5 | `left_wrist_yaw` | rad | Left wrist yaw |
| 6 | `left_wrist_roll` | rad | Left wrist roll |
| 7 | `left_wrist_pitch` | rad | Left wrist pitch |
| 8 to 14 | `right_*` | rad | Mirrors the left side |
| 15 | `left_gripper` | m | Left gripper per-finger displacement (0 to 0.047) |
| 16 | `right_gripper` | m | Right gripper per-finger displacement (0 to 0.047) |

## Appendix B: Two paths that bypass MCP

* `/lite_mcp/status`: a ROS topic, JSON, 2 Hz, same source as `get_status()`; readable with `ros2 topic echo`;
* `/lite_mcp/enable` and `/lite_mcp/stop`: ROS services equivalent to `arm(confirm=true)` and `stop()`.

Mentioning these two names when contacting maintainers saves half the conversation.

---

*Maintained by the Lite Division, version 1.0 (November 2026). Chinese original: [`hackathon_guide.md`](hackathon_guide.md). PDF editions are distributed offline (email attachments); regenerate locally with `scripts/render_guide_pdf.py`.*
*If you want to change this document, please fork it and send the result to the maintainers; we do not encourage direct pull requests to this repository.*
