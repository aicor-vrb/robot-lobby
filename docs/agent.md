# Agent panel (Claude or Ollama)

The **Agent** panel is a chat with a model that works the lobby through the
same functions as the panels: you write what you want ("spawn two
microducks a metre apart and have them swap places", "kick the ball with
r1"), and it spawns, drives, waits, looks and answers, each step shown as it
goes (a tool call with its input and result; a thinking summary).

Everything runs in the page (`public/js/agent/agent.js`): the conversation, the
tools, and the requests to the model, so it works wherever the page does
(local mode, a shared world, GitHub Pages) with no server part. The first
menu picks who answers:

- **Claude**: the Claude API, called from the page with the Anthropic
  TypeScript SDK (`public/vendor/anthropic`, bundled by `scripts/vendor.mjs`
  from `scripts/anthropic.mjs`, loaded on the first message). Paste an API
  key from [platform.claude.com](https://platform.claude.com/settings/keys)
  (billed to that account; a claude.ai Pro/Max subscription is not an API
  account); it is kept in this browser's localStorage and sent only to
  api.anthropic.com, **Forget key** removes it. There is no sign-in in the
  page: the Claude Platform's OAuth login is for Anthropic's own tools
  (`ant auth login`, Claude Code), not for a web page. Model: those the
  key can use, from the Models API (`GET /v1/models`, newest first, ↻
  asks again), that think adaptively; effort: the levels the model takes
  (low … max, medium by default). Until the list comes, or if it fails:
  Claude Opus 5.5, Sonnet 5.5 or Haiku 5.5, effort low, medium or high. Requests ask for adaptive thinking with summaries, prompt caching,
  and the API's default fallback model when a request is declined (not for
  Haiku).
- **Ollama**: a model of an [Ollama](https://ollama.com) server, by default
  `http://localhost:11434` (the machine the browser runs on), through its
  `/api/chat` with tools. The panel lists the server's models and, from
  `/api/show`, what the picked one can do: it needs **tools** (e.g. qwen3,
  llama3.1, mistral-small); with **vision** it sees the screenshots (else
  it is told there is a picture it cannot see); with **thinking** it is
  asked to think. The context is 32k tokens (`num_ctx`; the tools'
  descriptions alone are some 5k). The server must let the page's origin
  call it:

  ```sh
  OLLAMA_ORIGINS=http://localhost:4007 ollama serve   # the page's origin, or * for any
  ollama pull qwen3
  ```

  From an https page (GitHub Pages, a Jupyter proxy) to an Ollama on
  localhost, the browser may ask for access to the local network.

Switching between them starts a new chat (their histories do not mix). The
choices (not the key) are kept in the browser too.

The tools (`tools()` in `agent.js`):

| Tool | Does |
|---|---|
| `get_world_state` | every spawned thing (name, label, pose, drives, goal, controllers, policy, skills), sim time, physics, the behaviour tree, the view |
| `inspect` | one spawned thing's bodies as a tree: world pose, mass, joints (type, position, velocity, range), collision geoms' size; its actuators, total mass and world bounds (`describeRobot` in `inspect.js`; `lobby.inspect` in a tree) |
| `search_assets` | the model library by name words (and category) |
| `spawn`, `remove`, `clear_scene` | as the asset panel and Clear / ✕ (`window.lobby` in `main.js`) |
| `reset_scene`, `set_paused` | Reset, Pause |
| `set_controller` | the Teleop panel's Policy / Base / IK chips (a policy by id) |
| `set_goal`, `move`, `stop` | goal markers (`window.goals`) |
| `wait` | simulated seconds, or until robots have arrived |
| `use_skill` | a policy skill (the Microduck's kick) |
| `run_behavior_tree`, `behavior_tree_status`, `stop_behavior_tree` | a py_trees script in the Behavior panel (`window.bt`); its description carries the `lobby` module's docstring |
| `set_physics` | the Physics panel's options |
| `set_view`, `screenshot` | the main camera's orbit; a 640 px picture of the view, sent to the model as an image |
| `real_camera` | the ROS panel's Real camera ([ros.md](ros.md)): its pictures, intrinsics, pose in the world, the table's height, the anchor robot, what is missing |
| `real_image` | its newest picture (up to 1280 px a side), with a pixel grid labelled at the edges; `crop` enlarges a part (pixels stay the full picture's) |
| `locate` | pixels of the real picture to world points: each pixel's ray met with the plane `height` over the real table (`realcam.js`) |
| `compare` | the lobby rendered from the real camera's pose and intrinsics (`App.captureCamera`) over the real picture: each spawned thing's silhouette outlined in its own color and named (a segmentation pass), or the two blended, or the lobby alone |
| `set_pose` | a spawned thing's footprint middle to x, y, its bottom to z, its heading to yaw (`lobby.place`: a free one at once, a fixed one by a rebuild) |

`remove`, `clear_scene` and `reset_scene` ask in a dialog first while
**Ask before removing or resetting** is on, and so do `lobby.remove`,
`clear_world` and `reset_world` in a tree the agent runs (declined: the
tree fails); a tree started from the Behavior panel does not ask. A tree
can do all the tools do but the view and the picture (and resume a pause:
a paused tree is not ticked). **Stop** ends a turn (the tool
running finishes or gives up; a `wait` stops at once); **New chat** forgets
the conversation. A turn makes at most 40 requests.

**Rebuilding the real table.** With a real camera on (the SO-101's table,
calibrated by bambot), the prompt has the model see what is on the table
(`real_image`), pick the closest library model for each thing, `locate` the
middle of where it touches the table, `spawn` it there at the table's
height and `set_pose` its footprint onto that point, then `compare` and
correct until the outlines lie on the real things. The arm's own outline
checks the calibration and the anchor: if it does not lie on the real arm,
nothing else will. The model does not move the real arm for this unless
asked. Pointing at pixels is what a model does well; metres come from the
camera's geometry, not from its guesses.

The model is not a controller: each request takes seconds, so it does not
steer joints or speeds; it sets goals and skills, and for anything
coordinated or reactive it writes a behaviour tree that the page then ticks
every 0.1 s of simulated time.
